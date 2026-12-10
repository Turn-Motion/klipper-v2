# Print journal: every event that changes where the nozzle is, with the
# G-code line it belongs to, plus live checks that the offsets add up.
#
# One JSON object per line, in <log dir>/journal-<start time>.jsonl (a new file
# per Klipper start) and copied into klippy.log as "JOURNAL {...}", so a
# klippy.log alone is enough.  The journal only observes: every hook catches
# its own errors and a journal failure never stops a command.
#
# Events ("ev"):
#   session    Klipper ready: tool offsets the checks expect
#   api        a script from Mainsail/Moonraker (console, macro buttons) - the
#              operator - logged before it runs
#   cmd        a tracked command (from a file, the console or a macro): offsets
#              before/after when they changed, tool before/after, probe samples
#              taken inside it, probe results
#   home       HOME_CHECK touches and the re-home shift of every G28
#              ([home_check])
#   print      print state changes (printing, paused, complete, error,
#              cancelled)
#   motors_off steppers disabled: the machine no longer knows where it is
#   warning    a check failed (also sent to the console as "JOURNAL WARNING")
#   shutdown
#
# Every event has the context:
#   t, up        wall time and Klipper monotonic time
#   src          file | api | other (delayed_gcode, buttons, ...), of the
#                outermost command; via = the enclosing tracked commands
#   file, byte   loaded file and its position
#   line         src file: the line being run.  Otherwise: next_line, the
#                first line whose moves use whatever this command changes
#   flushed_line last line whose moves went to the motors (Klipper plans
#                about 2 s ahead, so this is ahead of the nozzle)
#   live         where the nozzle is right now (every roster axis: X Y Z A B,
#                and R where fitted; machine coords)
#   tool, state  active tool (T0 = extruder, T1 = extruder1), print state
#   offset       G-code offset per roster axis (only in api and session
#                events, and as offset_before/offset_after when a command
#                changed it)
#
# Checks (a warning names what is wrong and by how much):
#   - a tool change must change the offset by exactly the configured
#     difference between the two tools
#   - CALIBRATE_Z_OFFSET must apply exactly what its probe measured, to Z, A
#     and B alike
#   (Z_TILT_ADJUST is logged with the offset change it made: in this port it
#   shifts each bed axis' offset by the distance that axis moved, so tool and
#   babystep offsets survive it and there is nothing to warn about.)
#   - RESTORE_GCODE_STATE (resume) puts back the offsets of the pause: any
#     babystep made while paused is undone (RESUME keeps them by default
#     since [pause_resume] keep_offsets, so this fires only without it)
#   - the offset changed outside every tracked command
#
# Config:
#   [print_journal]
#   path: ~/printer_data/logs     # default: klippy.log's directory
#   reference_extruder: extruder  # the tool z_tilt and calibration use (T0)
#   tool_offset_extruder1: 0, -6, 0.4, 0.4, 0.4
#       # X, Y, Z, A, B of each other tool relative to the reference: what the
#       # T macros' SET_GCODE_OFFSET steps add up to.  Keep in sync with them.
#   calibrate_command: CALIBRATE_Z_OFFSET
#   commands:                     # more commands to track, comma separated
#   tolerance: 0.001              # mm
#
# This file may be distributed under the terms of the GNU GPLv3 license.
import io, json, logging, os, re, time
import axis_roster

TRACKED = [
    'G28', 'G92', 'M84', 'M18', 'M220', 'M221',
    'SET_GCODE_OFFSET', 'SAVE_GCODE_STATE', 'RESTORE_GCODE_STATE',
    'SET_KINEMATIC_POSITION', 'Z_TILT_ADJUST', 'PROBE', 'PROBE_TOOL',
    'BED_JOINT_CALIBRATE', 'HOME_CHECK', 'REHOME_XY',
    'ACTIVATE_EXTRUDER', 'SET_DUAL_CARRIAGE',
    'PAUSE', 'RESUME', 'RESUME_FROM_LINE', 'M600', 'CANCEL_PRINT',
    'SDCARD_PRINT_FILE', 'M23', 'M24', 'M25', 'M26',
]
TOOL_CMD = re.compile(r'^T\d+$')
POLL_TIME = 1.


def tool_label(extruder):
    if extruder == 'extruder':
        return 'T0'
    if extruder.startswith('extruder') and extruder[8:].isdigit():
        return 'T' + extruder[8:]
    return extruder


def _r(values, nd=4):
    return [round(float(v), nd) for v in values]


class PrintJournal:
    def __init__(self, config):
        self.printer = config.get_printer()
        self.reactor = self.printer.get_reactor()
        self.tolerance = config.getfloat('tolerance', 0.001, above=0.)
        self.reference = config.get('reference_extruder', 'extruder')
        self.calibrate_cmd = config.get('calibrate_command',
                                        'CALIBRATE_Z_OFFSET').upper()
        # One value per kinematic axis.  How many that is comes from the
        # roster, which is not known until the toolhead exists, so the
        # arity is checked at ready rather than here.
        self.tool_offsets = {}
        for option in config.get_prefix_options('tool_offset_'):
            name = option[len('tool_offset_'):]
            self.tool_offsets[name] = config.getfloatlist(option)
        extra = [c.strip().upper() for c in config.get('commands', '')
                 .split(',') if c.strip()]
        self.tracked = TRACKED + [self.calibrate_cmd] + extra
        path = config.get('path', None)
        if path is None:
            log_file = self.printer.get_start_args().get('log_file')
            path = os.path.dirname(log_file) if log_file else '/tmp'
        self.directory = os.path.expanduser(path)
        self.file = None
        self.stack = []          # open tracked commands, outermost first
        self.api_depth = 0
        self.last_offset = None  # offset when the journal last looked
        self.last_state = None
        self.line_cache = (None, 0, 0)
        # Both replaced from the roster at ready; these are the baseline
        # flavour's values, used only if something reads them before then.
        self.naxes = 5
        self.bed_axes = [2, 3, 4]
        self.printer.register_event_handler("klippy:ready", self._ready)
        self.printer.register_event_handler("klippy:shutdown", self._shutdown)
        self.printer.register_event_handler("klippy:disconnect", self._close)
        self.printer.register_event_handler("probe:update_results",
                                            self._probe_result)
        self.printer.register_event_handler("home_check:result",
                                            self._home_result)
        self.printer.register_event_handler("stepper_enable:motor_off",
                                            self._motor_off)

    # ------------------------------------------------------------ output
    def _safe(self, func, *args, **kw):
        try:
            return func(*args, **kw)
        except Exception:
            logging.exception("print_journal: %s failed", func.__name__)
            return None

    def _open(self):
        stamp = time.strftime('%Y%m%d-%H%M%S')
        try:
            os.makedirs(self.directory, exist_ok=True)
            fname = os.path.join(self.directory, 'journal-%s.jsonl' % stamp)
            self.file = io.open(fname, 'a', encoding='utf-8')
            logging.info("print_journal: writing %s", fname)
        except (IOError, OSError):
            logging.exception("print_journal: cannot open a journal file;"
                              " events go to klippy.log only")
            self.file = None

    def _close(self):
        if self.file is not None:
            self.file.close()
            self.file = None

    def write(self, event):
        text = json.dumps(event, sort_keys=False, separators=(',', ':'))
        logging.info("JOURNAL %s", text)
        if self.file is not None:
            try:
                self.file.write(text + '\n')
                self.file.flush()
            except (IOError, OSError, ValueError):
                logging.exception("print_journal: write failed")
                self.file = None

    def warn(self, message, **fields):
        event = dict(self.context(), ev='warning', message=message)
        event.update(fields)
        self.write(event)
        logging.warning("JOURNAL WARNING: %s", message)
        self.printer.lookup_object('gcode').respond_info(
            "JOURNAL WARNING: %s" % message, log=False)

    # ------------------------------------------------------------ state
    def offset(self):
        return list(self.printer.lookup_object('gcode_move')
                    .homing_position[:self.naxes])

    def base(self):
        return list(self.printer.lookup_object('gcode_move')
                    .base_position[:self.naxes])

    def extruder(self):
        toolhead = self.printer.lookup_object('toolhead')
        return toolhead.get_extruder().get_name()

    def expected(self, extruder):
        return self.tool_offsets.get(extruder)

    def _file_line(self, path, byte):
        """1-based line number of the line starting at 'byte' (cached)."""
        cpath, cbyte, cline = self.line_cache
        if cpath == path and cbyte == byte:
            return cline
        with io.open(path, 'rb') as f:
            line = f.read(byte).count(b'\n') + 1
        self.line_cache = (path, byte, line)
        return line

    def context(self, src=None, via=None):
        now = self.reactor.monotonic()
        ctx = {'t': time.strftime('%H:%M:%S') + ('%.3f' % (time.time() % 1))
               [1:], 'up': round(now, 3)}
        if src is not None:
            ctx['src'] = src
            if via:
                ctx['via'] = via
        sd = self.printer.lookup_object('virtual_sdcard', None)
        if sd is not None and sd.current_file is not None:
            ctx['file'] = os.path.basename(sd.current_file.name)
            ctx['byte'] = sd.file_position
            if sd.is_cmd_from_sd():
                ctx['line'] = getattr(sd, '_sd_line_counter', None)
            elif sd.is_active():
                ctx['next_line'] = getattr(sd, '_sd_line_counter', -1) + 1
            else:
                ctx['next_line'] = self._safe(self._file_line,
                                              sd.current_file.name,
                                              sd.file_position)
            flushed = getattr(sd, 'last_flushed_line_num', None)
            if flushed:
                ctx['flushed_line'] = flushed
        motion = self.printer.lookup_object('motion_report', None)
        if motion is not None:
            live = motion.get_status(now).get('live_position')
            if live is not None:
                ctx['live'] = _r(list(live)[:self.naxes], 3)
        ctx['tool'] = tool_label(self.extruder())
        stats = self.printer.lookup_object('print_stats', None)
        if stats is not None:
            ctx['state'] = stats.get_status(now).get('state')
        return ctx

    # ------------------------------------------------------------ hooks
    def _ready(self):
        self.naxes = axis_roster.get_axis_count(self.printer)
        self.bed_axes = axis_roster.get_bed_axes(self.printer)
        self.tool_offsets.setdefault(self.reference, [0.] * self.naxes)
        for name, offsets in self.tool_offsets.items():
            if len(offsets) != self.naxes:
                raise self.printer.config_error(
                    "print_journal: tool_offset_%s needs one value per"
                    " kinematic axis (%s), got %d"
                    % (name, axis_roster.get_axis_names(
                        self.printer).upper(), len(offsets)))
        self._open()
        gcode = self.printer.lookup_object('gcode')
        self.gcode = gcode
        names = list(self.tracked)
        names += [c for c in gcode.ready_gcode_handlers if TOOL_CMD.match(c)]
        wrapped = []
        for cmd in sorted(set(names)):
            orig = gcode.register_command(cmd, None)
            if orig is None:
                continue
            gcode.register_command(cmd, self._wrap(cmd, orig))
            wrapped.append(cmd)
        self._safe(self._wrap_api)
        self.last_offset = self.offset()
        self.write(dict(self.context(), ev='session', schema=1, offset=_r(
            self.last_offset), reference=tool_label(self.reference),
            tool_offsets={tool_label(k): v
                          for k, v in self.tool_offsets.items()},
            tracked=wrapped,
            version=self.printer.get_start_args().get('software_version')))
        self.reactor.register_timer(self._poll, self.reactor.NOW)

    def _wrap_api(self):
        webhooks = self.printer.lookup_object('webhooks')
        endpoints = webhooks._endpoints
        if 'gcode/script' not in endpoints:
            return
        gcode = self.gcode

        def handle_script(web_request):
            script = web_request.get_str('script')
            with gcode.get_mutex():
                self._safe(self._api_begin, script)
                try:
                    gcode.run_script_from_command(script)
                finally:
                    self._safe(self._api_end)
        endpoints['gcode/script'] = handle_script

    def _api_begin(self, script):
        self._check_untracked()
        self.api_depth += 1
        self.write(dict(self.context('api'), ev='api', script=script,
                        offset=_r(self.offset())))

    def _api_end(self):
        self.api_depth = max(0, self.api_depth - 1)
        self._check_untracked()

    def _wrap(self, cmd, orig):
        def wrapper(gcmd):
            frame = self._safe(self._begin, cmd, gcmd)
            try:
                orig(gcmd)
            except Exception as e:
                self._safe(self._end, frame, error=str(e))
                raise
            self._safe(self._end, frame)
        return wrapper

    def _begin(self, cmd, gcmd):
        if not self.stack:
            self._check_untracked()
            sd = self.printer.lookup_object('virtual_sdcard', None)
            if self.api_depth:
                src = 'api'
            elif sd is not None and sd.is_cmd_from_sd():
                src = 'file'
            else:
                src = 'other'
        else:
            src = self.stack[0]['src']
        frame = {'cmd': cmd, 'line': gcmd.get_commandline(), 'src': src,
                 'via': [f['cmd'] for f in self.stack],
                 'ctx': self.context(src, [f['cmd'] for f in self.stack]),
                 'offset': self.offset(), 'base': self.base(),
                 'extruder': self.extruder(), 'probes': []}
        self.stack.append(frame)
        return frame

    def _end(self, frame, error=None):
        if frame is None:
            return
        while self.stack:
            if self.stack.pop() is frame:
                break
        off0, off1 = frame['offset'], self.offset()
        ext0, ext1 = frame['extruder'], self.extruder()
        changed = any(abs(a - b) > 1e-9 for a, b in zip(off0, off1))
        base_changed = any(abs(a - b) > 1e-9
                           for a, b in zip(frame['base'], self.base()))
        cmd = frame['cmd']
        if (cmd == 'G92' and not base_changed and not changed
                and error is None):
            return               # G92 E0: nothing that moves the nozzle
        event = dict(frame['ctx'], ev='cmd', cmd=cmd, cmdline=frame['line'])
        if ext1 != ext0:
            event['tool_after'] = tool_label(ext1)
        if changed:
            event['offset_before'] = _r(off0)
            event['offset_after'] = _r(off1)
            event['offset_delta'] = _r([b - a for a, b in zip(off0, off1)])
        if cmd == 'G92' and base_changed:
            event['base_delta'] = _r([b - a for a, b in zip(
                frame['base'], self.base())])
        if frame['probes']:
            event['probes'] = frame['probes']
        result = self._result(cmd, frame['line'])
        if result is not None:
            event['result'] = result
        if error is not None:
            event['error'] = error
        self.write(event)
        if error is None:
            self._check(frame, off0, off1, ext0, ext1, result)
        if not self.stack:
            self.last_offset = off1

    def _result(self, cmd, line):
        if cmd in ('PROBE', self.calibrate_cmd):
            probe = self.printer.lookup_object('probe', None)
            if probe is not None:
                return {'last_z_result': round(probe.get_status(
                    self.reactor.monotonic())['last_z_result'], 6)}
        if cmd == 'PROBE_TOOL':
            m = re.search(r'TOOL\s*=\s*(\S+)', line, re.I)
            if m:
                tool = self.printer.lookup_object(
                    'tool_probe ' + m.group(1), None)
                if tool is not None:
                    return {'last_z_result': round(
                        tool.last_z_result, 6)}
        return None

    def _probe_result(self, results):
        # Upstream sends a list of ProbeResult; the journal keeps the toolhead
        # position at the trigger (test_x/y/z), as the v3 fork logged it.
        if not self.stack:
            return
        for res in results:
            self.stack[-1]['probes'].append(
                _r([res.test_x, res.test_y, res.test_z], 6))

    def _home_result(self, result):
        self.write(dict(self.context(), ev='home', **result))

    def _motor_off(self, *args):
        # upstream sends no argument (the v3 fork sent print_time)
        self.write(dict(self.context(), ev='motors_off'))

    def _shutdown(self):
        message = self.printer.get_state_message()[0]
        self.write(dict(self._safe(self.context) or {}, ev='shutdown',
                        message=message.strip()))

    def _poll(self, eventtime):
        self._safe(self._poll_state, eventtime)
        return eventtime + POLL_TIME

    def _poll_state(self, eventtime):
        stats = self.printer.lookup_object('print_stats', None)
        if stats is None:
            return
        status = stats.get_status(eventtime)
        state = status.get('state')
        if state == self.last_state:
            return
        self.last_state = state
        event = dict(self.context(), ev='print', print_state=state,
                     filename=status.get('filename'),
                     offset=_r(self.offset()))
        if status.get('message'):
            event['message'] = status['message']
        self.write(event)

    # ------------------------------------------------------------ checks
    def _check_untracked(self):
        if self.last_offset is None:
            return
        now = self.offset()
        if any(abs(a - b) > self.tolerance
               for a, b in zip(now, self.last_offset)):
            self.warn("the offset changed outside every tracked command: "
                      "%s -> %s" % (_r(self.last_offset), _r(now)),
                      offset_before=_r(self.last_offset),
                      offset_after=_r(now))
        self.last_offset = now

    def _check(self, frame, off0, off1, ext0, ext1, result):
        cmd = frame['cmd']
        delta = [b - a for a, b in zip(off0, off1)]
        tol = self.tolerance
        # Tool change: checked on the outermost command that switched tools,
        # so the T macro's own SET_GCODE_OFFSET is included.
        outer_switch = ext1 != ext0 and not any(
            f['extruder'] != ext1 for f in self.stack)
        if outer_switch and (TOOL_CMD.match(cmd)
                             or cmd == 'ACTIVATE_EXTRUDER'):
            e0, e1 = self.expected(ext0), self.expected(ext1)
            if e0 is None or e1 is None:
                missing = ext0 if e0 is None else ext1
                self.warn("no tool_offset_%s in [print_journal]: cannot check"
                          " the %s -> %s offset" % (missing, tool_label(ext0),
                                                     tool_label(ext1)))
            else:
                want = [b - a for a, b in zip(e0, e1)]
                err = [d - w for d, w in zip(delta, want)]
                if any(abs(x) > tol for x in err):
                    self.warn(
                        "%s -> %s changed the offset by %s, the config says"
                        " %s: the tool is off by %s"
                        % (tool_label(ext0), tool_label(ext1), _r(delta),
                           _r(want), _r(err)),
                        offset_delta=_r(delta), expected_delta=_r(want),
                        error=_r(err))
        if cmd == self.calibrate_cmd and result is not None:
            measured = result['last_z_result']
            applied = [delta[i] for i in self.bed_axes if i < len(delta)]
            if any(abs(a - measured) > tol for a in applied):
                self.warn(
                    "%s applied Z/A/B %s but its probe measured %.6f"
                    " (a stale probe result?)" % (cmd, _r(applied, 6),
                                                 measured),
                    applied=_r(applied, 6), measured=measured)
        if cmd == 'RESTORE_GCODE_STATE' and any(abs(d) > tol for d in delta):
            self.warn(
                "%s put back the offsets saved at the pause: changes made"
                " while paused are undone (%s)" % (frame['line'], _r(delta)),
                offset_delta=_r(delta))


def load_config(config):
    return PrintJournal(config)
