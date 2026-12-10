# Motor load log: the TMC drivers' load readings per G-code line, as CSV.
#
# The drivers hold the coil current at run_current whatever the load, so the
# current itself does not show resistance.  What does:
#   sg_result       StallGuard load (TMC5160/2130: spreadCycle only - in
#                   stealthChop it is not valid; TMC2209: stealthChop only).
#                   LOWER = more load, 0 = at the stall.
#   cs_actual       the current scale coolStep chose (0-31; = irun without
#                   coolStep).
#   pwm_scale_sum   stealthChop: the PWM amplitude the driver needed - rises
#   pwm_scale_auto  with load and speed.  The only load hint in stealthChop.
#   stealth         1 = the driver was in stealthChop for this sample (then
#                   read pwm_*, not sg_result).
#   stst            1 = the motor was standing still.
# Check which of those actually apply to the machine before reading a log: a
# driver whose stealthchop_threshold is set so high that it never leaves
# stealthChop (999999, as on every TurnV4 driver) has no valid sg_result on a
# TMC5160/2130 in any row.  The 'stealth' column says so per sample; where it
# is 1, pwm_scale_sum and pwm_scale_auto are the only load hints in the row.
#
# Each row is one sample of every listed driver, with the wall time, the
# file line last sent to the motors (line_sent; the nozzle is at or just
# before it) and the line being read (line_read, ~2 s ahead), and the live
# nozzle position X Y Z A B.  Lost steps themselves are not visible here: use
# HOME_CHECK ([home_check]) for that; this shows where the motors worked hard.
#
# Sampling reads the registers over SPI/UART from the host, a few ms each, so
# the rate is limited (default 5 rows/s): short bumps between samples are
# missed.  Each sample is one blocking register read per register per driver
# - six drivers over a bit-banged software SPI bus is a dozen synchronous
# round-trips on the host event loop, in the middle of a print - so the
# interval has a floor (MIN_INTERVAL) rather than going as low as it likes.
#
# Commands:
#   MOTOR_LOAD_START [INTERVAL=0.2]   start a new CSV (INTERVAL minimum 0.1)
#   MOTOR_LOAD_STOP
# With auto: True a CSV is started when a file starts printing and closed
# when the print ends (complete, cancelled, error); pauses are logged.
#
# Config:
#   [motor_load]
#   steppers: stepper_x, stepper_y, dual_carriage, stepper_z, stepper_a,
#             stepper_b
#   interval: 0.2                # s between samples (minimum 0.1)
#   auto: True
#   path: ~/printer_data/logs    # default: klippy.log's directory
#
# This file may be distributed under the terms of the GNU GPLv3 license.
import io
import logging
import os
import time

import axis_roster

FIELDS = ['sg_result', 'cs_actual', 'pwm_scale_sum', 'pwm_scale_auto',
          'stealth', 'stst']
TMC_TYPES = ['tmc5160', 'tmc2130', 'tmc2209', 'tmc2208', 'tmc2240', 'tmc2660']
END_STATES = ('complete', 'cancelled', 'error', 'standby')
MAX_ERRORS = 10
# Shortest sampling interval accepted, in config and in MOTOR_LOAD_START.
# A sample blocks the reactor for a register read per register per driver, so
# a short interval spends the host's event loop on diagnostics while the
# print needs it.  0.1 s is ~10 samples/s, fast enough to see a motor working
# hard and slow enough to stay out of the way.
MIN_INTERVAL = 0.1


def _short(name):
    return name[len('stepper_'):] if name.startswith('stepper_') else name


class MotorLoad:
    def __init__(self, config):
        self.printer = config.get_printer()
        self.reactor = self.printer.get_reactor()
        self.names = [s.strip() for s in config.get(
            'steppers', 'stepper_x, stepper_y, dual_carriage, stepper_z,'
            ' stepper_a, stepper_b').split(',') if s.strip()]
        self.interval = config.getfloat('interval', 0.2,
                                        minval=MIN_INTERVAL)
        self.auto = config.getboolean('auto', True)
        path = config.get('path', None)
        if path is None:
            log_file = self.printer.get_start_args().get('log_file')
            path = os.path.dirname(log_file) if log_file else '/tmp'
        self.directory = os.path.expanduser(path)
        self.drivers = []        # (short name, mcu_tmc, fields, [(reg, [f])])
        self.file = self.timer = None
        self.filename = None
        self.started_auto = False
        self.errors = 0
        self.rows = 0
        self.last_flush = 0.
        self.printer.register_event_handler("klippy:ready", self._ready)
        self.printer.register_event_handler("klippy:shutdown", self._close)
        self.printer.register_event_handler("klippy:disconnect", self._close)
        gcode = self.printer.lookup_object('gcode')
        gcode.register_command('MOTOR_LOAD_START', self.cmd_MOTOR_LOAD_START,
                               desc=self.cmd_MOTOR_LOAD_START_help)
        gcode.register_command('MOTOR_LOAD_STOP', self.cmd_MOTOR_LOAD_STOP,
                               desc=self.cmd_MOTOR_LOAD_STOP_help)

    # ------------------------------------------------------------ setup
    def _find_driver(self, name):
        for kind in TMC_TYPES:
            obj = self.printer.lookup_object('%s %s' % (kind, name), None)
            if obj is not None and hasattr(obj, 'mcu_tmc'):
                return obj.mcu_tmc
        return None

    def _ready(self):
        self.drivers = []
        for name in self.names:
            mcu_tmc = self._find_driver(name)
            if mcu_tmc is None:
                logging.info("motor_load: no TMC driver for %s", name)
                continue
            fields = mcu_tmc.get_fields()
            regs = {}
            for f in FIELDS:
                reg = fields.lookup_register(f)
                if reg is not None:
                    regs.setdefault(reg, []).append(f)
            self.drivers.append((_short(name), mcu_tmc, fields,
                                 sorted(regs.items())))
        if self.auto:
            self.reactor.register_timer(self._watch, self.reactor.NOW)

    def columns(self):
        # One position column per kinematic axis, from the roster: five on
        # the baseline, six where a rotary axis is fitted.
        cols = ['time', 'up', 'state', 'file', 'line_sent', 'line_read',
                'tool'] + list(axis_roster.get_axis_names(self.printer))
        for short, _, _, regs in self.drivers:
            cols += ['%s_%s' % (short, f) for f in FIELDS
                     if any(f in fs for _, fs in regs)]
        return cols

    # ------------------------------------------------------------ file
    def start(self, interval=None):
        self.stop()
        if not self.drivers:
            raise self.printer.command_error(
                "MOTOR_LOAD: no TMC driver found for %s" % ', '.join(
                    self.names))
        if interval is not None:
            self.interval = interval
        if not os.path.isdir(self.directory):
            os.makedirs(self.directory)
        stamp = time.strftime('%Y%m%d-%H%M%S')
        self.filename = os.path.join(self.directory,
                                     'motorload-%s.csv' % stamp)
        self.file = io.open(self.filename, 'w', encoding='utf-8')
        self.file.write(u','.join(self.columns()) + u'\n')
        self.errors = self.rows = 0
        self.timer = self.reactor.register_timer(self._sample,
                                                 self.reactor.NOW)
        logging.info("motor_load: logging to %s every %.3f s",
                     self.filename, self.interval)
        return self.filename

    def stop(self):
        if self.timer is not None:
            self.reactor.unregister_timer(self.timer)
            self.timer = None
        if self.file is not None:
            self.file.close()
            self.file = None
            logging.info("motor_load: %d rows in %s", self.rows,
                         self.filename)
        self.started_auto = False

    def _close(self):
        try:
            self.stop()
        except Exception:
            logging.exception("motor_load: close failed")

    # ------------------------------------------------------------ sampling
    def context(self, now):
        row = [time.strftime('%H:%M:%S') + ('%.3f' % (time.time() % 1))[1:],
               '%.3f' % now]
        stats = self.printer.lookup_object('print_stats', None)
        row.append(stats.get_status(now).get('state') if stats else '')
        sd = self.printer.lookup_object('virtual_sdcard', None)
        if sd is not None and sd.current_file is not None:
            row.append(os.path.basename(sd.current_file.name))
            row.append(getattr(sd, 'last_flushed_line_num', '') or '')
            row.append(getattr(sd, '_sd_line_counter', '') or '')
        else:
            row += ['', '', '']
        toolhead = self.printer.lookup_object('toolhead')
        row.append(toolhead.get_extruder().get_name())
        live = None
        motion = self.printer.lookup_object('motion_report', None)
        if motion is not None:
            live = motion.get_status(now).get('live_position')
        naxes = axis_roster.get_axis_count(self.printer)
        live = list(live)[:naxes] if live is not None else []
        row += ['%.3f' % v for v in live] + [''] * (naxes - len(live))
        return row

    def read_drivers(self):
        values = []
        for short, mcu_tmc, fields, regs in self.drivers:
            got = {}
            for reg, fs in regs:
                try:
                    val = mcu_tmc.get_register(reg)
                except self.printer.command_error as e:
                    self.errors += 1
                    logging.info("motor_load: %s %s: %s", short, reg, e)
                    continue
                for f in fs:
                    got[f] = fields.get_field(f, val, reg)
            values += [got.get(f, '') for f in FIELDS
                       if any(f in fs for _, fs in regs)]
        return values

    def _sample(self, eventtime):
        if self.file is None:
            return self.reactor.NEVER
        start = self.reactor.monotonic()
        try:
            row = self.context(start) + self.read_drivers()
            self.file.write(u','.join(str(v) for v in row) + u'\n')
            self.rows += 1
            if start - self.last_flush > 2.:
                self.file.flush()
                self.last_flush = start
        except Exception:
            logging.exception("motor_load: sample failed")
            self.errors += 1
        if self.errors > MAX_ERRORS * max(1, len(self.drivers)):
            logging.warning("motor_load: too many read errors, stopped")
            self.printer.lookup_object('gcode').respond_info(
                "MOTOR_LOAD: too many driver read errors, logging stopped")
            self.timer = None
            self._close()
            return self.reactor.NEVER
        return max(eventtime + self.interval,
                   self.reactor.monotonic() + 0.005)

    def _watch(self, eventtime):
        stats = self.printer.lookup_object('print_stats', None)
        state = stats.get_status(eventtime).get('state') if stats else None
        try:
            if state == 'printing' and self.file is None:
                self.start()
                self.started_auto = True
            elif state in END_STATES and self.started_auto:
                self.stop()
        except Exception:
            logging.exception("motor_load: auto start/stop failed")
        return eventtime + 1.

    # ------------------------------------------------------------ commands
    cmd_MOTOR_LOAD_START_help = "Log the TMC drivers' load readings to CSV"

    def cmd_MOTOR_LOAD_START(self, gcmd):
        interval = gcmd.get_float('INTERVAL', None, minval=MIN_INTERVAL)
        gcmd.respond_info("MOTOR_LOAD: logging to %s"
                          % self.start(interval))

    cmd_MOTOR_LOAD_STOP_help = "Stop the motor load log"

    def cmd_MOTOR_LOAD_STOP(self, gcmd):
        name, rows = self.filename, self.rows
        was = self.file is not None
        self.stop()
        gcmd.respond_info("MOTOR_LOAD: %s" % (
            "%d rows in %s" % (rows, name) if was else "not logging"))

    def get_status(self, eventtime):
        return {'logging': self.file is not None, 'file': self.filename,
                'rows': self.rows, 'errors': self.errors}


def load_config(config):
    return MotorLoad(config)
