"""[print_journal]: the event log and its offset checks.

Klipper's own G-code dispatcher and gcode_move run the commands, so the
wrapping, the nesting of macros and the offset arithmetic are the real ones.
Toolhead, sdcard, webhooks, probe and the macros are small fakes; the macros
reproduce the printer's T0/T1, z_tilt and CALIBRATE_Z_OFFSET behaviour.
"""
import json
import os
import sys
import tempfile
import unittest

_KLIPPY = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..',
                       '..', 'klippy')
sys.path.insert(0, _KLIPPY)
try:
    import gcode as klipper_gcode                             # noqa: E402
    from extras import gcode_move, manual_probe, print_journal  # noqa: E402
finally:
    sys.path.remove(_KLIPPY)


class Error(Exception):
    pass


class Mutex:
    def __enter__(self):
        return self

    def __exit__(self, *exc):
        return False

    def test(self):
        return False


class Reactor:
    NOW = 0.

    def __init__(self):
        self.time = 100.
        self.timers = []

    def monotonic(self):
        return self.time

    def mutex(self):
        return Mutex()

    def register_timer(self, callback, waketime):
        self.timers.append(callback)


class Extruder:
    def __init__(self, name):
        self.name = name

    def get_name(self):
        return self.name


class Toolhead:
    def __init__(self):
        self.position = [300., 150., 50., 50., 50., 0.]
        self.extruder = Extruder('extruder')

    def get_position(self):
        return list(self.position)

    def move(self, pos, speed):
        self.position = list(pos)

    def get_extruder(self):
        return self.extruder

    # the axis roster (the port's gcode_move and the journal ask for it)
    def get_axis_names(self):
        return 'xyzab'

    def get_extruder_index(self):
        return 5

    def get_extra_axes(self):
        return [None] * 6

    def get_kinematics(self):
        return Kinematics()


class Kinematics:
    def get_bed_axes(self):
        return [2, 3, 4]


class SDFile:
    def __init__(self, name):
        self.name = name


class VirtualSD:
    def __init__(self):
        self.current_file = None
        self.file_position = 0
        self.from_sd = False
        self.active = False
        self._sd_line_counter = 0
        self.last_flushed_line_num = 0

    def is_cmd_from_sd(self):
        return self.from_sd

    def is_active(self):
        return self.active


class Probe:
    def __init__(self, printer):
        self.printer = printer
        self.last_z_result = 0.
        self.next = []

    def get_status(self, eventtime):
        return {'last_z_result': self.last_z_result}

    def probe(self, gcmd):
        z = self.next.pop(0)
        # as upstream's probe.py: a list of ProbeResult (z_offset 0 here)
        self.printer.send_event("probe:update_results", [
            manual_probe.create_probe_result([300., 170., z])])
        self.last_z_result = z


class PrintStats:
    def __init__(self):
        self.state = 'standby'

    def get_status(self, eventtime):
        return {'state': self.state, 'filename': 'part.gcode'}


class WebRequest:
    def __init__(self, script):
        self.script = script

    def get_str(self, name):
        return self.script


class WebHooks:
    def __init__(self, gcode):
        self._endpoints = {
            'gcode/script': lambda wr: gcode.run_script(wr.get_str('script'))}

    def script(self, text):
        self._endpoints['gcode/script'](WebRequest(text))


class Printer:
    command_error = Error
    config_error = Error

    def __init__(self):
        self.reactor = Reactor()
        self.handlers = {}
        self.objects = {}
        self.objects['gcode'] = klipper_gcode.GCodeDispatch(self)
        self.toolhead = self.objects['toolhead'] = Toolhead()
        self.sd = self.objects['virtual_sdcard'] = VirtualSD()
        self.stats = self.objects['print_stats'] = PrintStats()
        self.probe = self.objects['probe'] = Probe(self)
        self.webhooks = self.objects['webhooks'] = WebHooks(self.gcode)

    @property
    def gcode(self):
        return self.objects['gcode']

    def get_reactor(self):
        return self.reactor

    def get_start_args(self):
        return {}

    def get_state_message(self):
        return ("Shutdown", "shutdown")

    def register_event_handler(self, event, callback):
        self.handlers.setdefault(event, []).append(callback)

    def send_event(self, event, *params):
        return [cb(*params) for cb in self.handlers.get(event, [])]

    def lookup_object(self, name, default=Error):
        if name in self.objects:
            return self.objects[name]
        if default is Error:
            raise Error("unknown object %s" % name)
        return default


class Config:
    def __init__(self, printer, values):
        self.printer, self.values = printer, values

    def get_printer(self):
        return self.printer

    def get(self, name, default=None):
        return self.values.get(name, default)

    def getfloat(self, name, default=None, **_limits):
        return float(self.values.get(name, default))

    def getfloatlist(self, name, default=None, count=None):
        values = [float(v) for v in self.values[name].split(',')]
        assert count is None or len(values) == count
        return values

    def get_prefix_options(self, prefix):
        return [k for k in self.values if k.startswith(prefix)]


# The printer's macros (printer.cfg, 2026-11-17), as G-code scripts.
TOOL_MACRO = {
    'T0': ('extruder', "SET_GCODE_OFFSET Y_ADJUST=6 Z_ADJUST=-0.4"
                       " A_ADJUST=-0.4 B_ADJUST=-0.4"),
    'T1': ('extruder1', "SET_GCODE_OFFSET Y_ADJUST=-6 Z_ADJUST=0.4"
                        " A_ADJUST=0.4 B_ADJUST=0.4"),
}


class Machine:
    def __init__(self, journal_values=None, tmpdir=None):
        self.printer = printer = Printer()
        gcode = printer.gcode
        self.gcode_move = printer.objects['gcode_move'] = \
            gcode_move.GCodeMove(Config(printer, {}))
        values = {'tool_offset_extruder1': '0, -6, 0.4, 0.4, 0.4',
                  'path': tmpdir}
        values.update(journal_values or {})
        self.journal = print_journal.PrintJournal(Config(printer, values))
        self.events = []
        write = self.journal.write

        def capture(event):
            self.events.append(event)
            write(event)
        self.journal.write = capture
        for name in TOOL_MACRO:
            gcode.register_command(name, self._tool_macro(name))
        gcode.register_command('ACTIVATE_EXTRUDER', self.activate)
        gcode.register_command('PROBE', printer.probe.probe)
        gcode.register_command('Z_TILT_ADJUST', self.z_tilt)
        gcode.register_command('CALIBRATE_Z_OFFSET', self.calibrate_stale)
        gcode.register_command('CALIBRATE_FIXED', self.calibrate_fixed)
        gcode.register_command('_APPLY_Z_OFFSET', self.apply_z_offset)
        printer.send_event("klippy:ready")

    # macros
    def _tool_macro(self, name):
        extruder, offset = TOOL_MACRO[name]

        def macro(gcmd):
            if self.printer.toolhead.extruder.name != extruder:
                self.run("ACTIVATE_EXTRUDER EXTRUDER=%s\n%s"
                         % (extruder, offset))
        return macro

    def activate(self, gcmd):
        self.printer.toolhead.extruder = Extruder(gcmd.get('EXTRUDER'))

    def z_tilt(self, gcmd):
        # The port's z_tilt.py: each bed axis' offset is shifted by the
        # distance that axis moved, so offsets it does not own survive.
        for axis, delta in ((2, 0.), (3, 0.012), (4, -0.008)):
            self.gcode_move.base_position[axis] += delta
            self.gcode_move.homing_position[axis] += delta

    def calibrate_stale(self, gcmd):
        # The old macro: its template read last_z_result before PROBE ran.
        z = self.printer.probe.last_z_result
        self.run("PROBE\nSET_GCODE_OFFSET Z_ADJUST=%f A_ADJUST=%f B_ADJUST=%f"
                 % (z, z, z))

    def calibrate_fixed(self, gcmd):
        self.run("PROBE\n_APPLY_Z_OFFSET")

    def apply_z_offset(self, gcmd):
        z = self.printer.probe.last_z_result
        self.run("SET_GCODE_OFFSET Z_ADJUST=%f A_ADJUST=%f B_ADJUST=%f"
                 % (z, z, z))

    # drivers
    def run(self, script):
        self.printer.gcode.run_script_from_command(script)

    def from_file(self, line_num, script):
        sd = self.printer.sd
        sd.from_sd = True
        sd._sd_line_counter = line_num
        try:
            self.printer.gcode.run_script(script)
        finally:
            sd.from_sd = False

    def console(self, script):
        self.printer.webhooks.script(script)

    def of(self, ev, **match):
        return [e for e in self.events if e['ev'] == ev
                and all(e.get(k) == v for k, v in match.items())]

    def warnings(self):
        return [e['message'] for e in self.of('warning')]


class JournalTest(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.addCleanup(self.tmp.cleanup)

    def machine(self, **values):
        m = Machine(values, self.tmp.name)
        self.addCleanup(m.printer.send_event, "klippy:disconnect")
        return m

    def printing(self, m, path='part.gcode'):
        sd = m.printer.sd
        sd.current_file = SDFile(path)
        sd.active = True
        m.printer.stats.state = 'printing'

    def assertOffset(self, m, expected):
        got = m.gcode_move.homing_position[:5]
        for g, e in zip(got, expected):
            self.assertAlmostEqual(g, e, places=6)

    def test_session_and_file(self):
        m = self.machine()
        session = m.of('session')[0]
        self.assertEqual(session['tool_offsets']['T1'],
                         [0., -6., 0.4, 0.4, 0.4])
        self.assertIn('SET_GCODE_OFFSET', session['tracked'])
        self.assertIn('T1', session['tracked'])
        files = [f for f in os.listdir(self.tmp.name)
                 if f.startswith('journal-')]
        self.assertEqual(len(files), 1)
        with open(os.path.join(self.tmp.name, files[0])) as f:
            self.assertEqual(json.loads(f.readline())['ev'], 'session')

    def test_tool_change_from_file(self):
        m = self.machine()
        self.printing(m)
        m.from_file(25271, "T1")
        self.assertOffset(m, [0, -6, 0.4, 0.4, 0.4])
        t1 = m.of('cmd', cmd='T1')[0]
        self.assertEqual((t1['src'], t1['line'], t1['tool'],
                          t1['tool_after']), ('file', 25271, 'T0', 'T1'))
        self.assertEqual(t1['offset_delta'], [0, -6, 0.4, 0.4, 0.4])
        inner = m.of('cmd', cmd='SET_GCODE_OFFSET')[0]
        self.assertEqual((inner['via'], inner['src']), (['T1'], 'file'))
        self.assertEqual(m.warnings(), [])
        m.from_file(25791, "T0")
        self.assertOffset(m, [0, 0, 0, 0, 0])
        self.assertEqual(m.warnings(), [])

    def test_tool_offset_mismatch(self):
        m = self.machine(tool_offset_extruder1='0, -6, 0.8, 0.8, 0.8')
        m.from_file(10, "T1")
        [w] = m.of('warning')
        self.assertIn('T0 -> T1', w['message'])
        self.assertEqual(w['error'], [0, 0, -0.4, -0.4, -0.4])

    def test_console_babystep_while_printing(self):
        m = self.machine()
        self.printing(m)
        sd = m.printer.sd
        sd._sd_line_counter, sd.file_position = 24870, 612345
        sd.last_flushed_line_num = 24790
        m.console("SET_GCODE_OFFSET Z_ADJUST=-0.1 A_ADJUST=-0.1"
                  " B_ADJUST=-0.1 MOVE=1")
        api = m.of('api')[0]
        self.assertEqual((api['src'], api['next_line'], api['byte'],
                          api['flushed_line']), ('api', 24871, 612345, 24790))
        self.assertTrue(api['script'].startswith('SET_GCODE_OFFSET'))
        cmd = m.of('cmd', cmd='SET_GCODE_OFFSET')[0]
        self.assertEqual(cmd['src'], 'api')
        self.assertEqual(cmd['next_line'], 24871)
        self.assertEqual(cmd['offset_delta'], [0, 0, -0.1, -0.1, -0.1])
        self.assertEqual(m.warnings(), [])

    def test_next_line_when_paused_is_counted_from_the_file(self):
        m = self.machine()
        path = os.path.join(self.tmp.name, 'part.gcode')
        with open(path, 'w', newline='\n') as f:
            f.write("G1 X1\nG1 X2\nG1 X3\n")
        sd = m.printer.sd
        sd.current_file = SDFile(path)
        sd.file_position = len("G1 X1\nG1 X2\n")     # after M26: line 3
        sd._sd_line_counter = 99                     # stale while paused
        m.console("G1 Z60 A60 B60")
        self.assertEqual(m.of('api')[0]['next_line'], 3)

    def test_stale_calibrate_is_flagged(self):
        m = self.machine()
        m.printer.probe.last_z_result = 0.0227       # previous run
        m.printer.probe.next = [0.025]
        m.run("CALIBRATE_Z_OFFSET")
        [w] = m.of('warning')
        self.assertIn('stale', w['message'])
        self.assertEqual(w['measured'], 0.025)
        self.assertEqual(w['applied'], [0.0227] * 3)
        cal = m.of('cmd', cmd='CALIBRATE_Z_OFFSET')[0]
        self.assertEqual(cal['result'], {'last_z_result': 0.025})
        probe = m.of('cmd', cmd='PROBE')[0]
        self.assertEqual(probe['probes'], [[300., 170., 0.025]])
        self.assertEqual(probe['via'], ['CALIBRATE_Z_OFFSET'])

    def test_fixed_calibrate_passes(self):
        m = self.machine(calibrate_command='CALIBRATE_FIXED')
        m.printer.probe.last_z_result = 0.0227
        m.printer.probe.next = [0.025]
        m.run("CALIBRATE_FIXED")
        self.assertOffset(m, [0, 0, 0.025, 0.025, 0.025])
        self.assertEqual(m.warnings(), [])

    def test_z_tilt_with_t1_keeps_its_offset(self):
        # In the port z_tilt shifts the offsets, so T1's survive: no warning,
        # and back on T0 only the levelling remains.
        m = self.machine()
        m.run("T1")
        m.run("Z_TILT_ADJUST")
        self.assertEqual(m.warnings(), [])
        tilt = m.of('cmd', cmd='Z_TILT_ADJUST')[0]
        self.assertEqual(tilt['offset_after'], [0, -6, 0.4, 0.412, 0.392])
        m.run("T0")
        self.assertEqual(m.warnings(), [])
        self.assertOffset(m, [0, 0, 0, 0.012, -0.008])

    def test_z_tilt_with_t0_is_fine(self):
        m = self.machine()
        m.run("Z_TILT_ADJUST")
        self.assertEqual(m.warnings(), [])
        tilt = m.of('cmd', cmd='Z_TILT_ADJUST')[0]
        self.assertEqual(tilt['offset_after'], [0, 0, 0, 0.012, -0.008])

    def test_resume_undoes_babysteps_made_while_paused(self):
        m = self.machine()
        m.run("SAVE_GCODE_STATE NAME=PAUSE_STATE")
        m.console("SET_GCODE_OFFSET Z_ADJUST=0.1 A_ADJUST=0.1 B_ADJUST=0.1")
        m.run("RESTORE_GCODE_STATE NAME=PAUSE_STATE MOVE=0")
        self.assertOffset(m, [0, 0, 0, 0, 0])
        [w] = m.of('warning')
        self.assertIn('undone', w['message'])
        self.assertEqual(w['offset_delta'], [0, 0, -0.1, -0.1, -0.1])

    def test_untracked_offset_change(self):
        m = self.machine()
        m.gcode_move.homing_position[2] = 0.3        # behind the journal
        m.run("M220 S100")
        self.assertIn('outside every tracked command', m.warnings()[0])

    def test_g92_e0_is_not_logged_but_g92_z_is(self):
        m = self.machine()
        m.run("G92 E0")
        self.assertEqual(m.of('cmd', cmd='G92'), [])
        m.run("G92 Z5")
        [g92] = m.of('cmd', cmd='G92')
        self.assertEqual(g92['base_delta'], [0, 0, 45., 0, 0])

    def test_failing_command_is_logged_and_still_fails(self):
        m = self.machine()
        with self.assertRaises(klipper_gcode.CommandError):
            m.run("SET_GCODE_OFFSET Z=abc")
        self.assertIn('error', m.of('cmd', cmd='SET_GCODE_OFFSET')[0])

    def test_a_broken_journal_never_blocks_a_command(self):
        m = self.machine()

        def broken(*args, **kw):
            raise RuntimeError("journal bug")
        m.journal.context = broken
        m.console("SET_GCODE_OFFSET Z_ADJUST=-0.1 A_ADJUST=-0.1"
                  " B_ADJUST=-0.1")
        self.assertOffset(m, [0, 0, -0.1, -0.1, -0.1])

    def test_home_check_and_print_state_events(self):
        m = self.machine()
        m.printer.send_event("home_check:result",
                             {'kind': 'rehome', 'axis': 'Y', 'shift': 0.81})
        self.assertEqual(m.of('home')[0]['shift'], 0.81)
        poll = m.printer.reactor.timers[0]
        poll(100.)
        m.printer.stats.state = 'paused'
        poll(101.)
        self.assertEqual([e['print_state'] for e in m.of('print')],
                         ['standby', 'paused'])


if __name__ == '__main__':
    unittest.main()
