"""[motor_load]: CSV of the TMC drivers' load readings per G-code line."""
import csv
import os
import shutil
import sys
import tempfile
import types
import unittest

_KLIPPY = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..',
                       '..', 'klippy')
sys.path.insert(0, _KLIPPY)
# Only the TMC register tables are needed: stand in for the MCU/serial layer
# (cffi, pyserial, termios) that the driver modules import.
_STUBS = [m for m in ('chelper', 'extras.bus') if m not in sys.modules]
for _m in _STUBS:
    sys.modules[_m] = types.ModuleType(_m)
try:
    from extras import motor_load, tmc, tmc5160, tmc2209     # noqa: E402
finally:
    sys.path.remove(_KLIPPY)
    for _m in _STUBS:
        del sys.modules[_m]


class Error(Exception):
    pass


class McuTmc:
    def __init__(self, fields, regs, fail=False):
        self.fields, self.regs, self.fail = fields, regs, fail
        self.reads = []

    def get_fields(self):
        return self.fields

    def get_register(self, name):
        self.reads.append(name)
        if self.fail:
            raise Error("Unable to read tmc spi")
        return self.regs.get(name, 0)


class Driver:
    def __init__(self, mcu_tmc):
        self.mcu_tmc = mcu_tmc


def tmc5160_driver(sg, cs, pwm_sum, pwm_auto, stealth=0, stst=0, fail=False):
    f = tmc.FieldHelper(tmc5160.Fields)
    drv = f.set_field('sg_result', sg, 0, 'DRV_STATUS')
    drv = f.set_field('cs_actual', cs, drv, 'DRV_STATUS')
    drv = f.set_field('stealth', stealth, drv, 'DRV_STATUS')
    drv = f.set_field('stst', stst, drv, 'DRV_STATUS')
    pwm = f.set_field('pwm_scale_sum', pwm_sum, 0, 'PWM_SCALE')
    pwm = f.set_field('pwm_scale_auto', pwm_auto, pwm, 'PWM_SCALE')
    return Driver(McuTmc(f, {'DRV_STATUS': drv, 'PWM_SCALE': pwm}, fail))


class Reactor:
    NOW, NEVER = 0., 9e99

    def __init__(self):
        self.timers, self.now = [], 100.

    def monotonic(self):
        return self.now

    def register_timer(self, cb, when):
        self.timers.append(cb)
        return cb

    def unregister_timer(self, t):
        self.timers.remove(t)


class File:
    name = '/x/2026-12-04_afo.gcode'


class SD:
    current_file = File()
    last_flushed_line_num = 243990
    _sd_line_counter = 244100


class Stats:
    state = 'standby'

    def get_status(self, now):
        return {'state': self.state}


class Motion:
    def __init__(self, roster='xyzab'):
        # One live coordinate per kinematic axis, then the extruder.
        self.live = tuple([300., 150., 20., 21., 22.]
                          + [45.] * (len(roster) - 5) + [0.])

    def get_status(self, now):
        return {'live_position': self.live}


class Extruder:
    def get_name(self):
        return 'extruder'


class Toolhead:
    def __init__(self, roster='xyzab'):
        self.roster = roster

    def get_extruder(self):
        return Extruder()

    def get_axis_names(self):
        return self.roster


class Gcode:
    def __init__(self):
        self.commands, self.lines = {}, []

    def register_command(self, name, func, desc=None):
        self.commands[name] = func

    def respond_info(self, msg, log=True):
        self.lines.append(msg)


class Printer:
    command_error = Error

    def __init__(self, logdir, drivers, roster='xyzab'):
        self.reactor = Reactor()
        self.handlers = {}
        self.stats = Stats()
        self.gcode = Gcode()
        self.objects = {'gcode': self.gcode, 'print_stats': self.stats,
                        'virtual_sdcard': SD(),
                        'motion_report': Motion(roster),
                        'toolhead': Toolhead(roster)}
        self.objects.update(drivers)
        self.logdir = logdir

    def get_reactor(self):
        return self.reactor

    def get_start_args(self):
        return {'log_file': os.path.join(self.logdir, 'klippy.log')}

    def register_event_handler(self, event, cb):
        self.handlers.setdefault(event, []).append(cb)

    def lookup_object(self, name, default=Error):
        if name in self.objects:
            return self.objects[name]
        if default is Error:
            raise Error(name)
        return default


class Config:
    def __init__(self, printer, **opts):
        self.printer, self.opts = printer, opts

    def get_printer(self):
        return self.printer

    def get(self, name, default=None):
        return self.opts.get(name, default)

    def getfloat(self, name, default=None, minval=None, **_limits):
        value = float(self.opts.get(name, default))
        if minval is not None and value < minval:
            raise Error("%s: %s below minimum %s" % (name, value, minval))
        return value

    def getboolean(self, name, default=None):
        return self.opts.get(name, default)


class Gcmd:
    def __init__(self, gcode, **params):
        self.gcode, self.params = gcode, params

    def get_float(self, name, default=None, minval=None, **_limits):
        v = self.params.get(name, default)
        if v is None:
            return None
        if minval is not None and float(v) < minval:
            raise Error("%s: %s below minimum %s" % (name, v, minval))
        return float(v)

    def respond_info(self, msg):
        self.gcode.lines.append(msg)


class MotorLoadTest(unittest.TestCase):
    def setUp(self):
        self.dir = tempfile.mkdtemp()

    def tearDown(self):
        shutil.rmtree(self.dir)

    def make(self, drivers, roster='xyzab', **opts):
        printer = Printer(self.dir, drivers, roster)
        ml = motor_load.MotorLoad(Config(printer, **opts))
        ml._ready()
        return printer, ml

    def rows(self, ml):
        ml.stop()
        with open(ml.filename) as f:
            return list(csv.DictReader(f))

    def test_position_columns_follow_the_axis_roster(self):
        # The CSV exists to correlate motor load with where the machine
        # was, so a flavour with a rotary axis has to get a column for it
        # rather than have it dropped off the end of the position fields.
        for roster in ('xyzab', 'xyzabr'):
            with self.subTest(roster):
                _printer, ml = self.make({
                    'tmc5160 stepper_x': tmc5160_driver(310, 31, 120, 5)},
                    roster=roster, steppers='stepper_x', auto=False)
                self.assertEqual(ml.columns()[7:7 + len(roster)],
                                 list(roster))
                ml.start()
                ml._sample(0.)
                row = self.rows(ml)[0]
                for axis, value in zip(roster, (300., 150., 20., 21., 22.,
                                                45.)):
                    self.assertEqual(float(row[axis]), value)

    def test_row_per_sample_with_line_and_fields(self):
        printer, ml = self.make({
            'tmc5160 stepper_x': tmc5160_driver(310, 31, 120, 5),
            'tmc5160 stepper_y': tmc5160_driver(12, 31, 200, 40, stealth=1)},
            steppers='stepper_x, stepper_y, stepper_z', auto=False)
        ml.cmd_MOTOR_LOAD_START(Gcmd(printer.gcode, INTERVAL=0.1))
        self.assertTrue(os.path.basename(ml.filename).startswith(
            'motorload-20'))
        nxt = ml._sample(100.)
        self.assertAlmostEqual(nxt, 100.1)
        [row] = self.rows(ml)
        self.assertEqual(row['file'], '2026-12-04_afo.gcode')
        self.assertEqual((row['line_sent'], row['line_read']),
                         ('243990', '244100'))
        self.assertEqual((row['x'], row['a']), ('300.000', '21.000'))
        self.assertEqual((row['x_sg_result'], row['x_cs_actual'],
                          row['x_pwm_scale_sum'], row['x_stealth']),
                         ('310', '31', '120', '0'))
        self.assertEqual((row['y_sg_result'], row['y_pwm_scale_auto'],
                          row['y_stealth']), ('12', '40', '1'))
        self.assertNotIn('z_sg_result', row)            # no driver: skipped

    def test_the_sampling_interval_has_a_floor(self):
        # A sample is a blocking register read per register per driver, on
        # this machine over a bit-banged software SPI bus, inside a reactor
        # timer.  Left to itself the old 0.02 s minimum would spend the
        # print's own event loop on diagnostics.
        driver = {'tmc5160 stepper_x': tmc5160_driver(310, 31, 120, 5)}
        with self.assertRaises(Error):
            self.make(driver, steppers='stepper_x', auto=False,
                      interval=0.02)
        printer, ml = self.make(driver, steppers='stepper_x', auto=False,
                                interval=motor_load.MIN_INTERVAL)
        self.assertEqual(ml.interval, motor_load.MIN_INTERVAL)
        with self.assertRaises(Error):
            ml.cmd_MOTOR_LOAD_START(Gcmd(printer.gcode, INTERVAL=0.05))
        self.assertIsNone(ml.file)

    def test_tmc2209_reads_its_sg_register(self):
        f = tmc.FieldHelper(tmc2209.Fields)
        drv = Driver(McuTmc(f, {'SG_RESULT': 77}))
        printer, ml = self.make({'tmc2209 stepper_u': drv},
                                steppers='stepper_u', auto=False)
        ml.start()
        ml._sample(100.)
        [row] = self.rows(ml)
        self.assertEqual(row['u_sg_result'], '77')
        self.assertIn('SG_RESULT', drv.mcu_tmc.reads)

    def test_auto_follows_the_print(self):
        printer, ml = self.make(
            {'tmc5160 stepper_x': tmc5160_driver(300, 31, 0, 0)},
            steppers='stepper_x')
        watch = printer.reactor.timers[0]
        watch(100.)
        self.assertIsNone(ml.file)                      # standby: nothing
        printer.stats.state = 'printing'
        watch(101.)
        self.assertIsNotNone(ml.file)
        printer.stats.state = 'paused'
        watch(102.)
        self.assertIsNotNone(ml.file)                   # pauses are logged
        printer.stats.state = 'complete'
        watch(103.)
        self.assertIsNone(ml.file)

    def test_read_errors_leave_blanks_then_stop(self):
        printer, ml = self.make(
            {'tmc5160 stepper_x': tmc5160_driver(0, 0, 0, 0, fail=True)},
            steppers='stepper_x', auto=False)
        ml.start()
        self.assertNotEqual(ml._sample(100.), printer.reactor.NEVER)
        for _ in range(10):
            last = ml._sample(100.)
        self.assertEqual(last, printer.reactor.NEVER)
        self.assertIsNone(ml.file)
        self.assertIn('logging stopped', printer.gcode.lines[-1])
        with open(ml.filename) as f:
            rows = list(csv.DictReader(f))
        self.assertEqual(rows[0]['x_sg_result'], '')

    def test_no_driver_refuses(self):
        printer, ml = self.make({}, steppers='stepper_x', auto=False)
        with self.assertRaises(Error):
            ml.start()


if __name__ == '__main__':
    unittest.main()
