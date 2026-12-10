"""[home_check]: HOME_CHECK touches and the re-home shift on every G28.

The carriage is a fake with a switch at a known physical place; the toolhead
keeps a mapping between the coordinates it reports and the physical position,
so set_position() changes only the coordinates, exactly as in Klipper.
"""
import os
import sys
import unittest

_KLIPPY = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..',
                       '..', 'klippy')
sys.path.insert(0, _KLIPPY)
try:
    from extras import home_check                             # noqa: E402
finally:
    sys.path.remove(_KLIPPY)


class Error(Exception):
    pass


class HomingInfo:
    def __init__(self, position_endstop, positive_dir):
        self.position_endstop = position_endstop
        self.positive_dir = positive_dir


class Stepper:
    """mcu position <-> coordinate as in stepper.py."""

    def __init__(self, name, step_dist=0.0125):
        self.name, self.step_dist, self.offset = name, step_dist, 0.
        self.mcu = 0

    def get_name(self):
        return self.name

    def get_step_dist(self):
        return self.step_dist

    def get_mcu_position(self):
        return self.mcu

    def mcu_to_commanded_position(self, mcu_pos):
        return mcu_pos * self.step_dist - self.offset

    def set_coord(self, coord):
        """set_position: keep the mcu count, move the offset."""
        self.offset = self.mcu * self.step_dist - coord


class Rail:
    def __init__(self, stepper, position_endstop, positive_dir):
        self.stepper = stepper
        self.info = HomingInfo(position_endstop, positive_dir)
        self.endstop = object()

    def get_steppers(self):
        return [self.stepper]

    def get_homing_info(self):
        return self.info

    def get_endstops(self):
        return [(self.endstop, 'x')]


class Kinematics:
    def __init__(self, rails):
        self.rails = rails

    def get_bed_axes(self):
        return [2, 3, 4]


class Toolhead:
    """Reported coordinate = physical + mapping[axis]."""

    def __init__(self, kin):
        self.kin = kin
        self.physical = [300., 150., 350., 350., 350., 0.]
        self.mapping = [0.] * 6
        self.moves = []
        self.homed = 'xyzab'

    def get_position(self):
        return [p + m for p, m in zip(self.physical, self.mapping)]

    def set_position(self, pos):
        self.mapping = [r - p for r, p in zip(pos, self.physical)]

    def manual_move(self, coord, speed):
        for axis, value in enumerate(coord):
            if value is not None:
                self.physical[axis] = value - self.mapping[axis]
        self.moves.append(self.get_position()[:2])

    def get_kinematics(self):
        return self.kin

    def get_axis_names(self):
        return 'xyzab'

    def get_status(self, eventtime):
        return {'homed_axes': self.homed}


class Reactor:
    def monotonic(self):
        return 0.


class SD:
    def __init__(self):
        self.active = self.from_file = False

    def is_active(self):
        return self.active

    def is_cmd_from_sd(self):
        return self.from_file


class Gcode:
    def __init__(self):
        self.commands, self.lines, self.scripts = {}, [], []
        self.toolhead = None

    def run_script_from_command(self, script):
        self.scripts.append(script)
        if script.split()[0] == 'G28':
            # REHOME_XY must never come this way.  On a machine with
            # [homing_override] the G28 COMMAND is replaced wholesale,
            # and the override is all-or-nothing: naming one axis still
            # runs the whole script, which on TurnRot disables the
            # rotary stepper, homes every axis, prompts the operator and
            # PAUSEs the print file.  Homing goes through [homing].
            raise AssertionError(
                "sent %r as a g-code command instead of calling"
                " homing.home_axes()" % (script,))


    def register_command(self, name, func, desc=None):
        self.commands[name] = func

    def respond_info(self, msg, log=True):
        self.lines.append(msg)


class Homing:
    """Stands in for [homing]'s PrinterHoming.home_axes()."""

    def __init__(self, printer):
        self.printer = printer
        self.calls = []            # (axis indices, bed position at the time)

    def home_axes(self, axes=None):
        th = self.printer.toolhead
        if axes is None:
            axes = list(range(5))
        self.calls.append((list(axes), th.get_position()[2:5]))
        for axis in axes:
            if axis < 2:
                th.physical[axis] = [-33.55, -95.65][axis]
                th.mapping[axis] = 0.


class GcodeMove:
    def __init__(self):
        self.resets = 0

    def reset_last_position(self):
        self.resets += 1


class Gcmd:
    error = Error

    def __init__(self, gcode, **params):
        self.gcode, self.params = gcode, params

    def get(self, name, default=None):
        return self.params.get(name, default)

    def get_int(self, name, default=None, **_limits):
        return int(self.params.get(name, default))

    def get_float(self, name, default=None, **_limits):
        return float(self.params.get(name, default))

    def respond_info(self, msg):
        self.gcode.lines.append(msg)


class Printer:
    command_error = Error

    def __init__(self, kin):
        self.handlers = {}
        self.events = []
        self.toolhead = Toolhead(kin)
        self.sd = SD()
        self.gcode = Gcode()
        self.gcode.toolhead = self.toolhead
        self.gcode_move = GcodeMove()
        self.homing = Homing(self)
        self.objects = {'toolhead': self.toolhead, 'gcode': self.gcode,
                        'virtual_sdcard': self.sd,
                        'gcode_move': self.gcode_move,
                        'homing': self.homing}

    def get_reactor(self):
        return Reactor()

    def register_event_handler(self, event, callback):
        self.handlers.setdefault(event, []).append(callback)

    def send_event(self, event, *params):
        self.events.append((event, params))
        for cb in self.handlers.get(event, []):
            cb(*params)

    def lookup_object(self, name, default=Error):
        if name in self.objects:
            return self.objects[name]
        if default is Error:
            raise Error(name)
        return default


class Config:
    def __init__(self, printer):
        self.printer = printer

    def get_printer(self):
        return self.printer

    def getfloat(self, name, default=None, **_limits):
        return default

    def get(self, name, default=None):
        return default

    def has_section(self, name):
        return name in ('stepper_x', 'stepper_y')

    def getsection(self, name):
        return StepperSection()


class StepperSection:
    def getint(self, name, default=None, note_valid=True):
        return 16 if name == 'microsteps' else default


class FakeHomeCheck(home_check.HomeCheck):
    """The switch sits at a physical position per axis."""
    switch = {}

    def _probing_move(self, endstops, target, speed):
        th = self.printer.lookup_object('toolhead')
        for axis in (0, 1):
            here, goal = th.get_position()[axis], target[axis]
            if here == goal:
                continue
            s = self.switch[axis] + th.mapping[axis]   # reported coordinate
            if not min(here, goal) <= s <= max(here, goal):
                th.manual_move([goal if a == axis else None
                                for a in range(5)], speed)
                raise Error("No trigger on x after full movement")
            th.manual_move([s if a == axis else None for a in range(5)],
                           speed)
            pos = th.get_position()
            return pos
        raise Error("not a single-axis move")


def make(x_endstop=-33.55, y_endstop=-95.65, dc=False):
    rails = [Rail(Stepper('stepper_x'), x_endstop, False),
             Rail(Stepper('stepper_y'), y_endstop, False)]
    printer = Printer(Kinematics(rails))
    check = FakeHomeCheck(Config(printer))
    check.switch = {0: x_endstop, 1: y_endstop}
    return printer, check, rails


class HomeCheckTest(unittest.TestCase):
    def run_check(self, printer, check, **params):
        check.cmd_HOME_CHECK(Gcmd(printer.gcode, **params))
        return check.last[params['AXIS']]

    def test_switch_where_expected(self):
        printer, check, _ = make()
        result = self.run_check(printer, check, AXIS='Y')
        self.assertAlmostEqual(result['mean'], 0.)
        th = printer.toolhead
        self.assertEqual(th.mapping, [0.] * 6)       # coordinates restored
        self.assertEqual(th.get_position()[:2], [300., 150.])  # back home

    def test_y_off_by_lost_steps(self):
        printer, check, _ = make()
        # The machine believes Y is 0.8 mm larger than it is: the switch
        # triggers at the believed -95.65 + 0.8.
        printer.toolhead.mapping[1] = 0.8
        printer.toolhead.physical[1] -= 0.8
        result = self.run_check(printer, check, AXIS='Y', SAMPLES=3)
        self.assertAlmostEqual(result['mean'], 0.8, places=9)
        self.assertAlmostEqual(result['range'], 0., places=9)
        self.assertEqual(len(result['samples']), 3)
        self.assertAlmostEqual(printer.toolhead.mapping[1], 0.8)
        self.assertIn('home_check:result', [e for e, _ in printer.events])
        self.assertAlmostEqual(result['full_steps'], 4.)
        self.assertAlmostEqual(result['microsteps'], 64.)
        self.assertIn('+4.00 full steps', printer.gcode.lines[-1])
        self.assertIn('likely lost steps', printer.gcode.lines[-1])

    def test_small_offset_is_repeatability(self):
        printer, check, _ = make()
        check.switch[0] = -33.55 - 0.025         # 2 microsteps
        result = self.run_check(printer, check, AXIS='X')
        self.assertAlmostEqual(result['full_steps'], -0.12)
        self.assertIn('switch repeatability', printer.gcode.lines[-1])

    def test_runs_from_the_print_file(self):
        printer, check, _ = make()
        printer.sd.active = printer.sd.from_file = True
        result = self.run_check(printer, check, AXIS='X')
        self.assertAlmostEqual(result['mean'], 0.)
        self.assertEqual(printer.toolhead.mapping, [0.] * 6)

    def test_switch_past_the_endstop_position(self):
        printer, check, _ = make()
        check.switch[0] = -33.55 - 1.5          # within the 2 mm overtravel
        result = self.run_check(printer, check, AXIS='X')
        self.assertAlmostEqual(result['mean'], -1.5)
        self.assertEqual(printer.toolhead.mapping, [0.] * 6)

    def test_positive_direction_endstop(self):
        printer, check, rails = make()
        rails[0].info = HomingInfo(655.15, True)    # dual carriage at X max
        check.switch[0] = 655.15 - 0.2
        printer.toolhead.physical[0] = 600.
        result = self.run_check(printer, check, AXIS='X')
        self.assertAlmostEqual(result['mean'], -0.2)
        self.assertEqual(printer.toolhead.mapping, [0.] * 6)

    def test_no_trigger_restores_the_coordinates(self):
        printer, check, _ = make()
        check.switch[1] = -95.65 - 3.            # past the overtravel
        with self.assertRaises(Error) as cm:
            self.run_check(printer, check, AXIS='Y')
        self.assertIn('not within', str(cm.exception))
        self.assertEqual(printer.toolhead.mapping, [0.] * 6)

    def test_refuses_with_the_bed_up(self):
        printer, check, _ = make()
        printer.toolhead.physical[3] = 120.
        with self.assertRaises(Error) as cm:
            self.run_check(printer, check, AXIS='X')
        self.assertIn('lower the bed', str(cm.exception))
        self.assertEqual(printer.toolhead.moves, [])

    def test_refuses_while_printing_or_unhomed(self):
        printer, check, _ = make()
        printer.sd.active = True
        with self.assertRaises(Error):
            self.run_check(printer, check, AXIS='X')
        printer.sd.active = False
        printer.toolhead.homed = 'zab'
        with self.assertRaises(Error):
            self.run_check(printer, check, AXIS='X')
        self.assertEqual(printer.toolhead.moves, [])


class RehomeXYTest(unittest.TestCase):
    def test_lost_y_steps_are_gone_and_position_kept(self):
        printer, check, _ = make()
        th = printer.toolhead
        th.physical = [210., 140., 92., 92., 92., 0.]
        # 12 mm of Y lost: the machine believes Y is 12 mm larger.
        th.mapping[1] = 12.
        th.physical[1] -= 12.
        believed = th.get_position()
        check.cmd_REHOME_XY(Gcmd(printer.gcode))
        # X and Y by index, and nothing else - and the bed was already
        # down when the homing ran.
        self.assertEqual(printer.homing.calls,
                         [([0, 1], [350., 350., 350.])])
        self.assertEqual(th.mapping[:2], [0., 0.])
        # the nozzle is now physically where the file thought it was
        self.assertEqual(th.physical[:5], believed[:5])
        self.assertEqual(printer.gcode_move.resets, 1)

    def test_bed_above_park_stays(self):
        printer, check, _ = make()
        th = printer.toolhead
        th.physical = [210., 140., 92., 400., 92., 0.]
        check.cmd_REHOME_XY(Gcmd(printer.gcode, AXES='Y'))
        self.assertEqual(printer.homing.calls,
                         [([1], [350., 400., 350.])])
        self.assertEqual(th.physical[:5], [210., 140., 92., 400., 92.])

    def test_dual_carriage_state_is_restored(self):
        # G28 X ends with carriage 0 active whatever was printing: the
        # active carriage (T1's, say) must be put back before moving back.
        printer, check, _ = make()
        printer.toolhead.kin.dc_module = object()
        check.cmd_REHOME_XY(Gcmd(printer.gcode))
        self.assertEqual(printer.gcode.scripts, [
            'SAVE_DUAL_CARRIAGE_STATE NAME=rehome_xy',
            'RESTORE_DUAL_CARRIAGE_STATE NAME=rehome_xy MOVE=0'])
        self.assertEqual(printer.homing.calls[0][0], [0, 1])
        # Y alone does not touch the carriages
        printer.gcode.scripts = []
        check.cmd_REHOME_XY(Gcmd(printer.gcode, AXES='Y'))
        self.assertEqual(printer.gcode.scripts, [])

    def test_the_carriage_goes_back_when_the_homing_fails(self):
        # The restore has to run on the way out of a failed G28 too.
        # Without it a re-home that threw - a switch that did not release,
        # say - would leave carriage 0 active and a T1 print would carry
        # on with T0's carriage.
        printer, check, _ = make()
        printer.toolhead.kin.dc_module = object()

        def failing(axes=None):
            raise Error("endstop still triggered after retract")

        printer.homing.home_axes = failing
        with self.assertRaises(Error):
            check.cmd_REHOME_XY(Gcmd(printer.gcode))
        self.assertEqual(printer.gcode.scripts, [
            'SAVE_DUAL_CARRIAGE_STATE NAME=rehome_xy',
            'RESTORE_DUAL_CARRIAGE_STATE NAME=rehome_xy MOVE=0'])

    def test_homing_does_not_go_through_the_g28_command(self):
        # [homing_override] replaces the G28 COMMAND and is
        # all-or-nothing: naming one axis still runs the whole override
        # script.  On TurnRot that script homes every axis, prompts the
        # operator to mount the rotary guides and then PAUSEs the print
        # file, so a mid-print re-home of X and Y that went via the
        # command would stop the print and wait for a human.
        # REHOME_XY therefore calls homing.home_axes() directly.
        printer, check, _ = make()
        override_ran = []
        printer.gcode.register_command(
            'G28', lambda gcmd: override_ran.append(True))
        check.cmd_REHOME_XY(Gcmd(printer.gcode))
        self.assertEqual(override_ran, [])
        self.assertEqual([c[0] for c in printer.homing.calls], [[0, 1]])
        self.assertEqual(
            [s for s in printer.gcode.scripts if s.startswith('G28')], [])

    def test_refuses_unhomed_and_bad_axes(self):
        printer, check, _ = make()
        printer.toolhead.homed = 'xy'
        with self.assertRaises(Error):
            check.cmd_REHOME_XY(Gcmd(printer.gcode))
        printer.toolhead.homed = 'xyzab'
        with self.assertRaises(Error):
            check.cmd_REHOME_XY(Gcmd(printer.gcode, AXES='Z'))
        self.assertEqual(printer.toolhead.moves, [])


class HomingState:
    def __init__(self, trig):
        self.trig = trig

    def get_trigger_position(self, name):
        return self.trig[name]


class RehomeTest(unittest.TestCase):
    def home(self, printer, rail, trig_mcu, endstop):
        """G28 of one rail: begin event, trigger at trig_mcu, the trigger
        becomes position_endstop, end event."""
        printer.send_event("homing:home_rails_begin", None, [rail])
        stepper = rail.stepper
        stepper.mcu = trig_mcu
        stepper.set_coord(endstop)
        printer.send_event("homing:home_rails_end",
                           HomingState({stepper.name: trig_mcu}), [rail])

    def results(self, printer):
        return [p[0] for e, p in printer.events if e == 'home_check:result']

    def test_shift_since_last_homing(self):
        printer, check, rails = make()
        y = rails[1]
        self.home(printer, y, 1000, -95.65)          # first G28: no shift
        self.assertEqual(self.results(printer), [])
        # 64 steps (0.8 mm) lost: the switch now triggers 64 steps later
        # than the coordinates say.
        self.home(printer, y, 1000 + 64, -95.65)
        [r] = self.results(printer)
        self.assertEqual((r['kind'], r['axis'], r['stepper']),
                         ('rehome', 'Y', 'stepper_y'))
        self.assertAlmostEqual(r['shift'], 0.8)
        self.assertAlmostEqual(r['full_steps'], 4.)
        self.assertIn('off by +0.800', printer.gcode.lines[-1])
        self.assertIn('+4.00 full steps', printer.gcode.lines[-1])

    def test_motors_off_forgets(self):
        printer, check, rails = make()
        self.home(printer, rails[0], 500, -33.55)
        printer.send_event("stepper_enable:motor_off")   # upstream: no argument
        self.home(printer, rails[0], 900, -33.55)
        self.assertEqual(self.results(printer), [])

    def test_failed_homing_is_not_compared(self):
        printer, check, rails = make()
        self.home(printer, rails[0], 500, -33.55)
        printer.send_event("homing:home_rails_begin", None, [rails[0]])
        # ... the homing fails: no end event
        self.home(printer, rails[0], 520, -33.55)
        self.assertEqual(self.results(printer), [])

    def test_small_shift_logged_not_announced(self):
        printer, check, rails = make()
        self.home(printer, rails[0], 500, -33.55)
        self.home(printer, rails[0], 501, -33.55)
        [r] = self.results(printer)
        self.assertAlmostEqual(r['shift'], 0.0125)
        self.assertEqual(printer.gcode.lines, [])


if __name__ == '__main__':
    unittest.main()
