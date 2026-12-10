"""A simulated printer for running BED_JOINT_CALIBRATE without Klipper.

The 'real machine' is the calibration's own forward model with a perturbed
geometry, endstop errors and an uneven bed.  The toolhead checks every
move the command makes: outside probing moves the bed must stay clear of
the nozzle, and every lift must stay inside its rail.

The probe is probe.py's own session code (upstream's SampleAveragingHelper
over DescendToEndstopHelper) over a fake homing module, so the calibration
is tested against the stock samples, tolerance, retract and tilt handling,
and this port's PROBE_TRAVEL_LIMIT override.
"""
import math
import os
import sys
from dataclasses import replace

from support import DEFAULT_SPOTS, NOMINAL, TRUTH as SHARED_TRUTH

from bed_joint_calibrate.geometry import BedModel

# probe.py imports klippy's top-level modules (pins).  The path is taken
# out again so the calibration's fit still runs inline, not in klippy's
# background process.
_KLIPPY = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..',
                       '..', 'klippy')
sys.path.insert(0, _KLIPPY)
try:
    from extras import probe as klipper_probe                 # noqa: E402
finally:
    sys.path.remove(_KLIPPY)

# The nominal geometry's pose centre is the rails' endstops.
ENDSTOPS = (NOMINAL.home_z, NOMINAL.home_a, NOMINAL.home_b)
# The shared true machine, also off in Z joint X and in every depth.
TRUTH = replace(SHARED_TRUTH, x_z=NOMINAL.x_z + 2.0, z_a=NOMINAL.z_a - 0.4,
                z_b=NOMINAL.z_b + 0.3, z_z=NOMINAL.z_z - 0.2)
PROBE_OFFSETS = (2.0, -1.5, 0.7)    # z: bed_z != test_z, as on a real probe
PROBE_NOISE = 0.005
# Travel of each lift rail: position_max - position_min.  The coordinated
# bed homing drives all three from min to max in one interpolated move, so
# each motor's speed is proportional to its own span and unequal spans tilt
# the bed on the way up.
RAIL_SPAN = 529.0
MIN_CLEARANCE = 0.4         # mm the bed must keep from the nozzle
CLEARANCE_SLACK = 0.5       # tilt changes make the gap mildly nonlinear
# The first home-pose touch fires at commanded Z = +1.3, while the
# command's expected_trigger_z default is 0: its datum bootstrap is 1.3 mm
# off, which exercises the first-contact refinement.
FIRST_TRIGGER_Z = 1.3


def flatness(qx, qy):
    """Bed unevenness in the bed frame: a 60 um saddle."""
    return 0.06 * ((qx - 300) / 300) * ((qy - 150) / 150)


class Machine:
    """The true bed: where its surface is for any toolhead state."""

    def __init__(self, truth=TRUTH):
        self.model = BedModel(truth)
        nominal = BedModel(NOMINAL)
        first = nominal.spot_xy(nominal.pose(*ENDSTOPS), *DEFAULT_SPOTS[0])
        home = [first[0] - PROBE_OFFSETS[0], first[1] - PROBE_OFFSETS[1]] \
            + list(ENDSTOPS)
        self.trigger_height = (ENDSTOPS[0] + self.surface_height(home)
                               - FIRST_TRIGGER_Z)

    def surface_height(self, position):
        """World height of the surface under the probe tip."""
        x = position[0] + PROBE_OFFSETS[0]
        y = position[1] + PROBE_OFFSETS[1]
        pose = self.model.pose(position[2], position[3], position[4])
        return pose.surface_height(x, y, flatness)

    def gap(self, position):
        """Clearance between the probe trigger height and the bed."""
        return self.trigger_height - self.surface_height(position)


class CommandError(Exception):
    pass


_REQUIRED = object()


class FakeGcmd:
    error = CommandError

    def __init__(self, params=None):
        self.params = dict(params or {})
        self.lines = []

    def _get(self, name, default, parse):
        value = self.params.get(name, default)
        if value is _REQUIRED:
            raise CommandError("Error on '%s': missing" % name)
        return value if value is None else parse(value)

    def get(self, name, default=_REQUIRED, **_limits):
        return self._get(name, default, str)

    def get_int(self, name, default=_REQUIRED, **_limits):
        return self._get(name, default, int)

    def get_float(self, name, default=_REQUIRED, **_limits):
        return self._get(name, default, float)

    def get_command_parameters(self):
        return dict(self.params)

    def get_command(self):
        return 'PROBE'

    def respond_info(self, message, log=True):
        self.lines.append(message)

    @property
    def text(self):
        return "\n".join(self.lines)


class FakeHomingInfo:
    def __init__(self, position_endstop):
        self.position_endstop = position_endstop


class FakeStepper:
    def get_rotation_distance(self):
        return (8.0, 200)


class FakeRail:
    def __init__(self, low, high, endstop=None):
        self._range = (low, high)
        self._endstop = endstop

    def get_range(self):
        return self._range

    def get_homing_info(self):
        return FakeHomingInfo(self._endstop)

    def get_steppers(self):
        return [FakeStepper()]


# The baseline flavour's roster; 'xyzabr' is cartesianxy3zr, which adds a
# rotary axis after the lifts.
BASELINE_ROSTER = 'xyzab'
ROTARY_RAIL = (-360., 360., 0.)


class FakeKinematics:
    """X, Y and the three lifts.  The lifts need generous negative travel
    for tilted probing.  A longer roster adds a rail per extra axis, as a
    flavour with a rotary axis does."""

    def __init__(self, lift_min=-150.0, roster=BASELINE_ROSTER):
        self.probing = False
        self.rails = [FakeRail(-40., 660.), FakeRail(-100., 300.)] + [
            FakeRail(lift_min, endstop, endstop) for endstop in ENDSTOPS]
        self.rails += [FakeRail(*ROTARY_RAIL)
                       for _ in roster[len(self.rails):]]

    def set_probing(self, flag):
        self.probing = flag

    def get_bed_axes(self):
        return [2, 3, 4]


class FakeToolhead:
    def __init__(self, machine, lift_min=-150.0, roster=BASELINE_ROSTER):
        self.machine = machine
        self.roster = roster
        # Just homed: the bed fully dropped at the endstops.  Any axis the
        # flavour adds beyond the lifts starts at its zero, then the
        # extruder.
        self.position = ([300.0, 150.0] + list(ENDSTOPS)
                         + [0.0] * (len(roster) - 5) + [0.0])
        self.kinematics = FakeKinematics(lift_min, roster)
        self.homed_axes = roster
        self.clearance_violations = []
        self.moves = 0
        self.xy_moves = []      # (from, to, bed-to-nozzle gap) per X/Y move
        self.dwells = []        # (seconds, position) per dwell

    def get_position(self):
        return list(self.position)

    def get_kinematics(self):
        return self.kinematics

    def get_axis_names(self):
        return self.roster

    def get_axis_count(self):
        return len(self.roster)

    def get_status(self, eventtime):
        return {'homed_axes': self.homed_axes}

    def get_last_move_time(self):
        return 0.0

    def dwell(self, seconds):
        self.dwells.append((seconds, list(self.position)))

    def manual_move(self, coord, speed):
        assert speed > 0.0
        self.moves += 1
        target = list(self.position)
        for axis, value in enumerate(coord):
            if value is not None:
                target[axis] = value
        if target[:2] != self.position[:2]:
            self.xy_moves.append((tuple(self.position[:2]),
                                  tuple(target[:2]),
                                  self.machine.gap(self.position)))
        for axis in (2, 3, 4):
            low, high = self.kinematics.rails[axis].get_range()
            if not low - 1e-9 <= target[axis] <= high + 1e-9:
                raise CommandError("Move out of range: axis %d %.3f"
                                   % (axis, target[axis]))
        if not self.kinematics.probing:
            # A probing move is the one move meant to end at contact.
            self._check_clearance(target)
        self.position = target

    def _check_clearance(self, target):
        """A move may start at contact (the retract after a trigger) but
        must end clear and never dip below its endpoints."""
        start_gap = self.machine.gap(self.position)
        end_gap = self.machine.gap(target)
        if end_gap < MIN_CLEARANCE:
            self.clearance_violations.append(
                "move ends at gap %.3f mm" % end_gap)
        floor = min(start_gap, end_gap) - CLEARANCE_SLACK
        for t in (0.25, 0.5, 0.75):
            middle = [a + t * (b - a)
                      for a, b in zip(self.position, target)]
            if self.machine.gap(middle) < floor:
                self.clearance_violations.append("gap dips mid-move")


class FakeMcuProbe:
    """settling: how many QUERY_PROBE-style queries still read triggered
    (a probe that has not settled yet).  queries counts them all."""

    def __init__(self):
        self.open_sessions = 0
        self.settling = 0
        self.queries = 0

    def query_endstop(self, print_time):
        self.queries += 1
        if self.settling > 0:
            self.settling -= 1
            return True
        return False

    def multi_probe_begin(self):
        self.open_sessions += 1

    def multi_probe_end(self):
        self.open_sessions -= 1


PROBE_CONFIG = {'speed': 3.0, 'lift_speed': 8.0, 'samples': 2,
                'sample_retract_dist': 1.0, 'samples_tolerance': 0.100,
                'samples_tolerance_retries': 1}


class FakeProbeConfig:
    """Just enough config for probe.py's helpers."""

    def __init__(self, printer, values):
        self.printer = printer
        self.values = values

    def get_printer(self):
        return self.printer

    def getfloat(self, name, default=None, **_limits):
        return float(self.values.get(name, default))

    def getint(self, name, default=None, **_limits):
        return int(self.values.get(name, default))

    def getchoice(self, name, choices, default=None):
        return self.values.get(name, default)


class FakeOffsets:
    def get_offsets(self, gcmd=None):
        return PROBE_OFFSETS


class FakeHwSession:
    """ProbeEndstopWrapper's session over the real DescendToEndstopHelper,
    without the pin and the activate/deactivate scripts."""

    def __init__(self, mcu_probe, descend):
        self.mcu_probe, self.descend = mcu_probe, descend

    def start_probe_session(self, gcmd):
        self.mcu_probe.multi_probe_begin()
        self.descend.clear_trigger_positions()
        return self

    def run_probe(self, gcmd):
        self.descend.descend_until_trigger(gcmd)

    def pull_probed_results(self):
        return self.descend.pull_trigger_positions()

    def end_probe_session(self):
        self.descend.clear_trigger_positions()
        self.mcu_probe.multi_probe_end()


class FakeProbe:
    """[probe]: probe.py's session helpers; only the hardware is fake."""

    def __init__(self, printer, values=PROBE_CONFIG):
        self.mcu_probe = FakeMcuProbe()
        config = FakeProbeConfig(printer, values)
        self.param_helper = klipper_probe.ProbeParameterHelper(config)
        # DescendToEndstopHelper without its stepper registration.
        descend = object.__new__(klipper_probe.DescendToEndstopHelper)
        descend.printer = printer
        descend.mcu_probe = self.mcu_probe
        descend.probe_offsets = FakeOffsets()
        descend.param_helper = self.param_helper
        descend.always_check_movement = False
        descend.z_min_position = printer.toolhead.kinematics.rails[2] \
            .get_range()[0]
        descend.probe_travel_limit = -1.5
        descend.results = []
        hw = FakeHwSession(self.mcu_probe, descend)
        self.session = klipper_probe.SampleAveragingHelper(
            config, self.param_helper, hw.start_probe_session)

    def get_probe_params(self, gcmd=None):
        return self.param_helper.get_probe_params(gcmd)

    def get_offsets(self):
        return PROBE_OFFSETS

    def start_probe_session(self, gcmd):
        return self.session.start_probe_session(gcmd)


class FakeHoming:
    """probing_move physics: the lifts rise together until contact."""

    def __init__(self, toolhead, noise=PROBE_NOISE):
        self.toolhead = toolhead
        self.noise = noise
        self._count = 0
        self.probing_moves = 0
        self.targets = []
        # Probing moves (by number, from 1) at which the probe already
        # reads triggered: "Probe triggered prior to movement".
        self.early_triggers = set()
        # {probing move number: error message} for other failures.
        self.failures = {}

    def check_probe_first_home(self, gcmd):
        return False

    def probing_move(self, mcu_probe, target, speed, check_movement=True):
        self.probing_moves += 1
        self.targets.append(list(target))
        # Klipper checks the whole move's target against the rails first.
        for axis in (2, 3, 4):
            low, high = self.toolhead.kinematics.rails[axis].get_range()
            if not low <= target[axis] <= high:
                raise CommandError("Move out of range: axis %d %.6f"
                                   % (axis, target[axis]))
        if self.probing_moves in self.early_triggers:
            raise CommandError("Probe triggered prior to movement")
        if self.probing_moves in self.failures:
            raise CommandError(self.failures[self.probing_moves])
        current = self.toolhead.get_position()
        deltas = [current[axis] - target[axis] for axis in (2, 3, 4)]
        if max(deltas) - min(deltas) > 1e-9:
            raise AssertionError("probing move does not preserve the tilt")
        travel = deltas[0]
        if travel <= 0.0:
            raise AssertionError("probing move must raise the bed")
        # Deterministic pseudo-noise of +-noise amplitude.
        self._count += 1
        jitter = self.noise * math.sin(1e4 * self._count)
        rise = self.toolhead.machine.gap(current) + jitter
        if rise <= 0.0:
            raise CommandError("Probe triggered prior to movement")
        if rise > travel:
            raise CommandError("No trigger within the probing move")
        triggered = list(current)
        for axis in (2, 3, 4):
            triggered[axis] -= rise
        self.toolhead.position = triggered
        return triggered


class FakeConfigfile:
    def __init__(self):
        self.settings = {
            'bed_joint_carriages': {'a_joint_home_x': '-23',
                                'b_joint_home_x': '623'},
            'z_tilt': {'z_positions': '...'},
            'cartesianxy3zsafety': {},
            # Rails as the machine has them: homed to the switch at the
            # top, with position_min giving the probe its headroom below.
            # All three spans are equal, which is what the coordinated bed
            # homing interpolates against.
            'stepper_z': {'position_endstop': ENDSTOPS[0],
                          'position_max': ENDSTOPS[0],
                          'position_min': ENDSTOPS[0] - RAIL_SPAN},
            'stepper_a': {'position_endstop': ENDSTOPS[1],
                          'position_max': ENDSTOPS[1],
                          'position_min': ENDSTOPS[1] - RAIL_SPAN},
            'stepper_b': {'position_endstop': ENDSTOPS[2],
                          'position_max': ENDSTOPS[2],
                          'position_min': ENDSTOPS[2] - RAIL_SPAN},
        }
        self.staged = {}

    def get_status(self, eventtime):
        return {'settings': self.settings}

    def set(self, section, option, value):
        self.staged[(section, option)] = value


class FakeReactor:
    def monotonic(self):
        return 0.0


class FakePrinter:
    """Also stands in for the gcode object."""

    command_error = CommandError

    def __init__(self, lift_min=-150.0, roster=BASELINE_ROSTER):
        self.toolhead = FakeToolhead(Machine(), lift_min, roster)
        self.toolhead.printer = self
        self.configfile = FakeConfigfile()
        self.objects = {'toolhead': self.toolhead,
                        'homing': FakeHoming(self.toolhead),
                        'configfile': self.configfile, 'gcode': self}
        self.commands = {}
        self.probe = self.objects['probe'] = FakeProbe(self)

    @property
    def command(self):
        return self.commands['BED_JOINT_CALIBRATE']

    def register_command(self, name, handler, desc=None):
        self.commands[name] = handler

    def respond_info(self, message, log=True):
        pass

    def create_gcode_command(self, command, commandline, params):
        return FakeGcmd(params)

    def register_event_handler(self, event, callback):
        pass

    def send_event(self, event, *params):
        return []

    def lookup_object(self, name, default=CommandError):
        if name in self.objects:
            return self.objects[name]
        if default is CommandError:
            raise CommandError("unknown object %s" % name)
        return default

    def get_reactor(self):
        return FakeReactor()


class FakeConfig:
    error = CommandError

    def __init__(self, printer, values):
        self.printer = printer
        self.values = values

    def get_printer(self):
        return self.printer

    def get_name(self):
        return 'bed_joint_calibrate'

    def get(self, name, default=None):
        return self.values.get(name, default)

    def getfloat(self, name, default=None, above=None, minval=None,
                 maxval=None):
        value = self.values.get(name, default)
        return None if value is None else float(value)

    def getint(self, name, default=None, minval=None):
        return int(self.values.get(name, default))

    def getboolean(self, name, default=None):
        value = self.values.get(name, default)
        return value if isinstance(value, bool) else str(value).lower() in (
            '1', 'true')

    def getchoice(self, name, choices, default=None):
        return choices[self.values.get(name, default)]
