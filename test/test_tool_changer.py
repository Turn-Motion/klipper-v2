"""Drive real tool changes through [tool_changer].

The thing being checked is not one function but a path: a tool change
has to end with the right carriage active, the right extruder selected,
and the g-code offset moved by exactly the difference between the two
tools - with everything else that lives in that offset still in place.
So this test runs the real g-code dispatcher, the real gcode_move and
the real tool_changer against a simulated machine: five axes, three bed
motors, and three carriages sharing the X axis.

Four properties are worth a test of their own, because each of them is
a bug the hand-written T0/T1 macros on the machine either have or came
close to having:

  * Offsets are stored absolute and applied as a difference.  A table
    of relative pairwise adjustments needs N*(N-1) entries and drifts
    the moment one is wrong; and because the difference is applied
    through SET_GCODE_OFFSET's *_ADJUST form, a babystep or a z_tilt
    correction already in the offset survives the change.  An absolute
    SET_GCODE_OFFSET Z=<n> would silently discard both.

  * Carriages are named, never numbered.  SET_DUAL_CARRIAGE's
    CARRIAGE=0|1 form only resolves on a machine with exactly two
    carriages, so the third tool is where a numbered macro stops
    working.  Every case here runs with three.

  * The carriage is asserted on every change, even when the extruder is
    already the right one.  That is what repairs the state after a G28
    or a hand-typed SET_DUAL_CARRIAGE, and it is the fix the team made
    by hand on the machine on 2026-12-09.

  * Reselecting the tool that is already loaded changes no offset.  An
    offset applied twice is a drift that nothing else would catch.

No compiler and no printer needed:

    python test/test_tool_changer.py
"""
import sys, os, types, logging, collections

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, '..', 'klippy'))
sys.path.insert(0, os.path.join(HERE, '..', 'klippy', 'extras'))

for _name in ('mcu', 'chelper', 'pins'):
    sys.modules[_name] = types.ModuleType(_name)
sys.modules['chelper'].get_ffi = lambda: (None, None)

import gcode as gcode_mod                               # noqa: E402
from extras import gcode_move as gcode_move_mod         # noqa: E402
from extras import tool_changer as tc_mod               # noqa: E402
from extras import homing as homing_mod                 # noqa: E402

logging.disable(logging.CRITICAL)

FAIL = []


def ok(cond, msg):
    print(("  PASS  " if cond else "  FAIL  ") + msg)
    if not cond:
        FAIL.append(msg)


# Geometry of the production machine, from printer.cfg, plus a third
# carriage so that nothing here can pass by accident on a two-carriage
# special case.
AXIS_NAMES = 'xyzab'
BED_AXES = [2, 3, 4]
BED_MAX = 439.
RAILS = {
    'x': (-32.5, 570.),
    'dual_carriage': (50., 655.15),
    'third_carriage': (50., 700.),
    # The second gantry, for the two-axis tool: its own X, and the two
    # Y carriages that ride the side rails.  The X range mirrors the
    # first gantry's and the Y pair home away from each other, as the
    # machine's own [stepper_y] (endstop at -95.65) and a carriage at
    # the far end (280) do.
    'x2': (-33.55, 570.),
    'y': (-95.65, 280.),
    'y2': (-95.65, 280.),
}
# The two-gantry layout: T0 and T1 are two nozzles on gantry 1, so they
# SHARE its Y carriage; T2 is a whole second gantry, with its own X and
# its own Y.
GANTRY_AXES = collections.OrderedDict(
    [('x', 0), ('dual_carriage', 0), ('x2', 0), ('y', 1), ('y2', 1)])
GANTRY_TOOLS = {
    'tool T0': {'carriage': ['x', 'y'], 'park': [-32.0, -95.0]},
    'tool T1': {'carriage': ['dual_carriage', 'y'], 'park': [654.65, -95.0]},
    'tool T2': {'carriage': ['x2', 'y2'], 'park': [-33.0, 279.0]},
}
# Where each carriage waits while another tool prints.  T0 and T1 are
# the machine's own values; T2 is the same idea one rail further on.
PARK = {'T0': -32.0, 'T1': 654.65, 'T2': 699.0}
# Absolute offsets against T0.  T1 is the machine's measured pair, from
# the live [print_journal] tool_offset_extruder1 = 0, -6, 0.4, 0.4, 0.4.
OFFSETS = {
    'T0': [0., 0., 0., 0., 0.],
    'T1': [0., -6., 0.4, 0.4, 0.4],
    'T2': [0.3, -12., 0.9, 0.9, 0.9],
}


# ---------------------------------------------------------------- harness ---
class ConfigError(Exception):
    pass


class FakeMutex:
    def __enter__(self):
        return self

    def __exit__(self, *args):
        return False


class FakeReactor:
    def monotonic(self):
        return 0.

    def mutex(self):
        return FakeMutex()


class FakePrinter:
    config_error = ConfigError
    command_error = gcode_mod.CommandError

    def __init__(self):
        self.objects = {}
        self.handlers = {}

    def add_object(self, name, obj):
        self.objects[name] = obj

    def lookup_object(self, name, default=Ellipsis):
        if name in self.objects:
            return self.objects[name]
        if default is Ellipsis:
            raise ConfigError("Unknown config object '%s'" % (name,))
        return default

    def load_object(self, config, name, default=Ellipsis):
        return self.lookup_object(name, default)

    def register_event_handler(self, event, cb):
        self.handlers.setdefault(event, []).append(cb)

    def send_event(self, event, *args):
        return [cb(*args) for cb in self.handlers.get(event, [])]

    def get_start_args(self):
        return {}

    def get_reactor(self):
        return FakeReactor()

    def invoke_shutdown(self, msg):
        raise AssertionError("printer shutdown: %s" % (msg,))

    def request_exit(self, result):
        raise AssertionError("printer exit requested: %s" % (result,))


class FakeConfig:
    # Enough of ConfigWrapper for tool_changer, including the prefix
    # section lookup it uses to find the tools.
    def __init__(self, printer, name, values, sections=None):
        self.printer = printer
        self.name = name
        self.values = values
        self.sections = sections or {}
        self.error = ConfigError

    def get_printer(self):
        return self.printer

    def get_name(self):
        return self.name

    def get_prefix_sections(self, prefix):
        return [FakeConfig(self.printer, name, values)
                for name, values in self.sections.items()
                if name.startswith(prefix)]

    def has_section(self, name):
        return name in self.sections

    def get(self, option, default=Ellipsis, **kwargs):
        if option in self.values:
            return self.values[option]
        if default is Ellipsis:
            raise ConfigError("Option '%s' is not valid in section '%s'"
                              % (option, self.name))
        return default

    def getfloat(self, option, default=Ellipsis, **kwargs):
        value = self.get(option, default)
        if value is None:
            return None
        value = float(value)
        minval = kwargs.get('minval')
        above = kwargs.get('above')
        if minval is not None and value < minval:
            raise ConfigError("Option '%s' must be at least %s"
                              % (option, minval))
        if above is not None and value <= above:
            raise ConfigError("Option '%s' must be above %s"
                              % (option, above))
        return value

    def getint(self, option, default=Ellipsis, **kwargs):
        value = self.get(option, default)
        return None if value is None else int(value)

    def getboolean(self, option, default=Ellipsis, **kwargs):
        return self.get(option, default)

    # The real getlist/getfloatlist parse a config string, so a single
    # value comes back as a list of one.  These mirror that for values
    # handed in as Python objects.
    def getfloatlist(self, option, default=Ellipsis, **kwargs):
        value = self.get(option, default)
        if value is None:
            return None
        if isinstance(value, (int, float)):
            return [float(value)]
        if isinstance(value, str):
            return [float(v) for v in value.split(',')]
        return [float(v) for v in value]

    def getlist(self, option, default=Ellipsis, **kwargs):
        value = self.get(option, default)
        if value is None:
            return None
        if isinstance(value, str):
            return [v.strip() for v in value.split(',')]
        return list(value)

    def getlists(self, option, default=Ellipsis, **kwargs):
        return self.get(option, default)


class FakeRail:
    def __init__(self, name):
        self.name = name
        self.position_min, self.position_max = RAILS[name]

    def get_name(self, short=False):
        return self.name


class FakeDualCarriageRail:
    # One carriage.  It keeps its own position, which is the point: a
    # carriage that is not the active one does not follow the axis.
    def __init__(self, name, axis, position):
        self.rail = FakeRail(name)
        self.axis = axis
        self.position = position
        self.active = False

    def get_name(self):
        return self.rail.get_name()

    def is_active(self):
        return self.active


class FakeDualCarriages:
    # `names` is either carriage names, all on axis 0, or a mapping of
    # name to axis: a tool on its own gantry has a carriage on X and
    # another on Y, and exactly one carriage per axis is active.
    def __init__(self, printer, toolhead, names, axis=0):
        self.printer = printer
        self.toolhead = toolhead
        if not isinstance(names, dict):
            names = collections.OrderedDict([(n, axis) for n in names])
        self.dc_rails = collections.OrderedDict(
            [(n, FakeDualCarriageRail(n, a, RAILS[n][0]))
             for n, a in names.items()])
        self.axis = axis
        self.axes = sorted(set(names.values()))
        for a in self.axes:
            first = [dc for dc in self.dc_rails.values() if dc.axis == a][0]
            first.active = True
        self.log = []
        printer.lookup_object('gcode').register_command(
            'SET_DUAL_CARRIAGE', self.cmd_SET_DUAL_CARRIAGE)

    def active_rail(self, axis=None):
        if axis is None:
            axis = self.axis
        for dc in self.dc_rails.values():
            if dc.active and dc.axis == axis:
                return dc
        return None

    def activate(self, name):
        target = self.dc_rails[name]
        current = self.active_rail(target.axis)
        if current is target:
            return
        if current is not None:
            # The axis coordinate belongs to whichever carriage is
            # active, so remember where this one was left
            current.position = self.toolhead.position[target.axis]
            current.active = False
        target.active = True
        pos = list(self.toolhead.position)
        pos[target.axis] = target.position
        self.toolhead.set_position(pos)

    def cmd_SET_DUAL_CARRIAGE(self, gcmd):
        name = gcmd.get('CARRIAGE')
        if name not in self.dc_rails:
            # Exactly the failure the numeric form hits once a third
            # carriage exists: no index is accepted here.
            raise gcmd.error("Invalid CARRIAGE=%s specified" % (name,))
        self.log.append(name)
        self.activate(name)


class FakeExtruder:
    def __init__(self, name):
        self.name = name

    def get_name(self):
        return self.name


class FakeStepperEnable:
    def __init__(self, names):
        self.enable_lines = {n: object() for n in names}
        self.disabled = []

    def cmd_SET_STEPPER_ENABLE(self, gcmd):
        name = gcmd.get('STEPPER')
        if name not in self.enable_lines:
            raise gcmd.error("Unknown stepper %s" % (name,))
        if not gcmd.get_int('ENABLE', 1):
            self.disabled.append(name)


class FakeKinematics:
    def __init__(self, toolhead):
        self.toolhead = toolhead
        self.homed = ''
        self.dc_module = None

    def get_bed_axes(self):
        return list(BED_AXES)

    def get_status(self, eventtime):
        return {
            'homed_axes': self.homed,
            'axis_minimum': [RAILS['x'][0], 0., 0., 0., 0.],
            'axis_maximum': [RAILS['x'][1], 600., BED_MAX, BED_MAX, BED_MAX],
        }

    def set_position(self, newpos, homing_axes):
        pass


class SimToolhead:
    def __init__(self, printer, start):
        self.printer = printer
        self.position = list(start)
        self.kin = FakeKinematics(self)
        self.extruder = FakeExtruder('extruder')
        self.move_log = []

    # --- axis roster ---
    def get_kinematics(self):
        return self.kin

    def get_axis_names(self):
        return AXIS_NAMES

    def get_axis_count(self):
        return len(AXIS_NAMES)

    def get_extruder_index(self):
        return len(AXIS_NAMES)

    def get_extruder(self):
        return self.extruder

    def get_extra_axes(self):
        return [None] * (len(AXIS_NAMES) + 1)

    def get_trapq(self):
        return None

    # --- motion ---
    def get_position(self):
        return list(self.position)

    def move(self, newpos, speed):
        self.move_log.append(list(newpos))
        self.position = list(newpos)

    def manual_move(self, coord, speed):
        curpos = list(self.position)
        for i in range(len(coord)):
            if coord[i] is not None:
                curpos[i] = coord[i]
        self.move(curpos, speed)

    def set_position(self, newpos, homing_axes=""):
        naxes = self.get_axis_count()
        if len(newpos) < naxes:
            newpos = list(newpos) + self.position[len(newpos):naxes]
        self.position[:naxes] = list(newpos[:naxes])
        self.kin.set_position(newpos, homing_axes)

    def flush_step_generation(self):
        pass

    def get_last_move_time(self):
        return 0.

    def dwell(self, delay):
        pass

    def wait_moves(self):
        pass


def tool_sections(names=('T0', 'T1', 'T2'), overrides=None):
    carriages = {'T0': 'x', 'T1': 'dual_carriage', 'T2': 'third_carriage'}
    extruders = {'T0': 'extruder', 'T1': 'extruder1', 'T2': 'extruder2'}
    retraction = {
        'T0': {'retract_length': 2., 'retract_speed': 20.,
               'unretract_extra_length': 0., 'unretract_speed': 10.},
        'T1': {'retract_length': 30., 'retract_speed': 10.,
               'unretract_extra_length': 10., 'unretract_speed': 10.},
        'T2': {},
    }
    sections = {}
    for name in names:
        values = {
            'carriage': carriages[name],
            'extruder': extruders[name],
            'park': PARK[name],
            'offset': OFFSETS[name],
        }
        values.update(retraction[name])
        sections['tool ' + name] = values
    for section, changes in (overrides or {}).items():
        sections.setdefault(section, {}).update(changes)
        for key, value in list(changes.items()):
            if value is None:
                del sections[section][key]
    return sections


def build_printer(start=None, names=('T0', 'T1', 'T2'), changer=None,
                  overrides=None, homed='xyzab', carriage_axes=None):
    printer = FakePrinter()
    gcode = gcode_mod.GCodeDispatch(printer)
    gcode.set_axis_names(AXIS_NAMES)
    printer.add_object('gcode', gcode)
    responses = []
    gcode.register_output_handler(responses.append)

    if start is None:
        # One entry per kinematic axis plus the extruder, so the fixture
        # follows the roster instead of pinning it to five axes.
        start = [0.] * (len(AXIS_NAMES) + 1)
        start[1] = 150.
        for a in BED_AXES:
            start[a] = 10.
    toolhead = SimToolhead(printer, start)
    printer.add_object('toolhead', toolhead)
    toolhead.kin.homed = homed

    if carriage_axes is None:
        carriage_axes = [{'T0': 'x', 'T1': 'dual_carriage',
                          'T2': 'third_carriage'}[n] for n in names]
    dc = FakeDualCarriages(printer, toolhead, carriage_axes)
    carriage_names = list(dc.dc_rails.keys())
    toolhead.kin.dc_module = dc

    extruder_names = [{'T0': 'extruder', 'T1': 'extruder1',
                       'T2': 'extruder2'}[n] for n in names]
    for name in extruder_names:
        printer.add_object(name, FakeExtruder(name))
    enable = FakeStepperEnable(extruder_names)
    printer.add_object('stepper_enable', enable)
    gcode.register_command('SET_STEPPER_ENABLE', enable.cmd_SET_STEPPER_ENABLE)

    retractions = []
    printer.add_object('firmware_retraction', object())
    gcode.register_command(
        'SET_RETRACTION',
        lambda gcmd: retractions.append(gcmd.get_command_parameters().copy()))

    def cmd_ACTIVATE_EXTRUDER(gcmd):
        name = gcmd.get('EXTRUDER')
        toolhead.extruder = printer.lookup_object(name)
    gcode.register_command('ACTIVATE_EXTRUDER', cmd_ACTIVATE_EXTRUDER)

    # Homing runs through the REAL PrinterHoming: the G28 command, the
    # axes-from-command parse, home_axes() and the event it sends are all
    # shipped code.  Only the rails are faked, by FakeKinematics.home(),
    # which leaves the machine as the real one does - every requested
    # axis homed, and the FIRST carriage of the axis active.  That last
    # part is why the active tool has to be re-asserted afterwards.
    homings = []
    def fake_home(homing_state):
        axes = homing_state.get_axes()
        homings.append(list(axes))
        toolhead.kin.homed = ''.join(
            sorted(set(toolhead.kin.homed)
                   | set([AXIS_NAMES[a] for a in axes])))
        # Homing an axis ends with the FIRST carriage of that axis
        # active, whichever tool was printing - that is what
        # DualCarriages.home() does with its final activate_dc_mode.
        for a in axes:
            on_axis = [n for n, r in dc.dc_rails.items() if r.axis == a]
            if on_axis:
                dc.activate(on_axis[0])
    toolhead.kin.home = fake_home
    printer.add_object('homing',
                       homing_mod.PrinterHoming(
                           FakeConfig(printer, 'homing', {})))

    gm = gcode_move_mod.GCodeMove(FakeConfig(printer, 'gcode_move', {}))
    printer.add_object('gcode_move', gm)

    sections = tool_sections(names, overrides)
    cfg = FakeConfig(printer, 'tool_changer', changer or {}, sections)
    changer_obj = tc_mod.load_config(cfg)
    printer.add_object('tool_changer', changer_obj)

    printer.send_event("klippy:connect")
    printer.send_event("klippy:ready")
    return types.SimpleNamespace(
        printer=printer, gcode=gcode, toolhead=toolhead, gm=gm, dc=dc,
        changer=changer_obj, responses=responses, enable=enable,
        retractions=retractions, homings=homings)


def offsets(m):
    return [round(m.gm.homing_position[a], 9)
            for a in range(len(AXIS_NAMES))]


def build_failing(**kwargs):
    # Return the config error a bad roster raises, or None if it loaded
    try:
        build_printer(**kwargs)
    except ConfigError as e:
        return str(e)
    return None


# ------------------------------------- 1. the offset is a difference -------
print()
print("Offsets are absolute in the config and applied as a difference")
print("-" * 70)

m = build_printer()
ok(offsets(m) == [0.] * 5,
   "the machine starts on the reference tool with no offset")

m.gcode.run_script_from_command("TOOL_CHANGE TOOL=T1")
print("    after T1              %s" % (offsets(m),))
ok(offsets(m) == OFFSETS['T1'],
   "T0 -> T1 leaves T1's absolute offset in place")

m.gcode.run_script_from_command("TOOL_CHANGE TOOL=T2")
print("    after T2              %s" % (offsets(m),))
ok(offsets(m) == OFFSETS['T2'],
   "T1 -> T2 lands on T2's offset, not on T1's plus T2's")

m.gcode.run_script_from_command("TOOL_CHANGE TOOL=T0")
print("    back on T0            %s" % (offsets(m),))
ok(offsets(m) == OFFSETS['T0'],
   "and T2 -> T0 comes back to zero")

# The same three tools, visited in the other order, must agree.  A
# relative pairwise table is exactly what fails this.
m2 = build_printer()
m2.gcode.run_script_from_command("TOOL_CHANGE TOOL=T2")
m2.gcode.run_script_from_command("TOOL_CHANGE TOOL=T1")
ok(offsets(m2) == OFFSETS['T1'],
   "T0 -> T2 -> T1 agrees with T0 -> T1 (%s)" % (offsets(m2),))


# ------------------------------- 2. what is already in the offset stays ----
print()
print("A babystep or a z_tilt correction survives the change")
print("-" * 70)

m = build_printer()
# A babystep, and a bed tilt correction of the kind z_tilt leaves
# behind: unequal values on the three bed motors.
m.gcode.run_script_from_command("SET_GCODE_OFFSET Z_ADJUST=0.05")
m.gcode.run_script_from_command(
    "SET_GCODE_OFFSET A_ADJUST=-0.02 B_ADJUST=0.07")
before = offsets(m)
print("    before the change     %s" % (before,))
m.gcode.run_script_from_command("TOOL_CHANGE TOOL=T1")
after = offsets(m)
print("    after T1              %s" % (after,))
want = [round(b + t, 9) for b, t in zip(before, OFFSETS['T1'])]
ok(after == want,
   "the tool offset is added to what was there (%s)" % (want,))
tilt_before = [round(before[a] - before[BED_AXES[0]], 9) for a in BED_AXES]
tilt_after = [round(after[a] - after[BED_AXES[0]], 9) for a in BED_AXES]
print("    bed tilt before/after %s / %s" % (tilt_before, tilt_after))
ok(tilt_before == tilt_after,
   "and the tilt between the bed motors is untouched")

m.gcode.run_script_from_command("TOOL_CHANGE TOOL=T0")
ok(offsets(m) == before,
   "changing back restores exactly the pre-change offset")


# ----------------------------- 3. reselecting the same tool changes nothing -
print()
print("Reselecting the loaded tool applies no offset and no extruder")
print("-" * 70)

m = build_printer()
m.gcode.run_script_from_command("TOOL_CHANGE TOOL=T1")
after_first = offsets(m)
n_retractions = len(m.retractions)
m.gcode.run_script_from_command("TOOL_CHANGE TOOL=T1")
print("    offset after one/two  %s / %s" % (after_first, offsets(m)))
ok(offsets(m) == after_first,
   "the offset is applied once, not twice")
ok(len(m.retractions) == n_retractions,
   "and the extruder is not reselected, so retraction is left alone")
ok(m.toolhead.get_extruder().get_name() == 'extruder1',
   "the right extruder is still active")


# ------------------------------------ 4. carriages are named, not numbered --
print()
print("Three carriages, addressed by name")
print("-" * 70)

m = build_printer()
ok(len(m.dc.dc_rails) == 3,
   "the machine has three carriages, where CARRIAGE=0|1 stops resolving")
m.gcode.run_script_from_command("TOOL_CHANGE TOOL=T2")
ok(m.dc.dc_rails['third_carriage'].is_active(),
   "T2's own carriage ends up active")
ok(m.toolhead.get_extruder().get_name() == 'extruder2',
   "with T2's extruder selected")
print("    carriage commands     %s" % (m.dc.log,))
ok(all([n in RAILS for n in m.dc.log]),
   "every carriage was addressed by name")

# Each carriage that was in the way went to its own park, not to a
# single shared one.
parked = {}
for dc_name, dc in m.dc.dc_rails.items():
    if not dc.is_active():
        parked[dc_name] = round(dc.position, 4)
print("    parked carriages      %s" % (parked,))
ok(parked.get('x') == PARK['T0'],
   "T0's carriage waits at its own park %.2f" % (PARK['T0'],))
ok(parked.get('dual_carriage') == PARK['T1'],
   "T1's carriage waits at its own park %.2f" % (PARK['T1'],))


# --------------------------------- 5. the carriage is always re-asserted ---
print()
print("The carriage is asserted even when the extruder already matches")
print("-" * 70)

m = build_printer()
m.gcode.run_script_from_command("TOOL_CHANGE TOOL=T1")
# Something moves the carriage behind the module's back - a hand-typed
# SET_DUAL_CARRIAGE, which is how the machine got into this state.
m.gcode.run_script_from_command("SET_DUAL_CARRIAGE CARRIAGE=x")
ok(not m.dc.dc_rails['dual_carriage'].is_active(),
   "the wrong carriage is active and the extruder still says T1")
ok(m.toolhead.get_extruder().get_name() == 'extruder1',
   "so a macro guarded on the extruder alone would do nothing")
offset_before = offsets(m)
m.gcode.run_script_from_command("TOOL_CHANGE TOOL=T1")
ok(m.dc.dc_rails['dual_carriage'].is_active(),
   "TOOL_CHANGE puts T1's carriage back")
ok(offsets(m) == offset_before,
   "without touching the offset, which was already T1's")


# ----------------------------------------- 6. the carriage survives a G28 --
print()
print("Homing leaves the homing carriage active; the tool is restored")
print("-" * 70)

m = build_printer()
m.gcode.run_script_from_command("TOOL_CHANGE TOOL=T1")
offset_before = offsets(m)
m.gcode.run_script_from_command("G28")
ok(len(m.homings) == 1, "the original G28 still ran")
ok(m.dc.dc_rails['dual_carriage'].is_active(),
   "and T1's carriage is active again afterwards")
ok(offsets(m) == offset_before,
   "the offset is untouched by homing (%s)" % (offsets(m),))

# A G28 while T0 is loaded must not announce a restore it did not need
m0 = build_printer()
m0.gcode.run_script_from_command("G28")
ok(m0.dc.dc_rails['x'].is_active(),
   "homing on the reference tool leaves its own carriage active")
ok(not any(['restoring' in r for r in m0.responses]),
   "and says nothing about restoring anything")

# Naming axes still goes through home_axes, so the restore still happens
m = build_printer()
m.gcode.run_script_from_command("TOOL_CHANGE TOOL=T1")
m.gcode.run_script_from_command("G28 X Y")
print("    homed axes            %s" % (m.homings,))
ok(m.homings == [[0, 1]],
   "G28 X Y homes exactly X and Y (%s)" % (m.homings,))
ok(m.dc.dc_rails['dual_carriage'].is_active(),
   "and T1's carriage comes back from a partial home too")

# The case the G28 command wrapper could not see: REHOME_XY and anything
# else that re-homes mid-print calls PrinterHoming.home_axes() directly,
# never the command, so the re-assert has to hang off homing itself.
m = build_printer()
m.gcode.run_script_from_command("TOOL_CHANGE TOOL=T1")
offset_before = offsets(m)
m.printer.lookup_object('homing').home_axes([0, 1])
ok(m.homings == [[0, 1]],
   "home_axes() homes the axes it was given (%s)" % (m.homings,))
ok(m.dc.dc_rails['dual_carriage'].is_active(),
   "and T1's carriage is restored without any G28 command running")
ok(offsets(m) == offset_before,
   "with the offset left alone (%s)" % (offsets(m),))
ok(any(['restoring' in r for r in m.responses]),
   "and the restore is announced, so the operator sees it happen")


# ----------------------------------- 6b. a tool on its own gantry ----------
print()
print("A tool with its own X and its own Y: both carriages follow it")
print("-" * 70)


def gantry_printer(overrides=None, homed='xyzab'):
    merged = {k: dict(v) for k, v in GANTRY_TOOLS.items()}
    for section, changes in (overrides or {}).items():
        merged.setdefault(section, {}).update(changes)
    return build_printer(carriage_axes=GANTRY_AXES, overrides=merged,
                         homed=homed)


def gantry_failing(overrides=None):
    try:
        gantry_printer(overrides)
    except Exception as e:
        return str(e)
    return None


m = gantry_printer()
ok(m.dc.dc_rails['x'].is_active() and m.dc.dc_rails['y'].is_active(),
   "the machine boots on gantry 1: carriage x on X and y on Y")

m.gcode.run_script_from_command("TOOL_CHANGE TOOL=T2")
ok(m.dc.dc_rails['x2'].is_active(),
   "selecting T2 activates its X carriage")
ok(m.dc.dc_rails['y2'].is_active(),
   "and its Y carriage, which a one-carriage-per-tool model could not do")
ok(not m.dc.dc_rails['x'].is_active()
   and not m.dc.dc_rails['y'].is_active(),
   "while gantry 1 is left inactive on both axes")

print("    carriages selected     %s" % (m.dc.log,))
ok('x' in m.dc.log and 'y' in m.dc.log,
   "gantry 1 was parked on both axes before T2 took over")

# T0 -> T1 shares the Y carriage, so Y must NOT be parked: that would
# move the gantry the incoming tool is riding on.
m = gantry_printer()
# Captured at boot, before any tool change: selecting T0 must not park
# the carriage T0 itself rides on either.
y_start = m.toolhead.position[1]
m.gcode.run_script_from_command("TOOL_CHANGE TOOL=T0")
m.dc.log[:] = []
m.toolhead.move_log[:] = []
m.gcode.run_script_from_command("TOOL_CHANGE TOOL=T1")
print("    carriages touched      %s" % (m.dc.log,))
print("    moves                  %s" % (m.toolhead.move_log,))
ok(m.dc.dc_rails['dual_carriage'].is_active(),
   "T0 -> T1 on one gantry activates T1's X carriage")
ok(m.dc.dc_rails['y'].is_active(),
   "and leaves the Y carriage they share active")
# The shared carriage is re-asserted (harmless - it is already the
# active one) but must never be PARKED: that would drag the gantry the
# incoming tool is riding on.  Y does move in between, to park the
# OTHER gantry's y2, so the check is on where the shared carriage ends
# up, not on whether the axis moved at all.
print("    gantry Y %.1f -> %.1f" % (y_start, m.toolhead.position[1]))
ok(round(m.toolhead.position[1] - y_start, 6) == 0.,
   "and the gantry's own Y is back where it was: y was never parked")
ok(round(m.dc.dc_rails['y2'].position - 279.0, 6) == 0.,
   "while the other gantry's y2 did go to its park")

# Homing leaves the first carriage of EVERY axis active, so a two-axis
# tool has to be put back on both.
m = gantry_printer()
m.gcode.run_script_from_command("TOOL_CHANGE TOOL=T2")
m.gcode.run_script_from_command("G28")
ok(m.dc.dc_rails['x2'].is_active() and m.dc.dc_rails['y2'].is_active(),
   "after a G28 both of T2's carriages are active again")
ok(m.printer.lookup_object('tool_changer').applied_tool.name == 'T2',
   "and T2 is still the loaded tool")

# The same through home_axes(), which is REHOME_XY's path
m = gantry_printer()
m.gcode.run_script_from_command("TOOL_CHANGE TOOL=T2")
m.printer.lookup_object('homing').home_axes([0, 1])
ok(m.dc.dc_rails['x2'].is_active() and m.dc.dc_rails['y2'].is_active(),
   "and after a bare home_axes() too")

# Homing ONE axis knocks only that axis's carriage off the tool.  This
# is the case that a re-assert looking at a single carriage gets wrong:
# T2's X is untouched, so a check on the first carriage alone would see
# nothing to do and leave Y on the wrong gantry.
m = gantry_printer()
m.gcode.run_script_from_command("TOOL_CHANGE TOOL=T2")
m.gcode.run_script_from_command("G28 Y")
print("    after G28 Y            x2=%s y2=%s"
      % (m.dc.dc_rails['x2'].is_active(), m.dc.dc_rails['y2'].is_active()))
ok(m.dc.dc_rails['x2'].is_active(),
   "homing Y alone leaves T2's X carriage active")
ok(m.dc.dc_rails['y2'].is_active(),
   "and T2's Y carriage is restored, which needs every carriage checked")

err = gantry_failing({'tool T2': {'carriage': ['x2', 'y2'],
                                  'park': [-33.0]}})
ok(err is not None and 'park position' in err,
   "two carriages with one park position are refused")

err = gantry_failing({'tool T2': {'carriage': ['x2', 'dual_carriage'],
                                  'park': [-33.0, 654.65]}})
ok(err is not None and 'at most one carriage per axis' in err,
   "two carriages of one tool on the same axis are refused")

err = gantry_failing({'tool T1': {'carriage': ['dual_carriage', 'y'],
                                  'park': [654.65, 279.0]}})
ok(err is not None and 'one park position' in err,
   "a shared carriage parked in two places is refused")

err = gantry_failing({'tool T1': {'carriage': ['x', 'y'],
                                  'park': [-32.0, -95.0]}})
ok(err is not None and 'exactly the same carriages' in err,
   "two tools on exactly the same carriages are refused")


# ------------------------------------- 7. the bed drops before X moves -----
print()
print("The bed is taken away from the nozzles before any carriage moves")
print("-" * 70)

m = build_printer(start=[0., 150., 10., 11., 12., 0.])
bed_before = [m.toolhead.position[a] for a in BED_AXES]
m.gcode.run_script_from_command("TOOL_CHANGE TOOL=T1")
first = m.toolhead.move_log[0]
bed_first = [first[a] for a in BED_AXES]
print("    bed before            %s" % (bed_before,))
print("    first move            %s" % (["%.2f" % v for v in first],))
deltas = [round(f - b, 9) for f, b in zip(bed_first, bed_before)]
ok(deltas == [2.0, 2.0, 2.0],
   "the first move lifts every bed axis by the clearance (%s)" % (deltas,))
ok(len(set(deltas)) == 1,
   "by the same amount, so a tilt correction is not levelled out")
ok(first[0] == 0.,
   "and X has not moved yet")

# With the bed already at the bottom of its travel there is no room, and
# the change still has to happen.
m = build_printer(start=[0., 150., BED_MAX - 0.5, BED_MAX - 0.5,
                         BED_MAX - 0.5, 0.])
m.gcode.run_script_from_command("TOOL_CHANGE TOOL=T1")
ok(m.dc.dc_rails['dual_carriage'].is_active(),
   "with no headroom left the change still completes")
ok(all([m.toolhead.position[a] <= BED_MAX for a in BED_AXES]),
   "and no bed axis was driven past its limit")

# Unhomed, nothing may move, but the tool must still be selectable:
# the start g-code picks a tool before it homes.
m = build_printer(homed='')
m.gcode.run_script_from_command("TOOL_CHANGE TOOL=T1")
ok(m.toolhead.move_log == [],
   "an unhomed machine makes no moves at all")
ok(m.dc.dc_rails['dual_carriage'].is_active(),
   "but T1 is selected anyway")
ok(offsets(m) == OFFSETS['T1'],
   "with its offset applied")


# ----------------------------------- 8. the extruder swap and its stepper --
print()
print("The outgoing extruder is disabled and retraction follows the tool")
print("-" * 70)

m = build_printer()
m.gcode.run_script_from_command("TOOL_CHANGE TOOL=T1")
print("    disabled steppers     %s" % (m.enable.disabled,))
ok('extruder' in m.enable.disabled and 'extruder2' in m.enable.disabled,
   "every other tool's extruder stepper is disabled")
ok('extruder1' not in m.enable.disabled,
   "and the incoming one is not")
ok(len(m.retractions) == 1
   and float(m.retractions[0]['RETRACT_LENGTH']) == 30.,
   "T1's own retraction is set (%s)" % (m.retractions[-1:],))


# --------------------------------------------- 9. a mismatch is reported ---
print()
print("An extruder changed outside TOOL_CHANGE is reported, not corrected")
print("-" * 70)

m = build_printer()
m.gcode.run_script_from_command("TOOL_CHANGE TOOL=T1")
m.gcode.run_script_from_command("ACTIVATE_EXTRUDER EXTRUDER=extruder")
del m.responses[:]
m.gcode.run_script_from_command("TOOL_CHANGE TOOL=T1")
warned = [r for r in m.responses if 'WARNING' in r]
print("    response              %s" % (warned[:1],))
ok(warned, "the mismatch is reported")
ok(m.changer.get_status(0.)['active'] == 'T1',
   "the module still says T1 is loaded, having corrected nothing silently")


# ----------------------------------------- 10. the roster is validated -----
print()
print("A roster that cannot be right is refused at startup")
print("-" * 70)

err = build_failing(
    overrides={'tool T1': {'offset': [0., -6., 0.4, 0.4, 0.9]}})
print("    unequal bed offsets   %s" % (err,))
ok(err is not None and 'tilt' in err,
   "bed offsets that differ between the bed motors are refused")

err = build_failing(
    overrides={'tool T1': {'offset': [0., -6., 0.4, 0.4, 0.4, 0.4]}})
ok(err is not None and 'only' in err,
   "an offset with more entries than the machine has axes is refused")

# An offset may stop short only AFTER the last bed axis.  Appending an
# axis to the roster - a rotary table - must not invalidate every tool
# section, but a bed axis left off would read as zero, and zeros pass
# the equal-bed rule, so the tool would print at the wrong height on
# every layer.  That one is refused, not padded.
err = build_failing(overrides={'tool T1': {'offset': [0., -6.]}})
print("    short-offset refusal  %s" % (err,))
ok(err is not None and 'Z A B' in err and 'wrong height' in err,
   "an offset that stops before the bed axes is refused, naming them")
err = build_failing(overrides={'tool T1': {'offset': [0., -6., 0.4]}})
ok(err is not None and 'A B' in err,
   "so is one that stops part way through the bed axes")
err = build_failing(overrides={'tool T1': {'offset': [0., -6., 0.4, 0.4]}})
ok(err is not None and 'B has no value' in err,
   "and one missing just the last bed axis, in the singular")

# With an axis appended past the bed - as printer.sim.rotary.cfg does -
# a five-entry offset still loads, and says which axes it filled in.
try:
    globals()['AXIS_NAMES'] = 'xyzabr'
    m_pad = build_printer()
    padded = [r for r in m_pad.responses if 'padded' in r]
    print("    padding report        %s" % (padded,))
    ok([r for r in padded if 'T1' in r and 'R taken as zero' in r],
       "an offset short only in an appended axis loads, and is reported")
    m_pad.gcode.run_script_from_command("TOOL_CHANGE TOOL=T1")
    ok(offsets(m_pad) == [0., -6., 0.4, 0.4, 0.4, 0.],
       "and the appended axis really is zero (%s)" % (offsets(m_pad),))
    err = build_failing(overrides={'tool T1': {'offset': [0., -6.]}})
    ok(err is not None and 'Z A B' in err,
       "while a missing bed axis is still refused on that roster")
finally:
    globals()['AXIS_NAMES'] = 'xyzab'

m_full = build_printer()
ok(not [r for r in m_full.responses if 'padded' in r],
   "a full-length offset reports no padding")

err = build_failing(overrides={'tool T1': {'carriage': 'nonexistent'}})
ok(err is not None and 'does not exist' in err,
   "a carriage that does not exist is refused")

err = build_failing(overrides={'tool T1': {'park': 2000.}})
ok(err is not None and 'outside carriage' in err,
   "a park position off the end of the rail is refused")

err = build_failing(overrides={'tool T2': {'extruder': 'extruder1'}})
ok(err is not None and 'both name extruder' in err,
   "two tools sharing an extruder are refused")

err = build_failing(overrides={'tool T1': {'park': None}})
ok(err is not None and 'needs a' in err,
   "a carriage with no park position is refused")

err = build_failing(changer={'reference': 'T9'})
ok(err is not None and 'not a configured tool' in err,
   "a reference tool that is not in the roster is refused")

err = build_failing()
ok(err is None, "and the real roster loads")


# ------------------------------------------------- 11. reported status -----
print()
print("The roster is reported, so nothing downstream has to guess")
print("-" * 70)

m = build_printer()
m.gcode.run_script_from_command("TOOL_CHANGE TOOL=T1")
status = m.changer.get_status(0.)
print("    status                %s" % (status,))
ok(status['tools'] == ['T0', 'T1', 'T2'], "every tool is listed in order")
ok(status['active'] == 'T1', "the active tool is reported")
ok(status['reference'] == 'T0', "and so is the reference")
ok(status['offset']['T1'] == OFFSETS['T1'],
   "with the absolute offsets, which the planner needs")
ok(status['carriage']['T1'] == ['dual_carriage'],
   "and the carriage names, as a list - a tool may ride on more than one")

del m.responses[:]
m.gcode.run_script_from_command("TOOL_LIST")
listing = '\n'.join(m.responses)
ok('T2' in listing and 'third_carriage' in listing,
   "TOOL_LIST prints the roster")

try:
    m.gcode.run_script_from_command("TOOL_CHANGE TOOL=T9")
    bad = None
except Exception as e:
    bad = str(e)
ok(bad is not None and 'T0, T1, T2' in bad,
   "an unknown tool name lists the ones that exist (%s)" % (bad,))


# --------------------------------------------------------------- verdict ---
print()
print("=" * 70)
if FAIL:
    print("FAILED %d check(s):" % (len(FAIL),))
    for msg in FAIL:
        print("  - " + msg)
    sys.exit(1)
print("tool_changer: all checks passed")
