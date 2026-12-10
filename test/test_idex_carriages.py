#!/usr/bin/env python3
# The real idex_modes clearance arithmetic for carriages that share an
# axis - in particular the two gantries on the Y rail, which CAN reach
# each other, unlike the two X carriages of different gantries.
#
# Why this is a test of its own: the tool_changer tests fake the
# carriage module, and the sim profiles cannot easily assert on a move
# being REFUSED, so nothing else drives DualCarriages.get_kin_range
# with real wrappers.  A y2 safe_distance of 0 would load, pass every
# check and silently remove every limit stopping gantry 2 from driving
# into parked gantry 1.
#
# Run: python test/test_idex_carriages.py
import sys, os, types, collections

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, '..', 'klippy'))
sys.path.insert(0, os.path.join(HERE, '..', 'klippy', 'kinematics'))

# idex_modes uses chelper only to push the scale/offset transform into
# the C stepper kinematics; the range arithmetic under test is Python.
_fake = types.ModuleType('chelper')


class _Lib:
    def dual_carriage_set_transform(self, *args):
        pass

    def dual_carriage_alloc(self):
        return None

    def dual_carriage_set_sk(self, *args):
        pass

    def free(self, *args):
        pass


class _Main:
    def gc(self, obj, fn):
        return obj


_fake.get_ffi = lambda: (_Main(), _Lib())
sys.modules['chelper'] = _fake

import idex_modes                                        # noqa: E402

FAIL = []


def ok(cond, what):
    print("  %s  %s" % ("PASS" if cond else "FAIL", what))
    if not cond:
        FAIL.append(what)


class FakeStepper:
    def get_stepper_kinematics(self):
        return None


class FakeRail:
    def __init__(self, name, pos_min, pos_max, endstop, positive_dir):
        self.name = name
        self.position_min = pos_min
        self.position_max = pos_max
        self.position_endstop = endstop
        self.positive_dir = positive_dir
        self.homing_speed = 60.

    def get_name(self, short=False):
        return self.name

    def get_steppers(self):
        return [FakeStepper()]

    def get_range(self):
        return (self.position_min, self.position_max)

    def get_homing_info(self):
        return types.SimpleNamespace(positive_dir=self.positive_dir)


# printers/turn-v4: stepper_y homes at its minimum, and the second
# gantry's Y homes at the far end, so the two home AWAY from each other.
Y_AXIS = 1
Y_MIN, Y_MAX = -95.65, 280.
RAIL_Y = FakeRail('y', Y_MIN, Y_MAX, Y_MIN, False)
RAIL_Y2 = FakeRail('y2', Y_MIN, Y_MAX, Y_MAX, True)


def build(safe_dist):
    """Two Y carriages, as the kinematics pairs them, with no C layer."""
    dc = idex_modes.DualCarriages.__new__(idex_modes.DualCarriages)
    printer = types.SimpleNamespace(send_event=lambda *a: None)
    w_y = idex_modes.DualCarriagesRail(printer, RAIL_Y, RAIL_Y2, Y_AXIS,
                                       safe_dist, active=True)
    w_y2 = idex_modes.DualCarriagesRail(printer, RAIL_Y2, RAIL_Y, Y_AXIS,
                                        safe_dist, active=False)
    dc.dc_rails = collections.OrderedDict([('y', w_y), ('y2', w_y2)])
    dc.axes = [Y_AXIS]
    dc.printer = printer
    return dc, w_y, w_y2


def select_gantry_2(dc, w_y, w_y2, y_parked):
    """Gantry 1 parked at y_parked; gantry 2 printing, at Y = 0."""
    pos = [0.] * 6
    pos[Y_AXIS] = y_parked
    w_y.inactivate(pos)
    pos[Y_AXIS] = 0.
    w_y2.activate(idex_modes.PRIMARY, pos)
    w_y2.offset, w_y2.scale = 0., 1.
    return types.SimpleNamespace(get_position=lambda: list(pos))


print()
print("The two gantries share the Y rail, so they can collide")
print("-" * 70)

dc, w_y, w_y2 = build(20.)
ok(dc.get_dc_order(w_y2, w_y) > 0,
   "y2 is ordered above y: they home away from each other")

toolhead = select_gantry_2(dc, w_y, w_y2, Y_MIN)
limited = dc.get_kin_range(toolhead, Y_AXIS)
print("    gantry 1 parked at %.2f, gantry 2 range %s" % (Y_MIN, limited))
ok(abs(limited[0] - (Y_MIN + 20.)) < 1e-9,
   "gantry 2 is held %0.0f mm clear of the parked gantry (min %.2f)"
   % (20., limited[0]))
ok(abs(limited[1] - Y_MAX) < 1e-9,
   "and is free to its own rail end away from it (max %.2f)" % (limited[1],))

# This is the whole point of the test: zero is not "no opinion", it is
# "these cannot touch", which is true of two X carriages on different
# gantries and false of the gantries themselves.
dc0, w0_y, w0_y2 = build(0.)
toolhead0 = select_gantry_2(dc0, w0_y, w0_y2, Y_MIN)
unlimited = dc0.get_kin_range(toolhead0, Y_AXIS)
print("    with safe_distance 0, range %s" % (unlimited,))
ok(abs(unlimited[0] - Y_MIN) < 1e-9,
   "safe_distance 0 removes the limit entirely - gantry 2 may drive"
   " onto gantry 1")
ok(unlimited[0] < limited[0],
   "so a y2 safe_distance of 0 is strictly less safe, silently")

# The clearance follows the parked carriage, rather than being a fixed
# keep-out: park gantry 1 further back and gantry 2 gets more room.
dc, w_y, w_y2 = build(20.)
toolhead = select_gantry_2(dc, w_y, w_y2, -40.)
moved = dc.get_kin_range(toolhead, Y_AXIS)
print("    gantry 1 parked at -40.00, gantry 2 range %s" % (moved,))
ok(abs(moved[0] - (-40. + 20.)) < 1e-9,
   "the limit tracks where gantry 1 actually is, not its rail end")

print()
print("=" * 70)
if FAIL:
    print("FAILED %d check(s):" % (len(FAIL),))
    for f in FAIL:
        print("  - " + f)
    sys.exit(1)
print("idex carriages: all checks passed")
