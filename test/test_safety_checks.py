"""Exercise [CartesianXY3ZSafety]'s move gate.

This module is the only thing between a planned bed pose and the joints,
the rails and the nozzle.  Nothing else tested it: both printer.cfg and
sim/printer.sim.cfg run with disable_safety_checks: True, and
test_axis_motion.py sets kin.safety_module = None, so every check in it
was unexercised - including max_ab_discrepancy, whose default was raised
from 15 mm to 300 mm so that the bed-joint calibration's +-15 degree
poses would pass.  With no test, that raise was unobservable in both
directions: nothing said the old value blocked the calibration, and
nothing says the new one still blocks a real collision.

Everything here uses printer.cfg's own values, so a pass or a refusal
means something about this machine and not about the fallback defaults.
max_ab_discrepancy is deliberately left out of the config, so the
default is what is under test.

What is pinned:

  1. disable_safety_checks: True lets a move through that the checks
     themselves reject - the state the machine runs in today.
  2. A and B are coupled: one cannot travel alone beyond a couple of mm,
     and a solo move may not open an A/B gap over 4 mm.
  3. max_ab_discrepancy admits the calibration's +-15 degree roll at 300
     and refuses it at 15.
  4. The rail limits, the nozzle/bed collision and the A/B rail keep-out
     each refuse a move that reaches them.
  5. A move whose endpoints are both safe but whose midpoint is not is
     refused: the gate samples the middle, not just the ends.
  6. A pure X/Y move is judged at its end position against the lifts
     where they stand.

Runs standalone with plain Python - no compiler, no printer:

    python test/test_safety_checks.py
"""
import math
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, '..', 'klippy'))

from kinematics.cartesianxy3z_safety import CartesianXY3ZSafety  # noqa: E402

FAIL = []


def ok(cond, msg):
    print(("  PASS  " if cond else "  FAIL  ") + msg)
    if not cond:
        FAIL.append(msg)


# ---- printer.cfg's [CartesianXY3ZSafety], minus max_ab_discrepancy ----
MACHINE = {
    'y_distance_between_ab_center_and_z': 304.6,
    'printing_area_x_length': 600.0,
    'printing_area_y_length': 300.0,
    'joint_plate_horizontal_distance': 23.0,
    'a_joint_probe_object_height': 28.0,
    'a_joint_probe_value': 7.38125,
    'bed_probe_value': -0.35625,
    'x_railspace_ab_outwards_neutral': 255.0,
    'x_railspace_ab_inwards_neutral': 50.0,
    'y_railspace_z_inwards_neutral': 170.0,
    'extruder_radius': 0.5,
    'extruder_width_tip_to_minus_x': 15.5,
    'extruder_width_tip_to_plus_x': 5.5,
    'extruder_width_tip_to_y': 33.5,
    'z_rail_ab_height_to_top': 14.0,
    'y_rail_ab_innermost': 43.5,
    'safety_z_clearance': 2.0,
}
# Derived from the above, and named here so the test states its own
# expectations rather than reading them back out of the module.
D_X = 600.0 + 2 * 23.0           # A-B joint spacing, 646 mm
RAIL_LIMIT = 14.0 + 2.0          # a lift below this is near its rail top
Y_KEEPOUT = 43.5 + 33.5          # Y the nozzle must stay beyond when it is


class FakeGcode:
    def __init__(self):
        self.messages = []

    def register_command(self, name, func, desc=None):
        pass

    def respond_info(self, msg, log=True):
        self.messages.append(msg)


class FakePrinter:
    def __init__(self):
        self.gcode = FakeGcode()

    def lookup_object(self, name, default=None):
        return self.gcode if name == 'gcode' else default

    def register_event_handler(self, event, func):
        pass


class FakeSection:
    def __init__(self, values):
        self.values = values

    def getboolean(self, option, default=None):
        return bool(self.values.get(option, default))

    def getfloat(self, option, default=None, above=None, minval=None,
                 maxval=None):
        return float(self.values.get(option, default))


class FakeConfig:
    def __init__(self, values):
        self.printer = FakePrinter()
        self.values = values

    def get_printer(self):
        return self.printer

    def has_section(self, name):
        return True

    def getsection(self, name):
        return FakeSection(self.values)


class Move:
    """What check_move reads of a move: the per-axis distances, the two
    endpoints, and the length that decides whether the middle is sampled.
    That length is the larger of the two distance groups, as
    axis_kinematics computes it: the gantry's euclidean distance or the
    furthest a single lift travels."""

    def __init__(self, start, end):
        self.start_pos = list(start)
        self.end_pos = list(end)
        self.axes_d = [e - s for s, e in zip(self.start_pos, self.end_pos)]
        gantry = math.sqrt(self.axes_d[0] ** 2 + self.axes_d[1] ** 2)
        self.move_d = max(gantry, max(abs(d) for d in self.axes_d[2:5]))


def build(**overrides):
    values = dict(MACHINE)
    values.update(overrides)
    safety = CartesianXY3ZSafety(FakeConfig(values))
    safety.handle_connect()      # sets toolhead / gcode_move (both absent)
    return safety


def pose(x, y, z, a, b):
    return [x, y, z, a, b]


def level(x, y, lift):
    """A level bed: all three lifts at the same command."""
    return pose(x, y, lift, lift, lift)


print("== the default max_ab_discrepancy ==")
safety = build()
ok(safety.max_ab == 300.0,
   "max_ab_discrepancy defaults to 300 mm with the option left out "
   "(printer.cfg leaves it out)")
ok(safety.d_x == D_X, "A-B joint spacing is %g mm" % (D_X,))

print()
print("== disable_safety_checks ==")
# The bed a centimetre above the nozzle: the collision check sees it.
crash = level(300.0, 150.0, -10.0)
checked = build()
is_safe, error = checked.check_safety(crash)
ok(not is_safe and "collision" in error,
   "the checks themselves refuse a bed above the nozzle (%s)" % (error,))
disabled = build(disable_safety_checks=True)
ok(disabled.check_move(Move(level(300.0, 150.0, 50.0), crash)),
   "disable_safety_checks: True passes that same move - what the machine "
   "runs with today")
ok(disabled.max_ab == 300.0 and disabled.d_x == D_X,
   "the disabled module still parses its values, so enabling it needs no "
   "config change")

print()
print("== a level bed well clear of everything ==")
safety = build()
ok(safety.check_move(Move(level(300.0, 150.0, 80.0),
                          level(300.0, 150.0, 100.0))),
   "a level lift from 80 to 100 passes")

print()
print("== A and B are coupled ==")
safety = build()
start = level(300.0, 150.0, 100.0)
ok(not safety.check_move(Move(start, pose(300.0, 150.0, 100.0, 120.0,
                                         100.0))),
   "A alone by 20 mm is refused")
ok("must move together" in safety.last_error,
   "and says why: %s" % (safety.last_error,))
ok(any("must move together" in m for m in safety.printer.gcode.messages),
   "the refusal reaches the console, not only the log")

safety = build()
ok(safety.check_move(Move(start, pose(300.0, 150.0, 100.0, 101.5, 100.0))),
   "A alone by 1.5 mm is allowed: the gap it opens is under 4 mm")

safety = build()
ok(not safety.check_move(Move(pose(300.0, 150.0, 100.0, 104.0, 100.0),
                              pose(300.0, 150.0, 100.0, 105.5, 100.0))),
   "the same 1.5 mm solo move is refused when it would leave a 5.5 mm gap")
ok("gap after solo move" in safety.last_error,
   "and says the gap: %s" % (safety.last_error,))

print()
print("== max_ab_discrepancy vs the bed-joint calibration ==")
# The calibration rolls the bed to +-15 degrees, which separates A and B
# by d_x * sin(15) with Z off their midpoint.  Pose: Z 5 mm above the A/B
# midpoint, which is what makes the check apply at all.
roll = math.radians(15.0)
z_ab = D_X * math.sin(roll)
mid, offset = 195.0, 5.0
calibration_pose = pose(300.0, 150.0, mid + offset,
                        mid - z_ab / 2, mid + z_ab / 2)
ok(abs(z_ab - 167.2) < 0.1,
   "a +-15 degree roll separates A and B by %.1f mm" % (z_ab,))
safety = build()
is_safe, error = safety.check_safety(calibration_pose)
ok(is_safe, "the calibration's steepest pose passes at 300 mm (%s)"
   % (error or "no error",))
tight = build(max_ab_discrepancy=15.0)
is_safe, error = tight.check_safety(calibration_pose)
ok(not is_safe and "discrepancy too large" in error,
   "and is refused at the old 15 mm: %s" % (error,))
# The limit still bites somewhere: a roll that would take A and B apart
# by more than the joint spacing allows.
is_safe, error = safety.check_safety(pose(300.0, 150.0, mid + offset,
                                          mid - 160.0, mid + 160.0))
ok(not is_safe and "discrepancy too large" in error,
   "320 mm of A/B discrepancy is still refused at 300 mm: %s" % (error,))
flat = safety.check_safety(pose(300.0, 150.0, mid, mid - 160.0,
                                mid + 160.0))
ok(flat[0], "the same 320 mm discrepancy with Z on the A/B midpoint is "
            "allowed - the check only applies off-centre, by design (%s)"
            % (flat[1] or "no error",))

print()
print("== the mechanical limits each refuse a move ==")
safety = build()
# Z far above the A/B midpoint walks the Z wagon off its rail.
ok(not safety.check_move(Move(level(300.0, 150.0, 0.0),
                              pose(300.0, 150.0, 300.0, 0.0, 0.0))),
   "driving Z 300 mm above the A/B midpoint is refused")
ok("Z wagon" in safety.last_error, "as a rail limit: %s"
   % (safety.last_error,))

safety = build()
ok(not safety.check_move(Move(level(300.0, 150.0, 5.0),
                              level(300.0, 150.0, -5.0))),
   "lifting a level bed past the nozzle is refused")
ok("collision" in safety.last_error, "as a collision: %s"
   % (safety.last_error,))

safety = build()
# Lifts near their rail tops, nozzle inside the A/B rail keep-out in Y.
ok(not safety.check_move(Move(level(300.0, 150.0, 5.0),
                              level(300.0, 40.0, 5.0))),
   "moving the nozzle to Y40 with the lifts near their rail tops is "
   "refused")
ok("rail" in safety.last_error, "as the A/B rail keep-out: %s"
   % (safety.last_error,))

print()
print("== the middle of the move is sampled, not only the ends ==")
# Both endpoints clear the A/B rail keep-out - the first because Y is
# beyond it, the second because the lifts have risen past the rail tops -
# but halfway through, the lifts are still low and Y is already inside.
safety = build()
start = level(300.0, 90.0, 5.0)
end = level(300.0, 40.0, 25.0)
ok(safety.check_safety(start)[0], "start: lifts low but Y90 is clear")
ok(safety.check_safety(end)[0], "end: Y40 but the lifts are above the rails")
mid_pos = [(s + e) / 2 for s, e in zip(start, end)]
ok(mid_pos[3] < RAIL_LIMIT and mid_pos[2] < RAIL_LIMIT
   and mid_pos[1] < Y_KEEPOUT,
   "midpoint: lifts at %.1f (under %.1f) with Y %.1f (under %.1f)"
   % (mid_pos[2], RAIL_LIMIT, mid_pos[1], Y_KEEPOUT))
ok(not safety.check_move(Move(start, end)),
   "the move between two safe endpoints is refused")
ok("rail" in safety.last_error and "Y=65.00" in safety.last_error,
   "on the midpoint's own position, not an endpoint's: %s"
   % (safety.last_error,))

print()
print("== a pure X/Y move is judged where the lifts stand ==")
safety = build()
pure_xy = Move(level(300.0, 90.0, 5.0), level(300.0, 40.0, 5.0))
ok(not any(pure_xy.axes_d[i] for i in (2, 3, 4)),
   "the move has no lift motion at all")
ok(not safety.check_move(pure_xy),
   "it is still refused, because the lifts are near their rail tops")
safety = build()
ok(safety.check_move(Move(level(300.0, 90.0, 100.0),
                          level(300.0, 40.0, 100.0))),
   "the same X/Y move passes with the bed 100 mm up")

print()
print("== the status a macro reads ==")
safety = build()
safety.check_move(Move(level(300.0, 150.0, 80.0), level(300.0, 150.0, 90.0)))
status = safety.get_status(0.)
ok(status['is_safe'] and status['last_error'] == "",
   "a safe move leaves is_safe True and no error")
safety.check_move(Move(level(300.0, 150.0, 5.0), level(300.0, 150.0, -5.0)))
status = safety.get_status(0.)
ok(not status['is_safe'] and "collision" in status['last_error'],
   "a refused move leaves is_safe False and the reason: %s"
   % (status['last_error'],))

print()
if FAIL:
    print("%d FAILURE(S):" % (len(FAIL),))
    for f in FAIL:
        print("  ! " + f)
    sys.exit(1)
print("All CartesianXY3ZSafety checks passed.")
