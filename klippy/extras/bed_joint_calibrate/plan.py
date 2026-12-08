# Calibration pose plans: which bed tilts to probe, and in what order
#
# This file may be distributed under the terms of the GNU GPLv3 license.
from __future__ import annotations

import math
from dataclasses import dataclass

from .geometry import Geometry

LEVEL = (0.0, 0.0)

# The run order, one (roll, pitch) pose per entry in degrees; (0, 0) is the
# level bed.  Roll at several magnitudes (A/B pivot X), pitch likewise
# (pivot Y and the lever), mixed poses to separate y_A from y_B; the level
# pose at the start, middle and end measures drift over the run.  The
# order keeps A and B moving together at every tilt change (see
# ab_order_problems): the rolls and the pitches are separated by a level
# pose.
DEFAULT_POSE_ANGLES = (
    LEVEL, (5, 0), (-5, 0), (10, 0), (-10, 0), (15, 0), (-15, 0),
    LEVEL, (0, 5), (0, -5), (0, 10), (0, -10), (8, 8), (-8, 8), (10, -8),
    (-10, -8), LEVEL,
)
# The machine's safety module counts a lift as moving from this distance
# (mm) and refuses a move of A without B or B without A.
AB_MOVING = 1.0

# Bed coordinates (level-pose world XY), spread wide on the 600 x 300
# plate: angular resolution scales with the probing baseline.  Kept out of
# the front strip (Y < 77) where the machine's safety model forbids the
# nozzle while A or B is near the top of its rail - the bed is there when
# probing.
DEFAULT_SPOTS = ((100.0, 110.0), (500.0, 110.0), (300.0, 180.0),
                 (120.0, 250.0), (480.0, 250.0))

HOME_LABEL = 'home'


@dataclass(frozen=True)
class PlanPose:
    """One planned bed pose: its label, nominal tilt and lift commands."""

    label: str
    roll: float
    pitch: float
    u_z: float
    u_a: float
    u_b: float

    @property
    def commands(self):
        return (self.u_z, self.u_a, self.u_b)


def pose_commands(geometry: Geometry, roll_deg: float, pitch_deg: float):
    """(u_z, u_a, u_b) that tilt the bed by roughly the given angles.

    Small-slide approximation about the home commands.  The angles only
    label the pose; the fit uses the commands actually recorded.
    """
    half = 0.5 * geometry.ab_spacing * math.sin(math.radians(roll_deg))
    lever = geometry.pitch_lever * math.sin(math.radians(pitch_deg))
    return (geometry.home_z - lever, geometry.home_a + half,
            geometry.home_b - half)


def tilt_pose(geometry: Geometry, roll: float, pitch: float) -> PlanPose:
    return PlanPose("roll%g_pitch%g" % (roll, pitch), roll, pitch,
                    *pose_commands(geometry, roll, pitch))


def home_pose(geometry: Geometry, index: int) -> PlanPose:
    return PlanPose("%s%d" % (HOME_LABEL, index), 0.0, 0.0,
                    *pose_commands(geometry, 0.0, 0.0))


def tilt_of(pose: PlanPose):
    """(A - Z, B - Z) command differences: the tilt as the lifts see it."""
    return pose.u_a - pose.u_z, pose.u_b - pose.u_z


def ab_move_together(before, after) -> bool:
    """True when a tilt change from `before` to `after` (A - Z, B - Z, at a
    fixed Z, as the calibration changes tilt) moves A and B together in the
    safety module's sense: both by AB_MOVING or more, or neither."""
    moved_a = abs(after[0] - before[0]) >= AB_MOVING
    moved_b = abs(after[1] - before[1]) >= AB_MOVING
    return moved_a == moved_b


def ab_order_problems(geometry: Geometry, plan):
    """[(number, pose, before)] for every pose whose tilt change, from the
    pose before it (the homed, level bed for the first), moves A without B
    or B without A.  The safety module refuses those moves; a level or a
    mixed pose in between avoids them."""
    problems = []
    before = home_pose(geometry, 0)
    for number, pose in enumerate(plan, 1):
        if not ab_move_together(tilt_of(before), tilt_of(pose)):
            problems.append((number, pose, before))
        before = pose
    return problems


def order_poses(geometry: Geometry, tilts, levels: int = 3):
    """Tilted poses in a run order that keeps A and B together at every
    tilt change, with the level pose at the start, near the middle and at
    the end (levels times in all).  Each next pose is the nearest one the
    current pose can move to; a level pose is put in where none can."""
    def ok(a, b):
        return ab_move_together(tilt_of(tilt_pose(geometry, *a)),
                                tilt_of(tilt_pose(geometry, *b)))
    remaining = list(tilts)
    order = [LEVEL]
    while remaining:
        current = order[-1]
        valid = [t for t in remaining if ok(current, t)]
        if valid:
            nearest = min(valid, key=lambda t: abs(t[0] - current[0])
                          + abs(t[1] - current[1]))
            order.append(nearest)
            remaining.remove(nearest)
        elif current != LEVEL:
            order.append(LEVEL)
        else:
            order += remaining      # unreachable: reported by the check
            break
    if order[-1] != LEVEL:
        order.append(LEVEL)
    # More level poses, each where it fits nearest the middle of the run.
    for _ in range(max(levels - order.count(LEVEL), 0)):
        spots = [i for i in range(1, len(order))
                 if LEVEL not in (order[i - 1], order[i])
                 and ok(order[i - 1], LEVEL) and ok(LEVEL, order[i])]
        if not spots:
            break
        middle = len(order) / 2.0
        at = min(spots, key=lambda i: abs(i - middle))
        order.insert(at, LEVEL)
    return order


def build_plan(geometry: Geometry, angles=DEFAULT_POSE_ANGLES):
    """The poses in the given order; each (0, 0) is a level pose, numbered
    in order (home1, home2, ...) so drift over the run can be measured."""
    plan = []
    for roll, pitch in angles:
        if (roll, pitch) == LEVEL:
            plan.append(home_pose(geometry, sum(p.roll == 0.0 and p.pitch
                                                == 0.0 for p in plan) + 1))
        else:
            plan.append(tilt_pose(geometry, roll, pitch))
    return plan


def with_level_poses(tilts, repeats: int = 3):
    """Tilted poses with the level pose added at the start, evenly in
    between, and at the end (repeats times in all)."""
    tilts = list(tilts)
    if repeats <= 1:
        return [LEVEL] + tilts
    angles = [LEVEL]
    done = 0
    for k in range(repeats - 2):
        cut = int(round((k + 1) * len(tilts) / (repeats - 1)))
        angles += tilts[done:cut] + [LEVEL]
        done = cut
    return angles + tilts[done:] + [LEVEL]


def describe(roll: float, pitch: float) -> str:
    """'level', 'roll +10', 'pitch -3' or 'roll -10, pitch +10'."""
    parts = ["%s %+g" % (name, value)
             for name, value in (("roll", roll), ("pitch", pitch)) if value]
    return ", ".join(parts) or "level"


def pose_angles_text(angles) -> str:
    """A pose_angles config value: one pose per line, commented."""
    return "\n".join("  %g, %g%s# %s" % (r, p, " " * max(1, 10 - len(
        "%g, %g" % (r, p))), describe(r, p)) for r, p in angles)


def candidate_angles(max_roll: int = 15, max_pitch: int = 10, step: int = 5):
    """Grid of (roll, pitch) candidates for pose selection, level excluded."""
    return [(float(r), float(p))
            for r in range(-max_roll, max_roll + 1, step)
            for p in range(-max_pitch, max_pitch + 1, step)
            if (r, p) != (0, 0)]
