# BED_JOINT_VERIFY: check a calibration by probing +-tilt pairs
#
# Each bed-fixed spot is probed level and at +tilt and -tilt about one
# axis.  With the right geometry the model puts the spot at the same
# height in every pose.  The half difference between +tilt and -tilt
# isolates a horizontal pivot error: it grows with sin(tilt), and the
# spot's unevenness, any common height offset and the nozzle tip shape
# cancel in it.  The pivot shift that removes it is the verification
# result:
#
#   pitch pairs (Z against A/B):  all pivots' Y, true minus configured
#   roll pairs (A against B):     all pivots' X, true minus configured
#
# The same error is what a non-planar print sees as a tilt-dependent gap
# (+-shift * sin(tilt) between faces leaning opposite ways), so the result
# carries over to prints made with this geometry.  Spots spread along Y
# (pitch) and X (roll) show whether the shift is common to all joints or
# belongs to one joint.
#
# This file may be distributed under the terms of the GNU GPLv3 license.
from __future__ import annotations

import math
import re
from dataclasses import dataclass, field, replace

from .geometry import BedModel, Geometry
from .plan import LEVEL

DEFAULT_VERIFY_SPOTS = ((300.0, 110.0), (300.0, 160.0), (300.0, 210.0),
                        (150.0, 160.0), (450.0, 160.0))
DEFAULT_VERIFY_TILT = 10.0
DEFAULT_VERIFY_REPEATS = 2
MAX_VERIFY_TILT = 15.0
# A shift this small (mm) counts as zero, whatever the repeatability.
SHIFT_TOLERANCE = 0.10
# Finite-difference step (mm) for the shift sensitivities: the heights are
# linear in the shift to well below the probe noise over this range.
STEP = 0.1
# Tilt angle at which the result is also stated as a print gap (deg).
PRINT_TILT = 60.0

Y_FIELDS = ('y_a', 'y_b', 'y_z')
X_FIELDS = ('x_a', 'x_b', 'x_z')
Z_FIELDS = ('z_a', 'z_b', 'z_z')

_LABEL = re.compile(r'^roll(-?[\d.]+)_pitch(-?[\d.]+)$')


def verify_angles(tilt: float = DEFAULT_VERIFY_TILT,
                  repeats: int = DEFAULT_VERIFY_REPEATS):
    """(roll, pitch) run order: level, the pitch pairs, level, the roll
    pairs, level.  Pitch and roll never follow each other directly (the
    safety module refuses moving A without B)."""
    t = float(tilt)
    pitch = [(0.0, t), (0.0, -t)] * repeats
    roll = [(t, 0.0), (-t, 0.0)] * repeats
    return [LEVEL] + pitch + [LEVEL] + roll + [LEVEL]


def angles_of(label: str):
    """(roll, pitch) of a plan label; (0, 0) for the level poses."""
    match = _LABEL.match(label)
    if not match:
        return LEVEL
    return float(match.group(1)), float(match.group(2))


def geometry_from_calibration(data: dict, base: Geometry) -> Geometry:
    """Pivots and depths of a machine-calibrated JSON (rails.A/B/Z origin
    + offset, the file Grasshopper reads) on top of base, which keeps the
    zero offsets and the pose centre."""
    try:
        rails = data['rails']
        values = {}
        for joint, names in (('A', ('x_a', 'y_a', 'z_a')),
                             ('B', ('x_b', 'y_b', 'z_b')),
                             ('Z', ('x_z', 'y_z', 'z_z'))):
            origin, offset = rails[joint]['origin'], rails[joint]['offset']
            for i, name in enumerate(names):
                values[name] = float(origin[i]) + float(offset[i])
    except (KeyError, IndexError, TypeError, ValueError) as e:
        raise ValueError("not a machine-calibrated JSON (rails.A/B/Z "
                         "origin and offset): %s" % (e,))
    return replace(base, **values)


def _shifted(geometry: Geometry, fields, amount: float) -> Geometry:
    return replace(geometry, **{f: getattr(geometry, f) + amount
                                for f in fields})


def _heights(geometry: Geometry, touches):
    """Per touch: the model's world height of the spot's surface at the
    probe tip.  Constant over all touches when the geometry is right (up
    to the spot's unevenness / n_z, which cancels in a +-tilt pair)."""
    model = BedModel(geometry)
    poses = {}
    out = []
    for t in touches:
        pose = poses.get(t.commands)
        if pose is None:
            pose = poses[t.commands] = model.pose(*t.commands)
        out.append(pose.height_at((t.qx, t.qy, geometry.surface_z),
                                  t.x, t.y))
    return out


def _mean(values):
    return sum(values) / len(values) if values else None


@dataclass
class AxisResult:
    """One tilt axis ('pitch' or 'roll')."""

    axis: str
    tilt: float                     # mean |tilt| of the pairs (deg)
    spots: list                     # [(spot, qx, qy)] with both signs
    half_difference: dict           # spot -> (h(+) - h(-)) / 2, mm
    symmetric: dict                 # spot -> (h(+) + h(-)) / 2 - h(level)
    shift_per_spot: dict            # spot -> shift removing its pair (mm)
    shift: float | None             # least squares over the spots (mm)
    repeat_spread: float | None     # largest repeat difference (mm)
    uncertainty: float | None       # shift change for that spread (mm)
    split: dict = field(default_factory=dict)   # e.g. {'A/B': .., 'Z': ..}

    @property
    def spread(self):
        values = list(self.shift_per_spot.values())
        return max(values) - min(values) if len(values) > 1 else 0.0

    def to_dict(self):
        return {'axis': self.axis, 'tilt': self.tilt,
                'spots': [list(s) for s in self.spots],
                'half_difference': self.half_difference,
                'symmetric': self.symmetric,
                'shift_per_spot': self.shift_per_spot, 'shift': self.shift,
                'repeat_spread': self.repeat_spread,
                'uncertainty': self.uncertainty, 'split': self.split}


@dataclass
class VerifyResult:
    pitch: AxisResult | None
    roll: AxisResult | None
    level_drift: float | None       # spread of the level poses (mm)

    def to_dict(self):
        return {'pitch': self.pitch.to_dict() if self.pitch else None,
                'roll': self.roll.to_dict() if self.roll else None,
                'level_drift': self.level_drift}


def _groups(touches, axis):
    """spot -> {'+': [i], '-': [i], 'level': [i]} for one tilt axis."""
    groups = {}
    for i, t in enumerate(touches):
        roll, pitch = angles_of(t.pose)
        g = groups.setdefault(t.spot, {'+': [], '-': [], 'level': [],
                                       'q': (t.qx, t.qy), 'tilt': []})
        if (roll, pitch) == LEVEL:
            g['level'].append(i)
            continue
        value, other = (pitch, roll) if axis == 'pitch' else (roll, pitch)
        if other != 0.0 or value == 0.0:
            continue
        g['+' if value > 0.0 else '-'].append(i)
        g['tilt'].append(abs(value))
    return {s: g for s, g in groups.items() if g['+'] and g['-']}


def _pair_values(heights, groups):
    half, sym = {}, {}
    for spot, g in groups.items():
        hp = _mean([heights[i] for i in g['+']])
        hm = _mean([heights[i] for i in g['-']])
        half[spot] = 0.5 * (hp - hm)
        if g['level']:
            sym[spot] = 0.5 * (hp + hm) - _mean([heights[i]
                                                  for i in g['level']])
    return half, sym


def _least_squares(columns, target):
    """x minimising |sum_k x_k * columns[k] + target| (small dense)."""
    n = len(columns)
    normal = [[sum(a * b for a, b in zip(columns[i], columns[j]))
               for j in range(n)] for i in range(n)]
    rhs = [-sum(a * b for a, b in zip(columns[i], target))
           for i in range(n)]
    if n == 1:
        return [rhs[0] / normal[0][0]] if normal[0][0] else None
    det = normal[0][0] * normal[1][1] - normal[0][1] * normal[1][0]
    scale = normal[0][0] * normal[1][1]
    if not scale or abs(det) < 1e-6 * scale:
        return None         # the spots cannot tell the two apart
    return [(rhs[0] * normal[1][1] - normal[0][1] * rhs[1]) / det,
            (normal[0][0] * rhs[1] - rhs[0] * normal[1][0]) / det]


def _axis(geometry, touches, axis):
    groups = _groups(touches, axis)
    if not groups:
        return None
    spots = sorted(groups)
    fields = Y_FIELDS if axis == 'pitch' else X_FIELDS
    base = _heights(geometry, touches)
    half, sym = _pair_values(base, groups)
    moved, _ = _pair_values(
        _heights(_shifted(geometry, fields, STEP), touches), groups)
    slope = {s: (moved[s] - half[s]) / STEP for s in spots}
    per_spot = {s: -half[s] / slope[s] for s in spots if abs(slope[s]) > 1e-9}
    solved = _least_squares([[slope[s] for s in spots]],
                            [half[s] for s in spots])
    # Repeatability: the largest difference between repeats of one pose at
    # one spot, and what it does to the shift.  None without repeats.
    spread = None
    for g in groups.values():
        for sign in ('+', '-'):
            values = [base[i] for i in g[sign]]
            if len(values) > 1:
                spread = max(spread or 0.0, max(values) - min(values))
    mean_slope = _mean([abs(slope[s]) for s in spots])
    uncertainty = (0.5 * spread / mean_slope
                   if spread is not None and mean_slope else None)
    # Which joints: A/B against Z for pitch, A against B for roll.
    parts = ((('A/B', ('y_a', 'y_b')), ('Z', ('y_z',))) if axis == 'pitch'
             else (('A', ('x_a',)), ('B', ('x_b',))))
    columns = []
    for _name, names in parts:
        shifted, _ = _pair_values(
            _heights(_shifted(geometry, names, STEP), touches), groups)
        columns.append([(shifted[s] - half[s]) / STEP for s in spots])
    split = _least_squares(columns, [half[s] for s in spots])
    tilt = _mean([v for g in groups.values() for v in g['tilt']])
    return AxisResult(
        axis=axis, tilt=tilt, spots=[(s,) + groups[s]['q'] for s in spots],
        half_difference=half, symmetric=sym, shift_per_spot=per_spot,
        shift=solved[0] if solved else None, repeat_spread=spread,
        uncertainty=uncertainty,
        split=({name: value for (name, _), value in zip(parts, split)}
               if split else {}))


def analyse(geometry: Geometry, touches) -> VerifyResult:
    touches = list(touches)
    heights = _heights(geometry, touches)
    levels = {}
    for t, h in zip(touches, heights):
        if angles_of(t.pose) == LEVEL:
            levels.setdefault(t.spot, []).append(h)
    drift = [max(v) - min(v) for v in levels.values() if len(v) > 1]
    return VerifyResult(pitch=_axis(geometry, touches, 'pitch'),
                        roll=_axis(geometry, touches, 'roll'),
                        level_drift=max(drift) if drift else None)


def _limit(result: AxisResult) -> float:
    """What counts as zero: SHIFT_TOLERANCE, or twice the repeat
    uncertainty when the probe repeats worse than that."""
    return max(SHIFT_TOLERANCE, 2.0 * (result.uncertainty or 0.0))


def _verdict(result: AxisResult, coordinate: str, faces: str):
    limit = _limit(result)
    shift = result.shift
    gap = abs(shift) * math.sin(math.radians(PRINT_TILT))
    if abs(shift) <= limit and result.spread <= limit:
        return ("  OK: pivot %s within %.2f mm (prints: gap within +-%.2f "
                "at %g deg)" % (coordinate, limit, gap, PRINT_TILT))
    lines = ["  pivot %s is %+.2f mm off (true - configured): prints get "
             "+-%.2f mm gap between %s at %g deg"
             % (coordinate, shift, gap, faces, PRINT_TILT)]
    if result.spread <= limit:
        lines.append("  the same at every spot: move all three pivots' %s "
                     "by %+.2f in the calibration" % (coordinate, shift))
    else:
        lines.append("  differs between spots by %.2f mm: one joint, not a "
                     "common shift - see the per-joint split"
                     % result.spread)
    return "\n".join(lines)


def report_lines(result: VerifyResult, source: str,
                 geometry: Geometry | None = None):
    lines = ["BED_JOINT_VERIFY against %s" % source]
    if geometry is not None:
        lines.append("  pivots A(%.4f, %.4f, %.3f) B(%.4f, %.4f, %.3f) "
                     "Z(%.4f, %.4f, %.3f)" % (
                         geometry.x_a, geometry.y_a, geometry.z_a,
                         geometry.x_b, geometry.y_b, geometry.z_b,
                         geometry.x_z, geometry.y_z, geometry.z_z))
    for axis, coordinate, label, faces in (
            (result.pitch, 'Y', 'pitch', 'back and front faces'),
            (result.roll, 'X', 'roll', 'left and right faces')):
        if axis is None:
            lines.append("%s: no complete +-pairs" % label.capitalize())
            continue
        lines.append("%s +-%.1f deg, pivot %s shift per spot (true - "
                     "configured):" % (label.capitalize(), axis.tilt,
                                       coordinate))
        for spot, qx, qy in axis.spots:
            value = axis.shift_per_spot.get(spot)
            lines.append("  spot (%g, %g): %s  (half difference %+.3f mm%s)"
                         % (qx, qy, "%+.3f mm" % value if value is not None
                            else "-", axis.half_difference[spot],
                            ", symmetric %+.3f" % axis.symmetric[spot]
                            if spot in axis.symmetric else ""))
        if axis.shift is None:
            lines.append("  no common shift: the spots do not respond")
            continue
        if axis.repeat_spread is None:
            lines.append("  common shift %+.3f mm (no repeated pairs: "
                         "repeatability unknown)" % axis.shift)
        else:
            lines.append("  common shift %+.3f mm, repeat spread %.3f mm "
                         "(+-%.3f on the shift)"
                         % (axis.shift, axis.repeat_spread,
                            axis.uncertainty or 0.0))
        lines.append(_verdict(axis, coordinate, faces))
        # The split only means something when the spots disagree: a
        # common shift also moves the Z joint, which the split leaves out.
        if axis.split and axis.spread > _limit(axis):
            lines.append("  per joint (one joint off): " + ", ".join(
                "%s %+.3f" % item for item in axis.split.items()))
    if result.level_drift is not None:
        lines.append("Level pose drift over the run: %.3f mm"
                     % result.level_drift)
    return lines
