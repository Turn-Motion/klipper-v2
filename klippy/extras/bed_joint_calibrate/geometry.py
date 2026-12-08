# Kinematic model of the three-point tilting bed
#
# Naming, used throughout the package: each joint J (A, B or Z) has a pivot
# p_J = (x_J, y_J, z_J), the ball centre in world coordinates with the bed
# level and the plate top at z = 0 (so z_J is negative).  o_J is the lift's
# zero offset (endstop error) and u_J its command.  The lifts point down:
#
#     joint height  h_J = z_J - (u_J + o_J)
#
# A and B slide passively along X and Z along Y; the plate is rigid.
#
# This file may be distributed under the terms of the GNU GPLv3 license.
from __future__ import annotations

import math
from dataclasses import asdict, dataclass, fields

from . import linalg

JOINTS = ('a', 'b', 'z')
SLIDE_TOLERANCE = 1e-11         # mm, Newton convergence of the slide solve
SLIDE_ITERATIONS = 30


class Infeasible(ValueError):
    """The lift commands cannot be assembled with this geometry."""


@dataclass(frozen=True)
class Geometry:
    """Pivots, zero offsets and the pose centre of one machine."""

    x_a: float = -23.0
    y_a: float = 18.4
    x_b: float = 623.0
    y_b: float = 18.4
    x_z: float = 300.0
    y_z: float = 323.0
    z_a: float = -6.2625
    z_b: float = -6.2625
    z_z: float = -6.2625
    o_a: float = 0.0
    o_b: float = 0.0
    o_z: float = 0.0            # the height reference, never fitted
    surface_z: float = 0.0
    # Pose centre commands (the lift endstops).  Only used to place the
    # calibration poses; the fit uses the commands actually recorded.
    home_z: float = 438.8
    home_a: float = 439.0
    home_b: float = 439.8
    # Support datums from machine.toml, for writing pivots back.
    pos_a: tuple = (0.0, 0.0)
    pos_b: tuple = (600.0, 0.0)
    pos_z: tuple = (300.0, 300.0)

    @property
    def ab_spacing(self) -> float:
        """x_B - x_A, the roll lever."""
        return self.x_b - self.x_a

    @property
    def y_ab(self) -> float:
        """Mean Y of the A and B pivots."""
        return 0.5 * (self.y_a + self.y_b)

    @property
    def pitch_lever(self) -> float:
        """Y distance from the A-B axis to the Z pivot."""
        return self.y_z - self.y_ab

    def pivot(self, joint: str):
        """Level-pose pivot (x, y, z) of joint 'a', 'b' or 'z'."""
        return (getattr(self, 'x_' + joint), getattr(self, 'y_' + joint),
                getattr(self, 'z_' + joint))

    @classmethod
    def from_dict(cls, data: dict) -> "Geometry":
        names = {f.name for f in fields(cls)}
        vals = {}
        for key, value in data.items():
            if key not in names:
                continue
            vals[key] = tuple(float(v) for v in value) if isinstance(
                value, (list, tuple)) else float(value)
        return cls(**vals)

    def to_dict(self) -> dict:
        data = asdict(self)
        for joint in JOINTS:
            data['pos_' + joint] = list(data['pos_' + joint])
        return data


# ---- Small vector helpers ----

def sub(p, q):
    return (p[0] - q[0], p[1] - q[1], p[2] - q[2])


def cross(p, q):
    return (p[1] * q[2] - p[2] * q[1],
            p[2] * q[0] - p[0] * q[2],
            p[0] * q[1] - p[1] * q[0])


def unit(p):
    mag = math.sqrt(p[0] * p[0] + p[1] * p[1] + p[2] * p[2])
    if mag <= 0.0:
        raise Infeasible("degenerate joint triangle")
    return (p[0] / mag, p[1] / mag, p[2] / mag)


def dist2(p, q):
    d = sub(p, q)
    return d[0] * d[0] + d[1] * d[1] + d[2] * d[2]


def plate_frame(p_a, p_b, p_z):
    """Orthonormal frame (e1, e2, e3) of the plate from its three pivots:
    e1 along A->B, e3 the plate normal, e2 completing the triad."""
    e1 = unit(sub(p_b, p_a))
    e3 = unit(cross(e1, sub(p_z, p_a)))
    e2 = cross(e3, e1)
    return e1, e2, e3


# ---- Forward model ----

class BedPose:
    """Rigid transform of the plate for one set of lift commands.

    A point q fixed on the bed (given in level-pose world coordinates) is
    at  p = R (q - p_A0) + p_A  where p_A0 is A's level pivot and p_A its
    current position.
    """

    __slots__ = ('pivots', 'rotation', 'normal', '_origin', '_level_origin')

    def __init__(self, pivots, rotation, level_origin):
        self.pivots = pivots                    # current (p_A, p_B, p_Z)
        self.rotation = rotation
        # Plate +z in world coordinates.
        self.normal = (rotation[0][2], rotation[1][2], rotation[2][2])
        self._origin = pivots[0]
        self._level_origin = level_origin

    def to_world(self, q):
        """Current world position of bed point q."""
        d = sub(q, self._level_origin)
        r, o = self.rotation, self._origin
        return (r[0][0] * d[0] + r[0][1] * d[1] + r[0][2] * d[2] + o[0],
                r[1][0] * d[0] + r[1][1] * d[1] + r[1][2] * d[2] + o[1],
                r[2][0] * d[0] + r[2][1] * d[1] + r[2][2] * d[2] + o[2])

    def height_at(self, q, x, y):
        """World height at (x, y) of the surface plane through bed point q.

        Exact for a planar surface patch, and linear in q's z with slope
        1 / n_z - the fit relies on that for its analytic columns.
        """
        p = self.to_world(q)
        n = self.normal
        return p[2] - (n[0] * (x - p[0]) + n[1] * (y - p[1])) / n[2]

    def surface_height(self, x, y, surface=0.0):
        """World height of the plate surface at world (x, y).  surface is
        the surface z in the bed frame: a constant, or a function of the
        bed point (qx, qy) for an uneven bed."""
        qx, qy = bed_point_under(self, x, y)
        z = surface(qx, qy) if callable(surface) else surface
        return self.height_at((qx, qy, z), x, y)


def bed_point_under(pose, x, y, iterations=4):
    """Bed coordinates of the surface point at world (x, y): the rigid
    transform inverted in XY by fixed-point iteration."""
    qx, qy = x, y
    for _ in range(iterations):
        world = pose.to_world((qx, qy, 0.0))
        qx += x - world[0]
        qy += y - world[1]
    return qx, qy


class BedModel:
    """Lift commands + geometry -> current pivots -> rigid plate pose.

    The slides follow from keeping the three pivot-to-pivot distances at
    their level-pose lengths.  A closed form (exact for y_A == y_B, same
    as the printerkin reference) seeds a 3x3 Newton solve that handles
    y_A != y_B.
    """

    def __init__(self, geometry: Geometry):
        self.geometry = geometry
        self.level_pivots = tuple(geometry.pivot(j) for j in JOINTS)
        p_a, p_b, p_z = self.level_pivots
        self.d_ab2 = dist2(p_a, p_b)
        self.d_az2 = dist2(p_a, p_z)
        self.d_bz2 = dist2(p_b, p_z)
        self._level_frame = plate_frame(p_a, p_b, p_z)

    def joint_heights(self, u_z: float, u_a: float, u_b: float):
        """(h_A, h_B, h_Z): a larger command lowers the joint."""
        g = self.geometry
        return (g.z_a - (u_a + g.o_a), g.z_b - (u_b + g.o_b),
                g.z_z - (u_z + g.o_z))

    def pivots(self, u_z: float, u_a: float, u_b: float):
        """Current world pivots (p_A, p_B, p_Z) for the lift commands."""
        g = self.geometry
        h_a, h_b, h_z = self.joint_heights(u_z, u_a, u_b)
        slide_a, slide_b, slide_z = self._seed_slides(h_a, h_b, h_z)
        for _ in range(SLIDE_ITERATIONS):
            ax, bx, zy = g.x_a + slide_a, g.x_b + slide_b, g.y_z + slide_z
            residual = [
                (ax - bx) ** 2 + (g.y_a - g.y_b) ** 2 + (h_a - h_b) ** 2
                - self.d_ab2,
                (ax - g.x_z) ** 2 + (g.y_a - zy) ** 2 + (h_a - h_z) ** 2
                - self.d_az2,
                (bx - g.x_z) ** 2 + (g.y_b - zy) ** 2 + (h_b - h_z) ** 2
                - self.d_bz2]
            jacobian = [
                [2.0 * (ax - bx), -2.0 * (ax - bx), 0.0],
                [2.0 * (ax - g.x_z), 0.0, -2.0 * (g.y_a - zy)],
                [0.0, 2.0 * (bx - g.x_z), -2.0 * (g.y_b - zy)]]
            try:
                step = linalg.solve(jacobian, [-r for r in residual])
            except linalg.SingularMatrix:
                raise Infeasible("singular slide solve")
            slide_a += step[0]
            slide_b += step[1]
            slide_z += step[2]
            if max(abs(s) for s in step) < SLIDE_TOLERANCE:
                break
        else:
            raise Infeasible("slide solve did not converge")
        if any(math.isnan(s) for s in (slide_a, slide_b, slide_z)):
            raise Infeasible("slide solve diverged")
        return ((g.x_a + slide_a, g.y_a, h_a), (g.x_b + slide_b, g.y_b, h_b),
                (g.x_z, g.y_z + slide_z, h_z))

    def _seed_slides(self, h_a, h_b, h_z):
        """Closed-form slides with the A/B pivot Y averaged."""
        g = self.geometry
        y_ab = g.y_ab
        span2 = self.d_ab2 - (g.y_a - g.y_b) ** 2 - (h_b - h_a) ** 2
        if span2 <= 0.0:
            raise Infeasible("A-B link cannot span the commanded heights")
        span = math.sqrt(span2)
        rise_a, rise_b = h_z - h_a, h_z - h_b
        d_az2 = self.d_az2 - (g.y_a - y_ab) ** 2
        d_bz2 = self.d_bz2 - (g.y_b - y_ab) ** 2
        # Distance along the A-B axis from A to the Z pivot's foot.
        along = (span * span + rise_b * rise_b - rise_a * rise_a
                 - (d_bz2 - d_az2)) / (2.0 * span)
        slide_a = g.x_z - g.x_a - along
        slide_b = slide_a + span - g.ab_spacing
        reach2 = d_az2 - rise_a * rise_a - along * along
        if reach2 < 0.0:
            raise Infeasible("Z link cannot reach")
        reach = math.sqrt(reach2)
        lever = g.y_z - y_ab
        # Two mirror solutions; the assembled machine is the small slide.
        slide_z = min(reach - lever, -reach - lever, key=abs)
        return slide_a, slide_b, slide_z

    def pose(self, u_z: float, u_a: float, u_b: float) -> BedPose:
        pivots = self.pivots(u_z, u_a, u_b)
        frame = plate_frame(*pivots)
        level = self._level_frame
        # R = F F0^T, the frame vectors being the columns of F.
        rotation = [[sum(frame[k][i] * level[k][j] for k in range(3))
                     for j in range(3)] for i in range(3)]
        return BedPose(pivots, rotation, self.level_pivots[0])

    def spot_xy(self, pose: BedPose, qx: float, qy: float):
        """World XY where bed spot (qx, qy) sits in this pose."""
        p = pose.to_world((qx, qy, self.geometry.surface_z))
        return p[0], p[1]
