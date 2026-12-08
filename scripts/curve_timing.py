# Standalone move timing for the XYZAB planner
#
# A faithful port of Klipper's lookahead planner, with NO klippy imports, so
# it can be dropped into an optimiser that cannot run Klipper.  Given a chain
# of moves - a curved print line, say - it returns the time each one takes and
# the total.
#
# It reproduces, in order:
#   * the fork's move_d rule: max(xy_dist, |dz|, |da|, |db|), not a norm
#   * the three-group speed limiter from the cartesianxy3z/2h kinematics
#   * junction velocities from square_corner_velocity (junction deviation)
#   * the backward lookahead pass, including the second-order smoothed pass
#   * the trapezoid solve
#
# Verified against the real planner by scripts/curve_timing_verify.py, which
# diffs every move against Klipper's own output.
#
# Two things it does not model:
#   * the derived U/V carriages.  They only move when the bed pose changes, so
#     a print curve is unaffected; pass uv_rate_fn to handle bed-pose moves.
#   * input shaping, which changes step timing but not move duration.
#
# This file may be distributed under the terms of the GNU GPLv3 license.
import math

# Klipper flushes the queue in 250ms windows.  Partial flushes are designed to
# give the same answer as one full flush, so timing a chain in one pass is
# equivalent - see LookAheadQueue.flush() and its peak_cruise_v2 handling.
NUM_AXES = 6                    # X Y Z A B E
MOTION_AXES = 5                 # X Y Z A B - E is not part of the geometry
ZAB = (2, 3, 4)


class Limits:
    """Machine limits.  Defaults match the Turn V2 [printer] section."""
    def __init__(self, max_velocity=100., max_accel=3000.,
                 max_z_velocity=8.4, max_z_accel=300.,
                 max_h_velocity=8.4, max_h_accel=300.,
                 square_corner_velocity=5., minimum_cruise_ratio=0.5,
                 instant_corner_velocity=1.,
                 nozzle_diameter=0.4, filament_diameter=1.75,
                 max_extrude_only_velocity=None,
                 max_extrude_only_accel=None):
        self.max_velocity = max_velocity
        self.max_accel = max_accel
        self.max_z_velocity = max_z_velocity
        self.max_z_accel = max_z_accel
        self.max_h_velocity = max_h_velocity
        self.max_h_accel = max_h_accel
        self.square_corner_velocity = square_corner_velocity
        self.minimum_cruise_ratio = minimum_cruise_ratio
        # [extruder] instantaneous_corner_velocity
        self.instant_corner_velocity = instant_corner_velocity
        # Derived exactly as ToolHead._calc_junction_deviation() does.
        self.junction_deviation = (square_corner_velocity**2
                                   * (math.sqrt(2.) - 1.) / max_accel)
        self.max_accel_to_decel = max_accel * (1. - minimum_cruise_ratio)
        # PrinterExtruder's defaults, which gate retractions and
        # extrude-only moves.
        filament_area = math.pi * (filament_diameter * .5)**2
        def_ratio = 4. * nozzle_diameter**2 / filament_area
        self.max_e_velocity = (max_velocity * def_ratio
                               if max_extrude_only_velocity is None
                               else max_extrude_only_velocity)
        self.max_e_accel = (max_accel * def_ratio
                            if max_extrude_only_accel is None
                            else max_extrude_only_accel)


class Move:
    def __init__(self, limits, start_pos, end_pos, speed):
        self.limits = limits
        self.start_pos = tuple(start_pos)
        self.end_pos = tuple(end_pos)
        self.accel = limits.max_accel
        self.junction_deviation = limits.junction_deviation
        velocity = min(speed, limits.max_velocity)
        self.is_kinematic_move = True
        self.axes_d = axes_d = [end_pos[i] - start_pos[i]
                                for i in range(NUM_AXES)]
        # The fork takes the LARGEST group rather than a Euclidean norm, so
        # every time and ratio below lives in that space.
        xy_move_d = math.sqrt(axes_d[0]**2 + axes_d[1]**2)
        self.move_d = move_d = max(xy_move_d, abs(axes_d[2]),
                                   abs(axes_d[3]), abs(axes_d[4]))
        if move_d < .000000001:
            # Extrude-only move
            self.end_pos = tuple(list(start_pos[:5]) + [end_pos[5]])
            for i in range(5):
                axes_d[i] = 0.
            self.move_d = move_d = abs(axes_d[5])
            inv_move_d = 1. / move_d if move_d else 0.
            self.accel = 99999999.9
            velocity = speed
            self.is_kinematic_move = False
        else:
            inv_move_d = 1. / move_d
        self.axes_r = [d * inv_move_d for d in axes_d]
        self.min_move_t = move_d / velocity if velocity else 0.
        self.max_start_v2 = 0.
        self.max_cruise_v2 = velocity**2
        self.delta_v2 = 2.0 * move_d * self.accel
        self.max_smoothed_v2 = 0.
        self.smooth_delta_v2 = 2.0 * move_d * limits.max_accel_to_decel
        self.next_junction_v2 = 999999999.9
        self.start_v = self.cruise_v = self.end_v = 0.
        self.accel_t = self.cruise_t = self.decel_t = 0.

    def limit_speed(self, speed, accel):
        speed2 = speed**2
        if speed2 < self.max_cruise_v2:
            self.max_cruise_v2 = speed2
            self.min_move_t = self.move_d / speed
        self.accel = min(self.accel, accel)
        self.delta_v2 = 2.0 * self.move_d * self.accel
        self.smooth_delta_v2 = min(self.smooth_delta_v2, self.delta_v2)

    def calc_junction(self, prev_move):
        if not self.is_kinematic_move or not prev_move.is_kinematic_move:
            return
        # Extruder junction: only bites where the flow RATIO changes, so it is
        # inert along a curve extruding at a constant mm/mm.
        diff_r = self.axes_r[5] - prev_move.axes_r[5]
        if diff_r:
            extruder_v2 = (self.limits.instant_corner_velocity
                           / abs(diff_r))**2
        else:
            extruder_v2 = self.max_cruise_v2
        max_start_v2 = min(extruder_v2, self.max_cruise_v2,
                           prev_move.max_cruise_v2, prev_move.next_junction_v2,
                           prev_move.max_start_v2 + prev_move.delta_v2)
        axes_r = self.axes_r
        prev_axes_r = prev_move.axes_r
        junction_cos_theta = -sum(axes_r[i] * prev_axes_r[i]
                                  for i in range(MOTION_AXES))
        sin_theta_d2 = math.sqrt(max(0.5 * (1.0 - junction_cos_theta), 0.))
        cos_theta_d2 = math.sqrt(max(0.5 * (1.0 + junction_cos_theta), 0.))
        one_minus_sin_theta_d2 = 1. - sin_theta_d2
        if one_minus_sin_theta_d2 > 0. and cos_theta_d2 > 0.:
            R_jd = sin_theta_d2 / one_minus_sin_theta_d2
            move_jd_v2 = R_jd * self.junction_deviation * self.accel
            pmove_jd_v2 = R_jd * prev_move.junction_deviation * prev_move.accel
            quarter_tan_theta_d2 = .25 * sin_theta_d2 / cos_theta_d2
            move_centripetal_v2 = self.delta_v2 * quarter_tan_theta_d2
            pmove_centripetal_v2 = prev_move.delta_v2 * quarter_tan_theta_d2
            max_start_v2 = min(max_start_v2, move_jd_v2, pmove_jd_v2,
                               move_centripetal_v2, pmove_centripetal_v2)
        self.max_start_v2 = max_start_v2
        self.max_smoothed_v2 = min(
            max_start_v2,
            prev_move.max_smoothed_v2 + prev_move.smooth_delta_v2)

    def set_junction(self, start_v2, cruise_v2, end_v2):
        half_inv_accel = .5 / self.accel
        accel_d = (cruise_v2 - start_v2) * half_inv_accel
        decel_d = (cruise_v2 - end_v2) * half_inv_accel
        cruise_d = self.move_d - accel_d - decel_d
        self.start_v = start_v = math.sqrt(start_v2)
        self.cruise_v = cruise_v = math.sqrt(cruise_v2)
        self.end_v = end_v = math.sqrt(end_v2)
        self.accel_t = (accel_d / ((start_v + cruise_v) * 0.5)
                        if (start_v + cruise_v) > 0. else 0.)
        self.cruise_t = cruise_d / cruise_v if cruise_v > 0. else 0.
        self.decel_t = (decel_d / ((end_v + cruise_v) * 0.5)
                        if (end_v + cruise_v) > 0. else 0.)

    @property
    def move_t(self):
        return self.accel_t + self.cruise_t + self.decel_t


def apply_kinematic_limits(move, limits, uv_rate_fn=None):
    """The three-group limiter from CartesianXY3Z2H.check_move().

    Each group - XY, the Z/A/B bed screws, the derived U/V carriages - runs at
    its own maximum, and the slowest one sets the pace.
    """
    if not move.is_kinematic_move:
        return
    axes_d = move.axes_d
    moving_zab = [i for i in ZAB if axes_d[i]]
    if not moving_zab:
        # Pure XY move: the kinematics returns before limiting, so the move
        # keeps max_velocity / max_accel.
        return
    xy_move_d = math.sqrt(axes_d[0]**2 + axes_d[1]**2)
    uv_rate = uv_rate_fn(move) if uv_rate_fn is not None else []

    t_xy = xy_move_d / limits.max_velocity if xy_move_d > 0. else 0.
    t_zab = max(abs(axes_d[i]) / limits.max_z_velocity for i in moving_zab)
    t_uv = max([r / limits.max_h_velocity for r in uv_rate] or [0.])
    t_total = max(t_xy, t_zab, t_uv)
    if t_total <= 0.:
        return
    effective_v = move.move_d / t_total

    accel_limits = []
    if xy_move_d > 0.:
        accel_limits.append(limits.max_accel * move.move_d / xy_move_d)
    zab_max_d = max(abs(axes_d[i]) for i in moving_zab)
    accel_limits.append(limits.max_z_accel * move.move_d / zab_max_d)
    uv_peak = max(uv_rate) if uv_rate else 0.
    if uv_peak > 0.:
        accel_limits.append(limits.max_h_accel * move.move_d / uv_peak)
    move.limit_speed(effective_v, min(accel_limits))


def apply_extruder_limits(move, limits):
    """PrinterExtruder.check_move().

    Only extrude-only moves and retractions are limited; a normal extruding
    XY move keeps the kinematic limits.
    """
    axis_r = move.axes_r[5]
    if not axis_r:
        return
    if (not move.axes_d[0] and not move.axes_d[1]) or axis_r < 0.:
        inv_extrude_r = 1. / abs(axis_r)
        move.limit_speed(limits.max_e_velocity * inv_extrude_r,
                         limits.max_e_accel * inv_extrude_r)


def flush(queue):
    """LookAheadQueue.flush() with lazy=False - the chain ends at rest."""
    delayed = []
    next_end_v2 = next_smoothed_v2 = peak_cruise_v2 = 0.
    for i in range(len(queue) - 1, -1, -1):
        move = queue[i]
        reachable_start_v2 = next_end_v2 + move.delta_v2
        start_v2 = min(move.max_start_v2, reachable_start_v2)
        reachable_smoothed_v2 = next_smoothed_v2 + move.smooth_delta_v2
        smoothed_v2 = min(move.max_smoothed_v2, reachable_smoothed_v2)
        if smoothed_v2 < reachable_smoothed_v2:
            if (smoothed_v2 + move.smooth_delta_v2 > next_smoothed_v2
                    or delayed):
                peak_cruise_v2 = min(move.max_cruise_v2, (
                    smoothed_v2 + reachable_smoothed_v2) * .5)
                if delayed:
                    mc_v2 = peak_cruise_v2
                    for m, ms_v2, me_v2 in reversed(delayed):
                        mc_v2 = min(mc_v2, ms_v2)
                        m.set_junction(min(ms_v2, mc_v2), mc_v2,
                                       min(me_v2, mc_v2))
                    del delayed[:]
            cruise_v2 = min((start_v2 + reachable_start_v2) * .5,
                            move.max_cruise_v2, peak_cruise_v2)
            move.set_junction(min(start_v2, cruise_v2), cruise_v2,
                              min(next_end_v2, cruise_v2))
        else:
            delayed.append((move, start_v2, next_end_v2))
        next_end_v2 = start_v2
        next_smoothed_v2 = smoothed_v2


def plan(segments, limits=None, uv_rate_fn=None):
    """Time a chain of moves.

    segments: [(start_pos, end_pos, speed), ...] with positions as
              (x, y, z, a, b, e) in millimetres - e cumulative, as the
              toolhead sees it - and speed in mm/s.

    Returns (total_seconds, [Move, ...]).  The chain is assumed to start and
    end at rest, which is what a single print line does.
    """
    if limits is None:
        limits = Limits()
    queue = []
    for start_pos, end_pos, speed in segments:
        move = Move(limits, start_pos, end_pos, speed)
        if move.move_d <= 0.:
            continue
        # Same order as ToolHead.move(): kinematics first, then the extruder.
        if move.is_kinematic_move:
            apply_kinematic_limits(move, limits, uv_rate_fn)
        apply_extruder_limits(move, limits)
        if queue:
            move.calc_junction(queue[-1])
        queue.append(move)
    if not queue:
        return 0., []
    flush(queue)
    return sum(m.move_t for m in queue), queue


def path_time(points, speed, limits=None, extrude_per_mm=0.):
    """Convenience wrapper: time a polyline.

    points: [(x, y), ...] or [(x, y, z, a, b), ...]
    speed:  mm/s, either one value for the whole path or one per segment
    """
    if len(points) < 2:
        return 0.
    speeds = speed if isinstance(speed, (list, tuple)) else None
    segments = []
    e = 0.
    prev = tuple(points[0]) + (0.,) * (5 - len(points[0]))
    prev_pos = prev + (e,)
    for i in range(1, len(points)):
        cur = tuple(points[i]) + (0.,) * (5 - len(points[i]))
        d = math.sqrt(sum((cur[j] - prev[j])**2 for j in range(2)))
        e += d * extrude_per_mm
        cur_pos = cur + (e,)
        segments.append((prev_pos, cur_pos,
                         speeds[i - 1] if speeds else speed))
        prev, prev_pos = cur, cur_pos
    return plan(segments, limits)[0]
