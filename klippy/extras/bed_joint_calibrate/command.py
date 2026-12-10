# BED_JOINT_CALIBRATE: probe tilted bed poses and fit the joint geometry
#
# Machine-side orchestration only; the model and the fit live in the other
# modules of this package and also run offline
# (scripts/bedjoint_calibrate.py).  See __init__.py for the method and the
# config reference.
#
# This file may be distributed under the terms of the GNU GPLv3 license.
from __future__ import annotations

import dataclasses
import json
import logging
import multiprocessing
import os
import shutil
import time
import traceback
from dataclasses import dataclass

import axis_roster

from . import export as move_export
from . import machine_toml, plancheck, report, touches as touch_log
from . import verify
from .fit import AUTO, DepthPrior, FitOptions, fit
from .geometry import BedModel, Geometry, Infeasible
from .plan import (DEFAULT_POSE_ANGLES, DEFAULT_SPOTS, ab_order_problems,
                   build_plan, describe, tilt_of)
from .touches import Touch

SECTION = 'bed_joint_calibrate'
LOG_PREFIX = 'bed_joint_calibrate-'
LAST_RESULT = LOG_PREFIX + 'last.json'
VERIFY_PREFIX = 'bed_joint_verify-'
MIN_PROBE_POINTS = 3
MIN_REACHABLE_SPOTS = 2
REACH_MARGIN = 1.0              # mm of lift travel kept below a trigger
# Spots whose expected contact commands are within this (mm) count as one
# height band when ordering the spots of a pose.
Z_TIE = 2.0
# A probe aimed down to a rail's limit is aimed this far (mm) inside it:
# the target is rounded on its way to probe.py, and Klipper refuses a
# probing move whose target lies even a micron past the rail.
RAIL_MARGIN = 0.01
FIT_PROGRESS_INTERVAL = 10.     # seconds between "Fitting..." messages
# Said at the start of every simulated run, and again when a simulated fit
# is asked to reach the config.  A run with [bed_joint_sim_probe] produces a
# complete, confident report - residuals, CONVERGED and all - from contacts
# that were computed rather than sensed.
SIMULATED_WARNING = (
    "!!! SIMULATED PROBE: [bed_joint_sim_probe] is configured, so the"
    " contacts are computed, not sensed. Nothing in this run measures"
    " this machine.")
# A probe that still reads triggered after the settle pause is polled
# (QUERY_PROBE style) this often, up to this long, before giving up.
SETTLE_POLL_MS = 100
SETTLE_TIMEOUT_MS = 3000
# "Probe triggered prior to movement" redoes the spot this many times.
PROBE_RETRIES = 2
EARLY_TRIGGER = "prior to movement"
# A spot whose probing fails with one of these is skipped and reported;
# any other error (a refused or out-of-range move) stops the run.
MEASUREMENT_FAILURES = (
    ("samples exceed", "probe samples spread beyond samples_tolerance"),
    ("No trigger", "no contact within probe_travel"),
    (EARLY_TRIGGER, "probe read triggered before moving, after retries"),
    ("still reads triggered", "probe did not settle"),
)
# More skipped spots than this (fraction of all planned) stops the run:
# the probe itself is then the problem.
MAX_SKIPPED_FRACTION = 0.25
# Toolhead axis order.  X, Y and the three lifts are the first five axes
# of every flavour that has lifts; anything a flavour adds (the rotary R of
# cartesianxy3zr) comes after them and is handled through the roster below.
AXIS_X, AXIS_Y, AXIS_Z, AXIS_A, AXIS_B = range(5)
LIFT_AXES = (('Z', AXIS_Z), ('A', AXIS_A), ('B', AXIS_B))
# A kinematic axis that is neither the gantry nor a bed lift is not part of
# the bed model, so it has to sit at its reference zero - within this much,
# in its own unit - for a run to describe the geometry it claims to.
REFERENCE_TOLERANCE = 0.01


def trigger_z(result):
    """The Z command at the trigger.  Upstream's probe returns a ProbeResult
    whose bed_z (index 2) has the probe's z_offset taken off; the toolhead
    Z is test_z.  The stand-in probes (simulator, export) return [x, y, z]."""
    if hasattr(result, 'test_z'):
        return result.test_z
    return result[AXIS_Z]
# [bed_joint_calibrate] geometry option -> Geometry field.
GEOMETRY_OPTIONS = (
    ('a_x', 'x_a'), ('a_y', 'y_a'), ('b_x', 'x_b'), ('b_y', 'y_b'),
    ('z_x', 'x_z'), ('z_y', 'y_z'), ('a_pivot_z', 'z_a'),
    ('b_pivot_z', 'z_b'), ('z_pivot_z', 'z_z'))
ENDSTOP_SECTIONS = (('o_a', 'stepper_a'), ('o_b', 'stepper_b'))


def _parse_pairs(config, option, default):
    """A flat comma/newline separated float list as (a, b) tuples."""
    raw = config.get(option, default)
    values = [float(tok) for tok in raw.replace('\n', ',').split(',')
              if tok.strip()]
    if len(values) % 2:
        raise config.error("%s in [%s] must contain value pairs"
                           % (option, config.get_name()))
    return list(zip(values[0::2], values[1::2]))


def _pairs_text(pairs):
    return ", ".join("%g,%g" % p for p in pairs)


@dataclass(frozen=True)
class MotionSettings:
    clearance: float            # bed below the surface for X/Y travel
    tilt_clearance: float       # extra drop while changing pose tilt
    probe_travel: float         # probing distance past the expected trigger
    park_margin: float          # park the bed this far short of its endstops
    probe_settle_ms: int        # pause before each probe (ms)
    expected_trigger_z: float   # commanded Z at trigger in the home pose
    xy_speed: float
    pose_speed: float


@dataclass(frozen=True)
class SpotTarget:
    """Where one bed spot is, and how high, in the current pose."""

    spot: int
    qx: float
    qy: float
    x: float
    y: float
    height: float


def probe_order(indices, xs, ys, expects):
    """The order to probe a pose's spots in.

    By expected contact command, highest first, so the bed passes through
    the pose's heights once instead of moving up and down between spots
    (Z moves are slow).  Spots within Z_TIE of each other form a band,
    probed along X starting on the bed's higher side (where the contact
    command is smaller), spots with the same X one after another, Y
    alternating from column to column.
    """
    indices = list(indices)
    mean_x = sum(xs[k] for k in indices) / len(indices)
    mean_e = sum(expects[k] for k in indices) / len(indices)
    slope = sum((xs[k] - mean_x) * (expects[k] - mean_e) for k in indices)
    # Higher side first: right first when the command falls to the right.
    x_sign = -1.0 if slope < 0.0 else 1.0
    bands = []
    for k in sorted(indices, key=lambda k: -expects[k]):
        if bands and expects[bands[-1][0]] - expects[k] <= Z_TIE:
            bands[-1].append(k)
        else:
            bands.append([k])
    order = []
    for band in bands:
        columns = {}
        for k in band:
            columns.setdefault(round(xs[k]), []).append(k)
        for n, x in enumerate(sorted(columns, key=lambda x: x_sign * x)):
            order += sorted(columns[x], key=lambda k: ys[k],
                            reverse=bool(n % 2))
    return order


def has_lifts(toolhead):
    """True for kinematics with X, Y and the Z/A/B lift rails."""
    rails = getattr(toolhead.get_kinematics(), 'rails', None)
    return rails is not None and len(rails) > AXIS_B


class Lifts:
    """The Z/A/B lifts and the X/Y gantry, as the toolhead exposes them."""

    def __init__(self, toolhead):
        self.toolhead = toolhead
        self._rails = toolhead.get_kinematics().rails

    def limits(self, da, db):
        """(floor, ceiling): the Z command range that keeps every lift in
        its rail at this tilt (at Z = e the lifts are e, e+da, e+db)."""
        z_range, a_range, b_range = [self._rails[axis].get_range()
                                     for _name, axis in LIFT_AXES]
        return (max(z_range[0], a_range[0] - da, b_range[0] - db),
                min(z_range[1], a_range[1] - da, b_range[1] - db))

    def xy_ranges(self):
        return [self._rails[AXIS_X].get_range(),
                self._rails[AXIS_Y].get_range()]

    def _per_lift(self, read):
        return {name: read(self._rails[axis]) for name, axis in LIFT_AXES}

    def endstops(self):
        return self._per_lift(
            lambda rail: rail.get_homing_info().position_endstop)

    def rotation_distances(self):
        return self._per_lift(
            lambda rail: rail.get_steppers()[0].get_rotation_distance()[0])

    def position(self):
        return self.toolhead.get_position()

    def tilt(self):
        """Current (A - Z, B - Z) command differences."""
        pos = self.position()
        return pos[AXIS_A] - pos[AXIS_Z], pos[AXIS_B] - pos[AXIS_Z]

    def move(self, u_z, da, db, speed):
        """Move all three lifts, keeping the tilt (da, db)."""
        self.toolhead.manual_move([None, None, u_z, u_z + da, u_z + db],
                                  speed)

    def dwell_ms(self, ms):
        self.toolhead.dwell(ms / 1000.)

    def move_xy(self, x, y, speed):
        self.toolhead.manual_move([x, y, None], speed)

    def note(self, text):
        """A comment for a recording toolhead (EXPORT=1); otherwise none."""
        note = getattr(self.toolhead, 'note', None)
        if note is not None:
            note(text)


class ProbeSession:
    """Probes the bed spots of every planned pose with the printer's own
    probe session (probe.py), which keeps the bed's tilt while probing.

    Moves, z_tilt style, for a tilted bed:
      - X/Y first: the nozzle goes over a pose's first spot before the bed
        rises there - from homing, with the bed still fully down;
      - the tilt changes at that spot, the bed a clearance below the
        surface there in both tilts, plus tilt_clearance;
      - between spots the bed waits a clearance below the surface along
        the path (the plate is a plane: below both ends clears the path);
      - each spot: approach to a clearance below the expected contact,
        then a probe aimed probe_travel past it;
      - at the end the bed parks level, park_margin short of its endstops.
    Collisions with the tools, gantry and joints are left to the machine's
    safety module, as for z_tilt.
    """

    def __init__(self, printer, gcmd, lifts, model, spots, settings,
                 prober=None):
        self.printer = printer
        self.gcmd = gcmd
        self.lifts = lifts
        self.model = model
        self.spots = spots
        self.settings = settings
        probe = printer.lookup_object('probe', None)
        if probe is None:
            raise gcmd.error("bed_joint_calibrate requires a [probe]")
        self.offsets = probe.get_offsets()
        # Simulation only: [bed_joint_sim_probe] stands in for the physical
        # contact, so the whole command can run without a bed.
        simulator = printer.lookup_object('bed_joint_sim_probe', None)
        self.prober = prober or simulator or probe
        # True only when the contacts really come from the simulator: the
        # EXPORT path brings its own prober and measures nothing at all.
        self.simulated = self.prober is simulator
        self.gcode = printer.lookup_object('gcode')
        self.trigger_height = None      # world height of a trigger
        self._trigger_refined = False
        self.skipped = []       # [{pose, spot, qx, qy, reason}]
        self.planned_spots = 0

    def run(self, poses):
        """poses: [(PlanPose, BedPose)].  Returns the touches."""
        # Every run, on the console: the probe log's "simulated" flag is
        # the only other trace, and nobody reads a log that looks fine.
        if self.simulated:
            self.gcmd.respond_info(SIMULATED_WARNING)
        # Expected trigger command for a spot = pose command + predicted
        # height - trigger height (heights move 1:1 with a common command
        # change).  The config value only has to be within a few mm; the
        # first contact pins it.
        first_pose, first_bed = poses[0]
        self.trigger_height = (first_pose.u_z
                               + self._targets(first_bed)[0].height
                               - self.settings.expected_trigger_z)
        touches = []
        session = self.prober.start_probe_session(self.gcmd)
        try:
            for number, (planned, bed_pose) in enumerate(poses, 1):
                self._probe_pose(session, planned, bed_pose, touches,
                                 "%d/%d" % (number, len(poses)))
            self._park()
        finally:
            session.end_probe_session()
        return touches

    def _targets(self, bed_pose):
        surface_z = self.model.geometry.surface_z
        targets = []
        for spot, (qx, qy) in enumerate(self.spots):
            x, y = self.model.spot_xy(bed_pose, qx, qy)
            targets.append(SpotTarget(
                spot, qx, qy, x, y,
                bed_pose.height_at((qx, qy, surface_z), x, y)))
        return targets

    def _nozzle_xy(self, target):
        return target.x - self.offsets[0], target.y - self.offsets[1]

    def _reachable(self, targets, expects, floor, ceiling):
        """Indices of the spots the gantry and the lifts can reach."""
        xy = self.lifts.xy_ranges()
        usable = []
        for k, (target, expect) in enumerate(zip(targets, expects)):
            nx, ny = self._nozzle_xy(target)
            if not (xy[0][0] <= nx <= xy[0][1]
                    and xy[1][0] <= ny <= xy[1][1]):
                continue
            if (expect - REACH_MARGIN >= floor
                    and expect + self.settings.clearance <= ceiling):
                usable.append(k)
        return usable

    def _current_pose(self):
        """(BedPose, Z command) of the lifts right now."""
        pos = self.lifts.position()
        return (self.model.pose(pos[AXIS_Z], pos[AXIS_A], pos[AXIS_B]),
                pos[AXIS_Z])

    def _here(self):
        pos = self.lifts.position()
        return pos[AXIS_X], pos[AXIS_Y]

    def _below(self, bed_pose, u_pose, *nozzle_points):
        """The Z command, at this pose's tilt, a clearance below the plate
        under each nozzle point - and so on the straight path between two
        of them, the plate being a plane.  u_pose is the Z command
        bed_pose was computed at (heights move 1:1 with Z)."""
        surface_z = self.model.geometry.surface_z
        highest = max(bed_pose.surface_height(nx + self.offsets[0],
                                              ny + self.offsets[1], surface_z)
                      for nx, ny in nozzle_points)
        return (u_pose + highest - self.trigger_height
                + self.settings.clearance)

    def _probe_pose(self, session, planned, bed_pose, touches, number):
        cfg = self.settings
        da, db = planned.u_a - planned.u_z, planned.u_b - planned.u_z
        targets = self._targets(bed_pose)
        expects = [planned.u_z + t.height - self.trigger_height
                   for t in targets]
        floor, ceiling = self.lifts.limits(da, db)
        usable = self._reachable(targets, expects, floor, ceiling)
        if len(usable) < MIN_REACHABLE_SPOTS:
            raise self.gcmd.error(
                "bed_joint_calibrate: pose roll=%.1f pitch=%.1f leaves "
                "fewer than %d reachable probe points - reduce the angle "
                "or move probe_points toward the pivot"
                % (planned.roll, planned.pitch, MIN_REACHABLE_SPOTS))
        if len(usable) < len(targets):
            self.gcmd.respond_info(
                "Pose %s: skipping %d spot(s) beyond reach"
                % (planned.label, len(targets) - len(usable)))
        # X/Y first: over the pose's first spot, at the current tilt, the
        # bed a clearance below the plate along the way.
        usable = probe_order(usable, [t.x for t in targets],
                             [t.y for t in targets], expects)
        first = self._nozzle_xy(targets[usable[0]])
        current_pose, current_u = self._current_pose()
        current_da, current_db = self.lifts.tilt()
        self._drop_to(self._below(current_pose, current_u, self._here(),
                                  first), current_da, current_db)
        self.lifts.note("to pose %s" % planned.label)
        self.lifts.move_xy(first[0], first[1], cfg.xy_speed)
        # Change tilt there, below the plate in both tilts.
        tilt_u = cfg.tilt_clearance + max(
            self._below(current_pose, current_u, first),
            self._below(bed_pose, planned.u_z, first))
        # Within every rail at both tilts: the bed reaches tilt_u at the
        # current tilt first.
        current_floor, current_ceiling = self.lifts.limits(current_da,
                                                           current_db)
        tilt_u = max(min(tilt_u, ceiling, current_ceiling), floor,
                     current_floor)
        self.lifts.move(tilt_u, current_da, current_db, cfg.pose_speed)
        self.lifts.move(tilt_u, da, db, cfg.pose_speed)
        self.gcmd.respond_info(
            "Pose %s: %s (Z=%.2f A=%.2f B=%.2f)"
            % (number, describe(planned.roll, planned.pitch), planned.u_z,
               planned.u_a, planned.u_b))
        self.planned_spots += len(usable)
        for k in usable:
            target = targets[k]
            nozzle = self._nozzle_xy(target)
            self.lifts.note("spot%d, bed (%g, %g)"
                            % (target.spot, target.qx, target.qy))
            travel = min(self._below(bed_pose, planned.u_z, self._here(),
                                     nozzle), ceiling)
            self.lifts.move(travel, da, db, cfg.pose_speed)
            self.lifts.move_xy(nozzle[0], nozzle[1], cfg.xy_speed)
            try:
                u_trigger, retries, extra_ms = self._probe_spot(
                    session, expects[k], floor, da, db)
            except self.printer.command_error as e:
                self._skip(planned, number, target, e)
                # Away from the nozzle, wherever the failure left the bed.
                self.lifts.move(min(max(self.lifts.position()[AXIS_Z],
                                        expects[k]) + cfg.clearance,
                                    ceiling), da, db, cfg.pose_speed)
                continue
            if not self._trigger_refined:
                shift = u_trigger - expects[k]
                self.trigger_height -= shift
                expects = [e + shift for e in expects]
                self._trigger_refined = True
            touches.append(Touch(planned.label, target.spot, target.qx,
                                 target.qy, target.x, target.y, u_trigger,
                                 u_trigger + da, u_trigger + db,
                                 retries=retries, settle_extra_ms=extra_ms))
            self.lifts.move(min(u_trigger + cfg.clearance, ceiling), da, db,
                            cfg.pose_speed)

    def _skip(self, planned, number, target, error):
        """Record a spot whose measurement failed, or re-raise anything
        that is not a measurement failure."""
        reason = next((why for text, why in MEASUREMENT_FAILURES
                       if text in str(error)), None)
        if reason is None:
            raise error
        self.skipped.append({'pose': planned.label, 'spot': target.spot,
                             'qx': target.qx, 'qy': target.qy,
                             'reason': reason})
        self.gcmd.respond_info(
            "Pose %s spot (%g, %g) skipped: %s (%s)"
            % (number, target.qx, target.qy, reason, error))
        if len(self.skipped) > MAX_SKIPPED_FRACTION * max(
                self.planned_spots, 1):
            raise self.printer.command_error(
                "bed_joint_calibrate: %d spots failed so far - stopping; "
                "check the probe (samples_tolerance, settling)"
                % len(self.skipped))

    def _probe_spot(self, session, expect, floor, da, db):
        """Approach, then the printer's probe (its samples, tolerance and
        retract).  Returns (Z command at trigger, retries, extra settle
        ms)."""
        cfg = self.settings
        approach = expect + cfg.clearance
        lowest = max(expect - cfg.probe_travel, floor + RAIL_MARGIN)
        if lowest >= approach:
            raise self.printer.command_error(
                "bed_joint_calibrate: probe window collapsed")
        params = dict(self.gcmd.get_command_parameters())
        params['PROBE_TRAVEL_LIMIT'] = "%.4f" % lowest
        probe_gcmd = self.gcode.create_gcode_command("", "", params)
        extra_ms = 0
        for attempt in range(PROBE_RETRIES + 1):
            self.lifts.move(approach, da, db, cfg.pose_speed)
            extra_ms += self._settle()
            try:
                session.run_probe(probe_gcmd)
            except self.printer.command_error as e:
                # The probe read triggered as a probing move started (the
                # first sample, or one after the retract between samples):
                # back off, settle and redo the spot.
                if EARLY_TRIGGER not in str(e) or attempt == PROBE_RETRIES:
                    raise
                self.gcmd.respond_info(
                    "Probe read triggered before moving at (%.1f, %.1f) - "
                    "retrying (%d of %d)" % (self._here() + (
                        attempt + 1, PROBE_RETRIES)))
                continue
            return (trigger_z(session.pull_probed_results()[0]), attempt,
                    extra_ms)

    def _settle(self):
        """Pause probe_settle_ms, then wait until the probe reads open;
        returns the extra wait (ms).  Some probes read triggered for a
        moment after the bed or gantry stops; a probing move started then
        fails at once."""
        self.lifts.dwell_ms(self.settings.probe_settle_ms)
        mcu_probe = getattr(self.prober, 'mcu_probe', None)
        query = getattr(mcu_probe, 'query_endstop', None)
        if query is None:
            return 0    # a stand-in probe (simulation, EXPORT=1)
        waited = 0
        while query(self.lifts.toolhead.get_last_move_time()):
            if waited >= SETTLE_TIMEOUT_MS:
                raise self.printer.command_error(
                    "bed_joint_calibrate: the probe still reads triggered "
                    "%d ms after the bed stopped at (%.1f, %.1f), with the "
                    "bed clear of the nozzle - check the probe"
                    % ((self.settings.probe_settle_ms + waited,)
                       + self._here()))
            self.lifts.dwell_ms(SETTLE_POLL_MS)
            waited += SETTLE_POLL_MS
        if waited:
            self.gcmd.respond_info(
                "Probe needed %d ms more to settle at (%.1f, %.1f)"
                % ((waited,) + self._here()))
        return waited

    def _drop_to(self, u_z, da, db):
        """Lower the bed to u_z (never raise it) at the given tilt."""
        if u_z > self.lifts.position()[AXIS_Z]:
            self.lifts.move(u_z, da, db, self.settings.pose_speed)

    def _park(self):
        """Leave the bed level and low, park_margin short of its endstops:
        driving into the switches could disturb the Z/A/B alignment."""
        geometry = self.model.geometry
        current_pose, current_u = self._current_pose()
        da, db = self.lifts.tilt()
        self._drop_to(self._below(current_pose, current_u, self._here())
                      + self.settings.tilt_clearance, da, db)
        level_a = geometry.home_a - geometry.home_z
        level_b = geometry.home_b - geometry.home_z
        park = (self.lifts.limits(level_a, level_b)[1]
                - self.settings.park_margin)
        self.lifts.move(max(park, self.lifts.position()[AXIS_Z]), level_a,
                        level_b, self.settings.pose_speed)


def _fit_job(geometry, touches, meta, job):
    """The whole fit and report as plain data; runs in a child process."""
    result = fit(geometry, touches, job['options'])
    tolerances = job['options'].tolerances
    endstops = meta.get('position_endstop')
    return {
        'lines': report.report_lines(result, tolerances, job['previous'],
                                     endstops=endstops,
                                     simulated=bool(meta.get('simulated'))),
        'accepted': report.is_accepted(result, tolerances),
        'result': report.result_to_dict(result, meta),
        'snippet': report.config_snippet(result.geometry),
        'overlay': machine_toml.overlay_text(
            result, meta, job['overlay_existing'], job['source']),
        'geometry': result.geometry.to_dict(),
    }


class BedJointCalibrate:
    def __init__(self, config):
        self.printer = config.get_printer()
        self.gcode = self.printer.lookup_object('gcode')
        self.machine_toml = config.get('machine_toml', None)
        self.calibration_toml = config.get('calibration_toml', None)
        self.geometry, self.meta, self.homes_configured = \
            self._read_geometry(config)
        self.pose_angles = _parse_pairs(
            config, 'pose_angles', _pairs_text(DEFAULT_POSE_ANGLES))
        self.probe_points = _parse_pairs(
            config, 'probe_points', _pairs_text(DEFAULT_SPOTS))
        if len(self.probe_points) < MIN_PROBE_POINTS:
            raise config.error("bed_joint_calibrate needs at least %d "
                               "probe_points" % MIN_PROBE_POINTS)
        self.probe_noise = config.getfloat('probe_noise', 0.01, above=0.)
        self.fit_options = self._read_fit_options(config)
        self.settings = MotionSettings(
            clearance=config.getfloat('clearance', 5., above=0.),
            tilt_clearance=config.getfloat('tilt_clearance', 10., above=0.),
            probe_travel=config.getfloat('probe_travel', 15., above=0.),
            park_margin=config.getfloat('park_margin', 10., minval=0.),
            probe_settle_ms=config.getint('probe_settle_ms', 500,
                                          minval=0),
            expected_trigger_z=config.getfloat('expected_trigger_z', 0.),
            xy_speed=config.getfloat('xy_speed', 50., above=0.),
            pose_speed=config.getfloat('pose_speed', 5., above=0.))
        self.output_dir = os.path.expanduser(
            config.get('output_dir', '/tmp'))
        # BED_JOINT_VERIFY: +-tilt pairs at bed-fixed spots, against this
        # section's geometry or a machine-calibrated JSON.
        self.verify_points = _parse_pairs(
            config, 'verify_points', _pairs_text(verify.DEFAULT_VERIFY_SPOTS))
        if len(self.verify_points) < 2:
            raise config.error("bed_joint_calibrate needs at least 2 "
                               "verify_points")
        self.verify_tilt = config.getfloat(
            'verify_tilt', verify.DEFAULT_VERIFY_TILT, above=0.,
            maxval=verify.MAX_VERIFY_TILT)
        self.verify_repeats = config.getint(
            'verify_repeats', verify.DEFAULT_VERIFY_REPEATS, minval=1)
        self.verify_calibration = config.get('verify_calibration', None)
        # The last fit: kept so the next pass starts from it and so
        # BED_JOINT_APPLY can stage it without probing again.
        self.last_fit = None
        self.gcode.register_command(
            'BED_JOINT_CALIBRATE', self.cmd_BED_JOINT_CALIBRATE,
            desc=self.cmd_BED_JOINT_CALIBRATE_help)
        self.gcode.register_command(
            'BED_JOINT_APPLY', self.cmd_BED_JOINT_APPLY,
            desc=self.cmd_BED_JOINT_APPLY_help)
        self.gcode.register_command(
            'BED_JOINT_VERIFY', self.cmd_BED_JOINT_VERIFY,
            desc=self.cmd_BED_JOINT_VERIFY_help)
    cmd_BED_JOINT_CALIBRATE_help = (
        "Probe tilted bed poses and fit the bed-joint geometry")
    cmd_BED_JOINT_APPLY_help = (
        "Stage the last bed-joint calibration for SAVE_CONFIG")
    cmd_BED_JOINT_VERIFY_help = (
        "Probe +-tilt pairs and report the pivot X/Y error of a calibration")

    # ---- Configuration ----

    def _read_geometry(self, config):
        """(Geometry, meta, homes_configured) from machine.toml or from
        this section's options."""
        if self.machine_toml:
            try:
                overlay = None
                if self.calibration_toml and os.path.exists(
                        self.calibration_toml):
                    overlay = machine_toml.load_toml(self.calibration_toml)
                geometry, meta = machine_toml.geometry_from_machine(
                    machine_toml.load_toml(self.machine_toml), overlay)
            except (OSError, ValueError, KeyError) as e:
                raise config.error("bed_joint_calibrate: cannot read %s: %s"
                                   % (self.machine_toml, e))
            for warning in meta['warnings']:
                logging.warning("bed_joint_calibrate: %s", warning)
            # machine.toml's `home` is a design value; the pose centre
            # comes from the rails' endstops at run time.
            return geometry, meta, False
        default_z = config.getfloat('joint_z', Geometry.z_z)
        defaults = Geometry()
        values = {}
        for option, name in GEOMETRY_OPTIONS:
            default = default_z if name.startswith('z_') \
                else getattr(defaults, name)
            values[name] = config.getfloat(option, default)
        values['o_a'] = config.getfloat('a_zero_offset', 0.)
        values['o_b'] = config.getfloat('b_zero_offset', 0.)
        homes_configured = config.get('home_z', None) is not None
        if homes_configured:
            for lift in ('z', 'a', 'b'):
                values['home_' + lift] = config.getfloat('home_' + lift)
        meta = {'rotation_distance': {}, 'depth_measured': {}, 'unit': {}}
        return Geometry(**values), meta, homes_configured

    def _read_fit_options(self, config):
        measured = dict(self.meta.get('depth_measured', {}))
        depth_sigma = config.getfloat('pivot_z_sigma', 0.1, above=0.)
        for joint in ('a', 'b', 'z'):
            value = config.getfloat('%s_pivot_z_measured' % joint, None)
            if value is not None:
                measured[joint] = (value, depth_sigma)
        tol_x = config.getfloat('tolerance_x', 0.05, above=0.)
        tol_y = config.getfloat('tolerance_y', 0.10, above=0.)
        tol_o = config.getfloat('tolerance_offset', 0.03, above=0.)
        tol_z = config.getfloat('tolerance_depth', 0.10, above=0.)
        return FitOptions(
            tied_y=config.getboolean('tied_ay', False),
            fit_depths=config.getchoice(
                'fit_depths', {'auto': AUTO, 'on': True, 'off': False},
                'auto'),
            prior=DepthPrior.make(
                measured,
                config.getfloat('probe_tip_radius', 0., minval=0.),
                self.probe_noise),
            bootstrap=config.getint('bootstrap', 50, minval=0),
            tolerances={
                'x_a': tol_x, 'x_b': tol_x, 'y_a': tol_y, 'y_b': tol_y,
                'y_ab': tol_y, 'x_z': tol_y, 'y_z': tol_y, 'o_a': tol_o,
                'o_b': tol_o, 'z_a': tol_z, 'z_b': tol_z, 'z_z': tol_z})

    # ---- The command ----

    def cmd_BED_JOINT_CALIBRATE(self, gcmd):
        force = gcmd.get_int('FORCE', 0)
        max_poses = gcmd.get_int('MAX_POSES', 0, minval=0)
        toolhead = self.printer.lookup_object('toolhead')
        if not has_lifts(toolhead):
            raise gcmd.error("bed_joint_calibrate needs kinematics with "
                             "Z/A/B bed lifts")
        lifts = Lifts(toolhead)
        geometry = self._run_geometry(lifts)
        model = BedModel(geometry)
        plan = build_plan(geometry, self.pose_angles)
        poses = self._solve_poses(gcmd, model, plan)
        self._check_order(gcmd, geometry, plan)
        self._check_plan(gcmd, geometry, plan, force)
        if max_poses:
            poses = poses[:max_poses]
        if gcmd.get_int('EXPORT', 0):
            self._check_homed(toolhead, gcmd)
            self._export(gcmd, toolhead, model, poses)
            return
        if gcmd.get_int('PLAN_ONLY', 0):
            return
        self._check_homed(toolhead, gcmd)
        session = ProbeSession(self.printer, gcmd, lifts, model,
                               self.probe_points, self.settings)
        touches = session.run(poses)

        meta = {k: v for k, v in self.meta.items() if k != 'warnings'}
        meta['rotation_distance'] = dict(
            self.meta.get('rotation_distance', {}),
            **lifts.rotation_distances())
        meta['position_endstop'] = lifts.endstops()
        meta['probe_offsets'] = list(session.offsets)
        meta['simulated'] = session.simulated
        meta['skipped'] = session.skipped
        other = dict(self._other_axes(toolhead))
        if other:
            meta['other_axes'] = other
        stamp = time.strftime('%Y%m%d-%H%M%S')
        log_path = self._write_json(
            gcmd, '%s%s.json' % (LOG_PREFIX, stamp),
            touch_log.log_to_dict(geometry, touches, meta))
        gcmd.respond_info("Probe log written to %s (%d touches)"
                          % (log_path, len(touches)))
        gcmd.respond_info(touch_log.probing_summary(touches))
        if session.skipped:
            gcmd.respond_info(
                "Skipped %d spot(s), the fit uses the rest:\n%s" % (
                    len(session.skipped), "\n".join(
                        "  %(pose)s spot (%(qx)g, %(qy)g): %(reason)s" % s
                        for s in session.skipped)))
        if max_poses:
            gcmd.respond_info("MAX_POSES=%d: probing check only, no fit"
                              % max_poses)
            return
        if gcmd.get_int('FIT', 1):
            options = dataclasses.replace(
                self.fit_options,
                bootstrap=gcmd.get_int('BOOTSTRAP',
                                       self.fit_options.bootstrap))
            self._fit_and_report(
                gcmd, geometry, touches, meta, stamp, log_path, options,
                apply=gcmd.get_int('APPLY', 0),
                write_overlay=gcmd.get_int('WRITE_OVERLAY', 0), force=force)

    def cmd_BED_JOINT_VERIFY(self, gcmd):
        """Probe +-tilt pairs at verify_points and report how far the
        geometry's pivots are off in X and Y.  Nothing is fitted or
        changed; the touches and the result go to output_dir."""
        toolhead = self.printer.lookup_object('toolhead')
        if not has_lifts(toolhead):
            raise gcmd.error("bed_joint_calibrate needs kinematics with "
                             "Z/A/B bed lifts")
        lifts = Lifts(toolhead)
        geometry, source = self._verify_geometry(gcmd, lifts)
        tilt = gcmd.get_float('TILT', self.verify_tilt, above=0.,
                              maxval=verify.MAX_VERIFY_TILT)
        repeats = gcmd.get_int('REPEATS', self.verify_repeats, minval=1)
        model = BedModel(geometry)
        plan = build_plan(geometry, verify.verify_angles(tilt, repeats))
        poses = self._solve_poses(gcmd, model, plan)
        self._check_order(gcmd, geometry, plan)
        gcmd.respond_info(
            "Verify %s: %d poses (+-%g deg pitch and roll, %d repeat(s)) x "
            "%d spots" % (source, len(plan), tilt, repeats,
                          len(self.verify_points)))
        if gcmd.get_int('EXPORT', 0):
            self._check_homed(toolhead, gcmd)
            self._export(gcmd, toolhead, model, poses,
                         spots=self.verify_points, prefix=VERIFY_PREFIX)
            return
        if gcmd.get_int('PLAN_ONLY', 0):
            return
        self._check_homed(toolhead, gcmd)
        session = ProbeSession(self.printer, gcmd, lifts, model,
                               self.verify_points, self.settings)
        touches = session.run(poses)
        result = verify.analyse(geometry, touches)
        lines = verify.report_lines(result, source, geometry)
        if session.skipped:
            lines.append("Skipped %d spot(s):\n%s" % (
                len(session.skipped), "\n".join(
                    "  %(pose)s spot (%(qx)g, %(qy)g): %(reason)s" % s
                    for s in session.skipped)))
        meta = {'verify': {'source': source, 'tilt': tilt,
                           'repeats': repeats,
                           'result': result.to_dict()},
                'position_endstop': lifts.endstops(),
                'probe_offsets': list(session.offsets),
                'simulated': session.simulated,
                'skipped': session.skipped}
        other = dict(self._other_axes(toolhead))
        if other:
            meta['other_axes'] = other
        log_path = self._write_json(
            gcmd, '%s%s.json' % (VERIFY_PREFIX, time.strftime(
                '%Y%m%d-%H%M%S')),
            touch_log.log_to_dict(geometry, touches, meta))
        lines.append("Probe log written to %s (%d touches)"
                     % (log_path, len(touches)))
        gcmd.respond_info("\n".join(lines))

    def _verify_geometry(self, gcmd, lifts):
        """(Geometry, description): this section's geometry, or the pivots
        of a machine-calibrated JSON (CALIBRATION= or verify_calibration)
        with this section's zero offsets and pose centre."""
        base = self._run_geometry(lifts)
        path = gcmd.get('CALIBRATION', self.verify_calibration)
        if not path:
            return base, "the [%s] geometry" % SECTION
        path = os.path.expanduser(path)
        try:
            with open(path) as fh:
                geometry = verify.geometry_from_calibration(json.load(fh),
                                                            base)
        except (OSError, ValueError) as e:
            raise gcmd.error("bed_joint_calibrate: cannot read %s: %s"
                             % (path, e))
        return geometry, os.path.basename(path)

    def _export(self, gcmd, toolhead, model, poses, spots=None,
                prefix=LOG_PREFIX):
        """EXPORT=1: the run's moves as a G-code file, nothing moved."""
        spots = self.probe_points if spots is None else spots
        recorder = move_export.RecordingToolhead(toolhead)
        nominal = move_export.NominalProbe(self.printer, model, recorder)
        session = ProbeSession(
            self.printer, move_export.CommentGcmd(gcmd, recorder),
            Lifts(recorder),
            model, spots, self.settings, prober=nominal)
        nominal.calibration = session
        try:
            touches = len(session.run(poses))
        except self.printer.command_error as e:
            recorder.note("STOPPED: %s" % (e,))
            touches = None
        minutes = recorder.seconds / 60.
        meta = {'poses': len(poses), 'probe_points': len(spots),
                'touches': touches if touches is not None else '-',
                'moves': recorder.moves,
                'estimated_minutes': '%.0f (constant speed, no '
                                     'acceleration)' % minutes}
        path = self._path('%s%s-moves.gcode'
                          % (prefix, time.strftime('%Y%m%d-%H%M%S')))
        try:
            os.makedirs(self.output_dir, exist_ok=True)
            with open(path, 'w') as fh:
                fh.write('\n'.join(move_export.header(meta, recorder.start)
                                   + recorder.lines) + '\n')
        except OSError as e:
            raise gcmd.error("Cannot write %s: %s" % (path, e))
        if touches is None:
            raise gcmd.error("bed_joint_calibrate: the planned run stops "
                             "early - see the STOPPED line in %s" % path)
        gcmd.respond_info(
            "Planned moves written to %s: %d poses, %d touches, %d moves, "
            "~%.0f min at the configured speeds (acceleration not "
            "included).  Nothing was moved." % (
                path, len(poses), touches, recorder.moves, minutes))

    def _run_geometry(self, lifts):
        """The configured geometry with the pose centre at the rails'
        endstops, unless home_* was configured."""
        if self.homes_configured:
            return self.geometry
        endstops = lifts.endstops()
        if len(endstops) < len(LIFT_AXES):
            return self.geometry
        return dataclasses.replace(
            self.geometry, home_z=endstops['Z'], home_a=endstops['A'],
            home_b=endstops['B'])

    def _solve_poses(self, gcmd, model, plan):
        """[(PlanPose, BedPose)]; refuses a pose the plate cannot take, so
        a bad pose list is corrected rather than silently thinned."""
        poses = []
        for planned in plan:
            try:
                poses.append((planned, model.pose(*planned.commands)))
            except Infeasible as e:
                raise gcmd.error(
                    "bed_joint_calibrate: pose roll=%.1f pitch=%.1f is not "
                    "reachable (%s)" % (planned.roll, planned.pitch, e))
        return poses

    def _check_order(self, gcmd, geometry, plan):
        """Refuse, before any motion, a pose order with a tilt change that
        moves A without B or B without A: the machine's safety module
        refuses such a move."""
        problems = ab_order_problems(geometry, plan)
        if not problems:
            return
        lines = []
        for number, pose, before in problems:
            (a0, b0), (a1, b1) = tilt_of(before), tilt_of(pose)
            lines.append("  pose %d (%s) after %s: A moves %.2f mm, B %.2f mm"
                         % (number, describe(pose.roll, pose.pitch),
                            "the homed bed" if number == 1 else "pose %d (%s)"
                            % (number - 1, describe(before.roll,
                                                    before.pitch)),
                            abs(a1 - a0), abs(b1 - b0)))
        raise gcmd.error(
            "bed_joint_calibrate: pose_angles order moves A and B apart "
            "(the safety module refuses moving one without the other):\n%s\n"
            "Put a level pose (0, 0) or a mixed roll+pitch pose between them"
            % "\n".join(lines))

    def _check_plan(self, gcmd, geometry, plan, force):
        options = self.fit_options
        check = plancheck.plan_check(
            geometry, plan, self.probe_points, self.probe_noise,
            options.tied_y, options.tolerances,
            options.fit_depths is not False, options.prior)
        level = sum(1 for p in plan if p.roll == 0.0 and p.pitch == 0.0)
        gcmd.respond_info(
            "Plan: %d poses (%d tilted + %d level) x %d spots, run order:\n%s"
            % (len(plan), len(plan) - level, level, len(self.probe_points),
               "\n".join("  %d. %s" % (i, describe(p.roll, p.pitch))
                         for i, p in enumerate(plan, 1))))
        gcmd.respond_info(
            "Predicted 1-sigma: %s (cond %.3g)" % (", ".join(
                "%s=%.3f" % item for item in check.sigmas.items()),
                check.condition))
        if check.depth_failing:
            gcmd.respond_info(
                "Note: joint depths not resolvable with this plan (%s) - "
                "they will be held at their configured pivot.z unless "
                "measured values are given"
                % ", ".join("%s %.3f > %.3f" % f
                            for f in check.depth_failing))
        if check.ok:
            return
        message = ("plan check fails: %s - extend pose_angles (see "
                   "scripts/bedjoint_calibrate.py plan) or set tied_ay"
                   % ", ".join("%s %.3f > %.3f" % f for f in check.failing))
        if not force:
            raise gcmd.error("bed_joint_calibrate: " + message)
        gcmd.respond_info("WARNING: " + message + " (FORCE=1)")

    def _other_axes(self, toolhead):
        """(letter, position) of each kinematic axis that is neither the X/Y
        gantry nor a bed lift - the rotary R on cartesianxy3zr.

        The bed model is a function of the three lifts alone, so such an
        axis changes which physical points of the plate the planned spots
        land on without changing anything the fit can see."""
        names = axis_roster.get_axis_names(self.printer)
        bed = set(axis_roster.get_bed_axes(self.printer))
        position = toolhead.get_position()
        return [(names[i].upper(), position[i])
                for i in range(len(names))
                if i not in bed and names[i] not in 'xy']

    def _check_homed(self, toolhead, gcmd):
        curtime = self.printer.get_reactor().monotonic()
        homed = toolhead.get_status(curtime)['homed_axes']
        # Every kinematic axis, not a fixed list: the run moves the gantry
        # and all three lifts, and on a flavour with a rotary axis the
        # plate's orientation has to be known as well.
        missing = [a for a in axis_roster.get_axis_names(self.printer)
                   if a not in homed]
        if missing:
            # An axis without an endstop (a rotary chuck) is referenced by
            # SET_KINEMATIC_POSITION rather than homed, so name both ways.
            raise self.printer.command_error(
                "Must reference %s before BED_JOINT_CALIBRATE /"
                " BED_JOINT_VERIFY - G28, or SET_KINEMATIC_POSITION for an"
                " axis with no endstop" % ''.join(missing).upper())
        away = ["%s%+.3f" % (name, value)
                for name, value in self._other_axes(toolhead)
                if abs(value) > REFERENCE_TOLERANCE]
        if not away:
            return
        message = ("the bed is not at its reference orientation (%s) - the"
                   " joint model is a function of the lifts alone, so a run"
                   " at another angle probes different points of the plate"
                   " and cannot be compared with one at zero"
                   % ", ".join(away))
        if not gcmd.get_int('FORCE', 0):
            raise gcmd.error("bed_joint_calibrate: " + message)
        gcmd.respond_info("WARNING: " + message + " (FORCE=1)")

    # ---- Fit, report, apply ----

    def _path(self, name):
        return os.path.join(self.output_dir, name)

    def _write_json(self, gcmd, name, data):
        path = self._path(name)
        try:
            os.makedirs(self.output_dir, exist_ok=True)
            with open(path, 'w') as fh:
                json.dump(data, fh, indent=1)
        except OSError as e:
            raise gcmd.error("Cannot write %s: %s" % (path, e))
        return path

    @staticmethod
    def _read_text(path):
        if not path or not os.path.exists(path):
            return None
        with open(path) as fh:
            return fh.read()

    def _previous_result(self):
        try:
            text = self._read_text(self._path(LAST_RESULT))
            return json.loads(text) if text is not None else None
        except (OSError, ValueError):
            return None

    def _background(self, func, *args):
        """Run func(*args) in a child process while the reactor keeps
        running (the shaper_calibrate pattern).  Runs inline when klippy's
        process helpers are unavailable, as in the offline tests."""
        try:
            import queuelogger
        except ImportError:
            return func(*args)
        parent_conn, child_conn = multiprocessing.Pipe()

        def wrapper():
            queuelogger.clear_bg_logging()
            try:
                child_conn.send((False, func(*args)))
            except Exception:
                child_conn.send((True, traceback.format_exc()))
            child_conn.close()
        process = multiprocessing.Process(target=wrapper)
        process.daemon = True
        process.start()
        reactor = self.printer.get_reactor()
        eventtime = last_report = reactor.monotonic()
        while process.is_alive():
            if eventtime > last_report + FIT_PROGRESS_INTERVAL:
                last_report = eventtime
                self.gcode.respond_info("Fitting...", log=False)
            eventtime = reactor.pause(eventtime + .1)
        failed, payload = parent_conn.recv()
        process.join()
        parent_conn.close()
        if failed:
            logging.error("bed_joint_calibrate: fit failed:\n%s", payload)
            raise self.printer.command_error(
                "Fit failed - see klippy.log; the probe log is saved and "
                "can be fitted offline")
        return payload

    def _fit_and_report(self, gcmd, geometry, touches, meta, stamp,
                        log_path, options, apply, write_overlay, force):
        job = {'options': options,
               'previous': self._previous_result(),
               'overlay_existing': self._read_text(self.calibration_toml),
               'source': "bed_joint_calibrate %s, log %s" % (
                   time.strftime('%Y-%m-%d'), os.path.basename(log_path))}
        out = self._background(_fit_job, geometry, touches, meta, job)
        for line in out['lines'] + out['snippet'].splitlines():
            gcmd.respond_info(line)
        fragment = self._path('%s%s.toml' % (LOG_PREFIX, stamp))
        with open(fragment, 'w') as fh:
            fh.write(out['overlay'])
        gcmd.respond_info("Overlay written to %s" % fragment)
        saved = dict(out['result'], accepted=out['accepted'],
                     overlay_file=fragment)
        self._write_json(gcmd, '%s%s-result.json' % (LOG_PREFIX, stamp),
                         saved)
        self._write_json(gcmd, LAST_RESULT, saved)
        self.last_fit = {'accepted': out['accepted'],
                         'geometry': out['geometry'],
                         'endstops': meta.get('position_endstop', {}),
                         'simulated': bool(meta.get('simulated')),
                         'overlay': out['overlay']}
        if out['accepted']:
            # Later passes start from the fit; the config is only
            # changed by BED_JOINT_APPLY + SAVE_CONFIG.
            self.geometry = Geometry.from_dict(out['geometry'])
            gcmd.respond_info(
                "The next BED_JOINT_CALIBRATE starts from this fit. Once a "
                "pass reports CONVERGED: BED_JOINT_APPLY, then SAVE_CONFIG.")
        else:
            gcmd.respond_info("Fit not accepted - the next pass starts from "
                              "the previous geometry.")
        if write_overlay or apply:
            self._apply_last(gcmd, apply, write_overlay, force)

    def cmd_BED_JOINT_APPLY(self, gcmd):
        self._apply_last(gcmd, True, gcmd.get_int('WRITE_OVERLAY', 0),
                         gcmd.get_int('FORCE', 0))

    def _load_last_fit(self):
        """The last fit from disk, e.g. after a restart."""
        saved = self._previous_result()
        if not saved or 'accepted' not in saved:
            return None
        overlay = self._read_text(saved.get('overlay_file'))
        meta = saved.get('meta', {})
        return {'accepted': saved['accepted'],
                'geometry': saved['geometry'],
                'endstops': meta.get('position_endstop', {}),
                'simulated': bool(meta.get('simulated')),
                'overlay': overlay}

    def _apply_last(self, gcmd, stage, write_overlay, force):
        last = self.last_fit or self._load_last_fit()
        if last is None:
            raise gcmd.error("No bed-joint calibration result - run "
                             "BED_JOINT_CALIBRATE first")
        if not last['accepted'] and not force:
            raise gcmd.error("The last fit was not accepted - nothing "
                             "written or staged (FORCE=1 overrides)")
        if last.get('simulated'):
            # Both paths below put numbers where the machine reads them:
            # the staged endstops go to printer.cfg on SAVE_CONFIG, and the
            # overlay is the calibration the slicer solves against.
            if not force:
                raise gcmd.error(
                    "The last fit came from [bed_joint_sim_probe]: its"
                    " geometry and endstops are invented, so nothing was"
                    " written or staged. Remove the section and calibrate"
                    " against the bed, or FORCE=1 to write it anyway.")
            gcmd.respond_info(
                "WARNING: writing a fit that came from"
                " [bed_joint_sim_probe] - this geometry and these endstops"
                " are invented, not measured (FORCE=1).")
        if write_overlay:
            if last['overlay'] is None:
                raise gcmd.error("The last fit's overlay file is missing")
            self._update_overlay(gcmd, last['overlay'])
        if stage:
            self._apply(gcmd, last)

    def _update_overlay(self, gcmd, text):
        path = self.calibration_toml
        if not path:
            raise gcmd.error("WRITE_OVERLAY=1 needs calibration_toml")
        if os.path.exists(path):
            shutil.copyfile(path, path + '.bak')
        with open(path, 'w') as fh:
            fh.write(text)
        gcmd.respond_info("Updated %s (backup .bak)" % path)

    def _apply(self, gcmd, fitted):
        """Stage a fit for SAVE_CONFIG."""
        configfile = self.printer.lookup_object('configfile')
        settings = configfile.get_status(
            self.printer.get_reactor().monotonic()).get('settings', {})
        geometry = fitted['geometry']
        values = report.klipper_values(Geometry.from_dict(geometry))
        staged = []
        for (section, option), value in values.items():
            if section.lower() in settings:
                configfile.set(section, option, value)
                staged.append("[%s] %s" % (section, option))
        # The physical switch point of a lift is position_endstop + o,
        # with the endstop the fit was measured against - so applying the
        # same fit twice gives the same value.
        for offset, section in ENDSTOP_SECTIONS:
            stepper = settings.get(section)
            if not stepper or 'position_endstop' not in stepper:
                continue
            measured_against = fitted['endstops'].get(
                section[-1].upper(), stepper['position_endstop'])
            endstop = float(measured_against) + geometry[offset]
            shift = endstop - float(stepper['position_endstop'])
            configfile.set(section, 'position_endstop', "%.4f" % endstop)
            staged.append("[%s] position_endstop" % section)
            # The rail itself did not move: what the fit corrected is where
            # its switch is known to be, so every coordinate the rail is
            # labelled with shifts by the same amount.  Both ends have to
            # come along.
            #
            # position_max, because it is the over-travel stop just past
            # the switch - raising it only when the switch rises above it
            # would leave a lowered switch with the stop still above it,
            # and the rail would then accept moves past the switch.
            #
            # position_min, because position_max - position_min is the
            # span home_vertical_axes_together interpolates the coordinated
            # bed homing against: moving one end alone changes this rail's
            # span, and a span that no longer matches the other two tilts
            # the bed on the way up.
            for option in ('position_max', 'position_min'):
                limit = stepper.get(option)
                if limit is None:
                    continue
                configfile.set(section, option, "%.4f" % (float(limit)
                                                          + shift))
                staged.append("[%s] %s" % (section, option))
        # Without machine.toml this section carries the geometry; the
        # offsets now live in the endstops.
        if not self.machine_toml:
            for option, name in GEOMETRY_OPTIONS:
                configfile.set(SECTION, option, "%.4f" % geometry[name])
            configfile.set(SECTION, 'a_zero_offset', "0")
            configfile.set(SECTION, 'b_zero_offset', "0")
            staged.append("[%s] geometry" % SECTION)
        gcmd.respond_info(
            "Staged for SAVE_CONFIG: %s. SAVE_CONFIG restarts Klipper (a few "
            "seconds); home again afterwards." % ", ".join(staged))


def load_config(config):
    return BedJointCalibrate(config)
