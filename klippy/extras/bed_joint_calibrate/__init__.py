# Bed-joint geometry calibration for the tilting-table kinematics
#
# Probes the bed at a set of deliberately tilted poses and fits, by least
# squares, the pivot of each joint (A, B, Z) and the A/B endstop errors.
# Works with and without [bed_joint_carriages]: the fit involves only the
# Z/A/B bed joints, and the derived U/V carriages follow every commanded
# pose automatically.  APPLY stages a_joint_home_x / b_joint_home_x there.
#
# Package layout:
#   geometry.py      Geometry, the kinematic model (lifts -> plate pose)
#   plan.py          pose plans
#   touches.py       probe touches and their log file
#   fit.py           the least-squares fit and its uncertainties
#   plancheck.py     predicted uncertainties and pose selection
#   simulate.py      synthetic touches (plan check, demo, tests)
#   machine_toml.py  machine.toml in, calibration overlay out
#   report.py        acceptance, convergence, report text, config values
#   command.py       the BED_JOINT_CALIBRATE G-code command
#   export.py        EXPORT=1: the planned moves as a G-code file
#   cli.py           offline use: scripts/bedjoint_calibrate.py
#   linalg.py        small dense linear algebra
#
# Method, per pass (normally two passes):
#   0. Once per unit: check each lift's rotation_distance with a dial
#      indicator, and measure each pivot's depth (plate top to ball centre).
#      Step scale cannot be fitted - an A/B scale error looks exactly like
#      a different A-B spacing - so it is only recorded.
#   1. Home.  Z_TILT_ADJUST is not required: probing runs in raw toolhead
#      coordinates (z_tilt's G-code offsets do not apply), so the fitted
#      zero offsets are the true endstop errors relative to Z.
#   2. Plan check: the predicted 1-sigma of every value for the planned
#      poses and spots.  A joint position or zero offset beyond tolerance
#      refuses the run (FORCE=1 overrides); pivot depths the plan cannot
#      resolve are reported and held at their measured values.
#   3. Probe.  probe_points are spots fixed on the BED: for each pose the
#      module computes where the spot has moved and probes it there.  The
#      poses run in the listed order; the level pose, listed at the start,
#      middle and end, measures drift.  Each touch is the printer's own
#      probe (probe.py: its samples, tolerance and retract; Z/A/B move
#      by a common delta, which keeps the tilt), aimed with
#      PROBE_TRAVEL_LIMIT past the expected
#      contact.  Moves, z_tilt style: X/Y first, then the bed rises over
#      the spot; between spots it waits a clearance below the surface along
#      the path; at the end it parks level, park_margin short of the
#      endstops.  Collisions are left to the machine's safety module.
#      A spot whose measurement fails (samples beyond samples_tolerance,
#      no contact, early triggers after retries, a probe that does not
#      settle) is skipped and listed; the fit uses the rest.  Refused or
#      out-of-range moves stop the run, and so do more than a quarter of
#      the spots failing.
#   4. Fit in a background process; report formula and bootstrap sigmas,
#      per-pose residuals, flatness, drift and the change from the previous
#      pass.  Accepted when every sigma is within tolerance; converged when
#      every change is within 3 sigma of the difference between passes.
#   5. An accepted fit becomes the starting geometry of the next pass, in
#      memory, so passes can be repeated until one reports CONVERGED.
#   6. BED_JOINT_APPLY stages the last accepted fit for SAVE_CONFIG
#      (kinematics joint X, z_tilt z_positions, safety Y distance, A/B
#      position_endstop and this section's geometry); WRITE_OVERLAY=1 also
#      updates calibration_toml.  SAVE_CONFIG then restarts Klipper - the
#      kinematics and endstops only take new values at start-up.
#
#   BED_JOINT_CALIBRATE [FIT=1] [PLAN_ONLY=0] [FORCE=0] [BOOTSTRAP=n]
#                       [APPLY=0] [WRITE_OVERLAY=0] [MAX_POSES=n]
#                       [EXPORT=0]
#   (MAX_POSES=n: probe only the first n poses and stop without a fit, for
#   a supervised first run.  EXPORT=1: nothing moves; the run's planned
#   moves are written to output_dir as bed_joint_calibrate-<time>-
#   moves.gcode for a G-code viewer - see export.py.)
#   BED_JOINT_APPLY [WRITE_OVERLAY=0] [FORCE=0]
#
#   Typical use:  G28, BED_JOINT_CALIBRATE, BED_JOINT_CALIBRATE (until
#   CONVERGED), BED_JOINT_APPLY, SAVE_CONFIG, G28.
#
# Verification (verify.py): BED_JOINT_VERIFY probes each verify_points
# spot level and at +tilt / -tilt in pitch, then in roll, and reports the
# pivot Y (pitch) and X (roll) shift, true minus configured, that makes
# each +-pair agree.  The half difference of a pair grows with sin(tilt)
# while the spot's unevenness, a common height offset and the tip shape
# cancel, so it sees what the fit's small tilts resolve poorly - and what a
# non-planar print sees as a gap between faces leaning opposite ways
# (shift * sin(tilt)).  The same shift at every spot means all pivots are
# off together; different shifts point at one joint (per-joint split).
# Nothing is fitted or changed; touches and result go to output_dir as
# bed_joint_verify-<time>.json.  Offline: scripts/bedjoint_calibrate.py
# verify LOG.json [--json machine-calibrated.json].
#
#   BED_JOINT_VERIFY [TILT=10] [REPEATS=2] [CALIBRATION=<json>]
#                    [PLAN_ONLY=0] [EXPORT=0]
#   (CALIBRATION: a machine-calibrated JSON - the file the slicer uses -
#   whose pivots and depths are checked instead of this section's
#   geometry; zero offsets and the pose centre stay this section's.)
#
# Config section:
#
#   [bed_joint_calibrate]
#   # --- Where the joints are (the starting geometry) ---
#   #machine_toml:             # machine.toml with the support geometry;
#   #                          # if set, the a_x ... options are not used
#   #calibration_toml:         # this unit's overlay: read, and written by
#   #                          # WRITE_OVERLAY=1
#   # Joint ball centres in machine X/Y with the bed level (defaults: CAD).
#   # Only the starting point: the result does not depend on them.
#   #a_x: -23.0                # A joint (left)
#   #a_y: 18.4
#   #b_x: 623.0                # B joint (right)
#   #b_y: 18.4
#   #z_x: 300.0                # Z joint (centre, far side)
#   #z_y: 323.0
#   #joint_z: -6.2625          # depth of the ball centre below the plate
#   #                          # top, all three joints (negative)
#   #a_pivot_z / b_pivot_z / z_pivot_z:   # the same, per joint
#   #a_zero_offset: 0.0        # known A/B endstop errors (mm); normally 0,
#   #b_zero_offset: 0.0        # BED_JOINT_APPLY moves them into the endstops
#   #home_z / home_a / home_b: # lift commands of the level pose; default:
#   #                          # the rails' position_endstop
#   # --- Pivot depths measured by hand ---
#   # Used as priors, and as the held value when the depth is not fitted.
#   # (With machine_toml: pivot_z_measured / pivot_z_sigma per support in
#   # the overlay instead.)
#   #a_pivot_z_measured / b_pivot_z_measured / z_pivot_z_measured:
#   #pivot_z_sigma: 0.1        # how accurate those measurements are (mm)
#   #probe_tip_radius: 0.0     # rounded probe tip, removed from the depths
#   #fit_depths: auto          # fit the A/B depths: on | off | auto (only
#   #                          # when the poses can resolve them; small
#   #                          # tilts cannot - use off and measure them)
#   # --- What to probe, in run order ---
#   # pose_angles: one pose per line, "roll, pitch" in degrees, run in the
#   # order listed.  Roll tilts left-right (A against B), pitch tilts
#   # front-back (Z against A and B); "0, 0" is the level bed - list it at
#   # the start, middle and end to measure drift.  Never put a pure roll
#   # pose directly before or after a pure pitch pose: the safety module
#   # refuses moving A without B.  Default (choose with
#   # scripts/bedjoint_calibrate.py plan):
#   #pose_angles:
#   #  0, 0      # level
#   #  5, 0      # roll +5
#   #  -5, 0     # roll -5
#   #  10, 0     # roll +10
#   #  -10, 0    # roll -10
#   #  15, 0     # roll +15
#   #  -15, 0    # roll -15
#   #  0, 5      # pitch +5
#   #  0, 0      # level
#   #  0, -5     # pitch -5
#   #  0, 10     # pitch +10
#   #  0, -10    # pitch -10
#   #  8, 8      # roll +8, pitch +8
#   #  -8, 8     # roll -8, pitch +8
#   #  10, -8    # roll +10, pitch -8
#   #  -10, -8   # roll -10, pitch -8
#   #  0, 0      # level
#   # probe_points: spots on the bed, "x, y" in mm from the plate's corner
#   # (bed coordinates; they move with the bed when it tilts).  At least 4
#   # to fit the bed's unevenness; keep Y >= 110 (the safety module forbids
#   # the front strip while A/B are near the top of their rails).  The
#   # listed order does not matter: each pose probes its spots by height
#   # (highest Z/A/B command first), same-height spots along X.
#   #probe_points:
#   #  100, 110
#   #  500, 110
#   #  300, 180
#   #  120, 250
#   #  480, 250
#   # --- Fit and acceptance ---
#   #tied_ay: False            # fit one shared A/B joint Y instead of two
#   #probe_noise: 0.01         # probe repeatability (mm), for the plan check
#   #bootstrap: 50             # refits on resampled residuals, for the
#   #                          # second (bootstrap) sigma
#   # A fit is ACCEPTED when every 1-sigma is within these (mm):
#   #tolerance_x: 0.05         # A/B joint X
#   #tolerance_y: 0.10         # joint Y (and Z joint X)
#   #tolerance_offset: 0.03    # A/B endstop offsets
#   #tolerance_depth: 0.10     # pivot depths
#   # --- Motion ---
#   #clearance: 5.0            # bed this far below the surface (mm) for X/Y
#   #                          # moves and before each probe
#   #tilt_clearance: 10.0      # extra drop while the bed changes tilt (mm)
#   #probe_travel: 15.0        # each probe may go this far past the expected
#   #                          # contact before it gives up (mm)
#   #park_margin: 10.0         # at the end, park level this far short of the
#   #                          # endstops (mm)
#   #probe_settle_ms: 500      # pause before each probe (ms, as G4 P);
#   #                          # then, as QUERY_PROBE, wait (up to 3 s)
#   #                          # until the probe reads open.  A probe that
#   #                          # still fires "Probe triggered prior to
#   #                          # movement" is backed off and the spot
#   #                          # redone, up to 2 times.
#   #expected_trigger_z: 0.0   # Z command where the level bed touches the
#   #                          # probe; only the first touch uses it
#   #xy_speed: 50.0            # X/Y moves (mm/s)
#   #pose_speed: 5.0           # Z/A/B moves outside probing (mm/s)
#   #output_dir: /tmp          # logs and results; created if missing, ~ ok
#   # --- BED_JOINT_VERIFY ---
#   #verify_points:            # bed spots for the +-tilt pairs; spread
#   #  300, 110                # along Y (pitch) and X (roll) to tell a
#   #  300, 160                # common shift from one joint
#   #  300, 210
#   #  150, 160
#   #  450, 160
#   #verify_tilt: 10.0         # +- degrees, at most 15
#   #verify_repeats: 2         # each +-pair this many times
#   #verify_calibration:       # machine-calibrated JSON checked by default
#
# Reachability: probing a tilted pose lifts the high-side joint well above
# the nozzle plane, so the lift commands at trigger can go far below zero.
# Each rail's position_min/position_max decides which spots are reachable
# at which tilt; unreachable spots are skipped per pose, and a pose with
# fewer than 2 reachable spots is refused.
#
# This file may be distributed under the terms of the GNU GPLv3 license.
from .command import load_config

__all__ = ['load_config']
