# Offline bed-joint calibration: refit probe logs, plan poses, run a demo
#
# Run through scripts/bedjoint_calibrate.py:
#   demo [--noise MM] [--seed N] [--bootstrap N]
#   fit LOG.json [--machine M.toml] [--calibration C.toml] [--bootstrap N]
#       [--previous RESULT.json] [--tied-y] [--depths auto|on|off]
#       [--tip-radius MM] [--write-overlay PATH] [--save-result PATH]
#   plan [--machine M.toml] [--calibration C.toml] [--noise MM]
#       [--max-poses N] [--tied-y] [--depths auto|on|off]
#   verify LOG.json [--json machine-calibrated.json]
#       (BED_JOINT_VERIFY's analysis of any probe log with +-tilt pairs,
#       against the log's geometry or the pivots of a calibration JSON)
#
# This file may be distributed under the terms of the GNU GPLv3 license.
from __future__ import annotations

import argparse
import json
import random
import time
from dataclasses import replace

from . import machine_toml, plancheck, report, touches, verify
from .fit import AUTO, DepthPrior, FitOptions, fit, flatness_basis
from .geometry import Geometry
from .plan import (DEFAULT_POSE_ANGLES, DEFAULT_SPOTS, build_plan,
                   candidate_angles, pose_angles_text)
from .simulate import simulate_touches

DEPTH_MODES = {'auto': AUTO, 'on': True, 'off': False}


def _load_geometry(args, fallback: Geometry):
    """(Geometry, meta) from --machine/--calibration, else the fallback."""
    if not args.machine:
        return fallback, {}
    overlay = machine_toml.load_toml(args.calibration) \
        if args.calibration else None
    geometry, meta = machine_toml.geometry_from_machine(
        machine_toml.load_toml(args.machine), overlay)
    for warning in meta['warnings']:
        print("WARNING: " + warning)
    return geometry, meta


def _depth_prior(args, meta) -> DepthPrior:
    return DepthPrior.make(meta.get('depth_measured'), args.tip_radius,
                           args.noise)


def cmd_demo(args) -> int:
    """Fit synthetic touches from a machine that is off its CAD values."""
    nominal = Geometry()
    truth = replace(nominal, x_a=nominal.x_a - 0.55, x_b=nominal.x_b + 0.75,
                    y_a=nominal.y_a - 0.8, y_b=nominal.y_b - 0.3,
                    x_z=nominal.x_z + 2.0, y_z=nominal.y_z + 1.7,
                    o_a=0.15, o_b=-0.10, z_a=nominal.z_a - 0.3,
                    z_b=nominal.z_b + 0.2)
    # Non-planar unevenness only: a planar part is indistinguishable from
    # the zero offsets and would (correctly) be reported as them.
    rng = random.Random(args.seed + 7)
    flatness = [0.0] * len(DEFAULT_SPOTS)
    for mode in flatness_basis(DEFAULT_SPOTS):
        amplitude = rng.gauss(0.0, 0.03)
        flatness = [f + amplitude * m for f, m in zip(flatness, mode)]
    print("Synthetic demo: geometry off CAD (incl. Z joint X and joint "
          "depths), 30 um bed flatness, probe noise %.3g mm (seed %d)"
          % (args.noise, args.seed))
    plan = build_plan(nominal, DEFAULT_POSE_ANGLES)
    check = plancheck.plan_check(nominal, plan, noise=args.noise)
    print("Plan check: %s (cond %.3g)" % ("OK" if check.ok else "FAIL",
                                         check.condition))
    data = simulate_touches(truth, plan, noise=args.noise, seed=args.seed,
                            flatness=flatness, locate=nominal)
    # Depths "measured" with calipers to +-0.1 mm, as priors.
    prior = DepthPrior.make({'a': (truth.z_a + 0.05, 0.1),
                             'b': (truth.z_b - 0.05, 0.1),
                             'z': (truth.z_z + 0.03, 0.1)}, noise=args.noise)
    result = fit(nominal, data, bootstrap=args.bootstrap, prior=prior)
    print("\n".join(report.report_lines(result, truth=truth)))
    print("true flatness: " + ", ".join(
        "spot%d=%+.3f" % item for item in enumerate(flatness)))
    print()
    print(report.config_snippet(result.geometry))
    return 0


def cmd_fit(args) -> int:
    """Fit a probe log from the machine."""
    logged_geometry, data, meta = touches.load_log(args.log)
    geometry, file_meta = _load_geometry(args, logged_geometry)
    meta = machine_toml.merge(meta, file_meta)
    options = FitOptions(tied_y=args.tied_y, bootstrap=args.bootstrap,
                         fit_depths=DEPTH_MODES[args.depths],
                         prior=_depth_prior(args, meta))
    result = fit(geometry, data, options)
    previous = None
    if args.previous:
        with open(args.previous, 'r', encoding='utf-8') as fh:
            previous = json.load(fh)
    print("\n".join(report.report_lines(
        result, previous=previous,
        simulated=bool(meta.get('simulated')))))
    print()
    print(report.config_snippet(result.geometry))
    if args.save_result:
        with open(args.save_result, 'w', encoding='utf-8') as fh:
            json.dump(report.result_to_dict(result, meta), fh, indent=1)
    if args.write_overlay:
        _write_overlay(args.write_overlay, result, meta, args.log)
    return 0


def _write_overlay(path, result, meta, log_name):
    try:
        with open(path, 'r', encoding='utf-8') as fh:
            existing = fh.read()
    except FileNotFoundError:
        existing = None
    source = "bed_joint_calibrate %s, log %s" % (time.strftime('%Y-%m-%d'),
                                                 log_name)
    with open(path, 'w', encoding='utf-8') as fh:
        fh.write(machine_toml.overlay_text(result, meta, existing, source))
    print("overlay written to %s" % path)


def cmd_plan(args) -> int:
    """Choose poses that pass the plan check."""
    geometry, meta = _load_geometry(args, Geometry())
    angles, check = plancheck.select_poses(
        geometry, candidate_angles(args.max_roll, args.max_pitch, args.step),
        noise=args.noise, tied_y=args.tied_y, max_poses=args.max_poses,
        fit_depths=args.depths != 'off', prior=_depth_prior(args, meta))
    print("Selected %d poses (level included), plan %s, cond %.3g"
          % (len(angles), "OK" if check.ok else "FAILS", check.condition))
    for name, sigma in check.sigmas.items():
        print("  %-5s predicted sigma %.4f" % (name, sigma))
    for name, sigma, tolerance in check.failing:
        print("  FAIL %s: %.4f > %.3f" % (name, sigma, tolerance))
    for name, sigma, tolerance in check.depth_failing:
        print("  depth not resolved %s: %.4f > %.3f (held unless measured)"
              % (name, sigma, tolerance))
    print("pose_angles:\n" + pose_angles_text(angles))
    return 0 if check.ok else 1


def cmd_verify(args) -> int:
    """Pivot X/Y error from the +-tilt pairs of a probe log."""
    try:
        geometry, log_touches, _meta = touches.load_log(args.log)
    except (KeyError, ValueError) as e:
        print("%s is not a probe log (bed_joint_calibrate-<time>.json or "
              "bed_joint_verify-<time>.json): %s" % (args.log, e))
        return 1
    source = "the log's geometry"
    if args.json:
        with open(args.json, encoding='utf-8') as fh:
            geometry = verify.geometry_from_calibration(json.load(fh),
                                                        geometry)
        source = args.json
    result = verify.analyse(geometry, log_touches)
    print("\n".join(verify.report_lines(result, source, geometry)))
    return 0


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        prog='bedjoint_calibrate',
        description="Offline bed-joint geometry calibration")
    commands = parser.add_subparsers(dest="command", required=True)

    demo = commands.add_parser("demo", help="synthetic end-to-end run")
    demo.add_argument("--noise", type=float, default=0.01)
    demo.add_argument("--seed", type=int, default=42)
    demo.add_argument("--bootstrap", type=int, default=30)
    demo.set_defaults(run=cmd_demo)

    fit_cmd = commands.add_parser("fit", help="fit a probe log")
    fit_cmd.add_argument("log")
    fit_cmd.add_argument("--bootstrap", type=int, default=100)
    fit_cmd.add_argument("--noise", type=float, default=0.01,
                         help="probe sigma, weights depth priors vs. data")
    fit_cmd.add_argument("--previous",
                         help="result JSON of the previous pass")
    fit_cmd.add_argument("--save-result",
                         help="write this pass's result JSON")
    fit_cmd.add_argument("--write-overlay",
                         help="calibration overlay TOML to create or update")
    fit_cmd.set_defaults(run=cmd_fit)

    plan_cmd = commands.add_parser("plan",
                                   help="choose poses by the plan check")
    plan_cmd.add_argument("--noise", type=float, default=0.01)
    plan_cmd.add_argument("--max-poses", type=int, default=20)
    plan_cmd.add_argument("--max-roll", type=int, default=15,
                          help="largest roll candidate, degrees (rail reach "
                               "is checked on the printer, not here)")
    plan_cmd.add_argument("--max-pitch", type=int, default=10)
    plan_cmd.add_argument("--step", type=int, default=5)
    plan_cmd.set_defaults(run=cmd_plan)

    verify_cmd = commands.add_parser(
        "verify", help="pivot X/Y error from +-tilt pairs in a probe log")
    verify_cmd.add_argument("log")
    verify_cmd.add_argument("--json",
                            help="machine-calibrated JSON to check instead "
                                 "of the log's geometry")
    verify_cmd.set_defaults(run=cmd_verify)

    for command in (fit_cmd, plan_cmd):
        command.add_argument("--depths", choices=sorted(DEPTH_MODES),
                             default='auto', help="fit the A/B pivot depths")
        command.add_argument("--tip-radius", type=float, default=0.0,
                             help="probe tip radius, removed from the depths")
        command.add_argument("--machine", help="machine.toml")
        command.add_argument("--calibration",
                             help="calibration overlay TOML")
        command.add_argument("--tied-y", action="store_true",
                             help="fit one shared A/B pivot Y")
    return parser


def main(argv=None) -> int:
    args = build_parser().parse_args(argv)
    return args.run(args)
