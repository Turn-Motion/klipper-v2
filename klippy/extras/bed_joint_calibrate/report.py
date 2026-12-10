# Turning a FitResult into decisions, text and config values
#
# This file may be distributed under the terms of the GNU GPLv3 license.
from __future__ import annotations

import math
import time
from collections import namedtuple

from .fit import FitResult, resolve_tolerances
from .geometry import Geometry
from .machine_toml import format_number

RESULT_VERSION = 3
WORST_POSES_SHOWN = 3
ENDSTOP_OF_OFFSET = {'o_a': 'A', 'o_b': 'B'}
# Two passes are independent measurements: a change counts as real when it
# exceeds this many sigma of the difference.  With 11 values, 3 keeps the
# chance of a false 'not converged' near 3%.
CONVERGENCE_SIGMAS = 3.0
# A fit of simulated contacts reads exactly like a fit of real ones -
# residuals, sigmas, CONVERGED - so the report has to say which it is.
SIMULATED_BANNER = ("*** SIMULATED PROBE: fitted to computed contacts."
                    " These numbers do not describe this machine. ***")

Change = namedtuple('Change', 'name delta sigma converged')


# ---- Acceptance ----

def over_tolerance(result: FitResult, tolerances=None):
    """Outputs whose 1-sigma is unknown or beyond its tolerance."""
    tolerances = resolve_tolerances(tolerances)
    out = []
    for name in result.output_names:
        sigma = result.sigma(name)
        if sigma is None or sigma > tolerances[name]:
            out.append(name)
    return out


def is_accepted(result: FitResult, tolerances=None) -> bool:
    return not over_tolerance(result, tolerances)


# ---- Convergence between passes ----

def result_to_dict(result: FitResult, meta=None) -> dict:
    """JSON-ready record of a pass, for the next pass to compare against."""
    return {
        'version': RESULT_VERSION,
        'time': time.strftime('%Y-%m-%d %H:%M:%S'),
        'geometry': result.geometry.to_dict(),
        'values': {n: result.values[n] for n in result.output_names},
        'sigma': {n: result.sigma(n) for n in result.output_names},
        'rms': result.rms,
        'drift': result.drift,
        'flatness': {str(k): v for k, v in result.flatness.items()},
        'tied_y': result.tied_y,
        'meta': meta or {},
    }


def _geometry_value(geometry: dict, name: str) -> float:
    if name == 'y_ab':
        return 0.5 * (geometry['y_a'] + geometry['y_b'])
    return geometry[name]


def compare_passes(previous: dict, result: FitResult, endstops=None):
    """[Change] of every output against a previous pass's result dict.

    A change is judged against the uncertainty of the difference,
    sqrt(sigma1^2 + sigma2^2); converged within CONVERGENCE_SIGMAS of it.
    Compared on geometry, so a split-Y fit can follow a tied one.  Zero
    offsets are compared as physical switch points (position_endstop +
    offset) when both passes recorded their endstops, so a pass run after
    the endstops were corrected is not mistaken for a change.
    """
    previous_geometry = previous['geometry']
    previous_sigma = previous.get('sigma', {})
    previous_endstops = previous.get('meta', {}).get('position_endstop') \
        or {}
    geometry = result.geometry.to_dict()
    changes = []
    for name in result.output_names:
        delta = _geometry_value(geometry, name) \
            - _geometry_value(previous_geometry, name)
        support = ENDSTOP_OF_OFFSET.get(name)
        if support and endstops and support in endstops \
                and support in previous_endstops:
            delta += float(endstops[support]) \
                - float(previous_endstops[support])
        fallback = 'y_ab' if name in ('y_a', 'y_b') else name
        sigmas = [s for s in (
            result.sigma(name),
            previous_sigma.get(name) or previous_sigma.get(fallback))
            if s is not None]
        sigma = math.sqrt(sum(s * s for s in sigmas)) or 1e-12
        changes.append(Change(name, delta, sigma,
                              abs(delta) <= CONVERGENCE_SIGMAS * sigma))
    return changes


def is_converged(changes) -> bool:
    return all(c.converged for c in changes)


# ---- Klipper config values ----

def klipper_values(geometry: Geometry) -> dict:
    """{(section, option): value} for the config sections that carry the
    calibrated geometry."""
    fmt = format_number
    g = geometry
    return {
        ('bed_joint_carriages', 'a_joint_home_x'): fmt(g.x_a),
        ('bed_joint_carriages', 'b_joint_home_x'): fmt(g.x_b),
        # z_tilt order is Z, A, B (stepper_z first, then A and B).
        ('z_tilt', 'z_positions'): "\n%s, %s\n%s, %s\n%s, %s" % (
            fmt(g.x_z), fmt(g.y_z), fmt(g.x_a), fmt(g.y_a),
            fmt(g.x_b), fmt(g.y_b)),
        ('CartesianXY3ZSafety', 'y_distance_between_ab_center_and_z'):
            fmt(g.pitch_lever),
    }


def config_snippet(geometry: Geometry) -> str:
    """klipper_values as text, for pasting into printer.cfg."""
    sections = {}
    for (section, option), value in klipper_values(geometry).items():
        sections.setdefault(section, []).append((option, value))
    lines = ["# ---- fitted geometry ----"]
    for section, options in sections.items():
        lines.append("[%s]" % section)
        for option, value in options:
            # A multi-line value (z_positions) continues indented.
            lines.append("%s:%s" % (option, value.replace("\n", "\n  ")
                                    if value.startswith("\n")
                                    else " " + value))
        lines.append("")
    lines.append("# Endstops: [stepper_a] position_endstop += %s, "
                 "[stepper_b] position_endstop += %s"
                 % (format_number(geometry.o_a), format_number(geometry.o_b)))
    return "\n".join(lines)


# ---- Text report ----

def report_lines(result: FitResult, tolerances=None, previous=None,
                 truth: Geometry | None = None, endstops=None,
                 simulated=False):
    """The human-readable report, one string per line.

    previous: the last pass's result dict, to report convergence.
    truth: the known geometry of a simulated machine, to show the errors.
    simulated: the touches came from [bed_joint_sim_probe], so every number
        below is invented.  Said at both ends of the report, because a
        reader who scrolls sees one end or the other.
    """
    tolerances = resolve_tolerances(tolerances)
    rejected = set(over_tolerance(result, tolerances))
    lines = [SIMULATED_BANNER] if simulated else []
    lines.append("Fit: %d touches, %d iterations, RMS %.4f mm, cond %.3g"
                 % (result.n_touches, result.iterations, result.rms,
                    result.condition))
    header = "%-6s %11s %9s %9s %7s" % ("param", "value", "sig-form",
                                        "sig-boot", "tol")
    lines.append(header + (" %9s" % "error" if truth is not None else ""))
    for name in result.output_names:
        row = "%-6s %11.4f %9s %9s %7.3f" % (
            name, result.values[name],
            _optional(result.sigma_formula.get(name)),
            _optional(result.sigma_boot.get(name)), tolerances[name])
        if truth is not None:
            row += " %+9.4f" % (result.values[name] - getattr(truth, name))
        lines.append(row + ("  > tol" if name in rejected else ""))
    lines.append("surface offset c=%.4f%s, datum h0=%.4f" % (
        result.surface_offset,
        " (folded into pivot.z)" if result.depths_folded else "",
        result.h0))
    lines.extend("NOTE: " + note for note in result.notes)
    if result.flatness:
        lines.append("bed flatness offsets (mm, along normal): " + ", ".join(
            "spot%d=%+.3f" % item for item in sorted(result.flatness.items())))
    worst = sorted(result.pose_rms.items(),
                   key=lambda item: -item[1])[:WORST_POSES_SHOWN]
    lines.append("worst poses (RMS): " + ", ".join(
        "%s=%.4f" % item for item in worst))
    if result.drift is not None:
        lines.append("home-pose drift over the run: %.4f mm" % result.drift)
    lines.extend("WARNING: %s and %s correlated %.3f" % c
                 for c in result.correlations)
    if previous is not None:
        changes = compare_passes(previous, result, endstops)
        lines.append("vs previous pass: " + ", ".join(
            "%s %+.4f%s" % (c.name, c.delta, "" if c.converged else "!")
            for c in changes))
        lines.append("CONVERGED: every change within %g sigma of the "
                     "difference" % CONVERGENCE_SIGMAS
                     if is_converged(changes) else
                     "NOT CONVERGED: run another pass")
    lines.append("REJECTED: a sigma exceeds its tolerance - check outlier "
                 "poses / drift, or extend the pose plan" if rejected else
                 "ACCEPTED: all sigmas within tolerance")
    if simulated:
        lines.append(SIMULATED_BANNER)
    return lines


def _optional(value) -> str:
    return "-" if value is None else "%.4f" % value
