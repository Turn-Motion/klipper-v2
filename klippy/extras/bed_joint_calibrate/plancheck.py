# Judge and choose pose plans before any probing
#
# The plan check predicts every output's 1-sigma from the Jacobian of the
# planned touches, so a plan that cannot resolve a value is caught before
# the machine moves.
#
# This file may be distributed under the terms of the GNU GPLv3 license.
from __future__ import annotations

from dataclasses import dataclass, field, replace

from . import linalg
from .fit import (DEPTH_OUTPUTS, DEPTH_PARAMS, DepthPrior, Parameters,
                  Problem, resolve_tolerances)
from .geometry import BedModel, Geometry, Infeasible
from .plan import (DEFAULT_SPOTS, build_plan, candidate_angles,
                   order_poses, pose_commands, with_level_poses)
from .simulate import simulate_touches

MAX_CONDITION = 1e13            # beyond this the predicted sigmas are noise
INFORMATION_RIDGE = 1e-9        # keeps the greedy log-det finite


@dataclass
class PlanReport:
    sigmas: dict                # predicted 1-sigma of every output
    failing: list               # [(name, sigma, tolerance)]: blocks the run
    correlations: list
    condition: float
    # Depths the plan cannot resolve: reported, the fit then holds them.
    depth_failing: list = field(default_factory=list)

    @property
    def ok(self) -> bool:
        return not self.failing


def _plan_problem(geometry, plan, spots, noise, tied_y, fit_depths, prior):
    prior = replace(prior or DepthPrior(), noise=noise)
    touches = simulate_touches(geometry, plan, spots)
    params = Parameters.for_touches(geometry, touches, tied_y, fit_depths,
                                    True, prior)
    return Problem(params, touches)


def plan_check(geometry: Geometry, plan, spots=DEFAULT_SPOTS, noise=0.01,
               tied_y=False, tolerances=None, fit_depths=True,
               prior: DepthPrior | None = None) -> PlanReport:
    """Predicted 1-sigma of every output for a pose plan.

    A geometry value beyond tolerance fails the plan; pivot depths beyond
    tolerance are reported but do not fail it.
    """
    tolerances = resolve_tolerances(tolerances)
    problem = _plan_problem(geometry, plan, spots, noise, tied_y,
                            fit_depths, prior)
    params = problem.params
    jtj, _ = linalg.gram(problem.jacobian(params.start()))
    condition = linalg.condition_number(linalg.scale_symmetric(
        jtj, params.scales(tolerances)))
    geometry_names = [n for n in params.geometry_names
                      if n not in DEPTH_PARAMS]
    try:
        inverse = linalg.invert(jtj)
    except linalg.SingularMatrix:
        inverse = None
    if inverse is None or condition > MAX_CONDITION:
        infinite = float('inf')
        return PlanReport(
            {n: infinite for n in geometry_names + list(DEPTH_OUTPUTS)},
            [(n, infinite, tolerances[n]) for n in geometry_names], [],
            condition, [(n, infinite, tolerances[n]) for n in DEPTH_OUTPUTS])
    covariance = [[v * noise * noise for v in row] for row in inverse]
    sigmas = params.output_sigmas(covariance, True)
    return PlanReport(
        sigmas,
        [(n, sigmas[n], tolerances[n]) for n in geometry_names
         if not sigmas[n] <= tolerances[n]],
        params.correlations(covariance), condition,
        [(n, sigmas[n], tolerances[n]) for n in DEPTH_OUTPUTS
         if n in sigmas and not sigmas[n] <= tolerances[n]])


def select_poses(geometry: Geometry, candidates=None, spots=DEFAULT_SPOTS,
                 noise=0.01, tied_y=False, tolerances=None, max_poses=20,
                 min_poses=8, home_repeats=3, fit_depths=False,
                 prior: DepthPrior | None = None):
    """Greedy D-optimal pose selection until the plan check passes.
    Candidates the plate cannot take are skipped.  Returns (angles,
    PlanReport): the chosen tilts in a run order that keeps A and B
    together at every tilt change, with the level pose home_repeats times
    (start, middle, end).
    """
    tolerances = resolve_tolerances(tolerances)
    model = BedModel(geometry)
    usable = []
    for angles in candidates or candidate_angles():
        try:
            model.pose(*pose_commands(geometry, *angles))
        except Infeasible:
            continue
        usable.append(angles)

    def information(angles):
        """Scaled J^T J of the plan built from these angles."""
        problem = _plan_problem(
            geometry, build_plan(geometry, with_level_poses(
                angles, home_repeats)), spots, noise, tied_y, fit_depths,
            prior)
        params = problem.params
        jtj, _ = linalg.gram(problem.jacobian(params.start()))
        scaled = linalg.scale_symmetric(jtj, params.scales(tolerances))
        for i in range(len(scaled)):
            scaled[i][i] += INFORMATION_RIDGE
        return scaled

    def check(angles):
        report = plan_check(geometry, build_plan(geometry, with_level_poses(
            angles, home_repeats)), spots, noise, tied_y, tolerances,
            fit_depths, prior)
        done = report.ok and not (fit_depths and report.depth_failing)
        return report, done

    # Information is additive over poses, so each candidate's own
    # contribution is computed once and the greedy step is a sum.
    home_only = information([])
    gain = {}
    for angles in usable:
        full = information([angles])
        gain[angles] = [[f - h for f, h in zip(rf, rh)]
                        for rf, rh in zip(full, home_only)]
    chosen = []
    total = home_only
    report = None
    while len(chosen) < min(max_poses, len(usable)):
        best = max((a for a in usable if a not in chosen),
                   key=lambda a: linalg.logdet_spd(
                       linalg.add(total, gain[a])))
        chosen.append(best)
        total = linalg.add(total, gain[best])
        if len(chosen) >= min_poses:
            report, done = check(chosen)
            if done:
                break
    if report is None:
        report, _ = check(chosen)
    return order_poses(geometry, chosen, home_repeats), report
