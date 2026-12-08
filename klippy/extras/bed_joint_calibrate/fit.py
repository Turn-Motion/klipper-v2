# Least-squares fit of the bed-joint geometry to probe touches
#
# Fitted (see geometry.py for the naming):
#   x_a, x_b, y_a, y_b   A and B pivot X/Y (or one shared 'y_ab')
#   x_z, y_z             Z pivot X/Y.  An off-centre Z pivot skews the roll
#                        axis, so X is visible as soon as the bed rolls.
#   o_a, o_b             A/B zero offsets, relative to Z
#   z_a, z_b             A/B pivot depth relative to Z.  Weak signal (about
#                        10 um of height per mm at 15 deg): fitted when
#                        resolved within tolerance, or anchored by measured
#                        depths as priors.
# Nuisance terms:
#   c                    common surface offset along the plate normal.  A
#                        common shift of all three pivot z is exactly c plus
#                        a datum shift, so c is folded into the pivot z
#                        when resolved.  A rounded probe tip adds its radius.
#   h0                   vertical datum (probe trigger height)
#   f_k                  non-planar bed-flatness modes over the probe spots
# Never fitted: o_z (the height reference) and the lifts' step scale, which
# aliases exactly into the pivot spacing and the pitch lever.
#
# This file may be distributed under the terms of the GNU GPLv3 license.
from __future__ import annotations

import math
import random
from collections import namedtuple
from dataclasses import dataclass, field, replace

from . import linalg
from .geometry import BedModel, Geometry, Infeasible
from .touches import home_drift

GEOMETRY_PARAMS = ('x_a', 'x_b', 'y_a', 'y_b', 'x_z', 'y_z', 'o_a', 'o_b')
GEOMETRY_PARAMS_TIED_Y = ('x_a', 'x_b', 'y_ab', 'x_z', 'y_z', 'o_a', 'o_b')
DEPTH_PARAMS = ('z_a', 'z_b')           # fitted relative to z_z
DEPTH_OUTPUTS = ('z_a', 'z_b', 'z_z')
OUTPUT_PARAMS = frozenset(GEOMETRY_PARAMS) | {'y_ab'} | set(DEPTH_OUTPUTS)

DEFAULT_TOLERANCES = {
    'x_a': 0.05, 'x_b': 0.05, 'y_a': 0.10, 'y_b': 0.10, 'y_ab': 0.10,
    'x_z': 0.10, 'y_z': 0.10, 'o_a': 0.03, 'o_b': 0.03,
    'z_a': 0.10, 'z_b': 0.10, 'z_z': 0.10}
NUISANCE_SCALE = 1.0            # mm; scales c / h0 / f_k for conditioning

AUTO = 'auto'
FD_STEP = 1e-5                  # mm, central-difference step
LM_INITIAL_DAMPING = 1e-3
LM_MAX_DAMPING_STEPS = 14
LM_RELATIVE_TOLERANCE = 1e-14
BOOTSTRAP_ITERATIONS = 15
MIN_BOOTSTRAP_SAMPLES = 3
MIN_SPOTS_FOR_FLATNESS = 4
CORRELATION_WARNING = 0.95
# A fitted A-B spacing or Z lever this far (mm) from the starting geometry
# is flagged: a lift step-scale error looks exactly like it.  5 mm is well
# beyond build tolerances and catches a step-scale error of about 0.8% on
# A/B (spacing 646 mm) or 1.6% on Z (lever 305 mm).
SCALE_NOTE_MM = 5.0


def resolve_tolerances(overrides=None) -> dict:
    return dict(DEFAULT_TOLERANCES, **(overrides or {}))


@dataclass(frozen=True)
class DepthPrior:
    """Mechanically measured pivot depths, used as priors on the fit.

    measured: ((joint, (pivot_z, sigma)), ...) with joint 'a', 'b' or 'z'
    and pivot_z negative (below the plate top).  tip_radius: a rounded
    probe tip reads the surface higher by its radius, which the fit's c
    absorbs; it is removed before c is folded into the pivot depths.
    noise: the probe sigma, which weights the priors against the data.
    """

    measured: tuple = ()
    tip_radius: float = 0.0
    noise: float = 0.01

    @classmethod
    def make(cls, measured=None, tip_radius=0.0, noise=0.01):
        items = tuple(sorted((str(joint).lower(), (float(v), float(s)))
                             for joint, (v, s) in (measured or {}).items()))
        return cls(items, float(tip_radius), float(noise))


@dataclass(frozen=True)
class FitOptions:
    """How to fit.  fit_depths / fold_depth take True, False or AUTO:

    fit_depths  fit z_a, z_b.  AUTO fits them and drops them again when
                their sigma exceeds the tolerance.
    fold_depth  write the common surface offset c into all three pivot z.
                AUTO folds only when c is resolved within tolerance or a
                measured depth anchors it.
    """

    tied_y: bool = False            # one shared A/B pivot Y
    spot_offsets: bool = True       # fit the bed-flatness modes
    fit_depths: object = AUTO
    fold_depth: object = AUTO
    prior: DepthPrior = DepthPrior()
    bootstrap: int = 0              # resampled refits for the sigmas
    seed: int = 1
    max_iterations: int = 50
    tolerances: dict = None         # overrides of DEFAULT_TOLERANCES


def flatness_basis(coords):
    """Orthonormal basis of spot-offset patterns with no constant and no
    planar part: sum(b) = sum(b qx) = sum(b qy) = 0.

    A planar pattern across the spots is indistinguishable from the A/B
    zero offsets (both tilt the surface relative to the pivots), and a
    constant one from c.  Only the remaining, non-planar unevenness is a
    separate parameter; n spots leave n - 3 modes.
    """
    n = len(coords)
    cx = sum(q[0] for q in coords) / n
    cy = sum(q[1] for q in coords) / n
    excluded = [[1.0] * n, [q[0] - cx for q in coords],
                [q[1] - cy for q in coords]]

    def remove(vector, against):
        for u in against:
            dot = sum(a * b for a, b in zip(vector, u))
            vector = [a - dot * b for a, b in zip(vector, u)]
        return vector

    def normalised(vector, floor):
        mag = math.sqrt(sum(a * a for a in vector))
        return [a / mag for a in vector] if mag > floor else None

    ortho = []
    for pattern in excluded:
        vec = normalised(remove(pattern, ortho), 1e-9)
        if vec is not None:
            ortho.append(vec)
    basis = []
    for i in range(n):
        if len(basis) >= n - len(ortho):
            break
        axis = [1.0 if j == i else 0.0 for j in range(n)]
        vec = normalised(remove(axis, ortho + basis), 1e-6)
        if vec is not None:
            basis.append(vec)
    return basis


class Parameters:
    """The ordered parameter vector: geometry (+ A/B depths), then c, h0,
    then the amplitudes of the bed-flatness modes."""

    def __init__(self, base: Geometry, tied_y: bool, fit_depths: bool,
                 spots=(), coords=(), prior: DepthPrior = DepthPrior()):
        self.base = base
        self.tied_y = tied_y
        self.geometry_names = (
            GEOMETRY_PARAMS_TIED_Y if tied_y else GEOMETRY_PARAMS) + (
            DEPTH_PARAMS if fit_depths else ())
        self.spots = list(spots)
        self.basis = flatness_basis(coords) \
            if len(self.spots) >= MIN_SPOTS_FOR_FLATNESS else []
        if not self.basis:
            self.spots = []
        self.names = list(self.geometry_names) + ['c', 'h0'] + [
            "f%d" % (k + 1) for k in range(len(self.basis))]
        self.n_geometry = len(self.geometry_names)
        self.i_c = self.n_geometry
        self.i_h0 = self.n_geometry + 1
        self.i_flatness = self.n_geometry + 2
        self.prior = prior
        self.prior_rows = self._build_prior_rows()

    @classmethod
    def for_touches(cls, base, touches, tied_y, fit_depths, spot_offsets,
                    prior):
        coords = {}
        if spot_offsets:
            for t in touches:
                coords.setdefault(t.spot, (t.qx, t.qy))
        spots = sorted(coords)
        return cls(base, tied_y, fit_depths, spots,
                   [coords[s] for s in spots], prior)

    def index(self, name):
        return self.names.index(name) if name in self.names else None

    def _build_prior_rows(self):
        """[(coefficients {index: c}, target, weight)].  The output depth
        of a joint, z - c + tip_radius, must equal its measured value."""
        rows = []
        for joint, (value, sigma) in self.prior.measured:
            if sigma <= 0.0:
                continue
            name = 'z_' + joint
            coef = {self.i_c: -1.0}
            target = value - self.prior.tip_radius
            index = self.index(name)
            if index is not None:
                coef[index] = 1.0
            else:
                target -= getattr(self.base, name)
            rows.append((coef, target, self.prior.noise / sigma))
        return rows

    def prior_residuals(self, theta):
        return [w * (target - sum(c * theta[i] for i, c in coef.items()))
                for coef, target, w in self.prior_rows]

    def prior_column(self, index):
        return [-w * coef.get(index, 0.0) for coef, _t, w in self.prior_rows]

    def geometry(self, theta) -> Geometry:
        values = {}
        for name, v in zip(self.geometry_names, theta):
            if name == 'y_ab':
                values['y_a'] = values['y_b'] = v
            else:
                values[name] = v
        return replace(self.base, **values)

    def start(self, geometry: Geometry | None = None, c=0.0, h0=0.0):
        """Parameter vector at a geometry (default: the base geometry)."""
        g = geometry or self.base
        return [getattr(g, n) for n in self.geometry_names] + [c, h0] + [
            0.0] * len(self.basis)

    def flatness_offsets(self, theta):
        """{spot: offset along the plate normal}."""
        amplitudes = theta[self.i_flatness:]
        return {s: sum(a * v[k] for a, v in zip(amplitudes, self.basis))
                for k, s in enumerate(self.spots)}

    def scales(self, tolerances):
        """Per-parameter scale (its tolerance) for conditioning."""
        return [tolerances.get(n, NUISANCE_SCALE) for n in self.names]

    def depth_value(self, theta, name, fold):
        """Output pivot z of a joint: fitted (or configured) depth, with
        the common surface offset c folded in when `fold`."""
        index = self.index(name)
        value = theta[index] if index is not None else getattr(self.base,
                                                              name)
        if fold:
            value -= theta[self.i_c] - self.prior.tip_radius
        return value

    def output_sigmas(self, covariance, fold):
        """1-sigma of every output: geometry directly, depths as z - c."""
        out = {}
        for i, name in enumerate(self.geometry_names):
            if name not in DEPTH_PARAMS:
                out[name] = math.sqrt(max(covariance[i][i], 0.0))
        c = self.i_c
        for name in DEPTH_OUTPUTS:
            i = self.index(name)
            if fold:
                var = covariance[c][c] if i is None else (
                    covariance[i][i] + covariance[c][c]
                    - 2.0 * covariance[i][c])
            elif i is not None:
                var = covariance[i][i]
            else:
                continue
            out[name] = math.sqrt(max(var, 0.0))
        return out

    def output_names(self, fold):
        names = [n for n in self.geometry_names if n not in DEPTH_PARAMS]
        if fold:
            return names + list(DEPTH_OUTPUTS)
        return names + [n for n in DEPTH_PARAMS if n in self.names]

    def correlations(self, covariance, limit=CORRELATION_WARNING):
        """[(name, name, rho)] for output pairs correlated beyond limit."""
        out = []
        idx = [i for i, n in enumerate(self.names) if n in OUTPUT_PARAMS]
        for k, i in enumerate(idx):
            for j in idx[k + 1:]:
                den = math.sqrt(abs(covariance[i][i] * covariance[j][j]))
                if den > 0.0:
                    rho = covariance[i][j] / den
                    if abs(rho) >= limit:
                        out.append((self.names[i], self.names[j], rho))
        return out


Solution = namedtuple('Solution', 'theta residuals cost columns iterations')


class Problem:
    """Residuals and Jacobian of one parameter set against the touches.

    The residual vector is one entry per touch followed by the prior rows.
    """

    def __init__(self, params: Parameters, touches):
        self.params = params
        self.touches = list(touches)

    def surface_heights(self, theta):
        """Per touch: (height with the spot on the nominal surface, 1/n_z).
        Raises Infeasible.  Poses are cached per command triple."""
        model = BedModel(self.params.geometry(theta))
        surface_z = model.geometry.surface_z
        poses = {}
        out = []
        for t in self.touches:
            pose = poses.get(t.commands)
            if pose is None:
                pose = poses[t.commands] = model.pose(*t.commands)
            out.append((pose.height_at((t.qx, t.qy, surface_z), t.x, t.y),
                        1.0 / pose.normal[2]))
        return out

    def residuals(self, theta, heights=None):
        params = self.params
        if heights is None:
            heights = self.surface_heights(theta)
        c, h0 = theta[params.i_c], theta[params.i_h0]
        flat = params.flatness_offsets(theta)
        data = [t.h - (h + (c + flat.get(t.spot, 0.0)) * inv_nz + h0)
                for t, (h, inv_nz) in zip(self.touches, heights)]
        return data + params.prior_residuals(theta)

    def jacobian(self, theta, heights=None):
        """Columns of d(residual)/d(theta): geometry by central
        differences, the nuisance columns analytically (heights are linear
        in c, h0 and the flatness amplitudes)."""
        params = self.params
        if heights is None:
            heights = self.surface_heights(theta)
        columns = []
        for i in range(params.n_geometry):
            plus, minus = theta[:], theta[:]
            plus[i] += FD_STEP
            minus[i] -= FD_STEP
            r_plus, r_minus = self.residuals(plus), self.residuals(minus)
            columns.append([(p - m) / (2.0 * FD_STEP)
                            for p, m in zip(r_plus, r_minus)])
        columns.append([-inv_nz for _h, inv_nz in heights]
                       + params.prior_column(params.i_c))
        columns.append([-1.0] * len(self.touches)
                       + params.prior_column(params.i_h0))
        spot_index = {s: k for k, s in enumerate(params.spots)}
        for k, mode in enumerate(params.basis):
            columns.append(
                [-inv_nz * mode[spot_index[t.spot]]
                 if t.spot in spot_index else 0.0
                 for t, (_h, inv_nz) in zip(self.touches, heights)]
                + params.prior_column(params.i_flatness + k))
        return columns

    def initial_theta(self):
        """Start vector with the datum bootstrapped: h0 has unit
        sensitivity, so it absorbs the mean data residual up front."""
        theta = self.params.start()
        data = self.residuals(theta)[:len(self.touches)]
        theta[self.params.i_h0] -= sum(data) / len(data)
        return theta

    def minimise(self, theta, max_iterations) -> Solution:
        """Levenberg-Marquardt."""
        residuals = self.residuals(theta)
        cost = sum(r * r for r in residuals)
        damping = LM_INITIAL_DAMPING
        iterations = 0
        for iterations in range(1, max_iterations + 1):
            heights = self.surface_heights(theta)
            jtj, jtr = linalg.gram(self.jacobian(theta, heights), residuals)
            n = len(theta)
            gain = None
            for _ in range(LM_MAX_DAMPING_STEPS):
                damped = [[jtj[i][j] + (damping * max(jtj[i][i], 1e-12)
                                        if i == j else 0.0)
                           for j in range(n)] for i in range(n)]
                try:
                    step = linalg.solve(damped, [-g for g in jtr])
                    trial = [t + d for t, d in zip(theta, step)]
                    trial_residuals = self.residuals(trial)
                except (linalg.SingularMatrix, Infeasible):
                    damping *= 10.0
                    continue
                trial_cost = sum(r * r for r in trial_residuals)
                if trial_cost < cost:
                    gain = (cost - trial_cost) / max(cost, 1e-300)
                    theta, residuals, cost = trial, trial_residuals, \
                        trial_cost
                    damping = max(damping * 0.3, 1e-12)
                    break
                damping *= 10.0
            if gain is None or gain < LM_RELATIVE_TOLERANCE:
                break
        return Solution(theta, residuals, cost, self.jacobian(theta),
                        iterations)


@dataclass
class FitResult:
    geometry: Geometry              # fitted, depths folded when resolved
    names: list                     # every parameter of the fit
    output_names: list              # the values worth reporting
    values: dict
    sigma_formula: dict
    sigma_boot: dict
    rms: float
    n_touches: int
    iterations: int
    condition: float
    correlations: list
    pose_rms: dict
    flatness: dict                  # {spot: offset along the normal}
    drift: float | None
    surface_offset: float           # c
    h0: float
    tied_y: bool
    notes: list = field(default_factory=list)

    def sigma(self, name):
        """The larger of the formula and bootstrap 1-sigma."""
        vals = [v for v in (self.sigma_formula.get(name),
                            self.sigma_boot.get(name)) if v is not None]
        return max(vals) if vals else None

    @property
    def depths_folded(self) -> bool:
        return 'z_z' in self.output_names


def measured_base(base: Geometry, prior: DepthPrior) -> Geometry:
    """The geometry with every measured pivot depth in place of the
    configured one.

    A depth the fit does not free (z_z always, z_a/z_b unless fitted) is
    held at its base value, while its prior asks for the measured value:
    with measured depths that differ from each other, no single surface
    offset c satisfies every prior and the conflict is counted as noise.
    Holding each depth at its measurement (less the tip radius, which c
    carries) makes the priors consistent with the model.
    """
    values = {'z_' + joint: value - prior.tip_radius
              for joint, (value, sigma) in prior.measured if sigma > 0.0}
    return replace(base, **values) if values else base


def _fit_once(base, touches, options, tolerances, fit_depths):
    """One fit with a fixed parameter set; returns (result, problem,
    theta, fold) so the caller can bootstrap the chosen fit."""
    params = Parameters.for_touches(base, touches, options.tied_y,
                                    fit_depths, options.spot_offsets,
                                    options.prior)
    problem = Problem(params, touches)
    solution = problem.minimise(problem.initial_theta(),
                                options.max_iterations)
    theta = solution.theta
    n_data = len(touches)
    data_residuals = solution.residuals[:n_data]
    jtj, _ = linalg.gram(solution.columns)
    # The noise is estimated from the probe residuals alone; the prior
    # rows count as observations of the parameters they constrain.
    n_prior = len(solution.residuals) - n_data
    variance = sum(r * r for r in data_residuals) / max(
        n_data + n_prior - len(theta), 1)
    try:
        covariance = [[v * variance for v in row]
                      for row in linalg.invert(jtj)]
    except linalg.SingularMatrix:
        covariance = None

    notes = []
    sigma_c = math.sqrt(max(covariance[params.i_c][params.i_c], 0.0)) \
        if covariance else None
    if options.fold_depth == AUTO:
        fold = bool(params.prior_rows) or (
            sigma_c is not None and sigma_c <= tolerances['z_z'])
        if not fold:
            notes.append(
                "common joint depth not resolved (sigma %s > %.2f) - "
                "pivot.z kept; measure the depths or use larger tilts"
                % ("-" if sigma_c is None else "%.3f" % sigma_c,
                   tolerances['z_z']))
    else:
        fold = bool(options.fold_depth)

    depths = {n: params.depth_value(theta, n, fold) for n in DEPTH_OUTPUTS}
    values = dict(zip(params.names, theta))
    values.update(depths)
    by_pose = {}
    for touch, residual in zip(touches, data_residuals):
        by_pose.setdefault(touch.pose, []).append(residual)
    pose_rms = {label: math.sqrt(sum(e * e for e in group) / len(group))
                for label, group in by_pose.items()}
    result = FitResult(
        geometry=replace(params.geometry(theta), **depths),
        names=params.names,
        output_names=params.output_names(fold),
        values=values,
        sigma_formula=params.output_sigmas(covariance, fold)
        if covariance else {},
        sigma_boot={},
        rms=math.sqrt(sum(e * e for e in data_residuals) / n_data),
        n_touches=n_data,
        iterations=solution.iterations,
        condition=linalg.condition_number(linalg.scale_symmetric(
            jtj, params.scales(tolerances))),
        correlations=params.correlations(covariance) if covariance else [],
        pose_rms=pose_rms,
        flatness=params.flatness_offsets(theta),
        drift=home_drift(touches),
        surface_offset=theta[params.i_c],
        h0=theta[params.i_h0],
        tied_y=options.tied_y,
        notes=notes)
    return result, problem, theta, fold


def fit(base: Geometry, touches, options: FitOptions | None = None,
        **overrides) -> FitResult:
    """Fit the geometry to the touches.

    Keyword overrides are FitOptions fields, e.g. fit(g, touches,
    bootstrap=50).
    """
    options = replace(options or FitOptions(), **overrides)
    tolerances = resolve_tolerances(options.tolerances)
    touches = list(touches)
    base = measured_base(base, options.prior)
    if options.fit_depths == AUTO:
        fitted = _fit_once(base, touches, options, tolerances, True)
        sigmas = fitted[0].sigma_formula
        weak = [n for n in DEPTH_PARAMS
                if not sigmas.get(n, float('inf')) <= tolerances[n]]
        if weak:
            fitted = _fit_once(base, touches, options, tolerances, False)
            fitted[0].notes.insert(
                0, "A/B joint depths not resolved (sigma %s > %.2f) - held "
                "at their configured pivot.z; measure them or use larger "
                "tilts" % (", ".join("%.3f" % sigmas.get(n, float('inf'))
                                     for n in DEPTH_PARAMS),
                           tolerances['z_a']))
    else:
        fitted = _fit_once(base, touches, options, tolerances,
                           bool(options.fit_depths))
    result, problem, theta, fold = fitted
    result.notes.extend(scale_notes(base, result.geometry))
    if options.bootstrap > 0:
        result.sigma_boot = bootstrap_sigmas(
            problem, theta, fold, options.bootstrap, options.seed)
    return result


def scale_notes(start: Geometry, fitted: Geometry):
    """Notes for a fitted A-B spacing or Z lever far from the starting
    geometry.  A lift step-scale (rotation_distance) or linkage-ratio error
    changes the tilt per command, which the fit can only express as a
    different spacing (A/B) or lever (Z)."""
    notes = []
    for label, lifts, before, after in (
            ("A-B joint spacing", "A/B", start.ab_spacing,
             fitted.ab_spacing),
            ("Z lever (Z to the A-B line)", "Z", start.pitch_lever,
             fitted.pitch_lever)):
        change = after - before
        if abs(change) > SCALE_NOTE_MM:
            notes.append(
                "%s fitted %.2f mm, %+.2f mm (%+.1f%%) from the starting "
                "geometry - a step-scale (rotation_distance) or linkage "
                "error on the %s lifts looks exactly like this; check "
                "their travel with a dial indicator before applying"
                % (label, after, change, 100.0 * change / before, lifts))
    return notes


def bootstrap_sigmas(problem: Problem, theta, fold, count, seed):
    """Spread of every output over refits to resampled residuals.

    Every pose stays in every refit - resampling whole poses leaves a small
    plan without its roll or pitch poses, and the refit is then
    underdetermined.  Instead each pose takes the residual pattern of a
    randomly chosen pose (spot by spot), which keeps pose-to-pose effects
    such as drift; poses probed at different spots fall back to resampling
    single residuals.  Residuals are inflated by sqrt(n / (n - p)) for the
    fitted parameters.
    """
    params = problem.params
    touches = problem.touches
    rng = random.Random(seed)
    residuals = problem.residuals(theta)[:len(touches)]
    n = len(touches)
    inflate = math.sqrt(n / max(n - len(theta), 1))
    by_pose = {}
    for index, t in enumerate(touches):
        by_pose.setdefault(t.pose, {})[t.spot] = index
    labels = sorted(by_pose)
    same_spots = len({tuple(sorted(by_pose[label]))
                      for label in labels}) == 1
    samples = {}
    for _ in range(count):
        drawn = [0.0] * n
        if same_spots:
            for label in labels:
                donor = by_pose[rng.choice(labels)]
                for spot, index in by_pose[label].items():
                    drawn[index] = residuals[donor[spot]]
        else:
            drawn = [residuals[rng.randrange(n)] for _ in range(n)]
        # Data = model + drawn residual (residual = h - model).
        resampled = [replace(t, h=t.h - r + inflate * d)
                     for t, r, d in zip(touches, residuals, drawn)]
        try:
            refit = Problem(params, resampled).minimise(
                theta[:], BOOTSTRAP_ITERATIONS).theta
        except (Infeasible, linalg.SingularMatrix):
            continue
        for i, name in enumerate(params.geometry_names):
            if name not in DEPTH_PARAMS:
                samples.setdefault(name, []).append(refit[i])
        for name in DEPTH_OUTPUTS:
            if fold or name in params.names:
                # The constant tip radius does not change the spread.
                samples.setdefault(name, []).append(
                    params.depth_value(refit, name, fold))
    out = {}
    for name, vals in samples.items():
        if len(vals) >= MIN_BOOTSTRAP_SAMPLES:
            mean = sum(vals) / len(vals)
            out[name] = math.sqrt(sum((v - mean) ** 2 for v in vals)
                                  / (len(vals) - 1))
    return out
