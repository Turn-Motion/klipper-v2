"""The fit recovers a perturbed geometry from synthetic touches.

Also covers effects the fit does NOT model (step-scale error, bed
topography, probe-tip shape, drift): each must be absorbed harmlessly, be
flagged, or be pinned down as a documented limitation.
"""
import unittest
from dataclasses import replace

from support import (DEFAULT_SPOTS, DEPTHS, NOMINAL, PLAN, POSITIONS,
                     REFERENCE_FLATNESS, TOLERANCES, TRUTH, ball_tip_error,
                     errors, reference_fit)

from bed_joint_calibrate.fit import DepthPrior, fit
from bed_joint_calibrate.geometry import BedModel, bed_point_under
from bed_joint_calibrate.plan import build_plan, with_level_poses
from bed_joint_calibrate.simulate import simulate_touches
from bed_joint_calibrate.touches import Touch


class RecoveryTest(unittest.TestCase):
    """10 um noise, 30 um non-planar flatness, nominal spot locator."""

    @classmethod
    def setUpClass(cls):
        cls.result = reference_fit()
        cls.errors = errors(cls.result)

    def test_every_position_within_tolerance(self):
        for name in POSITIONS:
            with self.subTest(name):
                self.assertLessEqual(abs(self.errors[name]),
                                     TOLERANCES[name])

    def test_errors_consistent_with_reported_sigma(self):
        for name in POSITIONS:
            with self.subTest(name):
                self.assertLess(abs(self.errors[name]),
                                4.0 * self.result.sigma(name))

    def test_residual_tracks_probe_noise(self):
        self.assertLess(self.result.rms, 0.015)

    def test_flatness_recovered(self):
        for spot, true_offset in enumerate(REFERENCE_FLATNESS):
            with self.subTest(spot=spot):
                self.assertAlmostEqual(self.result.flatness[spot],
                                       true_offset, delta=0.015)

    def test_no_strong_output_correlations(self):
        self.assertEqual(self.result.correlations, [])

    def test_exact_recovery_without_noise(self):
        truth = replace(TRUTH, x_z=NOMINAL.x_z + 2.0)
        result = fit(NOMINAL, simulate_touches(truth, PLAN, locate=NOMINAL),
                     fit_depths=False)
        for name, error in errors(result, truth).items():
            with self.subTest(name):
                self.assertAlmostEqual(error, 0.0, delta=1e-5)
        self.assertLess(result.rms, 1e-7)


class FlatnessTest(unittest.TestCase):
    """Probing bed-fixed spots is what removes the flatness bias: a
    non-planar per-spot error is orthogonal to the geometry.  World-fixed
    points let the bed slide under the probe and bias the geometry."""

    @staticmethod
    def bowl(qx, qy):
        """0.1 mm bowl, off-centre on the bed."""
        return 0.1 * (((qx - 250) / 300) ** 2 + ((qy - 120) / 150) ** 2)

    def bed_fixed_error(self, contact):
        qx, qy = bed_point_under(contact.pose, contact.x, contact.y)
        return self.bowl(qx, qy) / contact.pose.normal[2]

    def world_fixed_touches(self):
        model = BedModel(TRUTH)
        touches = []
        for planned in PLAN:
            pose = model.pose(*planned.commands)
            for spot, (x, y) in enumerate(DEFAULT_SPOTS):
                qx, qy = bed_point_under(pose, x, y)
                height = pose.height_at((qx, qy, self.bowl(qx, qy)), x, y)
                touches.append(Touch(planned.label, spot, x, y, x, y,
                                     *planned.commands, h=height))
        return touches

    @staticmethod
    def worst_position_error(result):
        """Joint positions only: the bowl's planar part across the spots
        is a real surface tilt and correctly lands in the zero offsets."""
        return max(abs(error) / TOLERANCES[name]
                   for name, error in errors(result).items()
                   if not name.startswith('o_'))

    def test_bed_fixed_spots_remove_the_bias(self):
        world = fit(NOMINAL, self.world_fixed_touches(), spot_offsets=False)
        bed = fit(NOMINAL, simulate_touches(TRUTH, PLAN,
                                            extra=self.bed_fixed_error))
        self.assertGreater(self.worst_position_error(world),
                           3 * self.worst_position_error(bed))

    def test_flatness_modes_absorb_the_unevenness(self):
        touches = simulate_touches(TRUTH, PLAN, extra=self.bed_fixed_error)
        with_modes = fit(NOMINAL, touches)
        without = fit(NOMINAL, touches, spot_offsets=False)
        self.assertLess(with_modes.rms, 0.3 * without.rms)

    def test_flatness_does_not_absorb_geometry(self):
        """Geometry errors only: the flatness modes must stay at zero."""
        result = fit(NOMINAL, simulate_touches(TRUTH, PLAN, locate=NOMINAL),
                     fit_depths=False)
        for spot, offset in result.flatness.items():
            with self.subTest(spot=spot):
                self.assertAlmostEqual(offset, 0.0, delta=1e-5)

    def test_centred_bowl_leaves_geometry_within_tolerance(self):
        def centred_bowl(contact):
            qx, qy = bed_point_under(contact.pose, contact.x, contact.y)
            return 0.05 * (((qx - 300) / 300) ** 2
                           + ((qy - 150) / 150) ** 2)
        result = fit(NOMINAL, simulate_touches(
            TRUTH, PLAN, noise=0.005, seed=4, locate=NOMINAL,
            extra=centred_bowl))
        for name, error in errors(result).items():
            with self.subTest(name):
                self.assertLessEqual(abs(error), TOLERANCES[name])


class UnmodelledEffectsTest(unittest.TestCase):
    def scaled_lift_touches(self, scale_ab=1.0, scale_z=1.0):
        """True lift travel = scale x commanded travel from home."""
        model = BedModel(TRUTH)
        touches = []
        for planned in PLAN:
            pose = model.pose(
                NOMINAL.home_z + (planned.u_z - NOMINAL.home_z) * scale_z,
                NOMINAL.home_a + (planned.u_a - NOMINAL.home_a) * scale_ab,
                NOMINAL.home_b + (planned.u_b - NOMINAL.home_b) * scale_ab)
            for spot, (qx, qy) in enumerate(DEFAULT_SPOTS):
                x, y = model.spot_xy(pose, qx, qy)
                touches.append(Touch(
                    planned.label, spot, qx, qy, x, y, *planned.commands,
                    h=pose.height_at((qx, qy, 0.0), x, y)))
        return touches

    def test_ab_step_scale_error_is_absorbed_by_the_spacing(self):
        """Documented limit: a 0.3% A/B step-scale error moves x_B - x_A
        by about 2 mm with no residual, so rotation_distance has to be
        checked separately and is never fitted."""
        result = fit(NOMINAL, self.scaled_lift_touches(scale_ab=1.003))
        shift = result.geometry.ab_spacing - TRUTH.ab_spacing
        self.assertAlmostEqual(shift, -TRUTH.ab_spacing * 0.003, delta=0.05)
        self.assertLess(result.rms, 0.005)

    def test_large_ab_step_scale_error_is_flagged(self):
        """3.5% short roll, as on the first hardware run: the spacing
        grows by ~23 mm and the fit says why that is suspicious."""
        result = fit(NOMINAL, self.scaled_lift_touches(scale_ab=0.965))
        notes = [n for n in result.notes if "A-B joint spacing" in n]
        self.assertEqual(len(notes), 1)
        self.assertIn("rotation_distance", notes[0])

    def test_large_z_step_scale_error_is_flagged(self):
        result = fit(NOMINAL, self.scaled_lift_touches(scale_z=1.03))
        self.assertTrue(any("Z lever" in n for n in result.notes))

    def test_build_tolerance_is_not_flagged(self):
        # TRUTH is off CAD by up to 2.2 mm: no step-scale note.
        result = fit(NOMINAL, self.scaled_lift_touches())
        self.assertFalse(any("rotation_distance" in n
                             for n in result.notes))

    def test_z_step_scale_error_is_absorbed_by_the_pitch_lever(self):
        result = fit(NOMINAL, self.scaled_lift_touches(scale_z=1.003))
        shift = result.geometry.pitch_lever - TRUTH.pitch_lever
        self.assertAlmostEqual(shift, -TRUTH.pitch_lever * 0.003, delta=0.05)
        self.assertLess(result.rms, 0.005)

    def test_ball_probe_tip_is_absorbed_by_the_surface_offset(self):
        result = fit(NOMINAL, simulate_touches(TRUTH, PLAN,
                                               extra=ball_tip_error),
                     fold_depth=False)
        self.assertAlmostEqual(result.surface_offset, 1.0, delta=1e-3)
        for name, error in errors(result).items():
            with self.subTest(name):
                self.assertAlmostEqual(error, 0.0, delta=1e-3)

    def test_drift_is_flagged_by_the_home_repeats(self):
        order = {planned.label: k for k, planned in enumerate(PLAN)}
        drifting = []
        for touch in simulate_touches(TRUTH, PLAN):
            shift = 0.002 * order[touch.pose]       # 2 um per pose
            drifting.append(replace(touch, u_z=touch.u_z + shift,
                                    u_a=touch.u_a + shift,
                                    u_b=touch.u_b + shift))
        self.assertGreater(fit(NOMINAL, drifting).drift, 0.02)


class TiedPivotYTest(unittest.TestCase):
    def test_tied_fit_recovers_the_common_y(self):
        truth = replace(TRUTH, y_b=TRUTH.y_a)
        result = fit(NOMINAL, simulate_touches(truth, PLAN, noise=0.005,
                                               seed=5), tied_y=True)
        self.assertAlmostEqual(result.values['y_ab'], truth.y_a, delta=0.05)
        self.assertEqual(result.geometry.y_a, result.geometry.y_b)


class OffCentreZPivotTest(unittest.TestCase):
    """An off-centre Z pivot skews the roll axis; x_Z must be fitted."""

    def test_three_mm_offset_recovered(self):
        truth = replace(TRUTH, x_z=NOMINAL.x_z + 3.0)
        result = fit(NOMINAL, simulate_touches(truth, PLAN, noise=0.01,
                                               seed=6, locate=NOMINAL))
        for name, error in errors(result, truth).items():
            with self.subTest(name):
                self.assertLessEqual(abs(error), TOLERANCES[name])
        self.assertLess(result.rms, 0.015)


class PivotDepthTest(unittest.TestCase):
    TRUTH = replace(TRUTH, z_a=NOMINAL.z_a - 0.4, z_b=NOMINAL.z_b + 0.3,
                    z_z=NOMINAL.z_z - 0.2)
    # Caliper-level measurements (+-0.1 mm), a few hundredths off.
    PRIOR = DepthPrior.make({'a': (TRUTH.z_a + 0.06, 0.1),
                             'b': (TRUTH.z_b - 0.07, 0.1),
                             'z': (TRUTH.z_z + 0.05, 0.1)}, noise=0.01)

    def touches(self, **kwargs):
        return simulate_touches(self.TRUTH, PLAN, locate=NOMINAL, **kwargs)

    def depth_errors(self, result):
        return errors(result, self.TRUTH, DEPTHS)

    def test_measured_priors_anchor_the_depths(self):
        result = fit(NOMINAL, self.touches(noise=0.01, seed=7),
                     prior=self.PRIOR)
        self.assertIn('z_a', result.output_names)
        for name, error in self.depth_errors(result).items():
            with self.subTest(name):
                self.assertLess(abs(error), 0.10)
        for name, error in errors(result, self.TRUTH).items():
            with self.subTest(name):
                self.assertLessEqual(abs(error), TOLERANCES[name])

    def test_prior_pull_grows_as_its_sigma_shrinks(self):
        """A tight prior holds the depth at the measurement; a loose one
        lets the data decide."""
        touches = self.touches(noise=0.003, seed=8)
        measured = self.TRUTH.z_z + 0.2

        def fitted_z(sigma):
            prior = DepthPrior.make({'z': (measured, sigma)}, noise=0.003)
            return fit(NOMINAL, touches, prior=prior,
                       fit_depths=False).geometry.z_z
        tight, loose = fitted_z(0.001), fitted_z(1.0)
        self.assertAlmostEqual(tight, measured, delta=0.01)
        self.assertLess(abs(loose - self.TRUTH.z_z),
                        abs(tight - self.TRUTH.z_z))

    def test_repeatable_probe_resolves_depths_without_priors(self):
        result = fit(NOMINAL, self.touches(noise=0.003, seed=8))
        self.assertEqual(result.notes, [])
        for name, error in self.depth_errors(result).items():
            with self.subTest(name):
                self.assertLessEqual(result.sigma(name), TOLERANCES[name])
                self.assertLess(abs(error), 3 * result.sigma(name))

    def test_ordinary_probe_holds_ab_depths_with_a_note(self):
        result = fit(NOMINAL, self.touches(noise=0.01, seed=9))
        self.assertNotIn('z_a', result.names)
        self.assertTrue(any('depths not resolved' in note
                            for note in result.notes))

    def test_known_tip_radius_is_removed_from_the_depths(self):
        result = fit(NOMINAL, self.touches(extra=ball_tip_error),
                     fit_depths=True, prior=DepthPrior.make(tip_radius=1.0))
        for name, error in self.depth_errors(result).items():
            with self.subTest(name):
                self.assertAlmostEqual(error, 0.0, delta=0.01)


class MonteCarloTest(unittest.TestCase):
    """The reported sigma must describe the actual spread of the fit."""

    SEEDS = range(100, 112)

    def test_empirical_spread_matches_the_formula_sigma(self):
        fits = [fit(NOMINAL, simulate_touches(TRUTH, PLAN, noise=0.01,
                                              seed=seed, locate=NOMINAL),
                    fit_depths=False)
                for seed in self.SEEDS]
        for name in POSITIONS:
            values = [f.values[name] for f in fits]
            mean = sum(values) / len(values)
            spread = (sum((v - mean) ** 2 for v in values)
                      / (len(values) - 1)) ** 0.5
            predicted = sum(f.sigma_formula[name] for f in fits) / len(fits)
            with self.subTest(name):
                # 12 samples estimate a sigma to within about +-45%.
                self.assertGreater(spread, 0.45 * predicted)
                self.assertLess(spread, 2.0 * predicted)


class HeldDepthsTest(unittest.TestCase):
    """fit_depths off with measured depths that differ per joint, as on the
    printer: each joint is held at its measurement, so the priors do not
    fight each other and inflate the sigmas."""

    MEASURED = {'a': -6.30, 'b': -6.21, 'z': -6.26}

    def fit_with(self, measured, sigma=0.001):
        truth = replace(TRUTH, z_a=measured['a'], z_b=measured['b'],
                        z_z=measured['z'])
        prior = DepthPrior.make({j: (v, sigma) for j, v in measured.items()},
                                noise=0.01)
        return fit(NOMINAL, simulate_touches(truth, PLAN, noise=0.01, seed=8,
                                             locate=NOMINAL),
                   fit_depths=False, prior=prior)

    def test_depths_are_held_at_their_measurements(self):
        result = self.fit_with(self.MEASURED)
        for joint, value in self.MEASURED.items():
            with self.subTest(joint):
                self.assertAlmostEqual(result.values['z_' + joint], value,
                                       delta=0.002)

    def test_differing_depths_do_not_inflate_the_sigmas(self):
        uneven = self.fit_with(self.MEASURED)
        even = self.fit_with({'a': -6.26, 'b': -6.26, 'z': -6.26})
        for name in POSITIONS:
            with self.subTest(name):
                self.assertLess(uneven.sigma_formula[name],
                                1.5 * even.sigma_formula[name])


class SmallPlanBootstrapTest(unittest.TestCase):
    """The printer's first plan: +-3 deg roll and pitch, three level poses.
    Every refit must keep its roll and pitch poses, so the bootstrap agrees
    with the formula instead of exploding."""

    @classmethod
    def setUpClass(cls):
        plan = build_plan(NOMINAL, with_level_poses(
            [(3, 0), (-3, 0), (0, 3), (0, -3)]))
        spots = [(x, y) for y in (110, 180, 250) for x in (100, 300, 500)]
        touches = simulate_touches(TRUTH, plan, spots, noise=0.01, seed=9,
                                   locate=NOMINAL)
        cls.result = fit(NOMINAL, touches, fit_depths=False, bootstrap=30)

    def test_bootstrap_agrees_with_the_formula(self):
        for name in POSITIONS:
            with self.subTest(name):
                boot = self.result.sigma_boot[name]
                formula = self.result.sigma_formula[name]
                self.assertLess(boot, 3.0 * formula)
                self.assertGreater(boot, formula / 3.0)


if __name__ == '__main__':
    unittest.main()
