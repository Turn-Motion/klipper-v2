"""Pose plans, the plan check and pose selection."""
import unittest

from support import NOMINAL, PLAN, TRUTH

from bed_joint_calibrate.fit import DepthPrior
from bed_joint_calibrate.plan import (
    DEFAULT_POSE_ANGLES, ab_order_problems, build_plan, describe,
    order_poses, pose_angles_text, with_level_poses)
from bed_joint_calibrate.plancheck import plan_check, select_poses


class BuildPlanTest(unittest.TestCase):
    def test_poses_run_in_the_listed_order(self):
        # "0, 0" is a level pose, numbered in order for the drift check.
        plan = build_plan(NOMINAL, [(0, 0), (3, 0), (3, 3), (0, 0), (0, 3),
                                    (0, 0)])
        self.assertEqual([pose.label for pose in plan],
                         ['home1', 'roll3_pitch0', 'roll3_pitch3', 'home2',
                          'roll0_pitch3', 'home3'])

    def test_level_poses_added_at_start_middle_and_end(self):
        self.assertEqual(with_level_poses([(5, 0)] * 4, 3),
                         [(0.0, 0.0), (5, 0), (5, 0), (0.0, 0.0), (5, 0),
                          (5, 0), (0.0, 0.0)])
        self.assertEqual(with_level_poses([(5, 0), (0, 5)], 1),
                         [(0.0, 0.0), (5, 0), (0, 5)])

    def test_poses_are_described_in_words(self):
        self.assertEqual(describe(0, 0), "level")
        self.assertEqual(describe(10, 0), "roll +10")
        self.assertEqual(describe(0, -3), "pitch -3")
        self.assertEqual(describe(-10, 10), "roll -10, pitch +10")

    def test_pose_list_text_is_one_commented_line_per_pose(self):
        text = pose_angles_text([(0, 0), (-10, -10)])
        self.assertEqual(text.splitlines(),
                         ["  0, 0      # level",
                          "  -10, -10  # roll -10, pitch -10"])

    def test_tilted_pose_commands(self):
        pose = build_plan(NOMINAL, [(10, 0)])[0]
        self.assertEqual(pose.label, 'roll10_pitch0')
        self.assertEqual(pose.u_z, NOMINAL.home_z)
        self.assertAlmostEqual(
            (pose.u_a - NOMINAL.home_a) + (pose.u_b - NOMINAL.home_b), 0.0)
        self.assertGreater(pose.u_a, NOMINAL.home_a)


class PoseOrderTest(unittest.TestCase):
    """The safety module refuses moving A without B: a pure roll pose
    directly next to a pure pitch pose moves one of them under 1 mm."""

    def test_roll_then_pitch_is_caught(self):
        # The order that was refused on the printer.
        plan = build_plan(NOMINAL, [(0, 0), (3, 0), (-3, 0), (0, 3),
                                    (0, -3), (0, 0)])
        problems = ab_order_problems(NOMINAL, plan)
        self.assertEqual([(n, p.label) for n, p, _before in problems],
                         [(4, 'roll0_pitch3')])

    def test_default_and_protocol_orders_pass(self):
        for angles in (DEFAULT_POSE_ANGLES,
                       [(0, 0), (3, 0), (3, 3), (-3, 3), (-3, 0), (0, 0),
                        (0, 3), (3, -3), (-3, -3), (0, -3), (0, 0)],
                       [(0, 0), (10, 0), (-10, 10), (-10, 0), (0, 0),
                        (0, 10), (10, -10), (-10, -10), (0, -10), (0, 0)]):
            with self.subTest(angles=angles):
                self.assertEqual(ab_order_problems(
                    NOMINAL, build_plan(NOMINAL, angles)), [])

    def test_ordering_keeps_a_and_b_together(self):
        tilts = [(3, 0), (-3, 0), (0, 3), (0, -3), (10, 0), (0, 10)]
        order = order_poses(NOMINAL, tilts, levels=3)
        self.assertEqual(ab_order_problems(NOMINAL,
                                           build_plan(NOMINAL, order)), [])
        self.assertEqual(sorted(a for a in order if a != (0.0, 0.0)),
                         sorted(tilts))
        self.assertEqual((order[0], order[-1]), ((0.0, 0.0), (0.0, 0.0)))
        self.assertEqual(order.count((0.0, 0.0)), 3)


class PlanCheckTest(unittest.TestCase):
    def test_default_plan_passes(self):
        self.assertTrue(plan_check(NOMINAL, PLAN, noise=0.01).ok)

    def test_pitch_only_plan_cannot_resolve_pivot_x(self):
        pitch_only = build_plan(NOMINAL,
                                [(0, 5), (0, -5), (0, 10), (0, -10)])
        check = plan_check(NOMINAL, pitch_only, noise=0.01)
        self.assertFalse(check.ok)
        self.assertLessEqual({'x_a', 'x_b'},
                             {name for name, _s, _t in check.failing})

    def test_tied_y_plan_reports_the_shared_y(self):
        check = plan_check(NOMINAL, PLAN, noise=0.01, tied_y=True)
        self.assertTrue(check.ok)
        self.assertIn('y_ab', check.sigmas)
        self.assertNotIn('y_a', check.sigmas)

    def test_weak_depths_are_reported_without_failing_the_plan(self):
        check = plan_check(NOMINAL, PLAN, noise=0.01)
        self.assertTrue(check.ok)
        self.assertLessEqual({'z_a', 'z_b'},
                             {name for name, _s, _t in check.depth_failing})

    def test_measured_depths_resolve_them(self):
        prior = DepthPrior.make({'a': (TRUTH.z_a, 0.1),
                                 'b': (TRUTH.z_b, 0.1),
                                 'z': (TRUTH.z_z, 0.1)}, noise=0.01)
        check = plan_check(NOMINAL, PLAN, noise=0.01, prior=prior)
        self.assertEqual(check.depth_failing, [])

    def test_predicted_sigma_scales_with_probe_noise(self):
        coarse = plan_check(NOMINAL, PLAN, noise=0.01).sigmas['x_a']
        fine = plan_check(NOMINAL, PLAN, noise=0.001).sigmas['x_a']
        self.assertAlmostEqual(coarse / fine, 10.0, places=6)


class SelectPosesTest(unittest.TestCase):
    def test_greedy_selection_finds_a_passing_plan(self):
        angles, check = select_poses(NOMINAL, noise=0.01, max_poses=16)
        self.assertTrue(check.ok)
        # The run order, level pose included at the start, middle and end.
        self.assertEqual(angles[0], (0.0, 0.0))
        self.assertEqual(angles[-1], (0.0, 0.0))
        tilts = [a for a in angles if a != (0.0, 0.0)]
        self.assertEqual(len(angles) - len(tilts), 3)
        self.assertEqual(ab_order_problems(NOMINAL,
                                           build_plan(NOMINAL, angles)), [])
        self.assertLessEqual(len(tilts), 16)
        self.assertEqual(len(set(tilts)), len(tilts))


if __name__ == '__main__':
    unittest.main()
