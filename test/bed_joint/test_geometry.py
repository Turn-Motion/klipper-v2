"""The kinematic model: lift commands -> pivots -> rigid plate pose."""
import math
import unittest
from dataclasses import replace

from support import DEFAULT_POSE_ANGLES, DEFAULT_SPOTS, NOMINAL

from bed_joint_calibrate.geometry import BedModel, Infeasible, dist2
from bed_joint_calibrate.plan import pose_commands

# Slide invariants need a level pose centre (equal home commands).
LEVEL = replace(NOMINAL, home_z=439.0, home_a=439.0, home_b=439.0)
SPLIT_Y = replace(NOMINAL, y_a=17.2, y_b=19.9)


class LevelPoseTest(unittest.TestCase):
    def setUp(self):
        self.model = BedModel(NOMINAL)

    def test_pivots_at_their_configured_positions(self):
        p_a, p_b, p_z = self.model.pivots(0.0, 0.0, 0.0)
        self.assertAlmostEqual(p_a[0], -23.0, places=9)
        self.assertAlmostEqual(p_b[0], 623.0, places=9)
        self.assertAlmostEqual(p_z[1], 323.0, places=9)

    def test_bed_frame_coincides_with_world(self):
        pose = self.model.pose(0.0, 0.0, 0.0)
        q = (123.0, 45.0, 0.0)
        for got, want in zip(pose.to_world(q), q):
            self.assertAlmostEqual(got, want, places=9)


class ActuatorSignTest(unittest.TestCase):
    """h_J = z_J - (u_J + o_J): a larger command or offset lowers J."""

    def test_larger_command_lowers_only_that_joint(self):
        model = BedModel(NOMINAL)
        base = model.joint_heights(10.0, 10.0, 10.0)
        for index, commands in enumerate(((10.0, 11.0, 10.0),      # A
                                          (10.0, 10.0, 11.0),      # B
                                          (11.0, 10.0, 10.0))):    # Z
            heights = model.joint_heights(*commands)
            for k in range(3):
                expected = base[k] - (1.0 if k == index else 0.0)
                self.assertAlmostEqual(heights[k], expected, places=12)

    def test_zero_offset_acts_like_extra_command(self):
        offset = BedModel(replace(NOMINAL, o_a=0.3))
        plain = BedModel(NOMINAL)
        self.assertAlmostEqual(offset.joint_heights(5.0, 5.0, 5.0)[0],
                               plain.joint_heights(5.0, 5.3, 5.0)[0],
                               places=12)

    def test_joint_height_at_zero_is_the_pivot_depth(self):
        heights = BedModel(NOMINAL).joint_heights(0.0, 0.0, 0.0)
        self.assertEqual(heights, (NOMINAL.z_a, NOMINAL.z_b, NOMINAL.z_z))


class SlideTest(unittest.TestCase):
    def setUp(self):
        self.model = BedModel(NOMINAL)

    def test_pure_pitch_slides_only_z(self):
        p_a, p_b, p_z = self.model.pivots(*pose_commands(LEVEL, 0.0, 15.0))
        self.assertAlmostEqual(p_a[0], -23.0, places=9)
        self.assertAlmostEqual(p_b[0], 623.0, places=9)
        self.assertLess(p_z[1] - 323.0, -5.0)

    def test_pure_roll_slides_a_and_b_symmetrically(self):
        p_a, p_b, _ = self.model.pivots(*pose_commands(LEVEL, 10.0, 0.0))
        expected = 323.0 * (1.0 - math.cos(math.radians(10.0)))
        self.assertAlmostEqual(p_a[0] + 23.0, expected, places=6)
        self.assertAlmostEqual(p_b[0] - 623.0, -expected, places=6)

    def test_unreachable_commands_raise(self):
        with self.assertRaises(Infeasible):
            self.model.pivots(439.0, 439.0 + 400.0, 439.0 - 400.0)

    def test_matches_printerkin_reference(self):
        try:
            from printerkin import Kinematics
        except ImportError:
            self.skipTest("printerkin reference not on this branch")
        reference = Kinematics()
        for roll, pitch in DEFAULT_POSE_ANGLES:
            u_z, u_a, u_b = pose_commands(NOMINAL, roll, pitch)
            state = reference.solve_passive(u_z, u_a, u_b)
            for got, want in zip(self.model.pivots(u_z, u_a, u_b),
                                 (state.A, state.B, state.Z)):
                for g, w in zip(got, want):
                    self.assertAlmostEqual(g, w, places=9)


class RigidPlateTest(unittest.TestCase):
    """With y_A != y_B the Newton solve must still keep the plate rigid."""

    def setUp(self):
        self.model = BedModel(SPLIT_Y)

    def test_pivot_distances_are_preserved(self):
        m = self.model
        for roll, pitch in DEFAULT_POSE_ANGLES:
            p_a, p_b, p_z = m.pivots(*pose_commands(SPLIT_Y, roll, pitch))
            for (p, q), d2 in (((p_a, p_b), m.d_ab2), ((p_a, p_z), m.d_az2),
                               ((p_b, p_z), m.d_bz2)):
                self.assertAlmostEqual(math.sqrt(dist2(p, q)),
                                       math.sqrt(d2), places=8)

    def test_transform_maps_level_pivots_onto_current_ones(self):
        pose = self.model.pose(*pose_commands(SPLIT_Y, 12.0, -7.0))
        for level, current in zip(self.model.level_pivots, pose.pivots):
            for got, want in zip(pose.to_world(level), current):
                self.assertAlmostEqual(got, want, places=8)

    def test_bed_spots_move_with_the_plate(self):
        """A probe spot is a material point: its distance to every pivot
        is the same in every pose, while its world XY changes."""
        m = self.model
        surface = [(qx, qy, 0.0) for qx, qy in DEFAULT_SPOTS]
        level = m.pose(0.0, 0.0, 0.0)
        tilted = m.pose(*pose_commands(SPLIT_Y, 15.0, 8.0))
        moved = 0.0
        for q in surface:
            before, after = level.to_world(q), tilted.to_world(q)
            for p0, p1 in zip(level.pivots, tilted.pivots):
                self.assertAlmostEqual(dist2(before, p0), dist2(after, p1),
                                       places=6)
            moved = max(moved, abs(after[0] - before[0]))
        self.assertGreater(moved, 1.0)

    def test_height_at_passes_through_the_spot(self):
        m = self.model
        pose = m.pose(*pose_commands(SPLIT_Y, -10.0, 6.0))
        q = (480.0, 240.0, 0.0)
        x, y, z = pose.to_world(q)
        self.assertAlmostEqual(pose.height_at(q, x, y), z, places=10)


if __name__ == '__main__':
    unittest.main()
