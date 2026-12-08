"""BED_JOINT_VERIFY: +-tilt pairs report the pivot X/Y error."""
import json
import os
import shutil
import tempfile
import unittest
from dataclasses import replace

from support import NOMINAL
from fakes import TRUTH, FakeConfig, FakeGcmd, FakePrinter

import bed_joint_calibrate
from bed_joint_calibrate.plan import ab_order_problems, build_plan
from bed_joint_calibrate.simulate import simulate_touches
from bed_joint_calibrate.verify import (
    DEFAULT_VERIFY_SPOTS, analyse, angles_of, geometry_from_calibration,
    report_lines, verify_angles)

# The configured geometry the checks run against: the 11-11 calibration.
CONFIGURED = replace(NOMINAL, x_a=-34.0203, y_a=20.5341, x_b=634.2349,
                     y_b=22.2133, x_z=299.2809, y_z=323.9321, z_a=-6.31,
                     z_b=-6.31, z_z=-6.31)
PLAN = build_plan(CONFIGURED, verify_angles(10, 2))
FLATNESS = [0.03, -0.02, 0.04, -0.05, 0.01]


def run(truth, configured=CONFIGURED, noise=0.003):
    """The verification of `configured` on a machine that is `truth`."""
    touches = simulate_touches(truth, PLAN, DEFAULT_VERIFY_SPOTS,
                               noise=noise, seed=3, flatness=FLATNESS,
                               locate=configured)
    return analyse(configured, touches)


def shifted(geometry, names, amount):
    return replace(geometry, **{n: getattr(geometry, n) + amount
                                for n in names})


class PlanTest(unittest.TestCase):
    def test_pairs_with_level_poses_between_pitch_and_roll(self):
        self.assertEqual(verify_angles(10, 1),
                         [(0.0, 0.0), (0.0, 10.0), (0.0, -10.0), (0.0, 0.0),
                          (10.0, 0.0), (-10.0, 0.0), (0.0, 0.0)])

    def test_order_keeps_a_and_b_together(self):
        self.assertEqual(ab_order_problems(CONFIGURED, PLAN), [])

    def test_plan_labels_give_back_the_angles(self):
        self.assertEqual([angles_of(p.label) for p in PLAN],
                         [(p.roll, p.pitch) for p in PLAN])


class AnalysisTest(unittest.TestCase):
    def test_right_geometry_reports_no_shift(self):
        result = run(CONFIGURED)
        self.assertAlmostEqual(result.pitch.shift, 0.0, delta=0.03)
        self.assertAlmostEqual(result.roll.shift, 0.0, delta=0.03)
        self.assertIn("OK: pivot Y", "\n".join(report_lines(result, "t")))

    def test_common_pivot_y_shift_has_its_size_and_sign(self):
        # True pivots 0.5 mm toward -Y: the calibration must move by -0.5.
        result = run(shifted(CONFIGURED, ('y_a', 'y_b', 'y_z'), -0.5))
        self.assertAlmostEqual(result.pitch.shift, -0.5, delta=0.03)
        self.assertLess(result.pitch.spread, 0.05)
        self.assertAlmostEqual(result.roll.shift, 0.0, delta=0.03)
        text = "\n".join(report_lines(result, "t"))
        self.assertIn("move all three pivots' Y by -0.50", text)
        self.assertNotIn("per joint", text)

    def test_common_pivot_x_shift_shows_in_roll_only(self):
        result = run(shifted(CONFIGURED, ('x_a', 'x_b', 'x_z'), 0.3))
        self.assertAlmostEqual(result.roll.shift, 0.3, delta=0.03)
        self.assertAlmostEqual(result.pitch.shift, 0.0, delta=0.03)

    def test_one_joint_differs_between_spots_and_is_split_out(self):
        result = run(shifted(CONFIGURED, ('y_z',), 1.5))
        self.assertGreater(result.pitch.spread, 0.3)
        self.assertAlmostEqual(result.pitch.split['Z'], 1.5, delta=0.05)
        self.assertAlmostEqual(result.pitch.split['A/B'], 0.0, delta=0.05)
        text = "\n".join(report_lines(result, "t"))
        self.assertIn("one joint, not a common shift", text)
        self.assertIn("per joint (one joint off)", text)

    def test_one_side_joint_in_roll(self):
        result = run(shifted(CONFIGURED, ('x_b',), 0.5))
        self.assertAlmostEqual(result.roll.split['B'], 0.5, delta=0.08)
        self.assertAlmostEqual(result.roll.split['A'], 0.0, delta=0.08)

    def test_depth_does_not_pose_as_a_shift(self):
        result = run(shifted(CONFIGURED, ('z_a', 'z_b', 'z_z'), -0.3))
        self.assertAlmostEqual(result.pitch.shift, 0.0, delta=0.03)
        self.assertAlmostEqual(result.roll.shift, 0.0, delta=0.03)

    def test_without_repeats_repeatability_is_unknown_not_zero(self):
        plan = build_plan(CONFIGURED, verify_angles(10, 1))
        touches = simulate_touches(CONFIGURED, plan, DEFAULT_VERIFY_SPOTS,
                                   noise=0.003, seed=3)
        result = analyse(CONFIGURED, touches)
        self.assertIsNone(result.pitch.repeat_spread)
        self.assertIsNone(result.pitch.uncertainty)
        self.assertIn("repeatability unknown",
                      "\n".join(report_lines(result, "t")))

    def test_repeatability_bounds_the_shift(self):
        result = run(CONFIGURED, noise=0.01)
        self.assertGreater(result.pitch.repeat_spread, 0.0)
        self.assertAlmostEqual(
            result.pitch.uncertainty,
            0.5 * result.pitch.repeat_spread / 0.17, delta=0.02)


class CalibrationJsonTest(unittest.TestCase):
    def test_rails_origin_plus_offset(self):
        data = {'rails': {
            'A': {'origin': [0, 0, 0], 'offset': [-34.0203, 20.5341, -6.31]},
            'B': {'origin': [600, 0, 0], 'offset': [34.2349, 22.2133, -6.31]},
            'Z': {'origin': [300, 300, 0],
                  'offset': [-0.7191, 23.9321, -6.31]}}}
        geometry = geometry_from_calibration(data, NOMINAL)
        for name in ('x_a', 'y_a', 'x_b', 'y_b', 'x_z', 'y_z', 'z_a', 'z_b',
                     'z_z'):
            self.assertAlmostEqual(getattr(geometry, name),
                                   getattr(CONFIGURED, name), places=4)
        self.assertEqual(geometry.home_z, NOMINAL.home_z)

    def test_other_json_is_refused(self):
        with self.assertRaises(ValueError):
            geometry_from_calibration({'pivots': []}, NOMINAL)


class CommandTest(unittest.TestCase):
    """BED_JOINT_VERIFY on the simulated printer: its true machine is
    fakes.TRUTH; the section is configured 0.3 mm off in every pivot Y."""

    @classmethod
    def setUpClass(cls):
        cls.output_dir = tempfile.mkdtemp(prefix='bed_joint_verify_')
        cls.addClassCleanup(shutil.rmtree, cls.output_dir,
                            ignore_errors=True)
        configured = shifted(TRUTH, ('y_a', 'y_b', 'y_z'), -0.3)
        cls.config = {
            'output_dir': cls.output_dir, 'a_x': configured.x_a,
            'a_y': configured.y_a, 'b_x': configured.x_b,
            'b_y': configured.y_b, 'z_x': configured.x_z,
            'z_y': configured.y_z, 'a_pivot_z': configured.z_a,
            'b_pivot_z': configured.z_b, 'z_pivot_z': configured.z_z,
            'a_zero_offset': TRUTH.o_a, 'b_zero_offset': TRUTH.o_b,
            'verify_repeats': 1}

    def verify(self, params=None, config=None):
        printer = FakePrinter()
        bed_joint_calibrate.load_config(
            FakeConfig(printer, dict(self.config, **(config or {}))))
        gcmd = FakeGcmd(params)
        printer.commands['BED_JOINT_VERIFY'](gcmd)
        return printer, "\n".join(gcmd.lines)

    def newest(self, suffix):
        names = sorted(n for n in os.listdir(self.output_dir)
                       if n.startswith('bed_joint_verify-')
                       and n.endswith(suffix))
        return os.path.join(self.output_dir, names[-1])

    def test_plan_only_does_not_move(self):
        printer, text = self.verify({'PLAN_ONLY': 1})
        self.assertEqual(printer.toolhead.moves, 0)
        self.assertIn("7 poses (+-10 deg pitch and roll, 1 repeat(s)) x 5 "
                      "spots", text)

    def test_export_writes_the_moves_without_moving(self):
        printer, text = self.verify({'EXPORT': 1})
        self.assertEqual(printer.toolhead.moves, 0)
        self.assertTrue(os.path.exists(self.newest('-moves.gcode')))
        self.assertIn("Nothing was moved", text)

    def test_run_finds_the_configured_shift_and_stays_safe(self):
        printer, text = self.verify()
        self.assertEqual(printer.toolhead.clearance_violations, [])
        self.assertFalse(printer.toolhead.kinematics.probing)
        with open(self.newest('.json')) as fh:
            log = json.load(fh)
        result = log['meta']['verify']['result']
        # The true pivots are 0.3 mm further +Y than configured.
        self.assertAlmostEqual(result['pitch']['shift'], 0.3, delta=0.05)
        self.assertAlmostEqual(result['roll']['shift'], 0.0, delta=0.05)
        self.assertEqual(len(log['touches']), 7 * 5)
        self.assertIn("move all three pivots' Y by +0.3", text)

    def test_calibration_json_is_checked_instead(self):
        # The JSON holds the true pivots: nothing to correct.
        rails = {}
        for joint, origin in (('A', (0., 0., 0.)), ('B', (600., 0., 0.)),
                              ('Z', (300., 300., 0.))):
            j = joint.lower()
            rails[joint] = {'origin': list(origin), 'offset': [
                getattr(TRUTH, 'x_' + j) - origin[0],
                getattr(TRUTH, 'y_' + j) - origin[1],
                getattr(TRUTH, 'z_' + j) - origin[2]]}
        path = os.path.join(self.output_dir, 'machine-calibrated.json')
        with open(path, 'w') as fh:
            json.dump({'rails': rails}, fh)
        _printer, text = self.verify({'CALIBRATION': path})
        self.assertIn("against machine-calibrated.json", text)
        self.assertIn("OK: pivot Y", text)
        self.assertIn("OK: pivot X", text)


if __name__ == '__main__':
    unittest.main()
