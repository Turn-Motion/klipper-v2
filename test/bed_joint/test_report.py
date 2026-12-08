"""Acceptance, convergence between passes, report text and the probe log."""
import json
import unittest
from dataclasses import replace

from support import NOMINAL, reference_fit, reference_touches

from bed_joint_calibrate import report, touches

ENDSTOPS = {'A': 439.0, 'B': 439.8}


class AcceptanceTest(unittest.TestCase):
    def test_reference_fit_is_accepted(self):
        self.assertTrue(report.is_accepted(reference_fit()))

    def test_tight_tolerance_rejects_and_names_the_value(self):
        result = reference_fit()
        self.assertEqual(report.over_tolerance(result, {'x_a': 1e-6}),
                         ['x_a'])
        self.assertFalse(report.is_accepted(result, {'x_a': 1e-6}))


class ConvergenceTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.result = reference_fit()
        cls.previous = report.result_to_dict(
            cls.result, {'position_endstop': ENDSTOPS})

    def test_identical_pass_converges(self):
        changes = report.compare_passes(self.previous, self.result,
                                        ENDSTOPS)
        self.assertTrue(report.is_converged(changes))

    def test_offsets_moved_into_the_endstops_still_converge(self):
        """After APPLY the endstops absorb the offsets: o -> 0 while
        position_endstop grows by o."""
        fitted = self.result.geometry
        applied = replace(self.result,
                          geometry=replace(fitted, o_a=0.0, o_b=0.0))
        changes = report.compare_passes(
            self.previous, applied,
            {'A': ENDSTOPS['A'] + fitted.o_a,
             'B': ENDSTOPS['B'] + fitted.o_b})
        self.assertTrue(report.is_converged(changes))

    def test_a_real_change_is_not_converged(self):
        moved = replace(self.result, geometry=replace(
            self.result.geometry, x_a=self.result.geometry.x_a + 0.2))
        changes = report.compare_passes(self.previous, moved)
        self.assertFalse(report.is_converged(changes))
        self.assertEqual([c.name for c in changes if not c.converged],
                         ['x_a'])

    def test_result_dict_is_json_serialisable(self):
        restored = json.loads(json.dumps(self.previous))
        self.assertEqual(restored['geometry'],
                         self.result.geometry.to_dict())


class ReportTextTest(unittest.TestCase):
    def test_report_states_acceptance_and_convergence(self):
        result = reference_fit()
        previous = report.result_to_dict(result)
        text = "\n".join(report.report_lines(result, previous=previous))
        self.assertIn("ACCEPTED", text)
        self.assertIn("CONVERGED", text)
        self.assertNotIn("NOT CONVERGED", text)
        self.assertIn("home-pose drift", text)
        self.assertIn("flatness offsets", text)

    def test_rejected_values_are_marked(self):
        lines = report.report_lines(reference_fit(), {'x_a': 1e-6})
        self.assertTrue(any(line.startswith('x_a') and '> tol' in line
                            for line in lines))
        self.assertTrue(lines[-1].startswith("REJECTED"))

    def test_config_snippet_holds_the_staged_values(self):
        # The text to paste and BED_JOINT_APPLY come from the same values.
        geometry = reference_fit().geometry
        snippet = report.config_snippet(geometry)
        for (section, option), value in report.klipper_values(
                geometry).items():
            with self.subTest(option):
                self.assertIn("[%s]" % section, snippet)
                for line in value.strip().splitlines():
                    self.assertIn(line.strip(), snippet)
                self.assertIn(option + ":", snippet)

    def test_klipper_values_follow_the_geometry(self):
        geometry = reference_fit().geometry
        values = report.klipper_values(geometry)
        self.assertAlmostEqual(
            float(values[('bed_joint_carriages', 'a_joint_home_x')]),
            geometry.x_a, places=4)
        z_positions = values[('z_tilt', 'z_positions')].split()
        # Z, A, B order.
        self.assertAlmostEqual(float(z_positions[0].rstrip(',')),
                               geometry.x_z, places=4)


class ProbeLogTest(unittest.TestCase):
    def test_log_round_trips_through_json(self):
        recorded = list(reference_touches())
        data = json.loads(json.dumps(touches.log_to_dict(
            NOMINAL, recorded, {'unit': {'serial': 'TM-0000'}})))
        geometry, loaded, meta = touches.log_from_dict(data)
        self.assertEqual(geometry, NOMINAL)
        self.assertEqual(loaded, recorded)
        self.assertEqual(meta['unit']['serial'], 'TM-0000')

    def test_log_without_probe_counts_still_reads(self):
        # Logs written before retries/settle_extra_ms were recorded.
        data = touches.log_to_dict(NOMINAL, reference_touches())
        for touch in data['touches']:
            del touch['retries'], touch['settle_extra_ms']
        _geometry, back, _meta = touches.log_from_dict(data)
        self.assertEqual(sum(t.retries + t.settle_extra_ms for t in back), 0)

    def test_unknown_log_version_is_refused(self):
        with self.assertRaises(ValueError):
            touches.log_from_dict({'version': 1, 'poses': []})

    def test_home_drift_needs_two_home_poses(self):
        recorded = [t for t in reference_touches() if t.pose != 'home2'
                    and t.pose != 'home3']
        self.assertIsNone(touches.home_drift(recorded))
        self.assertIsNotNone(touches.home_drift(reference_touches()))


if __name__ == '__main__':
    unittest.main()
