"""machine.toml input and calibration overlay output."""
import builtins
import unittest

from support import (MACHINE_TOML, NOMINAL, OVERLAY_TOML, read,
                     reference_fit)

from bed_joint_calibrate import machine_toml

META = {'rotation_distance': {'A': 8.0, 'B': 8.0, 'Z': 8.0},
        'position_endstop': {'A': 439.0, 'B': 439.8, 'Z': 438.8},
        'unit': {'serial': 'TM-0000'}}
FITTED = ('x_a', 'x_b', 'y_a', 'y_b', 'x_z', 'y_z', 'o_a', 'o_b',
          'z_a', 'z_b', 'z_z')


def parse_with_subset_parser(text):
    """parse_toml as it behaves on Python without tomllib."""
    real_import = builtins.__import__

    def without_tomllib(name, *args, **kwargs):
        if name == 'tomllib':
            raise ImportError(name)
        return real_import(name, *args, **kwargs)
    builtins.__import__ = without_tomllib
    try:
        return machine_toml.parse_toml(text)
    finally:
        builtins.__import__ = real_import


class SubsetParserTest(unittest.TestCase):
    def setUp(self):
        try:
            import tomllib
        except ImportError:
            self.skipTest("tomllib unavailable for the cross-check")
        self.tomllib = tomllib

    def test_matches_tomllib_on_machine_toml(self):
        text = read(MACHINE_TOML)
        self.assertEqual(parse_with_subset_parser(text),
                         self.tomllib.loads(text))

    def test_matches_tomllib_on_the_overlay(self):
        text = read(OVERLAY_TOML)
        self.assertEqual(parse_with_subset_parser(text),
                         self.tomllib.loads(text))

    def test_multiline_array_and_string_escapes(self):
        text = 'a = [1,\n  2.5,  # two\n  -3]\nb = "x \\"y\\" #z"\n'
        self.assertEqual(parse_with_subset_parser(text),
                         self.tomllib.loads(text))


class GeometryFromMachineTest(unittest.TestCase):
    def setUp(self):
        self.machine = machine_toml.parse_toml(read(MACHINE_TOML))
        self.overlay = machine_toml.parse_toml(read(OVERLAY_TOML))

    def test_design_files_give_the_cad_geometry(self):
        geometry, _meta = machine_toml.geometry_from_machine(self.machine,
                                                            self.overlay)
        for name in ('x_a', 'x_b', 'y_a', 'y_b', 'x_z', 'y_z', 'z_a'):
            with self.subTest(name):
                self.assertAlmostEqual(getattr(geometry, name),
                                       getattr(NOMINAL, name), places=12)

    def test_home_outside_the_lift_limits_is_warned_about(self):
        _geometry, meta = machine_toml.geometry_from_machine(self.machine)
        self.assertTrue(any('outside limits' in w
                            for w in meta['warnings']))

    def test_measured_depth_is_read_as_a_prior(self):
        overlay = machine_toml.parse_toml(
            "[table.supports.A]\npivot_z_measured = -6.4\n"
            "pivot_z_sigma = 0.05\n")
        _geometry, meta = machine_toml.geometry_from_machine(self.machine,
                                                            overlay)
        self.assertEqual(meta['depth_measured'], {'A': (-6.4, 0.05)})

    def test_non_vertical_lift_is_rejected(self):
        overlay = {'table': {'supports': {'A': {'lift_axis': [0, 0.1, -1]}}}}
        with self.assertRaises(ValueError):
            machine_toml.geometry_from_machine(self.machine, overlay)

    def test_missing_support_is_rejected(self):
        del self.machine['table']['supports']['Z']
        with self.assertRaises(ValueError):
            machine_toml.geometry_from_machine(self.machine)


class OverlayWriterTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.result = reference_fit()
        cls.existing = read(OVERLAY_TOML)
        cls.text = machine_toml.overlay_text(cls.result, META, cls.existing,
                                             source="test")
        cls.supports = machine_toml.parse_toml(cls.text)['table']['supports']

    def test_existing_comments_and_sections_are_kept(self):
        self.assertIn("# pivot measured with a dial indicator", self.text)
        self.assertIn("[objects.stop_A]", self.text)

    def test_all_three_supports_are_written(self):
        self.assertEqual(set(self.supports), {'A', 'B', 'Z'})

    def test_fitted_geometry_round_trips(self):
        geometry, _meta = machine_toml.geometry_from_machine(
            machine_toml.parse_toml(read(MACHINE_TOML)),
            machine_toml.parse_toml(self.text))
        for name in FITTED:
            with self.subTest(name):
                self.assertAlmostEqual(getattr(geometry, name),
                                       getattr(self.result.geometry, name),
                                       delta=1e-4)

    def test_reference_values_are_recorded(self):
        self.assertEqual(self.supports['Z']['zero_offset'], 0)
        self.assertEqual(self.supports['A']['rotation_distance'], 8.0)
        self.assertEqual(self.supports['B']['position_endstop'], 439.8)
        self.assertEqual(self.supports['A']['source'], 'test')
        self.assertIn('sigma', self.supports['A'])

    def test_new_overlay_is_created_when_none_exists(self):
        text = machine_toml.overlay_text(self.result, META)
        parsed = machine_toml.parse_toml(text)
        self.assertEqual(parsed['unit']['serial'], 'TM-0000')
        self.assertEqual(set(parsed['table']['supports']), {'A', 'B', 'Z'})


class PatchTomlTextTest(unittest.TestCase):
    TEXT = "[a]\nx = 1   # keep me\ny = 2\n\n[b]\nz = 3\n"

    def test_existing_key_is_replaced_and_its_comment_kept(self):
        out = machine_toml.patch_toml_text(self.TEXT, {'a': {'x': '9'}})
        self.assertIn("x = 9", out)
        self.assertIn("# keep me", out)
        self.assertEqual(machine_toml.parse_toml(out)['a']['x'], 9)

    def test_missing_key_is_added_inside_its_section(self):
        out = machine_toml.patch_toml_text(self.TEXT, {'a': {'w': '7'}})
        parsed = machine_toml.parse_toml(out)
        self.assertEqual(parsed['a'], {'x': 1, 'y': 2, 'w': 7})
        self.assertEqual(parsed['b'], {'z': 3})

    def test_missing_section_is_appended(self):
        out = machine_toml.patch_toml_text(self.TEXT, {'c.d': {'k': '"v"'}})
        self.assertEqual(machine_toml.parse_toml(out)['c']['d'], {'k': 'v'})


class FormatNumberTest(unittest.TestCase):
    def test_trailing_zeros_and_negative_zero_are_dropped(self):
        self.assertEqual(machine_toml.format_number(1.5), '1.5')
        self.assertEqual(machine_toml.format_number(2.0), '2')
        self.assertEqual(machine_toml.format_number(-0.00001), '0')
        self.assertEqual(machine_toml.format_number(-6.2625), '-6.2625')


if __name__ == '__main__':
    unittest.main()
