"""BED_JOINT_CALIBRATE end to end against a simulated printer."""
import configparser
import json
import os
import shutil
import tempfile
import unittest

from support import MACHINE_TOML, OVERLAY_TOML, read
from fakes import (ENDSTOPS, RAIL_SPAN, TRUTH, CommandError, FakeConfig,
                   FakeGcmd, FakePrinter)

import bed_joint_calibrate
from bed_joint_calibrate import machine_toml
from bed_joint_calibrate.command import probe_order
from bed_joint_calibrate.plan import DEFAULT_POSE_ANGLES
from bed_joint_calibrate.sim_probe import SimulatedProbe

# Pivot depths "measured" with calipers, a few hundredths off.
MEASURED = {'a_pivot_z_measured': TRUTH.z_a + 0.05,
            'b_pivot_z_measured': TRUTH.z_b - 0.04,
            'z_pivot_z_measured': TRUTH.z_z + 0.03}
TOLERANCE = {'x_a': 0.05, 'x_b': 0.05, 'y_a': 0.10, 'y_b': 0.10,
             'x_z': 0.10, 'y_z': 0.10, 'o_a': 0.03, 'o_b': 0.03,
             'z_a': 0.10, 'z_b': 0.10, 'z_z': 0.10}
SPOTS = 5


def run_command(values, params=None, printer=None):
    printer = printer or FakePrinter()
    bed_joint_calibrate.load_config(FakeConfig(printer, values))
    gcmd = FakeGcmd(params)
    printer.command(gcmd)
    return printer, gcmd


class CommandTestCase(unittest.TestCase):
    """A scratch output directory per test class."""

    @classmethod
    def setUpClass(cls):
        cls.output_dir = tempfile.mkdtemp(prefix='bed_joint_')
        cls.addClassCleanup(shutil.rmtree, cls.output_dir,
                            ignore_errors=True)
        cls.config = dict(MEASURED, output_dir=cls.output_dir, bootstrap=10)

    @classmethod
    def output(cls, suffix):
        """Path of the newest timestamped output with this suffix."""
        names = sorted(n for n in os.listdir(cls.output_dir)
                       if n.startswith('bed_joint_calibrate-2')
                       and n.endswith(suffix))
        return os.path.join(cls.output_dir, names[-1])

    def assert_geometry_recovered(self, geometry):
        for name, tolerance in TOLERANCE.items():
            with self.subTest(name):
                self.assertAlmostEqual(geometry[name], getattr(TRUTH, name),
                                       delta=tolerance)


class PlanCheckTest(CommandTestCase):
    def test_plan_only_reports_without_moving(self):
        printer, gcmd = run_command(self.config, {'PLAN_ONLY': 1})
        self.assertEqual(printer.toolhead.moves, 0)
        self.assertIn("Plan: 17 poses (14 tilted + 3 level) x 5 spots, "
                      "run order:\n  1. level\n  2. roll +5\n", gcmd.text)

    def test_commented_pose_list_from_printer_cfg(self):
        # One pose per line with a comment, as Klipper reads printer.cfg.
        parser = configparser.RawConfigParser(
            strict=False, inline_comment_prefixes=(';', '#'))
        parser.read_string("[bed_joint_calibrate]\npose_angles:\n"
                           "  0, 0      # level\n"
                           "  10, 0     # roll +10\n"
                           "  -10, 10   # roll -10, pitch +10\n"
                           "  0, 0      # level\n")
        config = dict(self.config, pose_angles=parser.get(
            'bed_joint_calibrate', 'pose_angles'))
        _printer, gcmd = run_command(config, {'PLAN_ONLY': 1, 'FORCE': 1})
        self.assertIn("run order:\n  1. level\n  2. roll +10\n"
                      "  3. roll -10, pitch +10\n  4. level", gcmd.text)

    def test_order_moving_a_without_b_is_refused_before_any_motion(self):
        printer = FakePrinter()
        config = dict(self.config,
                      pose_angles="0,0, 3,0, -3,0, 0,3, 0,-3, 0,0")
        with self.assertRaisesRegex(
                CommandError, r"pose 4 \(pitch \+3\) after pose 3 "
                r"\(roll -3\): A moves [0-9.]+ mm, B [0-9.]+ mm"):
            run_command(config, {'PLAN_ONLY': 1}, printer)
        self.assertEqual(printer.toolhead.moves, 0)

    def test_weak_plan_is_refused_before_any_motion(self):
        printer = FakePrinter()
        config = dict(self.config, pose_angles="0,5, 0,-5, 0,10, 0,-10")
        with self.assertRaisesRegex(CommandError, "plan check fails"):
            run_command(config, printer=printer)
        self.assertEqual(printer.toolhead.moves, 0)


class FullRunTest(CommandTestCase):
    """One pass with APPLY=1, geometry from the config section."""

    @classmethod
    def setUpClass(cls):
        super().setUpClass()
        cls.printer, cls.gcmd = run_command(cls.config, {'APPLY': 1})
        with open(cls.output('-result.json')) as fh:
            cls.result = json.load(fh)
        log_name = os.path.basename(cls.output('-result.json')).replace(
            '-result', '')
        with open(os.path.join(cls.output_dir, log_name)) as fh:
            cls.log = json.load(fh)
        cls.staged = cls.printer.configfile.staged

    def test_bed_stays_clear_of_the_nozzle(self):
        self.assertEqual(self.printer.toolhead.clearance_violations, [])

    def test_probe_session_and_probing_flag_are_restored(self):
        self.assertEqual(self.printer.probe.mcu_probe.open_sessions, 0)
        self.assertFalse(self.printer.toolhead.kinematics.probing)

    def test_bed_is_parked_level_short_of_the_endstops(self):
        # Level is the homed pose; parked park_margin (10 mm) short of the
        # endstops, never driven into the switches.
        position = self.printer.toolhead.position
        for axis, endstop in zip((2, 3, 4), ENDSTOPS):
            self.assertAlmostEqual(position[axis], endstop - 10.0, places=9)

    def test_xy_moves_first_with_the_bed_still_down(self):
        start, _to, gap = self.printer.toolhead.xy_moves[0]
        self.assertEqual(start, (300.0, 150.0))
        self.assertGreater(gap, 400.0)      # at the endstops, as homed

    def test_bed_waits_a_clearance_below_the_path(self):
        # Between spots the bed waits 5 mm below the surface along the
        # path, not below the highest spot of a tilted pose: the gap at the
        # start of a move is 5 mm plus at most the rise to the next spot.
        gaps = [gap for _f, _t, gap in self.printer.toolhead.xy_moves[1:]]
        self.assertGreater(min(gaps), 4.0)
        self.assertLess(sorted(gaps)[len(gaps) // 2], 12.0)

    def test_every_touch_is_a_stock_probe_with_its_samples(self):
        samples = self.printer.probe.get_probe_params()['samples']
        self.assertEqual(self.printer.objects['homing'].probing_moves,
                         len(self.log['touches']) * samples)

    def test_log_holds_every_spot_of_every_pose(self):
        touches = self.log['touches']
        self.assertEqual(len(touches),
                         SPOTS * len(DEFAULT_POSE_ANGLES))
        self.assertLessEqual({'home1', 'home2', 'home3'},
                             {t['pose'] for t in touches})

    def test_log_records_what_the_result_is_relative_to(self):
        meta = self.log['meta']
        self.assertEqual(meta['rotation_distance'],
                         {'Z': 8.0, 'A': 8.0, 'B': 8.0})
        self.assertEqual(meta['position_endstop']['B'], ENDSTOPS[2])

    def test_probe_follows_each_spot_as_the_bed_tilts(self):
        xs = [t['x'] for t in self.log['touches'] if t['spot'] == 1]
        self.assertGreater(max(xs) - min(xs), 1.0)

    def test_geometry_is_recovered(self):
        self.assert_geometry_recovered(self.result['geometry'])

    def test_report_is_accepted_with_diagnostics(self):
        text = self.gcmd.text
        self.assertIn("ACCEPTED", text)
        self.assertIn("home-pose drift", text)
        self.assertIn("flatness offsets", text)

    def test_endstop_is_staged_at_the_true_switch_point(self):
        staged = float(self.staged[('stepper_a', 'position_endstop')])
        self.assertAlmostEqual(staged, ENDSTOPS[1] + TRUTH.o_a, delta=0.03)

    def test_the_whole_rail_shifts_with_its_switch(self):
        # The fit corrects where a switch is known to be, not where the
        # rail is, so both ends of the rail move with it by the same
        # amount: the over-travel stop stays just past the switch and the
        # travel below it is unchanged.
        for section, endstop in (('stepper_a', ENDSTOPS[1]),
                                 ('stepper_b', ENDSTOPS[2])):
            with self.subTest(section):
                shift = (float(self.staged[(section, 'position_endstop')])
                         - endstop)
                self.assertAlmostEqual(
                    float(self.staged[(section, 'position_max')]),
                    endstop + shift, places=4)
                self.assertAlmostEqual(
                    float(self.staged[(section, 'position_min')]),
                    endstop - RAIL_SPAN + shift, places=4)

    def test_a_lowered_switch_lowers_the_over_travel_stop(self):
        # o_b < 0, so B's switch comes down.  Staging position_max only
        # when the switch rises above it used to leave the stop where it
        # was, and the rail then accepted moves past the switch.
        staged = float(self.staged[('stepper_b', 'position_endstop')])
        self.assertLess(staged, ENDSTOPS[2])
        self.assertAlmostEqual(
            float(self.staged[('stepper_b', 'position_max')]), staged,
            places=4)

    def test_the_lift_spans_stay_equal(self):
        # position_max - position_min is what the coordinated bed homing
        # interpolates against, so a correction that changed one rail's
        # span would tilt the bed on every homing move afterwards.
        for section in ('stepper_a', 'stepper_b'):
            with self.subTest(section):
                self.assertAlmostEqual(
                    float(self.staged[(section, 'position_max')])
                    - float(self.staged[(section, 'position_min')]),
                    RAIL_SPAN, places=4)

    def test_kinematics_values_are_staged(self):
        self.assertAlmostEqual(
            float(self.staged[('bed_joint_carriages', 'a_joint_home_x')]),
            TRUTH.x_a, delta=0.05)
        self.assertIn(('CartesianXY3ZSafety',
                       'y_distance_between_ab_center_and_z'), self.staged)

    def test_z_tilt_positions_are_staged_in_z_a_b_order(self):
        rows = self.staged[('z_tilt', 'z_positions')].strip().splitlines()
        first_x = [float(row.split(',')[0]) for row in rows]
        for got, want in zip(first_x, (TRUTH.x_z, TRUTH.x_a, TRUTH.x_b)):
            self.assertAlmostEqual(got, want, delta=0.1)

    def test_section_geometry_is_staged_with_offsets_zeroed(self):
        section = 'bed_joint_calibrate'
        self.assertEqual(self.staged[(section, 'a_zero_offset')], "0")
        self.assertAlmostEqual(float(self.staged[(section, 'z_x')]),
                               TRUTH.x_z, delta=0.1)
        self.assertAlmostEqual(float(self.staged[(section, 'b_pivot_z')]),
                               TRUTH.z_b, delta=0.1)


class OverlayRunTest(CommandTestCase):
    """Geometry from machine.toml; WRITE_OVERLAY=1, then a second pass
    that starts from the written overlay."""

    @classmethod
    def setUpClass(cls):
        super().setUpClass()
        cls.overlay = os.path.join(cls.output_dir, 'TM-0000.toml')
        measured = {
            'table.supports.' + support: {
                'pivot_z_measured': "%.4f" % MEASURED[
                    '%s_pivot_z_measured' % support.lower()],
                'pivot_z_sigma': '0.1'}
            for support in ('A', 'B', 'Z')}
        with open(cls.overlay, 'w') as fh:
            fh.write(machine_toml.patch_toml_text(read(OVERLAY_TOML),
                                                  measured))
        cls.config = {'output_dir': cls.output_dir, 'bootstrap': 10,
                      'machine_toml': MACHINE_TOML,
                      'calibration_toml': cls.overlay}
        run_command(cls.config, {'WRITE_OVERLAY': 1})
        cls.written = read(cls.overlay)
        _printer, cls.second_pass = run_command(cls.config)

    def test_overlay_is_backed_up_and_keeps_its_comments(self):
        self.assertTrue(os.path.exists(self.overlay + '.bak'))
        self.assertIn("# pivot measured with a dial indicator",
                      self.written)

    def test_overlay_holds_the_recovered_geometry(self):
        geometry, _meta = machine_toml.geometry_from_machine(
            machine_toml.load_toml(MACHINE_TOML),
            machine_toml.parse_toml(self.written))
        self.assert_geometry_recovered(geometry.to_dict())

    def test_overlay_records_endstop_and_step_scale(self):
        support = machine_toml.parse_toml(
            self.written)['table']['supports']['A']
        self.assertEqual(support['position_endstop'], ENDSTOPS[1])
        self.assertEqual(support['rotation_distance'], 8.0)

    def test_second_pass_reports_convergence(self):
        text = self.second_pass.text
        self.assertIn("vs previous pass", text)
        self.assertIn("CONVERGED", text)
        self.assertNotIn("NOT CONVERGED", text)


class SimulatedProbeTest(CommandTestCase):
    """[bed_joint_sim_probe] replaces the physical contact (Docker sim):
    the command must run end to end without a real probing move."""

    @classmethod
    def setUpClass(cls):
        super().setUpClass()
        cls.printer = FakePrinter()
        simulator = SimulatedProbe(FakeConfig(cls.printer, {
            'a_x': TRUTH.x_a, 'a_y': TRUTH.y_a, 'b_x': TRUTH.x_b,
            'b_y': TRUTH.y_b, 'z_x': TRUTH.x_z, 'z_y': TRUTH.y_z,
            'a_pivot_z': TRUTH.z_a, 'b_pivot_z': TRUTH.z_b,
            'z_pivot_z': TRUTH.z_z, 'a_switch': ENDSTOPS[1] + TRUTH.o_a,
            'b_switch': ENDSTOPS[2] + TRUTH.o_b, 'seed': 1,
            'no_physical_bed': True}))
        # The fake toolhead judges clearance against the same contact
        # height the simulator uses.
        simulator.prepare(cls.printer.toolhead)
        machine = cls.printer.toolhead.machine
        machine.trigger_height = simulator.trigger_height
        cls.printer.objects['bed_joint_sim_probe'] = simulator
        _printer, cls.gcmd = run_command(cls.config, printer=cls.printer)
        with open(cls.output('-result.json')) as fh:
            cls.result = json.load(fh)

    def test_no_real_probing_move_is_made(self):
        self.assertEqual(self.printer.objects['homing'].probing_moves, 0)
        self.assertTrue(self.result['meta']['simulated'])

    def test_simulated_geometry_is_recovered(self):
        self.assert_geometry_recovered(self.result['geometry'])

    def test_motion_stays_safe(self):
        self.assertEqual(self.printer.toolhead.clearance_violations, [])
        self.assertFalse(self.printer.toolhead.kinematics.probing)

    def test_the_run_and_the_report_both_say_it_is_simulated(self):
        # A simulated pass reads exactly like a real one - residuals,
        # ACCEPTED, a config snippet - so it has to say which it is where
        # someone watching the console will see it.
        # Two separate statements, so neither can stand in for the
        # other: the run says it as it starts, the fit says it in the
        # report that gets read afterwards.
        self.assertIn("[bed_joint_sim_probe] is configured",
                      self.gcmd.text)
        self.assertIn("fitted to computed contacts", self.gcmd.text)

    def test_a_simulated_fit_is_not_staged_without_force(self):
        # The dangerous half: staging puts these invented endstops into
        # printer.cfg the moment anyone runs SAVE_CONFIG.
        apply = self.printer.commands['BED_JOINT_APPLY']
        with self.assertRaisesRegex(CommandError, "bed_joint_sim_probe"):
            apply(FakeGcmd())
        self.assertEqual(dict(self.printer.configfile.staged), {})
        # FORCE is the same override that writes a fit which was not
        # accepted: it says "I know what this is".
        apply(FakeGcmd({'FORCE': 1}))
        self.assertIn(('stepper_a', 'position_endstop'),
                      dict(self.printer.configfile.staged))


class SimulatedProbeGuardTest(unittest.TestCase):
    """[bed_joint_sim_probe] has to be asked for.  Klipper cannot tell
    whether a bed is present, so a section left behind after a sim run
    would quietly fit the next calibration to invented contacts."""

    def test_the_section_refuses_to_load_without_the_confirmation(self):
        with self.assertRaisesRegex(CommandError, "no_physical_bed"):
            SimulatedProbe(FakeConfig(FakePrinter(), {}))

    def test_the_confirmation_is_what_loads_it(self):
        probe = SimulatedProbe(FakeConfig(FakePrinter(),
                                          {'no_physical_bed': True}))
        self.assertEqual(probe.results, [])


class RepeatedPassTest(CommandTestCase):
    """Passes repeat without SAVE_CONFIG; BED_JOINT_APPLY stages the last
    accepted fit afterwards, without probing again."""

    @classmethod
    def setUpClass(cls):
        super().setUpClass()
        cls.printer = FakePrinter()
        cls.calibrate = bed_joint_calibrate.load_config(
            FakeConfig(cls.printer, cls.config))
        cls.first, cls.second = FakeGcmd(), FakeGcmd()
        cls.printer.command(cls.first)
        with open(cls.output('-result.json')) as fh:
            cls.first_result = json.load(fh)
        cls.printer.command(cls.second)
        cls.second_log = cls.output('.json').replace('-result', '')
        cls.staged_after_passes = dict(cls.printer.configfile.staged)

    def test_second_pass_starts_from_the_first_fit(self):
        with open(self.second_log) as fh:
            started_from = json.load(fh)['geometry']
        for name in TOLERANCE:
            with self.subTest(name):
                self.assertAlmostEqual(
                    started_from[name],
                    self.first_result['geometry'][name], places=9)

    def test_second_pass_converges_without_save_config(self):
        self.assertIn("starts from this fit", self.first.text)
        self.assertIn("CONVERGED", self.second.text)
        self.assertNotIn("NOT CONVERGED", self.second.text)
        self.assertEqual(self.staged_after_passes, {})

    def test_apply_stages_without_probing_and_is_repeatable(self):
        moves = self.printer.toolhead.moves
        apply = self.printer.commands['BED_JOINT_APPLY']
        apply(FakeGcmd())
        first = dict(self.printer.configfile.staged)
        apply(FakeGcmd())
        self.assertEqual(self.printer.toolhead.moves, moves)
        self.assertEqual(self.printer.configfile.staged, first)
        self.assertAlmostEqual(
            float(first[('stepper_a', 'position_endstop')]),
            ENDSTOPS[1] + TRUTH.o_a, delta=0.03)

    def test_apply_after_a_restart_reads_the_saved_result(self):
        printer = FakePrinter()
        bed_joint_calibrate.load_config(FakeConfig(printer, self.config))
        printer.commands['BED_JOINT_APPLY'](FakeGcmd())
        self.assertIn(('bed_joint_carriages', 'a_joint_home_x'),
                      printer.configfile.staged)


class ApplyGuardTest(CommandTestCase):
    def test_apply_without_a_result_is_refused(self):
        printer = FakePrinter()
        bed_joint_calibrate.load_config(FakeConfig(printer, self.config))
        with self.assertRaisesRegex(CommandError, "run BED_JOINT_CALIBRATE"):
            printer.commands['BED_JOINT_APPLY'](FakeGcmd())

    def test_rejected_fit_is_not_applied_unless_forced(self):
        config = dict(self.config, tolerance_x=1e-6)
        printer, gcmd = run_command(config, {'FORCE': 1})
        self.assertIn("REJECTED", gcmd.text)
        self.assertIn("previous geometry", gcmd.text)
        apply = printer.commands['BED_JOINT_APPLY']
        with self.assertRaisesRegex(CommandError, "not accepted"):
            apply(FakeGcmd())
        apply(FakeGcmd({'FORCE': 1}))
        self.assertTrue(printer.configfile.staged)


class ProbeOrderTest(unittest.TestCase):
    """Spots in a pose are probed from the highest expected contact command
    down, so the slow lifts pass through the heights once."""

    # A 3 x 3 grid: indices 0-2 at y 110, 3-5 at y 180, 6-8 at y 250.
    XS = [100.0, 300.0, 500.0] * 3
    YS = [110.0] * 3 + [180.0] * 3 + [250.0] * 3

    def order(self, expects):
        return probe_order(range(9), self.XS, self.YS, expects)

    def test_tilted_pose_goes_through_its_heights_once(self):
        # Mixed tilt: the contact command changes along X and Y.
        expects = [0.4 * x - 0.1 * y for x, y in zip(self.XS, self.YS)]
        ordered = [expects[k] for k in self.order(expects)]
        self.assertEqual(ordered, sorted(ordered, reverse=True))

    def test_level_pose_goes_column_by_column(self):
        # Within 2 mm: one band, along X, same X together, Y alternating.
        expects = [0.0, 0.3, -0.2, 0.1, 0.0, 0.2, -0.1, 0.4, 0.1]
        self.assertEqual(self.order(expects), [0, 3, 6, 7, 4, 1, 2, 5, 8])

    def test_band_starts_on_the_higher_side(self):
        # The command falls to the right: the right side is higher.
        expects = [-0.5 * (x - 300.0) / 200.0 for x in self.XS]
        self.assertEqual(self.order(expects)[:3], [2, 5, 8])


class ProbeSettleTest(CommandTestCase):
    """probe_settle_ms pauses before each probe, then the probe must read
    open (QUERY_PROBE style); an early trigger redoes the spot."""

    def test_default_pause_is_500_ms_before_every_spot(self):
        printer, gcmd = run_command(self.config, {'MAX_POSES': 1})
        self.assertIn("the probe settled in time at every spot", gcmd.text)
        dwells = printer.toolhead.dwells
        self.assertEqual([seconds for seconds, _pos in dwells],
                         [0.5] * SPOTS)
        for _seconds, position in dwells:
            # At the approach height, just before the probing move (5 mm,
            # less the first touch's deliberate 1.3 mm datum error).
            self.assertGreater(printer.toolhead.machine.gap(position), 3.5)
        # Each spot's probe state was checked after its pause.
        self.assertEqual(printer.probe.mcu_probe.queries, SPOTS)

    def test_zero_disables_the_pause(self):
        printer, _gcmd = run_command(dict(self.config, probe_settle_ms=0),
                                     {'MAX_POSES': 1})
        self.assertEqual([s for s, _p in printer.toolhead.dwells if s],
                         [])

    def test_waits_until_the_probe_reads_open(self):
        printer = FakePrinter()
        printer.probe.mcu_probe.settling = 3
        _printer, gcmd = run_command(self.config, {'MAX_POSES': 1},
                                     printer)
        polls = [s for s, _p in printer.toolhead.dwells if s == 0.1]
        self.assertEqual(len(polls), 3)
        self.assertIn("Probe needed 300 ms more to settle", gcmd.text)
        # Recorded on the touch and summed up after probing.
        with open(self.output('.json')) as fh:
            touches = json.load(fh)['touches']
        self.assertEqual([t['settle_extra_ms'] for t in touches],
                         [300] + [0] * (SPOTS - 1))
        self.assertIn("1 needed extra settle time (up to 300 ms)", gcmd.text)

    def test_a_probe_that_never_opens_stops_before_probing(self):
        printer = FakePrinter()
        printer.probe.mcu_probe.settling = 10**6
        # Each spot is skipped ("probe did not settle"), then too many
        # failures stop the run - without a single probing move.
        with self.assertRaisesRegex(CommandError, "spots failed so far"):
            run_command(self.config, {'MAX_POSES': 1}, printer)
        self.assertEqual(printer.objects['homing'].probing_moves, 0)

    def test_early_trigger_is_retried(self):
        # The first sample of spot 2, and the second sample of spot 3
        # (after the retract, where there is no pause).
        printer = FakePrinter()
        printer.objects['homing'].early_triggers = {3, 7}
        _printer, gcmd = run_command(self.config, {'MAX_POSES': 1,
                                                   'FIT': 0}, printer)
        self.assertEqual(gcmd.text.count("Probe read triggered before "
                                         "moving"), 2)
        with open(self.output('.json')) as fh:
            touches = json.load(fh)['touches']
        self.assertEqual(len(touches), SPOTS)
        self.assertEqual([t['retries'] for t in touches],
                         [0, 1, 1, 0, 0])
        self.assertIn("2 retried after an early trigger (2 retries)",
                      gcmd.text)
        self.assertEqual(printer.toolhead.clearance_violations, [])

    def test_repeated_early_triggers_give_up(self):
        printer = FakePrinter()
        printer.objects['homing'].early_triggers = set(range(1, 100))
        with self.assertRaisesRegex(CommandError, "spots failed so far"):
            run_command(self.config, {'MAX_POSES': 1}, printer)

    def test_export_shows_the_pause(self):
        run_command(dict(self.config, probe_settle_ms=700),
                    {'EXPORT': 1, 'MAX_POSES': 1})
        names = sorted(n for n in os.listdir(self.output_dir)
                       if n.endswith('-moves.gcode'))
        with open(os.path.join(self.output_dir, names[-1])) as fh:
            lines = fh.read().splitlines()
        pauses = [k for k, line in enumerate(lines) if line == 'G4 P700']
        self.assertEqual(len(pauses), SPOTS)
        for k in pauses:
            self.assertIn('contact expected', lines[k + 1])


class SkippedSpotTest(CommandTestCase):
    """A spot whose measurement fails is skipped and reported; the fit
    uses the rest.  Motion errors still stop the run."""

    def run_with(self, failures, params=None):
        printer = FakePrinter()
        printer.objects['homing'].failures = failures
        _printer, gcmd = run_command(self.config, dict(
            {'MAX_POSES': 1, 'FIT': 0}, **(params or {})), printer)
        return printer, gcmd

    def test_failed_measurement_skips_only_that_spot(self):
        # Probing move 3: the 2nd spot's first sample (2 samples a spot).
        printer, gcmd = self.run_with(
            {3: "Probe samples exceed samples_tolerance"})
        with open(self.output('.json')) as fh:
            log = json.load(fh)
        self.assertEqual(len(log['touches']), SPOTS - 1)
        skipped = log['meta']['skipped']
        self.assertEqual(len(skipped), 1)
        self.assertEqual(skipped[0]['reason'],
                         "probe samples spread beyond samples_tolerance")
        self.assertNotIn(skipped[0]['spot'],
                         [t['spot'] for t in log['touches']])
        self.assertIn("Skipped 1 spot(s), the fit uses the rest", gcmd.text)
        self.assertEqual(printer.toolhead.clearance_violations, [])

    def test_many_failures_stop_the_run(self):
        failures = {n: "No trigger on probe after full movement"
                    for n in range(1, 100)}
        with self.assertRaisesRegex(CommandError, "spots failed so far"):
            self.run_with(failures)

    def test_motion_errors_still_stop_the_run(self):
        with self.assertRaisesRegex(CommandError, "Safety check blocked"):
            self.run_with({3: "Safety check blocked move"})


class ProbeTravelLimitTest(unittest.TestCase):
    """probe.py: PROBE_TRAVEL_LIMIT aims one probe beyond the configured
    probe_travel_limit (-1.5), keeping the tilt."""

    def probe_target(self, params):
        printer = FakePrinter()
        toolhead = printer.toolhead
        toolhead.position[2:5] = [10.0, 30.0, -12.0]    # tilted, clear
        session = printer.probe.start_probe_session(FakeGcmd())
        try:
            session.run_probe(FakeGcmd(dict(params, SAMPLES=1)))
        except CommandError:
            pass        # no contact by the target: only the aim matters
        finally:
            session.end_probe_session()
        return printer.objects['homing'].targets[0][2:5]

    def test_configured_limit_by_default(self):
        self.assertEqual(self.probe_target({}), [-1.5, 18.5, -23.5])

    def test_limit_for_one_probe(self):
        self.assertEqual(self.probe_target({'PROBE_TRAVEL_LIMIT': -40}),
                         [-40.0, -20.0, -62.0])


class MaxPosesTest(CommandTestCase):
    def test_one_pose_probes_and_stops_without_a_fit(self):
        printer, gcmd = run_command(self.config, {'MAX_POSES': 1})
        self.assertIn("MAX_POSES=1", gcmd.text)
        self.assertNotIn("ACCEPTED", gcmd.text)
        with open(self.output('.json')) as fh:
            poses = {t['pose'] for t in json.load(fh)['touches']}
        self.assertEqual(poses, {'home1'})
        self.assertEqual(printer.toolhead.clearance_violations, [])


class ExportTest(CommandTestCase):
    """EXPORT=1 writes the run's moves as G-code and moves nothing."""

    @classmethod
    def setUpClass(cls):
        super().setUpClass()
        cls.printer, cls.gcmd = run_command(cls.config, {'EXPORT': 1})
        names = sorted(n for n in os.listdir(cls.output_dir)
                       if n.endswith('-moves.gcode'))
        with open(os.path.join(cls.output_dir, names[-1])) as fh:
            cls.lines = fh.read().splitlines()
        cls.moves = [line for line in cls.lines if line.startswith('G1')]

    def test_nothing_moves_and_the_probe_is_not_used(self):
        self.assertEqual(self.printer.toolhead.moves, 0)
        self.assertEqual(self.printer.objects['homing'].probing_moves, 0)
        self.assertEqual(self.printer.probe.mcu_probe.open_sessions, 0)
        self.assertIn("Nothing was moved", self.gcmd.text)

    def test_file_holds_every_pose_and_probe_sample(self):
        text = "\n".join(self.lines)
        self.assertIn("REVIEW ONLY", text)
        self.assertIn("G92 X300.000 Y150.000", text)
        for line in ("Pose 1/17: level", "Pose 6/17: roll +15",
                     "Pose 16/17: roll -10, pitch -8", "Pose 17/17: level"):
            self.assertIn(line, text)
        probes = [m for m in self.moves if 'contact expected' in m]
        poses = len(DEFAULT_POSE_ANGLES)
        samples = self.printer.probe.get_probe_params()['samples']
        self.assertEqual(len(probes), poses * SPOTS * samples)

    def test_moves_match_a_real_run(self):
        # The same plan really run visits the same X/Y points in the same
        # order; only contact heights differ.
        printer, _gcmd = run_command(self.config, {'FIT': 0})
        exported, xy = [], {'X': 300.0, 'Y': 150.0}
        for line in self.moves:
            words = {w[0]: float(w[1:]) for w in
                     line.split(';')[0].split()[1:] if w[0] in 'XY'}
            if words:
                xy.update(words)
                exported.append((xy['X'], xy['Y']))
        real = [(round(to[0], 3), round(to[1], 3))
                for _f, to, _gap in printer.toolhead.xy_moves]
        self.assertEqual(exported, real)

    def test_moves_are_well_formed(self):
        for line in self.moves:
            with self.subTest(line=line):
                self.assertRegex(
                    line, r'^G1( [XYZAB]-?\d+\.\d{3})+ F\d+( ;.*)?$')


class OutputDirectoryTest(CommandTestCase):
    def test_missing_output_directory_is_created(self):
        nested = os.path.join(self.output_dir, 'not', 'yet', 'there')
        run_command(dict(self.config, output_dir=nested))
        self.assertTrue(any(name.endswith('-result.json')
                            for name in os.listdir(nested)))


class RailLimitTest(CommandTestCase):
    """Tilts that bring a lift close to its rail limit: every move, and
    every probing move's target, stays inside the rails."""

    def run_at(self, lift_min):
        printer = FakePrinter(lift_min=lift_min)
        config = dict(self.config,
                      pose_angles="0,0, 10,0, -10,10, -10,0, 0,0")
        run_command(config, {'FIT': 0, 'FORCE': 1}, printer)
        return printer

    def test_probe_aimed_at_a_rail_limit_stays_inside_it(self):
        # On the printer: A aimed at exactly -90 came out a hair below it
        # after rounding, and Klipper refused the probing move.
        printer = self.run_at(-50.0)
        targets = printer.objects['homing'].targets
        lowest = min(min(t[2:5]) for t in targets)
        self.assertGreaterEqual(lowest, -50.0)
        self.assertLess(lowest, -49.9)      # the depth was clamped there

    def test_tilt_change_stays_inside_the_rails_of_both_tilts(self):
        # Leaving roll +10 the bed first moves at that tilt, where B sits
        # ~55 mm below Z.
        printer = self.run_at(-40.0)
        self.assertEqual(printer.toolhead.clearance_violations, [])


class ReachabilityTest(CommandTestCase):
    def test_tilts_beyond_the_rails_are_refused_safely(self):
        printer = FakePrinter(lift_min=-3.0)
        with self.assertRaisesRegex(CommandError, "reachable probe points"):
            run_command(self.config, printer=printer)
        self.assertEqual(printer.toolhead.clearance_violations, [])


class RotaryFlavourTest(CommandTestCase):
    """cartesianxy3zr: the same gantry and lifts, plus a rotary axis after
    them in the roster.

    Two things to hold.  The indices command.py uses for X/Y/Z/A/B must
    still be the right ones with a sixth axis present, and because the bed
    model is a function of the three lifts alone, the orientation of the
    plate has to be known: homed, at its reference zero, and recorded.
    """

    ROTARY = 'xyzabr'
    POSES = 3

    @classmethod
    def setUpClass(cls):
        super().setUpClass()
        cls.printer, cls.gcmd = run_command(
            cls.config, {'MAX_POSES': cls.POSES},
            FakePrinter(roster=cls.ROTARY))
        with open(cls.output('.json')) as fh:
            cls.log = json.load(fh)

    @property
    def rotary(self):
        return self.printer.toolhead.roster.index('r')

    def test_probing_runs_with_a_sixth_axis_in_the_roster(self):
        self.assertEqual(self.printer.toolhead.clearance_violations, [])
        self.assertGreater(len(self.log['touches']), 0)

    def test_the_lifts_moved_and_the_rotary_axis_did_not(self):
        # A five-element move list must leave the sixth axis alone rather
        # than shortening the toolhead position.
        position = self.printer.toolhead.position
        self.assertEqual(len(position), len(self.ROTARY) + 1)
        self.assertEqual(position[self.rotary], 0.0)
        self.assertNotEqual(position[2:5], list(ENDSTOPS))

    def test_the_orientation_is_recorded_with_the_touches(self):
        self.assertEqual(self.log['meta']['other_axes'], {'R': 0.0})

    def test_an_unreferenced_rotary_axis_is_refused_by_name(self):
        # R has no endstop on this machine: G28 never homes it and
        # SET_KINEMATIC_POSITION declares its zero.  Either way the
        # orientation has to be known before the plate is probed.
        printer = FakePrinter(roster=self.ROTARY)
        printer.toolhead.homed_axes = 'xyzab'
        with self.assertRaisesRegex(CommandError, "Must reference R"):
            run_command(self.config, {'MAX_POSES': self.POSES}, printer)
        self.assertEqual(printer.toolhead.moves, 0)

    def test_a_rotated_bed_is_refused_before_any_motion(self):
        printer = FakePrinter(roster=self.ROTARY)
        printer.toolhead.position[printer.toolhead.roster.index('r')] = 45.0
        with self.assertRaisesRegex(CommandError,
                                    "not at its reference orientation"):
            run_command(self.config, {'MAX_POSES': self.POSES}, printer)
        self.assertEqual(printer.toolhead.moves, 0)

    def test_a_rotated_bed_can_be_forced(self):
        printer = FakePrinter(roster=self.ROTARY)
        printer.toolhead.position[printer.toolhead.roster.index('r')] = 45.0
        _printer, gcmd = run_command(
            self.config, {'MAX_POSES': self.POSES, 'FORCE': 1}, printer)
        self.assertIn("not at its reference orientation", gcmd.text)
        self.assertGreater(printer.toolhead.moves, 0)


class BaselineHomingTest(CommandTestCase):
    """The homing check covers every kinematic axis, not a fixed list."""

    def test_an_unhomed_lift_is_refused_by_name(self):
        printer = FakePrinter()
        printer.toolhead.homed_axes = 'xyz'
        with self.assertRaisesRegex(CommandError, "Must reference AB"):
            run_command(self.config, {'MAX_POSES': 2}, printer)
        self.assertEqual(printer.toolhead.moves, 0)


if __name__ == '__main__':
    unittest.main()
