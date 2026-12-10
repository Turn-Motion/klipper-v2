# X/Y endstop checks: does the machine still know where it is?
#
# HOME_CHECK AXIS=X|Y [SAMPLES=1] [SPEED=]
#   Creeps onto the active carriage's endstop and reports where the switch
#   triggered in the machine's current coordinates, to the microstep.  It
#   changes nothing: the position is restored and the carriage returns to
#   where it started.  "+0.018" means the switch triggered 0.018 mm beyond
#   position_endstop, i.e. the machine believes its positions are 0.018 mm
#   larger than the switch says.
#     - before and after a print: any difference is lost steps
#     - G28 + HOME_CHECK repeated: the spread is the homing repeatability
#   It runs from the console (not while a file prints: pause first) or from
#   the print file itself, e.g. at a section boundary, after the bed has
#   been lowered (G1 Z350 A350 B350): then each check says how many steps
#   were lost since the G28 or the previous check.
#
# Every result is also given in steps: microsteps and full steps (the
# stepper's step distance times its microsteps; 0.2 mm with
# rotation_distance 40, 200 steps, 16 microsteps).  A stepper that skips
# loses whole full steps (usually 4 at a time); less than a full step is
# switch repeatability.
#
# Re-home shift: every G28 of an X/Y carriage that was already homed reports
# how far its positions had drifted since that carriage's last homing (lost
# steps plus homing repeatability).  It costs no extra motion.  Not done for
# Z/A/B: their coordinated fast homing resets the positions before their
# per-axis homing, so the old positions are gone by then.
#
# REHOME_XY [AXES=XY]
#   Re-homes X/Y in the middle of a print and carries on where it was: the
#   bed goes down to park_bed (Z, A and B, like PAUSE), G28 of the axes (the
#   re-home shift above says how many steps had been lost), X/Y back, then
#   the bed back up to where it was.  Lost X/Y steps are then gone.  Meant
#   for the print file at layer or tool changes, after the retract; it does
#   not extrude or retract itself.
#
# Both results are published as the "home_check:result" event (picked up by
# [print_journal]) and in printer.home_check.
#
# Config:
#   [home_check]
#   distance: 5             # mm from the endstop where the slow touch starts
#   overtravel: 2           # mm past position_endstop the touch may go
#   speed: 2                # mm/s of the touch
#   travel_speed: 50        # mm/s to and from the start
#   safe_bed_position: 300  # Z, A and B must all be at least this (bed low);
#                           # the nozzle passes over joint A at the X endstop
#   report_threshold: 0.05  # mm; re-home shifts above this go to the console
#   park_bed: 350           # REHOME_XY: Z, A and B go to at least this
#   bed_speed: 20           # mm/s of the REHOME_XY bed moves
#
# This file may be distributed under the terms of the GNU GPLv3 license.
import logging
import axis_roster
from . import homing

CHECK_AXES = 'XY'


def _rail_stepper(rail):
    return rail.get_steppers()[0]


class HomeCheck:
    def __init__(self, config):
        self.printer = config.get_printer()
        self.distance = config.getfloat('distance', 5., above=0.)
        self.overtravel = config.getfloat('overtravel', 2., above=0.)
        self.speed = config.getfloat('speed', 2., above=0.)
        self.travel_speed = config.getfloat('travel_speed', 50., above=0.)
        self.safe_bed_position = config.getfloat('safe_bed_position', 300.)
        self.report_threshold = config.getfloat('report_threshold', 0.05,
                                                minval=0.)
        self.park_bed = config.getfloat('park_bed', 350.)
        self.bed_speed = config.getfloat('bed_speed', 20., above=0.)
        self.rails = [s.strip() for s in config.get(
            'rails', 'stepper_x, stepper_y, dual_carriage').split(',')
            if s.strip()]
        self.microsteps = {}     # stepper name -> microsteps per full step
        for name in self.rails:
            if config.has_section(name):
                ms = config.getsection(name).getint('microsteps', None,
                                                    note_valid=False)
                if ms:
                    self.microsteps[name] = ms
        self.last = {}
        self.homed = set()       # stepper names homed since the motors went on
        self.pre_home = {}       # stepper name -> (mcu_ref, coord_ref)
        self.printer.register_event_handler("homing:home_rails_begin",
                                            self._handle_home_rails_begin)
        self.printer.register_event_handler("homing:home_rails_end",
                                            self._handle_home_rails_end)
        self.printer.register_event_handler("stepper_enable:motor_off",
                                            self._handle_motor_off)
        gcode = self.printer.lookup_object('gcode')
        gcode.register_command('HOME_CHECK', self.cmd_HOME_CHECK,
                               desc=self.cmd_HOME_CHECK_help)
        gcode.register_command('REHOME_XY', self.cmd_REHOME_XY,
                               desc=self.cmd_REHOME_XY_help)

    def get_status(self, eventtime):
        return {'last': dict(self.last)}

    def _publish(self, result):
        self.last[result['axis']] = result
        self.printer.send_event("home_check:result", result)

    def _steps(self, stepper, mm):
        """mm in microsteps and (when known) full steps."""
        step = stepper.get_step_dist()
        out = {'microsteps': round(mm / step, 1)}
        ms = self.microsteps.get(stepper.get_name())
        if ms:
            out['full_step_mm'] = round(step * ms, 6)
            out['full_steps'] = round(mm / (step * ms), 2)
        return out

    @staticmethod
    def _steps_text(steps):
        if 'full_steps' not in steps:
            return "%+.0f microsteps" % steps['microsteps']
        full = steps['full_steps']
        text = "%+.2f full steps (%+.0f microsteps)" % (
            full, steps['microsteps'])
        if abs(full) >= 0.75:
            return text + ": more than the switch repeats, likely lost steps"
        return text + ": under a full step, switch repeatability"

    # ---------------------------------------------------- re-home shift
    def _handle_motor_off(self, *args):
        # upstream sends no argument (the v3 fork sent print_time)
        self.homed.clear()
        self.pre_home.clear()

    def _handle_home_rails_begin(self, homing_state, rails):
        for rail in rails:
            stepper = _rail_stepper(rail)
            name = stepper.get_name()
            # Homing moves the positions to a forced fiction; until it ends
            # this rail is not homed, whatever happens.
            was_homed = name in self.homed
            self.homed.discard(name)
            self.pre_home.pop(name, None)
            if was_homed and name in self.rails:
                mcu_ref = stepper.get_mcu_position()
                self.pre_home[name] = (
                    mcu_ref, stepper.mcu_to_commanded_position(mcu_ref))

    def _handle_home_rails_end(self, homing_state, rails):
        for rail in rails:
            stepper = _rail_stepper(rail)
            name = stepper.get_name()
            self.homed.add(name)
            ref = self.pre_home.pop(name, None)
            if ref is None:
                continue
            try:
                trig = homing_state.get_trigger_position(name)
            except KeyError:
                continue
            mcu_ref, coord_ref = ref
            old = coord_ref + (trig - mcu_ref) * stepper.get_step_dist()
            new = stepper.mcu_to_commanded_position(trig)
            shift = old - new
            axis = self._axis_of(rail)
            steps = self._steps(stepper, shift)
            result = {'kind': 'rehome', 'axis': axis, 'stepper': name,
                      'shift': round(shift, 4),
                      'position_endstop': rail.get_homing_info()
                      .position_endstop}
            result.update(steps)
            logging.info("home_check: %s (%s) re-home shift %+.4f mm = %s",
                         axis, name, shift, self._steps_text(steps))
            if abs(shift) > self.report_threshold:
                self.printer.lookup_object('gcode').respond_info(
                    "HOME_CHECK: %s (%s) positions were off by %+.3f mm since"
                    " its last homing = %s"
                    % (axis, name, shift, self._steps_text(steps)))
            self._publish(result)

    def _axis_of(self, rail):
        kin = self.printer.lookup_object('toolhead').get_kinematics()
        for axis, name in enumerate(CHECK_AXES):
            if rail in kin.rails[axis:axis + 1]:
                return name
        dc = getattr(kin, 'dc_module', None)
        if dc is not None and dc.get_axes():
            return axis_roster.get_axis_names(
                self.printer)[dc.get_axes()[0]].upper()
        return _rail_stepper(rail).get_name()

    # ---------------------------------------------------- HOME_CHECK
    def _active_rail(self, kin, axis):
        dc = getattr(kin, 'dc_module', None)
        if dc is not None and axis in dc.get_axes():
            rail = dc.get_primary_rail(axis)
            if rail is not None:
                return rail
        return kin.rails[axis]

    def _bed(self):
        """[(index, letter)] of the axes that carry the bed (Z, A, B)."""
        names = axis_roster.get_axis_names(self.printer)
        return [(i, names[i].upper())
                for i in axis_roster.get_bed_axes(self.printer)]

    def _probing_move(self, endstops, target, speed):
        hmove = homing.HomingMove(self.printer, endstops)
        pos = hmove.homing_move(target, speed, probe_pos=True)
        if hmove.check_no_movement() is not None:
            raise self.printer.command_error(
                "the switch was already pressed when the touch started")
        return pos

    def _touch(self, toolhead, endstops, axis, approach, endstop_pos, sign,
               speed):
        """One slow touch from 'approach'; returns the trigger coordinate.

        The rail ends at position_endstop, so to let the touch run past it the
        toolhead is told it is 'overtravel' further from the switch than it
        is, and the trigger coordinate is shifted back.  The true position is
        restored whatever happens."""
        shift = sign * self.overtravel
        pos = toolhead.get_position()
        pos[axis] = approach - shift
        toolhead.set_position(pos)
        try:
            target = list(pos)
            target[axis] = endstop_pos
            try:
                trig = self._probing_move(endstops, target, speed)
            except self.printer.command_error as e:
                raise self.printer.command_error(
                    "HOME_CHECK %s: %s - the switch is not within %.1f mm"
                    " before or %.1f mm past position_endstop %.3f"
                    % ("XY"[axis], e, self.distance, self.overtravel,
                       endstop_pos))
            return trig[axis] + shift
        finally:
            cur = toolhead.get_position()
            cur[axis] += shift
            toolhead.set_position(cur)

    cmd_HOME_CHECK_help = ("Measure where the X/Y endstop triggers in the"
                           " current coordinates (lost steps, homing"
                           " repeatability)")

    def cmd_HOME_CHECK(self, gcmd):
        axis_name = gcmd.get('AXIS').upper()
        if axis_name not in CHECK_AXES:
            raise gcmd.error("HOME_CHECK: AXIS must be X or Y")
        axis = CHECK_AXES.index(axis_name)
        samples = gcmd.get_int('SAMPLES', 1, minval=1, maxval=50)
        speed = gcmd.get_float('SPEED', self.speed, above=0.)
        sd = self.printer.lookup_object('virtual_sdcard', None)
        if (sd is not None and sd.is_active()
                and not getattr(sd, 'is_cmd_from_sd', lambda: False)()):
            raise gcmd.error("HOME_CHECK: not from the console while a file"
                             " prints (pause first, or put it in the file)")
        toolhead = self.printer.lookup_object('toolhead')
        now = self.printer.get_reactor().monotonic()
        if axis_name.lower() not in toolhead.get_status(now)['homed_axes']:
            raise gcmd.error("HOME_CHECK: home %s first" % axis_name)
        start = toolhead.get_position()
        bed = self._bed()
        low = ["%s=%.1f" % (n, start[i]) for i, n in bed
               if start[i] < self.safe_bed_position]
        if low:
            raise gcmd.error(
                "HOME_CHECK: lower the bed first (%s; %s must be at least"
                " %.0f), e.g. G1 %s"
                % (", ".join(low), ", ".join(n for _, n in bed),
                   self.safe_bed_position,
                   " ".join("%s%.0f" % (n, self.safe_bed_position)
                            for _, n in bed)))
        kin = toolhead.get_kinematics()
        rail = self._active_rail(kin, axis)
        hi = rail.get_homing_info()
        endstop_pos = hi.position_endstop
        sign = 1. if hi.positive_dir else -1.
        approach = endstop_pos - sign * self.distance
        stepper_obj = _rail_stepper(rail)
        stepper = stepper_obj.get_name()
        diffs = []
        for i in range(samples):
            coord = [None] * len(start)
            coord[axis] = approach
            toolhead.manual_move(coord, self.travel_speed)
            trig = self._touch(toolhead, rail.get_endstops(), axis, approach,
                               endstop_pos, sign, speed)
            diffs.append(trig - endstop_pos)
            gcmd.respond_info(
                "HOME_CHECK %s (%s) %d/%d: switch at %s=%.4f, %+.4f mm from"
                " position_endstop %.3f"
                % (axis_name, stepper, i + 1, samples, axis_name, trig,
                   diffs[-1], endstop_pos))
        coord = [None] * len(start)
        coord[axis] = approach
        toolhead.manual_move(coord, self.travel_speed)
        coord[axis] = start[axis]
        toolhead.manual_move(coord, self.travel_speed)
        mean = sum(diffs) / len(diffs)
        spread = max(diffs) - min(diffs)
        steps = self._steps(stepper_obj, mean)
        if samples > 1:
            gcmd.respond_info("HOME_CHECK %s: mean %+.4f mm, range %.4f mm"
                              " over %d touches"
                              % (axis_name, mean, spread, samples))
        gcmd.respond_info("HOME_CHECK %s (%s): %+.4f mm since its homing = %s"
                          % (axis_name, stepper, mean,
                             self._steps_text(steps)))
        result = {'kind': 'check', 'axis': axis_name, 'stepper': stepper,
                  'samples': [round(d, 4) for d in diffs],
                  'mean': round(mean, 4), 'range': round(spread, 4),
                  'position_endstop': endstop_pos, 'speed': speed}
        result.update(steps)
        self._publish(result)


    # ---------------------------------------------------- REHOME_XY
    cmd_REHOME_XY_help = ("Re-home X/Y mid-print with the bed lowered, then"
                          " return to the same position")

    def cmd_REHOME_XY(self, gcmd):
        axes = gcmd.get('AXES', 'XY').upper()
        if not axes or any(a not in CHECK_AXES for a in axes):
            raise gcmd.error("REHOME_XY: AXES must be X, Y or XY")
        toolhead = self.printer.lookup_object('toolhead')
        now = self.printer.get_reactor().monotonic()
        homed = toolhead.get_status(now)['homed_axes']
        bed = self._bed()
        missing = [a for a in 'xy' + ''.join(n.lower() for _, n in bed)
                   if a not in homed]
        if missing:
            raise gcmd.error("REHOME_XY: %s not homed - use G28"
                             % ''.join(missing).upper())
        start = toolhead.get_position()
        n = len(start)
        # Bed down: every bed screw to at least park_bed (as PAUSE does).
        park = [None] * n
        for i, _ in bed:
            park[i] = max(start[i], self.park_bed)
        toolhead.manual_move(park, self.bed_speed)
        # G28 X homes both carriages and always ends with carriage 0
        # active (idex_modes), even when T1 was printing: put the active
        # carriage back, or T1 would carry on with T0's carriage.
        #
        # [tool_changer] also re-asserts its tool's carriage, on
        # homing:home_axes_end, and on a machine that has one this
        # save/restore is redundant.  It stays for the two cases that
        # event does not cover: a machine with dual carriages and no
        # [tool_changer] at all, and a home that FAILED - home_axes()
        # raises before it sends the event, so nothing else would put
        # the carriage back.
        gcode = self.printer.lookup_object('gcode')
        dual = (getattr(toolhead.get_kinematics(), 'dc_module', None)
                is not None and 'X' in axes)
        if dual:
            gcode.run_script_from_command(
                "SAVE_DUAL_CARRIAGE_STATE NAME=rehome_xy")
        # Home through PrinterHoming rather than by sending G28.  A
        # machine with [homing_override] replaces the G28 COMMAND, and
        # that override is all-or-nothing: naming one axis still runs
        # the whole override script.  On TurnRot that script disables
        # the rotary stepper, homes EVERY axis with a bare G28, prompts
        # the operator to mount the rotary guides and then PAUSEs the
        # print file.  None of that is what a mid-print re-home of X and
        # Y asked for.  home_axes() is the body of G28 with no command
        # dispatch in front of it.
        phoming = self.printer.lookup_object('homing')
        indices = [axis_roster.get_axis_index(self.printer, a.lower())
                   for a in axes]
        if any(i is None for i in indices):
            raise gcmd.error("REHOME_XY: this machine has no %s axis"
                             % (axes,))
        try:
            phoming.home_axes(indices)
        finally:
            # G28 X leaves carriage 0 active whether it succeeded or
            # not, so the restore belongs here rather than after the
            # homing: a failed re-home that returned early would hand a
            # T1 print back to T0's carriage.
            if dual:
                gcode.run_script_from_command(
                    "RESTORE_DUAL_CARRIAGE_STATE NAME=rehome_xy MOVE=0")
        # Back: X/Y first with the bed down, then the bed up (z_tilt order).
        back = [None] * n
        back[0], back[1] = start[0], start[1]
        toolhead.manual_move(back, self.travel_speed)
        back = [None] * n
        for i, _ in bed:
            back[i] = start[i]
        toolhead.manual_move(back, self.bed_speed)
        gcode_move = self.printer.lookup_object('gcode_move', None)
        if gcode_move is not None:
            gcode_move.reset_last_position()
        gcmd.respond_info("REHOME_XY: %s re-homed, back at X%.3f Y%.3f"
                          % (axes, start[0], start[1]))


def load_config(config):
    return HomeCheck(config)
