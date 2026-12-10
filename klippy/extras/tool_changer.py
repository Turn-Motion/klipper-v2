# The tool roster, and tool changes, for a machine with several tools
#
# A tool is a nozzle: a carriage it rides on, an extruder that feeds it,
# and the offset between its nozzle tip and the reference tool's.  This
# module owns that roster so that nothing else has to special-case "the
# second extruder" or "carriage 1".
#
# What it is for, and why it is not a set of g-code macros:
#
#   * Offsets are stored ABSOLUTE, against one reference tool, and
#     APPLIED as the difference between the outgoing and the incoming
#     tool.  A macro table of relative pairwise adjustments needs
#     N*(N-1) entries for N tools and silently drifts when one of them
#     is wrong; a column of absolute numbers needs N and cannot.
#     Applying the difference through SET_GCODE_OFFSET's *_ADJUST form
#     also leaves babystepping, z_tilt's corrections and any other
#     offset already in effect untouched - an absolute SET_GCODE_OFFSET
#     Z=<n> would wipe all of them.
#
#   * Carriages are addressed BY NAME.  SET_DUAL_CARRIAGE's numeric
#     CARRIAGE=0|1 form only works when the machine has exactly two
#     carriages, so a macro written that way breaks on the day a third
#     tool is added.  The name form has no such limit.
#
#   * The active tool is STATE HELD HERE, not inferred from whichever
#     extruder happens to be selected.  The two can disagree - a bare
#     ACTIVATE_EXTRUDER, or a G28, moves one without the other - and
#     the offset arithmetic has to follow the tool, not the extruder.
#     A mismatch is reported, never silently corrected.
#
#   * The carriage is re-asserted after G28.  Homing activates the
#     homing carriage and leaves it active, so a bare G28 mid-print
#     used to hand the print to the wrong nozzle.
#
# Configuration:
#
#   [tool_changer]
#   reference: T0           # the tool the offsets are measured from
#   clearance: 2.0          # bed drops this far before a carriage moves
#   clearance_speed: 16.7
#   park_speed: 33.3
#
#   [tool T0]
#   carriage: x             # rail name, as SET_DUAL_CARRIAGE takes it
#   extruder: extruder
#   park: -33.05            # where this carriage waits while idle
#   offset: 0, 0, 0, 0, 0   # per kinematic axis; missing ones are zero
#   retract_length: 2
#   retract_speed: 20
#   unretract_extra_length: 0
#   unretract_speed: 10
#
# Copyright (C) 2026  Turn Motion
#
# This file may be distributed under the terms of the GNU GPLv3 license.
import logging

import axis_roster

TOOL_PREFIX = 'tool '

RETRACT_PARAMS = [
    ('retract_length', 'RETRACT_LENGTH'),
    ('retract_speed', 'RETRACT_SPEED'),
    ('unretract_extra_length', 'UNRETRACT_EXTRA_LENGTH'),
    ('unretract_speed', 'UNRETRACT_SPEED'),
]


class Tool:
    def __init__(self, config):
        self.printer = config.get_printer()
        self.full_name = config.get_name()
        self.name = self.full_name[len(TOOL_PREFIX):].strip()
        if not self.name:
            raise config.error("Section '%s' has no tool name"
                               % (self.full_name,))
        # A tool on its own gantry has a carriage on more than one
        # axis - its own X and its own Y - so both options are lists,
        # in the same order.  A single value is a list of one.
        self.carriage_names = config.getlist('carriage', None)
        self.extruder_name = config.get('extruder')
        self.parks = config.getfloatlist('park', None)
        if self.carriage_names and not self.parks:
            raise config.error(
                "[%s] rides on carriage %s, so it needs a 'park' position:"
                " where that carriage waits while another tool is printing."
                % (self.full_name, ', '.join(self.carriage_names)))
        if self.carriage_names and \
                len(self.parks) != len(self.carriage_names):
            raise config.error(
                "[%s] names %d carriages (%s) but %d park position(s)."
                " Each carriage needs its own park, in the same order."
                % (self.full_name, len(self.carriage_names),
                   ', '.join(self.carriage_names), len(self.parks)))
        # Offsets are stored absolute, against the reference tool.  The
        # length is checked against the axis count at connect time,
        # because the kinematics do not exist yet.  An offset may stop
        # short after the last bed axis, but not before it; see
        # get_offset and the checks at connect.
        self.offset = config.getfloatlist('offset', None)
        self.retraction = []
        for option, param in RETRACT_PARAMS:
            value = config.getfloat(option, None)
            if value is not None:
                self.retraction.append((param, value))
        # Filled in at connect time, one entry per carriage
        self.dc_rails = []
        self.axes = []

    def carriages(self):
        # (carriage name, park position, wrapper, axis) per carriage
        return list(zip(self.carriage_names or [], self.parks or [],
                        self.dc_rails, self.axes))

    def describe_carriages(self):
        return ', '.join(self.carriage_names or []) or 'none'

    def is_asserted(self):
        # Every carriage this tool rides on is the active one on its axis
        return all([dc.is_active() for dc in self.dc_rails])

    def get_offset(self, axis_count):
        # Missing trailing axes are zero.  A tool's nozzle sits at an
        # offset in the axes that carry it; an axis added to the roster
        # later - a rotary table, say - is not somewhere the nozzle
        # "is", so adding one must not invalidate every tool section.
        # Connect-time validation has already refused anything short of
        # the last bed axis, so this only ever pads appended axes.
        offset = list(self.offset or [])
        offset += [0.] * (axis_count - len(offset))
        return offset


class ToolChanger:
    def __init__(self, config):
        self.printer = config.get_printer()
        self.tools = {}
        self.order = []
        for section in config.get_prefix_sections(TOOL_PREFIX):
            tool = Tool(section)
            if tool.name in self.tools:
                raise config.error("Tool '%s' is configured twice"
                                   % (tool.name,))
            self.tools[tool.name] = tool
            self.order.append(tool.name)
        if not self.order:
            raise config.error(
                "[tool_changer] needs at least one [%s<name>] section"
                % (TOOL_PREFIX,))
        self.reference_name = config.get('reference', self.order[0])
        self.clearance = config.getfloat('clearance', 2., minval=0.)
        self.clearance_speed = config.getfloat('clearance_speed', 16.7,
                                               above=0.)
        self.park_speed = config.getfloat('park_speed', 33.3, above=0.)
        self.applied_tool = None
        self.axis_count = None
        self.dc_module = None
        self._enable_lines = set()
        self._padded = []
        self.printer.register_event_handler("klippy:connect",
                                            self._handle_connect)
        self.printer.register_event_handler("klippy:ready",
                                            self._handle_ready)
        self.printer.register_event_handler("homing:home_axes_end",
                                            self._handle_home_axes_end)
        self.gcode = self.printer.lookup_object('gcode')
        self.gcode.register_command('TOOL_CHANGE', self.cmd_TOOL_CHANGE,
                                    desc=self.cmd_TOOL_CHANGE_help)
        self.gcode.register_command('TOOL_LIST', self.cmd_TOOL_LIST,
                                    desc=self.cmd_TOOL_LIST_help)

    # Roster access.  Everything this module needs to know about the
    # machine's axes goes through here, so that a port to a fork with a
    # different roster only has to replace these few methods.
    def _axis_names(self):
        return axis_roster.get_axis_names(self.printer)

    def _bed_axes(self):
        return axis_roster.get_bed_axes(self.printer)

    def _kin_status(self):
        kin = axis_roster.get_kinematics(self.printer)
        curtime = self.printer.get_reactor().monotonic()
        return kin.get_status(curtime)

    def _homed_axes(self):
        return self._kin_status()['homed_axes']

    # Config-time validation.  The kinematics, the extruders and the
    # dual carriages are all built after the config sections are read,
    # so everything that needs them is checked here instead.
    def _handle_connect(self):
        config_error = self.printer.config_error
        if self.reference_name not in self.tools:
            raise config_error(
                "[tool_changer] reference: %s is not a configured tool."
                " Configured tools: %s"
                % (self.reference_name, ', '.join(self.order)))
        axis_names = self._axis_names()
        self.axis_count = len(axis_names)
        bed_axes = self._bed_axes()
        # An offset has to carry a value for every axis up to and
        # including the last bed axis; only axes appended after those
        # may be left off.  With no bed axes at all there is nothing to
        # append after, so the full roster is required.
        required = max(bed_axes) + 1 if bed_axes else self.axis_count
        kin = axis_roster.get_kinematics(self.printer)
        self.dc_module = getattr(kin, 'dc_module', None)
        stepper_enable = self.printer.lookup_object('stepper_enable')
        self._enable_lines = set(stepper_enable.enable_lines.keys())
        seen_carriages = {}
        seen_extruders = {}
        seen_rosters = {}
        for name in self.order:
            tool = self.tools[name]
            if self.printer.lookup_object(tool.extruder_name, None) is None:
                raise config_error(
                    "[%s] names extruder '%s', which is not configured"
                    % (tool.full_name, tool.extruder_name))
            other = seen_extruders.get(tool.extruder_name)
            if other is not None:
                raise config_error(
                    "[%s] and [%s] both name extruder '%s'.  Each tool"
                    " needs its own." % (other, tool.full_name,
                                         tool.extruder_name))
            seen_extruders[tool.extruder_name] = tool.full_name
            # Two tools with the same carriages on the same axes are
            # indistinguishable: selecting either would do the same
            # thing, and the one the module thinks is loaded would be a
            # coin toss.
            fingerprint = frozenset(tool.carriage_names or [])
            if fingerprint:
                other = seen_rosters.get(fingerprint)
                if other is not None:
                    raise config_error(
                        "[%s] and [%s] ride on exactly the same carriages"
                        " (%s), so nothing tells them apart."
                        % (other, tool.full_name, tool.describe_carriages()))
                seen_rosters[fingerprint] = tool.full_name
            if tool.offset is not None \
                    and len(tool.offset) > self.axis_count:
                raise config_error(
                    "[%s] offset: has %d entries, but this machine has only"
                    " %d kinematic axes (%s)."
                    % (tool.full_name, len(tool.offset), self.axis_count,
                       axis_names.upper()))
            if tool.offset is not None and len(tool.offset) < required:
                # A bed axis left off would read as zero, and zeros pass
                # the equal-bed rule below, so the tool would print at
                # the wrong height on every layer with nothing but a
                # note to say so.  Refuse it instead.
                raise config_error(
                    "[%s] offset: has %d entries, so %s %s no value.  An"
                    " offset may stop short only after the last bed axis"
                    " (%s); a bed offset left off would read as zero and"
                    " print at the wrong height."
                    % (tool.full_name, len(tool.offset),
                       ' '.join([axis_names[a].upper() for a
                                 in range(len(tool.offset), required)]),
                       'has' if len(tool.offset) == required - 1
                       else 'have', axis_names[:required].upper()))
            if tool.offset is not None \
                    and len(tool.offset) < self.axis_count:
                # Legal past the bed axes - an appended rotary table is
                # not somewhere the nozzle "is" - but a value left off
                # by accident looks the same, so name it rather than let
                # it pass silently.
                self._padded.append(
                    "%s: %d of %d given, %s taken as zero"
                    % (tool.name, len(tool.offset), self.axis_count,
                       ' '.join([axis_names[a].upper() for a
                                 in range(len(tool.offset),
                                          self.axis_count)])))
            offset = tool.get_offset(self.axis_count)
            # Every bed motor has to be offset by the same amount.  The
            # bed's tilt lives entirely in the differences between its
            # motors, so unequal entries here would tilt the bed on a
            # tool change instead of lifting it, and would wreck every
            # non-planar pose.
            bed_offsets = set([round(offset[axis], 6) for axis in bed_axes])
            if len(bed_offsets) > 1:
                raise config_error(
                    "[%s] offset: gives the bed axes (%s) different values"
                    " (%s).  They must be equal: the difference between the"
                    " bed motors is the bed's tilt, so unequal offsets tilt"
                    " the bed rather than lifting it."
                    % (tool.full_name,
                       ' '.join([axis_names[a].upper() for a in bed_axes]),
                       ', '.join(['%.4f' % (offset[a],) for a in bed_axes])))
            if tool.retraction and \
                    self.printer.lookup_object('firmware_retraction',
                                               None) is None:
                raise config_error(
                    "[%s] sets retraction, which needs a"
                    " [firmware_retraction] section" % (tool.full_name,))
            if not tool.carriage_names:
                continue
            if self.dc_module is None:
                raise config_error(
                    "[%s] names carriage %s, but this machine has no"
                    " [dual_carriage]"
                    % (tool.full_name, tool.describe_carriages()))
            tool.dc_rails, tool.axes = [], []
            for cname, park in zip(tool.carriage_names, tool.parks):
                dc_rail = self.dc_module.dc_rails.get(cname)
                if dc_rail is None:
                    raise config_error(
                        "[%s] names carriage '%s', which does not exist."
                        " Configured carriages: %s"
                        % (tool.full_name, cname,
                           ', '.join(self.dc_module.dc_rails.keys())))
                # Two tools MAY share a carriage: two nozzles on one
                # gantry share that gantry's Y.  What they must agree on
                # is where it parks, or selecting a third tool would
                # move the same carriage to two different places.
                other, other_park = seen_carriages.get(cname, (None, None))
                if other is not None and round(other_park - park, 6) != 0.:
                    raise config_error(
                        "[%s] and [%s] share carriage '%s' but park it at"
                        " %.3f and %.3f.  A shared carriage has one park"
                        " position." % (other, tool.full_name, cname,
                                        other_park, park))
                seen_carriages[cname] = (tool.full_name, park)
                if dc_rail.axis in tool.axes:
                    # Two carriages on one axis cannot both carry one
                    # nozzle, and selecting the tool would activate one
                    # and then immediately replace it with the other.
                    raise config_error(
                        "[%s] names two carriages on the %s axis (%s)."
                        " A tool has at most one carriage per axis."
                        % (tool.full_name,
                           axis_names[dc_rail.axis].upper(),
                           tool.describe_carriages()))
                tool.dc_rails.append(dc_rail)
                tool.axes.append(dc_rail.axis)
                rail = dc_rail.rail
                if not (rail.position_min <= park <= rail.position_max):
                    raise config_error(
                        "[%s] park: %.3f is outside carriage '%s' travel"
                        " (%.3f to %.3f)"
                        % (tool.full_name, park, cname,
                           rail.position_min, rail.position_max))

    def _handle_ready(self):
        # Work out which tool the machine booted into, rather than
        # assuming it.  Klipper starts with the first carriage of each
        # axis active and the first extruder selected; that is normally
        # the reference tool, but a config can say otherwise.
        toolhead = self.printer.lookup_object('toolhead')
        extruder_name = toolhead.get_extruder().get_name()
        booted = [t for t in [self.tools[n] for n in self.order]
                  if t.extruder_name == extruder_name
                  and t.is_asserted()]
        if len(booted) == 1:
            self.applied_tool = booted[0]
        else:
            self.applied_tool = self.tools[self.reference_name]
            self.gcode.respond_info(
                "tool_changer: cannot tell which tool is loaded from the"
                " startup state, assuming the reference tool %s.  Run"
                " TOOL_CHANGE to be sure." % (self.applied_tool.name,))
        for line in self._padded:
            self.gcode.respond_info("tool_changer: offset padded - " + line)
            logging.info("tool_changer: offset padded - %s", line)

    def _handle_home_axes_end(self, homing_state):
        # Re-assert the active tool's carriage after every home.  Homing
        # leaves the carriage it homed last active, so without this a
        # bare G28 mid-print hands the rest of the file to the wrong
        # nozzle.  This listens to homing rather than wrapping the G28
        # command: REHOME_XY and anything else that homes through
        # PrinterHoming.home_axes() never reaches the command, and a
        # machine with [homing_override] replaces the command outright.
        tool = self.applied_tool
        if tool is None or not tool.dc_rails:
            return
        if tool.is_asserted():
            return
        self.gcode.respond_info(
            "tool_changer: homing left another carriage active; restoring"
            " %s" % (tool.name,))
        logging.info("tool_changer: restored %s carriage %s after homing",
                     tool.name, tool.describe_carriages())
        self._activate_carriage(tool)

    # Actions.  Everything that changes machine state goes through the
    # documented g-code interface, so that a tool change reads the same
    # in the console and in the journal as one typed by hand.
    def _activate_carriage(self, tool):
        # Every carriage the tool rides on, on every axis it covers.
        for cname in tool.carriage_names or []:
            self.gcode.run_script_from_command(
                "SET_DUAL_CARRIAGE CARRIAGE=%s" % (cname,))

    def _lift_bed(self):
        # Take the bed away from the nozzles before anything moves
        # sideways.  The bed endstops are at the far end of travel, so
        # "away" is upwards in axis coordinates.  Every bed motor gets
        # the same delta, which lifts the bed without levelling it.
        if self.clearance <= 0.:
            return
        bed_axes = self._bed_axes()
        if not bed_axes:
            return
        axis_names = self._axis_names()
        status = self._kin_status()
        homed = status['homed_axes']
        if not all([axis_names[axis] in homed for axis in bed_axes]):
            return
        toolhead = self.printer.lookup_object('toolhead')
        pos = toolhead.get_position()
        limits = status['axis_maximum']
        if not all([pos[axis] + self.clearance <= limits[axis]
                    for axis in bed_axes]):
            # Already as far down as it goes; carry on without the lift
            # rather than failing the tool change.
            return
        coord = [None] * self.axis_count
        for axis in bed_axes:
            coord[axis] = pos[axis] + self.clearance
        toolhead.manual_move(coord, self.clearance_speed)

    def _park_others(self, target):
        # Move every other carriage that shares an axis with the target
        # out of the way, each to its own park position.  A tool on its
        # own gantry covers more than one axis, so this parks a carriage
        # per axis rather than one per tool.
        if not target.dc_rails:
            return
        axis_names = self._axis_names()
        homed = self._homed_axes()
        toolhead = self.printer.lookup_object('toolhead')
        parked = set()
        for name in self.order:
            tool = self.tools[name]
            if tool is target:
                continue
            for cname, park, dc_rail, axis in tool.carriages():
                if axis not in target.axes:
                    continue
                if cname in (target.carriage_names or []):
                    # The target rides on this carriage too - two
                    # nozzles on one gantry share its Y.  Parking it
                    # would move the tool being selected.
                    continue
                if cname in parked:
                    # Shared with a tool already parked, and the config
                    # made both agree on where.
                    continue
                parked.add(cname)
                if axis_names[axis] not in homed:
                    self.gcode.respond_info(
                        "tool_changer: %s is not homed, so %s was selected"
                        " without parking %s"
                        % (axis_names[axis].upper(), target.name, tool.name))
                    continue
                self.gcode.run_script_from_command(
                    "SET_DUAL_CARRIAGE CARRIAGE=%s" % (cname,))
                coord = [None] * self.axis_count
                coord[axis] = park
                toolhead.manual_move(coord, self.park_speed)

    def _apply_offset(self, target):
        # Absolute offsets, applied as the difference from the tool that
        # is coming off.  The *_ADJUST form is relative, so babysteps,
        # z_tilt's corrections and anything else already in the offset
        # survive the change.
        loaded = self.applied_tool or self.tools[self.reference_name]
        outgoing = loaded.get_offset(self.axis_count)
        incoming = target.get_offset(self.axis_count)
        axis_names = self._axis_names()
        parts = []
        for axis, letter in enumerate(axis_names):
            delta = incoming[axis] - outgoing[axis]
            if round(delta, 6) == 0.:
                continue
            parts.append("%s_ADJUST=%.4f" % (letter.upper(), delta))
        if parts:
            self.gcode.run_script_from_command(
                "SET_GCODE_OFFSET " + ' '.join(parts))

    def _select_extruder(self, target):
        for name in self.order:
            tool = self.tools[name]
            if tool is target:
                continue
            # An extruder driven by [extruder_stepper] alone has no
            # enable line of its own; leave those to Klipper.
            if tool.extruder_name not in self._enable_lines:
                continue
            self.gcode.run_script_from_command(
                "SET_STEPPER_ENABLE STEPPER=%s ENABLE=0"
                % (tool.extruder_name,))
        self.gcode.run_script_from_command(
            "ACTIVATE_EXTRUDER EXTRUDER=%s" % (target.extruder_name,))
        self.gcode.run_script_from_command("G92 E0")
        if target.retraction:
            self.gcode.run_script_from_command(
                "SET_RETRACTION " + ' '.join(
                    ["%s=%.4f" % (param, value)
                     for param, value in target.retraction]))

    cmd_TOOL_CHANGE_help = "Select a tool by name"

    def cmd_TOOL_CHANGE(self, gcmd):
        name = gcmd.get('TOOL')
        target = self.tools.get(name)
        if target is None:
            raise gcmd.error("Unknown TOOL=%s.  Configured tools: %s"
                             % (name, ', '.join(self.order)))
        toolhead = self.printer.lookup_object('toolhead')
        extruder_name = toolhead.get_extruder().get_name()
        if self.applied_tool is not None \
                and extruder_name != self.applied_tool.extruder_name:
            gcmd.respond_info(
                "tool_changer: WARNING - %s is loaded but extruder '%s' is"
                " selected, so something changed the extruder outside"
                " TOOL_CHANGE.  The offsets still follow %s."
                % (self.applied_tool.name, extruder_name,
                   self.applied_tool.name))
        toolhead.wait_moves()
        # The carriage is asserted every time, even when the right tool
        # is already loaded: that is what repairs the state after a G28
        # or a hand-typed SET_DUAL_CARRIAGE.
        self._lift_bed()
        self._park_others(target)
        self._activate_carriage(target)
        gcode_move = self.printer.lookup_object('gcode_move')
        gcode_move.reset_last_position()
        if extruder_name != target.extruder_name:
            self._select_extruder(target)
        # Idempotent: reselecting the loaded tool is a difference of
        # zero, so this cannot drift the offset.
        self._apply_offset(target)
        self.applied_tool = target
        # One line per change in klippy.log, so that a field log says
        # which nozzle printed which part of the file.
        logging.info("tool_changer: %s active carriage=%s extruder=%s"
                     " offset=%s",
                     target.name, target.describe_carriages(),
                     target.extruder_name,
                     ','.join(['%.4f' % (v,)
                               for v in target.get_offset(self.axis_count)]))
        gcmd.respond_info("%s active" % (target.name,))

    cmd_TOOL_LIST_help = "Report the configured tools"

    def cmd_TOOL_LIST(self, gcmd):
        axis_names = self._axis_names().upper()
        active = self.applied_tool.name if self.applied_tool else '?'
        lines = ["tools (offsets in %s, against %s):"
                 % (axis_names, self.reference_name)]
        for name in self.order:
            tool = self.tools[name]
            lines.append(
                " %s %-4s carriage=%-14s extruder=%-10s offset=%s"
                % ('*' if name == active else ' ', name,
                   tool.describe_carriages(), tool.extruder_name,
                   ', '.join(['%.3f' % (v,)
                              for v in tool.get_offset(self.axis_count)])))
        gcmd.respond_info('\n'.join(lines))

    def get_status(self, eventtime):
        return {
            'tools': list(self.order),
            'active': self.applied_tool.name if self.applied_tool else None,
            'reference': self.reference_name,
            'carriage': {n: list(self.tools[n].carriage_names or [])
                         for n in self.order},
            'extruder': {n: self.tools[n].extruder_name for n in self.order},
            'offset': {n: self.tools[n].get_offset(self.axis_count or 0)
                       for n in self.order},
        }


def load_config(config):
    return ToolChanger(config)
