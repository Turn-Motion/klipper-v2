# Simulated probe contact, for running BED_JOINT_CALIBRATE without a bed
#
# SIMULATION ONLY - never configure this on a real printer.  Klipper cannot
# tell whether a bed is present, so the section has to say so itself: without
# 'no_physical_bed: True' it refuses to load.  That is deliberate.  A section
# left behind after a sim run would fit the calibration to invented contacts
# and BED_JOINT_APPLY would then write invented endstops to the real rails;
# the only other trace is "simulated" in the probe log.
#
# With the section present, the calibration command uses this object's
# probe session (the same interface as probe.py's) instead of the
# printer's probe: it computes where the bed would touch the probe and
# moves there, one sample per probe.  The "true" machine is this section's
# geometry, which is deliberately different from the configured one, so
# the fit has something to find.  Everything else (toolhead moves, limits,
# log, fit) runs for real; BED_JOINT_APPLY is the exception - it refuses to
# write or stage a fit that came from here unless given FORCE=1.
#
#   [bed_joint_sim_probe]
#   no_physical_bed: True     # required: this machine has no bed to probe
#   # True pivots, world coordinates with the bed level:
#   #a_x: -23.55
#   #a_y: 17.6
#   #b_x: 623.75
#   #b_y: 18.1
#   #z_x: 302.0
#   #z_y: 324.7
#   #a_pivot_z: -6.66
#   #b_pivot_z: -5.96
#   #z_pivot_z: -6.46
#   # Physical switch point of the A/B endstops.  The endstop error is this
#   # minus the configured position_endstop, so it goes to zero once the
#   # calibration's endstop correction has been applied.
#   #a_switch: 439.15
#   #b_switch: 439.70
#   #noise: 0.005              # probe repeatability (mm)
#   #flatness: 0.06            # amplitude of a saddle-shaped bed (mm)
#   #trigger_z: 1.0            # Z command at trigger with the bed level
#   #seed: 1
#
# This file may be distributed under the terms of the GNU GPLv3 license.
from __future__ import annotations

import random

from .geometry import BedModel, Geometry

SECTION = 'bed_joint_sim_probe'
# The option that has to be set for this section to load at all.
CONFIRM = 'no_physical_bed'
AXIS_Z, AXIS_A, AXIS_B = 2, 3, 4
BED_CENTRE = (300.0, 150.0)
BED_HALF_SIZE = (300.0, 150.0)
# option -> (Geometry field, simulated default)
TRUE_GEOMETRY = (
    ('a_x', 'x_a', -23.55), ('a_y', 'y_a', 17.6),
    ('b_x', 'x_b', 623.75), ('b_y', 'y_b', 18.1),
    ('z_x', 'x_z', 302.0), ('z_y', 'y_z', 324.7),
    ('a_pivot_z', 'z_a', -6.66), ('b_pivot_z', 'z_b', -5.96),
    ('z_pivot_z', 'z_z', -6.46))
SWITCHES = (('a_switch', 'o_a', AXIS_A, 439.15),
            ('b_switch', 'o_b', AXIS_B, 439.70))


class StandInProbe:
    """probe.py's probe-session interface for a probe whose contact is
    computed instead of sensed: the simulated probe here, and the nominal
    probe of EXPORT=1.  A subclass says how far the bed is from contact
    (gap) and how the bed reaches it (touch)."""

    def __init__(self, printer):
        self.printer = printer
        self.results = []

    def start_probe_session(self, gcmd):
        self.results = []
        return self

    def end_probe_session(self):
        self.results = []

    def pull_probed_results(self):
        results, self.results = self.results, []
        return results

    def toolhead(self):
        return self.printer.lookup_object('toolhead')

    def probe_xy(self, position):
        """World X/Y of the probe tip for a toolhead position."""
        offsets = self.printer.lookup_object('probe').get_offsets()
        return position[0] + offsets[0], position[1] + offsets[1]

    def run_probe(self, gcmd):
        """Raise the bed, tilt unchanged, to contact or PROBE_TRAVEL_LIMIT.
        Errors mirror a real probe's."""
        toolhead = self.toolhead()
        pos = toolhead.get_position()
        contact = pos[AXIS_Z] - self.gap(pos)
        if contact >= pos[AXIS_Z]:
            raise self.printer.command_error(
                "Probe triggered prior to movement")
        limit = gcmd.get_float('PROBE_TRAVEL_LIMIT')
        if contact < limit:
            raise self.printer.command_error(
                "No trigger on probe after full movement")
        params = self.printer.lookup_object('probe').get_probe_params(gcmd)
        self.touch(toolhead, contact, pos[AXIS_A] - pos[AXIS_Z],
                   pos[AXIS_B] - pos[AXIS_Z], params, limit)
        self.results.append([pos[0], pos[1], contact])

    def gap(self, position):
        """Distance the bed rises from position to contact."""
        raise NotImplementedError

    def touch(self, toolhead, contact, da, db, params, limit):
        """Move the bed to contact, tilt (da, db) unchanged."""
        raise NotImplementedError


class SimulatedProbe(StandInProbe):
    def __init__(self, config):
        StandInProbe.__init__(self, config.get_printer())
        if not config.getboolean(CONFIRM, False):
            raise config.error(
                "[%s] computes probe contacts instead of sensing them, so"
                " every number a run with it produces is invented: it is for"
                " the simulator only. Delete the section, or set '%s: True'"
                " to state that this machine has no bed to probe."
                % (SECTION, CONFIRM))
        self.pivots = {field: config.getfloat(option, default)
                       for option, field, default in TRUE_GEOMETRY}
        self.switches = {field: (axis, config.getfloat(option, default))
                         for option, field, axis, default in SWITCHES}
        self.noise = config.getfloat('noise', 0.005, minval=0.)
        self.flatness = config.getfloat('flatness', 0.06)
        self.trigger_z = config.getfloat('trigger_z', 1.0)
        self.rng = random.Random(config.getint('seed', 1))
        self.model = None
        self.trigger_height = None

    def prepare(self, toolhead):
        """Build the true machine once the rails are known."""
        rails = toolhead.get_kinematics().rails
        offsets = {
            field: switch - rails[axis].get_homing_info().position_endstop
            for field, (axis, switch) in self.switches.items()}
        truth = Geometry(**dict(self.pivots, **offsets))
        self.model = BedModel(truth)
        # The world height at which the probe triggers: where the bed
        # centre is when the level bed sits at Z = trigger_z.
        level = self.model.pose(self.trigger_z, self.trigger_z - truth.o_a,
                                self.trigger_z - truth.o_b)
        self.trigger_height = level.to_world(
            (BED_CENTRE[0], BED_CENTRE[1], 0.0))[2]

    def _unevenness(self, qx, qy):
        """A saddle, in the bed's own frame."""
        return (self.flatness * (qx - BED_CENTRE[0]) / BED_HALF_SIZE[0]
                * (qy - BED_CENTRE[1]) / BED_HALF_SIZE[1])

    def gap(self, position):
        if self.model is None:
            self.prepare(self.toolhead())
        pose = self.model.pose(position[AXIS_Z], position[AXIS_A],
                               position[AXIS_B])
        height = pose.surface_height(*self.probe_xy(position),
                                     surface=self._unevenness)
        noise = self.rng.gauss(0.0, self.noise) if self.noise else 0.0
        return self.trigger_height - height + noise

    def touch(self, toolhead, contact, da, db, params, limit):
        kinematics = toolhead.get_kinematics()
        set_probing = getattr(kinematics, 'set_probing', None)
        if set_probing is not None:
            set_probing(True)
        try:
            toolhead.manual_move(
                [None, None, contact, contact + da, contact + db],
                params['probe_speed'])
        finally:
            if set_probing is not None:
                set_probing(False)


def load_config(config):
    return SimulatedProbe(config)
