# Dry run of BED_JOINT_CALIBRATE: its planned moves as a G-code file
#
# The probe session runs unchanged against a recording toolhead and a probe
# that touches the configured (nominal) bed exactly where it is expected.
# Nothing moves.  The file holds the moves of a real run on a bed that is
# where the config says; on the machine the first touch corrects every
# later contact height, so real Z/A/B values differ by that correction.
#
# For review in a G-code viewer only, never for printing: coordinates are
# raw toolhead positions (no G-code offsets) and probing moves are plain G1
# moves to the expected contact.
#
# This file may be distributed under the terms of the GNU GPLv3 license.
from __future__ import annotations

import math

from .sim_probe import StandInProbe

AXES = 'XYZAB'
MOVE_EPSILON = 1e-9


class RecordingToolhead:
    """Stands in for the toolhead: records every move as a G1 line.  The
    kinematics (rails) are the real ones."""

    def __init__(self, toolhead):
        self._toolhead = toolhead
        self.position = list(toolhead.get_position())
        self.start = self.position[:len(AXES)]
        self.lines = []
        self.moves = 0
        self.seconds = 0.0
        self._max_xy = getattr(toolhead, 'max_velocity', None)
        self._max_z = getattr(toolhead, 'max_z_velocity', None)

    def get_position(self):
        return list(self.position)

    def get_kinematics(self):
        return self._toolhead.get_kinematics()

    def note(self, text):
        self.lines.append('; ' + text)

    def dwell(self, seconds):
        if seconds <= 0.:
            return
        self.seconds += seconds
        self.lines.append('G4 P%.0f' % (seconds * 1000.))

    def manual_move(self, coord, speed, comment=None):
        target = list(self.position)
        for axis, value in enumerate(coord):
            if value is not None:
                target[axis] = value
        deltas = [t - p for t, p in zip(target[:5], self.position[:5])]
        if max(abs(d) for d in deltas) <= MOVE_EPSILON:
            return
        self.seconds += self._duration(deltas, speed)
        words = ['G1'] + ['%s%.3f' % (AXES[i], target[i])
                          for i in range(5) if abs(deltas[i]) > MOVE_EPSILON]
        words.append('F%.0f' % (speed * 60.))
        line = ' '.join(words)
        if comment:
            line += ' ; ' + comment
        self.lines.append(line)
        self.position = target
        self.moves += 1

    def _duration(self, deltas, speed):
        """Seconds at constant speed (acceleration not included), with the
        printer's velocity limits applied as Klipper would."""
        xy = math.hypot(deltas[0], deltas[1])
        lift = max(abs(d) for d in deltas[2:5])
        v_xy = min(speed, self._max_xy or speed)
        v_z = min(speed, self._max_z or speed)
        return max(xy / v_xy, lift / v_z)


class CommentGcmd:
    """The command's gcmd, with the session's console messages turned
    into comments in the file."""

    def __init__(self, gcmd, recorder):
        self._gcmd = gcmd
        self._recorder = recorder
        self.error = gcmd.error

    def get_command_parameters(self):
        return self._gcmd.get_command_parameters()

    def respond_info(self, message, log=True):
        for line in message.splitlines():
            self._recorder.note(line)


class NominalProbe(StandInProbe):
    """Touches the configured bed exactly where the calibration expects
    it, with the [probe] section's samples and retract."""

    def __init__(self, printer, model, recorder):
        StandInProbe.__init__(self, printer)
        self.model = model
        self.recorder = recorder
        self.calibration = None         # the ProbeSession, for its datum

    def toolhead(self):
        return self.recorder

    def gap(self, position):
        pose = self.model.pose(position[2], position[3], position[4])
        height = pose.surface_height(*self.probe_xy(position),
                                     surface=self.model.geometry.surface_z)
        return self.calibration.trigger_height - height

    def touch(self, toolhead, contact, da, db, params, limit):
        for sample in range(params['samples']):
            if sample:
                retract = contact + params['sample_retract_dist']
                toolhead.manual_move([None, None, retract, retract + da,
                                      retract + db], params['lift_speed'])
            toolhead.manual_move(
                [None, None, contact, contact + da, contact + db],
                params['probe_speed'],
                "probe - contact expected here (aimed at Z%.3f)" % limit)


def header(meta, start):
    """Lines that open the file: comments, then the start position (G92,
    so a viewer draws the first move from where the toolhead is)."""
    lines = [
        "; BED_JOINT_CALIBRATE planned moves - REVIEW ONLY, DO NOT PRINT",
        "; Raw toolhead coordinates X Y Z A B (no G-code offsets).",
        "; Probing moves are G1 moves to the contact expected on the",
        "; configured bed; on the machine the first touch corrects later",
        "; contact heights, so real Z/A/B differ by that correction.",
    ]
    lines += ["; %s: %s" % item for item in meta.items()]
    return lines + ["G90", "G92 " + " ".join(
        "%s%.3f" % (axis, value) for axis, value in zip(AXES, start))]
