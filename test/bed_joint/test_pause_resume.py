"""[pause_resume] keep_offsets: offsets changed while paused survive RESUME.

Real gcode_move and pause_resume; the g-code dispatcher calls their command
handlers directly and the toolhead records where it is sent.
"""
import os
import sys
import unittest

_KLIPPY = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..',
                       '..', 'klippy')
sys.path.insert(0, _KLIPPY)
try:
    from extras import gcode_move, pause_resume               # noqa: E402
finally:
    sys.path.remove(_KLIPPY)


class Error(Exception):
    pass


class Toolhead:
    def __init__(self):
        self.pos = [300., 150., 92., 95., 90., 0.]
        self.moves = []

    def get_position(self):
        return list(self.pos)

    def move(self, newpos, speed):
        self.pos = list(newpos)
        self.moves.append(list(newpos))

    # the axis roster (the port's gcode_move builds its axis map from it)
    def get_axis_names(self):
        return 'xyzab'

    def get_extruder_index(self):
        return 5

    def get_extra_axes(self):
        return [None] * 6


class Gcmd:
    def __init__(self, gcode, line, params):
        self.gcode, self.params = gcode, params

    def get(self, name, default=None):
        return self.params.get(name, default)

    def get_int(self, name, default=None, **_kw):
        v = self.params.get(name)
        return default if v is None else int(v)

    def get_float(self, name, default=None, **_kw):
        v = self.params.get(name)
        return default if v is None else float(v)

    def get_command_parameters(self):
        return self.params

    def respond_info(self, msg, log=True):
        self.gcode.lines.append(msg)


class Gcode:
    Coord = None

    def __init__(self):
        self.handlers, self.lines = {}, []

    def register_command(self, cmd, func, when_not_ready=False, desc=None):
        self.handlers[cmd] = func

    def register_mux_command(self, *args, **kw):
        pass

    def respond_info(self, msg, log=True):
        self.lines.append(msg)

    def run_script_from_command(self, script):
        for line in script.split('\n'):
            words = line.split()
            params = dict(w.split('=', 1) if '=' in w else (w[0], w[1:])
                          for w in words[1:])
            self.handlers[words[0]](Gcmd(self, line, params))

    def run(self, line):
        self.run_script_from_command(line)


class Webhooks:
    def register_endpoint(self, *args):
        pass


class Printer:
    command_error = Error

    def __init__(self):
        self.objects = {'gcode': Gcode(), 'toolhead': Toolhead(),
                        'webhooks': Webhooks()}

    def register_event_handler(self, *args):
        pass

    def lookup_object(self, name, default=Error):
        if name in self.objects:
            return self.objects[name]
        if default is Error:
            raise Error(name)
        return default


class Config:
    def __init__(self, printer, **opts):
        self.printer, self.opts = printer, opts

    def get_printer(self):
        return self.printer

    def getfloat(self, name, default=None, **_kw):
        return self.opts.get(name, default)

    def getboolean(self, name, default=None):
        return self.opts.get(name, default)


def make(**opts):
    printer = Printer()
    gm = gcode_move.GCodeMove(Config(printer))
    printer.objects['gcode_move'] = gm
    gm._handle_ready()
    pr = pause_resume.PauseResume(Config(printer, **opts))
    pr.handle_connect = lambda: None
    return printer, gm, pr


class KeepOffsetsTest(unittest.TestCase):
    def pause_offset_resume(self, change, resume='RESUME', **opts):
        printer, gm, pr = make(**opts)
        gcode, th = printer.objects['gcode'], printer.objects['toolhead']
        gcode.run('SET_GCODE_OFFSET Z=0.1 A=0.1 B=0.1')   # before the pause
        gcode.run('G1 X200 Y140 Z10 A11 B12')
        printed_at = th.get_position()
        gcode.run('PAUSE')
        gcode.run('G1 X50 Y50 Z350 A350 B350')            # park
        gcode.run(change)
        gcode.run(resume)
        return printer, gm, printed_at, th.get_position()

    def test_babystep_made_while_paused_is_kept(self):
        printer, gm, at, back = self.pause_offset_resume(
            'SET_GCODE_OFFSET Z_ADJUST=0.05 A_ADJUST=0.05 B_ADJUST=0.05')
        self.assertAlmostEqual(gm.homing_position[2], 0.15)
        for i, want in enumerate([0., 0., 0.05, 0.05, 0.05]):
            self.assertAlmostEqual(back[i], at[i] + want)
        self.assertTrue(any('while paused: Z+0.050 A+0.050'
                            ' B+0.050' in m
                            for m in printer.objects['gcode'].lines))
        # the next file move uses the new offset
        printer.objects['gcode'].run('G1 Z10')
        self.assertAlmostEqual(printer.objects['toolhead'].pos[2], 10.15)

    def test_tool_change_while_paused(self):
        # T1's offset (Y -6, Z/A/B +0.4) set during the pause: the new nozzle
        # returns to the same point of the print.
        printer, gm, at, back = self.pause_offset_resume(
            'SET_GCODE_OFFSET Y_ADJUST=-6 Z_ADJUST=0.4 A_ADJUST=0.4'
            ' B_ADJUST=0.4')
        for i, want in enumerate([0., -6., 0.4, 0.4, 0.4]):
            self.assertAlmostEqual(back[i], at[i] + want)

    def test_stock_behaviour_on_request(self):
        printer, gm, at, back = self.pause_offset_resume(
            'SET_GCODE_OFFSET Z_ADJUST=0.05', resume='RESUME KEEP_OFFSETS=0')
        self.assertAlmostEqual(gm.homing_position[2], 0.1)  # undone
        self.assertEqual(back[:5], at[:5])

    def test_config_off_is_stock(self):
        printer, gm, at, back = self.pause_offset_resume(
            'SET_GCODE_OFFSET Z_ADJUST=0.05', keep_offsets=False)
        self.assertAlmostEqual(gm.homing_position[2], 0.1)
        self.assertEqual(back[:5], at[:5])

    def test_no_change_is_silent(self):
        printer, gm, at, back = self.pause_offset_resume('G1 X60')
        self.assertEqual(back[:5], at[:5])
        self.assertFalse(any('keeping' in m
                             for m in printer.objects['gcode'].lines))


if __name__ == '__main__':
    unittest.main()
