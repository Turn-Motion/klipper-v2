"""Shared fixtures for the bed-joint calibration tests.

The tests run on synthetic data: a 'true' machine with deliberately
perturbed geometry produces the touches, and the fit must recover it.

    python -m unittest discover -s test/bed_joint
"""
import functools
import os
import sys
from dataclasses import replace

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.join(HERE, '..', '..')
sys.path.insert(0, os.path.join(REPO, 'klippy', 'extras'))
sys.path.insert(0, os.path.join(REPO, 'test', 'reference'))

# command.py asks the axis roster which axes carry the bed, and that helper
# lives beside klippy.py rather than in extras.  Import it here, with
# klippy/ on the path only for as long as that takes, so the package under
# test imports the real one without klippy/ shadowing anything afterwards.
_KLIPPY = os.path.join(REPO, 'klippy')
sys.path.insert(0, _KLIPPY)
try:
    import axis_roster                                         # noqa: F401
finally:
    sys.path.remove(_KLIPPY)

from bed_joint_calibrate import fit as fitting                   # noqa: E402
from bed_joint_calibrate.geometry import Geometry                # noqa: E402
from bed_joint_calibrate.plan import (                           # noqa: E402
    DEFAULT_POSE_ANGLES, DEFAULT_SPOTS, build_plan)
from bed_joint_calibrate.simulate import simulate_touches        # noqa: E402

MACHINE_TOML = os.path.join(HERE, 'machine.toml')
OVERLAY_TOML = os.path.join(HERE, 'TM-0000.toml')

NOMINAL = Geometry()
# A machine that is off its CAD values in every fitted position/offset.
TRUTH = replace(NOMINAL, x_a=NOMINAL.x_a - 0.55, x_b=NOMINAL.x_b + 0.75,
                y_a=NOMINAL.y_a - 0.8, y_b=NOMINAL.y_b - 0.3,
                y_z=NOMINAL.y_z + 1.7, o_a=0.15, o_b=-0.10)
PLAN = build_plan(NOMINAL, DEFAULT_POSE_ANGLES)
POSITIONS = ('x_a', 'x_b', 'y_a', 'y_b', 'x_z', 'y_z', 'o_a', 'o_b')
DEPTHS = ('z_a', 'z_b', 'z_z')
TOLERANCES = fitting.DEFAULT_TOLERANCES


def read(path):
    with open(path, encoding='utf-8') as fh:
        return fh.read()


def errors(result, truth=TRUTH, names=POSITIONS):
    """{name: fitted - true}."""
    return {n: getattr(result.geometry, n) - getattr(truth, n)
            for n in names}


def nonplanar_flatness(amplitudes):
    """Spot offsets with no constant or planar part - the only unevenness
    the fit can tell apart from geometry."""
    out = [0.0] * len(DEFAULT_SPOTS)
    for amplitude, mode in zip(amplitudes,
                               fitting.flatness_basis(DEFAULT_SPOTS)):
        out = [o + amplitude * m for o, m in zip(out, mode)]
    return out


def ball_tip_error(contact, radius=1.0):
    """Height error of a ball probe tip: r / cos(tilt) - r."""
    return radius / contact.pose.normal[2] - radius


REFERENCE_FLATNESS = nonplanar_flatness([0.03, -0.025])


@functools.lru_cache(maxsize=None)
def reference_touches():
    """10 um noise, 30 um flatness, spots located with the nominal
    geometry (as on a real first pass)."""
    return tuple(simulate_touches(
        TRUTH, PLAN, noise=0.01, seed=3, surface_offset=0.4,
        flatness=REFERENCE_FLATNESS, locate=NOMINAL))


@functools.lru_cache(maxsize=None)
def reference_fit():
    return fitting.fit(NOMINAL, reference_touches(), bootstrap=20)
