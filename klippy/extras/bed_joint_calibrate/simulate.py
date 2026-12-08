# Synthetic probe touches from a known 'true' machine
#
# Used by the plan check (ideal touches for a pose plan), the demo and the
# tests.
#
# This file may be distributed under the terms of the GNU GPLv3 license.
from __future__ import annotations

import random
from dataclasses import dataclass

from .geometry import BedModel, BedPose, Geometry
from .plan import DEFAULT_SPOTS
from .touches import Touch


@dataclass(frozen=True)
class SimulatedContact:
    """What an `extra` height-error callback is told about one touch."""

    pose: BedPose               # true plate pose
    commands: tuple             # planned (u_z, u_a, u_b)
    x: float                    # probe position, world
    y: float
    spot: int


def simulate_touches(truth: Geometry, plan, spots=DEFAULT_SPOTS, noise=0.0,
                     seed=0, surface_offset=0.0, flatness=None,
                     locate: Geometry | None = None, extra=None):
    """Touches a machine with geometry `truth` would produce for a plan.

    For each pose the probe is aimed where `locate` (default: truth)
    predicts the spot, and the trigger command is solved so the true
    surface reaches the nozzle (world height 0) there.

    surface_offset  true common offset of the surface along its normal
    flatness        per-spot offsets along the normal
    extra           callback(SimulatedContact) -> additional height error,
                    for effects the fit does not model
    """
    rng = random.Random(seed)
    true_model = BedModel(truth)
    locate_model = BedModel(locate or truth)
    touches = []
    for planned in plan:
        aimed_pose = locate_model.pose(*planned.commands)
        true_pose = true_model.pose(*planned.commands)
        for spot, (qx, qy) in enumerate(spots):
            x, y = locate_model.spot_xy(aimed_pose, qx, qy)
            offset = surface_offset + (flatness[spot] if flatness else 0.0)
            height = true_pose.height_at(
                (qx, qy, truth.surface_z + offset), x, y)
            if extra is not None:
                height += extra(SimulatedContact(
                    true_pose, planned.commands, x, y, spot))
            if noise:
                height += rng.gauss(0.0, noise)
            # Raise the bed until the surface reaches the nozzle: heights
            # move 1:1 with a common command change.
            touches.append(Touch(planned.label, spot, qx, qy, x, y,
                                 planned.u_z + height, planned.u_a + height,
                                 planned.u_b + height))
    return touches
