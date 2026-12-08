# Probe touches: the calibration's measurements, and their log file
#
# This file may be distributed under the terms of the GNU GPLv3 license.
from __future__ import annotations

import json
from dataclasses import asdict, dataclass

from .geometry import Geometry
from .plan import HOME_LABEL

LOG_VERSION = 3


@dataclass(frozen=True)
class Touch:
    """One probe trigger.

    spot is the index of the bed-fixed probe spot and (qx, qy) its bed
    coordinates; (x, y) is where the probe touched in world coordinates;
    u_z/u_a/u_b are the lift commands at trigger.  h is the measured
    height: constant for trigger-based probing (any datum is absorbed by
    the fit's h0).  retries counts redone probes ("Probe triggered prior
    to movement") and settle_extra_ms the wait beyond probe_settle_ms
    until the probe read open: a rising count means a probe going bad.
    """

    pose: str
    spot: int
    qx: float
    qy: float
    x: float
    y: float
    u_z: float
    u_a: float
    u_b: float
    h: float = 0.0
    retries: int = 0
    settle_extra_ms: int = 0

    @property
    def commands(self):
        return (self.u_z, self.u_a, self.u_b)

    @property
    def is_home(self) -> bool:
        return self.pose.startswith(HOME_LABEL)


def home_drift(touches):
    """Largest spread, over spots, of the trigger command across the
    repeated home poses; None with fewer than two home poses."""
    per_spot = {}
    for t in touches:
        if t.is_home:
            per_spot.setdefault(t.spot, {}).setdefault(t.pose, t.u_z)
    spreads = [max(v.values()) - min(v.values())
               for v in per_spot.values() if len(v) >= 2]
    return max(spreads) if spreads else None


# ---- Probe log (JSON) ----

def probing_summary(touches) -> str:
    """One line on how the probe behaved over the run."""
    retried = [t for t in touches if t.retries]
    waited = [t for t in touches if t.settle_extra_ms]
    if not retried and not waited:
        return ("Probing: %d touches, the probe settled in time at every "
                "spot" % len(touches))
    parts = []
    if waited:
        parts.append("%d needed extra settle time (up to %d ms)"
                     % (len(waited), max(t.settle_extra_ms for t in waited)))
    if retried:
        parts.append("%d retried after an early trigger (%d retries)"
                     % (len(retried), sum(t.retries for t in retried)))
    return "Probing: %d touches; %s" % (len(touches), "; ".join(parts))


def log_to_dict(geometry: Geometry, touches, meta=None) -> dict:
    return {'version': LOG_VERSION, 'geometry': geometry.to_dict(),
            'meta': meta or {}, 'touches': [asdict(t) for t in touches]}


def log_from_dict(data: dict):
    """(Geometry, touches, meta) from a probe log dictionary."""
    version = data.get('version')
    if version != LOG_VERSION:
        raise ValueError("unsupported probe log version %r (expected %d)"
                         % (version, LOG_VERSION))
    geometry = Geometry.from_dict(data.get('geometry', {}))
    touches = [Touch(str(t['pose']), int(t['spot']), float(t['qx']),
                     float(t['qy']), float(t['x']), float(t['y']),
                     float(t['u_z']), float(t['u_a']), float(t['u_b']),
                     float(t.get('h', 0.0)), int(t.get('retries', 0)),
                     int(t.get('settle_extra_ms', 0)))
               for t in data['touches']]
    return geometry, touches, data.get('meta', {})


def load_log(path: str):
    with open(path, 'r', encoding='utf-8') as fh:
        return log_from_dict(json.load(fh))
