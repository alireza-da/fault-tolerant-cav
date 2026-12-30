"""An on-board surround sensor, reduced to what the decisions need: which vehicles one station can
see, where, and how fast. ROS-free.

A vehicle is seen if it is within range and at least one of its corners or its centre has a line of
sight not crossed by a third vehicle. Measurements carry seeded Gaussian noise.

NOT modelled: buildings and other scenery do not block the view (ground truth holds vehicles only),
so at built-up corners this sensor sees more than a real one. No missed detections, no false ones.
"""
from __future__ import annotations

import math
import random
from dataclasses import dataclass, replace
from typing import List, Sequence

import numpy as np


@dataclass(frozen=True)
class SensorConfig:
    range_m: float = 60.0
    pos_sigma: float = 0.1          # m, per axis
    speed_sigma: float = 0.2        # m/s, fading to 0 below 1 m/s: a standing car is seen standing
    heading_sigma: float = 0.02     # rad


def corners(a) -> np.ndarray:
    c, s = math.cos(a.heading), math.sin(a.heading)
    l, w = 0.5 * a.length, 0.5 * a.width
    return np.array([(a.x + c * u - s * v, a.y + s * u + c * v) for u, v in ((l, w), (-l, w), (-l, -w), (l, -w))])


def _crosses(p, q, box: np.ndarray) -> bool:
    """Whether segment p-q touches a convex box (separating axis test)."""
    seg = np.array([p, q])
    d = seg[1] - seg[0]
    for ax in ((-d[1], d[0]), box[1] - box[0], box[2] - box[1]):
        a, b = seg @ np.asarray(ax), box @ np.asarray(ax)
        if a.max() < b.min() or b.max() < a.min():
            return False
    return True


def visible(own, actors: Sequence, cfg: SensorConfig) -> List:
    near = [(a, corners(a)) for a in actors
            if a.station_id != own.station_id and math.hypot(a.x - own.x, a.y - own.y) <= cfg.range_m]
    eye = (own.x, own.y)
    out = []
    for a, box in near:
        others = [b for o, b in near if o is not a]
        if any(not any(_crosses(eye, p, b) for b in others) for p in [(a.x, a.y), *box]):
            out.append(a)
    return out


def measure(a, cfg: SensorConfig, rng: random.Random):
    return replace(a, x=a.x + rng.gauss(0, cfg.pos_sigma), y=a.y + rng.gauss(0, cfg.pos_sigma),
                   heading=a.heading + rng.gauss(0, cfg.heading_sigma),
                   speed=max(0.0, a.speed + rng.gauss(0, cfg.speed_sigma) * min(1.0, a.speed)))


def unannounced(detections: Sequence, claims: Sequence, gate_m: float = 2.5, gate_v: float = 2.0) -> List:
    """Detections that no V2X claim accounts for: no claimed vehicle within gate_m of the seen one with
    a similar speed. Silent cars, and cars whose claims are false. Both sides at the same time."""
    return [d for d in detections
            if not any(math.hypot(d.x - c.x, d.y - c.y) <= gate_m and abs(d.speed - c.speed) <= gate_v for c in claims)]
