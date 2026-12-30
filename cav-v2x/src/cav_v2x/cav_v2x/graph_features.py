"""Per-sender node features for the misbehaviour-detection graph (step 5F), pure and ROS-free.

One node = one CLAIMED sender id (ghosts included) in one time window. Features use only
what receivers can know: the claims themselves and how they hang together. Ground truth
never enters here; it is used by tools/export_graphs.py only for edges (who was in radio
range of the physical transmitter) and for labels.

Residuals are raw numbers, never thresholded into "malicious" flags: honest NPCs brake
at up to 20 m/s^2 and break their own intents about 7% of the time (handoff 5.F), so a
fixed limit would call that malice. The model learns what is normal.
"""
from __future__ import annotations

import math
from dataclasses import dataclass
from typing import List, Optional, Sequence, Tuple

import numpy as np


@dataclass(frozen=True)
class Status:
    t_rx: float                 # when it was on air (bag time)
    stamp: float                # claimed generation time
    count: int
    x: float
    y: float
    heading: float
    speed: float
    accel: float
    yaw_rate: float
    length: float
    width: float


@dataclass(frozen=True)
class Intent:
    t_rx: float
    stamp: float
    count: int
    until: float
    v_lo: float
    v_hi: float
    a_lo: float
    a_hi: float
    targets: Tuple[int, ...] = ()


FEATURES = [
    # latest status claim
    "speed", "accel", "yaw_rate", "heading_sin", "heading_cos", "length", "width",
    # latest intent claim (0 if none)
    "has_intent", "intent_v_lo", "intent_v_hi", "intent_a_lo", "intent_a_hi",
    # traffic in the window
    "n_status", "n_intent",
    # status vs own intent: how far claimed speed / accel lie outside the intent valid then
    "intent_speed_excess", "intent_accel_excess",
    # kinematic plausibility between consecutive statuses (max over the window)
    "pos_residual",             # | |dp| - mean speed * dt |, m
    "accel_residual",           # | dv/dt - mean claimed accel |, m/s^2
    "yaw_residual",             # | dheading/dt - mean yaw rate |, rad/s
    "implied_accel",            # | dv/dt |, m/s^2
    # sequence and timing
    "count_gaps",               # missing msg_counts
    "not_newer",                # messages whose stamp or count does not advance
    "max_age",                  # max (time on air - claimed stamp), s
    # map
    "lane_score",               # lanemap.candidates score of the latest pose; OFF_LANE if none
    # disagreement between receivers (targeted intents differing in the window)
    "intent_versions", "intent_v_hi_spread",
]
OFF_LANE = 10.0


def _wrap(a: float) -> float:
    return math.atan2(math.sin(a), math.cos(a))


def _excess(v: float, lo: float, hi: float) -> float:
    return max(lo - v, v - hi, 0.0)


def node_features(statuses: Sequence[Status], intents: Sequence[Intent], prev: Optional[Status],
                  lane_score: Optional[float]) -> np.ndarray:
    """Features of one claimed sender from its messages in the window (in time-on-air order).
    `prev` is its last status before the window, for the first residual."""
    f = dict.fromkeys(FEATURES, 0.0)
    if statuses:
        s = statuses[-1]
        f.update(speed=s.speed, accel=s.accel, yaw_rate=s.yaw_rate, heading_sin=math.sin(s.heading),
                 heading_cos=math.cos(s.heading), length=s.length, width=s.width)
    if intents:
        i = intents[-1]
        f.update(has_intent=1.0, intent_v_lo=i.v_lo, intent_v_hi=i.v_hi, intent_a_lo=i.a_lo, intent_a_hi=i.a_hi)
    f["n_status"], f["n_intent"] = float(len(statuses)), float(len(intents))

    for s in statuses:
        valid = [i for i in intents if i.stamp <= s.stamp <= i.until]
        if valid:
            i = valid[-1]
            f["intent_speed_excess"] = max(f["intent_speed_excess"], _excess(s.speed, i.v_lo, i.v_hi))
            f["intent_accel_excess"] = max(f["intent_accel_excess"], _excess(s.accel, i.a_lo, i.a_hi))
        f["max_age"] = max(f["max_age"], s.t_rx - s.stamp)

    a = prev
    for b in statuses:
        if a is None:
            a = b
            continue
        dt = b.stamp - a.stamp
        if dt <= 0 or b.count <= a.count:
            f["not_newer"] += 1             # compared against the newest so far, so a replay
            continue                        # does not also fake a jump on the next message
        f["count_gaps"] += max(0, b.count - a.count - 1)
        dp = math.hypot(b.x - a.x, b.y - a.y)
        f["pos_residual"] = max(f["pos_residual"], abs(dp - 0.5 * (a.speed + b.speed) * dt))
        dvdt = (b.speed - a.speed) / dt
        f["implied_accel"] = max(f["implied_accel"], abs(dvdt))
        f["accel_residual"] = max(f["accel_residual"], abs(dvdt - 0.5 * (a.accel + b.accel)))
        f["yaw_residual"] = max(f["yaw_residual"],
                                abs(_wrap(b.heading - a.heading) / dt - 0.5 * (a.yaw_rate + b.yaw_rate)))
        a = b

    f["lane_score"] = OFF_LANE if lane_score is None else min(lane_score, OFF_LANE)

    versions = {(i.v_lo, i.v_hi, i.a_lo, i.a_hi) for i in intents if i.targets}
    f["intent_versions"] = float(len(versions))
    if versions:
        hi = [v[1] for v in versions]
        f["intent_v_hi_spread"] = max(hi) - min(hi)
    return np.array([f[k] for k in FEATURES], dtype=np.float32)


def proximity_pairs(xy: np.ndarray, within_m: float) -> List[Tuple[int, int]]:
    """Index pairs (i < j) of claimed positions closer than within_m."""
    if len(xy) < 2:
        return []
    d = np.hypot(xy[:, None, 0] - xy[None, :, 0], xy[:, None, 1] - xy[None, :, 1])
    i, j = np.nonzero(np.triu(d < within_m, k=1))
    return list(zip(i.tolist(), j.tolist()))
