import math

import pytest

from cav_v2x.graph_features import FEATURES, OFF_LANE, Intent, Status, node_features, proximity_pairs
import numpy as np


def st(k, t, x=None, v=10.0, a=0.0, count=None, heading=0.0, yaw=0.0):
    """Status k of a car driving +x at v from x=0 at t=0, sent at 10 Hz."""
    return Status(t_rx=t + 0.005, stamp=t, count=k if count is None else count, x=v * t if x is None else x,
                  y=0.0, heading=heading, speed=v, accel=a, yaw_rate=yaw, length=4.8, width=1.9)


def feat(statuses, intents=(), prev=None, lane=0.3):
    return dict(zip(FEATURES, node_features(statuses, intents, prev, lane)))


def test_honest_constant_speed_is_consistent():
    f = feat([st(k, 0.1 * k) for k in range(1, 10)], prev=st(0, 0.0))
    assert f["n_status"] == 9 and f["speed"] == 10.0
    for k in ("pos_residual", "accel_residual", "yaw_residual", "implied_accel", "count_gaps", "not_newer"):
        assert f[k] == pytest.approx(0.0, abs=1e-6), k
    assert f["max_age"] == pytest.approx(0.005)
    assert f["lane_score"] == pytest.approx(0.3)


def test_position_offset_and_speed_lie_show_as_residuals():
    f = feat([st(1, 0.1), st(2, 0.2, x=27.0)])                 # jumped 25 m in 0.1 s at 10 m/s
    assert f["pos_residual"] == pytest.approx(25.0, abs=0.01)
    f = feat([st(1, 0.1), st(2, 0.2, v=2.0)])                  # 8 m/s slower in 0.1 s, claims accel 0
    assert f["implied_accel"] == pytest.approx(80.0) and f["accel_residual"] == pytest.approx(80.0)


def test_replay_gaps_and_age():
    f = feat([st(5, 0.5), st(3, 0.3), st(9, 0.9)])            # an old message replayed, then a jump in count
    assert f["not_newer"] == 1                                 # 3 after 5
    assert f["count_gaps"] == 3                                # 3 -> 9 misses 4..8
    late = Status(t_rx=2.5, stamp=0.5, count=1, x=5.0, y=0.0, heading=0.0, speed=10.0, accel=0.0,
                  yaw_rate=0.0, length=4.8, width=1.9)
    assert feat([late])["max_age"] == pytest.approx(2.0)


def test_status_outside_own_intent_and_equivocation():
    i = Intent(t_rx=0.0, stamp=0.0, count=1, until=3.0, v_lo=8.0, v_hi=12.0, a_lo=-2.0, a_hi=1.0)
    f = feat([st(1, 0.1, v=15.0, a=3.0)], [i])
    assert f["has_intent"] == 1.0 and f["intent_speed_excess"] == pytest.approx(3.0)
    assert f["intent_accel_excess"] == pytest.approx(2.0)
    a = Intent(0.0, 0.0, 2, 3.0, 4.0, 8.0, -3.0, -1.0, targets=(1,))
    b = Intent(0.0, 0.0, 2, 3.0, 12.0, 16.0, -1.0, 1.0, targets=(2,))
    f = feat([st(1, 0.1)], [a, b])
    assert f["intent_versions"] == 2 and f["intent_v_hi_spread"] == pytest.approx(8.0)


def test_off_lane_and_heading_wrap():
    assert feat([st(1, 0.1)], lane=None)["lane_score"] == OFF_LANE
    f = feat([st(1, 0.1, heading=math.pi - 0.01, x=1.0, v=0.0), st(2, 0.2, heading=-math.pi + 0.01, x=1.0, v=0.0, yaw=0.2)])
    assert f["yaw_residual"] == pytest.approx(0.1, abs=1e-6)  # 0.02 rad in 0.1 s = 0.2 rad/s vs mean 0.1


def test_proximity_pairs():
    xy = np.array([[0.0, 0.0], [10.0, 0.0], [100.0, 0.0]])
    assert proximity_pairs(xy, 30.0) == [(0, 1)]
    assert proximity_pairs(xy[:1], 30.0) == []
