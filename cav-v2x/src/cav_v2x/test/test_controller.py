"""Checks of cav_v2x.controller against the paper's cases and by direct
integration of model (1)-(2) with cav_v2x.conflict.distance_in."""
import random

import pytest

from cav_v2x.conflict import AHEAD, BEHIND, INF, TABLE_I, Limits, distance_in
from cav_v2x.controller import HOLD, command, merge_behind_accel, stop_accel

EGO = TABLE_I.ego            # a in [-8, 4], v in [0, 35]


def _travelled(t, v2, u):
    return distance_in(t, v2, u, EGO.v_min, EGO.v_max)


def test_merge_ahead_is_full_throttle():                    # (36)
    assert command(AHEAD, 50.0, 10.0, 5.0, EGO) == (EGO.a_max, AHEAD)


def test_case_1_stops_at_the_zone_edge():                   # (37)
    u = merge_behind_accel(r2=40.0, v2=10.0, tq1=10.0, ego=EGO)
    assert u == pytest.approx(-10.0 ** 2 / (2 * 40.0))
    assert _travelled(INF, 10.0, u) == pytest.approx(40.0)


def test_case_2_first_branch():                             # (38)/(39): r2 = v2*tq1 + u*tq1^2/2
    u = merge_behind_accel(r2=60.0, v2=10.0, tq1=5.0, ego=EGO)
    assert u == pytest.approx(2 * (60.0 - 50.0) / 25.0)


def test_case_2_2_reaches_v_max_then_cruises():             # (39), second branch
    r2, v2, tq1 = 150.0, 30.0, 4.5
    assert r2 > 0.5 * tq1 * (v2 + EGO.v_max)                # beyond the first branch
    u = merge_behind_accel(r2, v2, tq1, EGO)
    assert u == pytest.approx((EGO.v_max - v2) ** 2 / (2 * (tq1 * EGO.v_max - r2)))
    assert 0 < u < EGO.a_max


def test_arrives_when_the_remote_clears_never_earlier():
    rng = random.Random(5)
    exact = 0
    for _ in range(20000):
        r2, v2, tq1 = rng.uniform(1, 300), rng.uniform(0, EGO.v_max), rng.uniform(0.5, 15)
        u = merge_behind_accel(r2, v2, tq1, EGO)
        assert EGO.a_min <= u <= EGO.a_max
        if u == EGO.a_min:
            continue                                         # cannot stop in time: not a Q-green state
        d = _travelled(tq1, v2, u)
        assert d <= r2 + 1e-6                                # front has not entered when the remote clears
        if u < EGO.a_max:
            assert d == pytest.approx(r2, abs=1e-6)          # and arrives exactly then (or is stopped at the edge)
            exact += 1
    assert exact > 5000


def test_remote_that_may_never_clear_means_stop():
    assert merge_behind_accel(30.0, 10.0, INF, EGO) == pytest.approx(-100.0 / 60.0)
    assert merge_behind_accel(30.0, 0.0, INF, EGO) == 0.0


def test_remote_already_through_means_go():
    assert merge_behind_accel(30.0, 10.0, 0.0, EGO) == EGO.a_max


def test_margin_stops_short_of_the_edge():
    u = stop_accel(30.0, 10.0, EGO, margin=5.0)
    assert u == pytest.approx(-100.0 / 50.0)
    assert _travelled(INF, 10.0, u) == pytest.approx(25.0)
    assert stop_accel(4.0, 10.0, EGO, margin=5.0) == EGO.a_min      # already inside the margin


def test_no_decision_holds():
    accel, action = command(None, 30.0, 10.0, 5.0, EGO)
    assert action == HOLD and accel == pytest.approx(-100.0 / 60.0)
    assert command(BEHIND, 30.0, 10.0, INF, EGO) == (pytest.approx(-100.0 / 60.0), BEHIND)


def test_stillness_counts_from_when_a_station_stopped():
    from cav_v2x.controller import Stillness
    s = Stillness()
    assert s.update("a", 0.0, 0.0, 0.0, 5.0) == 0.0                # moving
    assert s.update("a", 1.0, 5.0, 0.0, 0.1) == 0.0                # just stopped
    assert s.update("a", 4.0, 5.2, 0.0, 0.0) == pytest.approx(3.0)
    assert s.update("a", 5.0, 6.0, 0.0, 0.0) == 0.0                # crept 1 m: no longer still
    assert s.update("a", 7.0, 6.0, 0.0, 0.0) == pytest.approx(2.0)
    s.forget(set())
    assert s.update("a", 8.0, 6.0, 0.0, 0.0) == 0.0                # forgotten: starts again


def test_standoff_go_triggers_on_mutual_stillness_and_stays_latched():
    from cav_v2x.controller import standoff_go
    go = lambda latched, ego, rem, r2=2.0, r1=1.5: standoff_go(latched, ego, rem, r1, r2, standoff_s=4.0, gap_m=5.0)
    assert not go(False, 3.9, 10.0)              # ego has not waited long enough
    assert not go(False, 10.0, 3.9)              # remote only just stopped
    assert not go(False, 10.0, 10.0, r2=8.0)     # ego not at the zone edge
    assert go(False, 4.0, 4.0)
    assert go(True, 0.0, 6.0, r2=8.0)            # moving now (own stillness reset): keep going
    assert not go(True, 0.0, 0.0)                # the remote moved: yield again
    assert not go(False, 10.0, 10.0, r1=-0.2)    # remote already nosed into the zone: never
    assert not go(True, 0.0, 10.0, r1=0.0)
    assert not standoff_go(False, 10.0, 10.0, 1.5, 2.0, standoff_s=0.0, gap_m=5.0)   # rule off


def test_creep_moves_a_stopped_car_up_and_stops_at_the_margin():
    from cav_v2x.controller import creep_accel, stop_accel
    ego, r2, v = Limits(a_min=-4.0, a_max=2.5, v_min=0.0, v_max=8.0), 22.0, 0.0
    for _ in range(2000):
        u = creep_accel(r2, v, 2.0)
        u = stop_accel(r2, v, ego, 2.0) if u is None else u
        v = max(0.0, v + u * 0.05)
        r2 -= v * 0.05
        assert v < 3.1 and r2 > 1.9
    assert v < 0.05 and r2 < 5.0                    # within reach of the standoff rule
    assert creep_accel(22.0, 8.0, 2.0) is None      # a normal approach is left to (37)
