"""Mixed fleet: state decoding, silent human driven cars, the CAV's rolling route."""
import json

import pytest

from cav_v2x.actors import KIND_EGO, KIND_NPC, station_id
from cav_v2x.fleet import extend_route, is_silent, parse_fleet, standoff_wait


def test_parse_fleet():
    (v,) = parse_fleet(json.dumps({"cavs": [{"slot": 1, "id": 12, "on": True, "lanes": [345, 15]}]}))
    assert (v.slot, v.station_id, v.lanes, v.on) == (1, station_id(KIND_NPC, 12), (345, 15), True)


def test_silent_share_is_seeded_and_spares_the_ego():
    npcs = [station_id(KIND_NPC, i) for i in range(2000)]
    silent = [s for s in npcs if is_silent(s, 0.3, seed=1)]
    assert len(silent) / len(npcs) == pytest.approx(0.3, abs=0.04)
    assert silent == [s for s in npcs if is_silent(s, 0.3, seed=1)]
    assert silent != [s for s in npcs if is_silent(s, 0.3, seed=2)]
    assert not any(is_silent(s, 0.0, seed=1) for s in npcs)
    assert not is_silent(station_id(KIND_EGO, 0), 1.0, seed=1)


def test_exactly_one_side_of_a_standoff_goes_first():
    ego, a, b = station_id(KIND_EGO, 0), station_id(KIND_NPC, 0), station_id(KIND_NPC, 5)
    assert (standoff_wait(4.0, a, b), standoff_wait(4.0, b, a)) == (4.0, 8.0)
    assert standoff_wait(4.0, ego, a) == 4.0 and standoff_wait(4.0, a, ego) == 8.0


def test_route_keeps_the_lanes_the_rear_is_still_on():
    assert extend_route([1, 2], [1, 2, 3]) == ([1, 2, 3], 0)            # planned further
    assert extend_route([1, 2, 3], [2, 3, 4]) == ([1, 2, 3, 4], 0)      # front left lane 1
    assert extend_route([1, 2, 3, 4], [4, 5]) == ([2, 3, 4, 5], 1)      # lane 1 is far behind: dropped
    assert extend_route([1, 2], [7, 8]) == ([7, 8], 2)                  # not a continuation
    assert extend_route([1, 2, 1, 3], [1, 3]) == ([1, 2, 1, 3], 0)      # a loop resumes at its latest pass
