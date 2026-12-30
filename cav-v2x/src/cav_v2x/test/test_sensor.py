"""On-board sensor: range, occlusion by vehicles, noise, and matching against V2X claims."""
import random

import pytest

from cav_v2x.actors import KIND_EGO, KIND_NPC, Actor, station_id
from cav_v2x.sensor_emulator import Tracks
from cav_v2x.sensor_model import SensorConfig, measure, unannounced, visible


def car(n, x, y=0.0, heading=0.0, speed=5.0, length=4.5, width=1.9, kind=KIND_NPC):
    return Actor(station_id=station_id(kind, n), stamp=0.0, x=x, y=y, z=0.0, heading=heading, speed=speed,
                 acceleration=0.0, yaw_rate=0.0, length=length, width=width)


EGO = car(0, 0.0, kind=KIND_EGO)


def ids(cars):
    return [c.station_id & 0xFFFFFF for c in cars]


def test_range_and_not_itself():
    assert ids(visible(EGO, [EGO, car(1, 59.0), car(2, 0.0, 61.0)], SensorConfig())) == [1]


def test_a_bus_hides_the_car_behind_it_but_not_one_beside_it():
    bus = car(1, 15.0, heading=1.5708, length=12.0, width=2.5)
    assert ids(visible(EGO, [bus, car(2, 30.0), car(3, 30.0, 20.0)], SensorConfig())) == [1, 3]


def test_partly_hidden_car_is_seen():
    assert ids(visible(EGO, [car(1, 15.0), car(2, 25.0, 2.0)], SensorConfig())) == [1, 2]


def test_noise_is_seeded_and_a_standing_car_stays_standing():
    cfg = SensorConfig()
    assert measure(car(1, 9.0), cfg, random.Random(3)) == measure(car(1, 9.0), cfg, random.Random(3))
    assert measure(car(1, 9.0, speed=0.0), cfg, random.Random(3)).speed == 0.0
    assert measure(car(1, 9.0), cfg, random.Random(3)).x == pytest.approx(9.0, abs=0.6)


def test_only_what_v2x_does_not_explain_is_left():
    honest, silent, liar = car(1, 10.0), car(2, 20.0), car(3, 30.0)
    claims = [car(1, 10.4, speed=5.5), car(3, 55.0)]                    # car 3 claims to be 25 m further on
    assert ids(unannounced([honest, silent, liar], claims)) == [2, 3]
    assert ids(unannounced([honest], [car(1, 10.0, speed=13.0)])) == [1]    # right place, false speed


def test_track_numbers_persist_and_do_not_reveal_station_ids():
    t = Tracks()
    assert [t.number(900, 0.0), t.number(700, 0.1), t.number(900, 0.2)] == [0, 1, 0]
    assert t.number(900, 5.0) == 2
