"""The mixed fleet: which traffic vehicles are self driving (CAVs), which human
driven ones have no V2X, and the route bookkeeping of a CAV. ROS-free.

AWSIM's CavFleet component publishes the fleet state on FLEET_TOPIC as JSON:

    {"cavs": [{"slot": 0, "id": 12, "lanes": [345, 15, 18], "on": true}, ...]}

slot   index of the cav_app process driving the vehicle (refilled on despawn)
id     AWSIM NPC id; on the air the vehicle is an ordinary station "npc<id>"
lanes  the vehicle's OWN planned lanelets, from the one its front is on
on     whether cav_app commands are being applied
"""
import json
import random
from dataclasses import dataclass
from typing import List, Sequence, Tuple

from .actors import KIND_NPC, split_station_id, station_id

FLEET_TOPIC = "/cav/fleet/state"
COMMAND_TOPIC = "/cav/fleet/cmd"


@dataclass(frozen=True)
class FleetVehicle:
    slot: int
    station_id: int
    lanes: Tuple[int, ...]
    on: bool


def parse_fleet(data: str) -> List[FleetVehicle]:
    return [FleetVehicle(slot=v["slot"], station_id=station_id(KIND_NPC, v["id"]), lanes=tuple(v["lanes"]), on=v["on"])
            for v in json.loads(data)["cavs"]]


def is_silent(sid: int, fraction: float, seed: int) -> bool:
    """Whether a human driven vehicle has no V2X unit. Decided by a hash of (seed, id), like the
    attackers, so it does not depend on spawn order. Never the ego; callers exempt the CAVs."""
    return fraction > 0 and split_station_id(sid)[0] == KIND_NPC and \
        random.Random(f"{seed}:silent:{sid}").random() < fraction


def standoff_wait(standoff_s: float, own: int, other: int) -> float:
    """How long a CAV waits in a mutual standoff before it goes: twice as long if the other station
    has the lower id. Both sides must have stood still that long, so the lower id always moves first
    and the other then sees it moving. The ego (lowest id) needs no change. Not in the paper."""
    return standoff_s if own < other else 2.0 * standoff_s


def extend_route(old: Sequence[int], new: Sequence[int], keep: int = 2) -> Tuple[List[int], int]:
    """(lanes, number dropped from the front of `old`). AWSIM drops a lane once the vehicle's FRONT
    has left it, while its centre and rear are still there, so the last `keep` passed lanes stay on
    the route. A `new` that does not continue `old` replaces it."""
    if new and new[0] in old:
        i = len(old) - 1 - list(reversed(old)).index(new[0])
        first = max(0, i - keep)
        return list(old[first:i]) + list(new), first
    return list(new), len(old)
