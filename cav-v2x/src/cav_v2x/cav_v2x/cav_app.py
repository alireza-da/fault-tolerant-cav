"""One self driving traffic vehicle: the ego application on an AWSIM NPC body.

Every CAV runs its own process of this node, with the same trusting decisions
as ego_app (conflict charts, rule (23), standoff rule, signals) on what arrives
in ITS OWN V2X inbox. Differences from the ego:

  * the vehicle and its route come from AWSIM's CavFleet component (cav_v2x.fleet).
    The app reads only the entry of its own slot;
  * only the acceleration is used. Lane keeping and stopping behind the vehicle
    directly in front stay with the NPC body (its forward box cast plays the part of
    an on-board distance sensor). AWSIM's right-of-way logic, which knows every
    vehicle's true state, is switched off while the app drives;
  * it has no destination, so it never parks at the end of the known route;
  * two CAVs with the same rules yield to EACH OTHER: each must assume the other may stop
    or go, so neither is ever sure to be first. The standoff rule alone makes both go at
    once, see the other move, and stop again. Tie-break (fleet.standoff_wait): the lower
    station id goes first;
  * off route it releases the vehicle to AWSIM's logic instead of braking for good.
    Those ticks are in the decision log (action off_route).

    ros2 run cav_v2x cav_app --ros-args -p slot:=0 -p decision_topic:=/cav/slot0/decision
"""
import json
import math

import rclpy
from rclpy.signals import SignalHandlerOptions
from std_msgs.msg import String

from .actors import split_station_id
from .conflict import AHEAD
from .controller import Stillness
from .ego_app import EgoApp, spin
from .fleet import COMMAND_TOPIC, FLEET_TOPIC, extend_route, parse_fleet, standoff_wait
from .neighbors import NeighborTable
from .obu_emulator import V2X_QOS
from .route import EgoRoute
from .tracking import RouteLine


class CavApp(EgoApp):
    def _listen(self):
        if self._sid is not None:
            super()._listen()

    def _open_actuators(self):
        self._sid = None                    # known once the fleet state arrives
        self._lanes = []
        self._slot = self.declare_parameter("slot", 0).value
        self._cmd = self.create_publisher(String, COMMAND_TOPIC, V2X_QOS)
        self.create_subscription(String, FLEET_TOPIC, self._on_fleet, V2X_QOS)

    def _to_end(self, arc):
        return math.inf

    def _standoff_s(self, sender_id):
        return standoff_wait(self._cfg["standoff_s"], self._sid, sender_id)

    def _on_fleet(self, msg: String):
        mine = next((v for v in parse_fleet(msg.data) if v.slot == self._slot), None)
        if mine is None:
            self._sid = self._ego = None    # despawned, slot not refilled yet
            return
        if mine.station_id != self._sid:
            self._sid = mine.station_id
            self._ego = self._route = self._line = self._arc = self._arc_t = None
            self._seen = []
            self._lanes, self._table, self._still, self._standoff = [], NeighborTable(), Stillness(), set()
            self._listen()
        known = []
        for lane in mine.lanes:
            if lane not in self._lmap.lanes:
                break
            known.append(lane)
        if known:
            self._set_lanes(*extend_route(self._lanes, known))

    def _set_lanes(self, lanes, dropped=0):
        if lanes == self._lanes:
            return
        if self._arc is not None:
            self._arc -= sum(self._lmap.lanes[l].length for l in self._lanes[:dropped])
        self._lanes = lanes
        self._route, self._line = EgoRoute(self._lmap, lanes), RouteLine(self._lmap, lanes)

    def _ensure_route(self, ego) -> bool:
        if self._route is None:
            return False
        if self._arc is None and self._route.locate(self._lmap, ego.x, ego.y, ego.heading) is None:
            # First fix with the centre still on the lane before the first known one.
            before = self._preds.get(self._lanes[0], ())
            lane = next((l for _, l, _ in self._lmap.candidates(ego.x, ego.y, ego.heading) if l in before), None)
            if lane is not None:
                self._set_lanes([lane] + self._lanes)
        return True

    def send(self, accel: float, steer_angle: float):
        if self._sid is None:
            return
        self._cmd.publish(String(data=json.dumps(dict(
            id=split_station_id(self._sid)[1], accel=round(float(accel), 3), ahead=self._action == AHEAD,
            release=self._action == "off_route"))))


def main():
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    spin(CavApp("cav_app"))


if __name__ == "__main__":
    main()
