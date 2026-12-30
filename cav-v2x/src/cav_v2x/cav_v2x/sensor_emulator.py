"""On-board sensors of the ego and the self driving traffic cars (see sensor_model).

    /awsim/ground_truth/actors -> /cav/sensor/<station>/objects   TrackedObjects, one topic per vehicle

Simulation infrastructure, like the channel emulator: it turns ground truth into what one vehicle can
measure. Objects are anonymous: ids are track numbers private to the observer (kind "obj"), never
station ids, so a receiver must match them to V2X claims by position and speed.
"""
import math
import random

import rclpy
from autoware_perception_msgs.msg import TrackedObject, TrackedObjects
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from std_msgs.msg import String

from .actors import KIND_EGO, KIND_OBJECT, actor_from_tracked_object, station_id, station_name
from .fleet import FLEET_TOPIC, parse_fleet
from .obu_emulator import V2X_QOS, stamp_seconds
from .sensor_model import SensorConfig, measure, visible

SENSOR_PREFIX = "/cav/sensor"
TRACK_MEMORY_S = 2.0


class Tracks:
    """Per observer: true station id -> track number; a car unseen for a while returns as a new object."""

    def __init__(self):
        self._t, self._n = {}, 0

    def number(self, sid: int, now: float) -> int:
        n, seen = self._t.get(sid, (None, -math.inf))
        if n is None or now - seen > TRACK_MEMORY_S:
            n, self._n = self._n, self._n + 1
        self._t[sid] = (n, now)
        return n


class SensorEmulator(Node):
    def __init__(self):
        super().__init__("sensor_emulator")
        d = SensorConfig()
        c = {x.name: x.value for x in self.declare_parameters("", [
            ("actors_topic", "/awsim/ground_truth/actors"),
            ("rate_hz", 10.0),
            ("range_m", d.range_m), ("pos_sigma", d.pos_sigma),
            ("speed_sigma", d.speed_sigma), ("heading_sigma", d.heading_sigma),
            ("seed", 0),
        ])}
        self._model = SensorConfig(c["range_m"], c["pos_sigma"], c["speed_sigma"], c["heading_sigma"])
        self._period, self._next = 1.0 / c["rate_hz"], 0.0
        self._rng = random.Random(c["seed"])
        self._observers = {station_id(KIND_EGO, 0)}
        self._pubs, self._tracks = {}, {}
        self.create_subscription(String, FLEET_TOPIC, self._on_fleet, V2X_QOS)
        self.create_subscription(TrackedObjects, c["actors_topic"], self._on_actors, qos_profile_sensor_data)
        self.get_logger().info(f"sensors: {self._model} at {c['rate_hz']} Hz")

    def _on_fleet(self, msg: String):
        self._observers = {station_id(KIND_EGO, 0)} | {v.station_id for v in parse_fleet(msg.data)}

    def _on_actors(self, msg: TrackedObjects):
        now = stamp_seconds(msg.header)
        if now + 1e-3 < self._next:
            return
        self._next = max(self._next + self._period, now)
        actors = {a.station_id: a for a in (actor_from_tracked_object(o, now) for o in msg.objects)}
        for sid in self._observers & actors.keys():
            if sid not in self._pubs:
                self._pubs[sid] = self.create_publisher(
                    TrackedObjects, f"{SENSOR_PREFIX}/{station_name(sid)}/objects", V2X_QOS)
                self._tracks[sid] = Tracks()
            out = TrackedObjects(header=msg.header)
            out.objects = [self._object(measure(a, self._model, self._rng), self._tracks[sid].number(a.station_id, now))
                           for a in visible(actors[sid], list(actors.values()), self._model)]
            self._pubs[sid].publish(out)

    @staticmethod
    def _object(a, number: int) -> TrackedObject:
        o = TrackedObject()
        o.object_id.uuid[0] = KIND_OBJECT
        o.object_id.uuid[12:16] = list(number.to_bytes(4, "big"))
        o.existence_probability = 1.0
        k = o.kinematics
        p = k.pose_with_covariance.pose
        p.position.x, p.position.y, p.position.z = a.x, a.y, a.z
        p.orientation.z, p.orientation.w = math.sin(a.heading / 2), math.cos(a.heading / 2)
        k.twist_with_covariance.twist.linear.x = a.speed
        o.shape.dimensions.x, o.shape.dimensions.y = float(a.length), float(a.width)
        return o


def main():
    rclpy.init()
    node = SensorEmulator()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
