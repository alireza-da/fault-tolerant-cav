#!/usr/bin/env python3
"""A stand-in for AWSIM: point-mass cars on the real lanelet map, to test several cav_app processes
in closed loop without Unity. It checks the software chain (fleet state -> cav_app -> command ->
motion -> V2X -> the other cav_apps); it is NOT a source of thesis results.

It publishes /clock, /awsim/ground_truth/actors and /cav/fleet/state like AWSIM does and applies
/cav/fleet/cmd. Pairs of CAVs start at equal distance from a conflict zone they share, so without a
decision they would meet in it. No signals, no car following.

    ROS_DOMAIN_ID=77 ./dev.sh python3 tools/mini_fleet_sim.py [--pairs 2] [--seconds 40] [--no-apps]

--silent makes the second car of each pair a silent human driven one that never brakes: without
--sensor the CAV cannot know of it and must run into it; with --sensor it must let it pass.
--no-apps drives everyone at a constant 8 m/s: the control case, which must produce conflicts.
PASS: every CAV was driven by its app, no pair was in its zone at once, every CAV crossed.
"""
import argparse
import json
import math
import os
import resource
import signal
import subprocess
import sys
import time

import rclpy
from autoware_perception_msgs.msg import ObjectClassification, TrackedObject, TrackedObjects
from rclpy.node import Node
from rosgraph_msgs.msg import Clock
from std_msgs.msg import String

from cav_v2x.fleet import COMMAND_TOPIC, FLEET_TOPIC
from cav_v2x.lanemap import LaneMap, TrackedPath, conflict_zones
from cav_v2x.obu_emulator import V2X_QOS, to_time
from cav_v2x.tracking import RouteLine

DT, LENGTH, WIDTH, V0, APPROACH = 0.05, 4.5, 1.9, 8.0, 45.0


class Car:
    def __init__(self, lm, npc, lanes, arc, zone):
        self.id, self.lanes, self.arc, self.zone = npc, lanes, arc, zone       # zone: (in, out) on this route
        self.v, self.a, self.cmd = V0, 0.0, None
        self.line = RouteLine(lm, lanes)
        self.ends = []
        s = 0.0
        for l in lanes:
            s += lm.lanes[l].length
            self.ends.append(s)

    def step(self):
        a = self.cmd["accel"] if self.cmd and not self.cmd["release"] else 0.0
        v = max(0.0, self.v + a * DT)
        self.a, self.v = (v - self.v) / DT, v
        self.arc = min(self.arc + v * DT, self.line.length - 6.0)

    def in_zone(self):
        return self.arc + LENGTH / 2 > self.zone[0] and self.arc - LENGTH / 2 < self.zone[1]

    def ahead(self):
        front = self.arc + LENGTH / 2
        return [l for l, e in zip(self.lanes, self.ends) if e > front]

    def message(self):
        (x, y), (x2, y2) = self.line.point_at(self.arc), self.line.point_at(self.arc + 0.5)
        yaw = math.atan2(y2 - y, x2 - x)
        o = TrackedObject()
        o.object_id.uuid[0] = 2
        o.object_id.uuid[12:16] = list(self.id.to_bytes(4, "big"))
        o.classification = [ObjectClassification(label=ObjectClassification.CAR, probability=1.0)]
        k = o.kinematics
        k.pose_with_covariance.pose.position.x, k.pose_with_covariance.pose.position.y = x, y
        k.pose_with_covariance.pose.orientation.z = math.sin(yaw / 2)
        k.pose_with_covariance.pose.orientation.w = math.cos(yaw / 2)
        k.twist_with_covariance.twist.linear.x = self.v
        k.acceleration_with_covariance.accel.linear.x = self.a
        o.shape.dimensions.x, o.shape.dimensions.y, o.shape.dimensions.z = LENGTH, WIDTH, 1.5
        return o


def route_through(lm, lane, back=60.0, forward=150.0):
    """A lane sequence through `lane` with `back` m before it and `forward` m after, or None."""
    preds = {}
    for l in lm.lanes.values():
        for n in l.following:
            preds.setdefault(n, []).append(l.id)
    seq, s = [lane], 0.0
    while s < back:
        p = [l for l in preds.get(seq[0], []) if l not in seq]
        if not p:
            return None
        seq.insert(0, p[0])
        s += lm.lanes[p[0]].length
    s = 0.0
    while s < forward:
        n = [l for l in lm.lanes[seq[-1]].following if l not in seq]
        if not n:
            return None
        seq.append(n[0])
        s += lm.lanes[n[0]].length
    return seq


def make_pairs(lm, count):
    """Pairs of crossing (not diverging or merging) routes, far from each other, equally far from their zone."""
    cars, centres = [], []
    for a in sorted(lm.lanes):
        for b in sorted(lm.lanes[a].conflicting):
            if b < a or len(cars) >= 2 * count:
                continue
            la, lb = lm.lanes[a], lm.lanes[b]
            if set(la.following) & set(lb.following) or any(a in l.following and b in l.following for l in lm.lanes.values()):
                continue
            ra, rb = route_through(lm, a), route_through(lm, b)
            if not ra or not rb or set(ra) & set(rb):
                continue
            pa, pb = (TrackedPath(r, [sum(lm.lanes[x].length for x in r[:i]) for i in range(len(r))]) for r in (ra, rb))
            zones = conflict_zones(lm, pa, pb)
            here = la.center[len(la.center) // 2]
            if len(zones) != 1 or any(math.dist(here, c) < 350 for c in centres):      # beyond V2X range of each other
                continue
            z = zones[0]
            if min(z.a_in, z.b_in) < APPROACH + LENGTH:
                continue
            centres.append(here)
            for r, zone in ((ra, (z.a_in, z.a_out)), (rb, (z.b_in, z.b_out))):
                cars.append(Car(lm, 10 + len(cars), r, zone[0] - APPROACH - LENGTH / 2, zone))
    return cars


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--pairs", type=int, default=2)
    ap.add_argument("--seconds", type=float, default=40.0)
    ap.add_argument("--no-apps", action="store_true")
    ap.add_argument("--silent", action="store_true", help="the second car of each pair is human driven, silent, constant speed")
    ap.add_argument("--from-rest", action="store_true", help="start standing still, as after a red light")
    ap.add_argument("--no-creep", action="store_true")
    ap.add_argument("--sensor", action="store_true", help="give the CAVs the on-board sensor")
    args = ap.parse_args()
    if os.environ.get("ROS_DOMAIN_ID", "0") == "0":
        sys.exit("set ROS_DOMAIN_ID to something other than AWSIM's 0")

    cars = make_pairs(LaneMap(), args.pairs)
    print(f"{len(cars)} cars; lanes at the zones: {[c.lanes for c in cars]}")
    if args.from_rest:
        for c in cars:
            c.v = 0.0
    cavs = cars[::2] if args.silent else cars
    rclpy.init()
    node = Node("mini_fleet_sim")
    clock = node.create_publisher(Clock, "/clock", 10)
    actors = node.create_publisher(TrackedObjects, "/awsim/ground_truth/actors", V2X_QOS)
    fleet = node.create_publisher(String, FLEET_TOPIC, V2X_QOS)
    by_id = {c.id: c for c in cars}
    seen, actions = set(), {}

    def on_cmd(m):
        c = json.loads(m.data)
        by_id[c["id"]].cmd = c
        seen.add(c["id"])

    def on_decision(m):
        d = json.loads(m.data)
        if d.get("pairs"):
            actions.setdefault(d["me"], []).append(d["action"])
    node.create_subscription(String, COMMAND_TOPIC, on_cmd, V2X_QOS)
    procs = []
    if not args.no_apps:
        def start(module, name, *params):
            procs.append(subprocess.Popen(
                ["python3", "-m", f"cav_v2x.{module}", "--ros-args", "-r", f"__node:={name}", "-p", "use_sim_time:=true",
                 *[x for p in params for x in ("-p", p)]], stdout=subprocess.DEVNULL))
        start("obu_emulator", "obu_emulator", f"silent_fraction:={float(args.silent)}")                    # straight to /v2x/tx: no injector
        start("channel_emulator", "channel_emulator", 'receivers:=["*"]')
        if args.sensor:
            start("sensor_emulator", "sensor_emulator")
        for k in range(len(cavs)):
            start("cav_app", f"cav_app{k}", f"use_sensor:={str(args.sensor).lower()}",
                  f"creep:={str(not args.no_creep).lower()}", f"slot:={k}", f"decision_topic:=/cav/slot{k}/decision")
            node.create_subscription(String, f"/cav/slot{k}/decision", on_decision, V2X_QOS)

    t, conflicts, n = 100.0, {}, 0
    crossed = {}
    began, wall = None, time.monotonic()
    while began is None or t - began < args.seconds:
        if any(p.poll() is not None for p in procs):
            print("a node died")
            break
        # Cars wait (frozen) until every app has sent a command.
        if began is None and (args.no_apps or len(seen) == len(cavs)):
            began, wall = t, time.monotonic()
        if began is None and time.monotonic() - wall > 60:
            print(f"only {len(seen)} of {len(cavs)} apps answered")
            break
        t += DT
        n += 1
        clock.publish(Clock(clock=to_time(t)))
        msg = TrackedObjects()
        msg.header.stamp, msg.header.frame_id = to_time(t), "map"
        msg.objects = [c.message() for c in cars]
        actors.publish(msg)
        if n % 4 == 0:
            fleet.publish(String(data=json.dumps({"cavs": [
                {"slot": k, "id": c.id, "on": c.cmd is not None, "lanes": c.ahead()} for k, c in enumerate(cavs)]})))
        end = time.monotonic() + DT                              # real time, as in AWSIM
        while time.monotonic() < end:
            rclpy.spin_once(node, timeout_sec=max(0.0, end - time.monotonic()))
        if began is not None:
            for c in cars:
                c.step()
                if c.arc - LENGTH / 2 > c.zone[1]:
                    crossed.setdefault(c.id, t - began)
            for a, b in zip(cars[::2], cars[1::2]):
                if a.in_zone() and b.in_zone():
                    conflicts[(a.id, b.id)] = conflicts.get((a.id, b.id), 0.0) + DT
    for p in procs:
        p.send_signal(signal.SIGINT)
    for p in procs:
        p.wait(20)
    if procs:
        u = resource.getrusage(resource.RUSAGE_CHILDREN)
        print(f"CPU of all {len(procs)} nodes incl. startup: {u.ru_utime + u.ru_stime:.0f} s over {t - 100.0:.0f} s; "
              f"largest node {u.ru_maxrss / 1024:.0f} MB")
    for who, acts in sorted(actions.items()):
        print(f"  {who}: " + ", ".join(f"{a} {acts.count(a)}" for a in sorted(set(acts))))
    print(f"crossed (s): { {f'npc{k}': round(v, 1) for k, v in crossed.items()} }")
    print(f"both in the zone (s): { {f'npc{a}/npc{b}': round(v, 2) for (a, b), v in conflicts.items()} }")
    ok = bool(cars) and not conflicts and len(crossed) == len(cars) and (args.no_apps or len(seen) == len(cavs))
    print(f"RESULT: {'PASS' if ok else 'FAIL'}")
    sys.exit(not ok)


if __name__ == "__main__":
    main()
