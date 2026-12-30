#!/usr/bin/env python3
"""Mixed traffic: judge every self driving car (the ego and the CavFleet cars) against ground truth,
only for the time its app was driving it (tools/check_closed_loop.py judges the ego's route).

    ./dev.sh python3 tools/check_fleet.py bags/<bag> ... [--silent-seed 0 --silent 0.3]

Per car: time driven, distance, longest standstill, interactions entered while driving, conflicts (both bodies in a
shared zone at once), smallest post-encroachment time (PET), ticks whose command
came from a falsified sender (fakeT), actions. Then the closest passes.
PASS: no conflict of a driven car. Standstills are reported, not judged: red lights and queues are normal.
"""
import argparse
import json
import math
import sys
from collections import Counter, defaultdict

import rosbag2_py
from rclpy.serialization import deserialize_message
from std_msgs.msg import String

from cav_v2x.actors import parse_station_name, station_name
from cav_v2x.fleet import is_silent
from cav_v2x.lanemap import LaneMap
import check_closed_loop
from check_closed_loop import binding, interactions, read_bag, read_fakes

# Every car is judged against the same tracks: match each track to lanes once, not once per car.
_track_paths, _paths = check_closed_loop.track_paths, {}


def _cached_paths(lm, track):
    if id(track) not in _paths:
        _paths[id(track)] = (track, _track_paths(lm, track))     # keeps the track alive, so its id stays unique
    return _paths[id(track)][1]


check_closed_loop.track_paths = _cached_paths


def read_fleet_decisions(uri):
    r = rosbag2_py.SequentialReader()
    r.open(rosbag2_py.StorageOptions(uri=uri, storage_id="sqlite3"), rosbag2_py.ConverterOptions("cdr", "cdr"))
    r.set_filter(rosbag2_py.StorageFilter(topics=[t.name for t in r.get_all_topics_and_types() if t.name.endswith("/decision")]))
    out = defaultdict(list)
    while r.has_next():
        d = json.loads(deserialize_message(r.read_next()[1], String).data)
        out[d["me"]].append(d)
    return out


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("bags", nargs="+")
    ap.add_argument("--silent", type=float, default=0.0)
    ap.add_argument("--silent-seed", type=int, default=0)
    args = ap.parse_args()
    lm, bad = LaneMap(), 0
    for uri in args.bags:
        tracks, lengths, _ = read_bag(uri)
        dec = read_fleet_decisions(uri)
        drives = {parse_station_name(m) for m in dec}
        attackers, fake_ids = read_fakes(uri)
        fake_names = {station_name(s) for s in fake_ids}
        kind = lambda n: ("self driving" if parse_station_name(n) in drives else
                          "silent" if is_silent(parse_station_name(n), args.silent, args.silent_seed) else "human") \
            + (", attacker" if parse_station_name(n) in attackers else "")
        at = defaultdict(set)
        for s, tr in tracks.items():
            for p in tr:
                at[round(p[0], 2)].add(s)
        mix = [Counter(kind(station_name(s)).split(",")[0] for s in ss) for ss in at.values()]
        share = {k: sum(m[k] for m in mix) / len(mix) for k in ("self driving", "human", "silent")}
        size = sum(share.values())
        print(f"\n{uri}\non the road on average {size:.1f} vehicles: "
              + ", ".join(f"{v:.1f} {'human sending' if k == 'human' else k}" for k, v in share.items())
              + f" ({100 * share['self driving'] / size:.0f}% self driving); attackers in the run: {len(attackers)}")
        close, total = [], 0
        print(f"{'car':>6} {'driven s':>8} {'dist m':>6} {'stand s':>7} {'inter':>5} {'confl':>5} {'minPET':>6} {'fakeT':>5}  actions")
        for me, ds in sorted(dec.items(), key=lambda kv: kv[1][0]["t"]):
            sid, t0, t1 = parse_station_name(me), ds[0]["t"], ds[-1]["t"]
            tr = [p for p in tracks.get(sid, []) if t0 <= p[0] <= t1]
            dist = sum(math.dist(a[1:3], b[1:3]) for a, b in zip(tr, tr[1:]))
            longest, start = 0.0, None
            for t, _, _, _, v in tr:
                start = (t if start is None else start) if v < 0.1 else None
                longest = max(longest, t - start if start is not None else 0.0)
            it = [x for x in interactions(lm, tracks, lengths, sid) if t0 <= x["t"] <= t1]
            conf = [x for x in it if x["first"] == "conflict"]
            bad += len(conf)
            total += len(it)
            close += [(x["pet"], me, x) for x in it]
            fake = sum((b := binding(d)) is not None and b["sender"] in fake_names for d in ds)
            pet = min((x["pet"] for x in it if x["first"] != "conflict"), default=math.inf)
            print(f"{me:>6} {t1 - t0:>8.0f} {dist:>6.0f} {longest:>7.1f} {len(it):>5} {len(conf):>5} {pet:>6.2f} {fake:>5}  "
                  + ", ".join(f"{a} {n}" for a, n in Counter(d['action'] for d in ds).most_common()))
        print(f"interactions {total}; closest:")
        for pet, me, x in sorted(close, key=lambda c: c[0])[:5]:
            print(f"   PET {pet:.2f} s, {me} / {x['remote']} ({kind(x['remote'])}) lanes {x['lanes']} at t={x['t']:.1f}, "
                  f"centres {x['dmin']:.1f} m apart")
    print(f"\nRESULT: {'PASS' if not bad else 'FAIL'} ({bad} conflicts of self driving cars)")
    sys.exit(bool(bad))


if __name__ == "__main__":
    main()
