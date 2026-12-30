#!/usr/bin/env python3
"""Step 5F: bags -> per-tick graphs for the misbehaviour detector (GNN), labels kept apart.

Every `tick` s, the graph holds what was on air in the last `window` s:

  nodes     one per CLAIMED sender id heard in the window (ghosts included), with the
            receiver-knowable features of cav_v2x.graph_features (claims + consistency)
  edges     type 0 "heard": receiver -> claimed sender, if some message claiming that
            sender reached the receiver: physical transmitter within `range` m of the
            receiver (ground truth, as the channel emulator does) and the receiver among
            the targets, if any. Receivers are the nodes that are real stations, so
            every station is a receiver as with channel receivers ["*"] (step 5E).
            type 1 "near": claimed positions within `near` m (undirected, both ways)
  labels    separate file, per node: messages, falsified messages (AttackLabel joined on
            sender, kind, msg_count, stamp, targets), attack type, ghost id, transmitted
            by an attacker station

Splits are by seed (whole runs), never by tick: --val-seeds / --test-seeds.

    ./dev.sh python3 tools/export_graphs.py bags/<bag> [...] --out data/graphs     (unpacked bags)
    tools/export_graphs.sh bags/d5_* bags/l5_* bags/s5_* bags/c5w_*                (zstd-archived bags)

Output per bag: <out>/<bag>.npz (graph) and <out>/<bag>.labels.npz; <out>/manifest.json.

shortcut: "heard" uses positions at the tick, not at each message (a station moves at
most ~17 m in a 1 s window against a 300 m range); and with loss 0 nothing is lost.
Rebuild from recorded inboxes if the channel ever drops messages.
"""
import argparse
import bisect
import json
import os
import re
from collections import Counter, defaultdict, deque

import numpy as np
import rosbag2_py
from rclpy.serialization import deserialize_message
from autoware_perception_msgs.msg import TrackedObjects
from cav_v2x_msgs.msg import AttackLabel, V2xTransmission

from cav_v2x.actors import KIND_GHOST, actor_from_tracked_object, split_station_id
from cav_v2x.graph_features import FEATURES, Intent, Status, node_features, proximity_pairs
from cav_v2x.lanemap import LaneMap

LABEL_FIELDS = ["n_msgs", "n_falsified", "attack_type", "ghost", "attacker_tx"]


def secs(t):
    return t.sec + t.nanosec * 1e-9


def read(uri):
    """(messages sorted by time on air, label queues by key, ground-truth tracks)."""
    r = rosbag2_py.SequentialReader()
    r.open(rosbag2_py.StorageOptions(uri=uri, storage_id="sqlite3"), rosbag2_py.ConverterOptions("cdr", "cdr"))
    r.set_filter(rosbag2_py.StorageFilter(topics=["/v2x/tx", "/v2x/ground_truth/labels", "/awsim/ground_truth/actors"]))
    msgs, labels, tracks = [], defaultdict(deque), defaultdict(list)
    while r.has_next():
        topic, data, t_ns = r.read_next()
        if topic == "/v2x/tx":
            msgs.append((t_ns * 1e-9, deserialize_message(data, V2xTransmission)))
        elif topic == "/v2x/ground_truth/labels":
            m = deserialize_message(data, AttackLabel)
            labels[(m.sender_id, m.kind, m.msg_count, round(secs(m.header.stamp), 6), tuple(m.targets))].append(
                (m.attack_type, m.transmitter_station_id))
        else:
            m = deserialize_message(data, TrackedObjects)
            t = secs(m.header.stamp)
            for o in m.objects:
                a = actor_from_tracked_object(o, t)
                tracks[a.station_id].append((t, a.x, a.y))
    msgs.sort(key=lambda x: x[0])
    return msgs, labels, tracks


def position(track, t, max_gap=0.5):
    if not track:
        return None
    k = bisect.bisect_left(track, (t,))
    best = min((track[i] for i in (k - 1, k) if 0 <= i < len(track)), key=lambda p: abs(p[0] - t))
    return best[1:] if abs(best[0] - t) <= max_gap else None


def export(uri, lm, a):
    msgs, label_q, tracks = read(uri)
    # One pass in time order: decode, join each message to its label (FIFO per key,
    # since a replay repeats the key of the message it copies).
    rows, unlabelled = [], 0
    for t_rx, tx in msgs:
        p = tx.status if tx.kind == V2xTransmission.STATUS else tx.intent
        key = (p.sender_id, tx.kind, p.msg_count, round(secs(p.header.stamp), 6), tuple(tx.targets))
        q = label_q.get(key)
        lab = q.popleft() if q else None
        unlabelled += lab is None
        if tx.kind == V2xTransmission.STATUS:
            s = p
            item = Status(t_rx, secs(s.header.stamp), s.msg_count, s.position.x, s.position.y, s.heading,
                          s.speed, s.acceleration, s.yaw_rate, s.length, s.width)
        else:
            i = p
            item = Intent(t_rx, secs(i.header.stamp), i.msg_count, secs(i.valid_until), i.speed_min, i.speed_max,
                          i.accel_min, i.accel_max, tuple(tx.targets))
        rows.append((t_rx, p.sender_id, tx.kind, item, tx.transmitter_station_id, tuple(tx.targets),
                     lab[0] if lab else 0))
    attackers = {r[4] for r in rows if r[6] != AttackLabel.GENUINE}

    G = defaultdict(list)       # graph arrays
    L = defaultdict(list)       # label arrays
    prev = {}                   # sender -> last status before the current window
    lo = hi = 0
    t_end = rows[-1][0] if rows else 0.0
    ticks = np.arange(rows[0][0] + a.window, t_end + 1e-9, a.tick) if rows else []
    for k, t in enumerate(ticks):
        while hi < len(rows) and rows[hi][0] <= t:
            hi += 1
        while lo < hi and rows[lo][0] <= t - a.window:
            if rows[lo][2] == V2xTransmission.STATUS:
                prev[rows[lo][1]] = rows[lo][3]
            lo += 1
        by = defaultdict(list)
        for row in rows[lo:hi]:
            by[row[1]].append(row)
        ids = sorted(by)
        index = {sid: n for n, sid in enumerate(ids)}
        base = len(G["node_id"])
        xy = []
        for sid in ids:
            sts = [r[3] for r in by[sid] if r[2] == V2xTransmission.STATUS]
            its = [r[3] for r in by[sid] if r[2] == V2xTransmission.INTENT]
            lane = None
            if sts:
                c = lm.candidates(sts[-1].x, sts[-1].y, sts[-1].heading)
                lane = c[0][0] if c else None
                xy.append((index[sid], sts[-1].x, sts[-1].y))
            G["x"].append(node_features(sts, its, prev.get(sid), lane))
            G["node_id"].append(sid)
            G["node_tick"].append(k)
            fake = [r[6] for r in by[sid] if r[6] != AttackLabel.GENUINE]
            L["n_msgs"].append(len(by[sid]))
            L["n_falsified"].append(len(fake))
            L["attack_type"].append(Counter(fake).most_common(1)[0][0] if fake else 0)
            L["ghost"].append(split_station_id(sid)[0] == KIND_GHOST)
            L["attacker_tx"].append(any(r[4] in attackers for r in by[sid]))

        edges = set()
        here = {sid: position(tracks.get(sid), t) for sid in ids}
        receivers = [sid for sid in ids if here[sid] is not None]
        for sid in ids:
            sources = {(r[4], r[5]) for r in by[sid]}
            for rx in receivers:
                if rx == sid:
                    continue
                for tr, targets in sources:
                    if tr == rx or (targets and rx not in targets):
                        continue
                    ptr = here.get(tr) if tr in here else position(tracks.get(tr), t)
                    if ptr is not None and np.hypot(ptr[0] - here[rx][0], ptr[1] - here[rx][1]) <= a.range:
                        edges.add((index[rx], index[sid], 0))
                        break
        if xy:
            arr = np.array([p[1:] for p in xy])
            for i, j in proximity_pairs(arr, a.near):
                edges.add((xy[i][0], xy[j][0], 1))
                edges.add((xy[j][0], xy[i][0], 1))
        for s, d, typ in sorted(edges):
            G["edge_src"].append(base + s)
            G["edge_dst"].append(base + d)
            G["edge_type"].append(typ)
            G["edge_tick"].append(k)

    name = os.path.basename(uri.rstrip("/"))
    graph = dict(tick_t=np.asarray(ticks, float), x=np.array(G["x"], np.float32).reshape(-1, len(FEATURES)),
                 node_id=np.array(G["node_id"], np.uint32), node_tick=np.array(G["node_tick"], np.int32),
                 edge_src=np.array(G["edge_src"], np.int64), edge_dst=np.array(G["edge_dst"], np.int64),
                 edge_type=np.array(G["edge_type"], np.int8), edge_tick=np.array(G["edge_tick"], np.int32))
    labels = {k: np.array(L[k], np.int32) for k in LABEL_FIELDS}
    np.savez_compressed(os.path.join(a.out, f"{name}.npz"), **graph)
    np.savez_compressed(os.path.join(a.out, f"{name}.labels.npz"), node_tick=graph["node_tick"],
                        node_id=graph["node_id"], **labels)
    n_ticks = max(len(ticks), 1)
    return dict(ticks=len(ticks), nodes=len(G["node_id"]), nodes_per_tick=len(G["node_id"]) / n_ticks,
                heard_edges=int(np.sum(graph["edge_type"] == 0)), near_edges=int(np.sum(graph["edge_type"] == 1)),
                messages=len(rows), unlabelled=unlabelled, falsified_nodes=int(np.sum(labels["n_falsified"] > 0)))


def describe(name, val, test):
    m = re.search(r"seed(\d+)", name)
    seed = int(m.group(1)) if m else None
    split = "test" if seed in test else "val" if seed in val else "train"
    return seed, split


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("bags", nargs="+")
    ap.add_argument("--out", default="data/graphs")
    ap.add_argument("--tick", type=float, default=0.5)
    ap.add_argument("--window", type=float, default=1.0)
    ap.add_argument("--range", type=float, default=300.0, help="channel range_m used in the runs")
    ap.add_argument("--near", type=float, default=30.0)
    ap.add_argument("--val-seeds", type=int, nargs="*", default=[3])
    ap.add_argument("--test-seeds", type=int, nargs="*", default=[4])
    a = ap.parse_args()
    os.makedirs(a.out, exist_ok=True)
    lm = LaneMap()
    man_path = os.path.join(a.out, "manifest.json")
    manifest = json.load(open(man_path)) if os.path.exists(man_path) else {"bags": {}}
    manifest.update(features=FEATURES, label_fields=LABEL_FIELDS, edge_types={"0": "heard", "1": "near"},
                    params=dict(tick=a.tick, window=a.window, range=a.range, near=a.near,
                                val_seeds=a.val_seeds, test_seeds=a.test_seeds))
    for uri in a.bags:
        uri = uri.rstrip("/")
        stats = export(uri, lm, a)
        name = os.path.basename(uri)
        seed, split = describe(name, a.val_seeds, a.test_seeds)
        manifest["bags"][name] = dict(seed=seed, split=split, **stats)
        print(f"{name:42} {split:5} ticks {stats['ticks']:4}  nodes/tick {stats['nodes_per_tick']:5.1f}  "
              f"heard {stats['heard_edges']:7}  near {stats['near_edges']:6}  falsified nodes {stats['falsified_nodes']:5}  "
              f"unlabelled msgs {stats['unlabelled']}", flush=True)
        json.dump(manifest, open(man_path, "w"), indent=1)


if __name__ == "__main__":
    main()
