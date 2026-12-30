#!/usr/bin/env python3
"""Check a graph export (tools/export_graphs.py) and show how separable the attacks are.

Per bag (asserted): labels align with nodes, both ends of every edge lie in the edge's
tick, no self-loops, and at most 1 in 10^4 radiated messages without a label (the
recorder can drop one: d5_seed2_ghost_sybil_0.1 lost the label of ghost status 580 at
179.5 s; its neighbours 579 and 581 are labelled, so the node stays falsified).
Then, per attack: falsified share of nodes and the single features that best separate
falsified from genuine nodes (ROC AUC, 0.5 = chance; values below 0.5 are flipped).
A diagnostic of the export, not a detector: it shows which attacks are visible in one
node's own claims and which need the graph.

    ./dev.sh python3 tools/check_graphs.py [data/graphs]
"""
import json
import os
import re
import sys
from collections import defaultdict

import numpy as np


def auc(pos, neg):
    """ROC AUC of score `pos` vs `neg` (Mann-Whitney, ties averaged)."""
    if len(pos) == 0 or len(neg) == 0:
        return float("nan")
    s = np.concatenate([pos, neg])
    order = s.argsort(kind="mergesort")
    ranks = np.empty(len(s))
    ranks[order] = np.arange(1, len(s) + 1)
    _, inv, counts = np.unique(s, return_inverse=True, return_counts=True)
    sums = np.bincount(inv, ranks)
    ranks = (sums / counts)[inv]
    return (ranks[:len(pos)].sum() - len(pos) * (len(pos) + 1) / 2) / (len(pos) * len(neg))


def attack_of(name):
    """Bag name minus batch, seed and attacker fraction: d5_seed1_ghost_sybil_0.3 -> ghost_sybil."""
    rest = name.split("_", 2)[2] if name.count("_") >= 2 else name
    return re.sub(r"_?\d+\.\d+", "", rest)


def main():
    d = sys.argv[1] if len(sys.argv) > 1 else "data/graphs"
    man = json.load(open(os.path.join(d, "manifest.json")))
    F = man["features"]
    per_attack = defaultdict(lambda: {"x": [], "fake": []})
    splits = defaultdict(lambda: [0, 0, 0])
    unl = [0, 0]
    for name, info in sorted(man["bags"].items()):
        g = np.load(os.path.join(d, f"{name}.npz"))
        lab = np.load(os.path.join(d, f"{name}.labels.npz"))
        nt, src, dst, et = g["node_tick"], g["edge_src"], g["edge_dst"], g["edge_tick"]
        assert (lab["node_tick"] == nt).all() and (lab["node_id"] == g["node_id"]).all(), name
        assert (nt[src] == et).all() and (nt[dst] == et).all(), name
        assert not (src == dst).any(), name
        assert info["unlabelled"] <= 1e-4 * info["messages"], f"{name}: {info['unlabelled']} unlabelled messages"
        unl[0] += info["unlabelled"]
        unl[1] += info["messages"]
        fake = lab["n_falsified"] > 0
        a = attack_of(name)
        per_attack[a]["x"].append(g["x"])
        per_attack[a]["fake"].append(fake)
        s = splits[info["split"]]
        s[0] += 1
        s[1] += len(nt)
        s[2] += int(fake.sum())
    print(f"{len(man['bags'])} bags OK (alignment, edge ticks, no self-loops); "
          f"{unl[0]} of {unl[1]} messages unlabelled")
    for k, (b, n, f) in sorted(splits.items()):
        print(f"  {k:5} {b:3} bags  {n:8} nodes  {f:7} falsified ({100 * f / max(n, 1):.1f}%)")
    print("\nattack                 nodes   falsified  best single features (AUC)")
    for a, v in sorted(per_attack.items()):
        x, fake = np.concatenate(v["x"]), np.concatenate(v["fake"])
        if not fake.any():
            print(f"{a:20} {len(x):8}         0  (honest)")
            continue
        scores = []
        for i, f in enumerate(F):
            u = auc(x[fake, i], x[~fake, i])
            scores.append((max(u, 1 - u), f))
        top = ", ".join(f"{f} {u:.2f}" for u, f in sorted(scores, reverse=True)[:3])
        print(f"{a:20} {len(x):8} {int(fake.sum()):9}  {top}")


if __name__ == "__main__":
    main()
