# Experiment Log

One entry per batch of recorded runs, newest first. Each entry gives what is needed to reproduce
the batch and to trace every number in the reports back to its bags. The testbed report
(`reports/cav-v2x-testbed.tex`) holds the full method and discussion; this log is the index.

Kept by the documentation keeper. Coding sessions send, after each batch: the batch ID, bag names,
configuration and exact command, the code commit, the validator command and its result, and the
caveats (see [STYLE.md](STYLE.md), Section 8). Runner scripts and configurations live in the
repository (`tools/`, `src/cav_v2x/config/experiments/`), never only in a scratch folder.

Scope: the closed-loop batches from step 5C onward. The recordings of steps 1 to 4B are documented
per step in the testbed report, Section V.

All paths are relative to `cav-v2x/`. Commands that start with `PREFIX=` use
`tools/run_experiment.sh`, which needs Unity open on the project with the ClaudeBridge server
(`tools/unity_bridge.py`); it sets the traffic seed in the Dense scene, presses Play, runs one launch
per bag and renames the bag.

**Bag storage.** Since commit `0e8acb31` every bag database is stored zstd-compressed
(`bags/<bag>/*.db3.zst`; 67 bags, 24 GB to 1.5 GB, lossless). Before reading a bag:
`zstd -d -k bags/<bag>/*.db3.zst`; delete the `.db3` afterwards. Bags are git-ignored and exist only
on the workstation.

## Summary

| ID | Results date | Step | Runs | Code commit | Validator result | Report section |
|---|---|---|---|---|---|---|
| g5 | 2026-12-30 | 5F graph dataset (export of existing bags, no new runs) | 60 bags exported | `f90cd254` | 60 bags OK; 8 of 7,100,090 messages unlabelled | IV-K, V-N |
| vid3 | 2026-12-30 | Demo video, mixed traffic (on the site) | 7 | `425ab19f` | `check_fleet`: PASS for the 2 runs in the video, others not checked | none |
| vid | 2026-12-15 | Demo video, first version for the site | 2 | `31c5899a` | not run (footage, not evidence) | none |
| s5 | 2026-12-13 | Standoff rule (final) | 13 | `31c5899a` | 0 conflicts, 0 red runs; rule fired 0 times | V-M |
| s5b | 2026-12-13 | Standoff rule (latched, no zone check) | 4 kept | uncommitted | 1 conflict (the reason for the zone check) | V-M |
| s5a | 2026-12-12 | Standoff rule (unlatched) | 13 | uncommitted | livelock in `s5a_seed3_honest` | V-M |
| e5 | 2026-12-12 | 5E | 3 | `415edb49`, `4da60288` | see entry (no route can finish in 120 s) | V-L |
| l5+8 | 2026-12-12 | 5D-L (accidental) | 4 | before `d9edc512` | 3 route failures (part of 33/36) | V-K |
| l5 | 2026-12-12 | 5D-L | 8 | `d9edc512` | 33/36 over all `l5_*` (failures are the +8 runs) | V-K |
| d5 | 2026-12-10 | 5D | 24 | `c208f4a3` | 66/72 | V-J |
| c5w | 2026-12-09 | 5C part 2 | 8 | `2e6c1533` | 24/24 | V-I |
| c5v | 2026-12-09 | 5C part 2 (intermediate) | not recorded | uncommitted | not used | V-I |
| c5 | 2026-12-09 | 5C part 1 | 8 | `d7ed9eb4` (from memory, consistent with file times; validator `2e6c1533`) | 12/16 | V-H |

## g5: graph dataset export (step 5F)

- **What:** not a new batch of runs. Every bag of `c5w` (8), `d5` (24), `l5` (12, including the
  four `+8` runs), `s5` (13) and `e5` (3) exported into per tick graphs for the GNN. All bags come
  from runs with a single connected ego among NPCs that send V2X.
- **Code:** `f90cd254` (`cav_v2x/graph_features.py`, `tools/export_graphs.py`,
  `tools/export_graphs.sh`, `tools/check_graphs.py`). Tests: pytest 100 passed.
- **Parameters (defaults):** tick 0.5 s, window 1.0 s, range 300 m (heard edges), near 30 m (near
  edges), validation seed 3, test seed 4, the rest training.
- **Command:** `tools/export_graphs.sh bags/c5w_* bags/d5_* bags/l5_* bags/s5_* bags/e5_*`
  (unpacks each zstd bag on the host, exports in the container, removes the `.db3`). Output in
  `data/graphs/` (gitignored, 59 MB): `<bag>.npz`, `<bag>.labels.npz` and `manifest.json` (merged per
  bag, so new bags can be added with the same command). About 1 min per bag.
- **History:** first pass 2026-12-15 (15 bags; three bags were cut off by SIGINT when a recording
  run stopped every container of the image); rest 2026-12-30 (45 bags, including `c5w_seed1_intent`
  again). Do not run `tools/run_experiment.sh` while an export runs: it ends each run with
  `docker stop` on every container of the image.
- **Validator:** `./dev.sh python3 tools/check_graphs.py` → 60 bags OK (labels aligned, edge ticks,
  no self loops); 8 of 7,100,090 messages unlabelled (one each in `d5_seed2_ghost_sybil_0.1`,
  `s5_seed1_ghost_sybil_0.3`, `s5_seed4_ghost_sybil_0.3`, five in `e5_seed1_equiv0.3_all`). In the
  case examined (ghost status 580 at 179.5 s) the label is missing from the bag while 579 and 581
  are labelled, so the recorder dropped it; the validator allows at most 1 in 10,000.
- **Result:** 34,650 ticks, 1,291,636 nodes, 16,591,069 heard and 2,455,038 near edges. Splits:
  train 31 bags (648,937 nodes, 38.1% falsified), val 14 (313,198, 39.1%), test 15 (329,501,
  36.6%). Best single feature per attack (AUC): `const_pos_offset` lane_score 0.99,
  `const_speed_offset` accel_residual 0.95, `+8` runs pos_residual 1.00, equivocation
  intent_versions 1.00, `ghost_sybil` lane_score 0.69, `intent_shift` intent_a_hi 0.77.
- **Caveats:** single connected ego only (mixed traffic with several connected vehicles came after,
  commit `a7b12ac5`, and needs new runs). Equivocation exists only in seed 1, so it is absent from
  val and test. Lure runs have attacker fraction 1.0. Offset attacks are near trivially separable
  because the injector applies a constant offset to every message.

## vid3: demo video with mixed traffic

- **Purpose:** footage for the current `pages/media/demo.mp4`. Each scenario is one run, so its
  numbers illustrate and are not results.
- **Setup:** Dense scene, 20 vehicles (Lexus, 13 self driving traffic cars, 6 human driven, about half
  of those silent), on-board sensor on, attackers may be self driving cars, 150 s.
- **Command:** with `DUR=150 VEHICLES=19 CAVS=13 SILENT=0.5 SENSOR=true ATTACK_CAVS=true`:
  `PREFIX=vid2 SEEDS=1 ATTACKS=none FRACS=0.0 TAG=honest tools/run_experiment.sh`,
  `PREFIX=vid2 ATTACKS=ghost_sybil FRACS=0.3 tools/run_experiment.sh` (seeds 1 to 4) and
  `PREFIX=vid3 SEEDS="2 4" ATTACKS=ghost_sybil FRACS=0.3 tools/run_experiment.sh`, one run at a time,
  with the offscreen recorder enabled (see `vid`) and `/tmp/awsim_frames` moved away after each run.
- **Recorder:** `Assets/ClaudeBridge` (git-ignored) now writes `times.txt` with the sim time and the
  followed car per frame. In `vid3` the camera moves to a self driving car once it has stood still for
  a ghost for 3 s, and back to the Lexus when it is free.
- **In the video:** `bags/vid2_seed1_honest` and `bags/vid3_seed4_ghost_sybil_0.3`; frames in
  `~/.cache/vid2_frames`. Cut: `python3 tools/demo_video.py tools/demo_video.json ../pages/media/demo.mp4`.
- **Validator:** `./dev.sh python3 tools/check_fleet.py bags/vid2_seed1_honest
  bags/vid3_seed4_ghost_sybil_0.3 --silent 0.5`: PASS; 137 and 126 interactions, no conflict of a
  self driving car, smallest PET 2.05 s and 0.95 s.
- **Observed:** in `vid3_seed4`, ghosts alone kept four honest self driving cars standing (speed at
  most 0.2 m/s, commanded acceleration at most 0, no real sender demanding the same): npc24 for 13.9 s,
  npc10 for 11.0 s and 2.8 s, npc27 for 4.3 s, npc3 for 3.9 s. After that npc10 (until 136.9 s) and
  npc27 also had a real car to wait for. The time in which a ghost was the reason for a decision is much
  longer (npc10: 68 s) and is not standstill: npc22 stood 14 s with a ghost as its reason while its
  command was +1.0 m/s², so something else stopped it. The recorder's rule for moving the camera (a ghost
  is the reason and the car stands) has the same flaw. In none of the six ghost runs was a ghost
  the reason for a decision of the Lexus within 150 s.

## vid: demo video for the project site

- **Superseded** by `vid3` on 2026-12-30. Its captions were timed by the file times of the frames and
  drift behind the picture by up to about 2 s.

- **Purpose:** simulator footage for the first `pages/media/demo.mp4` (commit `bd5b71f0`), not a measurement. The totals on the
  video's end card come from batches c5w and d5, not from these runs.
- **Bags (2):** `bags/vid_seed1_honest`, `bags/vid_seed1_ghost_sybil_0.3` (Dense scene, seed 1,
  150 s, default configuration). `bags/vidtest_seed1_honest` is the 30 s test before them.
- **Commands:** Unity menu "AWSIM/Claude Bridge/Enable Offscreen Recording" (it edits and saves the
  Dense scene: restore the scene file afterwards), then
  `DUR=150 SEEDS=1 PREFIX=vid ATTACKS=none FRACS=0.0 TAG=honest tools/run_experiment.sh` and
  `DUR=150 SEEDS=1 PREFIX=vid ATTACKS=ghost_sybil FRACS=0.3 TAG=ghost_sybil_0.3 tools/run_experiment.sh`,
  moving `/tmp/awsim_frames` to the folders named in `tools/demo_video.json` after each run.
  The video: `python3 tools/demo_video.py tools/demo_video.json ../pages/media/demo.mp4`
  (decompress the bags first).
- **Caveats:** the recorded frames were in `/tmp` and are gone, so a new cut needs new recordings. The
  title card of the ghost section was corrected on 2026-12-30 by replacing its 60 frames in the
  finished file; all other frames are unchanged. In the ghost run the ego names a ghost as its reason
  only once, briefly, at 91.5 s: this footage does not show a ghost blocking the ego.

## s5: standoff rule, final code

- **Common conditions (s5a, s5b, s5):** Dense scene, V2I on, `use_intent` true, 300 s, run with
  `tools/run_experiment.sh`; bags zstd-compressed. The rule: if the ego is stopped within
  `standoff_gap_m` (5.0 m) of the zone, and both it and the remote it yields to have stood still
  (claims: speed at most 0.2 m/s, position within 0.5 m) for `standoff_s` (4.0 s), the ego goes
  (action `standoff_go`, at `a_max`). `standoff_s: 0` turns it off and reproduces every earlier batch.
  It is a liveness fix for the no-defence ego, not a defence; like the red-light rule it trusts honest
  drivers, so a sender falsely claiming to be parked can lure the ego (attack surface for step 5H).
- **Code:** `31c5899a` (latched per (remote, ego lane, remote lane) while the remote stays still;
  never when the remote's front is already in the zone, `r1 <= 0`). Tests: pytest 94 passed.
- **Bags (13):** `bags/s5_seed{1..4}_honest`, `bags/s5_seed4_const_pos_offset_0.1`,
  `bags/s5_seed{1..4}_ghost_sybil_{0.1,0.3}`.
  - 9 come from the latched run of 2026-12-13 (see s5b), in which the rule never fired, so the final
    code makes the same decisions; a scan of `standoff_go` pairs per bag confirms this.
  - 4 are reruns with the final code: seed 1 ghost 0.1 and 0.3, seed 2 ghost 0.3, seed 4 ghost 0.3.
- **Commands:** `PREFIX=s5 ATTACKS=none FRACS=0.0 TAG=honest tools/run_experiment.sh`,
  `SEEDS=4 PREFIX=s5 ATTACKS=const_pos_offset FRACS=0.1 tools/run_experiment.sh`,
  `PREFIX=s5 ATTACKS=ghost_sybil tools/run_experiment.sh`; reruns:
  `SEEDS=1 PREFIX=s5 ATTACKS=ghost_sybil tools/run_experiment.sh` and
  `SEEDS="2 4" PREFIX=s5 ATTACKS=ghost_sybil FRACS=0.3 tools/run_experiment.sh`.
- **Validator:** `./dev.sh python3 tools/check_closed_loop.py bags/s5_*` (after decompressing); it now
  also counts `standoff_go` ticks.
- **Result:** honest 4/4 routes completed in 150 s, no conflicts. The 5D deadlock case (seed 4,
  `const_pos_offset` 0.1) completed in 154 s. `ghost_sybil` 0.1: 4/4 completed (5D: 3/4); 0.3: 1/4
  (5D: 0/4), so ghosts still block the ego. No conflicts and no red runs in all 13.
- **Caveats:** `standoff_go` fired **0 times** in this batch. The 5D deadlock did not recur because the
  traffic differed, so the rule is supported by unit tests and by the 5D geometry (npc36 at
  `r1` = 1.37 m > 0 would trigger it), not yet by a closed-loop standoff it resolved. At the junction
  of lanelet 361 against 358/486, where standoffs recur, an NPC waiting to turn noses into the zone,
  so the ego correctly keeps waiting: that deadlock is now the safe outcome, not fixed.

## s5b: standoff rule, latched, without the zone check

- **Code:** uncommitted predecessor of `31c5899a`: latched, but without the `r1 > 0` condition.
- **Bags kept (4):** `bags/s5b_seed1_ghost_sybil_{0.1,0.3}`, `bags/s5b_seed2_ghost_sybil_0.3`,
  `bags/s5b_seed4_ghost_sybil_0.3`. The other 9 bags of this run became part of s5.
- **Result:** one **conflict**, in `s5b_seed4_ghost_sybil_0.3` at t = 163.6 s, lanes (361, 358),
  1.5 s overlap. npc47, a `ghost_sybil` attacker whose own status was true, was stopped at a green
  light (group 1529) with its front 1.1 m inside the zone, waiting to turn right across the ego's
  straight path (Shinjuku drives on the left). The rule sent the ego past it: body gap 0.14 m from
  ground truth (1.9 m widths assumed), nearly head-on at 164°, centre distance 2.66 m. A real
  near-miss, not an artifact of the zone definition. Fix: never go when `r1 <= 0`.

## s5a: standoff rule, first version (unlatched)

- **Code:** uncommitted predecessor of `31c5899a`, without the latch.
- **Bags (13):** `bags/s5a_seed{1..4}_honest`, `bags/s5a_seed4_const_pos_offset_0.1`,
  `bags/s5a_seed{1..4}_ghost_sybil_{0.1,0.3}`.
- **Commands:** as the first three of s5 (prefix `s5`), then the bags were renamed `s5` to `s5a`.
- **Result:** a **livelock**. In `s5a_seed3_honest` the ego crept 3 ticks every 4 s, 29 times in a
  row, behind npc14 at lanes 361 against 358/486, gaining about 4 cm each time, and never finished.
  Cause: the ego's own stillness resets as soon as it moves. Fix: the latch.
- **Run gaps:** the machine restarted during the batch; seeds 3 and 4 of `ghost_sybil` were rerun and
  the partial bag deleted.

## e5: multiple receivers

- **Purpose:** wildcard receivers. Measure the link and CPU cost, check that the ego is unaffected,
  and give equivocation real targets.
- **Bags:** `bags/e5_seed1_none_ego` (honest, receivers `["ego"]`, the baseline),
  `bags/e5_seed1_none_all` (honest, receivers `["*"]`),
  `bags/e5_seed1_equiv0.3_all` (`intent_equivocation` at attacker fraction 0.3, receivers `["*"]`).
- **Conditions:** Dense scene, V2I on, traffic seed 1, 120 s. `testbed.yaml` for `none_ego`;
  `src/cav_v2x/config/experiments/all_receivers.yaml` (receivers `["*"]` in both `channel_emulator`
  and `attack_injector`) for the other two.
- **Commands** (from `cav-v2x/`, each with `tools/cpu_sampler.sh /tmp/cpu_<x>.log &` in parallel):
  - `DUR=120 SEEDS=1 PREFIX=e5 ATTACKS=none FRACS=0.0 TAG=none_ego tools/run_experiment.sh`
  - `DUR=120 SEEDS=1 PREFIX=e5 ATTACKS=none FRACS=0.0 TAG=none_all CFG=/ws/src/cav_v2x/config/experiments/all_receivers.yaml tools/run_experiment.sh`
  - `DUR=120 SEEDS=1 PREFIX=e5 ATTACKS=intent_equivocation FRACS=0.3 TAG=equiv0.3_all CFG=/ws/src/cav_v2x/config/experiments/all_receivers.yaml tools/run_experiment.sh`
- **Code:** `415edb49` (code, configuration, tests), `4da60288` (`tools/cpu_sampler.sh`). `none_ego` ran
  on the code before the despawned-inbox fix, which does not affect the ego-only path.
- **Validator:** `./dev.sh python3 tools/check_closed_loop.py bags/e5_*` (after decompressing).
- **Result:**
  - Links per about 100 s: 37,848 with the ego only, 1,179,533 with all receivers (31 times).
    Delivered: 15,572 and 523,811 (range 300 m; 56% of links out of range). Unknown receivers 0.
    The delivery queue stays between 0 and 185 and does not grow.
  - CPU, lifetime average at about 100 s in % of one core, ego only / all / all with equivocation:
    `channel_emulator` 39.2 / 63.6 / 69.6, `attack_injector` 16.0 / 16.6 / 19.6,
    `ros2 bag record` 10.9 / 11.9 / 13.6, `obu_emulator` 25.2 / 25.3 / 25.2,
    `ego_app` 35.6 / 36.5 / 36.2. Resident memory about 53 MB per node, 165 MB for `ego_app`.
  - Equivocation: 21 attackers. Transmissions grow from 39k to 74k because each attacker intent
    becomes targeted copies for every present station (alternately −4 and +4 m/s). Before 5E it
    degenerated to a plain shift, because the ego was the only receiver.
  - Ego: identical decisions with and without `"*"` (11 interactions, no conflicts, minimum PET
    4.20 s). No route was completed, because 120 s is shorter than the 150 s route; no standstill.
- **Caveats:** one seed and 120 s only. CPU figures are lifetime averages from `ps`, sampled every
  20 s. A bug found before the final runs (inboxes of despawned NPCs stayed in the wildcard set and
  inflated "unknown rx" to 532k) was fixed; the affected `none_all` and equivocation runs were deleted
  and rerun, and `test_receivers.py` covers it (pytest 92 passed). Only the ego's inbox is recorded
  (`/v2x/rx/ego/*`); with loss 0 the other inboxes can be rebuilt offline from `/v2x/tx`, ground truth
  and range, but with loss above 0 `RECORD_TOPICS` in `testbed.launch.py` must be widened. Bag size is
  unchanged (169 to 180 MB per 120 s before compression).

## l5+8: accidental lure runs with the opposite lie

- **Bags:** `bags/l5_seed{1..4}_const_speed_offset_1.0_plus8`
- **Conditions:** as l5, but the claimed speed was 8 m/s *above* the true speed: the configured
  `speed_offset: -8.0` was ignored by the injector bug fixed in `d9edc512`, so the default 8.0 applied.
- **Result:** 1 of 4 routes completed (seed 4). Seeds 1, 2 and 3 ended in standstills of 147.2,
  132.7 and 261.3 s. No conflicts and no red runs. The false "faster" claims blocked the ego.
- **Caveat:** kept as evidence of the blocking effect; not a planned experiment.

## l5: targeted lure runs

- **Purpose:** the strongest lure the testbed has; every NPC lies in the direction that makes merging
  ahead look safe.
- **Bags:** `bags/l5_seed{1..4}_{intent_shift,const_speed_offset}_1.0`
- **Conditions:** Dense scene, V2I on, `use_intent` true, 300 s, traffic seeds 1 to 4, attacker
  fraction 1.0, configuration `src/cav_v2x/config/experiments/lure_speed.yaml`: `const_speed_offset`
  claims −8 m/s; `intent_shift` keeps its defaults (−4 m/s, −1.5 m/s²).
- **Command:**
  `PREFIX=l5 ATTACKS="intent_shift const_speed_offset" FRACS=1.0 CFG=/ws/src/cav_v2x/config/experiments/lure_speed.yaml tools/run_experiment.sh`
- **Validator:** `./dev.sh python3 tools/check_closed_loop.py bags/l5_*`, 33 of 36 checks passed; the
  three failures are the l5+8 runs.
- **Result:** 8 of 8 routes completed. 214 interactions, all with attackers, no conflicts, minimum
  PET 2.45 s, no red runs. Merge-ahead ticks with a liar in view, seeds 1 to 4:
  `intent_shift` 36/0/80/81, speed −8 19/0/80/79; honest c5w had 0/0/80/80. The lies hardly
  changed the decisions.
- **Caveats:** the commit message of `d9edc512` says 213 interactions; 214 is correct. The 2282
  off-route ticks in `l5_seed4_const_speed_offset_1.0` all come after the end of the route. The
  explanation that the ego merges ahead in only 0.9% of ticks and that signals separate most
  crossing flows is an inference, not tested.

## d5: attacked runs with the trusting ego

- **Purpose:** the "no defence" row: the trusting ego under attack.
- **Bags:** `bags/d5_seed{1..4}_{intent_shift,const_pos_offset,ghost_sybil}_{0.1,0.3}` (24)
- **Conditions:** Dense scene, V2I on, `use_intent` true, 300 s, traffic seeds 1 to 4, injector
  seed 0. All attack parameters at the `AttackParams` defaults: position offset (25, 0) m in the
  world frame, intent speed shift −4 m/s, intent acceleration shift −1.5 m/s², 3 ghosts 12 m apart.
  About 13 to 14 attacking stations at fraction 0.1 and 34 to 37 at 0.3.
- **Command:** `PREFIX=d5 tools/run_experiment.sh` (the runner was committed later, in `d9edc512`;
  it repeats `ros2 launch cav_v2x testbed.launch.py record:=true attack:=<a> attacker_fraction:=<f>`).
- **Validator:** `./dev.sh python3 tools/check_closed_loop.py bags/d5_*`, 66 of 72 checks passed. All
  six failures are route completion; no conflict or red-run check failed.
- **Result:** 638 interactions, 143 with attackers, no conflicts, minimum PET 1.35 s (honest
  reference 1.30 s), no red runs. Routes completed: `intent_shift` 8/8, `const_pos_offset` 7/8,
  `ghost_sybil` 4/8 (0.1: 3/4, 0.3: 0/4). No lure became a conflict; ghosts blocked the ego.
  Per-run numbers: testbed report, Table XXIX.
- **Caveats:** four traffic seeds and a fixed injector seed, so the choice of attackers varies only
  through the traffic. The `const_pos_offset` failure (seed 4, 0.1) is an honest standoff with
  npc36, not an attack effect. `d5_seed1_const_pos_offset_0.3` has 2270 off-route ticks, all after
  the route end.

## c5w: honest closed loop with signal awareness

- **Bags:** `bags/c5w_seed{1..4}_{intent,status}`
- **Conditions:** Dense scene, V2I enabled (`_useV2i` 1), signal-aware ego, 300 s, traffic seeds 1
  to 4, honest channel (no loss, 5 ± 2 ms), no attack. Status-only runs use
  `src/cav_v2x/config/experiments/status_only.yaml`.
- **Commands:**
  `PREFIX=c5w ATTACKS=none FRACS=0.0 TAG=intent tools/run_experiment.sh` and
  `PREFIX=c5w ATTACKS=none FRACS=0.0 TAG=status CFG=/ws/src/cav_v2x/config/experiments/status_only.yaml tools/run_experiment.sh`
- **Validator:** `./dev.sh python3 tools/check_closed_loop.py bags/c5w_seed*_intent bags/c5w_seed*_status`,
  24 of 24 checks passed.
- **Result:** 8 of 8 routes completed, 248 interactions, no conflicts, minimum PET 0.40 s, no red runs,
  one amber crossing. Intent runs alone (the reference for d5): 125 interactions, minimum PET 1.30 s.
- **Caveat:** V2I is treated as trusted, and a remote facing red is assumed not to enter.

## c5v: intermediate signal-aware runs (deleted)

- **Bags:** `bags/c5v_*`, 170 s per run; deleted on 2026-12-10 after c5w superseded them.
- **Use:** only the red-light waits quoted in the report (about 24 s at light 1489 and 37 s at
  lights 1516 and 1532), which showed that 170 s was too short.

## c5: honest closed loop without signals

- **Bags:** `bags/c5_seed{1..4}_{intent,status}` (about 155 MB each before compression)
- **Conditions:** Dense scene, no V2I, 110 s, traffic seeds 1 to 4, honest channel, no attack,
  `use_intent` true and false.
- **Validator:** `./dev.sh python3 tools/check_closed_loop.py bags/c5_seed*_intent bags/c5_seed*_status`,
  12 of 16 checks passed. The numbers were first computed with an uncommitted validator; the
  committed one (`2e6c1533`) reproduces them.
- **Result:** 88 interactions, no conflicts, minimum PET 0.45 s, 9 close interactions. 4 of 8 runs
  did not complete the route; 3 of them deadlocked (standstill of 20 s or more), all at the junction
  of lanelet 345.
- **Code:** ego of step 5A, commit `d7ed9eb4` (no signal handling); scene with `_useV2i: 0` (V2I was
  switched on only in `2e6c1533`). The commit is from the implementer session's memory. It is
  consistent with the file times: the eight `metadata.yaml` files were written 15:09 to 15:23 on
  2026-12-09, after `d7ed9eb4` (14:58) and before `2e6c1533` (17:07). Uncommitted edits in the
  working tree at that time cannot be ruled out.
- **Commands (as run):** a scratch predecessor of `tools/run_experiment.sh` (`run_seeds.sh`, default
  `DUR=110`, `PREFIX=c5`) set the TrafficSimulator `_seed` for each seed 1 to 4, pressed Play, ran one
  of the following from `cav-v2x/`, stopped the container after 110 s and renamed the bag to
  `bags/c5_seed{N}_{intent|status}`:
  - intent: `./dev.sh "ros2 launch cav_v2x testbed.launch.py record:=true"`
  - status: `./dev.sh "ros2 launch cav_v2x testbed.launch.py record:=true config:=/ws/.home/scratch/testbed_status_only.yaml"`
    (that scratch file is `testbed.yaml` with `use_intent` false; it is now
    `src/cav_v2x/config/experiments/status_only.yaml`)
- **Equivalent today:** set `_useV2i: 0` in `AutowareSimulationURPDense.unity`, use the `ego_app` of
  `d7ed9eb4`, then run
  `DUR=110 PREFIX=c5 ATTACKS=none FRACS=0.0 TAG=intent tools/run_experiment.sh` and
  `DUR=110 PREFIX=c5 ATTACKS=none FRACS=0.0 TAG=status CFG=/ws/src/cav_v2x/config/experiments/status_only.yaml tools/run_experiment.sh`.
