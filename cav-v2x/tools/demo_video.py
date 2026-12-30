#!/usr/bin/env python3
"""Cut the site's demo video from OffscreenRecorder frames and their bags.

Each segment is a frame folder (OffscreenRecorder JPGs) plus the bag recorded in the same run.
The decision of the car the camera follows is read straight from the sqlite bag (no ROS needed) and
burned into every frame as a caption. A map around that car, drawn from the V2X traffic in the same bag,
shows the self driving, human driven, silent and attacking cars and the ghosts; cars in the picture get a tag,
placed with the geometry of AWSIM's FollowCamera. Line k of times.txt, written
by the recorder next to the frames, is the sim time of frame k and the car the camera follows.

  python3 tools/demo_video.py spec.json out.mp4
spec.json: {"title": [..lines..], "segments": [{"frames", "bag", "title": [..], "windows": [[t0, t1], ..]}],
            "end": [..lines..]}
Needs Pillow and ffmpeg (libx264). Prints the chapter start times for the site.
"""
import bisect
import glob
import json
import math
import os
import sqlite3
import struct
import subprocess
import sys
import tempfile
from collections import Counter

from PIL import Image, ImageDraw, ImageFont

W, H, FPS, CARD_S = 1280, 720, 20, 3.0
PAPER, INK, MUTED, ACCENT = (247, 246, 242), (17, 17, 17), (95, 95, 95), (0, 122, 120)
FONT = "/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf"
BOLD = "/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf"
SAY = {"free": "free road", "signal_stop": "stops for the signal", "merge_behind": "yields, merges behind",
       "merge_ahead": "goes first, merges ahead", "hold": "holds", "standoff_go": "standoff rule: goes",
       "incompatible": "no safe plan"}


EGO, CAV, CAR, SILENT = (255, 255, 255), (70, 225, 120), (60, 190, 255), (165, 165, 165)
LIAR, GHOST = (255, 150, 40), (255, 60, 70)
SUFFIX = {EGO: "", CAV: " self driving", CAR: "", SILENT: " no V2X", LIAR: " attacker", GHOST: ""}
CAM_BACK, CAM_UP, CAM_AIM, CAM_FOV = 6.0, 3.0, 1.5, 60.0  # FollowCamera in the Dense scene (m, m, m, deg)
MAP_R, MAP_PX, MAX_AGE, TAG_RANGE = 90.0, 300, 0.5, 60.0  # map radius m, map size px, s, m
EGO_ID, KIND_NPC, KIND_GHOST = 1 << 24, 2, 3                          # station ids: cav_v2x/actors.py


def messages(bag, topic):
    c = sqlite3.connect(glob.glob(os.path.join(bag, "*.db3"))[0])
    tid = c.execute("select id from topics where name=?", (topic,)).fetchone()[0]
    return (b for (b,) in c.execute("select data from messages where topic_id=? order by timestamp", (tid,)))


def decisions(bag):
    """{car name: [(t, decision dict)]} of the ego (/cav/ego/decision) and the self driving traffic cars."""
    out = {}
    c = sqlite3.connect(glob.glob(os.path.join(bag, "*.db3"))[0])
    for name, b in c.execute("select t.name, m.data from messages m join topics t on t.id = m.topic_id"
                             " where t.name like '/cav/%/decision' order by m.timestamp"):
        n = struct.unpack("<I", b[4:8])[0]  # CDR std_msgs/String: 4-byte header, length, bytes, NUL
        d = json.loads(b[8:8 + n - 1].decode())
        out.setdefault("ego" if name == "/cav/ego/decision" else d["me"], []).append((d["t"], d))
    return out


class Traffic:
    """Every vehicle's true position (/awsim/ground_truth/actors), the ghosts as claimed (/v2x/tx), and who
    drives itself (/cav/fleet/state), transmits (/v2x/obu) or attacks (labels)."""

    def __init__(self, bag):
        self.tracks = {}                                 # station id -> ([t], [(x, y, z, heading)])
        for b in messages(bag, "/awsim/ground_truth/actors"):
            t, objs = self._actors(b[4:])
            for i, p in objs:
                if i == EGO_ID or i >> 24 == KIND_NPC:
                    ts, ps = self.tracks.setdefault(i, ([], []))
                    ts.append(t); ps.append(p)
        self.roads = {(round(x), round(y)) for _, ps in self.tracks.values() for x, y, _, _ in ps}  # where cars drove
        for b in messages(bag, "/v2x/tx"):
            rec = self._status(b[4:])
            if rec and rec[1] >> 24 == KIND_GHOST:
                ts, ps = self.tracks.setdefault(rec[1], ([], []))
                ts.append(rec[0]); ps.append(rec[2:])
        self.sent = {}                                   # station id -> [t] of its own status messages
        for b in messages(bag, "/v2x/obu"):
            rec = self._status(b[4:])
            if rec:
                self.sent.setdefault(rec[1], []).append(rec[0])
        self.fleet = []                                  # [(t, ids of the self driving cars)]
        c = sqlite3.connect(glob.glob(os.path.join(bag, "*.db3"))[0])
        wall = c.execute("select t.name, m.data from messages m join topics t on t.id = m.topic_id"
                         " where t.name in ('/cav/fleet/state', '/awsim/ground_truth/actors') order by m.timestamp")
        now = 0.0
        for name, b in wall:                              # the fleet state has no stamp: use the last actors stamp
            if name == "/cav/fleet/state":
                n = struct.unpack("<I", b[4:8])[0]
                self.fleet.append((now, {KIND_NPC << 24 | v["id"] for v in json.loads(b[8:7 + n])["cavs"] if v["on"]}))
            else:
                now = struct.unpack_from("<iI", b, 4)[0] + struct.unpack_from("<iI", b, 4)[1] * 1e-9
        self.liars = set()
        for b in messages(bag, "/v2x/ground_truth/labels"):
            p = b[4:]
            o = 12 + struct.unpack_from("<I", p, 8)[0]
            o += -o % 4                                  # AttackLabel after the header, CDR alignment
            if p[o + 16]:
                self.liars.add(struct.unpack_from("<I", p, o)[0])

    def kinds(self, ids, t):
        k = bisect.bisect_right(self.fleet, t, key=lambda e: e[0]) - 1
        cavs, out = self.fleet[k][1] if k >= 0 else set(), {}
        for i in ids:
            ts = self.sent.get(i, [])
            n = bisect.bisect_left(ts, t - 1.0)
            out[i] = (EGO if i == EGO_ID else GHOST if i >> 24 == KIND_GHOST else
                      SILENT if not (n < len(ts) and ts[n] < t + 1.0) else
                      LIAR if i in self.liars else CAV if i in cavs else CAR)  # an attacker may drive itself
        return out

    @staticmethod
    def _actors(p):
        """(t, [(station id, (x, y, z, heading))]) of a TrackedObjects message (CDR, little endian)."""
        s, ns, n = struct.unpack_from("<iII", p, 0)
        o = 12 + n
        o += -o % 4
        count, o, out = struct.unpack_from("<I", p, o)[0], o + 4, []
        for _ in range(count):
            i = p[o] << 24 | int.from_bytes(p[o + 12:o + 16], "big")
            o += 16
            o += -o % 4 + 4                              # existence probability
            o += 4 + 8 * struct.unpack_from("<I", p, o)[0]                 # classification
            o += -o % 8
            x, y, z, qx, qy, qz, qw = struct.unpack_from("<7d", p, o)
            out.append((i, (x, y, z, math.atan2(2 * (qw * qz + qx * qy), 1 - 2 * (qy * qy + qz * qz)))))
            o += 8 * (7 + 36 + 6 + 36 + 6 + 36) + 3      # pose, twist, acceleration; two flags, shape type
            o += -o % 4
            o += 4 + 12 * struct.unpack_from("<I", p, o)[0]                # footprint
            o += -o % 8 + 24                             # dimensions
        return s + ns * 1e-9, out

    @staticmethod
    def _status(p):
        """(t, sender, x, y, z, heading) of a V2xTransmission with kind STATUS (CDR, little endian)."""
        if p[4]:
            return None
        s, ns, n = struct.unpack_from("<iII", p, 8)
        o = 20 + n
        o += -o % 4
        sender = struct.unpack_from("<I", p, o)[0]
        o += 8
        o += -o % 8
        return (s + ns * 1e-9, sender) + struct.unpack_from("<4d", p, o)

    def at(self, t):
        out = {}
        for i, (ts, ps) in self.tracks.items():
            k = bisect.bisect_right(ts, t)
            if 0 < k < len(ts) and ts[k] - ts[k - 1] <= MAX_AGE:
                a, b, u = ps[k - 1], ps[k], (t - ts[k - 1]) / (ts[k] - ts[k - 1])
                dh = math.remainder(b[3] - a[3], math.tau)
                out[i] = tuple(p + u * (q - p) for p, q in zip(a[:3], b[:3])) + (a[3] + u * dh,)
            elif 0 < k and t - ts[k - 1] <= MAX_AGE:
                out[i] = ps[k - 1]
        return out


def ahead_left(p, ego):
    dx, dy, c, s = p[0] - ego[0], p[1] - ego[1], math.cos(ego[3]), math.sin(ego[3])
    return dx * c + dy * s, dy * c - dx * s


def project(p, ego, h):
    """Pixel and depth of the point h metres above p in the follow camera's picture; None behind it."""
    pitch, f = math.atan2(CAM_UP - CAM_AIM, CAM_BACK), H / 2 / math.tan(math.radians(CAM_FOV / 2))
    fwd, left = ahead_left(p, ego)
    fwd, up = fwd + CAM_BACK, p[2] - ego[2] + h - CAM_UP
    z, y = fwd * math.cos(pitch) - up * math.sin(pitch), fwd * math.sin(pitch) + up * math.cos(pitch)
    return (W / 2 - f * left / z, H / 2 - f * y / z, z) if z > 1 else None


def draw_traffic(g, tr, t, font, cam=EGO_ID):
    now = tr.at(t)
    ego = now.get(cam)                                   # the car the camera follows
    if not ego:
        return
    kind = tr.kinds(now, t)
    # name tags on the cars in the picture, a wire box where a ghost claims to be; nearest first
    x0, y0, k = W - MAP_PX - 16, 16, MAP_PX / 2 / MAP_R
    taken = [(x0, 0, W, y0 + MAP_PX + 84)]
    for i, p in sorted(now.items(), key=lambda e: math.dist(e[1][:2], ego[:2])):
        top = project(p, ego, 2.2)
        if i == cam or not top or top[2] > TAG_RANGE:
            continue
        col = kind[i]
        if col == GHOST:
            c, s = math.cos(p[3]), math.sin(p[3])
            box = [project((p[0] + a * c - b * s, p[1] + a * s + b * c, p[2]), ego, h)
                   for h in (0.0, 1.6) for a, b in ((2.3, 0.9), (2.3, -0.9), (-2.3, -0.9), (-2.3, 0.9))]
            if all(box):
                for u in range(4):
                    for m, n in ((u, (u + 1) % 4), (u + 4, (u + 1) % 4 + 4), (u, u + 4)):
                        g.line(box[m][:2] + box[n][:2], fill=col, width=2)
        name = "Lexus" if col == EGO else f"{'ghost' if col == GHOST else 'npc'}{i & 0xFFFFFF}{SUFFIX[col]}"
        w, (sx, sy, _) = g.textlength(name, font=font), top
        r = (sx - w / 2 - 6, sy - 30, sx + w / 2 + 6, sy - 6)
        if r[0] < 0 or r[2] > W or r[1] < 0 or sy > H - 100 or any(
                r[0] < q[2] and q[0] < r[2] and r[1] < q[3] and q[1] < r[3] for q in taken):
            continue
        taken.append(r)
        g.rectangle(r, fill=(17, 17, 17, 190))
        g.text((r[0] + 6, r[1] + 2), name, font=font, fill=col)
        g.line((sx, sy - 6, sx, sy + 6), fill=col, width=2)
    # map, the followed car in the middle (ringed), driving up
    cx, cy = x0 + MAP_PX / 2, y0 + MAP_PX / 2
    g.rectangle((x0, y0, x0 + MAP_PX, y0 + MAP_PX + 84), fill=(17, 17, 17, 235))

    def px(p, r):
        a, l = ahead_left(p, ego)
        x, y = cx - l * k, cy - a * k
        return (x, y) if abs(x - cx) < MAP_PX / 2 - r and abs(y - cy) < MAP_PX / 2 - r else None
    for q in tr.roads:
        if abs(q[0] - ego[0]) < 1.5 * MAP_R and abs(q[1] - ego[1]) < 1.5 * MAP_R and (c := px(q, 2)):
            g.rectangle((c[0] - 1, c[1] - 1, c[0] + 1, c[1] + 1), fill=(70, 70, 70))
    n = Counter(kind.values())
    for i, p in sorted(now.items(), key=lambda e: e[0] >> 24):
        if c := px(p, 6):
            g.ellipse((c[0] - 5, c[1] - 5, c[0] + 5, c[1] + 5), fill=None if kind[i] == GHOST else kind[i],
                      outline=kind[i], width=2)
    g.ellipse((cx - 9, cy - 9, cx + 9, cy + 9), outline=EGO, width=2)
    for j, (col, label) in enumerate(((EGO, "Lexus, self driving"), (LIAR, f"{n[LIAR]} attackers"),
                                      (CAV, f"{n[CAV]} self driving"), (GHOST, f"{n[GHOST]} ghosts"),
                                      (CAR, f"{n[CAR]} human, V2X"), (SILENT, f"{n[SILENT]} no V2X"))):
        x, y = x0 + 10 + 175 * (j % 2), y0 + MAP_PX + 6 + 25 * (j // 2)
        g.ellipse((x, y + 5, x + 10, y + 15), fill=None if col == GHOST else col, outline=col, width=2)
        g.text((x + 16, y), label, font=font, fill=(225, 225, 225))


def caption(d, who_acts="Lexus"):
    a = d["action"]
    line = f"{who_acts}: {SAY.get(a, a)}"
    if a == "signal_stop" and d.get("signal"):
        _, dist, state = d["signal"]
        light = {"stop": "red"}.get(state, state)
        line += f", {light} light " + (f"{dist:.0f} m ahead" if dist >= 1 else "at the stop line")
    ps = [p for p in d.get("pairs") or [] if p["action"] == a and p["accel"] is not None]
    if ps and a != "free":
        p = min(ps, key=lambda q: q["accel"])
        who = p["sender"]
        line += f" · for {who}" + (", a car that does not exist" if who.startswith("ghost") else "")
        also = sorted({q["sender"] for q in d["pairs"] if q["action"] in ("merge_behind", "hold") and
                       q["accel"] is not None and q["accel"] <= 0 and not q["sender"].startswith("ghost")} - {who})
        if also:                                         # real cars that demand a stop as well
            line += ", and " + ", ".join(also)
    return line


def card(lines, path):
    im = Image.new("RGB", (W, H), PAPER)
    g = ImageDraw.Draw(im)
    y = 260
    for i, s in enumerate(lines):
        f = ImageFont.truetype(BOLD if i == 0 else FONT, 44 if i == 0 else 30)
        g.text((120, y), s, font=f, fill=INK if i == 0 else MUTED)
        y += 84 if i == 0 else 46
    g.line((120, 230, 220, 230), fill=ACCENT, width=4)
    im.save(path, quality=92)


def main(spec_path, out):
    spec = json.load(open(spec_path))
    tmp = tempfile.mkdtemp(prefix="demo_")
    n, chapters = 0, []
    small, big, tag = ImageFont.truetype(FONT, 24), ImageFont.truetype(BOLD, 26), ImageFont.truetype(FONT, 17)

    def emit_card(lines):
        nonlocal n
        p = os.path.join(tmp, "card.jpg")
        card(lines, p)
        for _ in range(int(CARD_S * FPS)):
            os.link(p, os.path.join(tmp, f"o_{n:05d}.jpg")); n += 1
        os.remove(p)

    emit_card(spec["title"])
    for seg in spec["segments"]:
        chapters.append((round(n / FPS, 1), seg["title"][0]))
        emit_card(seg["title"])
        dec, tr = decisions(seg["bag"]), Traffic(seg["bag"])
        fs = sorted(glob.glob(os.path.join(os.path.expanduser(seg["frames"]), "f_*.jpg")))
        lines = [x.split() for x in open(os.path.join(os.path.expanduser(seg["frames"]), "times.txt"))]
        stamps = [float(t) for t, _ in lines]
        # the recorder skips frames when Unity is slow: repeat the last one, so the video runs at true speed
        for t in (a + k / FPS for a, b in seg["windows"] for k in range(round((b - a) * FPS))):
            k = max(0, bisect.bisect_right(stamps, t) - 1)
            f, t, cam = fs[k], stamps[k], lines[k][1]
            im = Image.open(f).convert("RGB").resize((W, H))
            g = ImageDraw.Draw(im, "RGBA")
            mine = dec.get(cam, [])
            i = bisect.bisect_right(mine, t, key=lambda e: e[0]) - 1
            d = mine[i][1] if i >= 0 and t - mine[i][0] < 1.0 else None
            who = "Lexus" if cam == "ego" else cam
            text = caption(d, who) if d else f"{who}: waiting for the stack"
            info = f"{seg['title'][0]}   ·   t {t:5.1f} s   ·   camera on " + ("the Lexus" if cam == "ego" else f"{cam}, self driving")
            draw_traffic(g, tr, t, tag, EGO_ID if cam == "ego" else KIND_NPC << 24 | int(cam[3:]))
            g.rectangle((0, H - 92, W, H), fill=(17, 17, 17, 200))
            g.text((28, H - 82), info, font=small, fill=(200, 200, 200))
            g.text((28, H - 48), text, font=big, fill=(255, 255, 255))
            im.save(os.path.join(tmp, f"o_{n:05d}.jpg"), quality=90); n += 1
    chapters.append((round(n / FPS, 1), "Results"))
    emit_card(spec["end"])
    subprocess.run(["ffmpeg", "-y", "-loglevel", "error", "-framerate", str(FPS), "-i", os.path.join(tmp, "o_%05d.jpg"),
                    "-c:v", "libx264", "-preset", "slow", "-crf", str(spec.get("crf", 28)), "-pix_fmt", "yuv420p",
                    "-movflags", "+faststart", out], check=True)
    subprocess.run(["rm", "-rf", tmp])
    print(json.dumps({"seconds": round(n / FPS, 1), "MB": round(os.path.getsize(out) / 1e6, 1), "chapters": chapters}))


if __name__ == "__main__":
    main(*sys.argv[1:3])
