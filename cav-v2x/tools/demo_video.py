#!/usr/bin/env python3
"""Cut the site's demo video from OffscreenRecorder frames and their bags.

Each segment is a frame folder (OffscreenRecorder JPGs) plus the bag recorded in the same run.
The ego's /cav/ego/decision is read straight from the sqlite bag (no ROS needed) and burned
into every frame as a caption. Frame k is timed by its file mtime offset from frame 0: the
recorder captures on Unity's Time.time, which runs at about wall speed in these runs.

  python3 tools/demo_video.py spec.json out.mp4
spec.json: {"title": [..lines..], "segments": [{"frames", "bag", "title": [..], "windows": [[t0, t1], ..]}],
            "end": [..lines..]}
Needs Pillow and ffmpeg (libx264). Prints the chapter start times for the site.
"""
import bisect
import glob
import json
import os
import sqlite3
import struct
import subprocess
import sys
import tempfile

from PIL import Image, ImageDraw, ImageFont

W, H, FPS, CARD_S = 1280, 720, 20, 3.0
PAPER, INK, MUTED, ACCENT = (247, 246, 242), (17, 17, 17), (95, 95, 95), (0, 122, 120)
FONT = "/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf"
BOLD = "/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf"
SAY = {"free": "free road", "signal_stop": "stops for the signal", "merge_behind": "yields, merges behind",
       "merge_ahead": "goes first, merges ahead", "hold": "holds", "standoff_go": "standoff rule: goes",
       "incompatible": "no safe plan"}


def decisions(bag):
    """[(t, decision dict)] from /cav/ego/decision, read from the bag's sqlite file."""
    c = sqlite3.connect(glob.glob(os.path.join(bag, "*.db3"))[0])
    tid = c.execute("select id from topics where name='/cav/ego/decision'").fetchone()[0]
    out = []
    for (b,) in c.execute("select data from messages where topic_id=? order by timestamp", (tid,)):
        n = struct.unpack("<I", b[4:8])[0]  # CDR std_msgs/String: 4-byte header, length, bytes, NUL
        d = json.loads(b[8:8 + n - 1].decode())
        out.append((d["t"], d))
    return out


def caption(d):
    a = d["action"]
    line = f"ego: {SAY.get(a, a)}"
    if a == "signal_stop" and d.get("signal"):
        _, dist, state = d["signal"]
        light = {"stop": "red"}.get(state, state)
        line += f", {light} light " + (f"{dist:.0f} m ahead" if dist >= 1 else "at the stop line")
    ps = [p for p in d.get("pairs") or [] if p["action"] == a and p["accel"] is not None]
    if ps and a != "free":
        p = min(ps, key=lambda q: q["accel"])
        who = p["sender"]
        line += f" · for {who}" + (" (a ghost: it exists only in V2X messages)" if who.startswith("ghost") else "")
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
    small, big = ImageFont.truetype(FONT, 24), ImageFont.truetype(BOLD, 26)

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
        dec = decisions(seg["bag"])
        ts = [t for t, _ in dec]
        fs = sorted(glob.glob(os.path.join(seg["frames"], "f_*.jpg")))
        m0 = os.path.getmtime(fs[0])
        for f in fs:
            t = os.path.getmtime(f) - m0
            if not any(a <= t < b for a, b in seg["windows"]):
                continue
            im = Image.open(f).convert("RGB").resize((W, H))
            g = ImageDraw.Draw(im, "RGBA")
            i = bisect.bisect_right(ts, t) - 1
            d = dec[i][1] if i >= 0 else None
            text = caption(d) if d else "ego: waiting for the stack"
            g_n = sum(1 for p in d.get("pairs") or [] if p["sender"].startswith("ghost")) if d else 0
            info = f"{seg['title'][0]}   ·   sim t {t:5.1f} s" + (f"   ·   ghost claims in conflict: {g_n}" if g_n else "")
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
