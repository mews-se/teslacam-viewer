#!/usr/bin/env python3
"""Makes synthetic TeslaCam events for testing the viewer.

    python3 tools/make-test-clips.py OUTDIR

OUTDIR/SavedClips/2026-11-30_12-02-00: two one-minute segments, six cameras,
SEI telemetry in every frame (the 'BBBi' marker + protobuf, like real clips;
steering positive = right, acc x = right, acc y = backwards, as in the car's data).
OUTDIR/SentryClips/2026-11-30_13-10-00: one 20 s segment, four cameras, no SEI.
Needs ffmpeg with libx264.
"""
import json
import math
import os
import struct
import subprocess
import sys
import tempfile

FPS = 36
SIX = ["front", "back", "left_repeater", "right_repeater", "left_pillar", "right_pillar"]
START = (57.7089, 11.9746)


def ramp(points, t):
    for (t0, v0), (t1, v1) in zip(points, points[1:]):
        if t0 <= t <= t1:
            return v0 + (v1 - v0) * (t - t0) / (t1 - t0) if t1 > t0 else v1
    return points[-1][1]


SPEED = [(0, 0), (5, 0), (20, 50), (35, 50), (45, 80), (90, 80), (105, 0), (107, 0), (108.5, 5),
         (111, 5), (112, 0), (120, 0)]
STEER = [(0, 0), (24, 0), (27, -90), (31, -90), (34, 0), (50, 0), (55, 20), (60, 20), (65, -15),
         (70, -15), (75, 0), (120, 0)]
PEDAL = [(0, 0), (5, 0), (6, 35), (19, 35), (20, 15), (35, 15), (36, 45), (44, 45), (45, 0), (80, 0),
         (80.5, 15), (90, 15), (90.5, 0), (107.5, 0), (108, 10), (111, 10), (111.5, 0), (120, 0)]


def gear(t):
    if t < 3 or t >= 116:
        return 0
    if 106 <= t < 113:
        return 2
    if 113 <= t < 116:
        return 3
    return 1


def autopilot(t):
    if 45 <= t < 60:
        return 3
    if 60 <= t < 80:
        return 2
    return 0


def drive(seconds):
    rows = []
    lat, lon = START
    heading = 30.0
    prev_v = 0.0
    dt = 1 / FPS
    for i in range(int(seconds * FPS)):
        t = i * dt
        v = ramp(SPEED, t) / 3.6
        steer = ramp(STEER, t)
        g = gear(t)
        sign = -1 if g == 2 else 1
        curvature = math.tan(math.radians(steer / 15)) / 2.9
        heading = (heading + math.degrees(v * curvature * dt) * sign) % 360
        lat += sign * v * math.cos(math.radians(heading)) * dt / 111320
        lon += sign * v * math.sin(math.radians(heading)) * dt / (111320 * math.cos(math.radians(lat)))
        rows.append({
            "version": 1,
            "gear": g,
            "frame": i,
            "speed": v,
            "pedal": ramp(PEDAL, t),
            "steer": steer,
            "left": 22 <= t < 27,
            "right": 80 <= t < 86 and int((t - 80) / 0.4) % 2 == 0,
            "brake": 3 <= t < 5 or 90 <= t < 106 or 111 <= t < 116,
            "ap": autopilot(t),
            "lat": lat,
            "lon": lon,
            "heading": heading,
            "ax": v * v * curvature,
            "ay": -(v - prev_v) / dt,
            "az": 9.81,
        })
        prev_v = v
    return rows


def varint(n):
    out = bytearray()
    while True:
        b = n & 0x7F
        n >>= 7
        if n:
            out.append(b | 0x80)
        else:
            out.append(b)
            return bytes(out)


def message(r):
    out = bytearray()

    def put(field, wire, data):
        out.extend(varint(field << 3 | wire) + data)

    # proto3 leaves out fields at their default value
    for field, key in ((1, "version"), (2, "gear"), (3, "frame"), (10, "ap")):
        if r[key]:
            put(field, 0, varint(r[key]))
    for field, key in ((4, "speed"), (5, "pedal"), (6, "steer")):
        if r[key]:
            put(field, 5, struct.pack("<f", r[key]))
    for field, key in ((7, "left"), (8, "right"), (9, "brake")):
        if r[key]:
            put(field, 0, b"\x01")
    for field, key in ((11, "lat"), (12, "lon"), (13, "heading"), (14, "ax"), (15, "ay"), (16, "az")):
        if r[key]:
            put(field, 1, struct.pack("<d", r[key]))
    return bytes(out)


def escape(rbsp):
    out = bytearray()
    zeros = 0
    for b in rbsp:
        if zeros >= 2 and b <= 3:
            out.append(3)
            zeros = 0
        out.append(b)
        zeros = zeros + 1 if b == 0 else 0
    return bytes(out)


def sei_nal(r):
    payload = b"BBBi" + message(r)
    size = len(payload)
    head = bytearray([5])
    while size >= 255:
        head.append(255)
        size -= 255
    head.append(size)
    return b"\x06" + escape(bytes(head) + payload + b"\x80")


def nal_units(data):
    out = []
    i = data.find(b"\0\0\1")
    while i >= 0:
        j = data.find(b"\0\0\1", i + 3)
        nal = data[i + 3:] if j < 0 else data[i + 3:j].rstrip(b"\0")
        out.append(nal)
        i = j
    return out


def with_sei(annexb, rows):
    out = bytearray()
    frame = -1
    pending = False
    for nal in nal_units(annexb):
        kind = nal[0] & 0x1F
        if kind == 9:
            frame += 1
            pending = True
        if pending and kind in (1, 5):
            out.extend(b"\0\0\0\1" + sei_nal(rows[min(frame, len(rows) - 1)]))
            pending = False
        out.extend(b"\0\0\0\1" + nal)
    return bytes(out)


def encode(path, seconds, hue, rows=None):
    with tempfile.TemporaryDirectory() as tmp:
        raw = os.path.join(tmp, "a.h264")
        subprocess.run(["ffmpeg", "-v", "error", "-y", "-f", "lavfi",
                        "-i", "testsrc=size=480x360:rate=%d:duration=%d" % (FPS, seconds),
                        "-vf", "hue=h=%d" % hue, "-c:v", "libx264", "-preset", "ultrafast", "-crf", "30",
                        "-bf", "0", "-g", str(FPS), "-pix_fmt", "yuv420p", "-x264-params", "aud=1",
                        "-f", "h264", raw], check=True)
        if rows is not None:
            with open(raw, "rb") as fp:
                data = with_sei(fp.read(), rows)
            with open(raw, "wb") as fp:
                fp.write(data)
        subprocess.run(["ffmpeg", "-v", "error", "-y", "-f", "h264", "-framerate", str(FPS), "-i", raw,
                        "-c", "copy", path], check=True)


def main(argv):
    if len(argv) != 1:
        print(__doc__.strip())
        return 2
    root = argv[0]
    rows = drive(120)

    saved = os.path.join(root, "SavedClips", "2026-11-30_12-02-00")
    os.makedirs(saved, exist_ok=True)
    for seg, stamp in enumerate(["2026-11-30_12-00-00", "2026-11-30_12-01-00"]):
        part = rows[seg * 60 * FPS:(seg + 1) * 60 * FPS]
        for n, cam in enumerate(SIX):
            encode(os.path.join(saved, "%s-%s.mp4" % (stamp, cam)), 60, n * 60, part)
    lat, lon = rows[-1]["lat"], rows[-1]["lon"]
    with open(os.path.join(saved, "event.json"), "w") as fp:
        json.dump({"timestamp": "2026-11-30T12:02:00", "city": "Göteborg", "est_lat": "%.4f" % lat,
                   "est_lon": "%.4f" % lon, "reason": "user_interaction_dashcam_launcher_action_tapped",
                   "camera": "0"}, fp)

    sentry = os.path.join(root, "SentryClips", "2026-11-30_13-10-00")
    os.makedirs(sentry, exist_ok=True)
    for n, cam in enumerate(SIX[:4]):
        encode(os.path.join(sentry, "2026-11-30_13-09-40-%s.mp4" % cam), 20, n * 60)
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
