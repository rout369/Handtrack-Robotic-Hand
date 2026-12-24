"""End-to-end test of the robot pipeline (no camera, standard library only).

Builds a synthetic hand recording: 10 s of guided calibration (open hand, then fist), followed by
poses with KNOWN wrist angles and finger states. It plays the recording through
python/replay_source.py into  stream_analyzer --joints  and checks the joint angles that come out.

    python3 tests/test_robot_pipeline.py cpp/build/stream_analyzer
"""
import json
import math
import os
import random
import subprocess
import sys
import tempfile

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.join(HERE, "..")
analyzer = sys.argv[1] if len(sys.argv) > 1 else os.path.join(ROOT, "cpp", "build", "stream_analyzer")
random.seed(5)
S = 0.02  # model units -> metres


def hand(ext):
    """Synthetic hand in camera axes: fingers up (-y), thumb side +x, palm toward the camera (-z)."""
    p = [(0.0, 0.0, 0.0)] * 21
    p = list(p)

    def fin(m, pi, d, t, x):
        p[m], p[pi] = (x, 3, 0), (x, 5, 0)
        if ext:
            p[d], p[t] = (x, 6.5, 0), (x, 7.5, 0)
        else:
            p[d], p[t] = (x, 5, -1.5), (x, 4, -1.5)
    fin(5, 6, 7, 8, 1.5); fin(9, 10, 11, 12, .5); fin(13, 14, 15, 16, -.5); fin(17, 18, 19, 20, -1.5)
    p[1], p[2] = (1, 1, 0), (2, 1.5, 0)
    p[3] = (3.5, 2.5, 0) if ext else (1, 2, 0)
    p[4] = (4.5, 3, 0) if ext else (0, 2, 0)
    return [(x * S, -y * S, z * S) for x, y, z in p]


def sub(a, b): return tuple(x - y for x, y in zip(a, b))
def add(a, b): return tuple(x + y for x, y in zip(a, b))
def mul(a, k): return tuple(x * k for x in a)
def dot(a, b): return sum(x * y for x, y in zip(a, b))
def cross(a, b): return (a[1]*b[2]-a[2]*b[1], a[2]*b[0]-a[0]*b[2], a[0]*b[1]-a[1]*b[0])
def unit(a): n = math.sqrt(dot(a, a)); return mul(a, 1 / n)


def rotate(pts, axis, deg):
    a, t = unit(axis), math.radians(deg)
    c, s = math.cos(t), math.sin(t)
    return [add(add(mul(v, c), mul(cross(a, v), s)), mul(a, dot(a, v) * (1 - c))) for v in pts]


OPEN, FIST = hand(True), hand(False)
# the neutral frame the analyzer will derive from the open hand
Y0 = unit(sub(OPEN[9], OPEN[0]))
raw = sub(OPEN[5], OPEN[17])
S0 = unit(sub(raw, mul(Y0, dot(raw, Y0))))
N0 = unit(cross(S0, Y0))
if N0[2] > 0:
    N0 = mul(N0, -1)


def pose(base, flex, dev):
    # the robot bends deviation first, then flexion; + dev swings toward the thumb (-N0), + flex toward the palm (S0)
    return rotate(rotate(base, mul(N0, -1), dev), S0, flex)


def lerp(a, b, t): return [add(mul(p, 1 - t), mul(q, t)) for p, q in zip(a, b)]


# ---- timeline: (name, open?, flex, dev) after the calibration; 10 s calibration first ----
segments = [("flex +30", True, 30, 0), ("flex -25", True, -25, 0), ("dev +15", True, 15, 0),
            ("dev -20", True, 0, -20), ("fist + wrist", False, 20, -10), ("neutral", True, 0, 0)]
frames = []   # (points, label_of_segment_or_None)
frames += [(OPEN, None)] * 150          # 0-5 s open (prep + capture)
frames += [(FIST, None)] * 150          # 5-10 s fist
prev = (OPEN, 0, 0)
checks = {}                             # frame index -> (name, expected flex, dev, fist?)
for name, is_open, flex, dev in segments:
    target = OPEN if is_open else FIST
    for i in range(10):                 # ramp so no frame jumps faster than a real hand
        t = (i + 1) / 10
        pts = pose(lerp(prev[0], target, t), prev[1] + (flex - prev[1]) * t, prev[2] + (dev - prev[2]) * t)
        frames.append((pts, None))
    for _ in range(50):
        frames.append((pose(target, flex, dev), None))
    checks[len(frames) - 1] = (name, flex, dev, not is_open)
    prev = (target, flex, dev)

tmp = tempfile.mkdtemp()
clip = os.path.join(tmp, "clip.jsonl")
with open(clip, "w") as f:
    for i, (pts, _) in enumerate(frames):
        w = [{"x": x + random.gauss(0, 0.0004), "y": y + random.gauss(0, 0.0004), "z": z + random.gauss(0, 0.0004)}
             for x, y, z in pts]
        lm = [{"x": 0.5 + i * 0.0, "y": 0.5, "z": 0.0} for _ in range(21)]
        f.write(json.dumps({"frame_id": i, "t_ms": i * 33.333, "hands": [
            {"label": "Right", "score": 0.99, "landmarks": lm, "world_landmarks": w}]}) + "\n")

calib = os.path.join(tmp, "calib.json")
src = subprocess.Popen([sys.executable, os.path.join(ROOT, "python", "replay_source.py"), clip, "--fast"],
                       stdout=subprocess.PIPE, stderr=subprocess.DEVNULL)
res = subprocess.run([analyzer, "--joints", "--calibrate", calib, "--print-every", "0", "--warmup", "0"],
                     stdin=src.stdout, capture_output=True, text=True)
src.stdout.close()
src.wait()

failed = 0


def check(cond, msg):
    global failed
    if not cond:
        print("FAIL:", msg)
        failed += 1


msgs = [json.loads(ln) for ln in res.stdout.splitlines() if ln.strip()]
check(len(msgs) == len(frames), "one pose line per frame (%d vs %d)" % (len(msgs), len(frames)))
check(all(m["type"] == "pose" for m in msgs), "every line is a pose message")
check("Calibration done" in res.stderr, "the guided calibration finished")
check(os.path.exists(calib), "the calibration file was written")
check(msgs[0]["status"].startswith("calibrating") and msgs[-1]["status"] == "tracking",
      "status goes from calibrating to tracking")
check(msgs[5]["hand"] == "Right" and msgs[5]["visible"] is True, "the tracked hand is reported")

for idx, (name, flex, dev, is_fist) in checks.items():
    m = msgs[idx]
    j = m["joints"]
    check(abs(j["wrist_flex"] - flex) < 2.0, "%s: wrist_flex %.1f, expected %d" % (name, j["wrist_flex"], flex))
    check(abs(j["wrist_dev"] - dev) < 2.0, "%s: wrist_dev %.1f, expected %d" % (name, j["wrist_dev"], dev))
    if is_fist:
        check(j["index_pip"] > 105 and j["pinky_pip"] > 105, "%s: fingers closed (index_pip %.1f)" % (name, j["index_pip"]))
        check(abs(j["index_dip"] - 0.7 * j["index_pip"]) < 0.5, "%s: DIP follows PIP" % name)
    else:
        check(j["index_pip"] < 3 and j["pinky_pip"] < 3, "%s: fingers open (index_pip %.1f)" % (name, j["index_pip"]))
    check(m["t_capture_ns"] > 0 and m["t_send_ns"] >= m["t_capture_ns"], "%s: timestamps passed through" % name)

with open(calib) as f:
    c = json.load(f)
check(c["wrist"]["valid"] and len(c["channels"]) == 10, "calibration file has the wrist frame and 10 channels")

# running again WITH the saved calibration (no guided phase) gives the same wrist angles straight away
src = subprocess.Popen([sys.executable, os.path.join(ROOT, "python", "replay_source.py"), clip, "--fast"],
                       stdout=subprocess.PIPE, stderr=subprocess.DEVNULL)
res2 = subprocess.run([analyzer, "--joints", "--calib", calib, "--print-every", "0", "--warmup", "0"],
                      stdin=src.stdout, capture_output=True, text=True)
src.stdout.close()
src.wait()
m2 = [json.loads(ln) for ln in res2.stdout.splitlines() if ln.strip()]
idx = list(checks)[0]
check(abs(m2[idx]["joints"]["wrist_flex"] - checks[idx][1]) < 2.0, "saved calibration reproduces the wrist angle")
check(m2[0]["status"] == "tracking", "no calibration phase when --calib is given")

# flipping the wrist directions
src = subprocess.Popen([sys.executable, os.path.join(ROOT, "python", "replay_source.py"), clip, "--fast"],
                       stdout=subprocess.PIPE, stderr=subprocess.DEVNULL)
res3 = subprocess.run([analyzer, "--joints", "--calib", calib, "--flip-flex", "--print-every", "0", "--warmup", "0"],
                      stdin=src.stdout, capture_output=True, text=True)
src.stdout.close()
src.wait()
m3 = [json.loads(ln) for ln in res3.stdout.splitlines() if ln.strip()]
check(abs(m3[idx]["joints"]["wrist_flex"] + checks[idx][1]) < 2.0, "--flip-flex reverses the wrist")

print("All robot pipeline tests passed." if failed == 0 else "%d check(s) failed." % failed)
if failed:
    print("--- analyzer stderr ---")
    print(res.stderr[-1500:])
sys.exit(1 if failed else 0)
