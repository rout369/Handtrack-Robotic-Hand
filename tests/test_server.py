"""Tests robot/server.py end to end: analyzer output -> server -> browser connection, plus the web files.
Needs the websockets package.
 
    python3 tests/test_server.py cpp/build/stream_analyzer
"""
import json
import os
import subprocess
import sys
import tempfile
import time
import urllib.error
import urllib.request
 
import warnings
warnings.filterwarnings("ignore", category=DeprecationWarning)
from websockets.sync.client import connect
from websockets.exceptions import InvalidStatus
 
HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.join(HERE, "..")
analyzer = sys.argv[1] if len(sys.argv) > 1 else os.path.join(ROOT, "cpp", "build", "stream_analyzer")
HTTP, WS = 18000, 18765
failed = 0
 
 
def check(cond, msg):
    global failed
    if not cond:
        print("FAIL:", msg)
        failed += 1
 
 
# ---- a small synthetic clip (open hand), run through replay_source and the analyzer to get real pose lines ----
def hand():
    p = [(0.0, 0.0, 0.0)] * 21
    p = list(p)
 
    def fin(m, pi, d, t, x):
        p[m], p[pi], p[d], p[t] = (x, 3, 0), (x, 5, 0), (x, 6.5, 0), (x, 7.5, 0)
    fin(5, 6, 7, 8, 1.5); fin(9, 10, 11, 12, .5); fin(13, 14, 15, 16, -.5); fin(17, 18, 19, 20, -1.5)
    p[1], p[2], p[3], p[4] = (1, 1, 0), (2, 1.5, 0), (3.5, 2.5, 0), (4.5, 3, 0)
    return [(x * 0.02, -y * 0.02, z * 0.02) for x, y, z in p]
 
 
tmp = tempfile.mkdtemp()
clip = os.path.join(tmp, "clip.jsonl")
with open(clip, "w") as f:
    for i in range(40):
        w = [{"x": x, "y": y, "z": z} for x, y, z in hand()]
        lm = [{"x": 0.5, "y": 0.5, "z": 0.0}] * 21
        f.write(json.dumps({"frame_id": i, "t_ms": i * 33.3,
                            "hands": [{"label": "Left", "score": 0.99, "landmarks": lm, "world_landmarks": w}]}) + "\n")
src = subprocess.Popen([sys.executable, os.path.join(ROOT, "python", "replay_source.py"), clip, "--fast"],
                       stdout=subprocess.PIPE, stderr=subprocess.DEVNULL)
res = subprocess.run([analyzer, "--joints", "--print-every", "0", "--warmup", "0"], stdin=src.stdout,
                     capture_output=True, text=True)
src.stdout.close(); src.wait()
lines = [ln for ln in res.stdout.splitlines() if ln.strip()]
check(len(lines) == 40 and all(json.loads(ln)["type"] == "pose" for ln in lines), "analyzer produced 40 pose lines")
 
# ---- start the server, fed through its stdin ----
server = subprocess.Popen([sys.executable, os.path.join(ROOT, "robot", "server.py"),
                           "--http-port", str(HTTP), "--ws-port", str(WS)],
                          stdin=subprocess.PIPE, stdout=subprocess.DEVNULL, stderr=subprocess.PIPE)
try:
    for _ in range(100):
        try:
            urllib.request.urlopen("http://127.0.0.1:%d/viewer/index.html" % HTTP, timeout=0.5).read()
            break
        except Exception:
            time.sleep(0.1)
 
    def get(path):
        try:
            r = urllib.request.urlopen("http://127.0.0.1:%d%s" % (HTTP, path), timeout=3)
            return r.status, r.headers.get("Content-Type", ""), r.read()
        except urllib.error.HTTPError as e:
            return e.code, "", b""
 
    # ---- web files ----
    s, ct, body = get("/viewer/index.html")
    check(s == 200 and b"Robot hand" in body, "viewer page is served")
    s, ct, body = get("/hand.glb")
    check(s == 200 and body[:4] == b"glTF" and len(body) == os.path.getsize(os.path.join(ROOT, "robot", "hand.glb")), "hand.glb served intact")
    s, ct, body = get("/hand_rig.json")
    check(s == 200 and len(json.loads(body)["joints"]) == 17, "hand_rig.json served (17 joints)")
    for js in ("viewer.js", "rigpose.js", "posecontrol.js", "vendor/three.min.js", "vendor/GLTFLoader.js", "vendor/OrbitControls.js"):
        s, ct, _ = get("/viewer/" + js)
        check(s == 200 and "javascript" in ct, "%s served as JavaScript (%s %s)" % (js, s, ct))
    check(get("/../python/camera.py")[0] == 404, "files outside robot/ are not served")
    check(get("/server.py")[0] == 200, "(server.py itself is inside robot/)")
 
    # ---- a second server on the same ports must say so and exit (not hang or crash with a traceback) ----
    second = subprocess.run([sys.executable, os.path.join(ROOT, "robot", "server.py"), "--http-port", str(HTTP),
                             "--ws-port", str(WS), "--no-stdin"], capture_output=True, text=True, timeout=15)
    check(second.returncode == 1 and "already in use" in second.stderr and "Traceback" not in second.stderr,
          "a second server explains that the port is busy and exits")
    third = subprocess.run([sys.executable, os.path.join(ROOT, "robot", "server.py"), "--http-port", str(HTTP + 1),
                            "--ws-port", str(WS), "--no-stdin"], capture_output=True, text=True, timeout=15)
    check(third.returncode == 1 and "already in use" in third.stderr, "a busy WebSocket port is reported too")
 
    # ---- live relay ----
    a = connect("ws://127.0.0.1:%d" % WS, open_timeout=3)
    for ln in lines[:30]:
        server.stdin.write((ln + "\n").encode())
        server.stdin.flush()
    got = [a.recv(timeout=3) for _ in range(30)]
    check(got == lines[:30], "browser A received the 30 lines, unchanged and in order")
    check(json.loads(got[0])["joints"]["index_pip"] is not None, "pose lines carry the joint angles")
 
    # a browser that connects late gets the newest message straight away
    b = connect("ws://127.0.0.1:%d" % WS, open_timeout=3)
    check(b.recv(timeout=3) == lines[29], "a late browser receives the latest pose immediately")
    server.stdin.write((lines[30] + "\n").encode()); server.stdin.flush()
    check(a.recv(timeout=3) == lines[30] and b.recv(timeout=3) == lines[30], "both browsers get the next line")
    b.close()
    server.stdin.write((lines[31] + "\n").encode()); server.stdin.flush()
    check(a.recv(timeout=3) == lines[31], "the other browser keeps receiving after one disconnects")
 
    # blank lines are skipped, garbage text is passed through untouched (the viewer ignores it)
    server.stdin.write(b"\n"); server.stdin.flush()
    server.stdin.write((lines[32] + "\n").encode()); server.stdin.flush()
    check(a.recv(timeout=3) == lines[32], "blank lines are skipped")
 
    # ---- origin check: a web page from another site must not be able to read the stream ----
    try:
        connect("ws://127.0.0.1:%d" % WS, origin="http://evil.example", open_timeout=3)
        check(False, "a foreign origin must be rejected")
    except InvalidStatus as e:
        check(e.response.status_code == 403, "a foreign origin is rejected with 403")
    ok = connect("ws://127.0.0.1:%d" % WS, origin="http://localhost:%d" % HTTP, open_timeout=3)
    check(ok.recv(timeout=3) == lines[32], "the viewer's own origin is accepted")
    ok.close(); a.close()
 
    # ---- the input ending does not stop the server ----
    server.stdin.close()
    time.sleep(0.5)
    check(server.poll() is None, "the server keeps running after the input ends")
    check(get("/viewer/index.html")[0] == 200, "and still serves the viewer")
finally:
    server.terminate()
    try:
        server.wait(timeout=5)
    except Exception:
        server.kill()
    err = server.stderr.read().decode(errors="replace")
 
check("Robot hand viewer:  http://localhost:%d/viewer/index.html" % HTTP in err, "the server prints the viewer address")
print("All server tests passed." if failed == 0 else "%d check(s) failed." % failed)
if failed:
    print(err[-800:])
sys.exit(1 if failed else 0)
 