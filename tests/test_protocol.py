"""Run:  python3 tests/test_protocol.py   (standard library only)"""
import io
import json
import os
import sys
import types
 
sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "python"))
import protocol  # noqa: E402
 
failed = 0
 
 
def check(cond, msg):
    global failed
    if not cond:
        print("FAIL:", msg)
        failed += 1
 
 
P = types.SimpleNamespace
pts = [P(x=0.123456789, y=-0.5, z=1e-7) for _ in range(21)]
r = protocol.round_pts(pts)
check(len(r) == 21 and r[0]["x"] == 0.12346, "round_pts rounds to 5 digits")
 
rec = protocol.make_record(7, 233.33333, 123456789012345678, 9.87654, [{"label": "Left"}])
line = protocol.encode_line(rec, 5)
check(line.endswith(b"\n") and b"\r" not in line, "line ends with a bare newline")
back = json.loads(line)
check(back["frame_id"] == 7 and back["t_send_ns"] == 5 and back["t_capture_ns"] == 123456789012345678,
      "record fields survive a round trip (big integers intact)")
check(back["t_ms"] == 233.333 and back["infer_ms"] == 9.877, "t_ms / infer_ms rounded")
 
class FlushCounter(io.BytesIO):
    flushed = 0
    def flush(self):
        self.flushed += 1
        super().flush()
 
buf = FlushCounter()
n = protocol.write_line(buf, protocol.make_record(1, 0, 1, 1, []))
check(n == len(buf.getvalue()) and buf.flushed == 1, "write_line writes one line and flushes")
 
check(protocol.percentile([1, 2, 3, 4, 5], 0.5) == 3, "p50 of 1..5 is 3")
check(protocol.percentile([1, 2, 3, 4, 5], 0.0) == 1 and protocol.percentile([1, 2, 3, 4, 5], 1.0) == 5,
      "p0 / p100")
check(protocol.percentile([], 0.5) == 0.0, "empty percentile is 0")
 
s = protocol.Stats()
for v in (1, 2, 3):
    s.add("x", v)
check("2.00" in s.summary(), "Stats.summary shows the mean")
 
m = protocol.FpsMeter(window=10)
check(m.fps == 0.0, "FpsMeter with no frames reports 0")
for i in range(10):
    m.tick(i * 0.05)          # 20 frames per second
check(abs(m.fps - 20.0) < 1e-9, "FpsMeter measures 20 FPS")
for i in range(10, 20):
    m.tick(0.45 + (i - 9) * 0.1)  # the camera slows to 10 FPS: the window follows
check(abs(m.fps - 10.0) < 1e-9, "FpsMeter follows a slowdown")
# a burst of very fast frames must not inflate the reading the way averaged rates do
b = protocol.FpsMeter(window=5)
for t in (0.0, 0.001, 0.002, 0.003, 1.0):
    b.tick(t)
check(b.fps < 6.0, "a burst of fast frames does not inflate FpsMeter")
check(abs(s.mean("x") - 2.0) < 1e-12 and s.mean("missing") == 0.0, "Stats.mean")
 
print("All protocol tests passed." if failed == 0 else "%d test(s) failed." % failed)
sys.exit(1 if failed else 0)
 