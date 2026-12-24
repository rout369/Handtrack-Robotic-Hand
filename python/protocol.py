"""JSON Lines protocol between the Python camera and the C++ analyzer (Milestone 05).
 
One line = one camera frame:
{"frame_id": 12, "t_ms": 400.0, "t_capture_ns": ..., "t_send_ns": ..., "infer_ms": 9.1,
 "hands": [{"label": "Left", "score": 0.99,
            "landmarks": [{"x":..,"y":..,"z":..}, ... 21],
            "world_landmarks": [{"x":..,"y":..,"z":..}, ... 21]}]}
 
Only the standard library is used, so this file works anywhere.
"""
import collections
import json
import time
 
 
def round_pts(landmarks, digits=5):
    """MediaPipe landmarks -> list of {"x","y","z"} dicts, rounded to keep lines short."""
    return [{"x": round(p.x, digits), "y": round(p.y, digits), "z": round(p.z, digits)}
            for p in landmarks]
 
 
def make_record(frame_id, t_ms, t_capture_ns, infer_ms, hands):
    return {
        "frame_id": frame_id,
        "t_ms": round(t_ms, 3),
        "t_capture_ns": t_capture_ns,
        "infer_ms": round(infer_ms, 3),
        "hands": hands,
    }
 
 
def encode_line(record, t_send_ns):
    """Adds the send timestamp and returns the line as ASCII bytes ending in \\n.
 
    Bytes (not text) so Windows never turns \\n into \\r\\n.
    """
    record["t_send_ns"] = t_send_ns
    return (json.dumps(record, separators=(",", ":")) + "\n").encode("ascii")
 
 
def write_line(stream, record):
    """Write one frame to a binary stream and flush it immediately. Returns bytes written."""
    line = encode_line(record, time.time_ns())
    stream.write(line)
    stream.flush()  # without this, Python holds the line back and the stream looks frozen
    return len(line)
 
 
def percentile(sorted_values, p):
    if not sorted_values:
        return 0.0
    pos = p * (len(sorted_values) - 1)
    lo = int(pos)
    hi = min(lo + 1, len(sorted_values) - 1)
    return sorted_values[lo] + (sorted_values[hi] - sorted_values[lo]) * (pos - lo)
 
 
class FpsMeter:
    """Frames per second over a sliding window of the last `window` frames.
 
    Unlike averaging instantaneous rates (which a few fast frames inflate), this is
    simply (frames in window - 1) / time spanned by the window.
    """
 
    def __init__(self, window=30):
        self._t = collections.deque(maxlen=window)
 
    def tick(self, t=None):
        self._t.append(time.perf_counter() if t is None else t)
        return self.fps
 
    @property
    def fps(self):
        if len(self._t) < 2 or self._t[-1] <= self._t[0]:
            return 0.0
        return (len(self._t) - 1) / (self._t[-1] - self._t[0])
 
 
class Stats:
    """Collects timing numbers and prints mean / p50 / p95 / max."""
 
    def __init__(self):
        self._d = {}
 
    def add(self, name, value):
        self._d.setdefault(name, []).append(float(value))
 
    def mean(self, name):
        v = self._d.get(name)
        return sum(v) / len(v) if v else 0.0
 
    def summary(self):
        lines = ["%-28s %8s %8s %8s %8s" % ("Python metric (ms)", "mean", "p50", "p95", "max")]
        for name, vals in self._d.items():
            s = sorted(vals)
            lines.append("%-28s %8.2f %8.2f %8.2f %8.2f" % (
                name, sum(s) / len(s), percentile(s, 0.5), percentile(s, 0.95), s[-1]))
        return "\n".join(lines)
 