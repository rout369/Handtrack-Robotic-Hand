"""Replays a recorded .jsonl as a live stream on stdout, so the C++ analyzer can be
tested and benchmarked without a camera.
 
    python3 python/replay_source.py data/open_palm_w1.jsonl | ./cpp/build/stream_analyzer
    python3 python/replay_source.py data/open_palm_w1.jsonl --fast | ./cpp/build/stream_analyzer
 
--fast sends as quickly as possible: use it to measure throughput (C++ ms per frame),
not latency, because the pipe fills up and frames queue.
"""
import argparse
import json
import sys
import time
 
from protocol import write_line
 
 
def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("path")
    ap.add_argument("--fps", type=float, default=30.0, help="send rate (default 30)")
    ap.add_argument("--fast", action="store_true", help="no pacing, send as fast as possible")
    ap.add_argument("--loop", type=int, default=1, help="how many times to play the file")
    args = ap.parse_args()
 
    with open(args.path, "r", encoding="utf-8") as f:
        lines = [ln for ln in f if ln.strip()]
 
    out = sys.stdout.buffer
    interval = 1.0 / args.fps
    next_t = time.perf_counter()
    sent = 0
    try:
        for _ in range(args.loop):
            for ln in lines:
                rec = json.loads(ln)
                rec["t_capture_ns"] = time.time_ns()  # pretend the frame was just captured
                rec.setdefault("infer_ms", 0.0)
                write_line(out, rec)
                sent += 1
                if not args.fast:
                    next_t += interval
                    delay = next_t - time.perf_counter()
                    if delay > 0:
                        time.sleep(delay)
    except BrokenPipeError:
        pass
    print("replay_source: sent %d frames" % sent, file=sys.stderr)
 
 
if __name__ == "__main__":
    main()
 