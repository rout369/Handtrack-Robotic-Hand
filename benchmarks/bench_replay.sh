#!/usr/bin/env bash
# Benchmarks the Python -> C++ pipeline WITHOUT a camera, using a recorded clip.
# Run from the HandTrack/ folder inside WSL:
#   ./benchmarks/bench_replay.sh data/open_palm_w1.jsonl          # real-time pace (30 FPS)
#   ./benchmarks/bench_replay.sh data/open_palm_w1.jsonl --fast   # maximum throughput
set -euo pipefail
CLIP="${1:?usage: bench_replay.sh <clip.jsonl> [--fast]}"
MODE="${2:-}"
BIN="cpp/build/stream_analyzer"
[ -x "$BIN" ] || { echo "Build first: cd cpp && cmake -S . -B build && cmake --build build"; exit 1; }
mkdir -p benchmarks/results
OUT="benchmarks/results/$(basename "$CLIP" .jsonl)${MODE:+_fast}.txt"
{
  echo "clip: $CLIP  mode: ${MODE:-realtime}  date: $(date -u +%Y-%m-%dT%H:%M:%SZ)"
  python3 python/replay_source.py "$CLIP" $MODE | "$BIN" --print-every 0 --same-clock
} | tee "$OUT"
echo "saved to $OUT"
 