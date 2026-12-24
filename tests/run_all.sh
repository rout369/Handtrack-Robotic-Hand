#!/usr/bin/env bash
# Runs every automated test. Build the C++ first, then, from the HandTrack/ folder (in WSL):
#     bash tests/run_all.sh
# Tests that need an optional tool (numpy, websockets, node, jsdom) are skipped with a note.
cd "$(dirname "$0")/.."
BIN=cpp/build
pass=0; fail=0; skip=0
LOG=$(mktemp)
 
run() {
  name="$1"; shift
  if "$@" >"$LOG" 2>&1; then echo "PASS  $name"; pass=$((pass+1))
  else echo "FAIL  $name"; sed 's/^/        /' "$LOG" | tail -15; fail=$((fail+1)); fi
}
skipit() { echo "SKIP  $1   ($2)"; skip=$((skip+1)); }
 
[ -x "$BIN/test_vector3" ] || { echo "Build the C++ first:  cd cpp && cmake -S . -B build && cmake --build build"; exit 1; }
 
for t in vector3 loader geometry fingers filter mapper; do run "C++ test_$t" "$BIN/test_$t"; done
run "protocol (python)" python3 tests/test_protocol.py
run "robot pipeline: calibration, wrist, fingers" python3 tests/test_robot_pipeline.py "$BIN/stream_analyzer"
 
if python3 -c "import numpy" 2>/dev/null; then run "rig file + kinematics (numpy)" python3 tests/test_rig.py
else skipit "rig file + kinematics" "pip install numpy"; fi
 
if python3 -c "import websockets" 2>/dev/null; then run "server + WebSocket relay" python3 tests/test_server.py "$BIN/stream_analyzer"
else skipit "server + WebSocket relay" "pip install websockets"; fi
 
if command -v node >/dev/null 2>&1; then
  run "pose controller (node)" node tests/test_posecontrol.js
  if python3 -c "import numpy" 2>/dev/null; then run "browser rig vs python kinematics (node)" node tests/test_viewer_rig.js
  else skipit "browser rig vs python kinematics" "needs numpy"; fi
  if node -e "require('jsdom')" 2>/dev/null; then run "viewer page (node + jsdom)" node tests/test_viewer_page.js
  else skipit "viewer page" "npm install jsdom"; fi
else
  skipit "node tests" "install Node.js"
fi
 
echo; echo "$pass passed, $fail failed, $skip skipped"
rm -f "$LOG"
[ "$fail" -eq 0 ]
 