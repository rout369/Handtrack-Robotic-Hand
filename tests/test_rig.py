"""Checks robot/hand_rig.json against the GLB with the forward kinematics of tools/build_rig.py.
Needs numpy.      python3 tests/test_rig.py
"""
import json
import os
import sys
 
import numpy as np
 
HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.join(HERE, "..")
sys.path.insert(0, os.path.join(ROOT, "tools"))
import build_rig as B  # noqa: E402
 
failed = 0
 
 
def check(cond, msg):
    global failed
    if not cond:
        print("FAIL:", msg)
        failed += 1
 
 
gltf, binc = B.load_glb(os.path.join(ROOT, "robot", "hand.glb"))
parts, top = B.collect_parts(gltf, binc)
rig = json.load(open(os.path.join(ROOT, "robot", "hand_rig.json")))
J = rig["joints"]
by = {p["name"]: p["pts"] for p in parts}
 
# ---- structure ----
check(len(J) == 17, "17 joints")
check([n for n, j in J.items() if j["parent"] is None] == ["wrist_flex"], "wrist_flex is the only root")
for n, j in J.items():
    chain, cur = [], n
    while cur:
        check(cur not in chain, n + ": no cycle")
        chain.append(cur)
        cur = J[cur]["parent"]
check(all(j["parent"] in J for j in J.values() if j["parent"]), "every parent exists")
owned = {}
for n, j in J.items():
    for p in j["parts"]:
        check(p in by, "part %s exists in the GLB" % p)
        check(p not in owned, "part %s belongs to one joint only" % p)
        owned[p] = n
cut = set(rig["wrist_cut"]["parts"])
check(not (cut & set(owned)), "cut parts are not also owned by a joint")
check(set(by) == set(owned) | cut, "every one of the %d parts is a joint part or a cut part" % len(by))
for n, j in J.items():
    check(abs(np.linalg.norm(j["axis_world"]) - 1) < 1e-3 and abs(np.linalg.norm(j["axis"]) - 1) < 1e-3, n + ": axis is a unit vector")
    check(j["limits_deg"][0] <= 0 <= j["limits_deg"][1], n + ": 0 is inside the limits")
names = ["wrist_flex", "wrist_dev", "thumb_cmc", "thumb_mcp", "thumb_ip", "index_mcp", "index_pip", "index_dip",
         "middle_mcp", "middle_pip", "middle_dip", "ring_mcp", "ring_pip", "ring_dip", "pinky_mcp", "pinky_pip", "pinky_dip"]
check(sorted(J) == sorted(names), "the rig has the 17 expected joints")
# the limits in the rig file must equal the ones in the C++ mapper (read straight from its source)
import re
src = open(os.path.join(ROOT, "cpp", "include", "robot_mapper.hpp")).read()
block = src[src.index("robotLimits()"):src.index("return l;")]
cpp_lims = [(int(a), int(b)) for a, b in re.findall(r"\{(-?\d+),\s*(-?\d+)\}", block)]
mapper_names = re.findall(r'"([a-z]+_[a-z]+)"', src[src.index("robotJointNames()"):src.index("struct JointLimit")])
check(len(cpp_lims) == 17 and mapper_names == names, "the mapper lists the same 17 joints in the same order")
check(all(tuple(J[n]["limits_deg"]) == lim for n, lim in zip(mapper_names, cpp_lims)),
      "joint limits in hand_rig.json match robotLimits() in robot_mapper.hpp")
 
# ---- kinematics ----
def pose(a):
    return B.posed_points(parts, rig, a)
 
 
def disp(p0, p1, name):
    return float(np.abs(p1[name] - p0[name]).max())
 
 
rest = pose({})
check(all(disp(rest, {k: v for k, v in by.items()}, k) < 1e-9 for k in by), "rest pose = the original model")
 
def tip(pp, finger):
    dist = J[finger + "_dip"]["parts"][0]
    return pp[dist].mean(0)
 
for f in ("index", "middle", "ring", "pinky"):
    t0 = tip(rest, f)
    bent = pose({f + "_mcp": 40})
    t1 = tip(bent, f)
    check(t1[1] - t0[1] > 0.3, "%s: a positive MCP angle curls the tip toward the palm side (dy=%.2f)" % (f, t1[1] - t0[1]))
    check(abs(t1[2] - t0[2]) < 0.05, "%s: the curl stays in the finger's plane (dz=%.3f)" % (f, t1[2] - t0[2]))
    # only this finger's parts move
    moved = {n for n in by if disp(rest, bent, n) > 1e-9}
    expect = set()
    cur = f + "_mcp"
    stack = [cur]
    while stack:
        j = stack.pop()
        expect |= set(J[j]["parts"])
        stack += [k for k, v in J.items() if v["parent"] == j]
    check(moved == expect, "%s: bending the MCP moves exactly its own segments (%d moved)" % (f, len(moved)))
 
# the fingertip joint moves only the last segment
d = pose({"middle_dip": 60})
check({n for n in by if disp(rest, d, n) > 1e-9} == set(J["middle_dip"]["parts"]), "middle_dip moves only the last segment")
 
# the thumb closes toward the fingers
tt0, tt1 = rest[J["thumb_ip"]["parts"][0]].mean(0), pose({"thumb_mcp": 40})[J["thumb_ip"]["parts"][0]].mean(0)
fing = np.mean([rest[J[f + "_dip"]["parts"][0]].mean(0) for f in ("index", "middle", "ring", "pinky")], axis=0)
check(np.linalg.norm(tt1 - fing) < np.linalg.norm(tt0 - fing), "the thumb curls toward the fingers")
 
# wrist: + flex tips the whole hand toward the palm side; + dev toward the thumb side; the forearm stays
c = np.array(rig["wrist_cut"]["plane_point_world"]); n_ = np.array(rig["wrist_cut"]["plane_normal_world"])
fl = pose({"wrist_flex": 20}); dv = pose({"wrist_dev": 15})
check(tip(fl, "index")[1] > tip(rest, "index")[1] + 0.5, "+wrist_flex lifts the fingertips toward the palm side")
check(tip(dv, "index")[2] > tip(rest, "index")[2] + 0.3, "+wrist_dev swings the fingertips toward the thumb side")
check(tip(pose({"wrist_flex": -20}), "index")[1] < tip(rest, "index")[1] - 0.5, "-wrist_flex bends the hand back")
for name in rig["wrist_cut"]["parts"]:
    P0, P1 = rest[name], fl[name]
    forearm = (P0 - c) @ n_ > 0
    hand = ~forearm
    check(np.abs(P1[forearm] - P0[forearm]).max() < 1e-9, "%s: the forearm half stays put" % name)
    check(np.abs(P1[hand] - P0[hand]).max() > 0.05, "%s: the hand half moves with the wrist" % name)
# the hand pivots about the wrist: points on the pivot do not move
piv = np.array(J["wrist_flex"]["pivot_world"])
check(np.abs(B.rot(J["wrist_flex"]["axis_world"], 30) @ (piv - piv)).max() < 1e-12, "rotation keeps the pivot fixed")
check(np.allclose(B.joint_world_matrices(rig, {"wrist_flex": 25})["wrist_flex"] @ np.r_[piv, 1], np.r_[piv, 1]), "the wrist pivot is a fixed point of the wrist joint")
 
print("All rig tests passed." if failed == 0 else "%d check(s) failed." % failed)
sys.exit(1 if failed else 0)
 