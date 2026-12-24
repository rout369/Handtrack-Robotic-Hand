r"""Builds the joint description (rig) of the robotic-hand GLB: where each finger hinges,
which way it turns, and which parts move with it. The GLB itself has no skeleton, only
83 loose parts with generic names, so the joints are worked out from the geometry.

    python tools/build_rig.py robot/hand.glb                     # writes robot/hand_rig.json
    python tools/build_rig.py robot/hand.glb --preview out.png   # also renders posed hands
    python tools/build_rig.py robot/hand.glb --wrist-x 3.0       # where the wrist hinges (along the forearm)

Joints: 3 per finger, 3 for the thumb, plus the wrist (bend forward/back, and swing sideways).
The palm and forearm are partly the same mesh, so those parts are cut at the wrist plane:
the hand-side half moves with the wrist, the forearm-side half stays.

Needs numpy (and matplotlib for --preview).
"""
import argparse
import json
import struct
import sys

import numpy as np

# ----------------------------------------------------------------------------- GLB reading
def load_glb(path):
    data = open(path, "rb").read()
    off, gltf, binc = 12, None, None
    while off + 8 <= len(data):
        n, t = struct.unpack_from("<II", data, off)
        off += 8
        if t == 0x4E4F534A:
            gltf = json.loads(data[off:off + n])
        elif t == 0x004E4942:
            binc = data[off:off + n]
        off += n
    return gltf, binc


def read_accessor(gltf, binc, idx):
    a = gltf["accessors"][idx]
    bv = gltf["bufferViews"][a["bufferView"]]
    comps = {"SCALAR": 1, "VEC2": 2, "VEC3": 3, "VEC4": 4}[a["type"]]
    dt = {5126: np.float32, 5123: np.uint16, 5125: np.uint32, 5121: np.uint8}[a["componentType"]]
    size = np.dtype(dt).itemsize
    start = bv.get("byteOffset", 0) + a.get("byteOffset", 0)
    stride = bv.get("byteStride") or comps * size
    if stride == comps * size:
        return np.frombuffer(binc, dtype=dt, count=a["count"] * comps, offset=start).reshape(a["count"], comps)
    out = np.empty((a["count"], comps), dtype=dt)
    for i in range(a["count"]):
        out[i] = np.frombuffer(binc, dtype=dt, count=comps, offset=start + i * stride)
    return out


def node_matrix(n):
    if "matrix" in n:
        return np.array(n["matrix"], dtype=float).reshape(4, 4).T  # glTF stores column-major
    M = np.eye(4)
    if "scale" in n:
        M = np.diag(list(n["scale"]) + [1.0]) @ M
    if "rotation" in n:
        x, y, z, w = n["rotation"]
        R = np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                      [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                      [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])
        T = np.eye(4)
        T[:3, :3] = R
        M = T @ M
    if "translation" in n:
        T = np.eye(4)
        T[:3, 3] = n["translation"]
        M = T @ M
    return M


def collect_parts(gltf, binc):
    """Every child of the 'Root' node is one part (made of 1-3 sub-meshes)."""
    nodes = gltf["nodes"]
    top = nodes[gltf["scenes"][0]["nodes"][0]]          # 'Sketchfab_model' (carries the axis flip)
    top_m = node_matrix(top)
    root_idx = top["children"][0]
    parts = []
    for ci in nodes[root_idx]["children"]:
        n = nodes[ci]
        W = top_m @ node_matrix(nodes[root_idx]) @ node_matrix(n)
        pts = []
        for sub in n.get("children", []):
            for prim in gltf["meshes"][nodes[sub]["mesh"]]["primitives"]:
                P = read_accessor(gltf, binc, prim["attributes"]["POSITION"]).astype(float)
                pts.append((W @ np.c_[P, np.ones(len(P))].T).T[:, :3])
        parts.append({"name": n["name"], "pts": np.vstack(pts)})
    return parts, top_m


def center(p):
    return (p["pts"].min(0) + p["pts"].max(0)) / 2


def hinge_axis(p):
    """Axis of a round hinge part (pin or disc).

    A cylinder's vertices spread equally in the two directions across it, and differently along
    its axis. So the axis is the principal direction whose spread is the odd one out: the
    smallest for a flat disc, the largest for a pin that is longer than it is wide.
    """
    c = p["pts"] - p["pts"].mean(0)
    w, v = np.linalg.eigh(np.cov(c.T))
    gaps = [min(abs(w[k] - w[j]) for j in range(3) if j != k) for k in range(3)]
    return v[:, int(np.argmax(gaps))], w


def unit(v):
    return v / np.linalg.norm(v)


# ----------------------------------------------------------------------------- rig building
WRIST_LIMITS = {"wrist_flex": [-70, 80], "wrist_dev": [-30, 20]}   # human ranges: + = toward palm / toward thumb


def build_rig(parts, top_m, wrist_x=3.0):
    by_name = {p["name"]: p for p in parts}
    root_m = np.linalg.inv(top_m)
    pins = [p for p in parts if p["name"].startswith("Cylinder.") and len(p["pts"]) == 578]
    thumb_pins = sorted([p for p in pins if center(p)[2] > 1.0], key=lambda p: -center(p)[0])
    finger_pins = [p for p in pins if center(p)[2] <= 1.0]
    cubes = [p for p in parts if p["name"].startswith("Cube.") and len(p["pts"]) in (271, 295, 338)]

    # four fingers = four rows of pins along z; the thumb is on the +z side, so descending z = index..pinky
    zs = sorted({round(center(p)[2], 1) for p in finger_pins}, reverse=True)
    assert len(zs) == 4, "expected 4 finger rows, found %s" % zs
    finger_names = ["index", "middle", "ring", "pinky"]
    P_up = np.array([0.0, 1.0, 0.0])        # palm side: where the thumb sits relative to the fingers (+y)

    joints = {}
    claimed = set()

    def to_root(c, a):
        return (root_m @ np.r_[c, 1])[:3], root_m[:3, :3] @ a

    def add_joint(name, parent, pivot, axis, w, moved, limits):
        pr, ar = to_root(pivot, axis)
        joints[name] = {
            "parent": parent,
            "pivot_world": np.round(pivot, 5).tolist(), "axis_world": np.round(axis, 5).tolist(),
            "pivot": np.round(pr, 5).tolist(), "axis": np.round(ar, 5).tolist(),
            "parts": [q["name"] for q in moved], "limits_deg": limits,
            "axis_eigenvalues": np.round(w, 5).tolist(),
        }
        claimed.update(q["name"] for q in moved)

    def closing_axis(pin, tip_center, closing_dir):
        c, (a, w) = center(pin), hinge_axis(pin)
        a = unit(a)
        if np.dot(np.cross(a, tip_center - c), closing_dir) < 0:   # make a positive angle CLOSE the finger
            a = -a
        return c, a, w

    # ---- wrist: two hinges at the neck between palm and forearm ----
    tube = by_name["Cylinder"]                                  # the forearm tube
    tv = tube["pts"]
    forearm_dir_all = unit(np.linalg.eigh(np.cov((tv - tv.mean(0)).T))[1][:, -1])   # long axis of the tube
    forearm_dir_all = forearm_dir_all if forearm_dir_all[0] > 0 else -forearm_dir_all  # points away from the fingers
    near = tv[np.abs((tv - tv.mean(0)) @ forearm_dir_all - ((np.array([wrist_x, 0, 0]) - tv.mean(0)) @ forearm_dir_all)) < 0.25]
    wrist_c = np.array([wrist_x, near[:, 1].mean(), near[:, 2].mean()])
    d_fingers = -forearm_dir_all                                # from the wrist toward the fingertips

    # reference finger for the 'close' direction and the thumb side
    row0 = sorted([p for p in finger_pins if round(center(p)[2], 1) == zs[0]], key=lambda p: -center(p)[0])
    f_pin = row0[1]
    f_axis = unit(hinge_axis(f_pin)[0])
    if np.dot(np.cross(f_axis, d_fingers), P_up) < 0:
        f_axis = -f_axis                                        # + angle swings the hand toward the palm side
    finger_centroid = np.mean([center(c) for c in cubes], axis=0)
    thumb_centroid = np.mean([center(by_name[n]) for n in ("Cube.017", "Cube.018", "Cube.019")], axis=0)
    side = (thumb_centroid - finger_centroid)
    side = unit(side - np.dot(side, d_fingers) * d_fingers - np.dot(side, P_up) * P_up)   # toward the thumb, across the palm
    dev_axis = unit(np.cross(d_fingers, side))                  # + angle swings the fingertips toward the thumb side

    add_joint("wrist_flex", None, wrist_c, f_axis, np.zeros(3), [], WRIST_LIMITS["wrist_flex"])
    add_joint("wrist_dev", "wrist_flex", wrist_c, dev_axis, np.zeros(3), [], WRIST_LIMITS["wrist_dev"])

    # parts that are not fingers: hand side (moves with the wrist), forearm side (stays), or straddling the wrist (cut in two)
    cut_normal_world = forearm_dir_all                          # points toward the forearm
    plane_p = wrist_c
    for fi, z in enumerate(zs):
        fname = finger_names[fi]
        row_pins = sorted([p for p in finger_pins if round(center(p)[2], 1) == z], key=lambda p: -center(p)[0])
        row_cubes = sorted([c for c in cubes if abs(center(c)[2] - z) < 0.2], key=lambda c: -center(c)[0])
        assert len(row_pins) == 3 and len(row_cubes) == 3, (fname, len(row_pins), len(row_cubes))
        mcp, pip, dip = row_pins
        prox, mid, dist = row_cubes
        for jn, pin, par, moved, lim in ((fname + "_mcp", mcp, "wrist_dev", [prox, pip], [0, 90]),
                                         (fname + "_pip", pip, fname + "_mcp", [mid, dip], [0, 110]),
                                         (fname + "_dip", dip, fname + "_pip", [dist], [0, 80])):
            c, a, w = closing_axis(pin, center(dist), P_up)
            add_joint(jn, par, c, a, w, moved, lim)

    # thumb: turntable disc at the base, then two hinge pins
    sphere, disc = by_name["Sphere.008"], by_name["Cylinder.002"]
    tcubes = sorted([by_name[n] for n in ("Cube.017", "Cube.018", "Cube.019")],
                    key=lambda c: np.linalg.norm(center(c) - center(sphere)))
    base_blk, prox, dist = tcubes
    tmcp, tip_pin = thumb_pins
    closing = unit(finger_centroid - center(dist))
    _, a, w = closing_axis(disc, center(dist), closing)
    add_joint("thumb_cmc", "wrist_dev", center(sphere), a, w, [base_blk, tmcp], [0, 60])
    c, a, w = closing_axis(tmcp, center(dist), closing)
    add_joint("thumb_mcp", "thumb_cmc", c, a, w, [prox, tip_pin], [0, 70])
    c, a, w = closing_axis(tip_pin, center(dist), closing)
    add_joint("thumb_ip", "thumb_mcp", c, a, w, [dist], [0, 80])

    # remaining parts: classify against the wrist plane
    split_parts, hand_side = [], []
    for p in parts:
        if p["name"] in claimed:
            continue
        along = (p["pts"] - plane_p) @ cut_normal_world
        if along.max() <= 0.0:
            hand_side.append(p)
        elif along.min() < 0.0:
            split_parts.append(p["name"])
    joints["wrist_dev"]["parts"] = [p["name"] for p in hand_side]   # palm plate, thumb ball, MCP pins ...
    pr, nr = to_root(plane_p, cut_normal_world)
    return {
        "model": "hand.glb",
        "note": "pivot/axis are in the frame of the GLB 'Root' node; *_world are after the Sketchfab axis flip. "
                "Positive angle: fingers/thumb CLOSE, wrist_flex bends toward the palm, wrist_dev swings toward the thumb. "
                "Limits are provisional (degrees).",
        "root_matrix_column_major": top_m.T.reshape(-1).round(6).tolist(),
        "fingers": {f: [f + "_mcp", f + "_pip", f + "_dip"] for f in finger_names},
        "thumb": ["thumb_cmc", "thumb_mcp", "thumb_ip"],
        "wrist": ["wrist_flex", "wrist_dev"],
        "joints": joints,
        # these parts straddle the wrist: the half on the hand side of the plane moves with 'wrist_dev', the other half stays
        "wrist_cut": {"parts": sorted(split_parts), "plane_point_world": np.round(plane_p, 5).tolist(),
                      "plane_normal_world": np.round(cut_normal_world, 5).tolist(),
                      "plane_point": np.round(pr, 5).tolist(), "plane_normal": np.round(nr, 5).tolist(),
                      "moving_joint": "wrist_dev"},
    }


# ----------------------------------------------------------------------------- forward kinematics (for the preview / tests)
def rot(axis, deg):
    a = unit(np.asarray(axis, float))
    t = np.radians(deg)
    K = np.array([[0, -a[2], a[1]], [a[2], 0, -a[0]], [-a[1], a[0], 0]])
    return np.eye(3) + np.sin(t) * K + (1 - np.cos(t)) * (K @ K)


def joint_world_matrices(rig, angles):
    """4x4 matrix per joint = parent's matrix times a rotation about this joint's rest pivot."""
    mats = {}

    def get(name):
        if name in mats:
            return mats[name]
        j = rig["joints"][name]
        T = np.eye(4)
        T[:3, :3] = rot(j["axis_world"], angles.get(name, 0.0))
        c = np.array(j["pivot_world"])
        T[:3, 3] = c - T[:3, :3] @ c
        mats[name] = (get(j["parent"]) if j["parent"] else np.eye(4)) @ T
        return mats[name]

    for n in rig["joints"]:
        get(n)
    return mats


def posed_points(parts, rig, angles):
    """angles: {joint_name: degrees}. Returns {part_name: points} after bending."""
    mats = joint_world_matrices(rig, angles)
    owner = {}
    for jn, j in rig["joints"].items():
        for pn in j["parts"]:
            owner[pn] = jn
    cut = rig["wrist_cut"]
    n_, p0 = np.array(cut["plane_normal_world"]), np.array(cut["plane_point_world"])
    out = {}
    for p in parts:
        P = p["pts"]
        if p["name"] in cut["parts"]:
            M = mats[cut["moving_joint"]]
            moved = (np.c_[P, np.ones(len(P))] @ M.T)[:, :3]
            out[p["name"]] = np.where(((P - p0) @ n_ < 0)[:, None], moved, P)
        elif p["name"] in owner:
            out[p["name"]] = (np.c_[P, np.ones(len(P))] @ mats[owner[p["name"]]].T)[:, :3]
        else:
            out[p["name"]] = P.copy()
    return out


def preview(parts, rig, path):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    fist = {**{f + s: v for f in ("index", "middle", "ring", "pinky") for s, v in (("_mcp", 80), ("_pip", 100), ("_dip", 70))},
            "thumb_cmc": 40, "thumb_mcp": 40, "thumb_ip": 50}
    poses = {
        "rest": {},
        "fist": fist,
        "wrist bends to palm +45": {"wrist_flex": 45},
        "wrist bends back -45": {"wrist_flex": -45},
        "wrist toward thumb +20": {"wrist_dev": 20},
        "wrist away from thumb -30": {"wrist_dev": -30},
    }
    rng = np.random.default_rng(0)
    cut = set(rig["wrist_cut"]["parts"])
    fig, axs = plt.subplots(2, len(poses), figsize=(4.2 * len(poses), 8))
    for col, (title, ang) in enumerate(poses.items()):
        pts = posed_points(parts, rig, ang)
        for row, (a, b, la, lb) in enumerate([(0, 1, "x", "y (side view)"), (0, 2, "x", "z (top view)")]):
            ax = axs[row][col]
            for n, P in pts.items():
                smp = P[rng.choice(len(P), min(len(P), 500), replace=False)]
                ax.scatter(smp[:, a], smp[:, b], s=1.0, c="tab:orange" if n in cut else "tab:blue", alpha=.6)
            ax.set_title(title if row == 0 else "", fontsize=9); ax.set_xlabel(la); ax.set_ylabel(lb)
            ax.set_aspect("equal"); ax.set_xlim(-3, 5); ax.grid(alpha=.3)
    plt.tight_layout()
    plt.savefig(path, dpi=55)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("glb")
    ap.add_argument("--out", default=None, help="rig json path (default: next to the GLB as hand_rig.json)")
    ap.add_argument("--preview", help="write a PNG showing the hand in a few poses")
    ap.add_argument("--wrist-x", type=float, default=3.0, help="where the wrist hinges along the forearm (model units)")
    args = ap.parse_args()
    gltf, binc = load_glb(args.glb)
    parts, top_m = collect_parts(gltf, binc)
    rig = build_rig(parts, top_m, args.wrist_x)
    out = args.out or args.glb.rsplit(".", 1)[0] + "_rig.json"
    with open(out, "w") as f:
        json.dump(rig, f, indent=1)
    print("wrote", out)
    for name, j in rig["joints"].items():
        print("%-11s parent %-11s pivot %-27s axis %-24s parts %s" % (name, j["parent"], j["pivot_world"], j["axis_world"], j["parts"]))
    print("cut at the wrist:", rig["wrist_cut"]["parts"])
    if args.preview:
        preview(parts, rig, args.preview)
        print("wrote", args.preview)


if __name__ == "__main__":
    main()
