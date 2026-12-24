r"""Prints what is inside a .glb 3D model: node tree, skeleton (skins), meshes, animations.

    python tools/inspect_glb.py path\to\hand.glb
    python tools/inspect_glb.py hand.glb --all        # do not cut long node lists

Uses only the Python standard library. We need this because a hand can only copy your
fingers if the model has joints (a skeleton, or separate finger parts arranged in a
hierarchy). A single solid mesh cannot bend.
"""
import json
import struct
import sys

JSON_CHUNK = 0x4E4F534A


def load_glb(path):
    with open(path, "rb") as f:
        data = f.read()
    if len(data) < 12:
        raise SystemExit("This file is too small to be a .glb model.")
    magic, version, _length = struct.unpack_from("<4sII", data, 0)
    if magic != b"glTF":
        raise SystemExit("This is not a .glb file (missing glTF header).")
    offset, gltf = 12, None
    while offset + 8 <= len(data):
        chunk_len, chunk_type = struct.unpack_from("<II", data, offset)
        offset += 8
        if chunk_type == JSON_CHUNK:
            gltf = json.loads(data[offset:offset + chunk_len].decode("utf-8"))
        offset += chunk_len
    if gltf is None:
        raise SystemExit("No JSON chunk found in the file.")
    return gltf, len(data), version


def fmt_vec(v, digits=3):
    return "(" + ", ".join(("%.*f" % (digits, x)) for x in v) + ")"


def node_label(node, idx, joints):
    tags = []
    if "mesh" in node:
        tags.append("mesh")
    if "skin" in node:
        tags.append("skinned")
    if idx in joints:
        tags.append("JOINT")
    if "camera" in node:
        tags.append("camera")
    extra = []
    if "translation" in node and any(abs(x) > 1e-9 for x in node["translation"]):
        extra.append("t=" + fmt_vec(node["translation"]))
    if "rotation" in node and any(abs(x) > 1e-9 for x in node["rotation"][:3]):
        extra.append("rot=" + fmt_vec(node["rotation"]))
    if "scale" in node and any(abs(x - 1) > 1e-9 for x in node["scale"]):
        extra.append("scale=" + fmt_vec(node["scale"]))
    name = node.get("name", "<unnamed #%d>" % idx)
    return "%s%s%s" % (name, (" [" + ",".join(tags) + "]") if tags else "",
                       ("  " + " ".join(extra)) if extra else "")


def main():
    args = [a for a in sys.argv[1:] if not a.startswith("--")]
    show_all = "--all" in sys.argv
    if not args:
        raise SystemExit(__doc__)
    gltf, size, version = load_glb(args[0])

    nodes = gltf.get("nodes", [])
    skins = gltf.get("skins", [])
    meshes = gltf.get("meshes", [])
    anims = gltf.get("animations", [])
    joints = set()
    for s in skins:
        joints.update(s.get("joints", []))
    mesh_nodes = [i for i, n in enumerate(nodes) if "mesh" in n]

    print("File: %s  (%.2f MB, glTF %s)" % (args[0], size / 1e6, version))
    print("Generator:", gltf.get("asset", {}).get("generator", "unknown"))
    print("Scenes %d | nodes %d | meshes %d (used by %d nodes) | skins %d | animations %d | materials %d"
          % (len(gltf.get("scenes", [])), len(nodes), len(meshes), len(mesh_nodes), len(skins),
             len(anims), len(gltf.get("materials", []))))

    # overall size of the model from the POSITION accessors' min/max
    lo = [1e30] * 3
    hi = [-1e30] * 3
    accessors = gltf.get("accessors", [])
    for m in meshes:
        for prim in m.get("primitives", []):
            a = prim.get("attributes", {}).get("POSITION")
            if a is not None and "min" in accessors[a] and "max" in accessors[a]:
                for k in range(3):
                    lo[k] = min(lo[k], accessors[a]["min"][k])
                    hi[k] = max(hi[k], accessors[a]["max"][k])
    if lo[0] < 1e29:
        print("Raw mesh extent (model units, before node transforms): x %.3f  y %.3f  z %.3f"
              % (hi[0] - lo[0], hi[1] - lo[1], hi[2] - lo[2]))

    print("\n--- Node tree (names matter: we map them to fingers) ---")
    children = {i: n.get("children", []) for i, n in enumerate(nodes)}
    has_parent = {c for cs in children.values() for c in cs}
    roots = [i for i in range(len(nodes)) if i not in has_parent]
    lines = []

    def walk(i, depth):
        lines.append("  " * depth + "- " + node_label(nodes[i], i, joints))
        for c in children[i]:
            walk(c, depth + 1)

    for r in roots:
        walk(r, 0)
    limit = len(lines) if show_all else 150
    print("\n".join(lines[:limit]))
    if len(lines) > limit:
        print("... %d more lines (run with --all to see everything)" % (len(lines) - limit))

    if skins:
        print("\n--- Skeletons (skins) ---")
        for si, s in enumerate(skins):
            js = s.get("joints", [])
            names = [nodes[j].get("name", "#%d" % j) for j in js]
            print("skin %d: %d joints: %s%s" % (si, len(js), ", ".join(names[:30]),
                                               " ..." if len(names) > 30 else ""))
    if anims:
        print("\n--- Animations ---")
        for a in anims:
            print("  %s (%d channels)" % (a.get("name", "<unnamed>"), len(a.get("channels", []))))

    print("\n--- Verdict ---")
    if skins:
        print("RIGGED: the model has a skeleton with %d joints. We can rotate those joints directly." % len(joints))
    elif len(mesh_nodes) > 1:
        print("SEGMENTED: no skeleton, but %d separate mesh parts. If they are arranged as a hierarchy "
              "(finger segment inside finger segment, pivot at each knuckle) we can rotate them." % len(mesh_nodes))
    else:
        print("SOLID: one mesh and no skeleton. The fingers cannot bend as is; the model needs rigging "
              "(for example in Blender) or we need a different model.")


if __name__ == "__main__":
    main()
