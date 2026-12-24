/* Builds the joint hierarchy of the robot hand on top of the loaded GLB and applies joint angles.
 *
 * The GLB has no skeleton: it is 36 loose parts. robot/hand_rig.json (made by tools/build_rig.py)
 * says where each joint hinges, which way it turns, and which parts move with it. This file
 *   1. cuts the palm/forearm parts at the wrist plane (hand half and forearm half),
 *   2. creates one Group per joint, nested like the hand (wrist -> fingers -> ...),
 *   3. moves every part into its joint's Group without changing where it sits,
 *   4. rotates a joint by rotating its Group about its pivot.
 *
 * Works in the browser and in Node (for tests). Needs three.js (r128) and the parsed rig JSON.
 */
(function (root) {
  'use strict';

  // three.js strips '.' from node names ('Cube.026' becomes 'Cube026'); the original name is kept in userData.name
  function nameOf(o) { return (o.userData && o.userData.name) || o.name; }

  function findNode(scene, name) {
    var found = null;
    scene.traverse(function (o) { if (!found && nameOf(o) === name) found = o; });
    return found;
  }

  // Splits one mesh in two by a plane (in the model frame). Triangles whose centre is on the
  // negative side of the plane go to the hand half. Returns {hand, arm} geometries.
  function splitMesh(THREE, mesh, frameInv, planePoint, planeNormal) {
    var g = mesh.geometry, pos = g.attributes.position;
    var idx = g.index ? g.index.array : null;
    var tris = (idx ? idx.length : pos.count) / 3;
    var M = new THREE.Matrix4().multiplyMatrices(frameInv, mesh.matrixWorld);
    var a = new THREE.Vector3(), b = new THREE.Vector3(), c = new THREE.Vector3();
    var hand = [], arm = [];
    for (var t = 0; t < tris; t++) {
      var i0 = idx ? idx[3 * t] : 3 * t, i1 = idx ? idx[3 * t + 1] : 3 * t + 1, i2 = idx ? idx[3 * t + 2] : 3 * t + 2;
      a.fromBufferAttribute(pos, i0).applyMatrix4(M);
      b.fromBufferAttribute(pos, i1).applyMatrix4(M);
      c.fromBufferAttribute(pos, i2).applyMatrix4(M);
      c.add(a).add(b).multiplyScalar(1 / 3).sub(planePoint);
      (c.dot(planeNormal) < 0 ? hand : arm).push(i0, i1, i2);
    }
    function make(list) {
      var geo = g.clone();
      geo.clearGroups();
      var Arr = pos.count > 65535 ? Uint32Array : Uint16Array;
      geo.setIndex(new THREE.BufferAttribute(new Arr(list), 1));
      return geo;
    }
    return { hand: make(hand), arm: make(arm), handTriangles: hand.length / 3, armTriangles: arm.length / 3, triangles: tris };
  }

  function buildRig(THREE, scene, rig) {
    scene.updateMatrixWorld(true);
    var rootNode = findNode(scene, 'Root');
    if (!rootNode) throw new Error("the GLB has no 'Root' node");
    var frame = rootNode.parent;               // the rig's pivots/axes are in this node's local frame
    var frameInv = new THREE.Matrix4().copy(frame.matrixWorld).invert();

    var parts = {};
    rootNode.children.slice().forEach(function (c) { parts[nameOf(c)] = c; });

    // 1. joint groups, parents first
    var groups = {};
    function make(name) {
      if (groups[name]) return groups[name];
      var j = rig.joints[name], g = new THREE.Group();
      g.name = 'joint_' + name;
      var pv = new THREE.Vector3().fromArray(j.pivot);
      if (j.parent) {
        var ppv = new THREE.Vector3().fromArray(rig.joints[j.parent].pivot);
        g.position.copy(pv).sub(ppv);          // position relative to the parent joint
        make(j.parent).add(g);
      } else {
        g.position.copy(pv);
        frame.add(g);
      }
      groups[name] = g;
      return g;
    }
    var jointNames = Object.keys(rig.joints);
    jointNames.forEach(make);
    frame.updateMatrixWorld(true);

    // 2. cut the parts that straddle the wrist; the hand half moves with the wrist
    var extra = {}, splitReport = {};
    var cut = rig.wrist_cut;
    if (cut && cut.parts.length) {
      var p0 = new THREE.Vector3().fromArray(cut.plane_point);
      var n = new THREE.Vector3().fromArray(cut.plane_normal).normalize();
      cut.parts.forEach(function (pn) {
        var node = parts[pn];
        if (!node) throw new Error('missing part ' + pn);
        var meshes = [];
        node.traverse(function (o) { if (o.isMesh) meshes.push(o); });
        splitReport[pn] = { hand: 0, arm: 0, total: 0 };
        meshes.forEach(function (m) {
          var s = splitMesh(THREE, m, frameInv, p0, n);
          var hm = new THREE.Mesh(s.hand, m.material);
          hm.name = m.name + '_hand';
          hm.position.copy(m.position); hm.quaternion.copy(m.quaternion); hm.scale.copy(m.scale);
          m.geometry = s.arm;
          m.parent.add(hm);
          hm.updateMatrixWorld(true);
          (extra[cut.moving_joint] = extra[cut.moving_joint] || []).push(hm);
          splitReport[pn].hand += s.handTriangles;
          splitReport[pn].arm += s.armTriangles;
          splitReport[pn].total += s.triangles;
        });
      });
    }

    // 3. move every part into its joint group (attach keeps its place in the world)
    jointNames.forEach(function (name) {
      var g = groups[name];
      rig.joints[name].parts.forEach(function (pn) {
        if (!parts[pn]) throw new Error('missing part ' + pn);
        g.attach(parts[pn]);
      });
      (extra[name] || []).forEach(function (m) { g.attach(m); });
    });
    frame.updateMatrixWorld(true);

    // 4. rotating a joint
    var axes = {};
    jointNames.forEach(function (name) { axes[name] = new THREE.Vector3().fromArray(rig.joints[name].axis).normalize(); });

    function setAngle(name, deg) {
      var j = rig.joints[name];
      if (!j || !isFinite(deg)) return null;
      var d = Math.min(j.limits_deg[1], Math.max(j.limits_deg[0], deg));
      groups[name].quaternion.setFromAxisAngle(axes[name], d * Math.PI / 180);
      return d;
    }
    function setAngles(map) { for (var k in map) setAngle(k, map[k]); }

    return { groups: groups, parts: parts, frame: frame, jointNames: jointNames, splitReport: splitReport,
             setAngle: setAngle, setAngles: setAngles };
  }

  var api = { buildRig: buildRig, splitMesh: splitMesh, nameOf: nameOf };
  if (typeof module !== 'undefined' && module.exports) module.exports = api;
  else root.RigPose = api;
})(typeof window !== 'undefined' ? window : this);
