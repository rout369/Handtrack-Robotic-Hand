/* Robot hand viewer: loads robot/hand.glb, builds the joints from robot/hand_rig.json, and moves them
 * from the live pose stream (WebSocket) or from the sliders. */
(function () {
  'use strict';
  var $ = function (id) { return document.getElementById(id); };
  var msgEl = $('msg');
  var params = new URLSearchParams(location.search);
  var wsPort = params.get('ws') || '8765';
 
  if (!window.WebGLRenderingContext) { msgEl.textContent = 'This browser has no WebGL.'; return; }
 
  // ---------------------------------------------------------------- scene
  var holder = $('view');
  var renderer = new THREE.WebGLRenderer({ antialias: true });
  renderer.setPixelRatio(Math.min(window.devicePixelRatio || 1, 2));
  holder.appendChild(renderer.domElement);
  var scene = new THREE.Scene();
  scene.background = new THREE.Color(0x14171c);
  scene.add(new THREE.HemisphereLight(0xffffff, 0x334455, 0.9));
  var key = new THREE.DirectionalLight(0xffffff, 1.1); key.position.set(4, 8, 10); scene.add(key);
  var fill = new THREE.DirectionalLight(0x88aaff, 0.5); fill.position.set(-8, 2, -6); scene.add(fill);
  var camera = new THREE.PerspectiveCamera(40, 1, 0.1, 500);
  var controls = new THREE.OrbitControls(camera, renderer.domElement);
  controls.enableDamping = true;
 
  function resize() {
    var w = window.innerWidth, h = window.innerHeight;
    renderer.setSize(w, h);
    camera.aspect = w / h;
    camera.updateProjectionMatrix();
  }
  window.addEventListener('resize', resize);
  resize();
 
  // ---------------------------------------------------------------- model
  var rig = null, handRig = null, ctl = null, center = new THREE.Vector3(), size = 8;
  var sliders = {};
 
  function setView(dir) {
    camera.position.copy(center).addScaledVector(dir.clone().normalize(), size * 1.9);
    controls.target.copy(center);
    controls.update();
  }
 
  function buildSliders() {
    var groups = [['Wrist', ['wrist_flex', 'wrist_dev']], ['Thumb', ['thumb_cmc', 'thumb_mcp', 'thumb_ip']],
                  ['Index', ['index_mcp', 'index_pip', 'index_dip']], ['Middle', ['middle_mcp', 'middle_pip', 'middle_dip']],
                  ['Ring', ['ring_mcp', 'ring_pip', 'ring_dip']], ['Pinky', ['pinky_mcp', 'pinky_pip', 'pinky_dip']]];
    var host = $('sliders');
    groups.forEach(function (g) {
      var h = document.createElement('h2'); h.textContent = g[0]; host.appendChild(h);
      g[1].forEach(function (name) {
        var lim = rig.joints[name].limits_deg;
        var row = document.createElement('div'); row.className = 'row';
        var label = document.createElement('label'); label.textContent = name.replace(g[0].toLowerCase() + '_', '');
        var input = document.createElement('input'); input.type = 'range'; input.min = lim[0]; input.max = lim[1]; input.step = 0.5; input.value = 0;
        var val = document.createElement('span'); val.className = 'val'; val.textContent = '0';
        input.addEventListener('input', function () {
          ctl.setManual(name, parseFloat(input.value));
          $('live').checked = false;
        });
        row.appendChild(label); row.appendChild(input); row.appendChild(val); host.appendChild(row);
        sliders[name] = { input: input, val: val };
      });
    });
  }
 
  function start(gltf) {
    // turn the model so the palm faces the viewer with the fingers pointing up
    var wrapper = new THREE.Group();
    wrapper.matrixAutoUpdate = false;
    wrapper.matrix.set(0, 0, -1, 0,   -1, 0, 0, 0,   0, 1, 0, 0,   0, 0, 0, 1);
    wrapper.add(gltf.scene);
    scene.add(wrapper);
    wrapper.updateMatrixWorld(true);
 
    handRig = RigPose.buildRig(THREE, gltf.scene, rig);
    ctl = new PoseControl.PoseController(rig.joints, 0.03);
    buildSliders();
 
    var box = new THREE.Box3().setFromObject(wrapper);
    box.getCenter(center);
    size = box.getSize(new THREE.Vector3()).length() / 2;
    setView(new THREE.Vector3(0.25, 0.2, 1));
    msgEl.textContent = '';
    connect();
    requestAnimationFrame(frame);
  }
 
  fetch('../hand_rig.json').then(function (r) { return r.json(); }).then(function (j) {
    rig = j;
    new THREE.GLTFLoader().load('../hand.glb', start, undefined, function (e) { msgEl.textContent = 'Could not load hand.glb: ' + e; });
  }).catch(function (e) { msgEl.textContent = 'Could not load hand_rig.json: ' + e + ' (open this page through robot/server.py, not as a file)'; });
 
  // ---------------------------------------------------------------- live data
  var ws = null;
  function connect() {
    var link = $('h-link');
    try { ws = new WebSocket('ws://' + (location.hostname || 'localhost') + ':' + wsPort); } catch (e) { return; }
    ws.onopen = function () { link.textContent = 'connected'; link.className = 'ok'; };
    ws.onclose = function () { link.textContent = 'no connection (retrying)'; link.className = 'warn'; setTimeout(connect, 1000); };
    ws.onerror = function () { try { ws.close(); } catch (e) {} };
    ws.onmessage = function (ev) {
      var m; try { m = JSON.parse(ev.data); } catch (e) { return; }
      ctl.handleMessage(m, Date.now());
    };
  }
 
  // ---------------------------------------------------------------- controls
  $('live').addEventListener('change', function () { ctl.live = $('live').checked; });
  $('reset').addEventListener('click', function () { ctl.reset(); });
  $('v-palm').addEventListener('click', function () { setView(new THREE.Vector3(0.25, 0.2, 1)); });
  $('v-back').addEventListener('click', function () { setView(new THREE.Vector3(-0.25, 0.2, -1)); });
  $('v-side').addEventListener('click', function () { setView(new THREE.Vector3(-1, 0.2, 0.15)); });
 
  // ---------------------------------------------------------------- animation loop
  var last = performance.now(), hudAt = 0;
  function frame(now) {
    requestAnimationFrame(frame);
    var dt = Math.min(0.1, (now - last) / 1000);
    last = now;
 
    if ($('demo').checked) {                       // a slow wave through every joint
      var t = now / 1000, i = 0;
      ctl.live = false;
      for (var name in rig.joints) {
        var lim = rig.joints[name].limits_deg, mid = (lim[0] + lim[1]) / 2, amp = (lim[1] - lim[0]) / 2;
        ctl.target[name] = mid + amp * 0.85 * Math.sin(t * 0.9 + i * 0.5) * (name.indexOf('wrist') === 0 ? 0.6 : 1);
        i++;
      }
    } else if ($('live').checked) { ctl.live = true; }
 
    var cur = ctl.step(dt);
    for (var n in cur) {
      handRig.setAngle(n, cur[n]);
      var s = sliders[n];
      if (s) { s.val.textContent = cur[n].toFixed(0); if (ctl.live || $('demo').checked) s.input.value = cur[n]; }
    }
    controls.update();
    renderer.render(scene, camera);
 
    if (now - hudAt > 250) {
      hudAt = now;
      var st = ctl.stats, tr = $('h-track');
      if (st.messages === 0) { tr.textContent = '-'; tr.className = ''; }
      else if (st.status.indexOf('calibrating') === 0) { tr.textContent = 'calibrating - follow the terminal'; tr.className = 'warn'; }
      else if (st.hand) { tr.textContent = st.hand + (st.visible ? '' : ' (lost)'); tr.className = st.visible ? 'ok' : 'warn'; }
      else { tr.textContent = 'no hand'; tr.className = 'warn'; }
      $('h-rate').textContent = st.messages ? st.poseRate + ' /s' : '-';
      $('h-lat').textContent = st.latencyMs === null ? '-' : '~' + st.latencyMs.toFixed(0) + ' ms';
    }
  }
 
  // handy for debugging in the browser console and for the automated test
  window.HandTrackViewer = { scene: scene, controller: function () { return ctl; }, rig: function () { return handRig; } };
})();
 