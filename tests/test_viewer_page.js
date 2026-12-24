// Runs the REAL viewer page (robot/viewer/index.html + viewer.js) in a simulated browser (jsdom) with the real
// GLB and rig. Only the graphics card is replaced by a stub, so this checks the page logic: building the
// sliders, the live stream, easing, manual mode, demo mode and the status display. It cannot check how it looks.
//
//     npm install jsdom          (once, in any folder; then set NODE_PATH to its node_modules if needed)
//     node tests/test_viewer_page.js
const fs = require('fs'), path = require('path');
const { JSDOM, VirtualConsole } = require('jsdom');
const root = path.join(__dirname, '..');
const viewerDir = process.env.VIEWER_DIR || path.join(root, 'robot', 'viewer');
const read = (...p) => fs.readFileSync(path.join(...p), 'utf8');
 
let failed = 0;
const check = (c, m) => { if (!c) { console.log('FAIL:', m); failed++; } };
const sleep = ms => new Promise(r => setTimeout(r, ms));
 
const html = read(viewerDir, 'index.html').replace(/<script[^>]*><\/script>/g, '');
const errors = [];
const vc = new VirtualConsole();
vc.on('jsdomError', e => errors.push(String(e)));
vc.on('error', e => errors.push(String(e)));
const dom = new JSDOM(html, { runScripts: 'outside-only', pretendToBeVisual: true, virtualConsole: vc,
                              url: 'http://localhost:8000/viewer/index.html' });
const w = dom.window;
w.WebGLRenderingContext = function () {};
 
// ---- stubs: network, graphics, animation frames ----
const rigJson = JSON.parse(read(root, 'robot', 'hand_rig.json'));
w.fetch = url => (String(url).indexOf('hand_rig.json') >= 0 ? Promise.resolve({ json: () => Promise.resolve(rigJson) }) : Promise.reject(new Error('unexpected fetch ' + url)));
let rafCb = null, renders = 0;
w.requestAnimationFrame = cb => { rafCb = cb; return 1; };
class FakeWS { constructor(url) { this.url = url; FakeWS.instances.push(this); } close() {} }
FakeWS.instances = [];
w.WebSocket = FakeWS;
 
w.eval(read(viewerDir, 'vendor', 'three.min.js'));
w.THREE.WebGLRenderer = function () {
  this.domElement = w.document.createElement('canvas');
  this.setPixelRatio = () => {}; this.setSize = () => {}; this.render = () => { renders++; };
};
w.eval(read(viewerDir, 'vendor', 'GLTFLoader.js'));
w.eval(read(viewerDir, 'vendor', 'OrbitControls.js'));
const glb = fs.readFileSync(path.join(root, 'robot', 'hand.glb'));
const glbAb = glb.buffer.slice(glb.byteOffset, glb.byteOffset + glb.byteLength);
w.THREE.GLTFLoader.prototype.load = function (url, onLoad, _p, onErr) { this.parse(glbAb, '', onLoad, onErr); };
['rigpose.js', 'posecontrol.js', 'viewer.js'].forEach(f => w.eval(read(viewerDir, f)));
 
let clock = w.performance.now();
function frames(n, ms = 16) { for (let i = 0; i < n; i++) { clock += ms; rafCb(clock); } }
const doc = w.document;
const text = id => doc.getElementById(id).textContent;
const angleDeg = name => w.HandTrackViewer.rig().groups[name].quaternion.angleTo(new w.THREE.Quaternion()) * 180 / Math.PI;
const pose = (joints, over) => JSON.stringify(Object.assign({ type: 'pose', frame_id: 1, status: 'tracking', hand: 'Right', visible: true,
  t_capture_ns: Date.now() * 1e6 - 30e6, joints }, over || {}));
const send = s => FakeWS.instances[0].onmessage({ data: s });
 
(async () => {
  for (let i = 0; i < 100 && !(w.HandTrackViewer && w.HandTrackViewer.rig()); i++) await sleep(20);
  check(w.HandTrackViewer.rig() !== null, 'the model and rig were built');
  check(text('msg') === '', 'the loading message is cleared');
  check(doc.querySelectorAll('#sliders input[type=range]').length === 17, '17 joint sliders');
  check(FakeWS.instances.length === 1 && FakeWS.instances[0].url === 'ws://localhost:8765', 'connects to ws://localhost:8765');
 
  FakeWS.instances[0].onopen();
  check(text('h-link') === 'connected', 'link status shows connected');
 
  // ---- live data moves the hand ----
  send(pose({ wrist_flex: 30, wrist_dev: -10, index_pip: 60, thumb_cmc: 20 }));
  frames(80);
  check(Math.abs(angleDeg('wrist_flex') - 30) < 0.5, 'wrist_flex followed the stream (' + angleDeg('wrist_flex').toFixed(1) + ')');
  check(Math.abs(angleDeg('index_pip') - 60) < 0.5, 'index_pip followed the stream');
  check(Math.abs(angleDeg('thumb_cmc') - 20) < 0.5, 'thumb_cmc followed the stream');
  check(angleDeg('middle_pip') < 0.1, 'joints without a command stay at 0');
  check(renders > 50, 'the scene is rendered every frame (' + renders + ')');
  check(text('h-track') === 'Right', 'tracking status shows the hand (' + text('h-track') + ')');
  check(/^\~\d+ ms$/.test(text('h-lat')), 'latency is shown (' + text('h-lat') + ')');
  check(parseFloat(text('h-rate')) >= 1, 'pose rate is shown (' + text('h-rate') + ')');
  const sl = doc.querySelectorAll('#sliders input[type=range]');
  check(Array.from(sl).some(s => Math.abs(parseFloat(s.value) - 60) < 1), 'a slider follows the live value');
 
  // ---- hand lost, calibrating ----
  send(pose(undefined, { hand: null, visible: false, status: 'no_hand', joints: undefined }));
  frames(20);
  check(text('h-track') === 'no hand', 'no hand is shown');
  check(Math.abs(angleDeg('wrist_flex') - 30) < 0.5, 'the pose is held while the hand is missing');
  send(pose({ wrist_flex: 0 }, { status: 'calibrating_open' }));
  frames(20);
  check(text('h-track').indexOf('calibrating') === 0, 'calibration status is shown');
 
  // ---- moving a slider takes manual control ----
  const flexSlider = Array.from(sl).find(s => s.max === '80' && s.min === '-70');
  flexSlider.value = '-40';
  flexSlider.dispatchEvent(new w.Event('input'));
  check(doc.getElementById('live').checked === false, 'moving a slider turns live mode off');
  send(pose({ wrist_flex: 50 }));
  frames(80);
  check(Math.abs(angleDeg('wrist_flex') - 40) < 0.5, 'the slider value drives the joint, live data is ignored');
 
  // ---- live mode back on ----
  doc.getElementById('live').checked = true;
  doc.getElementById('live').dispatchEvent(new w.Event('change'));
  send(pose({ wrist_flex: 25 }));
  frames(80);
  check(Math.abs(angleDeg('wrist_flex') - 25) < 0.5, 'live mode follows the stream again');
 
  // ---- reset ----
  doc.getElementById('reset').click();
  doc.getElementById('live').checked = false;
  doc.getElementById('live').dispatchEvent(new w.Event('change'));
  frames(80);
  check(angleDeg('wrist_flex') < 0.1 && angleDeg('index_pip') < 0.1, 'reset returns every joint to 0');
 
  // ---- demo animation ----
  doc.getElementById('demo').checked = true;
  const samples = [];
  for (let i = 0; i < 6; i++) { frames(30); samples.push(angleDeg('index_pip') + angleDeg('wrist_flex')); }
  check(Math.max(...samples) - Math.min(...samples) > 5, 'the demo animation moves the hand');
  const lim = rigJson.joints;
  let within = true;
  Object.keys(lim).forEach(n => { const a = angleDeg(n); within = within && a <= Math.max(Math.abs(lim[n].limits_deg[0]), Math.abs(lim[n].limits_deg[1])) + 0.5; });
  check(within, 'demo angles stay inside the joint limits');
 
  check(errors.length === 0, 'no errors in the page: ' + errors.slice(0, 3).join(' | '));
  console.log(failed === 0 ? 'All viewer page tests passed.' : failed + ' check(s) failed.');
  process.exit(failed ? 1 : 0);
})();
 