// node tests/test_posecontrol.js   (no dependencies)
const { PoseController } = require('../robot/viewer/posecontrol.js');
let failed = 0;
const check = (c, m) => { if (!c) { console.log('FAIL:', m); failed++; } };
const near = (a, b, t) => Math.abs(a - b) <= t;
 
const joints = { wrist_flex: { limits_deg: [-70, 80] }, index_pip: { limits_deg: [0, 110] } };
const c = new PoseController(joints, 0.05);
 
c.setTargets({ wrist_flex: 500, index_pip: -20, unknown: 3 });
check(c.target.wrist_flex === 80 && c.target.index_pip === 0 && c.target.unknown === undefined, 'targets are clamped, unknown joints ignored');
c.setTargets({ wrist_flex: NaN });
check(c.target.wrist_flex === 80, 'NaN is ignored');
 
// easing: one time constant gets 63% of the way, and it converges
c.setTargets({ wrist_flex: 40 }); c.current.wrist_flex = 0;
c.step(0.05);
check(near(c.current.wrist_flex, 40 * (1 - Math.exp(-1)), 1e-9), 'one time constant = 63% of the step');
for (let i = 0; i < 200; i++) c.step(0.016);
check(near(c.current.wrist_flex, 40, 1e-3), 'easing converges');
const instant = new PoseController(joints, 0); instant.setTargets({ index_pip: 50 }); instant.step(0.01);
check(instant.current.index_pip === 50, 'tau = 0 means no smoothing');
 
// live messages
const d = new PoseController(joints, 0.03);
const now = 1e12;
const msg = (over) => Object.assign({ type: 'pose', status: 'tracking', hand: 'Right', visible: true,
  t_capture_ns: (now - 40) * 1e6, joints: { wrist_flex: 12, index_pip: 70 } }, over || {});
check(d.handleMessage(msg(), now) === true, 'pose message accepted');
check(d.target.wrist_flex === 12 && d.target.index_pip === 70, 'live message sets the targets');
check(d.stats.hand === 'Right' && d.stats.visible && d.stats.status === 'tracking', 'stats follow the message');
check(near(d.stats.latencyMs, 40, 0.01), 'latency measured from the capture timestamp');
check(d.handleMessage({ type: 'other' }, now) === false && d.handleMessage(null, now) === false, 'other messages ignored');
d.handleMessage(msg({ t_capture_ns: 5 }), now);            // timestamp from another clock
check(near(d.stats.latencyMs, 40, 0.01), 'nonsense latency is ignored');
 
// pose rate = messages in the last second
const r = new PoseController(joints);
for (let i = 0; i < 25; i++) r.handleMessage(msg({ t_capture_ns: 0 }), now + i * 40);
check(r.stats.poseRate === 25, 'pose rate counts the last second (' + r.stats.poseRate + ')');
r.handleMessage(msg({ t_capture_ns: 0 }), now + 3000);
check(r.stats.poseRate === 1, 'old messages drop out of the rate');
 
// no hand: message without joints keeps the last pose
d.handleMessage(msg({ hand: null, visible: false, status: 'no_hand', joints: undefined }), now + 10);
check(d.stats.hand === null && d.target.wrist_flex === 12, 'no hand: pose is held');
 
// moving a slider switches to manual and live data stops moving the hand
d.setManual('wrist_flex', -30);
check(d.live === false && d.target.wrist_flex === -30, 'manual control turns live off');
d.handleMessage(msg({ joints: { wrist_flex: 60 } }), now + 20);
check(d.target.wrist_flex === -30, 'live data is ignored in manual mode');
d.reset();
check(d.target.wrist_flex === 0 && d.target.index_pip === 0, 'reset zeroes the targets');
 
console.log(failed === 0 ? 'All pose controller tests passed.' : failed + ' check(s) failed.');
process.exit(failed ? 1 : 0);
 