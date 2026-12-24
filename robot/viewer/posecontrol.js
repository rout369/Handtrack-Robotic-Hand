/* Joint targets, easing and live statistics for the viewer (no DOM, no three.js: testable in Node). */
(function (root) {
  'use strict';

  function clamp(x, lo, hi) { return Math.min(hi, Math.max(lo, x)); }

  // joints: the "joints" object of hand_rig.json (needs limits_deg). tau: smoothing time constant in seconds.
  function PoseController(joints, tau) {
    this.limits = {};
    this.target = {};
    this.current = {};
    for (var name in joints) {
      this.limits[name] = joints[name].limits_deg;
      this.target[name] = 0;
      this.current[name] = 0;
    }
    this.tau = tau === undefined ? 0.03 : tau;
    this.live = true;            // false once a slider is moved by hand
    this.stats = { status: 'waiting for data', hand: null, visible: false, poseRate: 0, latencyMs: null, messages: 0 };
    this._times = [];
    this._lat = [];
  }

  PoseController.prototype.setTargets = function (map) {
    for (var k in map) {
      var lim = this.limits[k];
      if (lim && isFinite(map[k])) this.target[k] = clamp(map[k], lim[0], lim[1]);
    }
  };

  PoseController.prototype.setManual = function (name, value) {
    var lim = this.limits[name];
    if (!lim || !isFinite(value)) return;
    this.live = false;
    this.target[name] = clamp(value, lim[0], lim[1]);
  };

  PoseController.prototype.reset = function () {
    for (var k in this.target) this.target[k] = 0;
  };

  // msg: a parsed "pose" line from stream_analyzer --joints. nowMs: Date.now() (same clock as the camera program).
  PoseController.prototype.handleMessage = function (msg, nowMs) {
    if (!msg || msg.type !== 'pose') return false;
    var s = this.stats;
    s.messages++;
    s.status = msg.status || 'tracking';
    s.hand = msg.hand;
    s.visible = !!msg.visible;
    this._times.push(nowMs);
    while (this._times.length && nowMs - this._times[0] > 1000) this._times.shift();
    s.poseRate = this._times.length;
    if (msg.t_capture_ns > 0) {
      var lat = nowMs - msg.t_capture_ns / 1e6;
      if (lat > -50 && lat < 10000) {            // ignore nonsense (a different clock, or a replayed clip)
        this._lat.push(lat);
        if (this._lat.length > 30) this._lat.shift();
        var sum = 0;
        for (var i = 0; i < this._lat.length; i++) sum += this._lat[i];
        s.latencyMs = sum / this._lat.length;
      }
    }
    if (this.live && msg.joints) this.setTargets(msg.joints);
    return true;
  };

  // move the current angles toward the targets; dt in seconds
  PoseController.prototype.step = function (dt) {
    var a = this.tau > 0 ? 1 - Math.exp(-dt / this.tau) : 1;
    for (var k in this.target) this.current[k] += (this.target[k] - this.current[k]) * a;
    return this.current;
  };

  var api = { PoseController: PoseController, clamp: clamp };
  if (typeof module !== 'undefined' && module.exports) module.exports = api;
  else root.PoseControl = api;
})(typeof window !== 'undefined' ? window : this);
