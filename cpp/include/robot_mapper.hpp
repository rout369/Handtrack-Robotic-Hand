#pragma once
// Turns a human hand (21 filtered world landmarks) into the 17 joint angles of the robot hand
// described in robot/hand_rig.json (same joint names).
//
//   fingers : each joint closes from 0 (open) to its limit; the closure comes from the calibrated
//             open/fist angles of YOUR hand, so a fist drives the robot to a fist.
//   fingertip joint (DIP): the camera measures it badly, so it follows the middle joint (PIP).
//   thumb   : curl from the thumb joint angles, base swing from the thumb-tip-to-palm ratio.
//   wrist   : how far your fingers point away from where they pointed during calibration:
//             wrist_flex  + = bends toward the palm side,   - = bends back
//             wrist_dev   + = swings toward the thumb side, - = away from it
//             (needs calibration with the palm facing the camera; roll of the forearm is ignored)
#include <algorithm>
#include <array>
#include <cmath>
#include <fstream>
#include <string>
#include <vector>

#include "finger_analyzer.hpp"
#include "geometry.hpp"
#include "hand.hpp"
#include "nlohmann/json.hpp"

namespace handtrack {

constexpr int kNumRobotJoints = 17;
constexpr int kNumChannels = 10;
using Pts = std::array<Vector3, kNumLandmarks>;

// Robot joint order. Finger f (Thumb=0..Pinky=4) owns joints 2+3f .. 4+3f.
inline const std::array<const char*, kNumRobotJoints>& robotJointNames() {
    static const std::array<const char*, kNumRobotJoints> n = {
        "wrist_flex", "wrist_dev",
        "thumb_cmc", "thumb_mcp", "thumb_ip",
        "index_mcp", "index_pip", "index_dip",
        "middle_mcp", "middle_pip", "middle_dip",
        "ring_mcp", "ring_pip", "ring_dip",
        "pinky_mcp", "pinky_pip", "pinky_dip"};
    return n;
}

struct JointLimit { double lo, hi; };

// Must match robot/hand_rig.json ("limits_deg"); change both together.
inline const std::array<JointLimit, kNumRobotJoints>& robotLimits() {
    static const std::array<JointLimit, kNumRobotJoints> l = {{
        {-70, 80}, {-30, 20},          // wrist_flex, wrist_dev
        {0, 60}, {0, 70}, {0, 80},     // thumb
        {0, 90}, {0, 110}, {0, 80},    // index
        {0, 90}, {0, 110}, {0, 80},    // middle
        {0, 90}, {0, 110}, {0, 80},    // ring
        {0, 90}, {0, 110}, {0, 80}}};  // pinky
    return l;
}

// ---- the 10 numbers measured from a hand: base+mid angle of 4 fingers, thumb curl, thumb ratio ----
inline const std::array<const char*, kNumChannels>& channelNames() {
    static const std::array<const char*, kNumChannels> n = {
        "index_base", "index_mid", "middle_base", "middle_mid", "ring_base", "ring_mid",
        "pinky_base", "pinky_mid", "thumb_curl", "thumb_ratio"};
    return n;
}

inline std::array<double, kNumChannels> measureChannels(const Pts& pts) {
    std::array<double, kNumChannels> v{};
    for (int f = 1; f <= 4; ++f) {
        const FingerAngles a = fingerAngles(pts, static_cast<Finger>(f));
        v[2 * (f - 1)] = a.base;
        v[2 * (f - 1) + 1] = a.mid;
    }
    const FingerAngles t = fingerAngles(pts, Finger::Thumb);
    v[8] = 0.5 * (t.mid + t.tip);
    v[9] = thumbRatio(pts);
    return v;
}

struct ChannelRef { double open, closed; };

// Where the palm and fingers pointed when you held your hand open, palm toward the camera.
struct WristFrame {
    bool valid{false};
    Vector3 fingers;  // Y0: wrist -> middle knuckle
    Vector3 palm;     // N0: out of the palm
    Vector3 thumb;    // S0: across the palm toward the thumb side
};

struct Calibration {
    // Defaults: medians measured on the first open-hand and fist recordings.
    std::array<ChannelRef, kNumChannels> ch = {{
        {161.0, 109.0}, {164.0, 125.5},   // index  base, mid
        {168.0, 120.0}, {155.8, 104.8},   // middle
        {174.5, 111.5}, {165.7, 117.7},   // ring
        {161.0, 124.0}, {154.8, 110.8},   // pinky
        {170.4, 142.2}, {1.70, 0.90}}};   // thumb curl (deg), thumb ratio
    WristFrame wrist;
};

struct MapOptions {
    double dip_coupling{0.7};  // DIP angle = coupling * PIP angle
    bool flip_flex{false};     // set if the robot wrist bends the wrong way
    bool flip_dev{false};
};

// 0 = open (reference open value), 1 = closed (reference fist value), clamped.
inline double closure(double v, const ChannelRef& r, double min_span) {
    const double span = r.open - r.closed;
    if (std::fabs(span) < min_span) return 0.0;
    return std::clamp((r.open - v) / span, 0.0, 1.0);
}

// Palm axes of one hand: finger direction Y and the in-plane direction S toward the thumb side.
inline bool palmAxes(const Pts& p, Vector3& Y, Vector3& S) {
    Y = (p[MIDDLE_MCP] - p[WRIST]).normalized();
    const Vector3 raw = p[INDEX_MCP] - p[PINKY_MCP];
    S = (raw - Y * raw.dot(Y)).normalized();
    return Y.magnitude() > 0.5 && S.magnitude() > 0.5;
}

// Wrist bend angles from the finger direction relative to the neutral (calibrated) frame.
inline void wristAngles(const Pts& p, const WristFrame& w, double& flex_deg, double& dev_deg) {
    flex_deg = dev_deg = 0.0;
    if (!w.valid) return;
    const Vector3 y = (p[MIDDLE_MCP] - p[WRIST]).normalized();
    if (y.magnitude() < 0.5) return;
    const double ys = y.dot(w.thumb), yy = y.dot(w.fingers), yn = y.dot(w.palm);
    flex_deg = radToDeg(std::atan2(yn, yy));                    // fingers tilt toward the palm side
    dev_deg = radToDeg(std::asin(std::clamp(ys, -1.0, 1.0)));   // fingers swing toward the thumb side
}

inline std::array<double, kNumRobotJoints> mapToRobot(const Pts& pts, const Calibration& cal,
                                                      const MapOptions& opt = MapOptions{}) {
    std::array<double, kNumRobotJoints> out{};
    const auto& lim = robotLimits();
    const auto v = measureChannels(pts);
    auto clampJoint = [&](int i, double x) { return std::clamp(x, lim[i].lo, lim[i].hi); };

    double flex, dev;
    wristAngles(pts, cal.wrist, flex, dev);
    out[0] = clampJoint(0, opt.flip_flex ? -flex : flex);
    out[1] = clampJoint(1, opt.flip_dev ? -dev : dev);

    for (int f = 1; f <= 4; ++f) {
        const int j = 2 + 3 * f;
        const double tb = closure(v[2 * (f - 1)], cal.ch[2 * (f - 1)], 8.0);
        const double tm = closure(v[2 * (f - 1) + 1], cal.ch[2 * (f - 1) + 1], 8.0);
        out[j] = clampJoint(j, tb * lim[j].hi);
        out[j + 1] = clampJoint(j + 1, tm * lim[j + 1].hi);
        out[j + 2] = clampJoint(j + 2, opt.dip_coupling * out[j + 1]);
    }
    const double curl = closure(v[8], cal.ch[8], 8.0);
    const double base = closure(v[9], cal.ch[9], 0.15);
    out[2] = clampJoint(2, base * lim[2].hi);
    out[3] = clampJoint(3, curl * lim[3].hi);
    out[4] = clampJoint(4, curl * lim[4].hi);
    return out;
}

// ---- calibration: hold the hand OPEN (palm to the camera), then make a FIST ----
class Calibrator {
public:
    void addOpen(const Pts& p) { open_.push_back(p); }
    void addClosed(const Pts& p) { closed_.push_back(p); }
    size_t openCount() const { return open_.size(); }
    size_t closedCount() const { return closed_.size(); }

    // Returns false (and a message) if there were too few frames. Warnings list channels that kept their default.
    bool finish(Calibration& out, std::string* error, std::vector<std::string>* warnings = nullptr) const {
        if (open_.size() < 8 || closed_.size() < 8) {
            if (error) *error = "need at least 8 frames of the open hand and of the fist";
            return false;
        }
        Calibration c = out;  // start from the defaults / previous values
        std::array<std::vector<double>, kNumChannels> ov, cv;
        for (const auto& p : open_) { const auto m = measureChannels(p); for (int i = 0; i < kNumChannels; ++i) ov[i].push_back(m[i]); }
        for (const auto& p : closed_) { const auto m = measureChannels(p); for (int i = 0; i < kNumChannels; ++i) cv[i].push_back(m[i]); }
        for (int i = 0; i < kNumChannels; ++i) {
            const double o = median(ov[i]), k = median(cv[i]);
            const double min_span = (i == 9) ? 0.15 : 8.0;
            if (std::fabs(o - k) >= min_span) c.ch[i] = {o, k};
            else if (warnings) warnings->push_back(std::string(channelNames()[i]) + ": open and fist look the same, kept the default");
        }
        // wrist frame from the open-hand frames (average direction, then re-orthogonalise)
        Vector3 ysum, ssum;
        int n = 0;
        for (const auto& p : open_) {
            Vector3 y, s;
            if (palmAxes(p, y, s)) { ysum = ysum + y; ssum = ssum + s; ++n; }
        }
        if (n > 0) {
            const Vector3 Y = ysum.normalized();
            const Vector3 S = (ssum - Y * ssum.dot(Y)).normalized();
            Vector3 N = S.cross(Y).normalized();
            if (N.z > 0) N = N * -1.0;   // the palm faces the camera; toward the camera is -z in MediaPipe
            c.wrist = {true, Y, N, S};
        }
        out = c;
        return true;
    }

private:
    static double median(std::vector<double> v) {
        std::sort(v.begin(), v.end());
        const size_t n = v.size();
        return n % 2 ? v[n / 2] : 0.5 * (v[n / 2 - 1] + v[n / 2]);
    }
    std::vector<Pts> open_, closed_;
};

// ---- calibration file (JSON) ----
inline bool saveCalibration(const std::string& path, const Calibration& c) {
    nlohmann::json j;
    j["version"] = 1;
    for (int i = 0; i < kNumChannels; ++i)
        j["channels"][channelNames()[i]] = {{"open", c.ch[i].open}, {"closed", c.ch[i].closed}};
    auto vec = [](const Vector3& v) { return nlohmann::json::array({v.x, v.y, v.z}); };
    j["wrist"] = {{"valid", c.wrist.valid}, {"fingers", vec(c.wrist.fingers)},
                  {"palm", vec(c.wrist.palm)}, {"thumb", vec(c.wrist.thumb)}};
    std::ofstream f(path);
    if (!f) return false;
    f << j.dump(1) << "\n";
    return static_cast<bool>(f);
}

inline bool loadCalibration(const std::string& path, Calibration& c, std::string* error = nullptr) {
    std::ifstream f(path);
    if (!f) { if (error) *error = "cannot open " + path; return false; }
    try {
        const auto j = nlohmann::json::parse(f);
        Calibration out = c;
        for (int i = 0; i < kNumChannels; ++i) {
            const auto& e = j.at("channels").at(channelNames()[i]);
            out.ch[i] = {e.at("open").get<double>(), e.at("closed").get<double>()};
        }
        const auto& w = j.at("wrist");
        auto vec = [](const nlohmann::json& a) { return Vector3(a.at(0).get<double>(), a.at(1).get<double>(), a.at(2).get<double>()); };
        out.wrist = {w.at("valid").get<bool>(), vec(w.at("fingers")), vec(w.at("palm")), vec(w.at("thumb"))};
        c = out;
        return true;
    } catch (const nlohmann::json::exception& e) {
        if (error) *error = std::string("bad calibration file: ") + e.what();
        return false;
    }
}

}  // namespace handtrack