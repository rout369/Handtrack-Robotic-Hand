#include <array>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <string>
#include <vector>

#include "robot_mapper.hpp"

using namespace handtrack;

static const double kPiLocal = 3.14159265358979323846;
static int g_failed = 0;
#define CHECK(cond)                                                    \
    do {                                                               \
        if (!(cond)) {                                                 \
            std::printf("FAIL line %d: %s\n", __LINE__, #cond);        \
            ++g_failed;                                                \
        }                                                              \
    } while (0)
#define CHECK_NEAR(a, e, tol)                                                              \
    do {                                                                                   \
        double a_ = (a), e_ = (e);                                                         \
        if (std::fabs(a_ - e_) > (tol) || std::isnan(a_)) {                                \
            std::printf("FAIL line %d: %s = %.4f, expected %.4f\n", __LINE__, #a, a_, e_); \
            ++g_failed;                                                                    \
        }                                                                                  \
    } while (0)

// ---- synthetic hand in "camera" coordinates (metres): fingers point up (-y), the thumb side is +x,
// the palm faces the camera (-z), and curled fingers fold toward the camera ----
static void setFinger(Pts& p, Landmark mcp, Landmark pip, Landmark dip, Landmark tip, double x, bool ext) {
    p[mcp] = {x, 3, 0};
    p[pip] = {x, 5, 0};
    if (ext) { p[dip] = {x, 6.5, 0}; p[tip] = {x, 7.5, 0}; }
    else     { p[dip] = {x, 5, -1.5}; p[tip] = {x, 4, -1.5}; }
}
static Pts makeHand(bool thumb, bool index, bool middle, bool ring, bool pinky) {
    Pts p{};
    setFinger(p, INDEX_MCP, INDEX_PIP, INDEX_DIP, INDEX_TIP, 1.5, index);
    setFinger(p, MIDDLE_MCP, MIDDLE_PIP, MIDDLE_DIP, MIDDLE_TIP, 0.5, middle);
    setFinger(p, RING_MCP, RING_PIP, RING_DIP, RING_TIP, -0.5, ring);
    setFinger(p, PINKY_MCP, PINKY_PIP, PINKY_DIP, PINKY_TIP, -1.5, pinky);
    p[THUMB_CMC] = {1.0, 1.0, 0};
    p[THUMB_MCP] = {2.0, 1.5, 0};
    p[THUMB_IP] = thumb ? Vector3{3.5, 2.5, 0} : Vector3{1.0, 2.0, 0};
    p[THUMB_TIP] = thumb ? Vector3{4.5, 3.0, 0} : Vector3{0.0, 2.0, 0};
    for (auto& v : p) v = Vector3(v.x * 0.02, -v.y * 0.02, v.z * 0.02);  // to camera axes
    return p;
}
static Pts rotate(const Pts& in, const Vector3& axis, double deg) {
    const Vector3 a = axis.normalized();
    const double t = deg * kPiLocal / 180.0, c = std::cos(t), s = std::sin(t);
    Pts out = in;
    for (auto& v : out) v = v * c + a.cross(v) * s + a * (a.dot(v) * (1 - c));  // Rodrigues
    return out;
}
static Pts lerp(const Pts& a, const Pts& b, double t) {
    Pts o{};
    for (int i = 0; i < kNumLandmarks; ++i) o[i] = a[i] * (1.0 - t) + b[i] * t;
    return o;
}
static double noise(unsigned& s) {
    s = s * 1664525u + 1013904223u;
    return ((s >> 8) & 0xFFFF) / 32768.0 - 1.0;
}
static int J(const char* name) {
    for (int i = 0; i < kNumRobotJoints; ++i)
        if (std::string(robotJointNames()[i]) == name) return i;
    return -1;
}

int main() {
    const Pts open = makeHand(true, true, true, true, true);
    const Pts fist = makeHand(false, false, false, false, false);

    // ---- names and limits ----
    CHECK(J("wrist_flex") == 0 && J("wrist_dev") == 1 && J("thumb_cmc") == 2 && J("pinky_dip") == 16);
    CHECK(robotLimits()[J("index_pip")].hi == 110 && robotLimits()[J("wrist_flex")].lo == -70);

    // ---- fingers with the default calibration ----
    const Calibration def;
    auto jo = mapToRobot(open, def);
    auto jf = mapToRobot(fist, def);
    // open hand: PIP, DIP and thumb joints are open. (The base/MCP joints depend on the knuckle geometry of
    // the hand, which this synthetic hand does not share with a real one, so they are not checked here.)
    for (int i = 2; i < kNumRobotJoints; ++i) {
        const std::string n = robotJointNames()[i];
        if (n.find("_mcp") != std::string::npos && n.find("thumb") == std::string::npos) continue;
        CHECK_NEAR(jo[i], 0.0, 1e-9);
    }
    for (const char* f : {"index", "middle", "ring", "pinky"}) {
        const std::string n(f);
        CHECK_NEAR(jf[J((n + "_pip").c_str())], 110.0, 1e-9);                        // fist: PIP at its limit
        CHECK_NEAR(jf[J((n + "_dip").c_str())], 77.0, 1e-9);                         // DIP follows PIP: 0.7 * 110
    }
    CHECK(jf[J("thumb_cmc")] > 59.0 && jf[J("thumb_mcp")] > 0.0);                    // thumb tucks in
    CHECK_NEAR(jo[0], 0.0, 1e-12);                                                   // no wrist without calibration
    CHECK_NEAR(jo[1], 0.0, 1e-12);

    // ---- coupling option and monotonic closing ----
    MapOptions o2;
    o2.dip_coupling = 0.5;
    CHECK_NEAR(mapToRobot(fist, def, o2)[J("index_dip")], 55.0, 1e-9);
    double prev = -1;
    bool monotonic = true;
    for (int i = 0; i <= 20; ++i) {
        const double pip = mapToRobot(lerp(open, fist, i / 20.0), def)[J("index_pip")];
        monotonic = monotonic && pip >= prev - 1e-9;
        prev = pip;
    }
    CHECK(monotonic);

    // ---- every output always inside the joint limits, even for wild input ----
    unsigned seed = 3;
    bool inside = true;
    Calibration cal_with_wrist = def;
    {
        Calibrator c;
        for (int i = 0; i < 10; ++i) { c.addOpen(open); c.addClosed(fist); }
        std::string err;
        CHECK(c.finish(cal_with_wrist, &err));
    }
    for (int k = 0; k < 200; ++k) {
        Pts p = lerp(open, fist, 0.5 + 2.0 * noise(seed));   // far outside the open..fist range
        p = rotate(p, Vector3(noise(seed), noise(seed), noise(seed) + 1.5), 180.0 * noise(seed));
        const auto j = mapToRobot(p, cal_with_wrist);
        for (int i = 0; i < kNumRobotJoints; ++i)
            inside = inside && !std::isnan(j[i]) && j[i] >= robotLimits()[i].lo - 1e-9 && j[i] <= robotLimits()[i].hi + 1e-9;
    }
    CHECK(inside);

    // ---- calibration: medians of noisy samples; open -> 0, fist -> 1 ----
    {
        Calibrator c;
        for (int i = 0; i < 25; ++i) {
            Pts a = open, b = fist;
            for (auto& v : a) v = v + Vector3(0.0005 * noise(seed), 0.0005 * noise(seed), 0.0005 * noise(seed));
            for (auto& v : b) v = v + Vector3(0.0005 * noise(seed), 0.0005 * noise(seed), 0.0005 * noise(seed));
            c.addOpen(a);
            c.addClosed(b);
        }
        Calibration cal;
        std::string err;
        std::vector<std::string> warn;
        CHECK(c.finish(cal, &err, &warn));
        // synthetic folds change only the middle joint, so the base channels look the same open vs fist
        // and keep their defaults; the middle-joint channels get measured values
        const auto mo = measureChannels(open), mf = measureChannels(fist);
        CHECK_NEAR(cal.ch[1].open, mo[1], 1.5);    // index_mid
        CHECK_NEAR(cal.ch[1].closed, mf[1], 1.5);
        CHECK(!warn.empty());
        CHECK_NEAR(closure(cal.ch[1].open, cal.ch[1], 8.0), 0.0, 1e-9);
        CHECK_NEAR(closure(cal.ch[1].closed, cal.ch[1], 8.0), 1.0, 1e-9);
        CHECK(cal.wrist.valid);
        // neutral frame: fingers up (-y), thumb side +x, palm toward the camera (-z)
        CHECK_NEAR(cal.wrist.fingers.y, -1.0, 0.02);
        CHECK_NEAR(cal.wrist.thumb.x, 1.0, 0.02);
        CHECK_NEAR(cal.wrist.palm.z, -1.0, 0.02);
        Calibrator few;
        few.addOpen(open);
        std::string e2;
        Calibration dummy;
        CHECK(!few.finish(dummy, &e2) && !e2.empty());   // too few frames is refused
    }

    // ---- wrist: known rotations are recovered exactly ----
    Calibration cw = cal_with_wrist;
    // rotation axes taken from the calibrated neutral frame (the synthetic palm is slightly tilted in the xy-plane)
    const Vector3 lateral = cw.wrist.thumb;              // toward the thumb side: + turns the fingers toward the palm
    const Vector3 normal = cw.wrist.palm * -1.0;         // into the palm: + turns the fingers toward the thumb side
    const Vector3 finger = cw.wrist.fingers;             // along the fingers: pure roll
    auto wrist = [&](const Pts& p) { double f, d; wristAngles(p, cw.wrist, f, d); return std::pair<double, double>(f, d); };
    CHECK_NEAR(wrist(open).first, 0.0, 1e-6);
    CHECK_NEAR(wrist(open).second, 0.0, 1e-6);
    {   // fingers tilt toward the camera (the palm side) -> positive flex
        auto w = wrist(rotate(open, lateral, 30.0));
        CHECK_NEAR(w.first, 30.0, 0.01);
        CHECK_NEAR(w.second, 0.0, 0.01);
        CHECK_NEAR(wrist(rotate(open, lateral, -25.0)).first, -25.0, 0.01);
    }
    {   // fingers swing toward the thumb side (+x) -> positive deviation
        auto w = wrist(rotate(open, normal, 20.0));
        CHECK_NEAR(w.second, 20.0, 0.01);
        CHECK_NEAR(w.first, 0.0, 0.01);
        CHECK_NEAR(wrist(rotate(open, normal, -15.0)).second, -15.0, 0.01);
    }
    {   // both at once: the robot bends deviation first, then flexion
        auto w = wrist(rotate(rotate(open, normal, -15.0), lateral, 25.0));
        CHECK_NEAR(w.first, 25.0, 0.01);
        CHECK_NEAR(w.second, -15.0, 0.01);
    }
    {   // twisting the hand around the finger axis changes nothing (the robot has no forearm roll)
        auto w = wrist(rotate(open, finger, 40.0));
        CHECK_NEAR(w.first, 0.0, 0.01);
        CHECK_NEAR(w.second, 0.0, 0.01);
    }
    {   // a hand that moves in space but does not rotate: no wrist change
        Pts moved = open;
        for (auto& v : moved) v = v + Vector3(0.3, -0.2, 0.5);
        CHECK_NEAR(wrist(moved).first, 0.0, 1e-6);
    }
    {   // mapToRobot: wrist values, clamping and the flip options
        auto j = mapToRobot(rotate(open, lateral, 30.0), cw);
        CHECK_NEAR(j[0], 30.0, 0.01);
        MapOptions fl;
        fl.flip_flex = true;
        fl.flip_dev = true;
        auto k = mapToRobot(rotate(rotate(open, normal, 10.0), lateral, 30.0), cw, fl);
        CHECK_NEAR(k[0], -30.0, 0.01);
        CHECK_NEAR(k[1], -10.0, 0.01);
        CHECK_NEAR(mapToRobot(rotate(open, lateral, 120.0), cw)[0], 80.0, 1e-9);    // clamped at +80
        CHECK_NEAR(mapToRobot(rotate(open, normal, 60.0), cw)[1], 20.0, 1e-9);      // clamped at +20
    }

    // ---- calibration file round trip ----
    {
        const std::string path = "/tmp/handtrack_calib_test.json";
        CHECK(saveCalibration(path, cw));
        Calibration back;
        std::string err;
        CHECK(loadCalibration(path, back, &err));
        for (int i = 0; i < kNumChannels; ++i) {
            CHECK_NEAR(back.ch[i].open, cw.ch[i].open, 1e-9);
            CHECK_NEAR(back.ch[i].closed, cw.ch[i].closed, 1e-9);
        }
        CHECK(back.wrist.valid);
        CHECK_NEAR(back.wrist.palm.z, cw.wrist.palm.z, 1e-9);
        Calibration none;
        CHECK(!loadCalibration("/tmp/does_not_exist_calib.json", none, &err));
        { std::ofstream bad("/tmp/handtrack_bad_calib.json"); bad << "{\"version\":1}"; }
        CHECK(!loadCalibration("/tmp/handtrack_bad_calib.json", none, &err) && !err.empty());
    }

    if (g_failed == 0) {
        std::printf("All mapper tests passed.\n");
        return 0;
    }
    std::printf("%d test(s) failed.\n", g_failed);
    return 1;
}
