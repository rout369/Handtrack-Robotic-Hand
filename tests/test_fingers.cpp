#include <array>
#include <cmath>
#include <cstdio>
 
#include "finger_analyzer.hpp"
 
using namespace handtrack;
 
static int g_failed = 0;
#define CHECK(cond)                                                    \
    do {                                                               \
        if (!(cond)) {                                                 \
            std::printf("FAIL line %d: %s\n", __LINE__, #cond);        \
            ++g_failed;                                                \
        }                                                              \
    } while (0)
 
using Pts = std::array<Vector3, kNumLandmarks>;
 
// Synthetic hand: wrist at the origin, fingers point along +y, palm in the
// xy-plane. Folded fingers curl toward -z with a 90-degree bend at PIP and DIP.
static void setFinger(Pts& p, Landmark mcp, Landmark pip, Landmark dip, Landmark tip,
                      double x, bool extended) {
    p[mcp] = {x, 3, 0};
    p[pip] = {x, 5, 0};
    if (extended) {
        p[dip] = {x, 6.5, 0};
        p[tip] = {x, 7.5, 0};
    } else {
        p[dip] = {x, 5, -1.5};
        p[tip] = {x, 4, -1.5};
    }
}
 
static Pts makeHand(bool thumb, bool index, bool middle, bool ring, bool pinky) {
    Pts p{};
    p[WRIST] = {0, 0, 0};
    setFinger(p, INDEX_MCP, INDEX_PIP, INDEX_DIP, INDEX_TIP, 1.5, index);
    setFinger(p, MIDDLE_MCP, MIDDLE_PIP, MIDDLE_DIP, MIDDLE_TIP, 0.5, middle);
    setFinger(p, RING_MCP, RING_PIP, RING_DIP, RING_TIP, -0.5, ring);
    setFinger(p, PINKY_MCP, PINKY_PIP, PINKY_DIP, PINKY_TIP, -1.5, pinky);
    // Thumb: extended = tip far from the pinky side, folded = tip across the palm.
    p[THUMB_CMC] = {1.0, 1.0, 0};
    p[THUMB_MCP] = {2.0, 1.5, 0};
    p[THUMB_IP] = thumb ? Vector3{3.5, 2.5, 0} : Vector3{1.0, 2.0, 0};
    p[THUMB_TIP] = thumb ? Vector3{4.5, 3.0, 0} : Vector3{0.0, 2.0, 0};
    return p;
}
 
static Pts rotateZ(const Pts& in, double deg) {
    const double r = deg * 3.14159265358979323846 / 180.0;
    Pts out = in;
    for (auto& v : out) v = {v.x * std::cos(r) - v.y * std::sin(r),
                             v.x * std::sin(r) + v.y * std::cos(r), v.z};
    return out;
}
static Pts rotateX(const Pts& in, double deg) {
    const double r = deg * 3.14159265358979323846 / 180.0;
    Pts out = in;
    for (auto& v : out) v = {v.x, v.y * std::cos(r) - v.z * std::sin(r),
                             v.y * std::sin(r) + v.z * std::cos(r)};
    return out;
}
 
int main() {
    const Pts open = makeHand(true, true, true, true, true);
    const Pts fist = makeHand(false, false, false, false, false);
    const Pts indexOnly = makeHand(false, true, false, false, false);
 
    // --- Basic classification (fresh analyzer each time) ---
    {
        FingerAnalyzer a;
        HandState s = a.update(open);
        CHECK(s.extendedCount() == 5);
    }
    {
        FingerAnalyzer a;
        HandState s = a.update(fist);
        CHECK(s.extendedCount() == 0);
    }
    {
        FingerAnalyzer a;
        HandState s = a.update(indexOnly);
        CHECK(s.extendedCount() == 1);
        CHECK(s.extended(Finger::Index));
        CHECK(!s.extended(Finger::Middle));
        CHECK(!s.extended(Finger::Thumb));
    }
 
    // --- Rotation invariance: same answers when the hand is turned in 3D ---
    for (double deg : {45.0, 90.0, 180.0, 270.0}) {
        FingerAnalyzer a, b, c;
        CHECK(a.update(rotateZ(open, deg)).extendedCount() == 5);
        CHECK(b.update(rotateZ(fist, deg)).extendedCount() == 0);
        CHECK(c.update(rotateX(indexOnly, deg)).extendedCount() == 1);
    }
 
    // --- Hysteresis function ---
    const Hysteresis h{265.0, 295.0};
    CHECK(nextState(FingerState::Extended, 280.0, h) == FingerState::Extended);  // inside band
    CHECK(nextState(FingerState::Folded, 280.0, h) == FingerState::Folded);      // inside band
    CHECK(nextState(FingerState::Extended, 260.0, h) == FingerState::Folded);
    CHECK(nextState(FingerState::Folded, 300.0, h) == FingerState::Extended);
 
    // --- Analyzer keeps state across frames ---
    {
        FingerAnalyzer a;
        a.update(open);                           // all extended
        HandState s = a.update(fist);             // clear change -> all folded
        CHECK(s.extendedCount() == 0);
        s = a.update(open);                       // and back
        CHECK(s.extendedCount() == 5);
    }
 
    // --- Degenerate input must not crash or produce NaN decisions ---
    {
        Pts zero{};
        CHECK(thumbRatio(zero) == 0.0);
        FingerAnalyzer a;
        HandState s = a.update(zero);
        CHECK(s.extendedCount() >= 0 && s.extendedCount() <= 5);
    }
 
    if (g_failed == 0) {
        std::printf("All finger tests passed.\n");
        return 0;
    }
    std::printf("%d test(s) failed.\n", g_failed);
    return 1;
}
 