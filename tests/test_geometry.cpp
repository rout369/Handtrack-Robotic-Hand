#include <cmath>
#include <cstdio>
 
#include "geometry.hpp"
 
using namespace handtrack;
 
static int g_failed = 0;
#define CHECK_NEAR(actual, expected, tol)                                     \
    do {                                                                      \
        double a_ = (actual), e_ = (expected);                                \
        if (std::fabs(a_ - e_) > (tol) || std::isnan(a_)) {                   \
            std::printf("FAIL line %d: %s = %.6f, expected %.6f\n", __LINE__, \
                        #actual, a_, e_);                                     \
            ++g_failed;                                                       \
        }                                                                     \
    } while (0)
 
int main() {
    // radToDeg
    CHECK_NEAR(radToDeg(3.14159265358979323846), 180.0, 1e-9);
 
    // Three points: straight, right angle, and a 45-degree turn
    CHECK_NEAR(jointAngleDeg({0, 0, 0}, {1, 0, 0}, {2, 0, 0}), 180.0, 1e-9);
    CHECK_NEAR(jointAngleDeg({0, 0, 0}, {1, 0, 0}, {1, 1, 0}), 90.0, 1e-9);
    CHECK_NEAR(jointAngleDeg({0, 0, 0}, {1, 0, 0}, {2, 1, 0}), 135.0, 1e-9);
 
    // Synthetic index finger, perfectly straight along +x
    std::array<Vector3, kNumLandmarks> pts{};
    pts[WRIST] = {0, 0, 0};
    pts[INDEX_MCP] = {1, 0, 0};
    pts[INDEX_PIP] = {2, 0, 0};
    pts[INDEX_DIP] = {3, 0, 0};
    pts[INDEX_TIP] = {4, 0, 0};
    FingerAngles straight = fingerAngles(pts, Finger::Index);
    CHECK_NEAR(straight.base, 180.0, 1e-9);
    CHECK_NEAR(straight.mid, 180.0, 1e-9);
    CHECK_NEAR(straight.tip, 180.0, 1e-9);
 
    // Bend the finger 90 degrees at PIP: DIP and TIP go up along +y
    pts[INDEX_DIP] = {2, 1, 0};
    pts[INDEX_TIP] = {2, 2, 0};
    FingerAngles bent = fingerAngles(pts, Finger::Index);
    CHECK_NEAR(bent.base, 180.0, 1e-9);  // wrist-MCP-PIP is still straight
    CHECK_NEAR(bent.mid, 90.0, 1e-9);    // MCP-PIP-DIP is a right angle
    CHECK_NEAR(bent.tip, 180.0, 1e-9);   // PIP-DIP-TIP is straight again
 
    // Fully folded: tip returns to the knuckle direction -> angle 0 at DIP
    pts[INDEX_DIP] = {2, 1, 0};
    pts[INDEX_TIP] = {2, 0, 0};  // same place as PIP
    CHECK_NEAR(fingerAngles(pts, Finger::Index).tip, 0.0, 1e-9);
 
    // Thumb chain uses CMC/MCP/IP and works the same way
    std::array<Vector3, kNumLandmarks> t{};
    t[WRIST] = {0, 0, 0};
    t[THUMB_CMC] = {0, 1, 0};
    t[THUMB_MCP] = {0, 2, 0};
    t[THUMB_IP] = {1, 2, 0};   // right-angle bend at MCP
    t[THUMB_TIP] = {2, 2, 0};
    FingerAngles th = fingerAngles(t, Finger::Thumb);
    CHECK_NEAR(th.base, 180.0, 1e-9);
    CHECK_NEAR(th.mid, 90.0, 1e-9);
    CHECK_NEAR(th.tip, 180.0, 1e-9);
 
    // Degenerate input (all points identical) must not give NaN
    std::array<Vector3, kNumLandmarks> zero{};
    FingerAngles z = fingerAngles(zero, Finger::Middle);
    CHECK_NEAR(z.mid, 0.0, 1e-9);
 
    if (g_failed == 0) {
        std::printf("All geometry tests passed.\n");
        return 0;
    }
    std::printf("%d test(s) failed.\n", g_failed);
    return 1;
}
 