#pragma once
#include <array>
 
#include "hand.hpp"
#include "vector3.hpp"
 
namespace handtrack {
 
inline double radToDeg(double r) { return r * 180.0 / 3.14159265358979323846; }
 
// Interior angle at point b formed by the segments b->a and b->c, in degrees.
// A straight chain a-b-c gives ~180; a right-angle bend gives 90.
inline double jointAngleDeg(const Vector3& a, const Vector3& b, const Vector3& c) {
    return radToDeg(angleBetween(a - b, c - b));
}
 
enum class Finger { Thumb = 0, Index, Middle, Ring, Pinky };
constexpr int kNumFingers = 5;
 
// Three bend angles per finger, each ~180 when straight and smaller when bent.
//   Index/Middle/Ring/Pinky:  base = angle at MCP (wrist-MCP-PIP)
//                             mid  = angle at PIP (MCP-PIP-DIP)
//                             tip  = angle at DIP (PIP-DIP-TIP)
//   Thumb:                    base = angle at CMC (wrist-CMC-MCP)
//                             mid  = angle at MCP (CMC-MCP-IP)
//                             tip  = angle at IP  (MCP-IP-TIP)
struct FingerAngles {
    double base{0.0};
    double mid{0.0};
    double tip{0.0};
};
 
// The 5 landmarks of a finger chain: wrist, then the 4 joints up to the tip.
inline std::array<Landmark, 5> fingerChain(Finger f) {
    switch (f) {
        case Finger::Thumb:  return {WRIST, THUMB_CMC, THUMB_MCP, THUMB_IP, THUMB_TIP};
        case Finger::Index:  return {WRIST, INDEX_MCP, INDEX_PIP, INDEX_DIP, INDEX_TIP};
        case Finger::Middle: return {WRIST, MIDDLE_MCP, MIDDLE_PIP, MIDDLE_DIP, MIDDLE_TIP};
        case Finger::Ring:   return {WRIST, RING_MCP, RING_PIP, RING_DIP, RING_TIP};
        case Finger::Pinky:  return {WRIST, PINKY_MCP, PINKY_PIP, PINKY_DIP, PINKY_TIP};
    }
    return {WRIST, WRIST, WRIST, WRIST, WRIST};
}
 
// pts: the 21 landmark positions (use Hand::world for real-world geometry).
inline FingerAngles fingerAngles(const std::array<Vector3, kNumLandmarks>& pts, Finger f) {
    const auto c = fingerChain(f);
    FingerAngles a;
    a.base = jointAngleDeg(pts[c[0]], pts[c[1]], pts[c[2]]);
    a.mid  = jointAngleDeg(pts[c[1]], pts[c[2]], pts[c[3]]);
    a.tip  = jointAngleDeg(pts[c[2]], pts[c[3]], pts[c[4]]);
    return a;
}
 
inline const char* fingerName(Finger f) {
    switch (f) {
        case Finger::Thumb:  return "Thumb";
        case Finger::Index:  return "Index";
        case Finger::Middle: return "Middle";
        case Finger::Ring:   return "Ring";
        case Finger::Pinky:  return "Pinky";
    }
    return "?";
}
 
}  // namespace handtrack
 