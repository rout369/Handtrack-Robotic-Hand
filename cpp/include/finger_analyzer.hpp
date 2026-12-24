#pragma once
#include <array>
 
#include "geometry.hpp"
#include "hand.hpp"
 
namespace handtrack {
 
enum class FingerState { Folded, Extended };
 
// A "Schmitt trigger" band: a finger only switches to Folded when its score
// drops below fold_below, and only switches back to Extended when it rises
// above extend_above. Scores inside the band keep the previous state, so a
// single noisy frame cannot make a finger flicker.
struct Hysteresis {
    double fold_below;
    double extend_above;
    double mid() const { return 0.5 * (fold_below + extend_above); }
};
 
struct Thresholds {
    // Index/Middle/Ring/Pinky: score = base angle + mid angle, in degrees.
    // First recordings: open hand ~313-336, fist ~230-242.
    Hysteresis fingers{265.0, 295.0};
    // Thumb: score = distance(thumb tip, pinky MCP) / palm width.
    // PROVISIONAL guess: calibrate from your own recordings (see angles_demo).
    Hysteresis thumb{1.0, 1.4};
};
 
// Thumb tip distance to the base of the little finger, divided by palm width
// (index MCP to pinky MCP). Unit-free, so it does not depend on hand size or
// camera distance. Returns 0 for a degenerate (zero-width) palm.
inline double thumbRatio(const std::array<Vector3, kNumLandmarks>& pts) {
    const double palm = distance(pts[INDEX_MCP], pts[PINKY_MCP]);
    if (palm < kEpsilon) return 0.0;
    return distance(pts[THUMB_TIP], pts[PINKY_MCP]) / palm;
}
 
// The number that decides whether a finger is extended or folded.
inline double fingerScore(const std::array<Vector3, kNumLandmarks>& pts, Finger f) {
    if (f == Finger::Thumb) return thumbRatio(pts);
    const FingerAngles a = fingerAngles(pts, f);
    return a.base + a.mid;
}
 
inline FingerState initialState(double score, const Hysteresis& h) {
    return score >= h.mid() ? FingerState::Extended : FingerState::Folded;
}
 
inline FingerState nextState(FingerState prev, double score, const Hysteresis& h) {
    if (prev == FingerState::Extended && score < h.fold_below) return FingerState::Folded;
    if (prev == FingerState::Folded && score > h.extend_above) return FingerState::Extended;
    return prev;
}
 
struct HandState {
    std::array<FingerState, kNumFingers> fingers{};
 
    bool extended(Finger f) const {
        return fingers[static_cast<int>(f)] == FingerState::Extended;
    }
    int extendedCount() const {
        int n = 0;
        for (auto s : fingers) n += (s == FingerState::Extended) ? 1 : 0;
        return n;
    }
};
 
// Stateful: keep ONE analyzer per tracked hand (e.g. one for Left, one for
// Right), because the hysteresis needs the previous frame's state.
class FingerAnalyzer {
public:
    explicit FingerAnalyzer(Thresholds t = Thresholds{}) : th_(t) {}
 
    // pts: the 21 world landmarks of one hand.
    HandState update(const std::array<Vector3, kNumLandmarks>& pts) {
        HandState out;
        for (int i = 0; i < kNumFingers; ++i) {
            const Finger f = static_cast<Finger>(i);
            const Hysteresis& h = (f == Finger::Thumb) ? th_.thumb : th_.fingers;
            const double s = fingerScore(pts, f);
            state_[i] = initialized_ ? nextState(state_[i], s, h) : initialState(s, h);
            out.fingers[i] = state_[i];
        }
        initialized_ = true;
        return out;
    }
 
    void reset() { initialized_ = false; }
    const Thresholds& thresholds() const { return th_; }
 
private:
    Thresholds th_;
    bool initialized_{false};
    std::array<FingerState, kNumFingers> state_{};
};
 
}  // namespace handtrack
 