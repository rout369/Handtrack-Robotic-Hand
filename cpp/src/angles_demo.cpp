// Usage: ./build/angles_demo ../data/open_hold.jsonl
// Prints 5th / 50th / 95th percentile of every finger angle and decision score.
// Percentiles ignore transition frames and tracking glitches better than min/max.
#include <algorithm>
#include <cstdio>
#include <exception>
#include <vector>
 
#include "finger_analyzer.hpp"
#include "geometry.hpp"
#include "hand_loader.hpp"
 
using namespace handtrack;
 
struct Series {
    std::vector<double> v;
    void add(double x) { v.push_back(x); }
    double pct(double p) const {  // p in [0,1], linear interpolation
        if (v.empty()) return 0.0;
        std::vector<double> s = v;
        std::sort(s.begin(), s.end());
        const double pos = p * (s.size() - 1);
        const size_t lo = static_cast<size_t>(pos);
        const size_t hi = std::min(lo + 1, s.size() - 1);
        return s[lo] + (s[hi] - s[lo]) * (pos - lo);
    }
};
 
static void printTriple(const Series& s) {
    std::printf(" %5.1f %5.1f %5.1f ", s.pct(0.05), s.pct(0.50), s.pct(0.95));
}
 
int main(int argc, char** argv) {
    if (argc < 2) {
        std::printf("Usage: %s <recording.jsonl>\n", argv[0]);
        return 1;
    }
    try {
        const auto frames = loadFrames(argv[1]);
        Series base[kNumFingers], mid[kNumFingers], tip[kNumFingers], score[kNumFingers];
        size_t used = 0;
 
        for (const auto& f : frames) {
            for (const auto& h : f.hands) {
                if (!h.has_world) continue;
                ++used;
                for (int i = 0; i < kNumFingers; ++i) {
                    const Finger fg = static_cast<Finger>(i);
                    const FingerAngles a = fingerAngles(h.world, fg);
                    base[i].add(a.base);
                    mid[i].add(a.mid);
                    tip[i].add(a.tip);
                    score[i].add(fingerScore(h.world, fg));
                }
            }
        }
        if (used == 0) {
            std::printf("No hands with world landmarks found. Re-record with the updated camera.py.\n");
            return 1;
        }
 
        std::printf("Hands analysed: %zu\n\n", used);
        std::printf("Angles (deg), each column = p5  p50  p95\n");
        std::printf("%-7s|   base            |   mid             |   tip\n", "Finger");
        for (int i = 0; i < kNumFingers; ++i) {
            std::printf("%-7s|", fingerName(static_cast<Finger>(i)));
            printTriple(base[i]); std::printf("|");
            printTriple(mid[i]);  std::printf("|");
            printTriple(tip[i]);  std::printf("\n");
        }
 
        const Thresholds th;
        std::printf("\nDecision score, p5  p50  p95\n");
        std::printf("(fingers: base+mid in deg, fold<%.0f extend>%.0f)\n", th.fingers.fold_below, th.fingers.extend_above);
        std::printf("(thumb: tip-to-pinky-base / palm width, fold<%.2f extend>%.2f)\n", th.thumb.fold_below, th.thumb.extend_above);
        for (int i = 0; i < kNumFingers; ++i) {
            std::printf("%-7s| %7.2f %7.2f %7.2f\n", fingerName(static_cast<Finger>(i)),
                        score[i].pct(0.05), score[i].pct(0.50), score[i].pct(0.95));
        }
    } catch (const std::exception& e) {
        std::printf("Error: %s\n", e.what());
        return 1;
    }
    return 0;
}
 