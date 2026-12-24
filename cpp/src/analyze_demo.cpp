// Usage: ./build/analyze_demo ../data/open_palm_w1.jsonl
// Runs the finger classifier over a recording and reports, per finger:
//   % of frames extended, and how many times the state flipped with
//   hysteresis vs. with a plain single threshold (to show what hysteresis buys).
#include <array>
#include <cstdio>
#include <exception>
#include <map>
#include <string>
 
#include "finger_analyzer.hpp"
#include "hand_loader.hpp"
 
using namespace handtrack;
 
struct Track {
    FingerAnalyzer analyzer;
    bool has_prev{false};
    std::array<FingerState, kNumFingers> prev_h{}, prev_raw{};
};
 
int main(int argc, char** argv) {
    if (argc < 2) {
        std::printf("Usage: %s <recording.jsonl>\n", argv[0]);
        return 1;
    }
    try {
        const auto frames = loadFrames(argv[1]);
        const Thresholds th;
        std::map<std::string, Track> tracks;  // one analyzer per hand label
 
        size_t total = 0;
        size_t ext[kNumFingers] = {};
        size_t flips_h[kNumFingers] = {};
        size_t flips_raw[kNumFingers] = {};
        size_t count_hist[kNumFingers + 1] = {};
 
        for (const auto& f : frames) {
            for (const auto& h : f.hands) {
                if (!h.has_world) continue;
                Track& t = tracks[h.label];
                const HandState s = t.analyzer.update(h.world);
                ++total;
                ++count_hist[s.extendedCount()];
 
                std::array<FingerState, kNumFingers> raw{};
                for (int i = 0; i < kNumFingers; ++i) {
                    const Finger fg = static_cast<Finger>(i);
                    const Hysteresis& hy = (fg == Finger::Thumb) ? th.thumb : th.fingers;
                    raw[i] = fingerScore(h.world, fg) >= hy.mid() ? FingerState::Extended
                                                                  : FingerState::Folded;
                    if (s.fingers[i] == FingerState::Extended) ++ext[i];
                    if (t.has_prev) {
                        if (s.fingers[i] != t.prev_h[i]) ++flips_h[i];
                        if (raw[i] != t.prev_raw[i]) ++flips_raw[i];
                    }
                    t.prev_h[i] = s.fingers[i];
                    t.prev_raw[i] = raw[i];
                }
                t.has_prev = true;
            }
        }
        if (total == 0) {
            std::printf("No hands with world landmarks found.\n");
            return 1;
        }
        std::printf("Hands analysed: %zu\n\n", total);
        std::printf("%-7s| extended | flips (hysteresis) | flips (single threshold)\n", "Finger");
        for (int i = 0; i < kNumFingers; ++i) {
            std::printf("%-7s| %6.1f%%  | %18zu | %24zu\n", fingerName(static_cast<Finger>(i)),
                        100.0 * ext[i] / total, flips_h[i], flips_raw[i]);
        }
        std::printf("\nHow many fingers extended (share of hands):\n");
        for (int n = 0; n <= kNumFingers; ++n)
            std::printf("  %d fingers: %5.1f%%\n", n, 100.0 * count_hist[n] / total);
    } catch (const std::exception& e) {
        std::printf("Error: %s\n", e.what());
        return 1;
    }
    return 0;
}
 