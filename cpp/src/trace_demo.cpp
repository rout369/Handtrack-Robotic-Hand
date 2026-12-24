// Usage:
//   ./build/trace_demo ../data/open_palm_away.jsonl
//   ./build/trace_demo ../data/open_palm_away.jsonl --expect 5
//
// Prints every run of consecutive frames in which a hand's finger states did
// not change. With --expect N, only runs whose extended-finger count differs
// from N are shown (e.g. --expect 5 for a clip where the hand stays fully open).
//
// Columns:  [first frame - last frame] time  hand  length | states | count | mean scores
// States are in the order T I M R P (Thumb Index Middle Ring Pinky): E = extended, F = folded.
// Mean scores: thumb ratio, then base+mid degrees for I M R P.
#include <algorithm>
#include <array>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <exception>
#include <map>
#include <string>
#include <vector>
 
#include "finger_analyzer.hpp"
#include "hand_loader.hpp"
 
using namespace handtrack;
 
struct Run {
    std::string label;
    long first_frame{0}, last_frame{0};
    double start_ms{0.0};
    size_t n{0};
    HandState state;
    std::array<double, kNumFingers> score_sum{};
};
 
struct Track {
    FingerAnalyzer analyzer;
    bool active{false};
    Run run;
};
 
static std::string stateString(const HandState& s) {
    std::string out;
    for (int i = 0; i < kNumFingers; ++i)
        out += (s.fingers[i] == FingerState::Extended) ? 'E' : 'F';
    return out;
}
 
int main(int argc, char** argv) {
    if (argc < 2) {
        std::printf("Usage: %s <recording.jsonl> [--expect N]\n", argv[0]);
        return 1;
    }
    int expect = -1;
    for (int i = 2; i < argc; ++i) {
        if (std::strcmp(argv[i], "--expect") == 0 && i + 1 < argc) {
            expect = std::atoi(argv[++i]);
        }
    }
 
    try {
        const auto frames = loadFrames(argv[1]);
        std::map<std::string, Track> tracks;
        std::vector<Run> runs;
        size_t total = 0, wrong = 0;
 
        for (const auto& f : frames) {
            for (const auto& h : f.hands) {
                if (!h.has_world) continue;
                Track& t = tracks[h.label];
                const HandState s = t.analyzer.update(h.world);
                ++total;
                if (expect >= 0 && s.extendedCount() != expect) ++wrong;
 
                if (t.active && t.run.state.fingers == s.fingers) {
                    ++t.run.n;
                    t.run.last_frame = f.frame_id;
                } else {
                    if (t.active) runs.push_back(t.run);
                    t.run = Run{};
                    t.run.label = h.label;
                    t.run.first_frame = t.run.last_frame = f.frame_id;
                    t.run.start_ms = f.t_ms;
                    t.run.n = 1;
                    t.run.state = s;
                    t.active = true;
                }
                for (int i = 0; i < kNumFingers; ++i)
                    t.run.score_sum[i] += fingerScore(h.world, static_cast<Finger>(i));
            }
        }
        for (auto& kv : tracks)
            if (kv.second.active) runs.push_back(kv.second.run);
 
        std::sort(runs.begin(), runs.end(), [](const Run& a, const Run& b) {
            return a.first_frame < b.first_frame;
        });
 
        std::printf("States: T I M R P  (E = extended, F = folded)\n");
        std::printf("Scores: thumb ratio | index middle ring pinky (base+mid deg)\n\n");
 
        size_t shown = 0;
        for (const auto& r : runs) {
            if (expect >= 0 && r.state.extendedCount() == expect) continue;
            ++shown;
            std::printf("[%ld-%ld] %5.1fs %-5s n=%-3zu %s cnt=%d | %.2f %.0f %.0f %.0f %.0f\n",
                        r.first_frame, r.last_frame, r.start_ms / 1000.0, r.label.c_str(), r.n,
                        stateString(r.state).c_str(), r.state.extendedCount(),
                        r.score_sum[0] / r.n, r.score_sum[1] / r.n, r.score_sum[2] / r.n,
                        r.score_sum[3] / r.n, r.score_sum[4] / r.n);
        }
 
        std::printf("\nHands analysed: %zu, runs: %zu", total, runs.size());
        if (expect >= 0) {
            std::printf(", runs shown (count != %d): %zu\n", expect, shown);
            std::printf("Frames with count != %d: %zu (%.1f%%)\n", expect, wrong,
                        total ? 100.0 * wrong / total : 0.0);
        } else {
            std::printf("\n");
        }
    } catch (const std::exception& e) {
        std::printf("Error: %s\n", e.what());
        return 1;
    }
    return 0;
}
 