// Usage: ./build/handtrack_inspect ../data/open_palm.jsonl
#include <cstdio>
#include <exception>
 
#include "hand_loader.hpp"
 
using namespace handtrack;
 
int main(int argc, char** argv) {
    if (argc < 2) {
        std::printf("Usage: %s <recording.jsonl>\n", argv[0]);
        return 1;
    }
    try {
        LoadStats stats;
        const auto frames = loadFrames(argv[1], &stats);
 
        size_t n0 = 0, n1 = 0, n2 = 0;
        for (const auto& f : frames) {
            if (f.hands.empty()) ++n0;
            else if (f.hands.size() == 1) ++n1;
            else ++n2;
        }
        std::printf("Frames loaded: %zu  (bad lines: %zu, bad hands: %zu)\n",
                    frames.size(), stats.bad_lines, stats.bad_hands);
        std::printf("Frames with 0 / 1 / 2 hands: %zu / %zu / %zu\n", n0, n1, n2);
 
        for (const auto& f : frames) {
            if (f.hands.empty()) continue;
            const Hand& h = f.hands[0];
            std::printf("\nFirst frame with a hand (frame %ld, %s):\n", f.frame_id, h.label.c_str());
            const Vector3& w = h[WRIST];
            const Vector3& t = h[INDEX_TIP];
            std::printf("  Wrist     = (%.3f, %.3f, %.3f)\n", w.x, w.y, w.z);
            std::printf("  Index tip = (%.3f, %.3f, %.3f)\n", t.x, t.y, t.z);
            std::printf("  Wrist -> index tip distance (image coords, distorted) = %.3f\n",
                        distance(w, t));
            if (h.has_world) {
                const double d_m = distance(h.w(WRIST), h.w(INDEX_TIP));
                std::printf("  Wrist -> index tip distance (world) = %.1f cm\n", d_m * 100.0);
            } else {
                std::printf("  (no world landmarks: re-record with the updated camera.py)\n");
            }
            break;
        }
    } catch (const std::exception& e) {
        std::printf("Error: %s\n", e.what());
        return 1;
    }
    return 0;
}
 