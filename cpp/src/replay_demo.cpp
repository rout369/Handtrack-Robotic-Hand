// Replays a recording twice: RAW (what we had before Milestone 04) and
// FILTERED (outlier rejection + smoothing + stable hand identity), and prints
// how many times each finger flips and how many frames match what you expect.
//
// Usage:
//   ./build/replay_demo ../data/open_palm_mixed.jsonl
//   ./build/replay_demo ../data/open_palm_away.jsonl --expect 5
//
// Options (all optional):
//   --expect N          count frames whose extended-finger count equals N
//   --mode M            none | ema | oneeuro   (default oneeuro)
//   --alpha A           EMA alpha, 0..1        (default 0.5)
//   --min-cutoff HZ     One Euro min cutoff    (default 1.5)
//   --beta B            One Euro beta          (default 20)
//   --max-speed MS      glitch speed limit m/s (default 2.0)
//   --max-rejects N     glitch frames in a row before accepting (default 8)
//   --no-reject         turn outlier rejection off
//   --label-window N    frames in the label vote (default 9)
//   --max-missing N     frames a hand may vanish before its track is dropped (default 15)
#include <array>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <exception>
#include <map>
#include <string>
#include <vector>
 
#include "hand_loader.hpp"
#include "hand_tracker.hpp"
 
using namespace handtrack;
 
struct Metrics {
    size_t total{0};
    size_t ext[kNumFingers] = {};
    size_t flips[kNumFingers] = {};
    size_t hist[kNumFingers + 1] = {};
    size_t expect_ok{0};
    size_t label_changes{0};
};
 
static bool is(const char* a, const char* b) { return std::strcmp(a, b) == 0; }
 
int main(int argc, char** argv) {
    if (argc < 2) {
        std::printf("Usage: %s <recording.jsonl> [--expect N] [--mode none|ema|oneeuro] ...\n", argv[0]);
        return 1;
    }
    TrackerConfig cfg;
    int expect = -1;
    for (int i = 2; i < argc; ++i) {
        const bool has_val = i + 1 < argc;
        if (is(argv[i], "--expect") && has_val) expect = std::atoi(argv[++i]);
        else if (is(argv[i], "--mode") && has_val) {
            const char* m = argv[++i];
            if (is(m, "none")) cfg.filter.mode = FilterMode::None;
            else if (is(m, "ema")) cfg.filter.mode = FilterMode::Ema;
            else cfg.filter.mode = FilterMode::OneEuro;
        }
        else if (is(argv[i], "--alpha") && has_val) cfg.filter.ema_alpha = std::atof(argv[++i]);
        else if (is(argv[i], "--min-cutoff") && has_val) cfg.filter.min_cutoff = std::atof(argv[++i]);
        else if (is(argv[i], "--beta") && has_val) cfg.filter.beta = std::atof(argv[++i]);
        else if (is(argv[i], "--max-speed") && has_val) cfg.filter.max_speed = std::atof(argv[++i]);
        else if (is(argv[i], "--max-rejects") && has_val) cfg.filter.max_rejects = std::atoi(argv[++i]);
        else if (is(argv[i], "--no-reject")) cfg.filter.reject_outliers = false;
        else if (is(argv[i], "--label-window") && has_val) cfg.label_window = std::atoi(argv[++i]);
        else if (is(argv[i], "--max-missing") && has_val) cfg.max_missing = std::atoi(argv[++i]);
        else std::printf("Ignoring unknown option: %s\n", argv[i]);
    }
 
    try {
        const auto frames = loadFrames(argv[1]);
 
        Metrics raw, filt;
        size_t coasted = 0, rejected = 0;
 
        // ---- RAW pipeline: one analyzer per raw label, no filter, no tracker ----
        struct RawTrack {
            FingerAnalyzer analyzer;
            bool has_prev{false};
            std::array<FingerState, kNumFingers> prev{};
        };
        std::map<std::string, RawTrack> raw_tracks;
        std::string prev_single_label;
 
        // ---- FILTERED pipeline ----
        HandTracker tracker(cfg);
        struct FiltTrack {
            std::array<FingerState, kNumFingers> prev{};
            std::string label;
            bool has_prev{false};
        };
        std::map<int, FiltTrack> filt_tracks;
 
        for (const auto& f : frames) {
            std::vector<Detection> dets;
            size_t n_with_world = 0;
            for (const auto& h : f.hands) {
                if (!h.has_world) continue;
                ++n_with_world;
 
                // raw
                RawTrack& rt = raw_tracks[h.label];
                const HandState s = rt.analyzer.update(h.world);
                ++raw.total;
                ++raw.hist[s.extendedCount()];
                if (expect >= 0 && s.extendedCount() == expect) ++raw.expect_ok;
                for (int i = 0; i < kNumFingers; ++i) {
                    if (s.fingers[i] == FingerState::Extended) ++raw.ext[i];
                    if (rt.has_prev && s.fingers[i] != rt.prev[i]) ++raw.flips[i];
                    rt.prev[i] = s.fingers[i];
                }
                rt.has_prev = true;
 
                Detection d;
                d.label = h.label;
                d.score = h.score;
                d.wrist_x = h[WRIST].x;
                d.wrist_y = h[WRIST].y;
                d.world = h.world;
                dets.push_back(d);
            }
            if (n_with_world == 1) {
                const std::string& lab = dets[0].label;
                if (!prev_single_label.empty() && lab != prev_single_label) ++raw.label_changes;
                prev_single_label = lab;
            }
 
            const auto out = tracker.update(f.t_ms, dets);
            for (const auto& th : out) {
                if (!th.visible) { ++coasted; continue; }
                if (th.rejected) ++rejected;
                FiltTrack& ft = filt_tracks[th.id];
                ++filt.total;
                ++filt.hist[th.state.extendedCount()];
                if (expect >= 0 && th.state.extendedCount() == expect) ++filt.expect_ok;
                for (int i = 0; i < kNumFingers; ++i) {
                    if (th.state.fingers[i] == FingerState::Extended) ++filt.ext[i];
                    if (ft.has_prev && th.state.fingers[i] != ft.prev[i]) ++filt.flips[i];
                    ft.prev[i] = th.state.fingers[i];
                }
                if (ft.has_prev && th.label != ft.label) ++filt.label_changes;
                ft.label = th.label;
                ft.has_prev = true;
            }
        }
 
        if (raw.total == 0) {
            std::printf("No hands with world landmarks found.\n");
            return 1;
        }
 
        const char* mode_name = cfg.filter.mode == FilterMode::None ? "none"
                              : cfg.filter.mode == FilterMode::Ema  ? "ema" : "oneeuro";
        std::printf("Hands analysed: %zu (raw) / %zu (filtered)\n", raw.total, filt.total);
        std::printf("Filter: %s", mode_name);
        if (cfg.filter.mode == FilterMode::Ema) std::printf(" alpha=%.2f", cfg.filter.ema_alpha);
        if (cfg.filter.mode == FilterMode::OneEuro)
            std::printf(" min_cutoff=%.2fHz beta=%.1f", cfg.filter.min_cutoff, cfg.filter.beta);
        if (cfg.filter.reject_outliers)
            std::printf(" | reject >%.1f m/s (hold up to %d)", cfg.filter.max_speed, cfg.filter.max_rejects);
        else
            std::printf(" | no outlier rejection");
        std::printf(" | label vote %d | coast %d\n\n", cfg.label_window, cfg.max_missing);
 
        std::printf("%-7s| flips raw -> filtered | extended raw -> filtered\n", "Finger");
        for (int i = 0; i < kNumFingers; ++i) {
            std::printf("%-7s| %9zu -> %-8zu | %8.1f%% -> %.1f%%\n", fingerName(static_cast<Finger>(i)),
                        raw.flips[i], filt.flips[i], 100.0 * raw.ext[i] / raw.total,
                        filt.total ? 100.0 * filt.ext[i] / filt.total : 0.0);
        }
        std::printf("\nHow many fingers extended (share of hands), raw -> filtered:\n");
        for (int n = 0; n <= kNumFingers; ++n)
            std::printf("  %d fingers: %5.1f%% -> %5.1f%%\n", n, 100.0 * raw.hist[n] / raw.total,
                        filt.total ? 100.0 * filt.hist[n] / filt.total : 0.0);
        if (expect >= 0)
            std::printf("\nFrames with exactly %d fingers: %.1f%% -> %.1f%%\n", expect,
                        100.0 * raw.expect_ok / raw.total,
                        filt.total ? 100.0 * filt.expect_ok / filt.total : 0.0);
        std::printf("\nLabel changes: %zu -> %zu\n", raw.label_changes, filt.label_changes);
        std::printf("Glitch frames rejected: %zu | frames coasted (hand missing): %zu\n", rejected, coasted);
    } catch (const std::exception& e) {
        std::printf("Error: %s\n", e.what());
        return 1;
    }
    return 0;
}
 