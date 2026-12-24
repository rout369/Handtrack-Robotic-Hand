// Live analyzer: reads JSON Lines frames from stdin (one frame per line), runs the
// filter + finger classifier from Milestones 03/04, prints the result, and measures
// the speed of every stage. When the input ends it prints a benchmark summary.
//
// Usage (quit the camera window with q so this program gets end-of-input):
//   python python/camera.py --stdout | ./build/stream_analyzer
//   python3 python/replay_source.py data/clip.jsonl | ./build/stream_analyzer --same-clock
//
// Options:
//   --print-every N     live status line every N frames (default 15, 0 = none)
//   --warmup N          frames left out of the statistics (default 30; start-up is slow)
//   --same-clock        Python and this program run on the SAME clock (same OS), so the
//                       transfer / end-to-end latency rows are valid. Do NOT use it for
//                       Windows Python -> WSL C++: those two clocks differ.
//   --mode M            none | ema | oneeuro (default oneeuro)
//   --alpha A, --min-cutoff HZ, --beta B, --max-speed MS, --no-reject
//
// Robot hand (Milestone 06):
//   --joints            print one JSON line per frame with the 17 robot joint angles on stdout
//                       (everything meant for people then goes to stderr)
//   --calibrate FILE    guided calibration at start-up (about 10 s: OPEN hand, then FIST), saved to FILE
//   --calib FILE        load a saved calibration
//   --hand H            which hand drives the robot: any (default) | Left | Right
//   --flip-flex / --flip-dev   reverse the wrist directions if the robot wrist bends the wrong way
//   --dip-coupling C    fingertip joint = C * middle joint (default 0.7)
#ifdef _WIN32
#ifndef NOMINMAX
#define NOMINMAX
#endif
#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif
#ifndef _WIN32_WINNT
#define _WIN32_WINNT 0x0A00
#endif
#include <windows.h>
#endif

#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <iostream>
#include <string>
#include <vector>

#include "hand_loader.hpp"
#include "hand_tracker.hpp"
#include "robot_mapper.hpp"
#include "stats.hpp"

using namespace handtrack;
using Clock = std::chrono::steady_clock;

static FILE* g_log = stdout;   // human-readable output (stderr when stdout carries the joint JSON)

// Wall-clock time in nanoseconds since 1970 (the same epoch Python's time.time_ns() uses).
static long long wallNs() {
#ifdef _WIN32
    FILETIME ft;
    GetSystemTimePreciseAsFileTime(&ft);  // microsecond precision (the plain version is ~15 ms)
    const unsigned long long t =
        (static_cast<unsigned long long>(ft.dwHighDateTime) << 32) | ft.dwLowDateTime;
    return static_cast<long long>((t - 116444736000000000ULL) * 100ULL);  // 1601 -> 1970
#else
    return std::chrono::duration_cast<std::chrono::nanoseconds>(
               std::chrono::system_clock::now().time_since_epoch())
        .count();
#endif
}
static double msBetween(Clock::time_point a, Clock::time_point b) {
    return std::chrono::duration<double, std::milli>(b - a).count();
}
static bool is(const char* a, const char* b) { return std::strcmp(a, b) == 0; }
static double fpsFromMs(double ms) { return ms > 0.0 ? 1000.0 / ms : 0.0; }

static std::string stateString(const HandState& s) {
    std::string out;
    for (int i = 0; i < kNumFingers; ++i)
        out += (s.fingers[i] == FingerState::Extended) ? 'E' : 'F';
    return out;
}

static void row(const char* name, const Series& s) {
    if (s.count() == 0) return;
    std::fprintf(g_log, "%-30s %8.2f %8.2f %8.2f %8.2f\n", name, s.mean(), s.pct(0.5), s.pct(0.95), s.max());
}

// Guided calibration driven by the frame timestamps, so it works live and when replaying a clip.
struct CalibSession {
    enum Phase { Waiting, OpenPrep, OpenCapture, FistPrep, FistCapture, Finished };
    Phase phase{Waiting};
    double t0{0.0};
    int last_second{-1};
    Calibrator cal;

    bool active() const { return phase != Finished; }
    const char* status() const {
        switch (phase) {
            case Waiting: return "calibrating_wait";
            case OpenPrep: case OpenCapture: return "calibrating_open";
            case FistPrep: case FistCapture: return "calibrating_fist";
            default: return "tracking";
        }
    }

    // hand: the hand that drives the robot this frame (nullptr if none). Returns true once, when finished.
    bool update(double t_ms, const TrackedHand* hand, Calibration& out, const std::string& path) {
        if (phase == Finished) return false;
        if (phase == Waiting) {
            if (!hand || !hand->visible) return false;
            t0 = t_ms;
            phase = OpenPrep;
            std::fprintf(g_log, "\nCALIBRATION 1/2: hold your hand OPEN, palm facing the camera, fingers up, wrist straight.\n");
        }
        const double e = t_ms - t0;
        const Phase before = phase;
        if (e >= 10000) phase = Finished;
        else if (e >= 8000) phase = FistCapture;
        else if (e >= 5000) phase = FistPrep;
        else if (e >= 3000) phase = OpenCapture;
        if (phase != before) {
            last_second = -1;
            if (phase == OpenCapture) std::fprintf(g_log, "  hold still, capturing the open hand...\n");
            if (phase == FistPrep) std::fprintf(g_log, "CALIBRATION 2/2: make a FIST (keep the palm toward the camera).\n");
            if (phase == FistCapture) std::fprintf(g_log, "  hold still, capturing the fist...\n");
        }
        if ((phase == OpenPrep || phase == FistPrep)) {
            const double end = (phase == OpenPrep) ? 3000 : 8000;
            const int left = static_cast<int>((end - e) / 1000.0) + 1;
            if (left != last_second) { last_second = left; std::fprintf(g_log, "  starting in %d...\n", left); }
        }
        if (hand && hand->visible) {
            if (phase == OpenCapture) cal.addOpen(hand->world);
            if (phase == FistCapture) cal.addClosed(hand->world);
        }
        if (phase == Finished) {
            std::string err;
            std::vector<std::string> warn;
            if (cal.finish(out, &err, &warn)) {
                std::fprintf(g_log, "Calibration done (%zu open frames, %zu fist frames).\n", cal.openCount(), cal.closedCount());
                for (const auto& w : warn) std::fprintf(g_log, "  note: %s\n", w.c_str());
                if (!path.empty() && saveCalibration(path, out))
                    std::fprintf(g_log, "Saved to %s. Next time use --calib %s\n\n", path.c_str(), path.c_str());
            } else {
                std::fprintf(g_log, "Calibration failed: %s. Using the previous values.\n\n", err.c_str());
            }
            return true;
        }
        return false;
    }
};

// One JSON line describing the robot pose for this frame. Timestamps are passed through so the
// viewer can measure camera -> robot latency.
static std::string poseJson(const Frame& f, const TrackedHand* th, const std::array<double, kNumRobotJoints>& j,
                            const char* status) {
    char buf[1024];
    int n = std::snprintf(buf, sizeof buf,
        "{\"type\":\"pose\",\"frame_id\":%ld,\"t_ms\":%.1f,\"t_capture_ns\":%lld,\"t_send_ns\":%lld,"
        "\"status\":\"%s\",\"hand\":%s%s%s,\"visible\":%s",
        f.frame_id, f.t_ms, f.t_capture_ns, f.t_send_ns, status,
        th ? "\"" : "null", th ? th->label.c_str() : "", th ? "\"" : "",
        (th && th->visible) ? "true" : "false");
    if (th) {
        n += std::snprintf(buf + n, sizeof buf - n, ",\"joints\":{");
        for (int i = 0; i < kNumRobotJoints; ++i)
            n += std::snprintf(buf + n, sizeof buf - n, "%s\"%s\":%.2f", i ? "," : "", robotJointNames()[i], j[i]);
        n += std::snprintf(buf + n, sizeof buf - n, "}");
    }
    std::snprintf(buf + n, sizeof buf - n, "}\n");
    return buf;
}

int main(int argc, char** argv) {
    TrackerConfig cfg;
    int print_every = 15;
    int warmup = 30;
    bool same_clock = false;
    bool joints_mode = false;
    std::string calibrate_path, calib_path, hand_pref = "any";
    MapOptions map_opt;
    for (int i = 1; i < argc; ++i) {
        const bool has_val = i + 1 < argc;
        if (is(argv[i], "--print-every") && has_val) print_every = std::atoi(argv[++i]);
        else if (is(argv[i], "--warmup") && has_val) warmup = std::atoi(argv[++i]);
        else if (is(argv[i], "--same-clock")) same_clock = true;
        else if (is(argv[i], "--joints")) joints_mode = true;
        else if (is(argv[i], "--calibrate") && has_val) calibrate_path = argv[++i];
        else if (is(argv[i], "--calib") && has_val) calib_path = argv[++i];
        else if (is(argv[i], "--hand") && has_val) hand_pref = argv[++i];
        else if (is(argv[i], "--flip-flex")) map_opt.flip_flex = true;
        else if (is(argv[i], "--flip-dev")) map_opt.flip_dev = true;
        else if (is(argv[i], "--dip-coupling") && has_val) map_opt.dip_coupling = std::atof(argv[++i]);
        else if (is(argv[i], "--mode") && has_val) {
            const char* m = argv[++i];
            cfg.filter.mode = is(m, "none") ? FilterMode::None
                            : is(m, "ema")  ? FilterMode::Ema : FilterMode::OneEuro;
        }
        else if (is(argv[i], "--alpha") && has_val) cfg.filter.ema_alpha = std::atof(argv[++i]);
        else if (is(argv[i], "--min-cutoff") && has_val) cfg.filter.min_cutoff = std::atof(argv[++i]);
        else if (is(argv[i], "--beta") && has_val) cfg.filter.beta = std::atof(argv[++i]);
        else if (is(argv[i], "--max-speed") && has_val) cfg.filter.max_speed = std::atof(argv[++i]);
        else if (is(argv[i], "--no-reject")) cfg.filter.reject_outliers = false;
        else std::fprintf(stderr, "Ignoring unknown option: %s\n", argv[i]);
    }

    if (joints_mode) g_log = stderr;   // stdout is reserved for the JSON lines
    std::ios::sync_with_stdio(false);
    std::cin.tie(nullptr);

    Calibration calibration;
    if (!calib_path.empty()) {
        std::string err;
        if (loadCalibration(calib_path, calibration, &err)) std::fprintf(g_log, "Loaded calibration from %s\n", calib_path.c_str());
        else std::fprintf(g_log, "Could not load calibration (%s); using defaults.\n", err.c_str());
    }
    CalibSession session;
    if (calibrate_path.empty()) session.phase = CalibSession::Finished;   // no guided calibration requested
    if (joints_mode && !calibration.wrist.valid && calibrate_path.empty())
        std::fprintf(g_log, "Note: no wrist calibration, so the robot wrist stays straight. Use --calibrate FILE once.\n");

    HandTracker tracker(cfg);
    Series s_cam_interval, s_infer, s_py_send, s_transfer, s_parse, s_proc, s_cpp, s_e2e;
    size_t frames = 0, measured = 0, bad_lines = 0, hands_total = 0, negative_clock = 0;
    long long prev_capture_ns = 0, first_recv_ns = 0, last_recv_ns = 0;

    std::string line;
    while (std::getline(std::cin, line)) {
        const long long recv_ns = wallNs();
        const auto t0 = Clock::now();
        if (line.empty() || line == "\r") continue;

        Frame f;
        if (!parseFrameLine(line, f)) {
            ++bad_lines;
            continue;
        }
        const auto t1 = Clock::now();

        std::vector<Detection> dets;
        for (const auto& h : f.hands) {
            if (!h.has_world) continue;
            Detection d;
            d.label = h.label;
            d.score = h.score;
            d.wrist_x = h[WRIST].x;
            d.wrist_y = h[WRIST].y;
            d.world = h.world;
            dets.push_back(d);
        }
        const auto out = tracker.update(f.t_ms, dets);
        const auto t2 = Clock::now();
        const long long done_ns = wallNs();

        // the hand that drives the robot: a visible one first, otherwise one that is briefly lost
        const TrackedHand* drive = nullptr;
        for (const auto& th : out) {
            if (hand_pref != "any" && th.label != hand_pref) continue;
            if (!drive || (th.visible && !drive->visible)) drive = &th;
        }
        if (session.active()) session.update(f.t_ms, drive, calibration, calibrate_path);
        if (joints_mode) {
            std::array<double, kNumRobotJoints> jv{};
            if (drive) jv = mapToRobot(drive->world, calibration, map_opt);
            const char* status = session.active() ? session.status() : (drive ? "tracking" : "no_hand");
            const std::string line = poseJson(f, drive, jv, status);
            std::fwrite(line.data(), 1, line.size(), stdout);
            std::fflush(stdout);
        }

        ++frames;
        hands_total += dets.size();
        const bool count_it = frames > static_cast<size_t>(warmup);  // skip start-up frames
        const double parse_ms = msBetween(t0, t1);
        const double proc_ms = msBetween(t1, t2);

        double e2e_ms = -1.0;
        if (f.t_capture_ns > 0) e2e_ms = (done_ns - f.t_capture_ns) / 1e6;

        if (count_it) {
            ++measured;
            if (first_recv_ns == 0) first_recv_ns = recv_ns;
            last_recv_ns = recv_ns;
            s_parse.add(parse_ms);
            s_proc.add(proc_ms);
            s_cpp.add(parse_ms + proc_ms);
            if (f.t_capture_ns > 0) {
                s_e2e.add(e2e_ms);
                if (e2e_ms < 0) ++negative_clock;
                if (prev_capture_ns > 0) s_cam_interval.add((f.t_capture_ns - prev_capture_ns) / 1e6);
            }
            if (f.t_send_ns > 0) {
                s_transfer.add((recv_ns - f.t_send_ns) / 1e6);
                if (f.t_capture_ns > 0) s_py_send.add((f.t_send_ns - f.t_capture_ns) / 1e6);
            }
            if (f.infer_ms > 0) s_infer.add(f.infer_ms);
        }
        if (f.t_capture_ns > 0) prev_capture_ns = f.t_capture_ns;

        if (print_every > 0 && frames % static_cast<size_t>(print_every) == 0) {
            std::fprintf(g_log, "[frame %ld]", f.frame_id);
            if (out.empty()) std::fprintf(g_log, " no hand");
            for (const auto& th : out)
                std::fprintf(g_log, " %s#%d %s(%d)%s", th.label.c_str(), th.id,
                            stateString(th.state).c_str(), th.state.extendedCount(),
                            th.visible ? "" : "~");
            std::fprintf(g_log, " | C++ %.2f ms", parse_ms + proc_ms);
            if (same_clock && e2e_ms >= 0) std::fprintf(g_log, " | e2e %.1f ms", e2e_ms);
            std::fprintf(g_log, "\n");
            std::fflush(g_log);
        }
    }

    if (frames == 0) {
        std::fprintf(g_log, "No frames received (bad lines: %zu).\n", bad_lines);
        return 1;
    }
    if (measured == 0) {
        std::fprintf(g_log, "Only %zu frames received: all of them fall inside the %d-frame warm-up.\n"
                    "Run longer, or use --warmup 0.\n", frames, warmup);
        return 1;
    }

    std::fprintf(g_log, "\n==== Pipeline summary: %zu frames received, %zu measured (first %d skipped as warm-up) ====\n",
                frames, measured, warmup);
    std::fprintf(g_log, "%zu hands seen, %zu bad lines\n\n", hands_total, bad_lines);
    std::fprintf(g_log, "%-30s %8s %8s %8s %8s\n", "Metric (ms)", "mean", "p50", "p95", "max");
    row("Camera frame interval", s_cam_interval);
    row("MediaPipe inference", s_infer);
    row("Python capture -> send", s_py_send);
    if (same_clock) {
        row("Transfer Python -> C++ *", s_transfer);
        row("End-to-end latency *", s_e2e);
    }
    row("C++ parse JSON", s_parse);
    row("C++ filter + classify", s_proc);
    row("C++ total (parse+classify)", s_cpp);

    const double span_s = (last_recv_ns - first_recv_ns) / 1e9;
    const double arr_fps = (span_s > 0 && measured > 1) ? (measured - 1) / span_s : 0.0;
    double cam_fps = 0.0;
    if (s_cam_interval.count() > 0) {
        cam_fps = fpsFromMs(s_cam_interval.mean());
        std::fprintf(g_log, "\nCamera: %.1f FPS average | %.1f typical (median) | %.1f in the slowest 5%% of frames\n",
                    cam_fps, fpsFromMs(s_cam_interval.pct(0.5)), fpsFromMs(s_cam_interval.pct(0.95)));
    }
    std::fprintf(g_log, "C++ received: %.1f FPS\n", arr_fps);
    if (s_cpp.mean() > 0)
        std::fprintf(g_log, "JSON parsing is %.0f%% of the C++ time per frame.\n",
                    100.0 * s_parse.mean() / s_cpp.mean());
    if (s_infer.count() > 0 && s_cpp.mean() > 0)
        std::fprintf(g_log, "MediaPipe takes %.0fx longer than all the C++ work.\n",
                    s_infer.mean() / s_cpp.mean());

    std::fprintf(g_log, "\nTargets (from the roadmap, not guarantees):\n");
    const double fps_for_target = cam_fps > 0 ? cam_fps : arr_fps;
    std::fprintf(g_log, "  camera >= 20 FPS ........ %s (%.1f average)\n",
                fps_for_target >= 20.0 ? "PASS" : "FAIL", fps_for_target);
    std::fprintf(g_log, "  C++ total p95 < 5 ms .... %s (%.2f ms)\n", s_cpp.pct(0.95) < 5.0 ? "PASS" : "FAIL",
                s_cpp.pct(0.95));

    if (same_clock) {
        std::fprintf(g_log, "\n* Valid only because you said both programs share one clock.\n");
        if (negative_clock > 0)
            std::fprintf(g_log, "  WARNING: %zu negative latency values: the clocks do NOT match. Ignore the * rows.\n",
                        negative_clock);
    } else {
        std::fprintf(g_log, "\nTransfer and end-to-end latency are not shown: Python and this program may use\n"
                    "different clocks (e.g. Windows and WSL). Run both on the same OS and add\n"
                    "--same-clock to see them.\n");
    }
    return 0;
}
