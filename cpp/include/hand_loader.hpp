#pragma once
#include <fstream>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>
 
#include "hand.hpp"
#include "nlohmann/json.hpp"
 
namespace handtrack {
 
struct LoadStats {
    size_t bad_lines{0};   // lines that were not valid JSON / frames
    size_t bad_hands{0};   // hands skipped (e.g. not exactly 21 landmarks)
};
 
// Parses ONE JSON line (one frame) into `f`. Returns false if the line is not a
// valid frame. Used by the file loader and by the live stream analyzer.
inline bool parseFrameLine(const std::string& line, Frame& f, LoadStats* stats = nullptr) {
    try {
        const auto j = nlohmann::json::parse(line);
        Frame out;
        out.frame_id = j.at("frame_id").get<long>();
        out.t_ms = j.value("t_ms", 0.0);
        out.t_capture_ns = j.value("t_capture_ns", 0LL);  // optional: set by camera.py --stdout
        out.t_send_ns = j.value("t_send_ns", 0LL);
        out.infer_ms = j.value("infer_ms", 0.0);
 
        for (const auto& jh : j.at("hands")) {
            const auto& lms = jh.at("landmarks");
            if (lms.size() != static_cast<size_t>(kNumLandmarks)) {
                if (stats) ++stats->bad_hands;
                continue;
            }
            Hand h;
            h.label = jh.at("label").get<std::string>();
            h.score = jh.value("score", 0.0);
            for (int i = 0; i < kNumLandmarks; ++i) {
                h.landmarks[i] = Vector3(lms[i].at("x").get<double>(),
                                         lms[i].at("y").get<double>(),
                                         lms[i].at("z").get<double>());
            }
            // Optional: older recordings don't have world landmarks.
            if (jh.contains("world_landmarks") &&
                jh["world_landmarks"].size() == static_cast<size_t>(kNumLandmarks)) {
                const auto& wl = jh["world_landmarks"];
                for (int i = 0; i < kNumLandmarks; ++i) {
                    h.world[i] = Vector3(wl[i].at("x").get<double>(),
                                         wl[i].at("y").get<double>(),
                                         wl[i].at("z").get<double>());
                }
                h.has_world = true;
            }
            out.hands.push_back(std::move(h));
        }
        f = std::move(out);
        return true;
    } catch (const nlohmann::json::exception&) {
        return false;
    }
}
 
// Loads a .jsonl file written by camera.py --record.
// Bad lines/hands are skipped and counted in `stats`, so one corrupt
// frame never kills a whole recording.
inline std::vector<Frame> loadFrames(const std::string& path, LoadStats* stats = nullptr) {
    std::ifstream in(path);
    if (!in) throw std::runtime_error("Cannot open file: " + path);
 
    LoadStats local;
    std::vector<Frame> frames;
    std::string line;
    while (std::getline(in, line)) {
        if (line.empty() || line == "\r") continue;
        Frame f;
        if (parseFrameLine(line, f, &local)) frames.push_back(std::move(f));
        else ++local.bad_lines;
    }
    if (stats) *stats = local;
    return frames;
}
 
}  // namespace handtrack
 