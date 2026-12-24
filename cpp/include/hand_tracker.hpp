#pragma once
#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <deque>
#include <map>
#include <string>
#include <vector>
 
#include "filter.hpp"
#include "finger_analyzer.hpp"
#include "hand.hpp"
 
namespace handtrack {
 
// One raw detection from the camera for one frame.
struct Detection {
    std::string label;  // "Left" / "Right" as reported by MediaPipe (can glitch)
    double score{0.0};
    double wrist_x{0.0}, wrist_y{0.0};  // image coordinates (0..1), used to match hands over time
    std::array<Vector3, kNumLandmarks> world{};
};
 
// What the tracker reports for one tracked hand in one frame.
struct TrackedHand {
    int id{0};                 // stays the same while the hand is tracked
    std::string label;         // stable label (majority vote), not the raw per-frame one
    bool visible{true};        // false = hand not detected this frame, pose is held ("coasting")
    int missing{0};            // consecutive frames without a detection
    bool rejected{false};      // this frame's detection was thrown out as a glitch
    std::array<Vector3, kNumLandmarks> world{};  // filtered world landmarks
    HandState state;           // finger states from the filtered landmarks
};
 
struct TrackerConfig {
    FilterConfig filter;
    Thresholds thresholds;
    int label_window{9};      // frames used for the label majority vote
    int max_missing{15};      // frames a hand may vanish before its track is dropped
    double match_dist{0.3};   // max wrist distance (image units) to match a detection to a track
    size_t max_tracks{2};
};
 
class HandTracker {
public:
    explicit HandTracker(TrackerConfig cfg = TrackerConfig{}) : cfg_(cfg) {}
 
    // Call once per camera frame, also when nothing was detected (so that
    // missing hands are aged and eventually dropped).
    std::vector<TrackedHand> update(double t_ms, const std::vector<Detection>& dets) {
        const double t = t_ms / 1000.0;
 
        // 1. Match detections to existing tracks by wrist distance (closest first).
        struct Pair { size_t ti, di; double d; };
        std::vector<Pair> pairs;
        for (size_t ti = 0; ti < tracks_.size(); ++ti)
            for (size_t di = 0; di < dets.size(); ++di) {
                const double d = std::hypot(tracks_[ti].wrist_x - dets[di].wrist_x,
                                            tracks_[ti].wrist_y - dets[di].wrist_y);
                if (d <= cfg_.match_dist) pairs.push_back({ti, di, d});
            }
        std::sort(pairs.begin(), pairs.end(),
                  [](const Pair& a, const Pair& b) { return a.d < b.d; });
 
        std::vector<int> track_det(tracks_.size(), -1);
        std::vector<bool> det_used(dets.size(), false);
        for (const auto& p : pairs) {
            if (track_det[p.ti] < 0 && !det_used[p.di]) {
                track_det[p.ti] = static_cast<int>(p.di);
                det_used[p.di] = true;
            }
        }
 
        // 2. Unmatched detections start new tracks (or replace a track that is currently lost).
        for (size_t di = 0; di < dets.size(); ++di) {
            if (det_used[di]) continue;
            if (tracks_.size() < cfg_.max_tracks) {
                tracks_.push_back(makeTrack(dets[di]));
                track_det.push_back(static_cast<int>(di));
                det_used[di] = true;
            } else {
                int worst = -1;
                for (size_t ti = 0; ti < tracks_.size(); ++ti)
                    if (track_det[ti] < 0 &&
                        (worst < 0 || tracks_[ti].missing > tracks_[worst].missing))
                        worst = static_cast<int>(ti);
                if (worst >= 0) {
                    tracks_[worst] = makeTrack(dets[di]);
                    track_det[worst] = static_cast<int>(di);
                    det_used[di] = true;
                }
            }
        }
 
        // 3. Update every track: filter + classify, or coast if it was not detected.
        std::vector<TrackedHand> out;
        for (size_t ti = 0; ti < tracks_.size(); ++ti) {
            Track& tr = tracks_[ti];
            if (track_det[ti] >= 0) {
                const Detection& d = dets[track_det[ti]];
                voteLabel(tr, d.label);
                tr.wrist_x = d.wrist_x;
                tr.wrist_y = d.wrist_y;
                tr.world = tr.filter.process(t, d.world);
                tr.state = tr.analyzer.update(tr.world);
                tr.missing = 0;
                out.push_back(snapshot(tr, true, tr.filter.lastRejected()));
            } else {
                ++tr.missing;
                if (tr.missing <= cfg_.max_missing) out.push_back(snapshot(tr, false, false));
            }
        }
 
        // 4. Drop tracks that have been lost for too long.
        tracks_.erase(std::remove_if(tracks_.begin(), tracks_.end(),
                                     [&](const Track& tr) { return tr.missing > cfg_.max_missing; }),
                      tracks_.end());
 
        std::sort(out.begin(), out.end(),
                  [](const TrackedHand& a, const TrackedHand& b) { return a.id < b.id; });
        return out;
    }
 
private:
    struct Track {
        int id{0};
        std::string label;
        std::deque<std::string> votes;
        double wrist_x{0.0}, wrist_y{0.0};
        int missing{0};
        LandmarkFilter filter;
        FingerAnalyzer analyzer;
        std::array<Vector3, kNumLandmarks> world{};
        HandState state;
    };
 
    Track makeTrack(const Detection& d) {
        Track tr;
        tr.id = next_id_++;
        tr.label = d.label;
        tr.votes.push_back(d.label);
        tr.wrist_x = d.wrist_x;
        tr.wrist_y = d.wrist_y;
        tr.filter = LandmarkFilter(cfg_.filter);
        tr.analyzer = FingerAnalyzer(cfg_.thresholds);
        return tr;
    }
 
    // A label only changes when another label holds a strict majority of the window.
    void voteLabel(Track& tr, const std::string& label) {
        tr.votes.push_back(label);
        while (static_cast<int>(tr.votes.size()) > cfg_.label_window) tr.votes.pop_front();
        std::map<std::string, int> counts;
        for (const auto& v : tr.votes) ++counts[v];
        std::string best = tr.label;
        for (const auto& kv : counts)
            if (kv.second > counts[best]) best = kv.first;
        tr.label = best;
    }
 
    static TrackedHand snapshot(const Track& tr, bool visible, bool rejected) {
        TrackedHand h;
        h.id = tr.id;
        h.label = tr.label;
        h.visible = visible;
        h.missing = tr.missing;
        h.rejected = rejected;
        h.world = tr.world;
        h.state = tr.state;
        return h;
    }
 
    TrackerConfig cfg_;
    std::vector<Track> tracks_;
    int next_id_{1};
};
 
}  // namespace handtrack
 