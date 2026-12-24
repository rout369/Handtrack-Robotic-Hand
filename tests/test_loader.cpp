#include <cstdio>
#include <fstream>
#include <string>
 
#include "hand_loader.hpp"
 
using namespace handtrack;
 
static int g_failed = 0;
#define CHECK(cond)                                                        \
    do {                                                                   \
        if (!(cond)) {                                                     \
            std::printf("FAIL line %d: %s\n", __LINE__, #cond);            \
            ++g_failed;                                                    \
        }                                                                  \
    } while (0)
 
static nlohmann::json makeHand(const std::string& label, int n_landmarks,
                               bool with_world = false) {
    nlohmann::json lms = nlohmann::json::array();
    nlohmann::json wlms = nlohmann::json::array();
    for (int i = 0; i < n_landmarks; ++i) {
        lms.push_back({{"x", i * 0.01}, {"y", i * 0.02}, {"z", i * 0.03}});
        wlms.push_back({{"x", i * 0.001}, {"y", i * 0.002}, {"z", i * 0.003}});
    }
    nlohmann::json h = {{"label", label}, {"score", 0.9}, {"landmarks", lms}};
    if (with_world) h["world_landmarks"] = wlms;
    return h;
}
 
int main() {
    const std::string path = "/tmp/handtrack_test.jsonl";
    {
        std::ofstream out(path);
        // Frame 0: one valid Right hand
        out << nlohmann::json{{"frame_id", 0}, {"t_ms", 0},
                              {"hands", {makeHand("Right", 21, true)}}}.dump() << "\n";
        // Frame 1: no hands
        out << nlohmann::json{{"frame_id", 1}, {"t_ms", 33},
                              {"hands", nlohmann::json::array()}}.dump() << "\n";
        // Frame 2: one valid hand + one broken hand (20 landmarks)
        out << nlohmann::json{{"frame_id", 2}, {"t_ms", 66},
                              {"hands", {makeHand("Left", 21), makeHand("Right", 20)}}}.dump() << "\n";
        // Garbage line
        out << "this is not json\n";
    }
 
    LoadStats stats;
    auto frames = loadFrames(path, &stats);
 
    CHECK(frames.size() == 3);
    CHECK(stats.bad_lines == 1);
    CHECK(stats.bad_hands == 1);
    CHECK(frames[0].hands.size() == 1);
    CHECK(frames[1].hands.empty());
    CHECK(frames[2].hands.size() == 1);
    CHECK(frames[0].hands[0].label == "Right");
    CHECK(frames[2].hands[0].label == "Left");
 
    // Landmark 8 was written as (0.08, 0.16, 0.24)
    const Vector3& tip = frames[0].hands[0][INDEX_TIP];
    CHECK(std::fabs(tip.x - 0.08) < 1e-12);
    CHECK(std::fabs(tip.y - 0.16) < 1e-12);
    CHECK(std::fabs(tip.z - 0.24) < 1e-12);
 
    // World landmarks: present in frame 0, absent in frame 2
    CHECK(frames[0].hands[0].has_world);
    CHECK(!frames[2].hands[0].has_world);
    // Landmark 8 world was written as (0.008, 0.016, 0.024)
    const Vector3& wtip = frames[0].hands[0].w(INDEX_TIP);
    CHECK(std::fabs(wtip.x - 0.008) < 1e-12);
    CHECK(std::fabs(wtip.y - 0.016) < 1e-12);
    CHECK(std::fabs(wtip.z - 0.024) < 1e-12);
 
    // parseFrameLine: timing fields from camera.py --stdout, and rejection of garbage
    {
        nlohmann::json j = {{"frame_id", 5}, {"t_ms", 166.5},
                            {"t_capture_ns", 1700000000123456789LL},
                            {"t_send_ns", 1700000000123999999LL}, {"infer_ms", 8.25},
                            {"hands", {makeHand("Left", 21, true)}}};
        Frame f;
        CHECK(parseFrameLine(j.dump(), f));
        CHECK(f.frame_id == 5 && f.hands.size() == 1);
        CHECK(f.t_capture_ns == 1700000000123456789LL);  // large integers must survive exactly
        CHECK(f.t_send_ns == 1700000000123999999LL);
        CHECK(std::fabs(f.infer_ms - 8.25) < 1e-12);
 
        Frame g;
        CHECK(!parseFrameLine("{not json", g));
        CHECK(!parseFrameLine("{\"hands\": []}", g));  // no frame_id
        CHECK(parseFrameLine(j.dump() + "\r", g));      // Windows line ending is tolerated
    }
 
    // Missing file must throw
    bool threw = false;
    try { loadFrames("/tmp/does_not_exist.jsonl"); } catch (const std::runtime_error&) { threw = true; }
    CHECK(threw);
 
    if (g_failed == 0) {
        std::printf("All loader tests passed.\n");
        return 0;
    }
    std::printf("%d test(s) failed.\n", g_failed);
    return 1;
}
 