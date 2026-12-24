#include <array>
#include <cmath>
#include <cstdio>
#include <vector>
 
#include "hand_tracker.hpp"
 
using namespace handtrack;
using Pts = std::array<Vector3, kNumLandmarks>;
 
static int g_failed = 0;
#define CHECK(cond)                                                    \
    do {                                                               \
        if (!(cond)) {                                                 \
            std::printf("FAIL line %d: %s\n", __LINE__, #cond);        \
            ++g_failed;                                                \
        }                                                              \
    } while (0)
#define CHECK_NEAR(a, e, tol)                                                    \
    do {                                                                         \
        double a_ = (a), e_ = (e);                                               \
        if (std::fabs(a_ - e_) > (tol) || std::isnan(a_)) {                      \
            std::printf("FAIL line %d: %s = %.6f, expected %.6f\n", __LINE__, #a, a_, e_); \
            ++g_failed;                                                          \
        }                                                                        \
    } while (0)
 
// ---- synthetic hands (units scaled to metres: a hand is about 15 cm long) ----
static void setFinger(Pts& p, Landmark mcp, Landmark pip, Landmark dip, Landmark tip,
                      double x, bool extended) {
    p[mcp] = {x, 3, 0};
    p[pip] = {x, 5, 0};
    if (extended) { p[dip] = {x, 6.5, 0}; p[tip] = {x, 7.5, 0}; }
    else          { p[dip] = {x, 5, -1.5}; p[tip] = {x, 4, -1.5}; }
}
static Pts makeHand(bool thumb, bool index, bool middle, bool ring, bool pinky) {
    Pts p{};
    setFinger(p, INDEX_MCP, INDEX_PIP, INDEX_DIP, INDEX_TIP, 1.5, index);
    setFinger(p, MIDDLE_MCP, MIDDLE_PIP, MIDDLE_DIP, MIDDLE_TIP, 0.5, middle);
    setFinger(p, RING_MCP, RING_PIP, RING_DIP, RING_TIP, -0.5, ring);
    setFinger(p, PINKY_MCP, PINKY_PIP, PINKY_DIP, PINKY_TIP, -1.5, pinky);
    p[THUMB_CMC] = {1.0, 1.0, 0};
    p[THUMB_MCP] = {2.0, 1.5, 0};
    p[THUMB_IP] = thumb ? Vector3{3.5, 2.5, 0} : Vector3{1.0, 2.0, 0};
    p[THUMB_TIP] = thumb ? Vector3{4.5, 3.0, 0} : Vector3{0.0, 2.0, 0};
    for (auto& v : p) v = v * 0.02;
    return p;
}
static Pts lerp(const Pts& a, const Pts& b, double t) {
    Pts o{};
    for (int i = 0; i < kNumLandmarks; ++i) o[i] = a[i] * (1.0 - t) + b[i] * t;
    return o;
}
static Detection det(const std::string& label, double x, double y, const Pts& w) {
    Detection d;
    d.label = label;
    d.wrist_x = x;
    d.wrist_y = y;
    d.world = w;
    return d;
}
// deterministic pseudo-noise in [-1, 1]
static double noise(unsigned& s) {
    s = s * 1664525u + 1013904223u;
    return ((s >> 8) & 0xFFFF) / 32768.0 - 1.0;
}
static double stddev(const std::vector<double>& v) {
    double m = 0;
    for (double x : v) m += x;
    m /= v.size();
    double s = 0;
    for (double x : v) s += (x - m) * (x - m);
    return std::sqrt(s / v.size());
}
static int indexFlips(const std::vector<HandState>& s) {
    int n = 0;
    for (size_t i = 1; i < s.size(); ++i)
        if (s[i].extended(Finger::Index) != s[i - 1].extended(Finger::Index)) ++n;
    return n;
}
 
int main() {
    const double dt = 1.0 / 30.0;
    const Pts open = makeHand(true, true, true, true, true);
    const Pts fist = makeHand(false, false, false, false, false);
    const Pts indexFolded = makeHand(true, false, true, true, true);
    const Pts indexOpen = makeHand(false, true, false, false, false);
 
    // ---- EMA ----
    {
        EmaFilter e(0.5);
        CHECK_NEAR(e.filter({0, 0, 0}).x, 0.0, 1e-12);
        CHECK_NEAR(e.filter({1, 0, 0}).x, 0.5, 1e-12);   // 0.5*1 + 0.5*0
        CHECK_NEAR(e.filter({1, 0, 0}).x, 0.75, 1e-12);  // 0.5*1 + 0.5*0.5
        EmaFilter c(0.3);
        for (int i = 0; i < 20; ++i) CHECK_NEAR(c.filter({2, 2, 2}).y, 2.0, 1e-12);
    }
 
    // ---- One Euro ----
    {
        OneEuroFilter f(1.5, 20.0, 1.0);
        for (int i = 0; i < 20; ++i) CHECK_NEAR(f.filter(1.0, dt), 1.0, 1e-12);  // constant stays constant
 
        // Jitter at rest is reduced a lot
        OneEuroFilter g(1.5, 20.0, 1.0);
        unsigned seed = 7;
        std::vector<double> raw, filt;
        for (int i = 0; i < 300; ++i) {
            const double x = 0.5 + 0.003 * noise(seed);
            const double y = g.filter(x, dt);
            if (i >= 100) { raw.push_back(x); filt.push_back(y); }
        }
        CHECK(stddev(filt) < 0.6 * stddev(raw));
 
        // A larger beta follows a fast ramp with much less lag
        OneEuroFilter slow(1.5, 0.0, 1.0), fast(1.5, 20.0, 1.0);
        double err_slow = 0, err_fast = 0;
        for (int i = 0; i < 30; ++i) {
            const double x = 1.0 * dt * i;  // 1 m/s ramp
            err_slow = std::fabs(slow.filter(x, dt) - x);
            err_fast = std::fabs(fast.filter(x, dt) - x);
        }
        CHECK(err_fast < 0.5 * err_slow);
    }
 
    // ---- Outlier rejection (smoothing off, so outputs are exact) ----
    {
        FilterConfig cfg;
        cfg.mode = FilterMode::None;
        LandmarkFilter lf(cfg);
        double t = 0;
        for (int i = 0; i < 10; ++i, t += dt) lf.process(t, open);
 
        // one glitch frame (index finger jumps) -> held at the open pose
        Pts out = lf.process(t, indexFolded);
        t += dt;
        CHECK(lf.lastRejected());
        CHECK_NEAR(distance(out[INDEX_TIP], open[INDEX_TIP]), 0.0, 1e-12);
        out = lf.process(t, open);
        t += dt;
        CHECK(!lf.lastRejected());
 
        // a sustained change is accepted once seen max_rejects times
        for (int k = 1; k < cfg.max_rejects; ++k, t += dt) {
            out = lf.process(t, indexFolded);
            CHECK_NEAR(distance(out[INDEX_TIP], open[INDEX_TIP]), 0.0, 1e-12);  // still held
        }
        out = lf.process(t, indexFolded);
        t += dt;
        CHECK_NEAR(distance(out[INDEX_TIP], indexFolded[INDEX_TIP]), 0.0, 1e-12);  // accepted
 
        // a track that STARTS on a glitch frame recovers once the true pose keeps appearing
        LandmarkFilter lf3(cfg);
        double t3 = 0;
        lf3.process(t3, indexFolded);
        t3 += dt;
        Pts rec{};
        for (int k = 0; k < cfg.max_rejects; ++k, t3 += dt) rec = lf3.process(t3, open);
        CHECK_NEAR(distance(rec[INDEX_TIP], open[INDEX_TIP]), 0.0, 1e-12);
 
        // a glitch pattern that keeps coming back does not drag the pose away
        LandmarkFilter lf4(cfg);
        double t4 = 0;
        bool stayed = true;
        for (int i = 0; i < 120; ++i, t4 += dt) {
            const bool g = (i % 10) < 2 && i > 5;  // two glitch frames in every ten
            const Pts o = lf4.process(t4, g ? indexFolded : open);
            if (i > 5) stayed = stayed && distance(o[INDEX_TIP], open[INDEX_TIP]) < 1e-12;
        }
        CHECK(stayed);
 
        // a normal, smooth hand closing is never rejected
        LandmarkFilter lf2(cfg);
        double t2 = 0;
        for (int i = 0; i <= 15; ++i, t2 += dt) lf2.process(t2, lerp(open, fist, i / 15.0));
        CHECK(lf2.rejectedFrames() == 0);
    }
 
    // ---- Tracker: label voting ----
    {
        TrackerConfig cfg;
        cfg.filter.mode = FilterMode::None;
        HandTracker tr(cfg);
        bool all_left = true;
        for (int i = 0; i < 25; ++i) {
            const std::string raw = (i == 12) ? "Right" : "Left";  // one-frame label glitch
            auto out = tr.update(i * 33.3, {det(raw, 0.5, 0.5, open)});
            all_left = all_left && out.size() == 1 && out[0].label == "Left";
        }
        CHECK(all_left);
    }
 
    // ---- Tracker: identity survives a change of detection order ----
    {
        TrackerConfig cfg;
        cfg.filter.mode = FilterMode::None;
        HandTracker tr(cfg);
        const Detection a = det("Left", 0.25, 0.5, open), b = det("Right", 0.75, 0.5, fist);
        auto o1 = tr.update(0, {a, b});
        auto o2 = tr.update(33, {b, a});
        CHECK(o1.size() == 2 && o2.size() == 2);
        CHECK(o1[0].id != o1[1].id);
        CHECK(o1[0].id == o2[0].id && o1[1].id == o2[1].id);
        CHECK(o2[0].label == "Left" && o2[1].label == "Right");
        CHECK(o2[0].state.extendedCount() == 5 && o2[1].state.extendedCount() == 0);
    }
 
    // ---- Tracker: dropout coasting and recovery ----
    {
        TrackerConfig cfg;
        cfg.filter.mode = FilterMode::None;
        cfg.max_missing = 5;
        HandTracker tr(cfg);
        double t = 0;
        int id = 0;
        for (int i = 0; i < 10; ++i, t += 33.3) id = tr.update(t, {det("Left", 0.5, 0.5, open)})[0].id;
 
        bool coasted = true;
        for (int i = 0; i < 5; ++i, t += 33.3) {  // hand disappears for 5 frames
            auto out = tr.update(t, {});
            coasted = coasted && out.size() == 1 && !out[0].visible && out[0].id == id &&
                      out[0].state.extendedCount() == 5;
        }
        CHECK(coasted);
 
        auto back = tr.update(t, {det("Left", 0.5, 0.5, open)});  // returns within the window
        t += 33.3;
        CHECK(back.size() == 1 && back[0].visible && back[0].id == id);
 
        for (int i = 0; i < 6; ++i, t += 33.3) tr.update(t, {});  // gone for too long
        CHECK(tr.update(t, {}).empty());
        t += 33.3;
        auto again = tr.update(t, {det("Left", 0.5, 0.5, open)});
        CHECK(again.size() == 1 && again[0].id != id);  // a brand-new track
    }
 
    // ---- End to end: glitches removed, a real change still passes ----
    {
        std::vector<Pts> seq;
        std::vector<bool> is_glitch;
        auto push = [&](const Pts& p, bool g) { seq.push_back(p); is_glitch.push_back(g); };
 
        for (int i = 0; i < 90; ++i) {
            const bool g = (i == 35) || (i == 50 || i == 51) || (i == 70 || i == 71 || i == 72);
            push(g ? indexFolded : open, g);
        }
        for (int i = 0; i <= 15; ++i) push(lerp(open, fist, i / 15.0), false);  // real closing
        for (int i = 0; i < 45; ++i) {
            const bool g = (i == 10) || (i == 25 || i == 26);
            push(g ? lerp(fist, indexOpen, 1.0) : fist, g);
        }
 
        FingerAnalyzer raw_an;
        std::vector<HandState> raw_states, filt_states;
        HandTracker tr;
        for (size_t i = 0; i < seq.size(); ++i) {
            raw_states.push_back(raw_an.update(seq[i]));
            auto out = tr.update(i * 33.3, {det("Left", 0.5, 0.5, seq[i])});
            filt_states.push_back(out[0].state);
        }
        CHECK(indexFlips(raw_states) >= 8);   // the glitches make the raw index flicker
        CHECK(indexFlips(filt_states) == 1);  // only the real open -> closed change remains
        CHECK(filt_states.back().extendedCount() == 0);
        CHECK(filt_states[80].extendedCount() == 5);
    }
 
    if (g_failed == 0) {
        std::printf("All filter/tracker tests passed.\n");
        return 0;
    }
    std::printf("%d test(s) failed.\n", g_failed);
    return 1;
}
 