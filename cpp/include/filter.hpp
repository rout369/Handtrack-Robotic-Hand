#pragma once
#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
 
#include "hand.hpp"
#include "vector3.hpp"
 
namespace handtrack {
 
constexpr double kPiValue = 3.14159265358979323846;
 
// ---------------------------------------------------------------------------
// EMA:  S_t = alpha * X_t + (1 - alpha) * S_{t-1}
// Small alpha = smooth but laggy, alpha = 1 = no smoothing.
// ---------------------------------------------------------------------------
class EmaFilter {
public:
    explicit EmaFilter(double alpha = 0.5) : alpha_(std::clamp(alpha, 0.001, 1.0)) {}
 
    Vector3 filter(const Vector3& x) {
        if (!init_) {
            s_ = x;
            init_ = true;
        } else {
            s_ = x * alpha_ + s_ * (1.0 - alpha_);
        }
        return s_;
    }
    void reset() { init_ = false; }
 
private:
    double alpha_;
    Vector3 s_{};
    bool init_{false};
};
 
// ---------------------------------------------------------------------------
// One Euro filter (Casiez et al. 2012): a low-pass whose cutoff rises with
// speed. Slow movement -> heavy smoothing (kills jitter); fast movement ->
// light smoothing (low lag).
//   cutoff = min_cutoff + beta * |filtered speed|
// Units here: positions in metres, speeds in m/s, cutoffs in Hz.
// ---------------------------------------------------------------------------
class OneEuroFilter {
public:
    OneEuroFilter(double min_cutoff = 1.5, double beta = 20.0, double d_cutoff = 1.0)
        : min_cutoff_(min_cutoff), beta_(beta), d_cutoff_(d_cutoff) {}
 
    double filter(double x, double dt) {
        if (dt <= 0.0) dt = 1.0 / 30.0;
        if (!init_) {
            x_hat_ = x;
            dx_hat_ = 0.0;
            prev_ = x;
            init_ = true;
            return x;
        }
        const double dx = (x - prev_) / dt;
        prev_ = x;
        dx_hat_ = dx_hat_ + alphaFor(d_cutoff_, dt) * (dx - dx_hat_);
        const double cutoff = min_cutoff_ + beta_ * std::fabs(dx_hat_);
        x_hat_ = x_hat_ + alphaFor(cutoff, dt) * (x - x_hat_);
        return x_hat_;
    }
    void reset() { init_ = false; }
 
    static double alphaFor(double cutoff, double dt) {
        const double tau = 1.0 / (2.0 * kPiValue * cutoff);
        return 1.0 / (1.0 + tau / dt);
    }
 
private:
    double min_cutoff_, beta_, d_cutoff_;
    double x_hat_{0.0}, dx_hat_{0.0}, prev_{0.0};
    bool init_{false};
};
 
class OneEuroFilter3D {
public:
    OneEuroFilter3D(double min_cutoff = 1.5, double beta = 20.0, double d_cutoff = 1.0)
        : fx_(min_cutoff, beta, d_cutoff), fy_(min_cutoff, beta, d_cutoff),
          fz_(min_cutoff, beta, d_cutoff) {}
 
    Vector3 filter(const Vector3& v, double dt) {
        return {fx_.filter(v.x, dt), fy_.filter(v.y, dt), fz_.filter(v.z, dt)};
    }
 
private:
    OneEuroFilter fx_, fy_, fz_;
};
 
// ---------------------------------------------------------------------------
// Whole-hand landmark filter: outlier rejection first, then smoothing.
//
// Outlier rejection: if ANY landmark moved faster than max_speed since the
// accepted pose, the whole frame is treated as a possible tracker glitch and
// the accepted pose is held. Rejecting the whole frame (not single landmarks)
// keeps the skeleton consistent. A held-back pose is accepted once it has been
// seen max_rejects times, so a real, sudden change cannot lock the filter.
// ---------------------------------------------------------------------------
enum class FilterMode { None, Ema, OneEuro };
 
struct FilterConfig {
    FilterMode mode{FilterMode::OneEuro};
    double ema_alpha{0.5};
    double min_cutoff{1.5};   // Hz
    double beta{20.0};        // speed coefficient (metres-based)
    double d_cutoff{1.0};     // Hz
    bool reject_outliers{true};
    double max_speed{2.0};    // m/s; faster than this = tracker glitch
    int max_rejects{8};       // sightings of a new pose needed before it is accepted
};
 
class LandmarkFilter {
public:
    using Pts = std::array<Vector3, kNumLandmarks>;
 
    explicit LandmarkFilter(FilterConfig cfg = FilterConfig{}) : cfg_(cfg) { rebuild(); }
 
    // t: time in seconds. raw: the 21 world landmarks of one hand.
    Pts process(double t, const Pts& raw) {
        double dt = t - last_t_;
        if (!init_ || dt > kMaxGap) {  // first frame, or a long gap: start fresh
            rebuild();
            init_ = true;
            last_accepted_ = raw;
            candidate_ = raw;
            cand_count_ = 0;
            last_rejected_ = false;
            last_t_ = t;
            return feed(raw, 1.0 / 30.0);
        }
        if (dt <= 0.0) dt = 1.0 / 30.0;
        last_t_ = t;
 
        // Which pose do we believe? Frames close to the accepted pose update it.
        // A frame far from it (faster than max_speed) is held back as a
        // "candidate" new pose. The candidate wins only after it has been seen
        // max_rejects times (net of frames that agree with the accepted pose),
        // so short glitches are ignored, while a real, lasting change - or a
        // wrong first frame - is corrected within a few frames.
        const double limit = std::max(cfg_.max_speed * dt, 0.01);
        last_rejected_ = false;
        if (!cfg_.reject_outliers || !farFrom(raw, last_accepted_, limit)) {
            last_accepted_ = raw;
            if (cand_count_ > 0) --cand_count_;
        } else {
            if (cand_count_ > 0 && !farFrom(raw, candidate_, limit)) {
                ++cand_count_;
            } else {
                cand_count_ = 1;
            }
            candidate_ = raw;
            if (cand_count_ >= cfg_.max_rejects) {
                last_accepted_ = candidate_;
                cand_count_ = 0;
            } else {
                last_rejected_ = true;
                ++rejected_frames_;
            }
        }
        return feed(last_accepted_, dt);
    }
 
    bool lastRejected() const { return last_rejected_; }
    size_t rejectedFrames() const { return rejected_frames_; }
    const FilterConfig& config() const { return cfg_; }
 
private:
    static constexpr double kMaxGap = 0.5;  // seconds
 
    // True if ANY landmark of a is farther than `limit` metres from b.
    static bool farFrom(const Pts& a, const Pts& b, double limit) {
        for (int i = 0; i < kNumLandmarks; ++i)
            if (distance(a[i], b[i]) > limit) return true;
        return false;
    }
 
    void rebuild() {
        for (int i = 0; i < kNumLandmarks; ++i) {
            ema_[i] = EmaFilter(cfg_.ema_alpha);
            oe_[i] = OneEuroFilter3D(cfg_.min_cutoff, cfg_.beta, cfg_.d_cutoff);
        }
    }
 
    Pts feed(const Pts& in, double dt) {
        Pts out = in;
        for (int i = 0; i < kNumLandmarks; ++i) {
            switch (cfg_.mode) {
                case FilterMode::None:    out[i] = in[i]; break;
                case FilterMode::Ema:     out[i] = ema_[i].filter(in[i]); break;
                case FilterMode::OneEuro: out[i] = oe_[i].filter(in[i], dt); break;
            }
        }
        return out;
    }
 
    FilterConfig cfg_;
    std::array<EmaFilter, kNumLandmarks> ema_;
    std::array<OneEuroFilter3D, kNumLandmarks> oe_;
    Pts last_accepted_{};
    Pts candidate_{};
    int cand_count_{0};
    double last_t_{0.0};
    bool init_{false};
    bool last_rejected_{false};
    size_t rejected_frames_{0};
};
 
}  // namespace handtrack
 