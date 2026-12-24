#pragma once
#include <algorithm>
#include <cstddef>
#include <vector>
 
namespace handtrack {
 
// Collects numbers and reports mean / percentiles (for benchmarks).
class Series {
public:
    void add(double x) { v_.push_back(x); }
    size_t count() const { return v_.size(); }
    double mean() const {
        if (v_.empty()) return 0.0;
        double s = 0;
        for (double x : v_) s += x;
        return s / v_.size();
    }
    double max() const { return v_.empty() ? 0.0 : *std::max_element(v_.begin(), v_.end()); }
    double pct(double p) const {  // p in [0,1], linear interpolation
        if (v_.empty()) return 0.0;
        std::vector<double> s = v_;
        std::sort(s.begin(), s.end());
        const double pos = p * (s.size() - 1);
        const size_t lo = static_cast<size_t>(pos);
        const size_t hi = std::min(lo + 1, s.size() - 1);
        return s[lo] + (s[hi] - s[lo]) * (pos - lo);
    }
 
private:
    std::vector<double> v_;
};
 
}  // namespace handtrack
 