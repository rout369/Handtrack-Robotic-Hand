#pragma once
#include <algorithm>
#include <cmath>
 
namespace handtrack {
 
constexpr double kEpsilon = 1e-9;
 
struct Vector3 {
    double x{0.0}, y{0.0}, z{0.0};
 
    Vector3() = default;
    Vector3(double x_, double y_, double z_) : x(x_), y(y_), z(z_) {}
 
    Vector3 operator+(const Vector3& o) const { return {x + o.x, y + o.y, z + o.z}; }
    Vector3 operator-(const Vector3& o) const { return {x - o.x, y - o.y, z - o.z}; }
    Vector3 operator*(double s) const { return {x * s, y * s, z * s}; }
 
    double dot(const Vector3& o) const { return x * o.x + y * o.y + z * o.z; }
 
    Vector3 cross(const Vector3& o) const {
        return {y * o.z - z * o.y, z * o.x - x * o.z, x * o.y - y * o.x};
    }
 
    double magnitude() const { return std::sqrt(dot(*this)); }
 
    // Returns the zero vector if the length is ~0 (no divide-by-zero).
    Vector3 normalized() const {
        const double m = magnitude();
        if (m < kEpsilon) return {0.0, 0.0, 0.0};
        return {x / m, y / m, z / m};
    }
};
 
inline double distance(const Vector3& a, const Vector3& b) {
    return (b - a).magnitude();
}
 
// Angle between two vectors in radians, range [0, pi].
// Returns 0 if either vector has ~zero length.
inline double angleBetween(const Vector3& a, const Vector3& b) {
    const double ma = a.magnitude();
    const double mb = b.magnitude();
    if (ma < kEpsilon || mb < kEpsilon) return 0.0;
    // Clamp: rounding can push the ratio slightly outside [-1, 1], and acos would give NaN.
    const double c = std::clamp(a.dot(b) / (ma * mb), -1.0, 1.0);
    return std::acos(c);
}
 
}  // namespace handtrack
 