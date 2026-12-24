#include <cmath>
#include <cstdio>
 
#include "vector3.hpp"
 
using namespace handtrack;
 
static int g_failed = 0;
 
#define CHECK_NEAR(actual, expected, tol)                                          \
    do {                                                                           \
        double a_ = (actual), e_ = (expected);                                     \
        if (std::fabs(a_ - e_) > (tol) || std::isnan(a_)) {                        \
            std::printf("FAIL line %d: %s = %.9f, expected %.9f\n", __LINE__,      \
                        #actual, a_, e_);                                          \
            ++g_failed;                                                            \
        }                                                                          \
    } while (0)
 
int main() {
    const double kPi = std::acos(-1.0);
 
    // Distance: 3-4-5 triangle (worked by hand)
    CHECK_NEAR(distance({0, 0, 0}, {3, 4, 0}), 5.0, 1e-12);
 
    // Magnitude: (1,2,2) -> sqrt(9) = 3
    CHECK_NEAR(Vector3(1, 2, 2).magnitude(), 3.0, 1e-12);
 
    // Dot product: (1,2,3).(4,-5,6) = 4 - 10 + 18 = 12
    CHECK_NEAR(Vector3(1, 2, 3).dot({4, -5, 6}), 12.0, 1e-12);
 
    // Cross product: x cross y = z
    Vector3 c = Vector3(1, 0, 0).cross({0, 1, 0});
    CHECK_NEAR(c.z, 1.0, 1e-12);
 
    // Normalized has length 1
    CHECK_NEAR(Vector3(10, 0, 0).normalized().magnitude(), 1.0, 1e-12);
 
    // Zero vector: normalized stays zero, angle returns 0 (no NaN)
    CHECK_NEAR(Vector3(0, 0, 0).normalized().magnitude(), 0.0, 1e-12);
    CHECK_NEAR(angleBetween({0, 0, 0}, {1, 0, 0}), 0.0, 1e-12);
 
    // Angles: perpendicular, parallel, opposite, 45 degrees
    CHECK_NEAR(angleBetween({1, 0, 0}, {0, 1, 0}), kPi / 2, 1e-12);
    CHECK_NEAR(angleBetween({1, 0, 0}, {5, 0, 0}), 0.0, 1e-12);
    CHECK_NEAR(angleBetween({1, 0, 0}, {-2, 0, 0}), kPi, 1e-12);
    CHECK_NEAR(angleBetween({1, 0, 0}, {1, 1, 0}), kPi / 4, 1e-12);
 
    // Rounding safety: nearly parallel vectors must not give NaN
    CHECK_NEAR(angleBetween({0.1, 0.2, 0.3}, {0.1, 0.2, 0.3}), 0.0, 1e-7);
 
    if (g_failed == 0) {
        std::printf("All Vector3 tests passed.\n");
        return 0;
    }
    std::printf("%d test(s) failed.\n", g_failed);
    return 1;
}
 