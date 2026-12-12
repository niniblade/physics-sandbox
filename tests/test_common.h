#ifndef TEST_COMMON_H
#define TEST_COMMON_H

#include <cmath>
#include <cstdio>

namespace testutil {
inline int checks = 0;
inline int failures = 0;

inline bool near(float a, float b, float eps = 1e-4f) {
    return std::fabs(a - b) <= eps;
}

inline int report(const char* name) {
    std::printf("[%s] %d checks, %d failures\n", name, checks, failures);
    return failures == 0 ? 0 : 1;
}
} // namespace testutil

#define CHECK(cond)                                                            \
    do {                                                                       \
        ++testutil::checks;                                                     \
        if (!(cond)) {                                                         \
            ++testutil::failures;                                              \
            std::fprintf(stderr, "FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond); \
        }                                                                      \
    } while (0)

#define CHECK_NEAR(a, b, eps) CHECK(testutil::near((a), (b), (eps)))

#endif
