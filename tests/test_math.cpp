#include "test_common.h"
#include "math/Vec3.h"
#include "math/Quat.h"

#include <cmath>

namespace {
constexpr float PI = 3.14159265f;
}

int main() {
    const Vec3 a(1.0f, 2.0f, 3.0f);
    const Vec3 b(4.0f, 5.0f, 6.0f);

    CHECK_NEAR(a.dot(b), 32.0f, 1e-5f);
    CHECK_NEAR(a.lengthSquared(), 14.0f, 1e-5f);
    CHECK_NEAR(a.length(), std::sqrt(14.0f), 1e-5f);

    const Vec3 cross = Vec3(1, 0, 0).cross(Vec3(0, 1, 0));
    CHECK_NEAR(cross.x, 0.0f, 1e-5f);
    CHECK_NEAR(cross.y, 0.0f, 1e-5f);
    CHECK_NEAR(cross.z, 1.0f, 1e-5f);

    const Vec3 n = Vec3(3, 4, 0).normalized();
    CHECK_NEAR(n.x, 0.6f, 1e-5f);
    CHECK_NEAR(n.y, 0.8f, 1e-5f);

    const Vec3 scaled = 2.0f * a;
    CHECK_NEAR(scaled.x, 2.0f, 1e-5f);
    CHECK_NEAR(scaled.y, 4.0f, 1e-5f);
    CHECK_NEAR(scaled.z, 6.0f, 1e-5f);

    const Quat identity;
    const Vec3 unchanged = identity.rotate(Vec3(1, 2, 3));
    CHECK_NEAR(unchanged.x, 1.0f, 1e-5f);
    CHECK_NEAR(unchanged.y, 2.0f, 1e-5f);
    CHECK_NEAR(unchanged.z, 3.0f, 1e-5f);

    const Quat qy = Quat::fromAxisAngle(Vec3(0, 1, 0), PI / 2.0f);
    const Vec3 rotatedX = qy.rotate(Vec3(1, 0, 0));
    CHECK_NEAR(rotatedX.x, 0.0f, 1e-4f);
    CHECK_NEAR(rotatedX.z, -1.0f, 1e-4f);

    // Applying q1 then q2 is the same as applying (q2 * q1).
    const Quat qz = Quat::fromAxisAngle(Vec3(0, 0, 1), PI / 2.0f);
    const Vec3 v(1, 0, 0);
    const Vec3 composed = (qz * qy).rotate(v);
    const Vec3 sequential = qz.rotate(qy.rotate(v));
    CHECK_NEAR(composed.x, sequential.x, 1e-4f);
    CHECK_NEAR(composed.y, sequential.y, 1e-4f);
    CHECK_NEAR(composed.z, sequential.z, 1e-4f);

    float matrix[16];
    qy.toMatrix(matrix);
    CHECK_NEAR(matrix[0], 0.0f, 1e-4f);
    CHECK_NEAR(matrix[2], -1.0f, 1e-4f);
    CHECK_NEAR(matrix[15], 1.0f, 1e-6f);

    return testutil::report("math");
}
