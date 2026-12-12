#include "test_common.h"
#include "physics/SpatialHashGrid.h"

namespace {
constexpr float PI = 3.14159265f;
}

int main() {
    RigidBody a;
    a.shapeType = ShapeType::SPHERE;
    a.radius = 0.5f;
    a.setMass(1.0f);

    RigidBody b = a;
    b.position = Vec3(0.6f, 0, 0); // overlapping AABB
    RigidBody c = a;
    c.position = Vec3(10.0f, 0, 0); // isolated
    const std::vector<RigidBody> bodies{a, b, c};

    SpatialHashGrid grid(2.0f);
    grid.build(bodies);
    std::vector<std::pair<int, int>> pairs;
    grid.computeCandidatePairs(pairs);

    CHECK(pairs.size() == 1);
    if (!pairs.empty()) {
        CHECK(pairs[0].first == 0);
        CHECK(pairs[0].second == 1);
    }

    // A rotated box must use its transformed corners for the world AABB.
    RigidBody rotated;
    rotated.shapeType = ShapeType::BOX;
    rotated.halfExtents = Vec3(1.0f, 0.2f, 0.2f);
    rotated.orientation = Quat::fromAxisAngle(Vec3(0, 0, 1), PI / 4.0f);
    const AABB box = ComputeWorldAABB(rotated);
    CHECK_NEAR(box.max.x, 0.848528f, 1e-4f); // sqrt(2)/2 * (1 + 0.2)
    CHECK_NEAR(box.min.x, -0.848528f, 1e-4f);
    CHECK_NEAR(box.max.z, 0.2f, 1e-5f);

    return testutil::report("spatial_hash");
}
