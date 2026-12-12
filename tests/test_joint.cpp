#include "test_common.h"
#include "physics/Joint.h"

#include <vector>

int main() {
    std::vector<RigidBody> bodies(2);
    for (auto& body : bodies) {
        body.shapeType = ShapeType::BOX;
        body.setMass(1.0f);
    }
    bodies[0].position = Vec3(0, 5, 0);
    bodies[1].position = Vec3(5, 5, 0);

    JointSystem joints;
    joints.add(0, 1, 2.0f);
    CHECK(joints.size() == 1);

    const float dt = 1.0f / 120.0f;
    for (int i = 0; i < 240; ++i) {
        joints.solve(bodies, dt);
        for (auto& body : bodies) body.integrate(dt);
    }

    const float distance = (bodies[1].position - bodies[0].position).length();
    CHECK_NEAR(distance, 2.0f, 0.15f);
    CHECK_NEAR(bodies[0].position.x + bodies[1].position.x, 5.0f, 0.2f);

    joints.clear();
    CHECK(joints.size() == 0);
    return testutil::report("joint");
}
