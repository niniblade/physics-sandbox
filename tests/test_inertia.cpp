#include "test_common.h"
#include "physics/RigidBody.h"

int main() {
    RigidBody sphere;
    sphere.shapeType = ShapeType::SPHERE;
    sphere.radius = 0.5f;
    sphere.setMass(2.5f);
    CHECK_NEAR(sphere.localInertia.x, 0.25f, 1e-5f); // (2/5)*2.5*0.5^2
    CHECK_NEAR(sphere.inverseLocalInertia.x, 4.0f, 1e-4f);

    RigidBody box;
    box.shapeType = ShapeType::BOX;
    box.halfExtents = Vec3(1.0f, 2.0f, 3.0f);
    box.setMass(6.0f);
    CHECK_NEAR(box.localInertia.x, 26.0f, 1e-4f); // (1/12)*6*(4^2+6^2)
    CHECK_NEAR(box.localInertia.y, 20.0f, 1e-4f); // (1/12)*6*(2^2+6^2)
    CHECK_NEAR(box.localInertia.z, 10.0f, 1e-4f); // (1/12)*6*(2^2+4^2)
    CHECK_NEAR(box.inverseLocalInertia.x, 1.0f / 26.0f, 1e-6f);

    RigidBody staticBody;
    staticBody.shapeType = ShapeType::BOX;
    staticBody.setMass(0.0f);
    CHECK_NEAR(staticBody.inverseMass, 0.0f, 1e-6f);
    CHECK_NEAR(staticBody.inverseLocalInertia.x, 0.0f, 1e-6f);

    RigidBody forced;
    forced.shapeType = ShapeType::BOX;
    forced.setMass(2.0f);
    forced.applyForce(Vec3(4, 0, 0));
    CHECK_NEAR(forced.acceleration.x, 2.0f, 1e-5f);
    forced.integrate(0.5f);
    CHECK_NEAR(forced.velocity.x, 1.0f, 1e-5f);
    CHECK_NEAR(forced.position.x, 0.5f, 1e-5f);
    CHECK_NEAR(forced.acceleration.x, 0.0f, 1e-6f); // cleared by integrate()

    RigidBody torqued;
    torqued.shapeType = ShapeType::SPHERE;
    torqued.radius = 0.5f;
    torqued.setMass(1.0f);
    torqued.applyTorque(Vec3(0, 0.1f, 0));
    CHECK_NEAR(torqued.angularAcceleration.y, 1.0f, 1e-4f); // I = 0.1

    return testutil::report("inertia");
}
