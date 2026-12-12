#include "test_common.h"
#include "physics/Collision.h"

int main() {
    // A sphere dropped onto the floor with restitution should bounce back.
    RigidBody ball;
    ball.shapeType = ShapeType::SPHERE;
    ball.radius = 0.5f;
    ball.restitution = 0.8f;
    ball.setMass(1.0f);
    ball.position = Vec3(0, 0.4f, 0); // 0.1 penetration
    ball.velocity = Vec3(0, -5.0f, 0);

    std::vector<ContactPoint> contacts = SphereFloorContacts(ball, 0.0f);
    CHECK(contacts.size() == 1);
    ResolveFloorContacts(ball, contacts, 0.5f, 0.3f);
    CHECK_NEAR(ball.velocity.y, 4.0f, 0.2f); // -5 -> +4 with e = 0.8
    CHECK(ball.position.y > 0.4f);          // Baumgarte lift applied

    // Floor friction removes tangential motion without reversing it.
    RigidBody sliding;
    sliding.shapeType = ShapeType::SPHERE;
    sliding.radius = 0.5f;
    sliding.restitution = 0.0f;
    sliding.setMass(1.0f);
    sliding.position = Vec3(0, 0.4f, 0);
    sliding.velocity = Vec3(2.0f, -5.0f, 0);
    std::vector<ContactPoint> slidingContacts = SphereFloorContacts(sliding, 0.0f);
    ResolveFloorContacts(sliding, slidingContacts, 0.5f, 0.3f);
    CHECK(sliding.velocity.x < 2.0f);
    CHECK(sliding.velocity.x > -0.5f);
    CHECK(sliding.velocity.y > -0.2f);

    // Equal masses, restitution 0.5: 4 units/s transfers to (1, 3).
    RigidBody a;
    a.shapeType = ShapeType::SPHERE;
    a.radius = 0.5f;
    a.restitution = 0.5f;
    a.setMass(1.0f);
    a.position = Vec3(0, 1, 0);
    a.velocity = Vec3(0, 0, 4.0f);

    RigidBody b = a;
    b.position = Vec3(0, 1, 0.9f);
    b.velocity = Vec3(0, 0, 0);

    ContactManifold manifold = SphereSphereContacts(a, b);
    CHECK(manifold.points.size() == 1);
    std::vector<ContactManifold> manifolds{manifold};
    ResolveInterBodyContacts(manifolds, 0.5f, 0.3f);
    CHECK_NEAR(a.velocity.z, 1.0f, 0.2f);
    CHECK_NEAR(b.velocity.z, 3.0f, 0.2f);
    CHECK_NEAR(a.velocity.z + b.velocity.z, 4.0f, 0.2f); // momentum preserved

    return testutil::report("solver");
}
