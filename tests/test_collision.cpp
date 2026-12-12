#include "test_common.h"
#include "physics/Collision.h"

#include <cmath>

namespace {
constexpr float PI = 3.14159265f;
}

int main() {
    // Sphere-sphere: unit radii, centers 1.5 apart.
    RigidBody sa;
    sa.shapeType = ShapeType::SPHERE;
    sa.radius = 1.0f;
    RigidBody sb = sa;
    sb.position = Vec3(1.5f, 0, 0);

    ContactManifold ss = SphereSphereContacts(sa, sb);
    CHECK(ss.points.size() == 1);
    if (!ss.points.empty()) {
        CHECK_NEAR(ss.points[0].penetration, 0.5f, 1e-5f);
        CHECK_NEAR(ss.points[0].point.x, 0.75f, 1e-5f);
    }
    CHECK_NEAR(ss.normal.x, 1.0f, 1e-5f);

    sb.position = Vec3(3.0f, 0, 0);
    CHECK(SphereSphereContacts(sa, sb).points.empty());
    sb.position = Vec3(0.0f, 0, 0); // coincident centers are rejected
    CHECK(SphereSphereContacts(sa, sb).points.empty());

    // Sphere-box: sphere center at (1.2, 0, 0), box half extent 1.
    RigidBody sphere;
    sphere.shapeType = ShapeType::SPHERE;
    sphere.radius = 0.5f;
    sphere.position = Vec3(1.2f, 0, 0);
    RigidBody box;
    box.shapeType = ShapeType::BOX;
    box.halfExtents = Vec3(1, 1, 1);

    ContactManifold sbManifold = SphereBoxContacts(sphere, box);
    CHECK(sbManifold.points.size() == 1);
    if (!sbManifold.points.empty()) {
        CHECK_NEAR(sbManifold.points[0].penetration, 0.3f, 1e-5f);
        CHECK_NEAR(sbManifold.points[0].point.x, 1.0f, 1e-5f);
    }
    CHECK_NEAR(sbManifold.normal.x, -1.0f, 1e-5f); // sphere -> box

    sphere.position = Vec3(3.0f, 0, 0);
    CHECK(SphereBoxContacts(sphere, box).points.empty());

    float penetration = 0.0f;
    CHECK(PointInsideOBB(Vec3(0.9f, 0, 0), box, penetration));
    CHECK_NEAR(penetration, 0.1f, 1e-5f);
    CHECK(!PointInsideOBB(Vec3(1.1f, 0, 0), box, penetration));

    // Separated boxes.
    RigidBody boxA;
    boxA.shapeType = ShapeType::BOX;
    boxA.halfExtents = Vec3(1, 1, 1);
    RigidBody boxB = boxA;
    boxB.position = Vec3(5, 0, 0);
    CHECK(BoxBoxContacts(boxA, boxB).points.empty());

    // Face-face overlap: eight penetrating vertices, normal along +X.
    boxB.position = Vec3(1.5f, 0, 0);
    ContactManifold face = BoxBoxContacts(boxA, boxB);
    CHECK(face.points.size() >= 4);
    CHECK_NEAR(face.normal.x, 1.0f, 1e-4f);
    CHECK_NEAR(face.normal.y, 0.0f, 1e-4f);

    // Crossed thin bars: SAT overlap with no vertex inside the other box,
    // so the single support-point fallback must produce one contact.
    RigidBody barX;
    barX.shapeType = ShapeType::BOX;
    barX.halfExtents = Vec3(2.0f, 0.2f, 0.2f);
    RigidBody barY;
    barY.shapeType = ShapeType::BOX;
    barY.halfExtents = Vec3(0.2f, 2.0f, 0.2f);
    barY.orientation = Quat::fromAxisAngle(Vec3(0, 0, 1), PI / 4.0f);
    ContactManifold edge = BoxBoxContacts(barX, barY);
    CHECK(edge.points.size() == 1);

    // Clipping-based face manifold: four coplanar contact points.
    RigidBody floorBox;
    floorBox.shapeType = ShapeType::BOX;
    floorBox.halfExtents = Vec3(1, 1, 1);
    RigidBody upperBox = floorBox;
    upperBox.position = Vec3(0, 1.9f, 0); // 0.1 penetration
    ContactManifold stacked = BoxBoxContacts(floorBox, upperBox);
    CHECK(stacked.points.size() >= 4);
    CHECK_NEAR(stacked.normal.y, 1.0f, 1e-4f);
    for (const auto& contact : stacked.points)
        CHECK_NEAR(contact.penetration, 0.1f, 1e-3f);

    // Exact ray-OBB picking vs. the old bounding-sphere approximation.
    RayQuery ray{Vec3(5, 0, 0), Vec3(-1, 0, 0)};
    float t = 0.0f;
    Vec3 hitPoint;
    CHECK(RaycastOBB(ray, floorBox, t, hitPoint));
    CHECK_NEAR(t, 4.0f, 1e-4f);
    CHECK_NEAR(hitPoint.x, 1.0f, 1e-4f);

    RayQuery cornerRay{Vec3(5, 1.2f, 1.2f), Vec3(-1, 0, 0)};
    CHECK(!RaycastOBB(cornerRay, floorBox, t, hitPoint)); // inside bounding sphere, outside OBB
    RayQuery away{Vec3(5, 0, 0), Vec3(1, 0, 0)};
    CHECK(!RaycastOBB(away, floorBox, t, hitPoint));

    RigidBody target;
    target.shapeType = ShapeType::SPHERE;
    target.radius = 1.0f;
    CHECK(RaycastSphere(ray, target, t, hitPoint));
    CHECK_NEAR(t, 4.0f, 1e-4f);

    return testutil::report("collision");
}
