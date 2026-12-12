#ifndef COLLISION_H
#define COLLISION_H

#include "RigidBody.h"
#include "../math/Vec3.h"
#include "../math/Quat.h"
#include <vector>
#include <cmath>
#include <algorithm>
#include <cfloat>

// --- Contact data ---
struct ContactPoint {
    Vec3 point;
    float penetration;
    float normalImpulseAccum = 0.0f;
    float tangentImpulseAccum = 0.0f;
    float restitutionBias = 0.0f;
};

struct ContactManifold {
    RigidBody* bodyA;
    RigidBody* bodyB;
    Vec3 normal;                // from A to B
    std::vector<ContactPoint> points;
};

// --- Math utilities ---
inline Vec3 WorldInverseInertiaTimes(const RigidBody& body, const Vec3& v) {
    Vec3 local = body.orientation.conjugate().rotate(v);
    Vec3 scaled(local.x * body.inverseLocalInertia.x,
                local.y * body.inverseLocalInertia.y,
                local.z * body.inverseLocalInertia.z);
    return body.orientation.rotate(scaled);
}

// Returns the INVERSE effective mass (i.e. 1/m_eff) for a body at contact.
// This is the raw denominator term that the solver sums across bodies.
inline float ComputeInverseEffectiveMass(const RigidBody& body, const Vec3& r, const Vec3& dir) {
    Vec3 rCrossDir = r.cross(dir);
    Vec3 iInvRCrossDir = WorldInverseInertiaTimes(body, rCrossDir);
    float angularTerm = iInvRCrossDir.cross(r).dot(dir);
    return body.inverseMass + angularTerm;
}

// =====================================================================
// Floor collision detection
// =====================================================================

inline std::vector<ContactPoint> BoxFloorContacts(const RigidBody& body, float floorY) {
    std::vector<ContactPoint> contacts;
    Vec3 corners[8] = {
        Vec3(-body.halfExtents.x, -body.halfExtents.y, -body.halfExtents.z),
        Vec3( body.halfExtents.x, -body.halfExtents.y, -body.halfExtents.z),
        Vec3( body.halfExtents.x,  body.halfExtents.y, -body.halfExtents.z),
        Vec3(-body.halfExtents.x,  body.halfExtents.y, -body.halfExtents.z),
        Vec3(-body.halfExtents.x, -body.halfExtents.y,  body.halfExtents.z),
        Vec3( body.halfExtents.x, -body.halfExtents.y,  body.halfExtents.z),
        Vec3( body.halfExtents.x,  body.halfExtents.y,  body.halfExtents.z),
        Vec3(-body.halfExtents.x,  body.halfExtents.y,  body.halfExtents.z)
    };
    for (int i = 0; i < 8; i++) corners[i] = body.position + body.orientation.rotate(corners[i]);
    for (int i = 0; i < 8; i++) {
        if (corners[i].y < floorY) {
            ContactPoint c;
            c.point = Vec3(corners[i].x, floorY, corners[i].z);
            c.penetration = floorY - corners[i].y;
            contacts.push_back(c);
        }
    }
    return contacts;
}

inline std::vector<ContactPoint> SphereFloorContacts(const RigidBody& body, float floorY) {
    std::vector<ContactPoint> contacts;
    float lowestY = body.position.y - body.radius;
    if (lowestY < floorY) {
        ContactPoint c;
        c.point = body.position - Vec3(0, body.radius, 0);
        c.penetration = floorY - lowestY;
        contacts.push_back(c);
    }
    return contacts;
}

// =====================================================================
// Inter-body collision detection
// =====================================================================

inline ContactManifold SphereSphereContacts(RigidBody& a, RigidBody& b) {
    ContactManifold m;
    m.bodyA = &a; m.bodyB = &b;
    Vec3 delta = b.position - a.position;
    float distSq = delta.lengthSquared();
    float radiusSum = a.radius + b.radius;
    if (distSq >= radiusSum * radiusSum || distSq < 0.0001f) return m;
    float dist = std::sqrt(distSq);
    m.normal = delta / dist;
    ContactPoint cp;
    cp.point = a.position + m.normal * (a.radius - 0.5f * (radiusSum - dist));
    cp.penetration = radiusSum - dist;
    m.points.push_back(cp);
    return m;
}

// Normal correctly points from bodyA (sphere) toward bodyB (box).
inline ContactManifold SphereBoxContacts(RigidBody& sphere, RigidBody& box) {
    ContactManifold m;
    m.bodyA = &sphere; m.bodyB = &box;

    // Transform sphere center into box's local space
    Vec3 localCenter = box.orientation.conjugate().rotate(sphere.position - box.position);
    Vec3 half = box.halfExtents;

    // Clamp to find closest point on box surface
    Vec3 closestLocal(
        std::clamp(localCenter.x, -half.x, half.x),
        std::clamp(localCenter.y, -half.y, half.y),
        std::clamp(localCenter.z, -half.z, half.z)
    );

    Vec3 closestWorld = box.position + box.orientation.rotate(closestLocal);
    Vec3 delta = sphere.position - closestWorld;
    float distSq = delta.lengthSquared();
    float r = sphere.radius;

    if (distSq >= r * r || distSq < 0.0001f) return m;

    float dist = std::sqrt(distSq);

    // Normal points from sphere (bodyA) toward box (bodyB)
    m.normal = delta / (-dist);

    ContactPoint cp;
    cp.point = closestWorld;
    cp.penetration = r - dist;
    m.points.push_back(cp);
    return m;
}

// =====================================================================
// Helpers for box-box: test if a world-space point is inside an OBB
// =====================================================================

// Returns true if the point is inside the box. Also outputs the penetration
// depth along the shallowest face axis (how far the point is from the nearest face).
inline bool PointInsideOBB(const Vec3& point, const RigidBody& box, float& penetration) {
    Vec3 local = box.orientation.conjugate().rotate(point - box.position);
    float dx = box.halfExtents.x - std::abs(local.x);
    float dy = box.halfExtents.y - std::abs(local.y);
    float dz = box.halfExtents.z - std::abs(local.z);
    if (dx < 0.0f || dy < 0.0f || dz < 0.0f) return false;
    penetration = std::min({dx, dy, dz});
    return true;
}

// =====================================================================
// Proper SAT for oriented box-box collision.
//
// Two fixes over the previous version:
//   1) Edge-edge projections are now divided by ||L|| so penetration depths
//      are comparable across face and edge axes.
//   2) Contact points are generated from all penetrating vertices of both
//      boxes, giving multiple contacts for face-face (needed for stable
//      stacking). Falls back to deepest-support-vertex for edge-edge.
// =====================================================================

inline ContactManifold BoxBoxContacts(RigidBody& a, RigidBody& b) {
    ContactManifold m;
    m.bodyA = &a; m.bodyB = &b;

    // Get the 3 local axes for each box, rotated into world space
    Vec3 axesA[3], axesB[3];
    axesA[0] = a.orientation.rotate(Vec3(1, 0, 0));
    axesA[1] = a.orientation.rotate(Vec3(0, 1, 0));
    axesA[2] = a.orientation.rotate(Vec3(0, 0, 1));
    axesB[0] = b.orientation.rotate(Vec3(1, 0, 0));
    axesB[1] = b.orientation.rotate(Vec3(0, 1, 0));
    axesB[2] = b.orientation.rotate(Vec3(0, 0, 1));

    float halfA[3] = { a.halfExtents.x, a.halfExtents.y, a.halfExtents.z };
    float halfB[3] = { b.halfExtents.x, b.halfExtents.y, b.halfExtents.z };

    Vec3 d = b.position - a.position; // center distance vector

    // Precompute the absolute dot products between axes (with epsilon for parallel edges)
    float R[3][3], AbsR[3][3];
    const float SAT_EPSILON = 1e-6f;
    for (int i = 0; i < 3; i++) {
        for (int j = 0; j < 3; j++) {
            R[i][j] = axesA[i].dot(axesB[j]);
            AbsR[i][j] = std::abs(R[i][j]) + SAT_EPSILON;
        }
    }

    float minPenetration = FLT_MAX;
    Vec3 bestAxis;
    int bestAxisIndex = -1;

    // Helper: test one separating axis (must be unit-length, and rA/rB must
    // be the projections onto that unit-length axis).
    auto testAxis = [&](const Vec3& axis, float rA, float rB, int axisIndex) -> bool {
        float dist = std::abs(d.dot(axis));
        float penetration = rA + rB - dist;
        if (penetration < 0.0f) return false; // separating axis found
        if (penetration < minPenetration) {
            minPenetration = penetration;
            bestAxis = axis;
            bestAxisIndex = axisIndex;
        }
        return true;
    };

    // --- Test 3 face axes of box A (already unit-length) ---
    for (int i = 0; i < 3; i++) {
        float rA = halfA[i];
        float rB = halfB[0] * AbsR[i][0] + halfB[1] * AbsR[i][1] + halfB[2] * AbsR[i][2];
        if (!testAxis(axesA[i], rA, rB, i)) return m;
    }

    // --- Test 3 face axes of box B (already unit-length) ---
    for (int j = 0; j < 3; j++) {
        float rA = halfA[0] * AbsR[0][j] + halfA[1] * AbsR[1][j] + halfA[2] * AbsR[2][j];
        float rB = halfB[j];
        if (!testAxis(axesB[j], rA, rB, 3 + j)) return m;
    }

    // --- Test 9 edge-edge cross product axes ---
    // The standard SAT formulas for rA/rB give projections onto the
    // UNNORMALIZED cross product L = axesA[i] x axesB[j].  Since we
    // normalize L for the distance test, we must also divide rA and rB
    // by ||L|| so everything is in the same units.
    for (int i = 0; i < 3; i++) {
        for (int j = 0; j < 3; j++) {
            Vec3 axis = axesA[i].cross(axesB[j]);
            float axisLenSq = axis.lengthSquared();
            if (axisLenSq < 1e-6f) continue; // parallel edges, skip
            float invLen = 1.0f / std::sqrt(axisLenSq);
            axis = axis * invLen; // normalize the axis

            int i1 = (i + 1) % 3, i2 = (i + 2) % 3;
            int j1 = (j + 1) % 3, j2 = (j + 2) % 3;
            // Compute projections for unnormalized L, then scale down
            float rA = (halfA[i1] * AbsR[i2][j] + halfA[i2] * AbsR[i1][j]) * invLen;
            float rB = (halfB[j1] * AbsR[i][j2] + halfB[j2] * AbsR[i][j1]) * invLen;
            if (!testAxis(axis, rA, rB, 6 + i * 3 + j)) return m;
        }
    }

    // ------------------------------------------------------------------
    // No separating axis found — boxes are colliding.
    // ------------------------------------------------------------------

    // Ensure the normal points from A to B
    if (bestAxis.dot(d) < 0.0f) {
        bestAxis = -bestAxis;
    }
    m.normal = bestAxis;

    // ------------------------------------------------------------------
    // Generate contact points: test every vertex of each box to see if
    // it is inside the other box.  This naturally produces multiple
    // contacts for face-face cases (needed for stable stacking).
    // ------------------------------------------------------------------

    Vec3 cornersA[8] = {
        Vec3(-halfA[0], -halfA[1], -halfA[2]),
        Vec3( halfA[0], -halfA[1], -halfA[2]),
        Vec3( halfA[0],  halfA[1], -halfA[2]),
        Vec3(-halfA[0],  halfA[1], -halfA[2]),
        Vec3(-halfA[0], -halfA[1],  halfA[2]),
        Vec3( halfA[0], -halfA[1],  halfA[2]),
        Vec3( halfA[0],  halfA[1],  halfA[2]),
        Vec3(-halfA[0],  halfA[1],  halfA[2])
    };
    Vec3 cornersB[8] = {
        Vec3(-halfB[0], -halfB[1], -halfB[2]),
        Vec3( halfB[0], -halfB[1], -halfB[2]),
        Vec3( halfB[0],  halfB[1], -halfB[2]),
        Vec3(-halfB[0],  halfB[1], -halfB[2]),
        Vec3(-halfB[0], -halfB[1],  halfB[2]),
        Vec3( halfB[0], -halfB[1],  halfB[2]),
        Vec3( halfB[0],  halfB[1],  halfB[2]),
        Vec3(-halfB[0],  halfB[1],  halfB[2])
    };

    // Transform corners to world space
    for (int i = 0; i < 8; i++) {
        cornersA[i] = a.position + a.orientation.rotate(cornersA[i]);
        cornersB[i] = b.position + b.orientation.rotate(cornersB[i]);
    }

    // Test vertices of A inside B
    for (int i = 0; i < 8; i++) {
        float pen;
        if (PointInsideOBB(cornersA[i], b, pen)) {
            ContactPoint cp;
            cp.point = cornersA[i];
            cp.penetration = pen;
            m.points.push_back(cp);
        }
    }

    // Test vertices of B inside A
    for (int i = 0; i < 8; i++) {
        float pen;
        if (PointInsideOBB(cornersB[i], a, pen)) {
            ContactPoint cp;
            cp.point = cornersB[i];
            cp.penetration = pen;
            m.points.push_back(cp);
        }
    }

    // Fallback for edge-edge: no vertices penetrate each other, but SAT
    // says they overlap.  Use the support-point approach.
    if (m.points.empty()) {
        // Deepest vertex of A along +normal
        float maxProjA = -FLT_MAX;
        Vec3 bestCornerA;
        for (int i = 0; i < 8; i++) {
            float proj = cornersA[i].dot(m.normal);
            if (proj > maxProjA) { maxProjA = proj; bestCornerA = cornersA[i]; }
        }
        // Deepest vertex of B along -normal
        float minProjB = FLT_MAX;
        Vec3 bestCornerB;
        for (int i = 0; i < 8; i++) {
            float proj = cornersB[i].dot(m.normal);
            if (proj < minProjB) { minProjB = proj; bestCornerB = cornersB[i]; }
        }
        ContactPoint cp;
        cp.point = (bestCornerA + bestCornerB) * 0.5f;
        cp.penetration = minPenetration;
        m.points.push_back(cp);
    }

    return m;
}

// =====================================================================
// Floor contact solver
// =====================================================================

inline void ResolveFloorContacts(RigidBody& body, std::vector<ContactPoint>& contacts,
                           float restitutionThreshold, float friction) {
    if (contacts.empty()) return;
    const Vec3 normal(0, 1, 0);

    float maxPenetration = 0.0f;
    for (const auto& c : contacts) maxPenetration = std::max(maxPenetration, c.penetration);
    const float slop = 0.01f;
    const float baumgarte = 0.2f;
    float correction = std::max(maxPenetration - slop, 0.0f) * baumgarte;
    body.position.y += correction;

    for (auto& c : contacts) {
        Vec3 r = c.point - body.position;
        Vec3 velAtContact = body.velocity + body.angularVelocity.cross(r);
        float vn = velAtContact.dot(normal);
        c.restitutionBias = (vn < -restitutionThreshold) ? -body.restitution * vn : 0.0f;
    }

    const int iterations = 6;
    for (int it = 0; it < iterations; it++) {
        for (auto& c : contacts) {
            Vec3 r = c.point - body.position;
            Vec3 velAtContact = body.velocity + body.angularVelocity.cross(r);
            float vn = velAtContact.dot(normal);
            float invEffMass = ComputeInverseEffectiveMass(body, r, normal);
            if (invEffMass < 0.0001f) continue;
            float effMass = 1.0f / invEffMass;
            float dImpulse = (c.restitutionBias - vn) * effMass;
            float newAccum = std::max(c.normalImpulseAccum + dImpulse, 0.0f);
            dImpulse = newAccum - c.normalImpulseAccum;
            c.normalImpulseAccum = newAccum;
            Vec3 impulse = normal * dImpulse;
            body.velocity += impulse * body.inverseMass;
            body.angularVelocity += WorldInverseInertiaTimes(body, r.cross(impulse));
        }
        for (auto& c : contacts) {
            Vec3 r = c.point - body.position;
            Vec3 velAtContact = body.velocity + body.angularVelocity.cross(r);
            float vn = velAtContact.dot(normal);
            Vec3 tangentVel = velAtContact - normal * vn;
            float vt = tangentVel.length();
            if (vt < 0.0001f) continue;
            Vec3 tangentDir = tangentVel / vt;
            float invEffMassT = ComputeInverseEffectiveMass(body, r, tangentDir);
            if (invEffMassT < 0.0001f) continue;
            float effMassT = 1.0f / invEffMassT;
            float dImpulseT = -vt * effMassT;
            float maxFriction = friction * c.normalImpulseAccum;
            float newAccumT = std::clamp(c.tangentImpulseAccum + dImpulseT, -maxFriction, maxFriction);
            dImpulseT = newAccumT - c.tangentImpulseAccum;
            c.tangentImpulseAccum = newAccumT;
            Vec3 impulseT = tangentDir * dImpulseT;
            body.velocity += impulseT * body.inverseMass;
            body.angularVelocity += WorldInverseInertiaTimes(body, r.cross(impulseT));
        }
    }
}

// =====================================================================
// Inter-body contact solver
// =====================================================================

inline void ResolveInterBodyContacts(std::vector<ContactManifold>& manifolds, float restitutionThreshold, float friction) {
    if (manifolds.empty()) return;

    for (auto& m : manifolds) {
        for (auto& c : m.points) {
            RigidBody& a = *m.bodyA;
            RigidBody& b = *m.bodyB;
            Vec3 rA = c.point - a.position;
            Vec3 rB = c.point - b.position;
            Vec3 velA = a.velocity + a.angularVelocity.cross(rA);
            Vec3 velB = b.velocity + b.angularVelocity.cross(rB);
            Vec3 relVel = velB - velA;
            float vn = relVel.dot(m.normal);
            float restitution = std::min(a.restitution, b.restitution);
            c.restitutionBias = (vn < -restitutionThreshold) ? -restitution * vn : 0.0f;
        }
    }

    const int iterations = 8;
    for (int it = 0; it < iterations; it++) {
        for (auto& m : manifolds) {
            for (auto& c : m.points) {
                RigidBody& a = *m.bodyA;
                RigidBody& b = *m.bodyB;
                Vec3 rA = c.point - a.position;
                Vec3 rB = c.point - b.position;
                Vec3 velA = a.velocity + a.angularVelocity.cross(rA);
                Vec3 velB = b.velocity + b.angularVelocity.cross(rB);
                Vec3 relVel = velB - velA;
                float vn = relVel.dot(m.normal);

                float totalInvEffMass = ComputeInverseEffectiveMass(a, rA, m.normal)
                                      + ComputeInverseEffectiveMass(b, rB, m.normal);
                if (totalInvEffMass < 0.0001f) continue;

                float lambda = (c.restitutionBias - vn) / totalInvEffMass;
                float newAccum = std::max(c.normalImpulseAccum + lambda, 0.0f);
                lambda = newAccum - c.normalImpulseAccum;
                c.normalImpulseAccum = newAccum;
                Vec3 impulse = m.normal * lambda;
                a.velocity -= impulse * a.inverseMass;
                a.angularVelocity -= WorldInverseInertiaTimes(a, rA.cross(impulse));
                b.velocity += impulse * b.inverseMass;
                b.angularVelocity += WorldInverseInertiaTimes(b, rB.cross(impulse));
            }
        }
        // Friction pass
        for (auto& m : manifolds) {
            for (auto& c : m.points) {
                RigidBody& a = *m.bodyA;
                RigidBody& b = *m.bodyB;
                Vec3 rA = c.point - a.position;
                Vec3 rB = c.point - b.position;
                Vec3 velA = a.velocity + a.angularVelocity.cross(rA);
                Vec3 velB = b.velocity + b.angularVelocity.cross(rB);
                Vec3 relVel = velB - velA;
                float vn = relVel.dot(m.normal);
                Vec3 tangentVel = relVel - m.normal * vn;
                float vt = tangentVel.length();
                if (vt < 0.0001f) continue;
                Vec3 tangentDir = tangentVel / vt;

                float totalInvEffMassT = ComputeInverseEffectiveMass(a, rA, tangentDir)
                                       + ComputeInverseEffectiveMass(b, rB, tangentDir);
                if (totalInvEffMassT < 0.0001f) continue;

                float lambdaT = -vt / totalInvEffMassT;
                float maxFriction = friction * c.normalImpulseAccum;
                float newAccumT = std::clamp(c.tangentImpulseAccum + lambdaT, -maxFriction, maxFriction);
                lambdaT = newAccumT - c.tangentImpulseAccum;
                c.tangentImpulseAccum = newAccumT;
                Vec3 impulseT = tangentDir * lambdaT;
                a.velocity -= impulseT * a.inverseMass;
                a.angularVelocity -= WorldInverseInertiaTimes(a, rA.cross(impulseT));
                b.velocity += impulseT * b.inverseMass;
                b.angularVelocity += WorldInverseInertiaTimes(b, rB.cross(impulseT));
            }
        }
    }

    // Position correction
    for (auto& m : manifolds) {
        for (auto& c : m.points) {
            RigidBody& a = *m.bodyA;
            RigidBody& b = *m.bodyB;
            const float slop = 0.01f;
            const float baumgarte = 0.2f;
            float correction = std::max(c.penetration - slop, 0.0f) * baumgarte;
            Vec3 correctionVec = m.normal * correction;
            float totalInvMass = a.inverseMass + b.inverseMass;
            if (totalInvMass > 0.0f) {
                a.position -= correctionVec * (a.inverseMass / totalInvMass);
                b.position += correctionVec * (b.inverseMass / totalInvMass);
            }
        }
    }
}

#endif
