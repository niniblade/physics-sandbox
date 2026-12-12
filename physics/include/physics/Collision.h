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
    int indexA = -1;            // indices in the owning body vector (for warm starting)
    int indexB = -1;
    Vec3 normal;                // from A to B
    std::vector<ContactPoint> points;
};

struct FloorContactSet {
    RigidBody* body;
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
inline float ComputeInverseEffectiveMass(const RigidBody& body, const Vec3& r, const Vec3& dir) {
    Vec3 rCrossDir = r.cross(dir);
    Vec3 iInvRCrossDir = WorldInverseInertiaTimes(body, rCrossDir);
    float angularTerm = iInvRCrossDir.cross(r).dot(dir);
    return body.inverseMass + angularTerm;
}

// =====================================================================
// Ray queries. RayQuery is renderer-independent so picking is testable
// without raylib.
// =====================================================================

struct RayQuery {
    Vec3 origin;
    Vec3 direction;             // expected to be unit length
};

inline bool RaycastSphere(const RayQuery& ray, const RigidBody& body, float& t, Vec3& hitPoint) {
    Vec3 ocVec = body.position - ray.origin;
    float proj = ocVec.dot(ray.direction);
    if (proj < 0.0f) return false;
    Vec3 closestPoint = ray.origin + ray.direction * proj;
    float distSq = (body.position - closestPoint).lengthSquared();
    float radiusSq = body.radius * body.radius;
    if (distSq > radiusSq) return false;
    float offset = std::sqrt(radiusSq - distSq);
    t = proj - offset;
    if (t < 0.0f) t = proj + offset;
    if (t < 0.0f) return false;
    hitPoint = ray.origin + ray.direction * t;
    return true;
}

// Exact oriented-box ray test (slab method in the box's local frame).
// The old bounding-sphere approximation could select a box when the ray
// passed through empty space near a corner.
inline bool RaycastOBB(const RayQuery& ray, const RigidBody& box, float& t, Vec3& hitPoint) {
    Quat inv = box.orientation.conjugate();
    Vec3 origin = inv.rotate(ray.origin - box.position);
    Vec3 direction = inv.rotate(ray.direction);

    float o[3] = { origin.x, origin.y, origin.z };
    float d[3] = { direction.x, direction.y, direction.z };
    float h[3] = { box.halfExtents.x, box.halfExtents.y, box.halfExtents.z };

    float tMin = -FLT_MAX;
    float tMax = FLT_MAX;
    for (int i = 0; i < 3; ++i) {
        if (std::fabs(d[i]) < 1e-6f) {
            if (o[i] < -h[i] || o[i] > h[i]) return false;
            continue;
        }
        float invD = 1.0f / d[i];
        float t1 = (-h[i] - o[i]) * invD;
        float t2 = ( h[i] - o[i]) * invD;
        if (t1 > t2) std::swap(t1, t2);
        tMin = std::max(tMin, t1);
        tMax = std::min(tMax, t2);
        if (tMin > tMax) return false;
    }
    if (tMax < 0.0f) return false;
    t = (tMin >= 0.0f) ? tMin : tMax;
    hitPoint = ray.origin + ray.direction * t;
    return true;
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

// Normal points from sphere (bodyA) toward box (bodyB).
inline ContactManifold SphereBoxContacts(RigidBody& sphere, RigidBody& box) {
    ContactManifold m;
    m.bodyA = &sphere; m.bodyB = &box;

    Vec3 localCenter = box.orientation.conjugate().rotate(sphere.position - box.position);
    Vec3 half = box.halfExtents;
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
    m.normal = delta / (-dist);

    ContactPoint cp;
    cp.point = closestWorld;
    cp.penetration = r - dist;
    m.points.push_back(cp);
    return m;
}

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
// Clipping-based box-box contact generation.
//
// SAT supplies the minimum-penetration axis. For face axes, the face of
// one box becomes the reference plane and the opposing face of the other
// box is clipped against it (Sutherland-Hodgman). This produces a full
// four-point manifold for face-face contact, which is what stable stacking
// needs. Edge-edge overlaps use a support-point fallback.
// =====================================================================

inline void ComputeFaceFrame(const RigidBody& box, const Vec3& worldNormal,
                             Vec3& faceCenter, Vec3& u, Vec3& v,
                             float& halfU, float& halfV) {
    Vec3 localNormal = box.orientation.conjugate().rotate(worldNormal);
    float ln[3] = { localNormal.x, localNormal.y, localNormal.z };
    float h[3] = { box.halfExtents.x, box.halfExtents.y, box.halfExtents.z };
    Vec3 axes[3] = { Vec3(1, 0, 0), Vec3(0, 1, 0), Vec3(0, 0, 1) };

    int axis = 0;
    if (std::fabs(ln[1]) > std::fabs(ln[axis])) axis = 1;
    if (std::fabs(ln[2]) > std::fabs(ln[axis])) axis = 2;
    const int uIdx = (axis + 1) % 3;
    const int vIdx = (axis + 2) % 3;
    const float sign = (ln[axis] >= 0.0f) ? 1.0f : -1.0f;

    float local[3] = { 0.0f, 0.0f, 0.0f };
    local[axis] = sign * h[axis];
    faceCenter = box.position + box.orientation.rotate(Vec3(local[0], local[1], local[2]));
    u = box.orientation.rotate(axes[uIdx]);
    v = box.orientation.rotate(axes[vIdx]);
    halfU = h[uIdx];
    halfV = h[vIdx];
}

inline std::vector<Vec3> IncidentFaceVertices(const RigidBody& box, const Vec3& referenceNormal) {
    // The incident face is the one whose outward normal is most opposed to
    // the reference face normal.
    Vec3 localNormal = box.orientation.conjugate().rotate(-referenceNormal);
    float ln[3] = { localNormal.x, localNormal.y, localNormal.z };
    float h[3] = { box.halfExtents.x, box.halfExtents.y, box.halfExtents.z };
    int axis = 0;
    if (std::fabs(ln[1]) > std::fabs(ln[axis])) axis = 1;
    if (std::fabs(ln[2]) > std::fabs(ln[axis])) axis = 2;
    const int uIdx = (axis + 1) % 3;
    const int vIdx = (axis + 2) % 3;
    const float sign = (ln[axis] >= 0.0f) ? 1.0f : -1.0f;

    const int su[4] = { -1, 1, 1, -1 };
    const int sv[4] = { -1, -1, 1, 1 };
    std::vector<Vec3> vertices;
    vertices.reserve(4);
    for (int i = 0; i < 4; ++i) {
        float local[3] = { 0.0f, 0.0f, 0.0f };
        local[axis] = sign * h[axis];
        local[uIdx] = su[i] * h[uIdx];
        local[vIdx] = sv[i] * h[vIdx];
        vertices.push_back(box.position + box.orientation.rotate(Vec3(local[0], local[1], local[2])));
    }
    return vertices;
}

// Clip polygon to the half-space dot(n, p) <= offset.
inline std::vector<Vec3> ClipPolygon(const std::vector<Vec3>& input, const Vec3& n, float offset) {
    std::vector<Vec3> output;
    if (input.empty()) return output;
    constexpr float EPS = 1e-6f;
    for (size_t i = 0; i < input.size(); ++i) {
        const Vec3& s = input[i];
        const Vec3& e = input[(i + 1) % input.size()];
        const float ds = n.dot(s) - offset;
        const float de = n.dot(e) - offset;
        const bool insideS = ds <= EPS;
        const bool insideE = de <= EPS;
        if (insideS) output.push_back(s);
        if (insideS != insideE) {
            const float denominator = ds - de;
            if (std::fabs(denominator) > 1e-12f)
                output.push_back(s + (e - s) * (ds / denominator));
        }
    }
    return output;
}

inline ContactManifold BoxBoxContacts(RigidBody& a, RigidBody& b) {
    ContactManifold m;
    m.bodyA = &a; m.bodyB = &b;

    Vec3 axesA[3], axesB[3];
    for (int i = 0; i < 3; ++i) {
        axesA[i] = a.orientation.rotate(Vec3(i == 0 ? 1.0f : 0.0f,
                                             i == 1 ? 1.0f : 0.0f,
                                             i == 2 ? 1.0f : 0.0f));
        axesB[i] = b.orientation.rotate(Vec3(i == 0 ? 1.0f : 0.0f,
                                             i == 1 ? 1.0f : 0.0f,
                                             i == 2 ? 1.0f : 0.0f));
    }
    float halfA[3] = { a.halfExtents.x, a.halfExtents.y, a.halfExtents.z };
    float halfB[3] = { b.halfExtents.x, b.halfExtents.y, b.halfExtents.z };
    Vec3 d = b.position - a.position;

    float R[3][3], AbsR[3][3];
    const float SAT_EPSILON = 1e-6f;
    for (int i = 0; i < 3; ++i)
        for (int j = 0; j < 3; ++j) {
            R[i][j] = axesA[i].dot(axesB[j]);
            AbsR[i][j] = std::fabs(R[i][j]) + SAT_EPSILON;
        }

    float minPenetration = FLT_MAX;
    Vec3 bestAxis;
    int bestAxisIndex = -1;

    auto testAxis = [&](const Vec3& axis, float rA, float rB, int axisIndex) -> bool {
        float dist = std::fabs(d.dot(axis));
        float penetration = rA + rB - dist;
        if (penetration < 0.0f) return false;
        if (penetration < minPenetration) {
            minPenetration = penetration;
            bestAxis = axis;
            bestAxisIndex = axisIndex;
        }
        return true;
    };

    for (int i = 0; i < 3; ++i) {
        float rA = halfA[i];
        float rB = halfB[0] * AbsR[i][0] + halfB[1] * AbsR[i][1] + halfB[2] * AbsR[i][2];
        if (!testAxis(axesA[i], rA, rB, i)) return m;
    }
    for (int j = 0; j < 3; ++j) {
        float rA = halfA[0] * AbsR[0][j] + halfA[1] * AbsR[1][j] + halfA[2] * AbsR[2][j];
        float rB = halfB[j];
        if (!testAxis(axesB[j], rA, rB, 3 + j)) return m;
    }
    for (int i = 0; i < 3; ++i)
        for (int j = 0; j < 3; ++j) {
            Vec3 axis = axesA[i].cross(axesB[j]);
            float axisLenSq = axis.lengthSquared();
            if (axisLenSq < 1e-6f) continue;
            float invLen = 1.0f / std::sqrt(axisLenSq);
            axis = axis * invLen;
            int i1 = (i + 1) % 3, i2 = (i + 2) % 3;
            int j1 = (j + 1) % 3, j2 = (j + 2) % 3;
            float rA = (halfA[i1] * AbsR[i2][j] + halfA[i2] * AbsR[i1][j]) * invLen;
            float rB = (halfB[j1] * AbsR[i][j2] + halfB[j2] * AbsR[i][j1]) * invLen;
            if (!testAxis(axis, rA, rB, 6 + i * 3 + j)) return m;
        }

    if (bestAxis.dot(d) < 0.0f) bestAxis = -bestAxis;
    m.normal = bestAxis;

    Vec3 cornersA[8], cornersB[8];
    for (int i = 0; i < 8; ++i) {
        int sx = (i & 1) ? 1 : -1;
        int sy = (i & 2) ? 1 : -1;
        int sz = (i & 4) ? 1 : -1;
        cornersA[i] = a.position + a.orientation.rotate(Vec3(sx * halfA[0], sy * halfA[1], sz * halfA[2]));
        cornersB[i] = b.position + b.orientation.rotate(Vec3(sx * halfB[0], sy * halfB[1], sz * halfB[2]));
    }

    if (bestAxisIndex >= 0 && bestAxisIndex < 6) {
        // Face-axis case: clip the incident face against the reference face.
        const RigidBody* reference = (bestAxisIndex < 3) ? &a : &b;
        const RigidBody* incident = (bestAxisIndex < 3) ? &b : &a;
        const Vec3 referenceNormal = (bestAxisIndex < 3) ? m.normal : -m.normal;

        Vec3 faceCenter, u, v;
        float halfU = 0.0f, halfV = 0.0f;
        ComputeFaceFrame(*reference, referenceNormal, faceCenter, u, v, halfU, halfV);

        std::vector<Vec3> polygon = IncidentFaceVertices(*incident, referenceNormal);
        polygon = ClipPolygon(polygon, u,  halfU);
        polygon = ClipPolygon(polygon, u * -1.0f, halfU);
        polygon = ClipPolygon(polygon, v,  halfV);
        polygon = ClipPolygon(polygon, v * -1.0f, halfV);

        for (const Vec3& p : polygon) {
            const float separation = (p - faceCenter).dot(referenceNormal);
            if (separation > 0.0f) continue; // outside the reference face
            ContactPoint cp;
            cp.point = p - referenceNormal * separation;
            cp.penetration = -separation;
            m.points.push_back(cp);
        }
    }

    // Vertex-in-box contacts are only used when face clipping produced
    // nothing (e.g. an edge-edge overlap). Adding them to a clipped
    // face-face manifold would duplicate points with a different depth.
    if (m.points.empty()) {
        for (int i = 0; i < 8; ++i) {
            float penetration;
            if (PointInsideOBB(cornersA[i], b, penetration)) {
                ContactPoint cp;
                cp.point = cornersA[i];
                cp.penetration = penetration;
                m.points.push_back(cp);
            }
        }
        for (int i = 0; i < 8; ++i) {
            float penetration;
            if (PointInsideOBB(cornersB[i], a, penetration)) {
                ContactPoint cp;
                cp.point = cornersB[i];
                cp.penetration = penetration;
                m.points.push_back(cp);
            }
        }
    }

    if (m.points.empty()) {
        float maxProjA = -FLT_MAX;
        Vec3 bestCornerA;
        float minProjB = FLT_MAX;
        Vec3 bestCornerB;
        for (int i = 0; i < 8; ++i) {
            float projA = cornersA[i].dot(m.normal);
            if (projA > maxProjA) { maxProjA = projA; bestCornerA = cornersA[i]; }
            float projB = cornersB[i].dot(m.normal);
            if (projB < minProjB) { minProjB = projB; bestCornerB = cornersB[i]; }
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

inline void ResolveInterBodyContacts(std::vector<ContactManifold>& manifolds,
                                     float restitutionThreshold, float friction) {
    if (manifolds.empty()) return;

    for (auto& m : manifolds)
        for (auto& c : m.points) {
            RigidBody& a = *m.bodyA;
            RigidBody& b = *m.bodyB;
            Vec3 rA = c.point - a.position;
            Vec3 rB = c.point - b.position;
            Vec3 velA = a.velocity + a.angularVelocity.cross(rA);
            Vec3 velB = b.velocity + b.angularVelocity.cross(rB);
            float vn = (velB - velA).dot(m.normal);
            float restitution = std::min(a.restitution, b.restitution);
            c.restitutionBias = (vn < -restitutionThreshold) ? -restitution * vn : 0.0f;
        }

    const int iterations = 8;
    for (int it = 0; it < iterations; it++) {
        for (auto& m : manifolds)
            for (auto& c : m.points) {
                RigidBody& a = *m.bodyA;
                RigidBody& b = *m.bodyB;
                Vec3 rA = c.point - a.position;
                Vec3 rB = c.point - b.position;
                Vec3 velA = a.velocity + a.angularVelocity.cross(rA);
                Vec3 velB = b.velocity + b.angularVelocity.cross(rB);
                float vn = (velB - velA).dot(m.normal);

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
        for (auto& m : manifolds)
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

    for (auto& m : manifolds)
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

// =====================================================================
// Combined contact solver.
//
// Solving floor contacts and inter-body contacts in separate calls means
// the inter-body impulses can push lower bodies into the floor *after* the
// floor has already been resolved, and repeatedly calling the solvers
// recomputes restitution bias and injects energy. This solver computes all
// biases once and then iterates over both contact sets together, which is
// what stacked boxes need.
// =====================================================================

inline void ResolveAllContacts(std::vector<FloorContactSet>& floors,
                               std::vector<ContactManifold>& manifolds,
                               float restitutionThreshold, float friction) {
    const Vec3 floorNormal(0, 1, 0);
    const float slop = 0.01f;
    const float baumgarte = 0.2f;

    // Positional lift for floor contacts (once per step).
    for (auto& set : floors) {
        if (set.points.empty()) continue;
        float maxPenetration = 0.0f;
        for (const auto& c : set.points)
            maxPenetration = std::max(maxPenetration, c.penetration);
        set.body->position.y += std::max(maxPenetration - slop, 0.0f) * baumgarte;
    }

    // Restitution bias is computed once from the pre-solve velocities.
    for (auto& set : floors)
        for (auto& c : set.points) {
            Vec3 r = c.point - set.body->position;
            Vec3 velocity = set.body->velocity + set.body->angularVelocity.cross(r);
            float vn = velocity.dot(floorNormal);
            c.restitutionBias = (vn < -restitutionThreshold)
                ? -set.body->restitution * vn : 0.0f;
        }
    for (auto& m : manifolds)
        for (auto& c : m.points) {
            Vec3 rA = c.point - m.bodyA->position;
            Vec3 rB = c.point - m.bodyB->position;
            Vec3 velA = m.bodyA->velocity + m.bodyA->angularVelocity.cross(rA);
            Vec3 velB = m.bodyB->velocity + m.bodyB->angularVelocity.cross(rB);
            float vn = (velB - velA).dot(m.normal);
            float restitution = std::min(m.bodyA->restitution, m.bodyB->restitution);
            c.restitutionBias = (vn < -restitutionThreshold) ? -restitution * vn : 0.0f;
        }

    const int iterations = 10;
    for (int iteration = 0; iteration < iterations; ++iteration) {
        // Floor normal impulses.
        for (auto& set : floors)
            for (auto& c : set.points) {
                RigidBody& body = *set.body;
                Vec3 r = c.point - body.position;
                Vec3 velocity = body.velocity + body.angularVelocity.cross(r);
                float vn = velocity.dot(floorNormal);
                float invEffMass = ComputeInverseEffectiveMass(body, r, floorNormal);
                if (invEffMass < 0.0001f) continue;
                float dImpulse = (c.restitutionBias - vn) / invEffMass;
                float next = std::max(c.normalImpulseAccum + dImpulse, 0.0f);
                dImpulse = next - c.normalImpulseAccum;
                c.normalImpulseAccum = next;
                Vec3 impulse = floorNormal * dImpulse;
                body.velocity += impulse * body.inverseMass;
                body.angularVelocity += WorldInverseInertiaTimes(body, r.cross(impulse));
            }

        // Floor friction impulses.
        for (auto& set : floors)
            for (auto& c : set.points) {
                RigidBody& body = *set.body;
                Vec3 r = c.point - body.position;
                Vec3 velocity = body.velocity + body.angularVelocity.cross(r);
                float vn = velocity.dot(floorNormal);
                Vec3 tangent = velocity - floorNormal * vn;
                float speed = tangent.length();
                if (speed < 0.0001f) continue;
                Vec3 direction = tangent / speed;
                float invEffMass = ComputeInverseEffectiveMass(body, r, direction);
                if (invEffMass < 0.0001f) continue;
                float dImpulse = -speed / invEffMass;
                float maximum = friction * c.normalImpulseAccum;
                float next = std::clamp(c.tangentImpulseAccum + dImpulse, -maximum, maximum);
                dImpulse = next - c.tangentImpulseAccum;
                c.tangentImpulseAccum = next;
                Vec3 impulse = direction * dImpulse;
                body.velocity += impulse * body.inverseMass;
                body.angularVelocity += WorldInverseInertiaTimes(body, r.cross(impulse));
            }

        // Inter-body normal impulses.
        for (auto& m : manifolds)
            for (auto& c : m.points) {
                Vec3 rA = c.point - m.bodyA->position;
                Vec3 rB = c.point - m.bodyB->position;
                Vec3 velA = m.bodyA->velocity + m.bodyA->angularVelocity.cross(rA);
                Vec3 velB = m.bodyB->velocity + m.bodyB->angularVelocity.cross(rB);
                float vn = (velB - velA).dot(m.normal);
                float invEffMass = ComputeInverseEffectiveMass(*m.bodyA, rA, m.normal)
                                 + ComputeInverseEffectiveMass(*m.bodyB, rB, m.normal);
                if (invEffMass < 0.0001f) continue;
                float dImpulse = (c.restitutionBias - vn) / invEffMass;
                float next = std::max(c.normalImpulseAccum + dImpulse, 0.0f);
                dImpulse = next - c.normalImpulseAccum;
                c.normalImpulseAccum = next;
                Vec3 impulse = m.normal * dImpulse;
                m.bodyA->velocity -= impulse * m.bodyA->inverseMass;
                m.bodyA->angularVelocity -= WorldInverseInertiaTimes(*m.bodyA, rA.cross(impulse));
                m.bodyB->velocity += impulse * m.bodyB->inverseMass;
                m.bodyB->angularVelocity += WorldInverseInertiaTimes(*m.bodyB, rB.cross(impulse));
            }

        // Inter-body friction impulses.
        for (auto& m : manifolds)
            for (auto& c : m.points) {
                Vec3 rA = c.point - m.bodyA->position;
                Vec3 rB = c.point - m.bodyB->position;
                Vec3 velA = m.bodyA->velocity + m.bodyA->angularVelocity.cross(rA);
                Vec3 velB = m.bodyB->velocity + m.bodyB->angularVelocity.cross(rB);
                Vec3 relative = velB - velA;
                float vn = relative.dot(m.normal);
                Vec3 tangent = relative - m.normal * vn;
                float speed = tangent.length();
                if (speed < 0.0001f) continue;
                Vec3 direction = tangent / speed;
                float invEffMass = ComputeInverseEffectiveMass(*m.bodyA, rA, direction)
                                 + ComputeInverseEffectiveMass(*m.bodyB, rB, direction);
                if (invEffMass < 0.0001f) continue;
                float dImpulse = -speed / invEffMass;
                float maximum = friction * c.normalImpulseAccum;
                float next = std::clamp(c.tangentImpulseAccum + dImpulse, -maximum, maximum);
                dImpulse = next - c.tangentImpulseAccum;
                c.tangentImpulseAccum = next;
                Vec3 impulse = direction * dImpulse;
                m.bodyA->velocity -= impulse * m.bodyA->inverseMass;
                m.bodyA->angularVelocity -= WorldInverseInertiaTimes(*m.bodyA, rA.cross(impulse));
                m.bodyB->velocity += impulse * m.bodyB->inverseMass;
                m.bodyB->angularVelocity += WorldInverseInertiaTimes(*m.bodyB, rB.cross(impulse));
            }
    }

    // Positional correction for inter-body penetration.
    for (auto& m : manifolds)
        for (auto& c : m.points) {
            float correction = std::max(c.penetration - slop, 0.0f) * baumgarte;
            Vec3 move = m.normal * correction;
            float totalInvMass = m.bodyA->inverseMass + m.bodyB->inverseMass;
            if (totalInvMass > 0.0f) {
                m.bodyA->position -= move * (m.bodyA->inverseMass / totalInvMass);
                m.bodyB->position += move * (m.bodyB->inverseMass / totalInvMass);
            }
        }
}

#endif
