#ifndef RIGIDBODY_H
#define RIGIDBODY_H

#include "../math/Vec3.h"
#include "../math/Quat.h"
#include <cmath>

enum class ShapeType {
    SPHERE,
    BOX
};

class RigidBody {
public:
    // Linear
    Vec3 position;
    Vec3 velocity;
    Vec3 acceleration;

    // Angular
    Quat orientation;
    Vec3 angularVelocity;
    Vec3 angularAcceleration; // torques accumulated

    // Mass properties
    float mass;
    float inverseMass;

    // Inertia tensor in local space (diagonal for simple shapes)
    Vec3 localInertia;   // Ixx, Iyy, Izz
    Vec3 inverseLocalInertia;

    // Shape
    ShapeType shapeType;
    float radius;          // sphere
    Vec3 halfExtents;      // box half-sizes

    // Material
    float linearDamping;
    float angularDamping;
    float restitution;

    // --- Flag for mouse dragging (set by external system) ---
    bool isDragging;

    RigidBody()
        : position(0,0,0), velocity(0,0,0), acceleration(0,0,0)
        , orientation(), angularVelocity(0,0,0), angularAcceleration(0,0,0)
        , mass(1.0f), inverseMass(1.0f)
        , localInertia(1,1,1), inverseLocalInertia(1,1,1)
        , shapeType(ShapeType::BOX)
        , radius(0.5f)
        , halfExtents(0.5f, 0.5f, 0.5f)
        , linearDamping(0.999f), angularDamping(0.999f)
        , restitution(0.6f)
        , isDragging(false)
    {
        computeInertiaTensor();
    }

    void setMass(float m) {
        mass = m;
        if (mass > 0.0001f)
            inverseMass = 1.0f / mass;
        else
            inverseMass = 0.0f;
        computeInertiaTensor();
    }

    // Recompute inertia tensor based on shape and mass
    void computeInertiaTensor() {
        if (inverseMass == 0.0f) {
            localInertia = Vec3(0,0,0);
            inverseLocalInertia = Vec3(0,0,0);
            return;
        }
        if (shapeType == ShapeType::SPHERE) {
            float I = (2.0f/5.0f) * mass * radius * radius;
            localInertia = Vec3(I, I, I);
        } else { // BOX
            float dx = halfExtents.x * 2.0f;
            float dy = halfExtents.y * 2.0f;
            float dz = halfExtents.z * 2.0f;
            float Ix = (1.0f/12.0f) * mass * (dy*dy + dz*dz);
            float Iy = (1.0f/12.0f) * mass * (dx*dx + dz*dz);
            float Iz = (1.0f/12.0f) * mass * (dx*dx + dy*dy);
            localInertia = Vec3(Ix, Iy, Iz);
        }
        // Compute inverse
        inverseLocalInertia = Vec3(
            (localInertia.x > 0.0001f) ? 1.0f/localInertia.x : 0.0f,
            (localInertia.y > 0.0001f) ? 1.0f/localInertia.y : 0.0f,
            (localInertia.z > 0.0001f) ? 1.0f/localInertia.z : 0.0f
        );
    }

    // World-space inverse inertia tensor (for torque -> angular acceleration)
    // We approximate by transforming the diagonal inverse inertia (good enough for aligned shapes)
    Vec3 getWorldInverseInertia() const {
        // Rotate the diagonal inverse inertia into world frame (simplified: just return local if no rotation? No, we need correct.)
        // Proper: I_world^-1 = R * I_local^-1 * R^T. Since I_local^-1 is diagonal, we can compute the resulting vector.
        // For a vector torque in world space, we need the full matrix multiplication.
        // Here we'll rotate torque to local space, apply inverse inertia, then rotate back.
        // We'll handle it inside integrate() to avoid matrix overhead.
        return inverseLocalInertia; // placeholder, will be used in integrate properly
    }

    void applyForce(const Vec3& force) {
        acceleration += force * inverseMass;
    }

    void applyForceAtPoint(const Vec3& force, const Vec3& worldPoint) {
        // Apply linear force
        acceleration += force * inverseMass;
        // Apply torque: tau = r x F
        Vec3 r = worldPoint - position;
        Vec3 torque = r.cross(force);
        applyTorque(torque);
    }

    void applyTorque(const Vec3& torque) {
        // Convert torque to angular acceleration: alpha = I^-1 * tau
        // We must do this in local space because our inertia is diagonal there.
        // Rotate torque to body space:
        Vec3 localTorque = orientation.conjugate().rotate(torque);
        Vec3 localAlpha = Vec3(
            localTorque.x * inverseLocalInertia.x,
            localTorque.y * inverseLocalInertia.y,
            localTorque.z * inverseLocalInertia.z
        );
        Vec3 worldAlpha = orientation.rotate(localAlpha);
        angularAcceleration += worldAlpha;
    }

    void clearForces() {
        acceleration = Vec3(0,0,0);
        angularAcceleration = Vec3(0,0,0);
    }

    void integrate(float dt) {
        // Damping constants are expressed per 1/60 s so behaviour is
        // independent of the simulation step size.
        constexpr float REFERENCE_DT = 1.0f / 60.0f;
        velocity *= std::pow(linearDamping, dt / REFERENCE_DT);
        angularVelocity *= std::pow(angularDamping, dt / REFERENCE_DT);

        // Linear integration (semi-implicit Euler)
        velocity += acceleration * dt;
        position += velocity * dt;

        // Angular integration
        angularVelocity += angularAcceleration * dt;

        // Cap speeds so discrete collision detection cannot be defeated by
        // a single pathological step. This reduces, but does not remove,
        // tunnelling risk.
        constexpr float MAX_LINEAR_SPEED = 40.0f;
        constexpr float MAX_ANGULAR_SPEED = 30.0f;
        const float speed = velocity.length();
        if (speed > MAX_LINEAR_SPEED) velocity *= (MAX_LINEAR_SPEED / speed);
        const float angularSpeed = angularVelocity.length();
        if (angularSpeed > MAX_ANGULAR_SPEED)
            angularVelocity *= (MAX_ANGULAR_SPEED / angularSpeed);

        // Update quaternion: q += 0.5 * dt * (0, omega) * q
        Quat omegaQuat(0, angularVelocity.x, angularVelocity.y, angularVelocity.z);
        Quat deltaQ = omegaQuat * orientation;
        orientation += deltaQ * (0.5f * dt);
        orientation.normalize();

        clearForces();
    }
};

#endif