#ifndef JOINT_H
#define JOINT_H

#include "RigidBody.h"
#include "../math/Vec3.h"

#include <vector>

// A soft distance constraint between two body centres. It uses a velocity
// impulse plus a small Baumgarte-style position correction; it is not a
// hard unilateral constraint.
class DistanceJoint {
public:
    DistanceJoint(int a, int b, float restLength,
                  float stiffness = 120.0f, float damping = 8.0f)
        : bodyA_(a), bodyB_(b), restLength_(restLength),
          stiffness_(stiffness), damping_(damping) {}

    void solve(std::vector<RigidBody>& bodies, float dt) const {
        if (bodyA_ < 0 || bodyB_ < 0 ||
            static_cast<size_t>(bodyA_) >= bodies.size() ||
            static_cast<size_t>(bodyB_) >= bodies.size() || bodyA_ == bodyB_)
            return;

        RigidBody& a = bodies[bodyA_];
        RigidBody& b = bodies[bodyB_];
        Vec3 delta = b.position - a.position;
        float distance = delta.length();
        if (distance < 1e-4f) return;

        Vec3 direction = delta / distance;
        float totalInvMass = a.inverseMass + b.inverseMass;
        if (totalInvMass < 1e-6f) return;

        Vec3 relativeVelocity = b.velocity - a.velocity;
        float error = distance - restLength_;
        float impulse = (stiffness_ * error + damping_ * relativeVelocity.dot(direction)) * dt;

        a.velocity += direction * (impulse * a.inverseMass / totalInvMass);
        b.velocity -= direction * (impulse * b.inverseMass / totalInvMass);

        float correction = error * 0.2f;
        a.position += direction * (correction * a.inverseMass / totalInvMass);
        b.position -= direction * (correction * b.inverseMass / totalInvMass);
    }

    int bodyA() const { return bodyA_; }
    int bodyB() const { return bodyB_; }
    float restLength() const { return restLength_; }

private:
    int bodyA_;
    int bodyB_;
    float restLength_;
    float stiffness_;
    float damping_;
};

class JointSystem {
public:
    void add(int a, int b, float restLength) {
        joints_.emplace_back(a, b, restLength);
    }

    void solve(std::vector<RigidBody>& bodies, float dt) {
        for (const auto& joint : joints_)
            joint.solve(bodies, dt);
    }

    void clear() { joints_.clear(); }
    size_t size() const { return joints_.size(); }
    const std::vector<DistanceJoint>& joints() const { return joints_; }

private:
    std::vector<DistanceJoint> joints_;
};

#endif
