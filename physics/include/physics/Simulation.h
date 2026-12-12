#ifndef SIMULATION_H
#define SIMULATION_H

#include "RigidBody.h"
#include "Collision.h"
#include "SpatialHashGrid.h"
#include "Fluid.h"
#include "ContactCache.h"
#include "Joint.h"

#include <vector>
#include <random>

enum class Scene {
    Default,            // four bodies + a shallow water pool
    Stack,              // vertical box stack, no fluid
    DamBreak            // tall fluid column collapsing onto a box
};

// Owns the entire simulation state and the per-step pipeline. The rendering
// layer only reads this state and forwards input; no raylib types appear here.
class SimulationWorld {
public:
    std::vector<RigidBody> bodies;
    FluidWorld fluid;
    ContactCache contacts;
    JointSystem joints;

    // Snapshots from before the last step, for render interpolation.
    std::vector<Vec3> previousPositions;
    std::vector<Quat> previousOrientations;
    std::vector<Vec3> previousParticlePositions;

    float dragStiffness = 50.0f;
    float dragDamping = 10.0f;

    explicit SimulationWorld(Scene scene = Scene::Default);

    void reset();
    void step(float dt);

    void spawnRandom(std::mt19937& rng);
    void addFluidBlock(const Vec3& position, int count, float spacing);
    void addJointBetweenClosest();
    void clearJoints() { joints.clear(); }

    void setDrag(int index, const Vec3& target) {
        dragIndex_ = index;
        dragTarget_ = target;
        if (index >= 0 && static_cast<size_t>(index) < bodies.size())
            bodies[index].isDragging = true;
    }
    void clearDrag() {
        if (dragIndex_ >= 0 && static_cast<size_t>(dragIndex_) < bodies.size())
            bodies[dragIndex_].isDragging = false;
        dragIndex_ = -1;
    }
    int dragIndex() const { return dragIndex_; }

    static RigidBody makeRandomBody(std::mt19937& rng, const Vec3& spawnCenter);

private:
    Scene scene_;
    int dragIndex_ = -1;
    Vec3 dragTarget_;

    void seedDefault();
    void seedStack();
    void seedDamBreak();
};

#endif
