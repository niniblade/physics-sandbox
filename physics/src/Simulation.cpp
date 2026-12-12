#include "physics/Simulation.h"

#include <algorithm>
#include <cmath>

namespace {

const Vec3 GRAVITY(0.0f, -9.81f, 0.0f);
constexpr float FLOOR_Y = 0.0f;
constexpr float RESTITUTION_THRESHOLD = 0.5f;
constexpr float FRICTION = 0.3f;
constexpr int FLUID_SUBSTEPS = 4;
constexpr float MAX_SPEED = 40.0f;

void clampVelocity(RigidBody& body) {
    float speed = body.velocity.length();
    if (speed > MAX_SPEED) body.velocity *= (MAX_SPEED / speed);
    float angularSpeed = body.angularVelocity.length();
    if (angularSpeed > 30.0f) body.angularVelocity *= (30.0f / angularSpeed);
}

} // namespace

SimulationWorld::SimulationWorld(Scene scene) : scene_(scene) {
    reset();
}

RigidBody SimulationWorld::makeRandomBody(std::mt19937& rng, const Vec3& spawnCenter) {
    std::uniform_real_distribution<float> shapeDist(0.0f, 1.0f);
    std::uniform_real_distribution<float> horizontalJitter(-2.5f, 2.5f);
    std::uniform_real_distribution<float> heightJitter(0.0f, 2.5f);
    std::uniform_real_distribution<float> sizeDist(0.35f, 0.9f);
    std::uniform_real_distribution<float> restitutionDist(0.2f, 0.8f);
    std::uniform_real_distribution<float> angVelDist(-1.5f, 1.5f);

    RigidBody body;
    body.position = spawnCenter + Vec3(horizontalJitter(rng), heightJitter(rng), horizontalJitter(rng));
    if (shapeDist(rng) < 0.5f) {
        body.shapeType = ShapeType::SPHERE;
        body.radius = sizeDist(rng) * 0.6f;
        body.restitution = restitutionDist(rng);
        body.setMass(1.0f + body.radius * 2.0f);
    } else {
        body.shapeType = ShapeType::BOX;
        body.halfExtents = Vec3(sizeDist(rng), sizeDist(rng), sizeDist(rng));
        body.restitution = restitutionDist(rng) * 0.6f;
        body.angularVelocity = Vec3(angVelDist(rng), angVelDist(rng), angVelDist(rng));
        float volume = body.halfExtents.x * body.halfExtents.y * body.halfExtents.z * 8.0f;
        body.setMass(1.0f + volume);
    }
    return body;
}

void SimulationWorld::seedDefault() {
    RigidBody sphere;
    sphere.shapeType = ShapeType::SPHERE;
    sphere.position = Vec3(0, 8, 0);
    sphere.radius = 0.5f;
    sphere.restitution = 0.7f;
    sphere.setMass(1.0f);
    bodies.push_back(sphere);

    RigidBody sphere2 = sphere;
    sphere2.position = Vec3(1.5f, 10, 2);
    bodies.push_back(sphere2);

    RigidBody box;
    box.shapeType = ShapeType::BOX;
    box.position = Vec3(2, 10, 0);
    box.halfExtents = Vec3(0.8f, 0.8f, 0.8f);
    box.restitution = 0.3f;
    box.angularVelocity = Vec3(0.5f, 0.2f, 0.3f);
    box.setMass(1.5f);
    bodies.push_back(box);

    RigidBody box2 = box;
    box2.position = Vec3(-2.5f, 12, 1.5f);
    box2.halfExtents = Vec3(1.2f, 0.6f, 1.2f);
    box2.restitution = 0.4f;
    box2.angularVelocity = Vec3(1.0f, 0, 0.5f);
    box2.setMass(3.0f);
    bodies.push_back(box2);

    fluid.addBlock(Vec3(-3.0f, FLOOR_Y + 0.5f, -3.0f), 10, 5, 10, 0.15f);
}

void SimulationWorld::seedStack() {
    for (int i = 0; i < 8; ++i) {
        RigidBody box;
        box.shapeType = ShapeType::BOX;
        box.position = Vec3(0.0f, 0.5f + i * 1.0f, 0.0f);
        box.halfExtents = Vec3(0.5f, 0.5f, 0.5f);
        box.restitution = 0.05f;
        box.setMass(1.5f);
        bodies.push_back(box);
    }
}

void SimulationWorld::seedDamBreak() {
    RigidBody box;
    box.shapeType = ShapeType::BOX;
    box.position = Vec3(1.5f, 0.5f, 0.0f);
    box.halfExtents = Vec3(0.5f, 0.5f, 0.5f);
    box.restitution = 0.2f;
    box.setMass(2.0f);
    bodies.push_back(box);

    fluid.addBlock(Vec3(-3.0f, 0.2f, -0.5f), 6, 12, 6, 0.16f);
}

void SimulationWorld::reset() {
    bodies.clear();
    previousPositions.clear();
    previousOrientations.clear();
    previousParticlePositions.clear();
    fluid.clear();
    contacts.clear();
    joints.clear();
    dragIndex_ = -1;

    fluid.bounds.min = Vec3(-5.0f, FLOOR_Y, -5.0f);
    fluid.bounds.max = Vec3(5.0f, 20.0f, 5.0f);

    switch (scene_) {
        case Scene::Stack:    seedStack(); break;
        case Scene::DamBreak: seedDamBreak(); break;
        case Scene::Default:  default: seedDefault(); break;
    }
}

void SimulationWorld::spawnRandom(std::mt19937& rng) {
    if (bodies.size() >= 200) return;
    bodies.push_back(makeRandomBody(rng, Vec3(0.0f, 9.0f, 0.0f)));
    previousPositions.push_back(bodies.back().position);
    previousOrientations.push_back(bodies.back().orientation);
}

void SimulationWorld::addFluidBlock(const Vec3& position, int count, float spacing) {
    fluid.addBlock(position, count, count, count, spacing);
    previousParticlePositions.resize(fluid.particles.size());
}

void SimulationWorld::addJointBetweenClosest() {
    if (bodies.size() < 2) return;
    float bestDistance = 0.0f;
    int bestA = -1, bestB = -1;
    for (size_t i = 0; i < bodies.size(); ++i)
        for (size_t j = i + 1; j < bodies.size(); ++j) {
            bool linked = false;
            for (const auto& joint : joints.joints())
                if ((joint.bodyA() == static_cast<int>(i) && joint.bodyB() == static_cast<int>(j)) ||
                    (joint.bodyA() == static_cast<int>(j) && joint.bodyB() == static_cast<int>(i))) {
                    linked = true;
                    break;
                }
            if (linked) continue;
            float distance = (bodies[i].position - bodies[j].position).length();
            if (bestA < 0 || distance < bestDistance) {
                bestDistance = distance;
                bestA = static_cast<int>(i);
                bestB = static_cast<int>(j);
            }
        }
    if (bestA >= 0) joints.add(bestA, bestB, bestDistance);
}

void SimulationWorld::step(float dt) {
    if (dt <= 0.0f) return;

    previousPositions.resize(bodies.size());
    previousOrientations.resize(bodies.size());
    previousParticlePositions.resize(fluid.particles.size());
    for (size_t i = 0; i < bodies.size(); ++i) {
        previousPositions[i] = bodies[i].position;
        previousOrientations[i] = bodies[i].orientation;
    }
    for (size_t i = 0; i < fluid.particles.size(); ++i)
        previousParticlePositions[i] = fluid.particles[i].position;

    // 1. Forces and integration.
    for (size_t i = 0; i < bodies.size(); ++i) {
        RigidBody& body = bodies[i];
        body.applyForce(GRAVITY * body.mass);
        if (static_cast<int>(i) == dragIndex_ && body.isDragging) {
            Vec3 displacement = dragTarget_ - body.position;
            body.applyForce(displacement * dragStiffness - body.velocity * dragDamping);
        }
        body.integrate(dt);
    }

    contacts.beginFrame();

    // 2. Floor contacts. Cached impulses are restored here; the actual
    //    solve happens together with inter-body contacts below.
    std::vector<FloorContactSet> floorContacts(bodies.size());
    for (size_t i = 0; i < bodies.size(); ++i) {
        floorContacts[i].body = &bodies[i];
        floorContacts[i].points = (bodies[i].shapeType == ShapeType::SPHERE)
            ? SphereFloorContacts(bodies[i], FLOOR_Y)
            : BoxFloorContacts(bodies[i], FLOOR_Y);
        for (size_t feature = 0; feature < floorContacts[i].points.size(); ++feature) {
            ContactPoint& c = floorContacts[i].points[feature];
            const ContactCache::Impulses cached =
                contacts.previous(static_cast<int>(i), ContactCache::FLOOR_BODY, static_cast<int>(feature));
            // Restore the accumulated impulse as the solver's starting
            // point. It is deliberately not applied as an immediate
            // velocity impulse: contact ordering can change between frames
            // (clipping output order), which would inject torque.
            c.normalImpulseAccum = cached.normal;
            c.tangentImpulseAccum = cached.tangent;
        }
    }

    // 3. Broadphase -> narrowphase -> inter-body solver.
    float maxExtent = 0.0f;
    for (const auto& body : bodies) {
        float extent = (body.shapeType == ShapeType::SPHERE)
            ? body.radius
            : body.halfExtents.length();
        maxExtent = std::max(maxExtent, extent);
    }
    SpatialHashGrid broadphase(2.0f);
    broadphase.setCellSize(std::max(maxExtent * 2.0f, 1.0f));
    broadphase.build(bodies);
    std::vector<std::pair<int, int>> candidatePairs;
    broadphase.computeCandidatePairs(candidatePairs);

    std::vector<ContactManifold> manifolds;
    for (const auto& pair : candidatePairs) {
        RigidBody& a = bodies[pair.first];
        RigidBody& b = bodies[pair.second];
        ContactManifold m;
        if (a.shapeType == ShapeType::SPHERE && b.shapeType == ShapeType::SPHERE)
            m = SphereSphereContacts(a, b);
        else if (a.shapeType == ShapeType::SPHERE && b.shapeType == ShapeType::BOX)
            m = SphereBoxContacts(a, b);
        else if (a.shapeType == ShapeType::BOX && b.shapeType == ShapeType::SPHERE)
            m = SphereBoxContacts(b, a);
        else if (a.shapeType == ShapeType::BOX && b.shapeType == ShapeType::BOX)
            m = BoxBoxContacts(a, b);
        if (m.points.empty()) continue;
        m.indexA = pair.first;
        m.indexB = pair.second;

        for (size_t feature = 0; feature < m.points.size(); ++feature) {
            ContactPoint& c = m.points[feature];
            const ContactCache::Impulses cached =
                contacts.previous(m.indexA, m.indexB, static_cast<int>(feature));
            c.normalImpulseAccum = cached.normal;
            c.tangentImpulseAccum = cached.tangent;
        }
        manifolds.push_back(m);
    }
    ResolveAllContacts(floorContacts, manifolds, RESTITUTION_THRESHOLD, FRICTION);

    for (const auto& m : manifolds)
        for (size_t feature = 0; feature < m.points.size(); ++feature) {
            const ContactPoint& c = m.points[feature];
            contacts.store(m.indexA, m.indexB, static_cast<int>(feature),
                           c.normalImpulseAccum, c.tangentImpulseAccum);
        }
    for (const auto& set : floorContacts) {
        const int index = static_cast<int>(set.body - bodies.data());
        for (size_t feature = 0; feature < set.points.size(); ++feature) {
            const ContactPoint& c = set.points[feature];
            contacts.store(index, ContactCache::FLOOR_BODY, static_cast<int>(feature),
                           c.normalImpulseAccum, c.tangentImpulseAccum);
        }
    }

    // 4. Distance joints.
    joints.solve(bodies, dt);

    // 5. Resting damping (frame-rate independent) and velocity caps.
    const float damping = std::pow(0.98f, dt * 60.0f);
    for (size_t i = 0; i < bodies.size(); ++i) {
        if (!floorContacts[i].points.empty()) {
            bodies[i].velocity *= damping;
            bodies[i].angularVelocity *= damping;
            if (bodies[i].velocity.length() < 0.05f &&
                bodies[i].angularVelocity.length() < 0.05f) {
                bodies[i].velocity = Vec3(0, 0, 0);
                bodies[i].angularVelocity = Vec3(0, 0, 0);
            }
        }
    }

    // 6. SPH fluid with fixed substeps, then clamp again after coupling.
    const float fluidDt = dt / FLUID_SUBSTEPS;
    for (int step = 0; step < FLUID_SUBSTEPS; ++step)
        fluid.step(fluidDt, GRAVITY, bodies);
    for (auto& body : bodies) clampVelocity(body);
}
