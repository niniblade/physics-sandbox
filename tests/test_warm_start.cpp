#include "test_common.h"
#include "physics/ContactCache.h"
#include "physics/Simulation.h"

int main() {
    ContactCache cache;
    cache.beginFrame();
    cache.store(0, 1, 0, 3.0f, 1.0f);
    CHECK_NEAR(cache.previous(0, 1, 0).normal, 0.0f, 1e-6f);

    cache.beginFrame(); // stored impulses become the previous frame's data
    CHECK_NEAR(cache.previous(0, 1, 0).normal, 3.0f, 1e-6f);
    CHECK_NEAR(cache.previous(0, 1, 0).tangent, 1.0f, 1e-6f);
    CHECK_NEAR(cache.previous(0, 2, 0).normal, 0.0f, 1e-6f);

    cache.clear();
    CHECK_NEAR(cache.previous(0, 1, 0).normal, 0.0f, 1e-6f);

    // A real stacked scene must populate the floor cache with impulses.
    SimulationWorld world(Scene::Stack);
    const float dt = 1.0f / 120.0f;
    world.step(dt);
    world.step(dt);
    const ContactCache::Impulses restored =
        world.contacts.previous(0, ContactCache::FLOOR_BODY, 0);
    CHECK(restored.normal > 0.0f);

    world.addJointBetweenClosest();
    CHECK(world.joints.size() == 1);
    world.clearJoints();
    CHECK(world.joints.size() == 0);

    return testutil::report("warm_start");
}
