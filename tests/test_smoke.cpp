#include "test_common.h"
#include "physics/Simulation.h"

#include <cmath>
#include <vector>

namespace {

struct SimResult {
    std::vector<Vec3> bodyPositions;
    std::vector<Vec3> particlePositions;
};

SimResult simulate() {
    SimulationWorld world(Scene::Default);
    constexpr float dt = 1.0f / 120.0f;
    for (int step = 0; step < 240; ++step)
        world.step(dt);

    SimResult result;
    for (const auto& body : world.bodies)
        result.bodyPositions.push_back(body.position);
    for (const auto& particle : world.fluid.particles)
        result.particlePositions.push_back(particle.position);
    return result;
}

} // namespace

int main() {
    const SimResult first = simulate();
    const SimResult second = simulate();

    CHECK(first.bodyPositions.size() == 4);
    CHECK(first.particlePositions.size() == 500);
    CHECK(first.bodyPositions.size() == second.bodyPositions.size());
    CHECK(first.particlePositions.size() == second.particlePositions.size());

    for (size_t i = 0; i < first.bodyPositions.size(); ++i) {
        const Vec3& p = first.bodyPositions[i];
        CHECK(std::isfinite(p.x));
        CHECK(std::isfinite(p.y));
        CHECK(std::isfinite(p.z));
        CHECK(p.y > -1.0f);
        CHECK_NEAR(p.x, second.bodyPositions[i].x, 0.0f); // deterministic
        CHECK_NEAR(p.y, second.bodyPositions[i].y, 0.0f);
        CHECK_NEAR(p.z, second.bodyPositions[i].z, 0.0f);
    }

    for (size_t i = 0; i < first.particlePositions.size(); ++i) {
        const Vec3& p = first.particlePositions[i];
        CHECK(std::isfinite(p.x));
        CHECK(std::isfinite(p.y));
        CHECK(std::isfinite(p.z));
        CHECK(p.x >= -5.0f && p.x <= 5.0f);
        CHECK(p.y >= 0.0f && p.y <= 20.0f);
        CHECK(p.z >= -5.0f && p.z <= 5.0f);
        CHECK_NEAR(p.x, second.particlePositions[i].x, 0.0f);
        CHECK_NEAR(p.y, second.particlePositions[i].y, 0.0f);
        CHECK_NEAR(p.z, second.particlePositions[i].z, 0.0f);
    }

    return testutil::report("smoke");
}
