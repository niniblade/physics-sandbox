#include "physics/Simulation.h"

#include <chrono>
#include <cstdio>
#include <random>

namespace {

void runCase(const char* name, Scene scene, size_t targetBodies, int steps,
             bool denseFluid = false) {
    SimulationWorld world(scene);
    std::mt19937 rng(12345);
    while (world.bodies.size() < targetBodies)
        world.spawnRandom(rng);
    if (denseFluid)
        world.fluid.addBlock(Vec3(-2.0f, 0.5f, -2.0f), 12, 12, 12, 0.16f);

    const auto start = std::chrono::steady_clock::now();
    constexpr float dt = 1.0f / 120.0f;
    for (int i = 0; i < steps; ++i)
        world.step(dt);
    const auto end = std::chrono::steady_clock::now();

    const double totalMs =
        std::chrono::duration<double, std::milli>(end - start).count();
    std::printf("%-18s bodies=%3d particles=%4d steps=%4d | %8.1f ms total | %7.3f ms/step | %8.0f steps/s\n",
                name,
                static_cast<int>(world.bodies.size()),
                static_cast<int>(world.fluid.particles.size()),
                steps, totalMs, totalMs / steps, 1000.0 / (totalMs / steps));
}

} // namespace

int main() {
    std::printf("Fixed dt = 1/120 s; warm starting, spatial hash broadphase, 4 fluid substeps.\n");
    runCase("default", Scene::Default, 4, 120);
    runCase("50 bodies", Scene::Default, 50, 120);
    runCase("200 bodies", Scene::Default, 200, 120);

    runCase("2000 particles", Scene::DamBreak, 1, 120, true);

    return 0;
}
