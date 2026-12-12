#include "test_common.h"
#include "physics/Fluid.h"

#include <cmath>

int main() {
    constexpr float h = 1.0f;

    // Poly6 at zero separation and its finite support.
    const float poly6Zero = SPHKernel::Poly6(0.0f, h);
    CHECK_NEAR(poly6Zero, 315.0f / (64.0f * SPH_PI), 1e-4f);
    CHECK_NEAR(SPHKernel::Poly6(h * h, h), 0.0f, 1e-6f);

    // Spiky gradient points back toward the query particle.
    const Vec3 grad = SPHKernel::SpikyGrad(Vec3(0.5f, 0, 0), 0.5f, h);
    CHECK_NEAR(grad.x, -45.0f / SPH_PI * 0.25f / 0.5f * 0.5f, 1e-3f);
    CHECK_NEAR(grad.y, 0.0f, 1e-5f);
    CHECK_NEAR(grad.z, 0.0f, 1e-5f);
    CHECK_NEAR(SPHKernel::SpikyGrad(Vec3(0.5f, 0, 0), 2.0f, h).x, 0.0f, 1e-6f);

    CHECK_NEAR(SPHKernel::ViscosityLaplacian(0.5f, h), 45.0f / SPH_PI * 0.5f, 1e-3f);

    FluidWorld fluid;
    fluid.addBlock(Vec3(0, 0, 0), 2, 3, 4, 0.1f);
    CHECK(fluid.particles.size() == 24);
    CHECK_NEAR(fluid.particles.back().position.x, 0.1f, 1e-6f);
    CHECK_NEAR(fluid.particles.back().position.y, 0.2f, 1e-6f);
    CHECK_NEAR(fluid.particles.back().position.z, 0.3f, 1e-6f);
    fluid.clear();
    CHECK(fluid.particles.empty());

    // Ten substeps of a small pool must stay finite and inside the container.
    fluid.addBlock(Vec3(-0.3f, 0.5f, -0.3f), 3, 3, 3, 0.15f);
    const Vec3 gravity(0, -9.81f, 0);
    std::vector<RigidBody> bodies;
    for (int step = 0; step < 10; ++step) {
        fluid.step(1.0f / 240.0f, gravity, bodies);
        for (const auto& p : fluid.particles) {
            CHECK(std::isfinite(p.position.x));
            CHECK(std::isfinite(p.position.y));
            CHECK(std::isfinite(p.position.z));
            CHECK(p.position.x >= fluid.bounds.min.x - 1e-3f);
            CHECK(p.position.x <= fluid.bounds.max.x + 1e-3f);
            CHECK(p.position.y >= fluid.bounds.min.y - 1e-3f);
            CHECK(p.position.y <= fluid.bounds.max.y + 1e-3f);
        }
    }

    // Coupling against a rigid body must not produce NaNs.
    RigidBody body;
    body.shapeType = ShapeType::SPHERE;
    body.radius = 0.5f;
    body.setMass(1.0f);
    body.position = Vec3(0, 0.75f, 0);
    bodies.push_back(body);
    fluid.step(1.0f / 240.0f, gravity, bodies);
    CHECK(std::isfinite(bodies[0].position.y));
    CHECK(std::isfinite(bodies[0].velocity.y));
    CHECK(std::isfinite(bodies[0].angularVelocity.x));

    return testutil::report("fluid");
}
