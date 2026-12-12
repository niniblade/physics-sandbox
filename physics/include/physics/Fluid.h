#ifndef FLUID_H
#define FLUID_H

#include "../math/Vec3.h"
#include "RigidBody.h"
#include "Collision.h"   // reuses ComputeInverseEffectiveMass / WorldInverseInertiaTimes
#include "SpatialHashGrid.h" // ComputeWorldAABB for rigid/fluid broadphase
#include <vector>
#include <unordered_map>
#include <cstdint>
#include <cmath>
#include <algorithm>

constexpr float SPH_PI = 3.14159265358979323846f;

// =====================================================================
// A single SPH fluid particle. Deliberately minimal -- no orientation,
// no mass properties beyond what FluidWorld tracks globally, since every
// particle shares the same mass/radius in this simulation.
// =====================================================================
struct FluidParticle {
    Vec3 position;
    Vec3 velocity;
    Vec3 force;             // accumulated this substep (pressure + viscosity + gravity)
    float density  = 0.0f;
    float pressure = 0.0f;
};

// =====================================================================
// Uniform grid specialized for fixed-radius neighbor queries.
//
// This is conceptually the same trick as SpatialHashGrid, but that grid
// is built for "give me candidate collision pairs" (dedup'd, once per
// frame). SPH instead needs "give me everyone within h of this exact
// point," repeatedly, per particle, per substep -- a different enough
// access pattern that it's clearer as its own small class rather than
// bent to fit the rigid-body grid's API.
// =====================================================================
class ParticleHashGrid {
public:
    void build(const std::vector<FluidParticle>& particles, float cellSize_) {
        cellSize = cellSize_;
        cells.clear();
        for (int i = 0; i < (int)particles.size(); i++) {
            cells[CellKeyOf(particles[i].position)].push_back(i);
        }
    }

    // Invokes visit(neighborIndex) for every particle in the 3x3x3 block
    // of cells around `position` -- a superset of anything actually
    // within `cellSize` of position (cheap to compute, caller filters
    // by exact distance).
    template <typename Func>
    void forEachNearby(const Vec3& position, Func&& visit) const {
        int cx = (int)std::floor(position.x / cellSize);
        int cy = (int)std::floor(position.y / cellSize);
        int cz = (int)std::floor(position.z / cellSize);
        for (int x = cx - 1; x <= cx + 1; x++)
            for (int y = cy - 1; y <= cy + 1; y++)
                for (int z = cz - 1; z <= cz + 1; z++) {
                    auto it = cells.find(Key(x, y, z));
                    if (it == cells.end()) continue;
                    for (int idx : it->second) visit(idx);
                }
    }

    // Visit every particle in the cells overlapped by a world-space AABB.
    // Used to avoid the previous O(particles x bodies) coupling loop.
    template <typename Func>
    void forEachInAABB(const AABB& box, Func&& visit) const {
        int minX = (int)std::floor(box.min.x / cellSize);
        int minY = (int)std::floor(box.min.y / cellSize);
        int minZ = (int)std::floor(box.min.z / cellSize);
        int maxX = (int)std::floor(box.max.x / cellSize);
        int maxY = (int)std::floor(box.max.y / cellSize);
        int maxZ = (int)std::floor(box.max.z / cellSize);
        for (int x = minX; x <= maxX; x++)
            for (int y = minY; y <= maxY; y++)
                for (int z = minZ; z <= maxZ; z++) {
                    auto it = cells.find(Key(x, y, z));
                    if (it == cells.end()) continue;
                    for (int idx : it->second) visit(idx);
                }
    }

private:
    float cellSize = 1.0f;
    std::unordered_map<int64_t, std::vector<int>> cells;

    int64_t CellKeyOf(const Vec3& p) const {
        return Key((int)std::floor(p.x / cellSize),
                    (int)std::floor(p.y / cellSize),
                    (int)std::floor(p.z / cellSize));
    }
    static int64_t Key(int x, int y, int z) {
        const int64_t P1 = 73856093, P2 = 19349663, P3 = 83492791;
        return (int64_t(x) * P1) ^ (int64_t(y) * P2) ^ (int64_t(z) * P3);
    }
};

// =====================================================================
// SPH smoothing kernels (Muller, Charypar, Gross 2003).
// =====================================================================
namespace SPHKernel {
    // Density kernel.
    inline float Poly6(float r2, float h) {
        if (r2 >= h * h) return 0.0f;
        float diff = h * h - r2;
        float coeff = 315.0f / (64.0f * SPH_PI * std::pow(h, 9));
        return coeff * diff * diff * diff;
    }
    // Gradient of the pressure kernel. Symmetric (doesn't vanish as
    // r -> 0 the way Poly6's gradient does), which is why pressure
    // forces use this one instead.
    inline Vec3 SpikyGrad(const Vec3& rVec, float r, float h) {
        if (r <= 0.0001f || r >= h) return Vec3(0, 0, 0);
        float coeff = -45.0f / (SPH_PI * std::pow(h, 6));
        float term = (h - r) * (h - r);
        return rVec * (coeff * term / r);
    }
    // Laplacian of the viscosity kernel (scalar).
    inline float ViscosityLaplacian(float r, float h) {
        if (r >= h) return 0.0f;
        return 45.0f / (SPH_PI * std::pow(h, 6)) * (h - r);
    }
}

// Axis-aligned pool container. Particles are kept inside this box.
struct FluidBounds {
    Vec3 min;
    Vec3 max;
};

// =====================================================================
// FluidWorld: owns all particles and runs one full SPH step:
//   neighbor search -> density/pressure -> forces -> integrate ->
//   container walls -> rigid-body coupling.
//
// NOTE ON TUNING: SPH constants are notoriously scale-dependent -- they
// interact with h, dt, and particleMass all at once. The defaults below
// are a reasonable starting point for this scene's scale (bodies ~0.5-1
// units, gravity -9.81), but expect to tune by watching the sim:
//   - Particles exploding outward / jittering violently -> lower
//     gasConstant, or reduce dt (more substeps).
//   - Water looks like stiff clumped blobs instead of flowing/spreading
//     -> raise gasConstant so pressure pushes overlapping particles
//     apart harder.
//   - Water feels like syrup -> lower viscosity.
// =====================================================================
class FluidWorld {
public:
    std::vector<FluidParticle> particles;

    // --- Tunable parameters ---
    float particleMass    = 1.0f;
    float restDensity     = 1000.0f;
    float gasConstant     = 250.0f;   // stiffness: resistance to compression
    float viscosity       = 2.5f;
    float smoothingRadius = 0.25f;    // h
    float particleRadius  = 0.08f;    // visual size + collision radius against rigid bodies
    float wallDamping     = 0.4f;     // fraction of velocity kept (reflected) off container walls
    float maxVelocity     = 10.0f;    // safety clamp so a bad step can't fling particles to infinity

    // Fluid/rigid contact response.
    float bodyRestitution = 0.05f;    // fluid barely bounces off solids
    float bodyDragCoeff   = 0.4f;     // tangential drag against submerged surfaces

    FluidBounds bounds{ Vec3(-4.0f, 0.0f, -4.0f), Vec3(4.0f, 20.0f, 4.0f) };

    // Fills an nx * ny * nz block of particles starting at `corner`,
    // spaced `spacing` apart. Use this both for the initial pool fill
    // and for spawning "splash" bursts at runtime.
    void addBlock(const Vec3& corner, int nx, int ny, int nz, float spacing) {
        particles.reserve(particles.size() + (size_t)nx * ny * nz);
        for (int x = 0; x < nx; x++)
            for (int y = 0; y < ny; y++)
                for (int z = 0; z < nz; z++) {
                    FluidParticle p;
                    p.position = corner + Vec3(x * spacing, y * spacing, z * spacing);
                    particles.push_back(p);
                }
    }

    void clear() { particles.clear(); }

    // Advances the fluid (and applies reaction forces to `bodies`) by dt.
    // Call this once per substep -- see main.cpp for the substep loop.
    void step(float dt, const Vec3& gravity, std::vector<RigidBody>& bodies) {
        if (particles.empty()) return;

        grid.build(particles, smoothingRadius);
        computeDensityPressure();
        computeForces(gravity);
        integrate(dt);
        resolveContainerBounds();
        resolveRigidBodyCoupling(bodies);
    }

private:
    ParticleHashGrid grid;

    void computeDensityPressure() {
        float h = smoothingRadius;
        for (int i = 0; i < (int)particles.size(); i++) {
            float density = 0.0f;
            Vec3 pi = particles[i].position;
            grid.forEachNearby(pi, [&](int j) {
                Vec3 diff = pi - particles[j].position;
                density += particleMass * SPHKernel::Poly6(diff.lengthSquared(), h);
            });
            particles[i].density = std::max(density, 0.0001f);
            // Clamped equation of state: negative pressure (attraction)
            // would make the fluid clump into unstable blobs, so floor
            // it at zero -- only compression pushes back.
            particles[i].pressure = std::max(gasConstant * (particles[i].density - restDensity), 0.0f);
        }
    }

    void computeForces(const Vec3& gravity) {
        float h = smoothingRadius;
        for (int i = 0; i < (int)particles.size(); i++) {
            Vec3 pi = particles[i].position;
            Vec3 vi = particles[i].velocity;
            Vec3 pressureForce(0, 0, 0);
            Vec3 viscosityForce(0, 0, 0);

            grid.forEachNearby(pi, [&](int j) {
                if (j == i) return;
                Vec3 diff = pi - particles[j].position;
                float r = diff.length();
                if (r >= h || r < 0.0001f) return;

                // Symmetric pressure term (Pi + Pj)/2 avoids the
                // asymmetric forces you'd get using each particle's own
                // pressure alone, which is what keeps this stable.
                float pTerm = (particles[i].pressure + particles[j].pressure) / (2.0f * particles[j].density);
                pressureForce -= SPHKernel::SpikyGrad(diff, r, h) * (particleMass * pTerm);

                Vec3 velDiff = particles[j].velocity - vi;
                viscosityForce += velDiff * (particleMass / particles[j].density * SPHKernel::ViscosityLaplacian(r, h));
            });
            viscosityForce *= viscosity;

            particles[i].force = pressureForce + viscosityForce + gravity * particles[i].density;
        }
    }

    void integrate(float dt) {
        for (auto& p : particles) {
            Vec3 accel = p.force / std::max(p.density, 0.0001f);
            p.velocity += accel * dt;

            float speed = p.velocity.length();
            if (speed > maxVelocity) p.velocity *= (maxVelocity / speed);

            p.position += p.velocity * dt;
        }
    }

    // Simple reflect-and-clamp boundary handling against the pool walls.
    void resolveContainerBounds() {
        for (auto& p : particles) {
            if (p.position.x < bounds.min.x + particleRadius) { p.position.x = bounds.min.x + particleRadius; p.velocity.x *= -wallDamping; }
            if (p.position.x > bounds.max.x - particleRadius) { p.position.x = bounds.max.x - particleRadius; p.velocity.x *= -wallDamping; }
            if (p.position.y < bounds.min.y + particleRadius) { p.position.y = bounds.min.y + particleRadius; p.velocity.y *= -wallDamping; }
            if (p.position.y > bounds.max.y - particleRadius) { p.position.y = bounds.max.y - particleRadius; p.velocity.y *= -wallDamping; }
            if (p.position.z < bounds.min.z + particleRadius) { p.position.z = bounds.min.z + particleRadius; p.velocity.z *= -wallDamping; }
            if (p.position.z > bounds.max.z - particleRadius) { p.position.z = bounds.max.z - particleRadius; p.velocity.z *= -wallDamping; }
        }
    }

    // Particle-vs-rigid-body contact test. Mirrors the shape-specific
    // logic in Collision.h's SphereSphereContacts/SphereBoxContacts, just
    // specialized for a point-ish particle instead of a full RigidBody.
    static bool ParticleVsBody(const FluidParticle& p, float pRadius, const RigidBody& body,
                                Vec3& outNormal, Vec3& outPoint, float& outPenetration) {
        if (body.shapeType == ShapeType::SPHERE) {
            Vec3 delta = p.position - body.position;
            float distSq = delta.lengthSquared();
            float radiusSum = pRadius + body.radius;
            if (distSq >= radiusSum * radiusSum || distSq < 1e-8f) return false;
            float dist = std::sqrt(distSq);
            outNormal = delta / dist;
            outPoint = body.position + outNormal * body.radius;
            outPenetration = radiusSum - dist;
            return true;
        }

        // BOX
        Vec3 localCenter = body.orientation.conjugate().rotate(p.position - body.position);
        Vec3 half = body.halfExtents;
        Vec3 closestLocal(
            std::clamp(localCenter.x, -half.x, half.x),
            std::clamp(localCenter.y, -half.y, half.y),
            std::clamp(localCenter.z, -half.z, half.z)
        );
        Vec3 closestWorld = body.position + body.orientation.rotate(closestLocal);
        Vec3 delta = p.position - closestWorld;
        float distSq = delta.lengthSquared();

        if (distSq >= pRadius * pRadius) return false; // outside and not close enough to the surface

        float dist = std::sqrt(distSq);
        if (dist < 1e-5f) {
            // Particle center lies essentially on/inside the surface
            // (closestLocal == localCenter): push out along whichever
            // face is shallowest, same idea as PointInsideOBB.
            float dx = half.x - std::abs(localCenter.x);
            float dy = half.y - std::abs(localCenter.y);
            float dz = half.z - std::abs(localCenter.z);
            Vec3 localNormal;
            if (dx <= dy && dx <= dz)      localNormal = Vec3(localCenter.x < 0.0f ? -1.0f : 1.0f, 0, 0);
            else if (dy <= dz)             localNormal = Vec3(0, localCenter.y < 0.0f ? -1.0f : 1.0f, 0);
            else                           localNormal = Vec3(0, 0, localCenter.z < 0.0f ? -1.0f : 1.0f);
            outNormal = body.orientation.rotate(localNormal);
            outPenetration = pRadius;
        } else {
            outNormal = delta / dist;
            outPenetration = pRadius - dist;
        }
        outPoint = closestWorld;
        return true;
    }

    // Impulse-based particle/rigid-body contact resolution. Buoyancy and
    // drag aren't modeled explicitly -- they emerge from many of these
    // tiny impulses. A separate hash grid over particles restricts the
    // search to cells overlapped by each body's AABB, replacing the old
    // O(particles x bodies) loop.
    void resolveRigidBodyCoupling(std::vector<RigidBody>& bodies) {
        if (bodies.empty() || particles.empty()) return;
        const float particleInvMass = (particleMass > 0.0001f) ? 1.0f / particleMass : 0.0f;

        float maxExtent = 0.0f;
        for (const auto& body : bodies) {
            const float extent = (body.shapeType == ShapeType::SPHERE)
                ? body.radius
                : body.halfExtents.length();
            maxExtent = std::max(maxExtent, extent);
        }
        ParticleHashGrid bodyGrid;
        bodyGrid.build(particles, std::max(2.0f * maxExtent, smoothingRadius));

        // Per-body generation stamps deduplicate particles that appear in
        // several overlapped cells without allocating a set each time.
        std::vector<int> visited(particles.size(), 0);
        int generation = 0;

        for (auto& body : bodies) {
            ++generation;
            AABB box = ComputeWorldAABB(body);
            const Vec3 margin(particleRadius, particleRadius, particleRadius);
            box.min -= margin;
            box.max += margin;

            bodyGrid.forEachInAABB(box, [&](int index) {
                if (visited[index] == generation) return;
                visited[index] = generation;
                FluidParticle& p = particles[index];

                Vec3 normal, contactPoint;
                float penetration;
                if (!ParticleVsBody(p, particleRadius, body, normal, contactPoint, penetration))
                    return;

                Vec3 r = contactPoint - body.position;
                Vec3 bodyVelAtPoint = body.velocity + body.angularVelocity.cross(r);
                Vec3 relVel = p.velocity - bodyVelAtPoint;
                float vn = relVel.dot(normal);
                if (vn >= 0.0f) return; // already separating

                float invEffMass = particleInvMass + ComputeInverseEffectiveMass(body, r, normal);
                if (invEffMass < 0.0001f) return;

                float j = -(1.0f + bodyRestitution) * vn / invEffMass;
                j = std::max(j, 0.0f);
                Vec3 impulse = normal * j;

                p.velocity += impulse * particleInvMass;
                body.velocity -= impulse * body.inverseMass;
                body.angularVelocity -= WorldInverseInertiaTimes(body, r.cross(impulse));

                Vec3 tangentVel = relVel - normal * vn;
                float vt = tangentVel.length();
                if (vt > 0.0001f) {
                    Vec3 tangentDir = tangentVel / vt;
                    float invEffMassT = particleInvMass + ComputeInverseEffectiveMass(body, r, tangentDir);
                    if (invEffMassT >= 0.0001f) {
                        float jt = std::clamp(-vt / invEffMassT, -bodyDragCoeff * j, bodyDragCoeff * j);
                        Vec3 impulseT = tangentDir * jt;
                        p.velocity += impulseT * particleInvMass;
                        body.velocity -= impulseT * body.inverseMass;
                        body.angularVelocity -= WorldInverseInertiaTimes(body, r.cross(impulseT));
                    }
                }

                // Only the particle is position-corrected; rigid-body
                // penetration belongs to the rigid contact solvers.
                p.position += normal * penetration;
            });
        }
    }
};

#endif