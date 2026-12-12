# Architecture

## Layers

```
app/main.cpp            raylib window, camera, input, interpolation, HUD
        |  calls world.step(FIXED_DT)
physics_core (static)  physics/src/Simulation.cpp + header-only modules
        |
        +-- Simulation.h/.cpp    scene state and per-step pipeline
        +-- RigidBody.h          body state, inertia, forces, integration
        +-- Collision.h          ray tests, narrowphase, contact solvers
        +-- SpatialHashGrid.h    rigid-body broadphase
        +-- Fluid.h              SPH particles, neighbor grid, coupling
        +-- ContactCache.h       persisted contact impulses
        +-- Joint.h              distance constraints
        +-- math/Vec3.h, Quat.h  vector/quaternion primitives
```

`physics_core` has no raylib or window dependency. Tests and benchmarks link
the same library the interactive app uses.

## Simulation step (`SimulationWorld::step(dt)`)

1. Snapshot positions/orientations/particle positions for render interpolation.
2. Accumulate gravity (and the optional mouse spring), then semi-implicit
   Euler integration with dt-scaled damping and speed caps.
3. Build floor contact sets and restore last frame's accumulated impulses.
4. Rebuild the spatial hash grid (cell size = `max(2 * largest extent, 1)`),
   gather candidate pairs, run shape-specific narrowphase, restore cached
   impulses.
5. `ResolveAllContacts` computes all restitution biases once, iterates floor
   and inter-body normal/friction impulses together (10 iterations), then
   applies Baumgarte position correction with 0.01 slop.
6. Solve distance joints.
7. Apply dt-scaled resting damping and zero velocities below 0.05.
8. Advance SPH with four substeps of `dt/4`; clamp velocities after coupling.

The renderer uses a fixed 120 Hz step with an accumulator (max 8 steps per
frame) and interpolates between the last two snapshots using the leftover
fraction of a step. This decouples simulation speed from display refresh.
