# 3D Physics Sandbox

A real-time 3D physics sandbox in **C++17**: a rigid-body engine (spheres and oriented boxes) coupled to a 3D SPH fluid, rendered with **raylib** immediate-mode 3D drawing. Math, collision detection, solvers, and fluid dynamics are implemented in header-only modules with no external physics or math library.

## Key Features

- **Rigid bodies:** spheres and arbitrarily oriented boxes with mass, inverse mass, shape-derived diagonal inertia tensors, quaternion orientation, and per-body restitution.
- **Deterministic-by-construction pipeline:** forces → semi-implicit Euler integration → floor contacts → spatial-hash broadphase → narrowphase → sequential-impulse solve → position correction → sleep/damping.
- **Broadphase:** uniform spatial hash (Teschner-style large-prime XOR keys); bodies are inserted into every overlapped AABB cell and candidate pairs are deduplicated by a packed 64-bit key. Cell size is recomputed each frame from the largest body extent.
- **Narrowphase:** sphere–sphere, sphere–OBB (closest point in box-local space), full **15-axis SAT** for OBB–OBB with normalized edge axes, plus floor contacts from sphere bottoms and the eight rotated box corners.
- **Constraint/collision solver:** sequential impulses with accumulated normal and friction impulses, a velocity-threshold restitution bias, Coulomb friction clamped against the normal impulse, and Baumgarte positional correction with penetration slop. Six solver iterations for floor contacts, eight for body–body contacts.
- **SPH fluid:** Müller/Charypar/Gross kernels (poly6 density, spiky pressure gradient, viscosity Laplacian), symmetric pressure term, clamped equation of state, hash-grid neighbor queries, four substeps per rendered frame, reflective container walls, and a velocity safety clamp.
- **Two-way fluid/rigid coupling:** particle–body impulses with restitution and tangential drag. Buoyancy and viscous resistance are not modeled explicitly; they emerge from accumulated particle contacts.
- **Interactive tools:** ray picking against bodies, a camera-facing drag plane with a spring–damper mouse joint, orbit camera with clamped pitch and zoom, body spawning, scene reset, and runtime fluid-block spawning.
- **Rendering:** oriented boxes drawn as quaternion-transformed triangles plus wireframe edges, fluid particles as spheres, translucent floor plane, grid, fluid bounds wireframe, drag target/line, FPS and entity counters.

## How It Works (Architecture Walkthrough)

### `CMakeLists.txt`

Build definition only: CMake ≥ 3.16, project `PhysicsSandbox` v1.0, C++17 required. It finds `PkgConfig`, requires a `raylib` pkg-config module, and produces one executable target, `sandbox`, compiled **only** from `src/main.cpp`. raylib include directories, link libraries, and `RAYLIB_CFLAGS_OTHER` come from pkg-config. `src/main2.cpp` is not compiled by this target.

### `src/math/Vec3.h`

Plain `float x, y, z` vector: addition/subtraction/unary negation, scalar multiply/divide, compound assignment, dot product, cross product, length/lengthSquared, and normalized copies/in-place normalization. A free `float * Vec3` operator is provided.

### `src/math/Quat.h`

`float w, x, y, z` quaternion: identity constructor, axis-angle construction, Hamilton product, conjugate, normalization, vector rotation as `q * (0,v) * q*`, and a column-major 4×4 rotation-matrix writer (`toMatrix`, unused by the current render path).

### `src/physics/RigidBody.h`

Defines `ShapeType { SPHERE, BOX }` and the `RigidBody` state: linear position/velocity/acceleration, quaternion orientation plus angular velocity/acceleration, mass properties, shape dimensions, material damping/restitution, and an `isDragging` flag.

- `setMass()` recomputes inverse mass and inertia. `computeInertiaTensor()` uses `I = (2/5)mr²` for spheres and `(1/12)m(dy²+dz²)` (cyclically) for boxes; zero mass produces zero inverse inertia (static-like bodies).
- `applyForce()` accumulates linear acceleration; `applyTorque()` rotates world torque into body space, scales by the diagonal inverse inertia, and rotates the angular acceleration back to world space. `applyForceAtPoint()` adds `r × F`.
- `integrate(dt)` applies `0.999` linear/angular damping, then performs **semi-implicit (symplectic) Euler** (`v += a·dt`, then `x += v·dt`), integrates the quaternion with `q += 0.5·dt·(0,ω)·q` and normalizes it, then clears accumulated forces/torques.
- `getWorldInverseInertia()` is an unused placeholder; the correct local-space transform is performed in `applyTorque()` and in `WorldInverseInertiaTimes()` in `Collision.h`.

### `src/physics/SpatialHashGrid.h`

Rigid-body broadphase. `ComputeWorldAABB()` returns the exact sphere AABB or the min/max of the eight rotated box corners. `build()` clears and reinserts each body index into all grid cells its AABB overlaps; `computeCandidatePairs()` walks every cell bucket and emits sorted `(i, j)` pairs, deduplicated through an `unordered_set<uint64_t>` keyed by `(i << 32) | j`. Cell coordinates are hashed with primes 73856093, 19349663, and 83492791 XOR-combined into an `int64_t` key. This is a broadphase only: narrowphase still runs the exact tests.

### `src/physics/Collision.h`

Contact data, narrowphase, and solvers.

- `ContactPoint` stores position, penetration, accumulated normal/friction impulses, and a restitution bias; `ContactManifold` stores the two bodies, a normal from A to B, and its contact points.
- `WorldInverseInertiaTimes()` rotates a vector into local space, applies the diagonal inverse inertia, and rotates back. `ComputeInverseEffectiveMass()` computes `1/m_eff = invMass + ((I⁻¹(r × d)) × r) · d`.
- Floor detection: `SphereFloorContacts()` tests `position.y - radius`; `BoxFloorContacts()` transforms all eight corners to world space and emits one contact per corner below the floor. `ResolveFloorContacts()` first applies a Baumgarte lift (`slop = 0.01`, factor `0.2`) based on max penetration, sets the restitution bias when approach speed exceeds `0.5`, then runs six iterations of normal and friction impulses with `friction = 0.3`.
- Narrowphase: `SphereSphereContacts()`, `SphereBoxContacts()` (clamped closest point), `PointInsideOBB()` (shallowest-face penetration), and `BoxBoxContacts()`. The box–box test checks three face axes of each box and nine normalized cross-product axes (with an epsilon for parallel edges), tracks the least-penetrating axis, then creates contacts from all vertices of each box found inside the other; an edge-edge case with no penetrating vertices falls back to a single midpoint of the deepest support vertices along the normal.
- `ResolveInterBodyContacts()` precomputes restitution bias using `min(restitutionA, restitutionB)`, then runs eight iterations of normal and friction impulses, followed by a slop/Baumgarte position split proportional to inverse masses.

### `src/physics/Fluid.h`

SPH fluid implementation.

- `FluidParticle` holds position, velocity, accumulated force, density, and pressure. `ParticleHashGrid` bins particles by cell and visits the 3×3×3 cell neighborhood for radius queries (callers filter by exact distance).
- `SPHKernel::Poly6`, `SpikyGrad`, and `ViscosityLaplacian` implement the standard Müller et al. kernels.
- `FluidWorld` owns tunable constants (`particleMass = 1`, `restDensity = 1000`, `gasConstant = 250`, `viscosity = 2.5`, `h = 0.25`, particle radius `0.08`, wall damping `0.4`, `maxVelocity = 10`, body restitution `0.05`, drag coefficient `0.4`) and an axis-aligned `FluidBounds` box. `addBlock()` creates an nx×ny×nz lattice; `clear()` empties it.
- `step(dt, gravity, bodies)` runs, in order: rebuild neighbor grid → density/pressure → forces → integration → container walls → rigid-body coupling. Pressure uses the symmetric `(Pᵢ+Pⱼ)/(2ρⱼ)` term and is floored at zero to prevent attraction/clumping; integration is semi-implicit with a speed clamp; bounds use reflect-and-clamp on each axis. `ParticleVsBody()` mirrors the rigid narrowphase for a point-like particle, and `resolveRigidBodyCoupling()` applies normal and tangential impulses to both particle and body (reusing `ComputeInverseEffectiveMass()` and `WorldInverseInertiaTimes()` from `Collision.h`). It corrects only the particle's position, leaving body penetration handling to the rigid solvers.

### `src/main.cpp`

Application and simulation loop:

1. Opens a 1280×720 window (`"3D Physics Sandbox + Fluid"`), targets 60 FPS, and creates a 45° perspective camera. Four initial bodies (two spheres, two boxes) and a 10×5×10 fluid block are seeded.
2. Each frame `dt = GetFrameTime()` is used directly, clamped only to a 0.1 s maximum. There is no fixed-timestep accumulator or interpolation.
3. Camera position is recomputed from spherical coordinates (distance, yaw, pitch), then input is processed: `Space`, `R`, `F`, mouse picking, and drag-target projection onto a plane perpendicular to the camera forward direction through the body center.
4. Rigid update: gravity and the optional mouse spring are applied, bodies integrate, floor contacts are resolved, the broadphase grid is rebuilt with `cellSize = max(2·maxExtent, 1.0)`, candidate pairs are dispatched to the shape-specific narrowphase, and inter-body contacts are solved.
5. Bodies in floor contact are damped by `0.98` and snapped to rest below a 0.05 speed threshold.
6. The fluid advances four substeps of `dt/4` per rendered frame.
7. Rendering uses `BeginDrawing`/`BeginMode3D`: grid, translucent plane, fluid particles (radius `0.04`), fluid bounds wireframe, rigid bodies, drag target/line, then FPS and `Bodies / Particles` counters and the control hint in 2D HUD space.

### `src/main2.cpp`

An earlier, pre-SPH copy of `main.cpp` with the same picking, solver, and camera code and extra inline bug-fix commentary. It is not referenced by CMake and has no effect on the built program.

## Project Layout

```text
.
├── CMakeLists.txt               # Build script: C++17, pkg-config raylib, `sandbox` target
├── src/
│   ├── main.cpp                 # Application, input, frame loop, scene setup, rendering
│   ├── main2.cpp                # Unused earlier revision of main.cpp (no fluid)
│   ├── math/
│   │   ├── Vec3.h               # 3-component vector arithmetic
│   │   └── Quat.h               # Quaternion algebra and vector rotation
│   └── physics/
│       ├── RigidBody.h          # Body state, mass/inertia, forces, integration
│       ├── Collision.h          # Contact generation and sequential-impulse solvers
│       ├── SpatialHashGrid.h    # Rigid-body broadphase and AABB computation
│       └── Fluid.h              # SPH kernels, neighbor grid, FluidWorld, rigid coupling
└── .gitignore                   # Excludes CMake trees, build outputs, editor/OS clutter
```

## Quick Start

### Prerequisites

- CMake ≥ 3.16 and a C++17 compiler (GCC/Clang).
- `pkg-config` and a raylib development package that exports a `raylib` pkg-config module.
- A graphics-capable desktop environment supported by raylib (the code uses the desktop `InitWindow` path).

**Version caveat:** the source calls `GetMouseRay()` (the raylib 4/5 API). raylib 6.x renamed it to `GetScreenToWorldRay()`. Either install raylib ≤ 5.x, or apply the one-line rename described under [Limitations & Roadmap](#limitations--roadmap). Raylib 6.2.0 was the version available in the development environment while writing this document.

Check detection:

```sh
pkg-config --modversion raylib
```

On Debian/Ubuntu the usual package is `libraylib-dev`; on other systems install raylib from your package manager or from source and ensure `pkg-config` can find it.

### Build and run

```sh
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build -j
./build/sandbox
```

`build/` is ignored by git. To verify from a clean tree, delete it and rerun the configure/build commands above. The produced binary is `build/sandbox`; there are no CLI arguments.

## Controls & Usage

| Input | Action |
| --- | --- |
| Left click / hold | Pick the nearest body along the mouse ray and drag it on a camera-facing plane through its center via a spring (`stiffness = 50`, `damping = 10`). |
| Right drag | Orbit the camera (yaw/pitch sensitivity `0.005`; pitch clamped to ±1.4 rad). |
| Scroll | Zoom from 3 to 50 units from the camera target. |
| `Space` | Spawn a randomly sized sphere or box near `(0, 9, 0)`, up to 200 bodies. |
| `R` | Reset bodies and fluid to the initial four-body scene and the 10×5×10 water block. |
| `F` | Spawn a 5×5×5 fluid block 3 units above the camera target (spacing `0.12`). |

The HUD shows FPS, current body and particle counts, and the control hint. No command-line flags are parsed; `main()` takes no arguments.

## Limitations & Roadmap

**Known build issue.** With raylib 6.x the checked-in source fails to compile: `GetMouseRay` no longer exists. The verified fix is a rename in both source files (`src/main2.cpp` is not built, but keeping it consistent avoids confusion):

```sh
sed -i 's/GetMouseRay(/GetScreenToWorldRay(/g' src/main.cpp src/main2.cpp
cmake --build build -j
```

This rename was compile-tested against raylib 6.2.0; no other source changes were required. The source is otherwise unmodified.

**Current limitations**

- Variable `dt` ties simulation behavior to frame rate; rigid bodies have no fixed timestep, accumulator, or interpolation. Only the 0.1 s clamp guards against large steps.
- No warm starting: contact impulses are stored per-frame in freshly created `ContactPoint` objects, so stacking can jitter or sink under load.
- Discrete collision detection only; fast-moving bodies can tunnel. Box–box contact generation uses penetrating vertices plus a single edge-edge fallback, which can under-sample face contacts during large rotations.
- Box picking uses a bounding sphere (`halfExtents.length()`), not an exact ray–OBB test, so clicks on empty corners can select a box. The mouse joint is a soft spring, not a hard constraint.
- Fluid–rigid interaction is an O(particles × bodies) loop with no broadphase; particle neighbor queries are the only spatial acceleration used for SPH.
- SPH is scale-sensitive and has no surface tension or explicit viscosity beyond the kernel term; negative pressure is clamped away, so free-surface cohesion is limited. Walls are simple reflect-and-clamp planes.
- No soft bodies, permanent joints/constraints, kinematic bodies, or general mesh colliders.
- `CMakeLists.txt` takes `RAYLIB_LIBRARIES` from pkg-config but does not add `RAYLIB_LIBRARY_DIRS`; non-standard raylib install prefixes may need explicit linker paths.
- `src/main2.cpp` is dead duplicate code. There are no automated tests, benchmarks, or CI configuration in the repository.

**Realistic next steps**

- Pin a supported raylib version (or migrate to the 6.x API) so a clean checkout builds without manual edits.
- Introduce a fixed-timestep accumulator with render interpolation and carry accumulated impulses across frames (warm starting).
- Replace O(N·M) fluid–body checks with a broadphase and add exact ray–OBB picking; expand box–box contact generation to a clipping-based manifold.
- Add a general constraint/joint system and continuous collision detection for fast bodies.
- Add regression tests (solver determinism, SAT cases, SPH stability), CI, and remove the unused `main2.cpp`.
