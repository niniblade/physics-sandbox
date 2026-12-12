# 3D Physics Sandbox

A real-time 3D physics sandbox in **C++17**: a rigid-body engine (spheres and oriented boxes) coupled to a 3D SPH fluid, rendered with **raylib** immediate-mode 3D drawing. Math, collision detection, solvers, and fluid dynamics live in a renderer-independent `physics_core` static library; the raylib app is a thin layer on top.

![Eight-box stacking tower](assets/stack.png)

## Key Features

- **Rigid bodies:** spheres and arbitrarily oriented boxes with mass, inverse mass, shape-derived diagonal inertia tensors, quaternion orientation, and per-body restitution.
- **Fixed-step pipeline:** semi-implicit Euler at 120 Hz, frame-time accumulator, and interpolated rendering. Damping and sleep thresholds are step-size independent.
- **Broadphase:** uniform spatial hash (Teschner-style large-prime XOR keys); bodies are inserted into every overlapped AABB cell and candidate pairs are deduplicated by a packed 64-bit key.
- **Narrowphase:** sphere–sphere, sphere–OBB, full 15-axis SAT for OBB–OBB, and **clipping-based face manifolds** (Sutherland–Hodgman) for stable face-face contact, with an edge-edge support-point fallback.
- **Combined impulse solver:** accumulated normal and friction impulses, a velocity-threshold restitution bias computed once per step, Coulomb friction, Baumgarte position correction, and cached impulses carried across frames. Floor and inter-body contacts are iterated together.
- **SPH fluid:** Müller/Charypar/Gross kernels, symmetric pressure term, clamped equation of state, hash-grid neighbor queries, four substeps per step, reflective walls, velocity clamp, and hash-broadphased two-way particle/rigid impulses. Buoyancy and drag emerge from contacts, not explicit forces.
- **Distance joints:** soft constraints between the closest pair of bodies, added/cleared at runtime.
- **Interactive tools:** exact ray–OBB picking, camera-facing spring–damper dragging, orbit camera, body/fluid spawning, reset, and three selectable scenes.
- **Engineering support:** nine headless CTest targets, ASan/UBSan CI, a step-throughput benchmark, MIT license, and `--capture` for generating demo screenshots.

## How It Works (Architecture Walkthrough)

### `CMakeLists.txt`

CMake ≥ 3.16, C++17 required. Builds a `physics_core` static library from `physics/src/Simulation.cpp` with `physics/include` as a public include directory. The `sandbox` executable is added only when pkg-config finds raylib; tests and benchmarks always build, so headless CI needs no GUI library. Warning flags (`/W4` or `-Wall -Wextra -Wpedantic`) apply to all targets.

### `physics/include/math/Vec3.h` and `Quat.h`

`Vec3` provides arithmetic, dot/cross products, lengths, and normalization. `Quat` provides axis-angle construction, Hamilton product, conjugate, normalization, vector rotation as `q v q*`, and a column-major 4×4 matrix writer.

### `physics/include/physics/RigidBody.h`

`ShapeType { SPHERE, BOX }` and `RigidBody` state (linear/angular motion, mass properties, shape, material). Inertia is `(2/5)mr²` for spheres and `(1/12)m(dy²+dz²)` (cyclically) for boxes. `applyForce`/`applyTorque` accumulate acceleration; torque is converted through local-space diagonal inverse inertia. `integrate(dt)` applies `pow(damping, dt·60)`, performs **semi-implicit Euler**, integrates the quaternion with `q += 0.5·dt·(0,ω)·q`, normalizes it, and caps linear/angular speed to reduce tunnelling.

### `physics/include/physics/SpatialHashGrid.h`

World AABBs (exact rotated corners for boxes), a uniform hash grid keyed by primes 73856093/19349663/83492791, insertion into all overlapped cells, and deduplicated `(i, j)` candidate pairs.

### `physics/include/physics/Collision.h`

Contact data, `RayQuery` plus exact `RaycastSphere`/`RaycastOBB` slab tests, floor and shape-specific narrowphase, and solvers. `BoxBoxContacts` runs 15-axis SAT, picks the reference/incident face, clips the incident face, and emits a four-point manifold; vertex-in-box and support-point paths handle edge cases. `ResolveFloorContacts` and `ResolveInterBodyContacts` remain available as standalone solvers. `ResolveAllContacts` computes restitution biases once, iterates floor and inter-body normal/friction impulses together (10 iterations), then splits Baumgarte positional correction by inverse mass.

### `physics/include/physics/Fluid.h`

`FluidParticle`, `ParticleHashGrid` with 3×3×3 and AABB-range neighbor queries, SPH kernels, and `FluidWorld` (mass 1, rest density 1000, gas constant 250, viscosity 2.5, `h = 0.25`). `step()` runs grid rebuild → density/pressure → forces → integration → walls → rigid coupling. Coupling now bins particles and queries only cells overlapped by each body's inflated AABB.

### `physics/include/physics/ContactCache.h`, `Joint.h`

`ContactCache` keeps previous/current impulse maps keyed by `(bodyA, bodyB, feature)`. `DistanceJoint` applies a mass-weighted velocity impulse plus 0.2 position correction; `JointSystem` owns and solves them.

### `physics/include/physics/Simulation.h` and `physics/src/Simulation.cpp`

`SimulationWorld` owns bodies, fluid, contact cache, joints, scene state, and interpolation snapshots. Scenes: `Default` (four bodies + pool), `Stack` (eight-box tower), `DamBreak` (collapsing fluid column). `step(dt)` performs: snapshot → forces/integration → floor contact creation with cached impulses → broadphase/narrowphase → `ResolveAllContacts` → joints → resting damping → four SPH substeps → velocity clamp. Drag state is stored here, so the renderer only forwards mouse input.

### `app/main.cpp`

raylib window (1280×720, 60 FPS target, 45° perspective), orbit camera, input handling, and rendering. The frame loop accumulates `GetFrameTime()` (clamped to 0.1 s), runs up to eight 1/120 s steps, then renders with `alpha = accumulator / FIXED_DT` interpolation. Boxes are drawn as quaternion-transformed triangles plus wireframe edges; particles as small spheres; joints as yellow lines. HUD shows FPS, body/particle/joint counts, and controls. `--scene` and `--capture` CLI flags are parsed here.

### `tests/`, `benchmarks/`, `docs/`, `assets/`, `.github/workflows/ci.yml`

Nine headless CTest executables, a step-throughput benchmark, architecture/design notes, captured demo PNGs, and CI with headless tests, ASan/UBSan, and an app build matrix for raylib 5.5 and 6.2.

## Project Layout

```text
.
├── .github/workflows/ci.yml     # Headless tests, sanitizers, raylib 5.5/6.2 app matrix
├── CMakeLists.txt               # physics_core library, optional app, tests, benchmark
├── LICENSE                      # MIT
├── README.md
├── app/
│   └── main.cpp                 # raylib app: input, fixed-step loop, rendering, CLI
├── physics/
│   ├── include/
│   │   ├── math/{Vec3.h,Quat.h} # Vector/quaternion primitives
│   │   └── physics/
│   │       ├── RigidBody.h      # Body state, inertia, forces, integration
│   │       ├── Collision.h      # Rays, narrowphase, contact solvers
│   │       ├── SpatialHashGrid.h# Rigid-body broadphase and AABBs
│   │       ├── Fluid.h          # SPH and rigid/fluid coupling
│   │       ├── ContactCache.h   # Persisted contact impulses
│   │       ├── Joint.h          # Distance constraints
│   │       └── Simulation.h     # SimulationWorld API and scene enum
│   └── src/Simulation.cpp       # Scene setup and the full per-step pipeline
├── tests/
│   ├── CMakeLists.txt           # Test registration helper
│   ├── test_common.h            # CHECK / CHECK_NEAR assertion harness
│   ├── test_math.cpp            # Vec3 / Quat algebra
│   ├── test_inertia.cpp         # Mass, inertia, force/torque integration
│   ├── test_collision.cpp       # Contacts, SAT clipping, ray-OBB picking
│   ├── test_solver.cpp          # Restitution and friction responses
│   ├── test_spatial_hash.cpp    # Candidate pairs and rotated AABBs
│   ├── test_fluid.cpp           # SPH kernels, stepping, bounds, coupling
│   ├── test_joint.cpp           # Distance joint convergence
│   ├── test_warm_start.cpp      # Contact cache persistence
│   └── test_smoke.cpp           # Deterministic 240-step full-pipeline run
├── benchmarks/benchmark.cpp     # Simulation-step throughput cases
├── docs/
│   ├── ARCHITECTURE.md          # Module boundaries and step pipeline
│   └── DESIGN_NOTES.md          # Rationale and caveats
├── assets/
│   ├── stack.png                # Stacking-tower demo capture
│   └── dam_break.png            # Fluid dam-break demo capture
└── .gitignore                   # CMake trees, binaries, editor/OS clutter
```

## Quick Start

### Prerequisites

- CMake ≥ 3.16 and a C++17 compiler.
- `pkg-config` and, for the interactive app, a raylib development package. Without raylib, CMake still builds `physics_core`, the tests, and the benchmark.
- A raylib-supported desktop display is needed only to run `sandbox`.

Raylib 4.5–6.2 are supported: `MouseWorldRay()` in `app/main.cpp` selects `GetScreenToWorldRay()` on 6.x and `GetMouseRay()` on older releases. Debian provides `libraylib-dev`; Ubuntu does not publish it in apt, so build raylib from source (as CI does) and add its `lib/pkgconfig` directory to `PKG_CONFIG_PATH`. Use `-DBUILD_SHARED_LIBS=ON` when building raylib from source: a static build does not list its X11/GL/ALSA dependencies in `raylib.pc`, so linking `sandbox` fails unless those libraries are supplied manually.

Check detection with `pkg-config --modversion raylib`.

### Build and run

```sh
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build -j
./build/sandbox
```

Scenes and CLI flags:

```sh
./build/sandbox --scene stack
./build/sandbox --scene dam-break
./build/sandbox --help
./build/sandbox --scene stack --capture demo.png --capture-frame 120
```

`build/` is ignored by git. The app has no positional arguments.

### Tests

Tests are headless — no raylib, window, or display required:

```sh
cmake -S . -B build-tests -DCMAKE_BUILD_TYPE=Debug
cmake --build build-tests -j
ctest --test-dir build-tests --output-on-failure
```

All nine tests pass locally, including under ASan/UBSan (configure with
`-DCMAKE_CXX_FLAGS='-fsanitize=address,undefined -fno-omit-frame-pointer -g'`
and matching linker flags).

### Benchmark

```sh
cmake --build build --target benchmark
./build/benchmark
```

## Controls & Usage

| Input | Action |
| --- | --- |
| Left click / hold | Pick the nearest body with an exact sphere/OBB ray test and drag it on a camera-facing plane through its center (spring stiffness 50, damping 10). |
| Right drag | Orbit camera (sensitivity 0.005; pitch clamped to ±1.4 rad). |
| Scroll | Zoom 3–50 units from the camera target. |
| `Space` | Spawn a random sphere or box near `(0, 9, 0)`, up to 200 bodies. |
| `R` | Reset the current scene and clear joints. |
| `F` | Spawn a 5×5×5 fluid block 3 units above the camera target. |
| `J` | Add a distance joint between the closest unconnected pair. |
| `K` | Clear all joints. |

CLI flags: `--scene default|stack|dam-break`, `--capture FILE`, `--capture-frame N`, `--help`.

## Benchmarks

Measured with `./build/benchmark` (Release, GCC 16.2.1, raylib 6.2.0) on an Intel Core Ultra 7 255HX, 20 logical CPUs, Linux. 120 fixed steps at 1/120 s each; single-threaded simulation-step throughput, **not** render FPS.

| Case | Bodies | Particles | ms/step | Steps/s |
| --- | ---: | ---: | ---: | ---: |
| Default | 4 | 500 | 2.40 | 416 |
| 50 bodies | 50 | 500 | 2.45 | 408 |
| 200 bodies | 200 | 500 | 3.68 | 272 |
| 2000 particles | 1 | 2160 | 12.28 | 81 |

## Limitations & Roadmap

**Current limitations**

- No continuous collision detection; speed caps reduce but do not eliminate tunnelling.
- Combined solver still lets deep stacks sink slowly over several seconds; warm starting restores impulse accumulators but does not reapply them as immediate velocity impulses (contact ordering changes would inject torque).
- No warm-started friction across changing contact features; friction impulses are keyed by contact index.
- Distance joints are soft constraints, not hard bilateral constraints.
- SPH has no surface tension, no explicit buoyancy/drag, a clamped equation of state, and simple reflect-and-clamp walls; parameters are scale-sensitive.
- Fluid stepping is the bottleneck at ~2000 particles; the rigid–fluid broadphase helps, but SPH neighbor work dominates.
- No GPU batching; rendering uses raylib immediate-mode calls per particle and body.
- Benchmark covers simulation steps only; no render-time profiling.

**Next steps**

- Hard constraints (sequential impulse joints) and stable warm starting keyed by contact features rather than indices.
- Speculative contacts or swept tests for fast bodies; larger box stacks as a stability regression.
- GPU instancing for particles, and a fixed-capacity particle pool to reduce allocation churn.
- Render-time profiling and a recorded GIF alongside the PNG captures.
