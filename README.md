# 3D Physics Sandbox — short version

C++17 real-time physics sandbox: rigid bodies + SPH fluid.
Rendering/input: **raylib**. Simulation: renderer-independent `physics_core` library.

![Stacking tower](assets/stack.png)

## What is implemented

- Spheres and oriented boxes; quaternion rotation; semi-implicit Euler at 120 Hz.
- Spatial-hash broadphase; sphere/box/OBB narrowphase; 15-axis SAT with clipping-based face manifolds.
- Combined sequential-impulse solver: restitution, friction, Baumgarte correction, cached impulses.
- SPH fluid: Müller kernels, hash-grid neighbors, 4 substeps, two-way impulse coupling with bodies.
- Distance joints, exact ray picking, spring dragging, orbit camera, 3 scenes, `--capture` flag.
- 9 headless tests, ASan/UBSan CI, raylib 5.5/6.2 build matrix, MIT license.

![Dam break](assets/dam_break.png)

## Pipeline

```text
frame dt (clamped 0.1 s)
        |
        v
accumulator -> up to 8 steps of 1/120 s
        |
        v
+--------------------------------+
| forces + integrate            |
| floor contacts (cached)       |
| broadphase -> narrowphase     |
| combined impulse solve (10x)  |
| joints -> damping             |
| fluid x4 substeps             |
+--------------------------------+
        |
        v
interpolate snapshot -> raylib draw
```

## Layout

```text
app/main.cpp              raylib app, input, loop, CLI
physics/include/          math/, physics/ headers
physics/src/Simulation.cpp scene setup + step pipeline
tests/                    9 CTest executables
benchmarks/               step-throughput harness
docs/                     architecture + design notes
assets/                   two demo PNGs
.github/workflows/ci.yml  tests, sanitizers, app matrix
```

## Run

```sh
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build -j
./build/sandbox                      # default
./build/sandbox --scene stack
./build/sandbox --scene dam-break
```

Tests: `ctest --test-dir build --output-on-failure` (no display or raylib needed).

## Controls

- **Left drag** — pick and drag a body
- **Right drag** — orbit; **Scroll** — zoom
- **Space** — spawn; **R** — reset; **F** — add water
- **J** — add joint; **K** — clear joints

## Speed (measured, headless)

| Case | Bodies | Particles | Steps/s |
| --- | ---: | ---: | ---: |
| Default | 4 | 500 | 416 |
| 200 bodies | 200 | 500 | 272 |
| 2000 particles | 1 | 2160 | 81 |

## Limits

- No continuous collision detection; fast bodies can tunnel.
- Deep stacks sink slowly; warm start is conservative.
- `F` has no particle cap; SPH is the main cost above ~2000 particles.
- No surface tension, GPU instancing, or hard constraints.

Full details: [README.md](README.md).
