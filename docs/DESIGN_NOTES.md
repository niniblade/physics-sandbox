# Design Notes

- **Semi-implicit Euler:** chosen for simplicity and adequate energy behaviour
  at 120 Hz. Quaternion orientation uses the first-order derivative
  `q += 0.5 dt (0, ω) q` followed by normalization.

- **Fixed timestep:** the previous variable `dt` made results frame-rate
  dependent. `SimulationWorld` is now stepped at exactly 1/120 s; the app
  accumulates real frame time and interpolates render state.

- **Damping scaling:** `linearDamping`/`angularDamping` are defined per 1/60 s
  and applied as `pow(damping, dt * 60)` so changing the step rate does not
  change the damping rate. Resting damping is scaled the same way.

- **Combined contact solver:** solving floor contacts and inter-body contacts
  in separate calls let inter-body impulses push lower bodies into the floor
  after ground support was resolved. `ResolveAllContacts` computes restitution
  bias once and iterates both contact sets together.

- **Warm starting:** accumulated impulses are carried across frames and used
  as the solver's starting value. They are deliberately *not* re-applied as
  immediate velocity impulses: clipping can change contact ordering between
  frames, and reapplying at the wrong point injects visible torque. This is a
  conservative warm start, not a full velocity-level warm start.

- **OBB contact generation:** SAT provides the minimum penetration axis. For
  face axes, the incident face is clipped against the reference face
  (Sutherland-Hodgman) to produce a four-point manifold. Edge-edge overlaps
  use a support-point fallback. Vertex-in-box contacts are only added when
  clipping produced nothing, to avoid duplicated points with different depth.

- **Picking:** exact ray–OBB slab test replaces the old bounding-sphere ray
  test, so clicks near empty corners no longer select a box.

- **Fluid–rigid broadphase:** particles are binned into a hash grid and each
  body queries only cells overlapped by its inflated AABB, replacing the old
  O(particles × bodies) loop.

- **Caveats:** no continuous collision detection; stacks still sink slowly
  over many seconds; SPH has no surface tension or explicit buoyancy; a
  distance joint is soft rather than a hard constraint.
