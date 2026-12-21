<div align="center">

# Development Roadmap

**Engineering milestones for `CustomPhysicsEngine` &amp; `Physics Studio` — tracking Phases 1–15, Production Evolution Stages 0–7, and Phase 16 (3D).**

[Back to README](../README.md) · [Architecture](architecture.md) · [Physics & Math](physics-concepts.md) · [Styled HTML Docs](html/roadmap.html)

</div>

---

## Progress Summary

| Track | Scope | Status |
|---|---|---|
| **Phases 1–15** | Core C++20 2D math, 8 colliders, BVH, 2×2 LCP solver, CCD, 7 joints, queries, soft bodies | **Completed** |
| **Stages 0–5** | Standalone packaging, kinematic/static bodies, events, Chain/BVH/`PreSolve`, fluids/rockets, JSON &amp; replay | **Completed** |
| **Stage 6** | 4-Zone Dark Studio Workbench UI modernization (menus, tabs, gizmos, outliner, undo/redo, snap, manual) | **Completed** |
| **Stage 7** | Soft-body edge-capsule &amp; ring stabilization, two-sided chain fix, collidable joint links &amp; snap recoil | **Completed** |
| **Phase 16** | 3D Math (`Vector3`, Quaternions), 3D Inertia, GJK/EPA &amp; 3D Viewport | **Planned** |

---

## Core 2D Engine Milestones (Phases 1–15)

<details>
<summary><strong>Phases 1–11 — Math, Rigid Bodies, Collisions, Restitution, Friction &amp; Damping</strong> (Completed)</summary>

- [x] **Phase 1:** C++20 CMake + Ninja + MSYS2 UCRT64 project setup and SDL2 integration.
- [x] **Phase 2:** `Vector2` math foundation (arithmetic, dot/cross, magnitude, safe normalization) + `Vector2Tests`.
- [x] **Phase 3:** `RigidBody` mass/inertia, force/torque integration, semi-implicit Euler + `RigidBodyTests`.
- [x] **Phase 4:** `PhysicsWorld` fixed-timestep accumulator loop, gravity, planes + `PhysicsWorldTests`.
- [x] **Phase 5–7:** `CircleCollider`, `PlaneCollider`, impulse resolution, and validated `[0, 1]` restitution.
- [x] **Phase 8:** `Material` class with static/dynamic Coulomb friction invariants + `MaterialTests`.
- [x] **Phase 9–11:** Rotational impulses, solid-disk inertia, bounded arenas, exponential damping, rolling resistance + `RotationalPhysicsTests`.

</details>

- [x] **Phase 12 — Persistent Sequential Impulse Solver &amp; CCD:** `Contact`, `contactCache` (`featureId` warm starting), 2-point clipped manifolds, 1D Sweep-and-Prune `BroadPhase`, Conservative Advancement TOI CCD (`setBullet`), and `ContactSolverTests`.
- [x] **Phase 13 — Multi-Shape Colliders &amp; Composite Shapes:** `AABBCollider`, `OBBCollider`, `PolygonCollider` (`N-Gon`), `CapsuleCollider`, composite `CompoundCollider` with parallel-axis inertia, and unified SAT / capsule / Voronoi narrow phase.
- [x] **Phase 13B — Diagnostics &amp; Island Sleeping:** `PhysicsDiagnostics` energy/momentum verification, `StepStats` telemetry, rest hysteresis, Union-Find island sleeping, and multi-hop wake propagation.
- [x] **Phase 14 — Decoupled Rendering &amp; Interactive Sandbox:** RAII SDL2 `Renderer`, debug overlays (BVH, velocities, CoM, contacts, sleep tint), cursor drag tether, and preset scenes.
- [x] **Phase 15 — Bilateral Constraints, Spatial Queries, Filtering &amp; Soft Bodies:** All 7 joints (`Distance`, `Revolute`, `Weld`, `Prismatic`, `Pulley`, `Gear`, `Wheel`) + `JointTests`; BVH `raycast`, `raycastAll`, `queryAABB`, `queryPoint`, `queryShape`; `CollisionFilter` &amp; `setSensor` events; Verlet/PBD `SoftBody`.

---

## Production Evolution Milestones (Stages 0–7)

- [x] **Stage 0 — Standalone Distribution Packager:** GUI-only Release build + single-file EXE &amp; ZIP packager ([`scripts/package_release.ps1`](../scripts/package_release.ps1)) with `-ToDesktop` deployment.
- [x] **Stage 1 — Body Types, Collision Events &amp; Joint Breakage:** `Static` / `Kinematic` / `Dynamic` switching preserving `dynamicMass`, `CollisionEvent` `Begin`/`Stay`/`End` lifecycles, and `maxForce`/`maxTorque` breakage thresholds.
- [x] **Stage 2A — Chain Terrain &amp; 2×2 Block LCP Solver:** `ChainCollider` with Voronoi ghost-vertex smoothing (`makeArc`, closed loops) and `ContactSolver::solveNormalImpulsePair` active-set $2\times 2$ Delassus solver.
- [x] **Stage 2B — Dynamic AABB Tree BVH &amp; `PreSolve` Hooks:** SAH-balanced AVL `DynamicAABBTree` (`0.1 m` fat margin, `4×` velocity lead, slab raycasts) and `PreSolveCallback` (`tangentSpeed` conveyors, one-way filtering, overrides).
- [x] **Stage 3 — Fluids, Buoyancy, Thrusters &amp; Camera Navigation:** `FluidVolume` Archimedes buoyancy &amp; drag, `BodyThruster` gimbaled rockets, BVH `applyExplosion`, cursor-anchored zoom, and infinite world pan.
- [x] **Stage 4 — JSON Persistence &amp; Snapshot/Rewind:** Dependency-free `SceneSerializer` round-trip JSON I/O across all 8 colliders, 7 joints, soft bodies, fluids, thrusters, and surface tags.
- [x] **Stage 5 — Telemetry Oscilloscope &amp; Replay Scrubber:** `SimulationRecorder` (180 energy samples + 600 replay frames), live `KE`/`E` plot, and replay transport bar.
- [x] **Stage 6 — Modern 4-Zone Studio Workbench UI:**
  - [x] 4-zone dark workstation chrome with collapsible docks and 12 vector toolbar icons (`Drag`, `Move G`, `Rotate R`, `Scale S`, `Inspect`, `Spawn`, `Launch`, `BuildJoint`, `Measure`, `Blast`, `Vortex`, `Repel`).
  - [x] Multi-scene workspace tabs with dirty indicators (`*`), per-tab isolated worlds/cameras, and native Windows JSON Save/Open dialogs.
  - [x] Per-tab 50-step Undo/Redo stack (`Ctrl+Z`/`Ctrl+Y`) and object Copy/Paste/Duplicate clipboard (`Ctrl+C`/`Ctrl+V`/`Shift+D`).
  - [x] Interactive scrollable Scene Outliner, filled value-bar sliders, 7-menu top dropdown bar (`File`–`Help`), Help &amp; Manual modal, `0.5 m`/`15°` snap-to-grid, `Home`/`.` framing, floating bottom transport pill, and usable screen bounds clamping for native window chrome.
- [x] **Stage 7 — Soft-Body, Chain &amp; Joint-Link Physics Stabilization:**
  - [x] Continuous edge-capsule collision, tangential capsule alignment, weight-sensitive cloth sag, closed `SoftRing` sawtooth stabilization + interior body ejection, pinched-node Verlet damping, and two-way `SoftBody`-vs-`SoftBody` collisions.
  - [x] Interactive Move/Rotate/Scale transform gizmos (including X/Y axis locks) for both rigid and soft bodies.
  - [x] Two-sided Terrain Bowl prefabs (`oneSided = false`), `distSq <= combinedRadius^2` chain segment culling, and `clampChainVertexNormal` back-side vertex smoothing.
  - [x] Collidable physical links across `Distance`, `Weld`, `Revolute`, `Prismatic`, `Wheel`, and `Pulley` joints with CCD TOI sweeps, full connecting-beam/arm/rail rendering, impact breakage, bowstring inward tug, and elastic snap recoil.

---

## Advanced 2D Capabilities Roadmap (Tiers 1–4 · Items 1–13)

### Tier 1 — Foundation Upgrades
- [x] **1. Advanced Kinematics &amp; Keyframe Animator:** Velocity-coupled `KinematicDriver`s (`ManualVelocity`, `PingPongPath`, `LoopPath`, `CircularOrbit`, `SwingPendulum`) with `Linear`/`EaseInOut` timing, endpoint dwell timers, auto-orientation &amp; spin, automatic waking of sleeping contacts, interactive viewport waypoint/center gizmo dragging, JSON serialization, and `Inspect` UI controls.
- [x] **2. Multi-Stage Rocketry, Aerodynamics &amp; Planetary Orbits:** Radial `GravityWell` planets/moons ($GM/r^2$) + atmospheric shells, multi-thruster &amp; RCS mounts (staging `1..4`, burn delays, fuel depletion), breakable stage decouplers (`StageDecoupler`), aerodynamic lift / streamlined drag / Magnus spin effect, live analytical Keplerian orbit conic prediction, and `F7 Orbit` lab + `+ Planet Well` / `+ 2-Stage Rocket` prefabs.
- [x] **3. Interactive Fluids, Terrain Sketching &amp; Collision Layers:** Selectable/resizable `FluidVolume` tanks &amp; wind zones in `Inspect`/viewport (with center &amp; 4-corner handles + Scene Outliner selection), freehand/polyline `ChainCollider` terrain drawing tool (`WorkbenchTool::SketchTerrain` / `P`), and interactive `CollisionFilter` (`categoryBits`, `maskBits`, `groupIndex`) matrix UI.

### Tier 2 — Destructible Physics &amp; Soft-Material Mechanics
- [x] **4. Real-Time Voronoi Fracture:** Impact- &amp; explosion-triggered Sutherland–Hodgman convex Voronoi shard splitting on `Polygon`/`OBB`/`AABB`/`Circle` bodies conserving total area/mass, inheriting linear + rotational ($\boldsymbol{\omega} \times \mathbf{r}$) velocities, with multi-generation depth control, JSON serialization, and `Brittle / Shatterable` + `Shatter Now` studio controls.
- [x] **5. Interactive Slicer Tool &amp; Tearable Soft Bodies:** Tearable `SoftBody` cloth/ropes/rings snapping past `maxStretchRatio`/`tearForce` (deflating torn closed rings), `SoftBody::sliceWithSegment` &amp; `PhysicsWorld::sliceAllWithSegment`, real-time viewport Slicer Blade (`WorkbenchTool::Slice` / `/`) with afterglow flash slicing across ropes, cloth, joints (`Distance`/`Revolute`/`Weld`/`Prismatic`/`Pulley`/`Wheel`), and convex polygons (`OBB`/`AABB`/`Polygon`/`Circle`), plus `SceneSerializer` &amp; `Inspect` controls.
- [x] **6. Sticky / Adhesive Materials &amp; Breakable Contact Welds:** Toggleable contact adhesion (`sticky`, `stickyThreshold`, `stickyBreakForce`, `stickyBreakTorque`) with inelastic splat-latching via owned breakable `WeldJoint`s onto bodies and `PlaneCollider`s (with hidden static plane anchors, `0.45 s` break cooldown, shard inheritance, strain-tinted glue bond rendering, JSON serialization, `Create`/`Inspect` controls, and `Detach Sticky Bonds`).

### Tier 3 — Field Physics, Pourable Liquids &amp; Thermodynamics
- [x] **7. 2D SPH Fluid &amp; Granular Particle Solver:** $O(N)$ spatial-hash Smoothed-Particle Hydrodynamics (`SPHFluid`) with 2D Poly6/Spiky/Viscosity kernels, 2 internal substeps, and density-stratified `Water`, `Oil`, `Lava`, and granular `Sand` interacting two-way with `PlaneCollider`s, `RigidBody` shapes, and `ChainCollider` terrain bowls, plus layered fluid/glow/grain rendering, `Pour Fluid/Sand (U)` tool, `World` panel controls, and JSON serialization.
- [x] **8. Electromagnetism (Charge, Coulomb &amp; Lorentz Forces):** Per-body electric charge $q$ (`[-50, +50] C`), softened $1/r^2$ pairwise Coulomb attraction/repulsion (`coulombConstant`), uniform out-of-plane `MagneticField` zones curving moving charges via $\mathbf{F} = q\,\mathbf{v}\times\mathbf{B}$, charge conservation on Voronoi fracture &amp; slicing, `⊙`/`⊗` field &amp; `+`/`-` badge/link rendering, JSON serialization, and `World`/`Inspect` UI controls.
- [x] **9. Portals &amp; Time-Dilation Zones:** Linked `PortalPair` segment gates transforming position, velocity (`exitSpeedBoost`), and rotation cleanly across exit frames with bidirectional cooldowns and teleport flash VFX, plus localized `TimeZone` slow-motion / fast-forward regions scaling per-body velocity &amp; position integration (`[0.05x, 4.0x]`), animated gate/chronometer rendering, JSON serialization, and `World` UI controls.
- [x] **10. Temperature, Ignition &amp; Chain-Reaction Explosives:** Per-body thermodynamics (`temperature`, `ignitionTemp`, `coolingRate`, `flammable`, `burning`, `explosive`, `explosiveRadius`, `explosiveStrength`, `explosiveFuse`) with ambient cooling, frictional/impact, high-speed aero/re-entry, thruster-exhaust, SPH `Lava`, and blast heating, radiative fire spread, cascading barrel detonations (`detonateBody` / `ThermalBlastEvent` shockwaves), heat aura / flame / hazard diamond rendering, JSON serialization, and `Inspect` / `World` UI controls.

### Tier 4 — Playable Game Logic, Robotics &amp; VFX Studio
- [x] **11. No-Code Trigger Wiring &amp; Playable Game Mode:** `TriggerRule` event-to-action system linking `SensorEnter`, `ImpactThreshold`, `TimerInterval`, and live Play-Mode `KeyPressed` inputs (`WASD`/Arrows/`Space`/`E`) directly to `FireThruster`, `TriggerDecoupler`, `SetMotorSpeed`, `TogglePortal`, `SpawnImpulse`, and `DetonateBlast`, with animated signal wires, JSON serialization, and `World` tab Play Mode &amp; quick-wire controls.
- [x] **12. Ragdoll / Articulated Robot &amp; IK Builder:** Reusable `PhysicsAssembler` module spawning 1-click 11-part articulated Ragdolls, motorized spring-suspension Rovers, 2-Stage Rocket assemblies, and motorized 2-bone Robotic Arms driven by an analytical law-of-cosines Inverse Kinematics solver (`solveTwoBoneIK` / `updateRoboticArmIK`) with live cursor tracking in the `World` tab.
- [x] **13. Multi-Layer VFX Particles, Orbit Trails &amp; Camera Tracking:** Pure C++ `VFXSystem` module emitting rocket exhaust plumes, Mach shock diamonds, smoke puffs, ballistic impact sparks, shatter dust, and liquid splashes, velocity-tinted persistent motion/orbit ribbon trails (`kMaxTrailPoints = 96`), smooth Camera Lock-On (`Track Selected Body`), CSV body/telemetry export (`telemetry_export.csv`), and `World` tab VFX controls.

---

## Next Up: Future 3D Expansion (Phase 16)

- [ ] **Release Package Refresh:** Re-run `scripts/package_release.ps1 -ToDesktop` to publish updated Stage 6–7 standalone binaries.
- [ ] **Phase 16A — 3D Math &amp; Kinematics:** `Vector3`, `Matrix3x3`, unit Quaternions ($\dot{q} = \frac{1}{2}\omega q$), and world-space 3D inertia tensors ($I_{\text{world}}^{-1} = R I_{\text{local}}^{-1} R^T$).
- [ ] **Phase 16B — 3D Broad &amp; Narrow Phase:** 3D `DynamicAABBTree`, GJK distance + Expanding Polytope Algorithm (EPA), and 3D Sutherland–Hodgman face clipping.
- [ ] **Phase 16C — 3D Viewport:** Hardware-accelerated 3D rendering frontend decoupled cleanly from the 3D physics core.

---

> [!NOTE]
> **Verification Status:** All **9/9 CTest suites** pass (`Vector2Tests`, `MaterialTests`, `RigidBodyTests`, `RotationalPhysicsTests`, `CollisionTests`, `ContactSolverTests`, `JointTests`, `PhysicsDiagnosticsTests`, `PhysicsWorldTests`).
