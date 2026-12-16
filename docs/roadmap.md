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

## Next Up: Future 3D Expansion (Phase 16)

- [ ] **Release Package Refresh:** Re-run `scripts/package_release.ps1 -ToDesktop` to publish updated Stage 6–7 standalone binaries.
- [ ] **Phase 16A — 3D Math &amp; Kinematics:** `Vector3`, `Matrix3x3`, unit Quaternions ($\dot{q} = \frac{1}{2}\omega q$), and world-space 3D inertia tensors ($I_{\text{world}}^{-1} = R I_{\text{local}}^{-1} R^T$).
- [ ] **Phase 16B — 3D Broad &amp; Narrow Phase:** 3D `DynamicAABBTree`, GJK distance + Expanding Polytope Algorithm (EPA), and 3D Sutherland–Hodgman face clipping.
- [ ] **Phase 16C — 3D Viewport:** Hardware-accelerated 3D rendering frontend decoupled cleanly from the 3D physics core.

---

> [!NOTE]
> **Verification Status:** All **9/9 CTest suites** pass (`Vector2Tests`, `MaterialTests`, `RigidBodyTests`, `RotationalPhysicsTests`, `CollisionTests`, `ContactSolverTests`, `JointTests`, `PhysicsDiagnosticsTests`, `PhysicsWorldTests`).
