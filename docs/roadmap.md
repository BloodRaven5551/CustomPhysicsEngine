# Custom Physics Engine — Roadmap

This document tracks the full engineering roadmap of `CustomPhysicsEngine` & `Physics Studio` from first principles.

---

## Phase 1 — Project Setup and Foundation
- [x] Initialize C++20 project with CMake + Ninja + MSYS2 UCRT64 GCC toolchain.
- [x] Integrate SDL2, project layout (`include/`, `src/`, `tests/`, `docs/`), and Git/GitHub workflow.

## Phase 2 — Mathematical Foundation
- [x] Implement `Vector2` class (arithmetic, compound operators, dot, 2D scalar cross, magnitude, zero-safe normalization, distance) and `Vector2Tests`.

## Phase 3 — Rigid Body Dynamics
- [x] Implement `RigidBody` mass/inverse mass, force/torque accumulation, semi-implicit Euler integration, static zero-inverse-mass support, and `RigidBodyTests`.

## Phase 4 — Physics World
- [x] Implement `PhysicsWorld` registry, gravity, multi-plane boundaries, fixed timestep + time accumulator, and `PhysicsWorldTests`.

## Phase 5 — Collision Detection
- [x] Implement `CircleCollider`, `PlaneCollider`, circle-circle & circle-plane collision detection, and `CollisionTests`.

## Phase 6 — Collision Resolution
- [x] Implement `CollisionResolver`, relative velocity, impulse response, static bodies, and positional correction.

## Phase 7 — Restitution
- [x] Configurable validated restitution $[0, 1]$, `min(e_A, e_B)` mixing, and SDL2 bounce visualization.

## Phase 8 — Material Properties and Friction
- [x] Implement `Material` class, invariant checks, static/dynamic Coulomb friction for circle-circle and circle-plane pairs.

## Phase 9 — Rotational Rigid Body Physics
- [x] Angular kinematics, solid-disk inertia, point forces, rotational collision impulses, friction-induced spin, and `RotationalPhysicsTests`.

## Phase 10 — Bounded Simulation and Static Boundaries
- [x] Multi-wall planes, bounded simulation panels, and regression verification.

## Phase 11 — Damping, Rolling Resistance and Resting Contact
- [x] Exponential linear/angular damping, rolling resistance with zero-reversal cap, and material comparison scenes.

## Phase 12 — Persistent Sequential Impulse Solver & CCD
- [x] Implement `Contact`, `contactCache`, and `ContactSolver` Sequential Impulses (`warmStart` with `dtScale`, Coulomb friction cone clamping on accumulated normal impulse, `prepareContact` restitution threshold `-0.5 m/s`).
- [x] 2-point tangent-ordered `ContactManifold` clipping & iterative positional correction (`positionIterations = 4`).
- [x] Implement 1D Sweep-and-Prune `BroadPhase` (`BroadPhase::findCandidatePairs`).
- [x] Create `ContactSolverTests` and 100-body broad-phase benchmarks.
- [x] Implement Conservative-Advancement Continuous Collision Detection (`computeDistance`, `computeTimeOfImpact`, `RigidBody::setBullet`, swept TOI substepping, and geometric `featureId` warm starting).

## Phase 13 — Multi-Shape Colliders & Composite Shapes
- [x] Implement `AABBCollider`, `OBBCollider`, `PolygonCollider` (winding normalization, centroid recentering, `makeRegular`), `CapsuleCollider`, and composite `CompoundCollider` with parallel-axis inertia.
- [x] Unified SAT + Sutherland-Hodgman clipping + capsule segment-segment + circle Voronoi narrow phase across all shape combinations.

## Phase 13B — Diagnostics & Island Sleeping
- [x] Expand `PhysicsDiagnostics` (linear/rotational KE, gravitational PE, total mechanical energy, momentum) + `PhysicsDiagnosticsTests`.
- [x] Track `PhysicsWorld::StepStats` per-step telemetry (`broadPhasePairCount`, contacts, warm-starts, penetration, CCD TOI events, sensors, sleeping count).
- [x] Implement rest hysteresis timers, Union-Find island sleeping (`sleepingEnabled`), and multi-hop contact/joint wake propagation.

## Phase 14 — Engine Architecture, Rendering & Interactive Workbench
- [x] Decouple RAII `Renderer` + `RenderOptions` debug overlays (`AABBs`, velocity vectors, CoM markers, contact gizmos, sleeping tint).
- [x] Interactive cursor drag-picking (`DistanceJoint` tether), presets switcher (`Blank`, `F1`–`F5`), live CCD toggle (`T`), and projectile firing (`F`).

## Phase 15 — Bilateral Constraints, Spatial Queries, Filtering & Soft Bodies
- [x] Split velocity/position integration (`integrateVelocities` → velocity solve → `integratePositions` → position solve).
- [x] Implement all 7 bilateral joints (`DistanceJoint`, `RevoluteJoint`, `WeldJoint`, `PrismaticJoint`, `PulleyJoint`, `GearJoint`, `WheelJoint`) with limits, motors, and `JointTests`.
- [x] Implement `raycast`, `raycastAll`, `queryAABB`, `queryPoint`, `queryShape`, `CollisionFilter` (`categoryBits`/`maskBits`/`groupIndex`), and `setSensor` trigger events.
- [x] Implement Verlet / PBD `SoftBody` (ropes, cloth grids, area-preserving squishy rings with two-way rigid coupling).

---

## Production Evolution Milestones (Completed)

### Stage 0 — Standalone Studio UI & Distribution Packaging
- [x] Built cardless 4-tab `EditorUI` workbench (`Create`, `Joints`, `World`, `Inspect`), custom `BitmapFont`/`TextRenderer`, hover `?` educational tooltips, resizable/fullscreen window (`F11`), `Launch` arc preview, `Measure` ruler, and `Blast`/`Vortex`/`Repel` tools.
- [x] Added standalone single-file Release EXE packager ([`scripts/package_release.ps1`](../scripts/package_release.ps1)) with static C/C++ runtime + SDL2 linking and `-ToDesktop` deployment.

### Stage 1 — Dynamic/Kinematic/Static Bodies, Events & Breakable Joints
- [x] Added `BodyType::Static / Kinematic / Dynamic` with reversible `dynamicMass` preservation and `applyForceAtPoint` / `applyLocalForceAtLocalPoint` / `applyImpulseAtPoint` / `getWorldPoint` / `getWorldVector` / `getVelocityAtWorldPoint`.
- [x] Implemented `CollisionEvent` `Begin` / `Stay` / `End` tracking across awake and sleeping islands + `setCollisionCallback`.
- [x] Implemented threshold breakage (`setMaxForce`, `setMaxTorque`, `evaluateBreakage`) on `DistanceJoint`, `RevoluteJoint`, and `WeldJoint`.

### Stage 2A — Smooth Chain Terrain & 2×2 Active-Set Block LCP Solver
- [x] Implemented `ChainCollider` (open terrain, `makeArc`, closed loops) with Voronoi ghost-vertex normal clamping and tangent-span 2-point manifolds.
- [x] Implemented `ContactSolver::solveNormalImpulsePair` ($2\times 2$ Delassus active-set block LCP solver) preventing asymmetric wobble in multi-body stacks.

### Stage 2B — Dynamic AABB Tree BVH & `PreSolve` Contact Modifiers
- [x] Implemented index-based `DynamicAABBTree` (fat AABBs, velocity lead, SAH perimeter insertion, AVL balancing, iterative AABB queries, and fraction-clipped slab raycasts) integrated into `PhysicsWorld`.
- [x] Added `PhysicsWorld::setPreSolveCallback` (`ContactModification`), per-contact `frictionOverride`, `restitutionOverride`, and `tangentSpeed` (enabling one-way platforms and conveyor belts).

### Stage 3 — Fluid Buoyancy/Wind, Thrusters, Explosions & Pan/Zoom Camera
- [x] Implemented `PhysicsWorld::FluidVolume` with analytical circle + Sutherland–Hodgman polygon buoyancy clipping, Archimedes righting torque, ambient flow streams, and stability-clamped drag.
- [x] Implemented local-frame `PhysicsWorld::BodyThruster` propulsion/gimbals and BVH-accelerated `PhysicsWorld::applyExplosion`.
- [x] Added cursor-anchored mouse wheel zoom (`0.25x`–`4.0x`), infinite middle/`Alt`+Left-drag pan, `Home` reset, `FluidVolume` / `BodyThruster` rendering, and Preset `F6` (`Buoyancy, Wind & Thrusters`).

### Stage 4 — JSON Scene Persistence, Snapshot/Rewind & Studio Conveyor/1-Way Tools
- [x] Implemented dependency-free JSON `SceneSerializer` (`serializeToJson`, `deserializeFromJson`, `saveToFile`, `loadFromFile`) covering all 8 colliders, 7 joints, soft bodies, fluids, thrusters, and `SceneSurfaceTag`s.
- [x] Wired top-bar `Snap` (`F9`), `Rewind` (`F10`), `Save` (`Ctrl+S`), `Load` (`Ctrl+L`), `+ Conveyor` / `+ 1-Way` prefabs, and live `Inspect` switches.

### Stage 5 — Live Mechanical Energy Oscilloscope & Replay Timeline Scrubber
- [x] Implemented `SimulationRecorder` with rolling 180-sample kinetic/potential/total mechanical energy telemetry and a 600-frame transform/velocity replay buffer.
- [x] Added live `KE` & `Total E` oscilloscope inside the `Inspect` tab and a floating bottom-canvas Replay Transport Bar (`Rec`/`Stop` `F8`, `Play`/`Pause`, drag scrubber slider, `Exit`).

---

## Next Up: Stabilization & 3D Expansion

### Phase 15G — Bug Fixes, UX Polish & Engine Refinements (Active)
- [ ] Address user-reported simulation bugs, Studio UX friction points, and solver/edge-case improvements from video & hands-on testing.
- [ ] Rebuild and re-publish updated standalone Release `.exe` via `scripts/package_release.ps1 -ToDesktop`.

### Phase 16 — Future 3D Expansion
- [ ] Study 3D rigid-body math (`Vector3`, `Matrix3x3`, unit Quaternions $\dot{q} = \frac{1}{2}\omega q$).
- [ ] Implement 3D inertia tensors $I_{\text{world}}^{-1} = R I_{\text{local}}^{-1} R^T$ and gyroscopic torque stability.
- [ ] Implement 3D broad-phase BVH and 3D GJK / EPA + face clipping manifolds.
- [ ] Architect a clean 3D simulation & OpenGL/SDL3/SDL2-3D viewport module.

---

## Current Verification Status

All **9/9 CTest suites** pass (`Vector2Tests`, `RigidBodyTests`, `PhysicsWorldTests`, `CollisionTests`, `MaterialTests`, `RotationalPhysicsTests`, `ContactSolverTests`, `PhysicsDiagnosticsTests`, `JointTests`).
