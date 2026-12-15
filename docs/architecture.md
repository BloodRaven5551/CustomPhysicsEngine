# Custom Physics Engine — Architecture

## 1. Overview

`CustomPhysicsEngine` is a modular **2D rigid-body, soft-body, fluid, and constraint physics engine** written from scratch in **C++20**, coupled with a decoupled **SDL2 Physics Studio** frontend (`include/Renderer/`, `src/Renderer/`, `src/main.cpp`).

Core engine subsystems implemented from first principles:

- **2D Vector Mathematics (`Vector2`)**
- **Rigid Body Dynamics (`RigidBody`)**: `BodyType::Static / Kinematic / Dynamic`, semi-implicit Euler integration, exponential damping, world & local-frame force/impulse helpers, and sleep state
- **8 Collider Primitives**: `CircleCollider`, `AABBCollider`, `OBBCollider`, `PolygonCollider`, `CapsuleCollider`, `CompoundCollider`, `ChainCollider` (with Voronoi ghost-vertex smoothing), and `PlaneCollider`
- **Persistent Dynamic BVH + Sweep-and-Prune (`DynamicAABBTree`, `BroadPhase`)**
- **Unified Narrow-Phase & Spatial Queries (`CollisionDetector`)**: SAT, Sutherland-Hodgman manifold clipping, segment-segment/polygon closest points, ghost-vertex chain manifolds, Conservative-Advancement CCD TOI, and exact raycasts/overlap tests
- **Iterative Constraint & Block LCP Solver (`ContactSolver` + 7 Joints)**: Projected Gauss-Seidel sequential impulses, active-set $2\times 2$ Delassus normal block solving, geometric `featureId` warm starting, `PreSolve` contact modifiers (`tangentSpeed`, overrides, filtering), and breakable bilateral joints
- **Continuous Environments & Effects (`PhysicsWorld`)**: `FluidVolume` (Archimedes submerged-area buoyancy & drag), `BodyThruster`, BVH-accelerated `applyExplosion`, `SoftBody` Verlet/PBD coupling, Union-Find island sleeping, and `Begin/Stay/End` collision & sensor lifecycles
- **Persistence, Telemetry & Replay (`SceneSerializer`, `SimulationRecorder`, `PhysicsDiagnostics`)**: Dependency-free JSON round-trip serialization, energy/momentum diagnostics, live oscilloscope metrics, and 600-frame replay timeline scrubbing

SDL2 rendering (`Renderer`), immediate-mode workbench panels (`EditorUI`, `TextRenderer`), and input handling (`src/main.cpp`) remain strictly separated from `Math/`, `Collision/`, and `Physics/`.

---

## 2. Project Structure

```text
CustomPhysicsEngine/
│
├── CMakeLists.txt
├── LICENSE
├── README.md
├── .gitignore
├── scripts/
│   └── package_release.ps1
│
├── include/
│   ├── Math/
│   │   └── Vector2.h
│   │
│   ├── Collision/
│   │   ├── AABBCollider.h
│   │   ├── BroadPhase.h
│   │   ├── CapsuleCollider.h
│   │   ├── ChainCollider.h
│   │   ├── CircleCollider.h
│   │   ├── CollisionDetector.h
│   │   ├── CollisionFilter.h
│   │   ├── CollisionResolver.h
│   │   ├── CompoundCollider.h
│   │   ├── Contact.h
│   │   ├── ContactSolver.h
│   │   ├── DynamicAABBTree.h
│   │   ├── OBBCollider.h
│   │   ├── PlaneCollider.h
│   │   └── PolygonCollider.h
│   │
│   ├── Physics/
│   │   ├── DistanceJoint.h
│   │   ├── GearJoint.h
│   │   ├── Material.h
│   │   ├── PhysicsDiagnostics.h
│   │   ├── PhysicsWorld.h
│   │   ├── PrismaticJoint.h
│   │   ├── PulleyJoint.h
│   │   ├── RevoluteJoint.h
│   │   ├── RigidBody.h
│   │   ├── SceneSerializer.h
│   │   ├── SimulationRecorder.h
│   │   ├── SoftBody.h
│   │   ├── WeldJoint.h
│   │   └── WheelJoint.h
│   │
│   └── Renderer/
│       ├── BitmapFont.h
│       ├── EditorUI.h
│       ├── Renderer.h
│       └── TextRenderer.h
│
├── src/
│   ├── main.cpp
│   ├── Math/
│   │   └── Vector2.cpp
│   ├── Collision/
│   │   ├── BroadPhase.cpp
│   │   ├── CapsuleCollider.cpp
│   │   ├── ChainCollider.cpp
│   │   ├── CollisionDetector.cpp
│   │   ├── CollisionResolver.cpp
│   │   ├── CompoundCollider.cpp
│   │   ├── ContactSolver.cpp
│   │   ├── DynamicAABBTree.cpp
│   │   ├── PlaneCollider.cpp
│   │   └── PolygonCollider.cpp
│   ├── Physics/
│   │   ├── DistanceJoint.cpp
│   │   ├── GearJoint.cpp
│   │   ├── Material.cpp
│   │   ├── PhysicsDiagnostics.cpp
│   │   ├── PhysicsWorld.cpp
│   │   ├── PrismaticJoint.cpp
│   │   ├── PulleyJoint.cpp
│   │   ├── RevoluteJoint.cpp
│   │   ├── RigidBody.cpp
│   │   ├── SceneSerializer.cpp
│   │   ├── SimulationRecorder.cpp
│   │   ├── SoftBody.cpp
│   │   ├── WeldJoint.cpp
│   │   └── WheelJoint.cpp
│   └── Renderer/
│       ├── EditorUI.cpp
│       ├── Renderer.cpp
│       └── TextRenderer.cpp
│
├── tests/
│   ├── Vector2Tests.cpp
│   ├── RigidBodyTests.cpp
│   ├── PhysicsWorldTests.cpp
│   ├── CollisionTests.cpp
│   ├── MaterialTests.cpp
│   ├── RotationalPhysicsTests.cpp
│   ├── ContactSolverTests.cpp
│   ├── PhysicsDiagnosticsTests.cpp
│   └── JointTests.cpp
│
└── docs/
    ├── architecture.md
    ├── physics-concepts.md
    └── roadmap.md
```

---

## 3. Core Modules

### 3.1 Math Module (`include/Math/`, `src/Math/`)
- `Vector2`: addition, subtraction, scalar multiplication/division, compound assignment, magnitude/squared magnitude, zero-safe normalization, dot product, 2D scalar cross product ($a_x b_y - a_y b_x$), and Euclidean distance.

### 3.2 Physics Module (`include/Physics/`, `src/Physics/`)
- **`Material`**: Restitution $[0, 1]$, static/dynamic Coulomb friction ($\mu_d \le \mu_s$), and rolling resistance.
- **`RigidBody`**:
  - Supports `BodyType::Dynamic`, `BodyType::Kinematic` ($m^{-1} = I^{-1} = 0$, movable by velocity), and `BodyType::Static`, retaining `dynamicMass` across runtime type switches (`setBodyType`).
  - Exposes world/local coordinate transforms (`getWorldPoint`, `getWorldVector`, `getVelocityAtWorldPoint`) and point-force/impulse APIs (`applyForceAtPoint`, `applyLocalForce`, `applyLocalForceAtLocalPoint`, `applyImpulseAtPoint`).
  - Bullet (`setBullet`) and Sensor (`setSensor`) flags, `CollisionFilter` layers/masks/groups, exponential damping, and sleep timers.
- **`PhysicsWorld`**:
  - Non-owning registry of bodies, planes, all 7 joint types, `SoftBody` objects, `FluidVolume` zones, and `BodyThruster` units.
  - Maintains persistent `broadPhaseTree` (`DynamicAABBTree`) and `contactCache` keyed by `(bodyA, bodyB, plane, featureId)`.
  - Exposes `PreSolveCallback` (`ContactModification`), `CollisionCallback` (`Begin`/`Stay`/`End`), `SensorOverlapEvent` lifecycles, `applyExplosion`, BVH spatial queries (`raycast`, `raycastAll`, `queryAABB`, `queryPoint`, `queryShape`, `findBodyAtPoint`), and `StepStats`.
- **7 Joint Constraints**: `DistanceJoint`, `RevoluteJoint`, `WeldJoint`, `PrismaticJoint`, `PulleyJoint`, `GearJoint`, `WheelJoint`, with `evaluateBreakage` (`maxForce`, `maxTorque`) on `DistanceJoint`, `RevoluteJoint`, and `WeldJoint`.
- **`SoftBody`**: Verlet/Position-Based Dynamics particles, distance constraints, closed-loop signed-area gas pressure preservation, and two-way rigid-body collision coupling.
- **`SceneSerializer`**: Dependency-free JSON serializer/parser (`SerializedSceneData`, `SceneSurfaceTag`) supporting full round-trip persistence across all colliders, joints (including `-1` world ground anchors), soft bodies, fluids, and thrusters.
- **`SimulationRecorder`**: Rolling 180-sample telemetry ring (`TelemetrySample` with $K_{\text{lin}}, K_{\text{rot}}, U, E$) and 600-frame `ReplayFrame` state buffer with direct world playback (`applyFrameToWorld`).
- **`PhysicsDiagnostics`**: Stateless verification calculations for linear/angular kinetic energy, gravitational potential energy, total mechanical energy, momentum, and peak speeds.

### 3.3 Collision Module (`include/Collision/`, `src/Collision/`)
- **Colliders**: `CircleCollider`, `AABBCollider`, `OBBCollider`, `PolygonCollider`, `CapsuleCollider`, `CompoundCollider` (centroid-shifted composite parallel-axis inertia), `ChainCollider` (`makeArc` + Voronoi ghost-vertex neighbors + `edgeRadius`), and `PlaneCollider`.
- **Broad Phase (`BroadPhase`, `DynamicAABBTree`)**:
  - `BroadPhase::computeBodyAABB` computes tight `WorldAABB`s for all 8 shapes (including compound sub-shapes and chains).
  - `DynamicAABBTree` stores index-based BVH nodes (`kNullNode`, free list, `kFatMargin = 0.1f`, `kDisplacementMultiplier = 4.0f`) balanced with SAH insertion + AVL rotations, supporting iterative `query()` and fraction-clipping `raycast()`.
- **Narrow Phase (`CollisionDetector`)**:
  - Unified `getCollisionInfo`, `getCollisionManifold`, `getPlaneCollisionInfo`, `getPlaneCollisionManifold`, `raycastBody`, `raycastPlane`, `isPointInsideBody`, `checkAABBOverlap`, `checkShapeOverlap`, plus swept Conservative Advancement `computeTimeOfImpact` and `computePlaneTimeOfImpact`.
  - Produces 1–2 point tangent-ordered `ContactManifold`s with geometric `featureId`s, including Voronoi ghost-vertex normal clamping and tangent-span endpoint reduction for `ChainCollider`.
- **Solver (`ContactSolver`)**:
  - Evaluates `restitutionOverride`, `frictionOverride`, and `tangentSpeed` surface velocities.
  - Uses exact $2\times 2$ Delassus active-set block LCP resolution (`solveNormalImpulsePair`) for dual-point same-pair manifolds, combined with Coulomb friction clamping and iterative positional separation.

### 3.4 Renderer & Studio Module (`include/Renderer/`, `src/Renderer/`, `src/main.cpp`)
- **`Renderer`**: RAII SDL2 wrapper with camera pan/zoom (`worldToScreen`, `screenToWorld`, `cameraOffset`, `pixelsPerUnit`), shape-aware rendering across all 8 collider types, 7 joint gizmos, soft bodies, `drawFluidVolume` (surface waves + flow arrows), `drawThruster` (nozzle + animated exhaust plume), contact/BVH/velocity/CoM overlays, launch trajectories, and raycast lasers.
- **`TextRenderer` & `EditorUI`**: Immediate-mode crisp 8×8 bitmap UI workbench with 4 tabs (`Create`, `Joints`, `World`, `Inspect`), hover `?` tooltip popovers, live KE/E oscilloscope plot, and bottom-canvas Replay Transport Bar.
- **`src/main.cpp`**: Interactive Studio host managing presets (`Blank`, `F1`–`F6`), cursor zoom/pan, fixed $1/60\text{ s}$ stepping, `PreSolve` conveyor/one-way platform hooks, snapshot/rewind, and `studio_scene.json` file persistence.

---

## 4. Physics Simulation Pipeline (`PhysicsWorld::update`)

1. **Spatial Proxy Sync & Wake Propagation:** Sync `broadPhaseTree`, wake bodies with active `BodyThruster`s and motorized joints, then flood wakefulness across `contactCache` and active joint links.
2. **Fluids, Thrusters, Forces & Velocity Integration (`applyFluidsAndThrusters`):** Evaluate local-frame thrusters, query `FluidVolume`s via BVH to apply Archimedes buoyancy at submerged centroids and stability-clamped relative drag, apply gravity & rolling resistance, and call `integrateVelocities(deltaTime)`.
3. **Dynamic BVH Broad-Phase & Pair Filtering:** Update fat AABB proxies (`moveProxy` with velocity lead), query overlapping leaf pairs in $O((N+k)\log N)$, and skip joint-ignored or `CollisionFilter`-excluded pairs.
4. **Narrow-Phase Manifolds, Sensors & Impact Wake Cascade:** Evaluate `SensorOverlapEvent`s (`Begin`/`Active`/`End`), propagate multi-hop collision wakefulness, and build `ContactManifold`s against bodies and planes.
5. **`PreSolve` Contact Filtering & Overrides:** Execute `preSolveCallback` on normal and TOI contacts; remove disabled contacts and copy `tangentSpeed`, `frictionOverride`, and `restitutionOverride`.
6. **Preparation & Warm Starting:** Compute restitution targets (`prepareContact`) and re-apply cached `(normalImpulse, tangentImpulse)` impulses scaled by `dtScale`.
7. **Sequential Impulse + 2×2 Block LCP Velocity Loop:** Run `solverIterations` passes of `solveNormalImpulsePair` (same-pair manifolds) / `solveNormalImpulse` / `solveFrictionImpulse` plus active joints (`prepare` -> `warmStart` -> `solveVelocity`).
8. **Breakage Evaluation, Events & CCD Time-of-Impact:** Check joint `maxForce`/`maxTorque` breakage, populate `ContactDebugInfo` and collision impulse records, and run Conservative-Advancement TOI substeps (`bullet` or high-speed bodies) before advancing `integratePositions` over remaining `deltaTime`.
9. **Iterative Positional Correction:** Run `positionIterations` passes recalculating overlaps (`correctPosition` + joint `solvePosition`).
10. **Contact Cache, `CollisionEvent` Transitions & Island Sleep:** Refresh `contactCache`, sync `broadPhaseTree` post-step positions, sleep coherent Union-Find islands (`awake = false` past `timeToSleep`), fire `CollisionCallback` `Begin`/`End` events preserving sleeping resting pairs, and publish `StepStats`.

---

## 5. Architecture Boundaries & Roadmap Horizon

- `PhysicsWorld` intentionally stores non-owning raw pointers (`RigidBody*`, `PlaneCollider*`, joints, fluids, thrusters), paired with `SerializedSceneData` ownership containers when restoring JSON snapshots.
- All 2D rigid, soft, fluid, constraint, BVH, serialization, and replay foundations are complete; next up are **targeted Studio/solver bug fixes** from live testing, followed by **Phase 16 (3D Math & Physics Engine)**.
