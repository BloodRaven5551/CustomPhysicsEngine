# Custom Physics Engine — Roadmap

This document tracks the development progress of the custom 2D physics engine from first principles.

---

## Phase 1 — Project Setup and Foundation

- [x] Initialize C++ project.
- [x] Configure CMake.
- [x] Configure Ninja build system.
- [x] Integrate SDL2.
- [x] Establish project directory structure.
- [x] Initialize Git and GitHub repository.
- [x] Configure `.gitignore`.

## Phase 2 — Mathematical Foundation

- [x] Implement `Vector2` class.
- [x] Implement vector addition and subtraction.
- [x] Implement scalar multiplication and division.
- [x] Implement compound assignment operators.
- [x] Implement magnitude and squared magnitude.
- [x] Implement normalization.
- [x] Implement dot product.
- [x] Implement cross product.
- [x] Implement distance calculation.
- [x] Handle zero-vector normalization.
- [x] Handle division by zero.
- [x] Create `Vector2` unit tests.

## Phase 3 — Rigid Body Dynamics

- [x] Implement `RigidBody` class.
- [x] Store position, velocity and acceleration.
- [x] Implement mass and inverse mass.
- [x] Implement force accumulation.
- [x] Implement force-based acceleration.
- [x] Implement semi-implicit Euler integration.
- [x] Reset accumulated forces after updates.
- [x] Support static bodies using zero inverse mass.
- [x] Create `RigidBody` unit tests.

## Phase 4 — Physics World

- [x] Implement `PhysicsWorld`.
- [x] Register rigid bodies.
- [x] Register multiple static planes.
- [x] Implement gravity.
- [x] Integrate rigid bodies into the world.
- [x] Implement fixed timestep simulation.
- [x] Implement time accumulator.
- [x] Create `PhysicsWorld` unit tests.

## Phase 5 — Collision Detection

- [x] Implement `CircleCollider`.
- [x] Implement circle-circle collision detection.
- [x] Calculate collision normals.
- [x] Calculate penetration depth.
- [x] Handle circles with identical centres.
- [x] Implement `PlaneCollider`.
- [x] Implement circle-plane collision detection.
- [x] Support multiple plane boundaries per world.
- [x] Support horizontal floors and vertical walls.
- [x] Integrate collision detection into `PhysicsWorld`.
- [x] Create collision detection tests.

## Phase 6 — Collision Resolution

- [x] Implement `CollisionResolver`.
- [x] Calculate relative velocity.
- [x] Calculate collision impulses.
- [x] Support static bodies during collisions.
- [x] Implement positional correction.
- [x] Prevent impulses between separating bodies.
- [x] Implement circle-plane collision response.
- [x] Integrate collision resolution into `PhysicsWorld`.
- [x] Create collision resolution tests.

## Phase 7 — Restitution

- [x] Add restitution to `RigidBody`.
- [x] Allow configurable restitution through the constructor.
- [x] Add a restitution setter.
- [x] Validate restitution values between 0 and 1.
- [x] Use minimum restitution for circle-circle collisions.
- [x] Use minimum restitution for plane collisions (`min(body, plane)`).
- [x] Test different restitution values.
- [x] Test perfectly elastic collisions.
- [x] Visualize different bounce behaviours using SDL2.

## Phase 8 — Material Properties and Friction

- [x] Implement `Material` class.
- [x] Add restitution to `PlaneCollider`.
- [x] Add static friction.
- [x] Add dynamic friction.
- [x] Implement material combination rules.
- [x] Implement circle-circle friction.
- [x] Implement circle-plane friction.
- [x] Test collisions between different materials.
- [x] Test surface-dependent friction behaviour.
- [x] Visualize different surface materials using SDL2.

## Phase 9 — Rotational Rigid Body Physics

- [x] Implement angular velocity.
- [x] Implement angular acceleration.
- [x] Implement torque.
- [x] Implement moment of inertia for solid disks.
- [x] Implement inverse moment of inertia.
- [x] Implement force application at a point.
- [x] Integrate angular motion.
- [x] Include rotational effects in collision impulses.
- [x] Implement frictional impulses that generate spin.
- [x] Test rotational physics.
- [x] Visualize rotation using markers.
- [x] Correct rotation visualization to match mathematical convention.

## Phase 10 — Bounded Simulation and Static Boundaries

- [x] Add vertical wall colliders.
- [x] Create independent bounded simulation panels.
- [x] Test collisions against left and right walls.
- [x] Verify wall collision response.
- [x] Verify existing collision tests after adding walls.

## Phase 11 — Damping, Rolling Resistance and Resting Contact

- [x] Implement linear damping.
- [x] Implement angular damping.
- [x] Add rolling resistance coefficient to `Material`.
- [x] Implement simplified rolling resistance.
- [x] Prevent rolling resistance from reversing horizontal velocity.
- [x] Implement gravity-based support impulse approximation.
- [x] Use support impulses for resting-contact friction.
- [x] Include friction-generated angular motion.
- [x] Test resting-contact friction.
- [x] Test rolling resistance behaviour.
- [x] Test bodies losing horizontal velocity.
- [x] Compare behaviour across different surface materials.
- [x] Verify all existing tests after integration.
- [x] Verify simulation behaviour using SDL2.

## Phase 12 — Improved Collision System & Persistent Solver

- [x] Improve collision stability.
- [x] Implement persistent contact constraints (`Contact`, `contactCache` keyed by body/plane/manifold index).
- [x] Implement iterative collision resolution (`ContactSolver` Sequential Impulses).
- [x] Replace gravity-based support impulse hack with accumulated normal impulse Coulomb friction clamping.
- [x] Add warm starting with timestep-ratio (`dtScale`) scaling.
- [x] Add pre-warm-start `prepareContact` restitution velocity threshold (`-0.5 m/s`) to eliminate resting micro-bounce.
- [x] Implement 2-point `ContactManifold` generation with tangent ordering for flat edge stability.
- [x] Implement iterative positional correction (`positionIterations = 4`) recomputing current overlaps.
- [x] Implement broad-phase collision detection (`BroadPhase` 1D Sweep-and-Prune on world AABBs).
- [x] Improve numerical stability (symmetrical friction clamping, contact manifold hysteresis).
- [x] Expand collision stress testing (inclined plane rolling/slipping, tall stacks, 100-body stress benchmark).
- [x] Create dedicated `ContactSolverTests`.
- [x] Implement continuous collision detection (CCD / swept Time-of-Impact) for tunneling prevention (`CollisionDetector::computeDistance`, `computePlaneDistance`, `computeTimeOfImpact`, `computePlaneTimeOfImpact` using Conservative Advancement, plus `PhysicsWorld` swept TOI substepping).
- [x] Upgrade warm starting with geometric feature IDs across shifting manifolds (`CollisionInfo::featureId`, `ContactKey::featureId`, vertex/edge preservation in `clipSegmentToHalfSpace`).
- [x] Handle extreme-speed projectile tunneling scenarios cleanly (`RigidBody::setBullet`, automatic high-speed sweep threshold, and `StepStats::continuousCollisionCount`).

## Phase 13 — Additional Collision Shapes

- [x] Implement `AABBCollider` (non-rotating axis-aligned boxes).
- [x] Implement `OBBCollider` (rotating oriented bounding boxes with rectangle inertia).
- [x] Implement `PolygonCollider` (arbitrary convex polygons with winding normalization, centroid recentering, convexity validation, and `makeRegular`).
- [x] Implement `CapsuleCollider` (stadium shape with world endpoint helpers and composite parallel-axis inertia).
- [x] Implement circle-vs-AABB, circle-vs-OBB, circle-vs-polygon, and circle-vs-capsule detection.
- [x] Implement polygon/OBB/AABB SAT + Sutherland-Hodgman edge clipping for 2-point manifolds.
- [x] Implement capsule-vs-plane, capsule-vs-capsule, and capsule-vs-polygon/OBB/AABB manifolds.
- [x] Improve collision shape management via `ColliderType` and unified `CollisionDetector` / `BroadPhase` dispatch.
- [x] Implement shape-specific moment of inertia calculations (disk, rectangle, arbitrary convex polygon, composite capsule).

## Phase 13B — Diagnostics, Telemetry & Island Sleeping

- [x] Expand `PhysicsDiagnostics` with kinetic energy, gravitational potential energy, total mechanical energy, linear momentum, angular momentum, and max speeds.
- [x] Create dedicated `PhysicsDiagnosticsTests`.
- [x] Add `PhysicsWorld::StepStats` per-step telemetry (`broadPhasePairCount`, `activeContactCount`, `warmStartedContactCount`, `sleepingBodyCount`, `maxPenetration`, `averagePenetration`).
- [x] Implement body sleep state (`awake`, `allowSleep`, `sleepTimer`) with guarded wake-on-mutation so resting forces do not reset timers.
- [x] Implement `timeToSleep` velocity/angular hysteresis (prevents freezing at trajectory apexes).
- [x] Implement Union-Find island sleeping so connected stacks sleep and wake coherently without wake/sleep ping-pong cycles.
- [x] Implement `contactCache` wake propagation (support removal) and multi-hop narrow-phase wake cascades.

## Phase 14 — Engine Architecture and Rendering

- [x] Separate rendering from `src/main.cpp` (`include/Renderer/`, `src/Renderer/`).
- [x] Build a dedicated RAII SDL2 rendering module (`Renderer`) with world-to-screen / screen-to-world camera support.
- [x] Improve debugging visualization (toggleable broad-phase AABBs, velocity vectors, center-of-mass markers).
- [x] Visualize sleeping vs. awake bodies distinctly (`RenderOptions::highlightSleepingBodies`).
- [x] Add interactive simulation controls (pause/step, reset, overlay toggles, cursor shape spawning).
- [x] Visualize active contact points, contact normals, and per-step impulse magnitudes on-screen (`RenderOptions::drawContacts`).
- [x] Add interactive cursor drag-picking (`CollisionDetector::isPointInsideBody`, `PhysicsWorld::findBodyAtPoint`, `DistanceJoint` spring tether).
- [x] Add configurable UI/scene preset switcher (`F1`–`F4` / `Tab` + clickable HUD preset bar across Mixed Sandbox, High-Speed CCD Lab, Pyramid Stacking, and Joints Showcase, plus live CCD toggle `T` and projectile launcher `F`).

## Phase 15 — Constraints, Joints & Spatial Queries

- [x] Implement constraint-based bilateral joints inside the `PhysicsWorld` sequential impulse loop (`prepare`, `warmStart`, `solveVelocity`, `solvePosition`).
- [x] Upgrade `PhysicsWorld` to split velocity/position integration (`integrateVelocities` → solve velocities → `integratePositions` → solve positions).
- [x] Implement `DistanceJoint` for rigid pendulum rods (`frequencyHz = 0`) with position drift correction.
- [x] Implement unconditionally stable soft damped springs (`DistanceJoint` with `frequencyHz > 0`, `dampingRatio >= 0`).
- [x] Implement `RevoluteJoint` (2-DOF coupled $2\times 2$ hinge pin, optional speed/torque-limited motor, `collideConnected` filtering, and joint-island sleeping).
- [x] Add rotational limits (`lowerAngle`, `upperAngle`, `enableLimit`) to `RevoluteJoint` with unilateral clamping and angular position correction.
- [x] Implement `WeldJoint` (3-DOF $3\times 3$ coupled lock plus optional flexible bending via `frequencyHz` / `dampingRatio`).
- [x] Implement `PrismaticJoint` (1-DOF axis slider with moving lever arm, linear travel limits `[lower, upper]`, and force-clamped linear motor).
- [x] Render `DistanceJoint`, `RevoluteJoint`, `WeldJoint`, and `PrismaticJoint` in `Renderer` and verify with `JointTests`.
- [x] Explore pulley, gear, and wheel suspension constraints (`PulleyJoint` with mechanical-advantage ratio, `GearJoint` coupling any two `RevoluteJoint`/`PrismaticJoint` coordinates, and `WheelJoint` damped suspension spring + travel limits + drive motor).
- [x] Implement raycasting and AABB / point / shape overlap queries (`CollisionDetector::raycastBody`/`raycastPlane`/`checkAABBOverlap`/`checkShapeOverlap`, `PhysicsWorld::raycast`/`raycastAll`/`queryAABB`/`queryPoint`/`queryShape`, plus live `L` cursor laser).
- [x] Implement collision filtering (`categoryBits`, `maskBits`, `groupIndex` in `CollisionFilter`) and non-resolving sensor/trigger colliders (`RigidBody::setSensor`, `SensorOverlapEvent` Begin/Active/End lifecycle, translucent sensor rendering).
- [x] Explore Verlet / position-based soft bodies and composite compound shapes (multiple colliders attached to one `RigidBody`: `CompoundCollider` with CoM recentering & parallel-axis inertia, `SoftBody` Verlet + PBD distance/area constraints + two-way rigid coupling, and Preset `F5`).

## Phase 16 — Future 3D Expansion

- [ ] Study 3D physics mathematics and spatial transforms.
- [ ] Implement `Vector3` and `Matrix3x3` mathematics.
- [ ] Study quaternion-based orientation integration and normalization.
- [ ] Design a 3D rigid body architecture with $3 \times 3$ world inertia tensors.
- [ ] Explore 3D collision detection (GJK + EPA, 3D clipping manifolds).
- [ ] Explore expansion into a 3D physics engine.

---

## Current Development Status

Completed milestones:

1. Project setup and CMake/Ninja/MSYS2 build configuration.
2. `Vector2` math library.
3. `RigidBody` linear and rotational dynamics with exponential damping.
4. `PhysicsWorld` fixed-timestep simulation and multi-plane boundaries.
5. Restitution and `Material` friction coefficients.
6. Iterative sequential impulse `ContactSolver`, warm starting, 2-point `ContactManifold` clipping, and iterative position correction.
7. Broad-phase Sweep-and-Prune (`BroadPhase`).
8. Multi-shape collision pipeline (`CircleCollider`, `AABBCollider`, `OBBCollider`, `PolygonCollider`, `CapsuleCollider`, `PlaneCollider`) with shape-specific inertia.
9. Energy/momentum `PhysicsDiagnostics` and per-step `StepStats`.
10. Island-based body sleeping and wake propagation.
11. Dedicated RAII SDL2 `Renderer` module with debug overlays and interactive controls.
12. Bilateral joints (`DistanceJoint` rods & damped springs, `RevoluteJoint` hinges/motors/limits, `WeldJoint` rigid & flexible welds, `PrismaticJoint` sliders/limits/motors) and split velocity/position integration.
13. Geometric feature-ID warm starting across shifting contact manifolds and Continuous Collision Detection (swept Conservative-Advancement Time-of-Impact substepping for high-speed projectiles).
14. Configurable scene preset switcher (`F1`–`F4` / `Tab` / clickable HUD status bar) with live CCD toggling and projectile firing.
15. Extended constraint joints (`PulleyJoint` block-and-tackle, `GearJoint` coupled revolute/prismatic coordinates, `WheelJoint` damped suspension + limits + motor).
16. Shape/world raycasting (`raycast`, `raycastAll`) and spatial queries (`queryAABB`, `queryPoint`, `queryShape`) across all collider shapes and planes, with live `L` raycast laser.
17. Collision filtering (`CollisionFilter` with `categoryBits`, `maskBits`, `groupIndex`) across bodies/planes/CCD/spatial queries and non-resolving sensor triggers (`Begin`/`Active`/`End` events).
18. Composite `CompoundCollider` (multi-child rigid shapes with parallel-axis CoM/inertia) and Verlet/Position-Based `SoftBody` (ropes, cloth grids, area-preserving squishy blobs with two-way rigid coupling) showcased in Preset `F5`.

All **9** current test suites pass (`Vector2Tests`, `RigidBodyTests`, `PhysicsWorldTests`, `CollisionTests`, `MaterialTests`, `RotationalPhysicsTests`, `ContactSolverTests`, `PhysicsDiagnosticsTests`, `JointTests`).

Current focus:

**Phase 15 is complete! Ready for Phase 16 (3D Mathematics & Architecture) or further 2D polish.**
