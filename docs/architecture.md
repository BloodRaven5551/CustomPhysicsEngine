# Custom Physics Engine — Architecture

## 1. Overview

Custom Physics Engine is a modular 2D rigid-body physics engine written from scratch in C++20.

The engine implements core physics systems from first principles:

- 2D vector mathematics (`Vector2`)
- Rigid body linear and rotational dynamics with semi-implicit Euler integration
- Shape-specific collision shapes (`CircleCollider`, `AABBCollider`, `OBBCollider`, `PolygonCollider`, `CapsuleCollider`, `PlaneCollider`)
- Broad-phase Sweep-and-Prune (`BroadPhase`)
- Narrow-phase SAT, Sutherland-Hodgman manifold clipping, and segment distance queries (`CollisionDetector`)
- Iterative sequential impulse constraint solver with Coulomb friction, warm starting, and iterative position correction (`ContactSolver`)
- Connected-component (island) sleeping and wake propagation (`PhysicsWorld`)
- Energy, momentum, and per-step solver diagnostics (`PhysicsDiagnostics`, `PhysicsWorld::StepStats`)

SDL2 visualization is decoupled from physics simulation through the dedicated `Renderer` module (`include/Renderer/`, `src/Renderer/`), leaving `src/main.cpp` focused on scene setup and the interactive fixed-timestep loop.

---

## 2. Project Structure

```text
CustomPhysicsEngine/
│
├── CMakeLists.txt
├── README.md
├── .gitignore
│
├── include/
│   ├── Math/
│   │   └── Vector2.h
│   │
│   ├── Physics/
│   │   ├── DistanceJoint.h
│   │   ├── Material.h
│   │   ├── PhysicsDiagnostics.h
│   │   ├── PhysicsWorld.h
│   │   ├── PrismaticJoint.h
│   │   ├── RevoluteJoint.h
│   │   ├── RigidBody.h
│   │   └── WeldJoint.h
│   │
│   ├── Collision/
│   │   ├── AABBCollider.h
│   │   ├── BroadPhase.h
│   │   ├── CapsuleCollider.h
│   │   ├── CircleCollider.h
│   │   ├── CollisionDetector.h
│   │   ├── CollisionResolver.h
│   │   ├── Contact.h
│   │   ├── ContactSolver.h
│   │   ├── OBBCollider.h
│   │   ├── PlaneCollider.h
│   │   └── PolygonCollider.h
│   │
│   └── Renderer/
│       └── Renderer.h
│
├── src/
│   ├── main.cpp
│   │
│   ├── Renderer/
│   │   └── Renderer.cpp
│   │
│   ├── Math/
│   │   └── Vector2.cpp
│   │
│   ├── Physics/
│   │   ├── DistanceJoint.cpp
│   │   ├── Material.cpp
│   │   ├── PhysicsDiagnostics.cpp
│   │   ├── PhysicsWorld.cpp
│   │   ├── PrismaticJoint.cpp
│   │   ├── RevoluteJoint.cpp
│   │   ├── RigidBody.cpp
│   │   └── WeldJoint.cpp
│   │
│   └── Collision/
│       ├── BroadPhase.cpp
│       ├── CapsuleCollider.cpp
│       ├── CollisionDetector.cpp
│       ├── CollisionResolver.cpp
│       ├── ContactSolver.cpp
│       ├── PlaneCollider.cpp
│       └── PolygonCollider.cpp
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

### 3.1 Math Module

Location: `include/Math/` and `src/Math/`

- `Vector2`: addition, subtraction, scalar multiplication/division, compound assignment, magnitude/squared magnitude, zero-safe normalization, dot product, 2D scalar cross product (`a.x * b.y - a.y * b.x`), and Euclidean distance.

### 3.2 Physics Module

Location: `include/Physics/` and `src/Physics/`

#### Material

- Stores `restitution`, `staticFriction`, `dynamicFriction`, and `rollingResistance`.
- Enforces invariant validation (`restitution` in `[0, 1]`, non-negative friction, `dynamicFriction <= staticFriction`).

#### RigidBody

Represents a dynamic or static rigid body in 2D space.

- **Kinematics & Mass:** `position`, `velocity`, `acceleration`, `force`, `mass`, `inverseMass`, `rotation`, `angularVelocity`, `angularAcceleration`, `torque`, `momentOfInertia`, `inverseMomentOfInertia`.
- **Damping & Material:** `linearDamping`, `angularDamping` (applied exponentially via `exp(-c * deltaTime)`), and `Material`.
- **Collider & Inertia:** `ColliderType` (`Circle`, `AABB`, `OBB`, `Polygon`, `Capsule`). Each constructor sets shape-appropriate moment of inertia (`0` for static bodies with `mass == 0`, and `0` angular response for non-rotating `AABB`).
- **Sleep State:** `awake`, `allowSleep`, `sleepTimer`. State-mutating APIs (`applyForce`, `applyTorque`, `setPosition`, `setVelocity`, `setRotation`, `setAngularVelocity`) wake sleeping bodies only when `!awake` so resting forces do not reset `sleepTimer` on already-awake bodies.

#### PhysicsWorld

Manages bodies, static planes, broad-phase culling, persistent contact caching, iterative solving, sleeping, and diagnostics.

- Stores non-owning `RigidBody*` and `PlaneCollider*` pointers.
- Uses fixed timestep accumulation (`fixedTimeStep = 1.0f / 60.0f`).
- Configurable `solverIterations` (default `10`), `positionIterations` (default `4`), `warmStartingEnabled` (default `true`), and `sleepingEnabled` (default `true`, with `linearSleepThreshold = 0.02f`, `angularSleepThreshold = 0.04f`, `timeToSleep = 0.5f`).
- Maintains `contactCache` keyed by `(bodyA, bodyB, plane, manifoldIndex)` to warm-start persistent contacts across frames.
- Publishes per-step telemetry via `PhysicsWorld::StepStats` (`broadPhasePairCount`, `activeContactCount`, `warmStartedContactCount`, `sleepingBodyCount`, `maxPenetration`, `averagePenetration`, `lastTimeStep`, `solverIterationsUsed`).

#### PhysicsDiagnostics

Stateless telemetry helpers operating over `std::vector<RigidBody>`:

- Total kinetic energy (translational + rotational)
- Total gravitational potential energy relative to a reference point
- Total mechanical energy
- Total linear momentum and total angular momentum
- Maximum linear and angular speeds

### 3.3 Collision Module

Location: `include/Collision/` and `src/Collision/`

#### Colliders

- **`CircleCollider`**: radius, solid-disk inertia $I = \frac{1}{2}mr^2$.
- **`AABBCollider`**: axis-aligned box with half-extents (`halfWidth`, `halfHeight`), non-rotating ($I^{-1} = 0$).
- **`OBBCollider`**: oriented box with world axes and rectangle inertia $I = \frac{1}{12}m(w^2 + h^2)$.
- **`PolygonCollider`**: arbitrary convex polygon with automatic positive-winding normalization, centroid recentering, convexity verification, `makeRegular(sides, radius)` factory, and exact polygon moment of inertia.
- **`CapsuleCollider`**: rounded line segment (`radius`, `halfLength`) with composite rectangle + semicircle inertia via parallel-axis theorem.
- **`PlaneCollider`**: infinite one-sided half-space boundary (`normal`, `distance`, restitution, static/dynamic friction).

#### BroadPhase

- Computes tight world-space bounding boxes (`WorldAABB`) for every collider type (including rotated `OBB`, `Polygon`, and `Capsule`).
- Performs 1D Sweep-and-Prune sorted on `min.x` (filtering static-static pairs) to output canonical `BroadPhasePair` candidates.

#### CollisionDetector

- Unified dispatchers `getCollisionInfo(bodyA, bodyB)`, `getCollisionManifold(bodyA, bodyB)`, `getPlaneCollisionInfo(body, plane)`, and `getPlaneCollisionManifold(body, plane)`.
- Generates 1-to-2 point `ContactManifold` structures:
  - SAT + Sutherland-Hodgman edge clipping for `OBB`/`AABB`/`Polygon` pairs (when not pure AABB-AABB).
  - Segment-to-segment and segment-to-polygon closest-point + parallel clipping for `Capsule` pairs.
  - Exact edge/Voronoi-vertex distance and interior half-space push-out for `Circle` vs `OBB`/`Polygon`/`Capsule`.
  - Tangent-sorted manifold points so `manifoldIndex` stays coherent for warm starting.

#### Contact & ContactSolver

- `Contact` links interacting bodies/planes, `manifoldIndex`, `CollisionInfo`, `accumulatedNormalImpulse`, `accumulatedTangentImpulse`, and `restitutionTargetVelocity`.
- `ContactSolver` implements sequential impulse velocity resolution (`prepareContact`, `warmStart`, `solveNormalImpulse`, `solveFrictionImpulse`) with effective rotational mass, Coulomb static/dynamic friction clamping on total accumulated normal impulse, restitution velocity threshold (`-0.5 m/s`), and iterative positional correction (`percent = 0.8f`, `slop = 0.01f`).
- Legacy single-pass `CollisionResolver` remains preserved for standalone impulse tests (`CollisionTests`, `RotationalPhysicsTests`).

### 3.4 Renderer Module

Location: `include/Renderer/` and `src/Renderer/`

- **`Renderer`**: RAII owner of `SDL_Window` and `SDL_Renderer` (initializing SDL video cleanly and releasing resources deterministically on destruction).
- Provides world-to-screen / screen-to-world coordinate transforms (`pixelsPerUnit`, `cameraOffset`), frame lifecycle (`beginFrame`, `endFrame`), infinite plane rendering (`drawPlane`), shape-aware rigid-body rendering (`Circle`, `AABB`, `OBB`, `Polygon`, `Capsule`), constraint rendering (`drawDistanceJoint` rods/coils, `drawRevoluteJoint` pins, `drawWeldJoint` plates, `drawPrismaticJoint` rails/sliders), and interactive gizmos (`drawContactGizmos`, `drawDragTether`).
- Configurable `RenderOptions` overlays:
  - `highlightSleepingBodies`: dims sleeping dynamic bodies so island transitions are directly visible.
  - `drawBroadPhaseAABBs`: draws Sweep-and-Prune world bounding boxes from `BroadPhase::computeBodyAABB`.
  - `drawVelocityVectors`: draws scaled velocity vectors on dynamic bodies.
  - `drawCenterMarkers`: draws center-of-mass crosshairs.
  - `drawContacts`: renders active contact points and normal-impulse arrows from `PhysicsWorld::getLastContactDebugInfo()`.
- **`src/main.cpp`**: cleanly isolated to scene setup (`setupDemoScene`), keyboard/mouse controls (pause/single-step/reset/overlay toggles/cursor spawning and left-drag spring picking), fixed-timestep stepping, and diagnostics output.

---

## 4. Physics Simulation Pipeline (`PhysicsWorld::update`)

Each fixed simulation step uses split velocity/position integration so velocity constraints resolve gravity before position integration (eliminating resting sag and allowing damped springs under gravity to reach exact $v = 0$ equilibrium):

1. **Cached & Joint Wake Propagation:** Wake bodies attached to active motorized joints (`RevoluteJoint` angular motors and `PrismaticJoint` linear motors), then propagate wakefulness across `contactCache`, `DistanceJoint`, `RevoluteJoint`, `WeldJoint`, and `PrismaticJoint` links until closure.
2. **Forces & Velocity Integration:** Apply gravity and `Circle`-on-plane rolling resistance to awake dynamic bodies, integrate velocities + exponential damping (`RigidBody::integrateVelocities`), and clear forces/torques.
3. **Broad-Phase & Collision Suppression:** Compute world AABBs and run Sweep-and-Prune (`BroadPhase::findCandidatePairs`), skipping pairs connected by joints with `collideConnected == false`.
4. **Narrow-Phase & Impact Cascade Waking:** Iteratively evaluate active candidate pairs (`wokeFromCollision` loop), waking sleeping partners on impact and appending `ContactManifold` entries, then evaluate awake bodies against planes.
5. **Preparation & Warm Starting:** Prepare contacts and active joints (`DistanceJoint`, `RevoluteJoint`, `WeldJoint`, `PrismaticJoint`), and apply cached impulses scaled by `dtScale`.
6. **Sequential Impulse Velocity Loop:** Run `solverIterations` passes of `ContactSolver` normal/friction impulses and active joint velocity constraints.
7. **Position Integration:** Advance positions and rotations of awake dynamic bodies using constraint-resolved velocities (`RigidBody::integratePositions`).
8. **Iterative Position Correction:** Run `positionIterations` passes of contact overlap correction (`ContactSolver::correctPosition`) plus active joint position constraints (`solvePosition`).
9. **Contact Cache Update:** Store new accumulated impulses and preserve sleeping-sleeping contact entries.
10. **Island-Based Sleeping & Diagnostics:** Update per-body `sleepTimer`, group active contacts and joints into connected components via Union-Find (keeping motorized joint bodies awake), sleep whole islands once all members reach `timeToSleep`, and record `StepStats`.

---

## 5. Current Limitations

- Static boundaries are still infinite half-space planes (finite segments or static polygon/box bodies cover bounded ledges/ramps).
- No continuous collision detection (CCD / swept TOI) for very high-speed projectiles yet.
- No raycasts/spatial queries, collision layer bitmasks, or pulley/gear joints yet.
- `PhysicsWorld` stores non-owning raw pointers (`RigidBody*`, `PlaneCollider*`, joint pointers).
