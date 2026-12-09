
# Custom Physics Engine — Roadmap

This document tracks the development progress of the custom 2D physics engine.

The engine is being developed incrementally, starting with fundamental mathematics and physics systems.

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

- [x] Implement Vector2 class.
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
- [x] Create Vector2 unit tests.

## Phase 3 — Rigid Body Dynamics

- [x] Implement RigidBody class.
- [x] Store position, velocity and acceleration.
- [x] Implement mass and inverse mass.
- [x] Implement force accumulation.
- [x] Implement force-based acceleration.
- [x] Implement semi-implicit Euler integration.
- [x] Reset accumulated forces after updates.
- [x] Support static bodies using zero inverse mass.
- [x] Create RigidBody unit tests.

## Phase 4 — Physics World

- [x] Implement PhysicsWorld.
- [x] Register rigid bodies.
- [x] Implement gravity.
- [x] Integrate rigid bodies into the world.
- [x] Implement fixed timestep simulation.
- [x] Implement time accumulator.
- [x] Create PhysicsWorld unit tests.

## Phase 5 — Collision Detection

- [x] Implement CircleCollider.
- [x] Implement circle-circle collision detection.
- [x] Calculate collision normals.
- [x] Calculate penetration depth.
- [x] Handle circles with identical centres.
- [x] Implement PlaneCollider.
- [x] Implement circle-plane collision detection.
- [x] Integrate collision detection into PhysicsWorld.
- [x] Create collision detection tests.

## Phase 6 — Collision Resolution

- [x] Implement CollisionResolver.
- [x] Calculate relative velocity.
- [x] Calculate collision impulses.
- [x] Support static bodies during collisions.
- [x] Implement positional correction.
- [x] Prevent impulses between separating bodies.
- [x] Implement circle-plane collision response.
- [x] Integrate collision resolution into PhysicsWorld.
- [x] Create collision resolution tests.

## Phase 7 — Restitution

- [x] Add restitution to RigidBody.
- [x] Allow configurable restitution through the constructor.
- [x] Add a restitution setter.
- [x] Validate restitution values between 0 and 1.
- [x] Use minimum restitution for circle-circle collisions.
- [x] Use body restitution for circle-plane collisions.
- [x] Test different restitution values.
- [x] Test perfectly elastic collisions.
- [x] Visualize different bounce behaviours using SDL2.

## Phase 8 — Material Properties

- [ ] Implement PhysicsMaterial.
- [ ] Add restitution to PlaneCollider.
- [ ] Add static friction.
- [ ] Add dynamic friction.
- [ ] Implement material combination rules.
- [ ] Test collisions between different materials.
- [ ] Test surface-dependent bouncing.

## Phase 9 — Improved Collision System

- [ ] Improve collision stability.
- [ ] Implement iterative collision resolution.
- [ ] Improve contact handling.
- [ ] Implement broad-phase collision detection.
- [ ] Implement continuous collision detection.
- [ ] Handle fast-moving objects.
- [ ] Improve numerical stability.

## Phase 10 — Advanced Rigid Body Physics

- [ ] Implement angular velocity.
- [ ] Implement angular acceleration.
- [ ] Implement torque.
- [ ] Implement moment of inertia.
- [ ] Implement rotational collision response.
- [ ] Implement frictional impulses.

## Phase 11 — Additional Collision Shapes

- [ ] Implement box colliders.
- [ ] Implement polygon colliders.
- [ ] Implement circle-polygon collision detection.
- [ ] Implement polygon-polygon collision detection.
- [ ] Improve collision shape management.

## Phase 12 — Engine Architecture and Rendering

- [ ] Separate rendering from the application entry point.
- [ ] Build a dedicated rendering module.
- [ ] Improve debugging visualization.
- [ ] Add collision boundary visualization.
- [ ] Add physics property visualization.
- [ ] Improve simulation controls.

## Phase 13 — Future Expansion

- [ ] Explore soft-body physics.
- [ ] Explore constraint-based physics.
- [ ] Explore joints and springs.
- [ ] Study 3D physics mathematics.
- [ ] Design a 3D physics architecture.
- [ ] Explore expansion into a 3D physics engine.

---

## Current Development Status

Completed milestones:

1. Project setup and build configuration.
2. Vector mathematics.
3. Rigid body dynamics.
4. Physics world and fixed timestep.
5. Circle and plane collision detection.
6. Impulse-based collision resolution.
7. Configurable restitution.

Current focus:

**Material properties and surface-dependent collision behaviour.**
