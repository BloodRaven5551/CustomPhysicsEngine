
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
- [x] Register multiple static planes.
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
- [x] Support multiple plane boundaries per world.
- [x] Support horizontal floors and vertical walls.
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

## Phase 8 — Material Properties and Friction

- [x] Implement Material class.
- [x] Add restitution to PlaneCollider.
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
- [x] Add rolling resistance coefficient to Material.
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

## Phase 12 — Improved Collision System

- [ ] Improve collision stability.
- [ ] Implement persistent contact constraints.
- [ ] Implement iterative collision resolution.
- [ ] Improve resting-contact handling.
- [ ] Implement broad-phase collision detection.
- [ ] Implement continuous collision detection.
- [ ] Handle fast-moving objects.
- [ ] Improve numerical stability.
- [ ] Expand collision stress testing.

## Phase 13 — Additional Collision Shapes

- [ ] Implement box colliders.
- [ ] Implement polygon colliders.
- [ ] Implement circle-polygon collision detection.
- [ ] Implement polygon-polygon collision detection.
- [ ] Improve collision shape management.
- [ ] Implement shape-specific moment of inertia calculations.

## Phase 14 — Engine Architecture and Rendering

- [ ] Separate rendering from the application entry point.
- [ ] Build a dedicated rendering module.
- [ ] Improve debugging visualization.
- [ ] Add collision boundary visualization.
- [ ] Add physics property visualization.
- [ ] Improve simulation controls.
- [ ] Add configurable simulation parameters.

## Phase 15 — Constraints and Advanced Physics

- [ ] Explore constraint-based physics.
- [ ] Implement joints.
- [ ] Implement springs.
- [ ] Explore soft-body physics.
- [ ] Study constraint solving techniques.
- [ ] Improve material and contact models.

## Phase 16 — Future 3D Expansion

- [ ] Study 3D physics mathematics.
- [ ] Implement Vector3 mathematics.
- [ ] Study quaternion-based rotation.
- [ ] Design a 3D rigid body architecture.
- [ ] Explore 3D collision detection.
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
8. Material properties and friction.
9. Rotational rigid body physics.
10. Bounded simulation using vertical wall colliders.
11. Linear and angular damping.
12. Rolling resistance.
13. Gravity-based support impulse approximation.
14. Resting-contact friction.

All six current test suites pass.

Current focus:

**Improving collision stability and implementing a more advanced contact and collision-solving system.**
