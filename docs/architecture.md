
# Custom Physics Engine — Architecture

## 1. Overview

Custom Physics Engine is a 2D physics engine written in C++.

The project aims to implement the fundamental systems behind a physics engine from scratch, including:

- Vector mathematics
- Rigid body dynamics
- Force and gravity simulation
- Collision detection
- Collision resolution
- Static boundaries
- Material properties

SDL2 is currently used for visualizing the physics simulation.

The engine is designed with modularity and future extensibility in mind.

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
│   │   ├── RigidBody.h
│   │   └── PhysicsWorld.h
│   │
│   ├── Collision/
│   │   ├── CircleCollider.h
│   │   ├── PlaneCollider.h
│   │   ├── CollisionDetector.h
│   │   └── CollisionResolver.h
│   │
│   └── Renderer/
│
├── src/
│   ├── main.cpp
│   │
│   ├── Math/
│   │   └── Vector2.cpp
│   │
│   ├── Physics/
│   │   ├── RigidBody.cpp
│   │   └── PhysicsWorld.cpp
│   │
│   └── Collision/
│       ├── PlaneCollider.cpp
│       ├── CollisionDetector.cpp
│       └── CollisionResolver.cpp
│
├── tests/
│   ├── Vector2Tests.cpp
│   ├── RigidBodyTests.cpp
│   ├── PhysicsWorldTests.cpp
│   └── CollisionTests.cpp
│
└── docs/
    ├── architecture.md
    ├── physics-concepts.md
    └── roadmap.md
```

## 3. Core Modules

### 3.1 Math Module

Location: `include/Math/` and `src/Math/`

Contains mathematical utilities used throughout the engine.

Currently implemented:

- Vector addition and subtraction
- Scalar multiplication and division
- Magnitude and squared magnitude
- Normalization
- Dot product
- 2D cross product
- Distance calculation
- Compound assignment operators

The Vector2 class is the foundation of the engine's 2D mathematical operations.

### 3.2 Physics Module

Location: `include/Physics/` and `src/Physics/`

Contains the main physics simulation systems.

#### RigidBody

Represents a physical object in the simulation.

Stores:

- Position
- Velocity
- Acceleration
- Accumulated force
- Mass
- Inverse mass
- Restitution
- Circle collider

Responsibilities:

- Applying external forces
- Calculating acceleration
- Updating velocity
- Updating position
- Exposing physical properties

The engine currently uses semi-implicit Euler integration.

A body with zero mass is treated as static through an inverse mass of zero.

#### PhysicsWorld

Manages the physics simulation.

Responsibilities:

- Registering rigid bodies
- Registering static planes
- Applying gravity
- Updating rigid bodies
- Detecting collisions between bodies
- Detecting collisions between bodies and planes
- Invoking collision resolution
- Maintaining a fixed simulation timestep

The PhysicsWorld stores non-owning pointers to registered bodies and planes. Their lifetime must therefore exceed their registration in the world.

### 3.3 Collision Module

Location: `include/Collision/` and `src/Collision/`

Responsible for detecting and resolving collisions.

#### CircleCollider

Represents a circular collision boundary.

Currently used by RigidBody.

#### PlaneCollider

Represents an infinite static plane.

Stores:

- Normal vector
- Signed plane distance

The normal is normalized when the plane is constructed.

#### CollisionDetector

Calculates collision information.

Currently supports:

- Circle-circle collision detection
- Circle-plane collision detection

Collision information contains:

- Collision status
- Collision normal
- Penetration depth

#### CollisionResolver

Handles the physical response after a collision.

Currently supports:

- Collision impulses
- Restitution
- Positional correction
- Static body handling
- Circle-plane collision response


### Friction Resolution

The CollisionResolver handles friction impulses during collisions.

It supports:
- Static friction
- Dynamic friction
- Circle-circle friction
- Circle-plane friction

Friction coefficients are obtained from the Material class.

When two objects collide, their effective friction coefficients are calculated using the geometric mean of their individual coefficients.

The resolver applies a friction impulse based on the tangential relative velocity and the normal collision impulse.


### 3.4 Renderer

SDL2 is currently used directly in `main.cpp` to visualize the simulation.

The renderer displays:

- Circular rigid bodies
- Static boundaries
- Different restitution behaviours

A separate rendering module can be developed as the engine grows.

## 4. Physics Simulation Pipeline

The current simulation follows this sequence:

1. The application calculates frame delta time.
2. PhysicsWorld accumulates the elapsed time.
3. The world advances in fixed simulation steps.
4. Gravity is applied to dynamic bodies.
5. Rigid bodies update using force integration.
6. Circle-circle collisions are detected.
7. Circle-plane collisions are detected.
8. CollisionResolver calculates impulses and positional corrections.
9. The updated positions are rendered using SDL2.

## 5. Collision Handling

### Circle-Circle

The engine calculates the distance between two circle centres.

A collision occurs when:

```text
distance <= radiusA + radiusB
```

The collision normal points from the first body towards the second body.

Penetration depth is calculated as:

```text
penetration = radiusA + radiusB - distance
```

### Circle-Plane

The plane is represented by:

```text
normal . position = distance
```

The collision detector calculates the signed distance from the circle centre to the plane.

The current implementation uses the plane normal to define the permitted side of the boundary and calculates penetration using the circle radius and signed distance.

## 6. Collision Resolution

The resolver uses an impulse-based approach.

For circle-circle collisions:

- Relative velocity is calculated.
- Velocity along the collision normal is determined.
- An impulse is applied when the bodies are approaching.
- Positional correction reduces overlap.

The effective restitution for two rigid bodies is currently the minimum of their restitution values.

For circle-plane collisions, the rigid body's restitution is used.

## 7. Integration Method

The engine currently uses semi-implicit Euler integration.

Acceleration is calculated from the accumulated force:

```text
acceleration = force * inverseMass
```

Velocity is updated:

```text
velocity += acceleration * deltaTime
```

Position is updated:

```text
position += velocity * deltaTime
```

After integration, the accumulated force is cleared.

## 8. Fixed Timestep

PhysicsWorld uses a fixed timestep of:

```text
1 / 60 seconds
```

The accumulator allows the rendering frame rate and physics update frequency to operate independently.

The SDL application also limits unusually large frame delta times.

## 9. Current Limitations

The current engine has the following limitations:

- Only circular rigid bodies are supported.
- Static boundaries are represented by infinite planes.
- No friction model is implemented.
- Plane restitution is not independently configurable.
- No angular motion or rotational dynamics.
- No continuous collision detection.
- No broad-phase collision detection.
- No soft-body simulation.
- Collision resolution currently uses a single pass.
- PhysicsWorld uses non-owning raw pointers.

## 10. Design Goals

The engine is being developed incrementally.

The primary goals are:

- Understand and implement physics systems from first principles.
- Maintain modular and testable code.
- Separate physics logic from visualization.
- Build a reliable 2D physics foundation.
- Keep the architecture extensible for future features.
