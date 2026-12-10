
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
- Static and dynamic friction
- Rotational dynamics
- Linear and angular damping
- Rolling resistance
- Resting-contact friction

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
│   │   ├── PhysicsWorld.h
│   │   └── Material.h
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
│   │   ├── PhysicsWorld.cpp
│   │   └── Material.cpp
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
│   ├── CollisionTests.cpp
│   ├── MaterialTests.cpp
│   └── RotationalPhysicsTests.cpp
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
- Mass and inverse mass
- Rotation
- Angular velocity
- Angular acceleration
- Torque
- Moment of inertia and inverse moment of inertia
- Material properties
- Circle collider
- Linear damping
- Angular damping

Responsibilities:

- Applying external forces
- Applying forces at specific points
- Calculating torque
- Calculating linear acceleration
- Updating linear velocity and position
- Updating angular velocity and rotation
- Applying linear and angular damping
- Managing accumulated force and torque

The engine currently uses semi-implicit Euler integration for both linear and angular motion.

A body with zero mass is treated as static through an inverse mass of zero. Its inverse moment of inertia is also zero.

#### PhysicsWorld

Manages the physics simulation.

Responsibilities:

- Registering rigid bodies
- Registering multiple static planes
- Applying gravity
- Updating rigid bodies
- Detecting collisions between bodies
- Detecting collisions between bodies and planes
- Invoking collision resolution
- Maintaining a fixed simulation timestep
- Passing gravity and timestep information to plane collision resolution

Each PhysicsWorld stores non-owning pointers to registered bodies and planes. Their lifetime must therefore exceed their registration in the world.

### Linear Damping

RigidBody supports configurable linear damping.

- Damping is applied exponentially using `exp(-c * deltaTime)`.
- A damping coefficient of 0 disables damping.
- Higher coefficients reduce velocity faster.
- Static bodies are unaffected.
- Linear damping is applied during body integration.

### Angular Damping

RigidBody also supports configurable angular damping.

- Angular velocity is reduced exponentially.
- A coefficient of 0 disables angular damping.
- Higher coefficients reduce rotational velocity faster.
- Angular damping is separate from friction and collision response.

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
- Restitution
- Static friction
- Dynamic friction

The normal is normalized when the plane is constructed.

Planes are currently treated as one-sided boundaries. Their normals point towards the permitted side of the boundary.

Multiple PlaneCollider instances can be registered with a PhysicsWorld to construct floors and walls.

#### CollisionDetector

Calculates collision information.

Currently supports:

- Circle-circle collision detection
- Circle-plane collision detection

Collision information contains:

- Collision status
- Collision normal
- Penetration depth
- Contact point

#### CollisionResolver

Handles the physical response after a collision.

Currently supports:

- Normal collision impulses
- Restitution
- Positional correction
- Static body handling
- Circle-plane collision response
- Static and dynamic friction impulses
- Rotational collision response
- Resting-contact support impulses

### Friction Resolution

The CollisionResolver handles friction impulses during collisions.

It supports:

- Static friction
- Dynamic friction
- Circle-circle friction
- Circle-plane friction

Friction coefficients are obtained from the Material class for rigid bodies and from PlaneCollider for static surfaces.

When two objects collide, their effective friction coefficients are calculated using the geometric mean of their individual coefficients.

The resolver calculates friction impulses using tangential relative velocity and the available normal impulse.

Static friction is applied when the required tangential impulse is within the static friction limit. Otherwise, dynamic friction is used.

Friction impulses can affect both linear and angular velocity.

### Resting-Contact Resolution

The engine includes a gravity-based support impulse approximation for circle-plane contacts.

Unlike an ordinary impact impulse, a support impulse accounts for the force required to keep a body resting against a surface.

The plane collision resolver receives:

- Gravity vector
- Simulation timestep
- Collision information
- Rigid body and plane properties

It estimates the support impulse when the body is approximately resting against the plane and gravity pushes it into the surface.

The available friction impulse uses the greater of the impact and support impulse magnitudes.

This allows friction to reduce horizontal sliding even when the body is not undergoing a new impact.

This is currently an approximation, not a complete persistent contact constraint solver.

### Rotational Collision Response

Rigid bodies support rotational motion through:

- Angular velocity
- Angular acceleration
- Torque
- Moment of inertia
- Inverse moment of inertia

The engine calculates contact-point velocity using both linear and angular velocity.

Collision impulses can therefore affect both linear and angular motion.

Friction impulses can generate rotational motion, allowing collisions and surface contact to produce spin.

### Rolling Resistance

Material supports a configurable rolling resistance coefficient.

RigidBody applies a simplified rolling resistance model to oppose horizontal motion.

The implementation prevents rolling resistance from reversing horizontal velocity during a simulation step.

This provides basic resistance to rolling motion without implementing a complete contact-patch model.

### 3.4 Renderer

SDL2 is currently used directly in `main.cpp` to visualize the simulation.

The renderer displays:

- Circular rigid bodies
- Static floors and walls
- Different surface materials
- Rotational motion using markers on the balls
- Different friction behaviours
- Differences in linear and angular damping

A separate rendering module can be developed as the engine grows.

## 4. Physics Simulation Pipeline

The current simulation follows this sequence:

1. The application calculates frame delta time.
2. PhysicsWorld accumulates elapsed time.
3. The world advances in fixed simulation steps.
4. Gravity is applied to dynamic bodies.
5. Rigid bodies update using force and torque integration.
6. Linear and angular damping are applied.
7. Circle-circle collisions are detected.
8. Circle-plane collisions are detected.
9. CollisionResolver calculates normal and friction impulses.
10. Resting-contact support impulses are considered for plane contacts.
11. Linear and angular velocities are updated.
12. Positional correction reduces overlap.
13. Updated positions and rotations are rendered using SDL2.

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

The same collision system supports horizontal floors and vertical walls.

## 6. Collision Resolution

The resolver uses an impulse-based approach.

For circle-circle collisions:

- Relative contact velocity is calculated.
- Velocity along the collision normal is determined.
- A normal impulse is applied when the bodies are approaching.
- Tangential relative velocity is used to calculate friction impulses.
- Angular velocity is updated when impulses act away from the body centre.
- Positional correction reduces overlap.

For circle-plane collisions:

- The rigid body's restitution is used.
- The plane's material properties determine surface friction.
- Normal and tangential impulses are calculated.
- Gravity and timestep are used for the resting-contact support impulse approximation.
- Positional correction reduces penetration.

The effective restitution for two rigid bodies is currently the minimum of their restitution values.

## 7. Integration Method

The engine currently uses semi-implicit Euler integration.

Linear acceleration:

```text
acceleration = force * inverseMass
```

Linear velocity:

```text
velocity += acceleration * deltaTime
```

Position:

```text
position += velocity * deltaTime
```

Angular acceleration:

```text
angularAcceleration = torque * inverseMomentOfInertia
```

Angular velocity:

```text
angularVelocity += angularAcceleration * deltaTime
```

Rotation:

```text
rotation += angularVelocity * deltaTime
```

Linear and angular damping are applied during integration.

After integration, accumulated force and torque are cleared.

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
- Resting-contact friction uses an approximate gravity-based support impulse.
- No complete persistent contact constraint solver.
- No iterative collision solving.
- Collision resolution currently uses a single pass.
- No continuous collision detection.
- No broad-phase collision detection.
- Rolling resistance uses a simplified horizontal resistance model.
- PhysicsWorld uses non-owning raw pointers.
- Rendering is still coupled to the application entry point.

## 10. Design Goals

The engine is being developed incrementally.

The primary goals are:

- Understand and implement physics systems from first principles.
- Maintain modular and testable code.
- Separate physics logic from visualization.
- Build a reliable 2D physics foundation.
- Keep the architecture extensible for future features.
