
# Physics Concepts

This document explains the physics and mathematical concepts currently implemented in the engine.

## 1. Vector Mathematics

Vectors represent quantities that have both magnitude and direction.

The engine uses a custom Vector2 class to represent 2D quantities such as:

- Position
- Velocity
- Acceleration
- Force
- Collision normals

A vector is represented as:

```text
V = (x, y)
```

### Magnitude

The magnitude represents the length of a vector.

```text
|V| = sqrt(x² + y²)
```

### Normalization

Normalization converts a vector into a unit vector while preserving its direction.

```text
V_normalized = V / |V|
```

A zero vector returns a zero vector when normalized.

### Dot Product

For two vectors A and B:

```text
A . B = Ax * Bx + Ay * By
```

The dot product is used to determine the relationship between velocity and collision direction.

### Cross Product

The 2D cross product returns a scalar:

```text
A x B = Ax * By - Ay * Bx
```

It is useful for future rotational physics calculations.

## 2. Newton's Laws of Motion

The physics engine uses Newton's second law:

```text
F = m * a
```

Rearranging:

```text
a = F / m
```

Where:

- F = Net force
- m = Mass
- a = Acceleration

The engine uses inverse mass to simplify calculations:

```text
inverseMass = 1 / mass
```

Therefore:

```text
acceleration = force * inverseMass
```

For a static body, inverse mass is zero.

## 3. Force Accumulation

Multiple forces can act on a rigid body during a simulation step.

The engine accumulates these forces before integration.

For example:

```text
Net Force = Gravity + Applied Forces
```

After updating the body, the accumulated force is reset.

This prevents forces from being unintentionally applied again during the next simulation step.

## 4. Gravity

Gravity is represented as an acceleration vector.

The default gravity in PhysicsWorld is:

```text
gravity = (0, 9.8)
```

The positive Y direction points downwards in the current SDL visualization.

The gravitational force applied to a body is:

```text
Fgravity = mass * gravity
```

## 5. Numerical Integration

The engine uses semi-implicit Euler integration.

### Acceleration

```text
acceleration = force * inverseMass
```

### Velocity

```text
velocity = velocity + acceleration * deltaTime
```

### Position

```text
position = position + velocity * deltaTime
```

Velocity is updated before position.

Semi-implicit Euler is generally more stable for basic physical simulations than explicit Euler with the same timestep.

## 6. Rigid Bodies

A rigid body is an object that does not deform during simulation.

The current RigidBody implementation stores:

- Position
- Velocity
- Acceleration
- Force
- Mass
- Inverse mass
- Restitution
- Circle collider

The engine currently models translational motion only.

Rotational motion and angular velocity are planned for future development.

## 7. Collision Detection

Collision detection determines whether two objects overlap.

### 7.1 Circle-Circle Collision

Let:

- A and B be the circle centres.
- rA and rB be their radii.

The distance between their centres is:

```text
distance = |B - A|
```

A collision occurs when:

```text
distance <= rA + rB
```

The collision normal is:

```text
normal = (B - A) / distance
```

If the centres are identical, the engine uses a fallback normal to avoid division by zero.

Penetration depth:

```text
penetration = rA + rB - distance
```

### 7.2 Circle-Plane Collision

A plane is represented by:

```text
n . x = d
```

Where:

- n = Normalized plane normal
- x = Position vector
- d = Signed plane distance

For a circle with centre position p and radius r:

```text
signedDistance = dot(p, n) - d
```

The current collision detector uses the following condition:

```text
signedDistance <= radius
```

When a collision is detected:

```text
penetration = radius - signedDistance
```

The plane normal determines the direction in which positional correction moves the body.

The current implementation treats planes as one-sided boundaries.

## 8. Collision Resolution

Detecting a collision is not enough.

The engine must also calculate how the objects respond to the collision.

The current resolver uses an impulse-based approach.

### 8.1 Relative Velocity

For two bodies:

```text
relativeVelocity = velocityB - velocityA
```

Velocity along the collision normal:

```text
velocityAlongNormal = dot(relativeVelocity, normal)
```

If this value is negative, the bodies are approaching each other.

An impulse is only applied in that case.

### 8.2 Collision Impulse

The impulse magnitude is calculated using:

```text
j = -(1 + e) * velocityAlongNormal
    --------------------------------
       inverseMassA + inverseMassB
```

Where e is the effective restitution.

The impulse vector is:

```text
impulse = normal * j
```

Velocity changes:

```text
velocityA -= impulse * inverseMassA
velocityB += impulse * inverseMassB
```

Static bodies have zero inverse mass and therefore do not receive velocity changes.

### 8.3 Positional Correction

An impulse alone does not remove existing overlap.

The engine uses positional correction to reduce penetration.

The current implementation uses:

```text
correctionMagnitude =
    max(penetration - slop, 0) * percent / inverseMassSum
```

Current parameters:

```text
percent = 0.8
slop = 0.01
```

The correction is distributed according to the inverse masses of the bodies.

This helps prevent objects from remaining embedded in each other.

## 9. Coefficient of Restitution

Restitution determines how much relative velocity is retained along the collision normal after an impact.

Its value ranges from:

```text
0.0 to 1.0
```

Typical interpretations:

| Restitution | Behaviour |
|---|---|
| 0.0 | Perfectly inelastic |
| 0.2 | Low bounce |
| 0.6 | Medium bounce |
| 0.9 | High bounce |
| 1.0 | Perfectly elastic |

The current RigidBody class stores its own restitution value.

The constructor accepts restitution as an optional parameter, with a default of 0.2.

Values outside the range [0, 1] are rejected.

### Circle-Circle Restitution

The current collision resolver combines two bodies' restitution values using:

```text
effectiveRestitution = min(eA, eB)
```

This means the lower restitution value determines the collision response.

### Circle-Plane Restitution

Currently, the rigid body's restitution is used during circle-plane collisions.

PlaneCollider does not yet have its own restitution property.

### Important distinction

Rigid body physics does not automatically mean perfectly elastic collisions.

A rigid body does not deform, but its collision can still lose kinetic energy through restitution values below 1.

Actual deformation requires a different simulation approach, such as soft-body physics.


## Friction

Friction opposes relative tangential motion between contacting surfaces.

### Static Friction

Static friction prevents relative sliding while the surfaces remain in contact.

### Dynamic Friction

Dynamic friction acts when surfaces slide against each other.

### Friction Coefficients

Each Material stores:
- Coefficient of static friction
- Coefficient of dynamic friction

The dynamic friction coefficient must not exceed the static friction coefficient.

### Current Implementation

The engine currently models friction using collision impulses.

Friction is supported for:
- Circle-circle collisions
- Circle-plane collisions

Persistent contact constraints and rolling resistance are not implemented yet.


## 10. Fixed Timestep

PhysicsWorld uses a fixed simulation timestep:

```text
fixedTimeStep = 1 / 60
```

The accumulator stores elapsed frame time.

Whenever the accumulator reaches the fixed timestep, the physics world performs another simulation update.

This separates the physics simulation frequency from the rendering frame rate.

## 11. Future Physics Concepts

The following concepts are planned for future implementation:

- Static and dynamic friction
- Surface material properties
- Rotational dynamics
- Angular velocity and torque
- Polygon collision detection
- Broad-phase collision detection
- Continuous collision detection
- More advanced contact solving
- Soft-body physics
- Three-dimensional physics
