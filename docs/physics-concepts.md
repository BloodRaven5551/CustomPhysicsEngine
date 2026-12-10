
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

It is useful for calculating torque and rotational collision response.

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

The engine uses inverse mass:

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

After updating the body, accumulated force is reset.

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
- Mass and inverse mass
- Rotation
- Angular velocity
- Angular acceleration
- Torque
- Moment of inertia
- Material properties
- Circle collider

The engine currently models both translational and rotational motion.

## 7. Rotational Dynamics

Rotational dynamics describes how objects rotate under applied torque.

### Angular Velocity

Angular velocity describes the rate at which an object rotates.

```text
angularVelocity = changeInRotation / deltaTime
```

The engine stores rotation in radians and angular velocity in radians per second.

### Torque

Torque is the rotational effect of a force applied away from an object's centre of mass.

For a 2D rigid body:

```text
torque = r x F
```

Where:

- r = Vector from the centre of mass to the application point
- F = Applied force

A force passing through the centre of mass produces no torque.

### Moment of Inertia

Moment of inertia describes resistance to angular acceleration.

For a solid disk:

```text
I = 0.5 * mass * radius²
```

The engine uses inverse moment of inertia:

```text
inverseInertia = 1 / I
```

### Angular Acceleration

Using the rotational equivalent of Newton's second law:

```text
torque = I * angularAcceleration
```

Therefore:

```text
angularAcceleration = torque * inverseInertia
```

### Angular Integration

The engine uses semi-implicit Euler integration for rotational motion:

```text
angularVelocity += angularAcceleration * deltaTime
rotation += angularVelocity * deltaTime
```

Accumulated torque is reset after the update.

Static bodies have zero inverse moment of inertia and cannot rotate.

## 8. Collision Detection

Collision detection determines whether two objects overlap.

### 8.1 Circle-Circle Collision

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

### 8.2 Circle-Plane Collision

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

The current collision detector uses:

```text
signedDistance <= radius
```

When a collision is detected:

```text
penetration = radius - signedDistance
```

The plane normal determines the direction in which positional correction moves the body.

The current implementation treats planes as one-sided boundaries.

### 8.3 Plane Normals and Boundaries

A plane normal points towards the permitted side of the boundary.

For the current coordinate system, positive Y points downwards.

Examples:

Floor:

```text
normal = (0, -1)
distance = -floorY
```

Left wall:

```text
normal = (1, 0)
distance = leftWallX
```

Right wall:

```text
normal = (-1, 0)
distance = -rightWallX
```

A PhysicsWorld can register multiple PlaneCollider objects.

This allows several infinite planes to form a bounded simulation area.

For example, a simulation panel can use:

- One floor plane
- One left wall plane
- One right wall plane

The planes remain independent static boundaries.

## 9. Collision Resolution

Detecting a collision is not enough.

The engine must also calculate how the objects respond to the collision.

The current resolver uses an impulse-based approach.

### 9.1 Relative Contact Velocity

For two bodies, the velocity at a contact point includes both linear and angular components.

The velocity contribution from rotation is:

```text
contactVelocity = linearVelocity + angularVelocity x radiusVector
```

In 2D, the angular contribution is perpendicular to the radius vector.

Relative contact velocity:

```text
relativeVelocity = contactVelocityB - contactVelocityA
```

Velocity along the collision normal:

```text
velocityAlongNormal = dot(relativeVelocity, normal)
```

If this value is negative, the bodies are approaching each other.

An impulse is only applied in that case.

### 9.2 Normal Collision Impulse

The normal impulse changes the velocity along the collision normal.

For two bodies without rotational effects, the simplified impulse magnitude is:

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

The current rotational resolver also accounts for the contact point's rotational contribution when calculating the effective impulse response.

### 9.3 Friction Impulse

Friction opposes relative tangential motion at the contact point.

The resolver calculates the tangent direction from the relative contact velocity after applying the normal impulse.

The effective friction coefficients are calculated using the geometric mean:

```text
staticFriction = sqrt(staticA * staticB)
dynamicFriction = sqrt(dynamicA * dynamicB)
```

The friction impulse is limited by the normal impulse and the relevant friction coefficient.

Static friction is used when the required friction impulse is within the static friction limit.

Otherwise, dynamic friction is applied.

Friction impulses can also change angular velocity when applied away from the centre of mass.

### 9.4 Angular Impulse

An impulse applied at a contact point can produce a change in angular velocity.

The rotational contribution is calculated using:

```text
angularChange = radiusVector x impulse * inverseInertia
```

The sign depends on the body and impulse direction.

This allows off-centre collisions and friction to generate spin.

### 9.5 Positional Correction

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

The correction is distributed according to inverse mass.

This helps prevent objects from remaining embedded in each other.

## 10. Materials and Restitution

### Coefficient of Restitution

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

For circle-circle collisions:

```text
effectiveRestitution = min(eA, eB)
```

For circle-plane collisions, the rigid body's restitution is used.

PlaneCollider also stores material properties, including restitution and friction coefficients.

### Friction

Friction opposes relative tangential motion between contacting surfaces.

#### Static Friction

Static friction prevents relative sliding while surfaces remain in contact.

#### Dynamic Friction

Dynamic friction acts when surfaces slide against each other.

Each Material stores:

- Coefficient of static friction
- Coefficient of dynamic friction

The dynamic friction coefficient must not exceed the static friction coefficient.

The current implementation applies friction impulses during collision resolution.

Persistent contact constraints and rolling resistance are not implemented yet.

## 11. Fixed Timestep

PhysicsWorld uses a fixed simulation timestep:

```text
fixedTimeStep = 1 / 60
```

The accumulator stores elapsed frame time.

Whenever the accumulator reaches the fixed timestep, the physics world performs another simulation update.

This separates the physics simulation frequency from the rendering frame rate.

## 12. Linear Damping

Linear damping models gradual velocity loss over time.

The velocity update is:

v_new = v_old * exp(-c * deltaTime)

Where:
- v_old is velocity before damping.
- c is the linear damping coefficient.
- deltaTime is the simulation timestep.

Exponential damping provides consistent velocity reduction across different timestep sizes.

A coefficient of zero disables damping. Negative coefficients are rejected.

## 13. Future Physics Concepts

The following concepts are planned for future implementation:

- Angular damping
- Rolling resistance
- Persistent contact constraints
- Iterative collision solving
- Polygon collision detection
- Broad-phase collision detection
- Continuous collision detection
- Soft-body physics
