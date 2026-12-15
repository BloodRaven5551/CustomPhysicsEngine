# Physics Concepts

This document explains the physics and mathematical principles implemented across `CustomPhysicsEngine`, alongside the upcoming 3D concepts in Phase 16.

---

## 1. Vector Mathematics & Coordinate Convention

The engine uses a custom `Vector2` class representing $\mathbf{v} = (x, y)$.

In the SDL visualization, $+x$ points right and $+y$ points downward (`gravity = (0, 9.8)`), forming a right-handed 2D basis where positive angular rotation advances clockwise on screen.

- **Magnitude:** $|\mathbf{v}| = \sqrt{x^2 + y^2}$ (`squaredMagnitude()` avoids `sqrt` in hot loops).
- **Normalization:** $\hat{\mathbf{v}} = \mathbf{v} / |\mathbf{v}|$, returning $(0, 0)$ if $|\mathbf{v}| = 0$.
- **Dot Product:** $\mathbf{a} \cdot \mathbf{b} = a_x b_x + a_y b_y$ (projections, half-space tests, normal relative velocities).
- **2D Scalar Cross Product:** $\mathbf{a} \times \mathbf{b} = a_x b_y - a_y b_x$ (torque $\tau = \mathbf{r} \times \mathbf{F}$, tangential velocity $\boldsymbol{\omega} \times \mathbf{r} = (-\omega r_y, \omega r_x)$, angular momentum, and polygon area).

---

## 2. Rigid Body Dynamics, Body Types & Numerical Integration

Using Newton's second law for translation and rotation:

$$\mathbf{a} = \mathbf{F}_{\text{net}} \, m^{-1}, \qquad \alpha = \tau_{\text{net}} \, I^{-1}$$

- **`BodyType::Static` & `Kinematic`:** Both use $m^{-1} = 0$ and $I^{-1} = 0$ inside the constraint solver so walls and moving platforms have infinite effective inertia; `Kinematic` bodies still integrate `integratePositions(dt)` at user-controlled velocities. `RigidBody` preserves `dynamicMass` so switching types stays reversible.
- **Local & Point Force Helpers:** `applyForceAtPoint` adds $\mathbf{F}$ and $\tau = (\mathbf{p} - \mathbf{x}) \times \mathbf{F}$; `applyLocalForceAtLocalPoint` rotates body-local points/vectors by $R(\theta)$ first—essential for gimbaled thrusters and vehicles.

The solver integrates motion with **Semi-Implicit (Symplectic) Euler** at a fixed timestep $\Delta t = \frac{1}{60}\text{ s}$:

$$\mathbf{v}_{n+1} = \mathbf{v}_n + \mathbf{a}_n \Delta t, \qquad \mathbf{x}_{n+1} = \mathbf{x}_n + \mathbf{v}_{n+1} \Delta t$$
$$\omega_{n+1} = \omega_n + \alpha_n \Delta t, \qquad \theta_{n+1} = \theta_n + \omega_{n+1} \Delta t$$

Updating velocity before position makes semi-implicit Euler dramatically more stable than explicit Euler under oscillatory contacts.

### Linear & Angular Damping

Analytical exponential decay over $\Delta t$ prevents frame-rate dependence:

$$\mathbf{v}_{\text{damped}} = \mathbf{v}\,e^{-c_{\text{lin}} \Delta t}, \qquad \omega_{\text{damped}} = \omega\,e^{-c_{\text{ang}} \Delta t}$$

---

## 3. Shape-Specific & Composite Moments of Inertia

Each collider computes an exact uniform-density moment of inertia about its **center of mass**:

| Shape | Unit Inertia $I/m$ | Physical Basis |
|---|---|---|
| **Circle** (radius $r$) | $\frac{1}{2}r^2$ | Solid uniform disk |
| **AABB** | $0$ ($I^{-1} = 0$) | Non-rotating axis-aligned box |
| **OBB** (half-extents $h_x, h_y$) | $\frac{1}{3}(h_x^2 + h_y^2)$ | Equivalent to $\frac{1}{12}(w^2 + h^2)$ for a rectangle |
| **Convex Polygon** | $\frac{\sum_i |\mathbf{a}_i \times \mathbf{b}_i|(\mathbf{a}_i\cdot\mathbf{a}_i + \mathbf{a}_i\cdot\mathbf{b}_i + \mathbf{b}_i\cdot\mathbf{b}_i)}{6 \sum_i |\mathbf{a}_i \times \mathbf{b}_i|}$ | Fan-triangulation around centroid $\mathbf{C}$ |
| **Capsule** ($r$, half-length $h$) | $\frac{A_{\text{rect}}\frac{r^2 + h^2}{3} + A_{\text{caps}}\left(\frac{r^2}{2} + h^2 + \frac{8rh}{3\pi}\right)}{A_{\text{rect}} + A_{\text{caps}}}$ | Center rectangle + two semicircles ($d_{cm} = \frac{4r}{3\pi}$) via parallel-axis theorem |
| **Compound** | $\frac{\sum_k A_k\rho_k \left(I_{k,\text{unit}} + \|\mathbf{d}_k\|^2\right)}{\sum_k A_k\rho_k}$ | Parallel-axis aggregation recentered to composite CoM |

---

## 4. Broad-Phase Collision Detection (`DynamicAABBTree` & `BroadPhase`)

Naive all-pairs testing costs $\mathcal{O}(N^2)$. `PhysicsWorld` maintains a persistent **Dynamic AABB Tree (BVH)** (`DynamicAABBTree`) alongside 1D Sweep-and-Prune (`BroadPhase`):

- **Fat AABBs & Displacement Prediction:** Each leaf stores a box padded by `kFatMargin = 0.1 m` plus `displacement * 4.0`. Small motion within the fat box requires $O(1)$ zero tree updates; `moveProxy()` only removes and reinserts a leaf when its tight AABB escapes the fat box.
- **Surface Area Heuristic (SAH) Insertion:** Minimizes the 2D box perimeter $P = 2(w + h)$ of internal nodes so spatial clusters stay tight and empty space is pruned early.
- **AVL Tree Balancing:** Bottom-up rotations maintain $|\text{height}(\text{right}) - \text{height}(\text{left})| \le 1$, guaranteeing $\mathcal{O}(\log N)$ height.
- **Fraction-Clipped Ray Slab Pruning:** During closest-hit `raycast`, the tree tightens the active $[t_{\min}, t_{\max}]$ ray interval in-flight whenever a nearer hit is found, pruning trailing branches without visiting leaves.

---

## 5. Narrow-Phase Collision Detection & Manifolds

### 5.1 Circle & Plane Primitives
- **Circle-Circle:** Overlap when $|\mathbf{c}_B - \mathbf{c}_A| \le r_A + r_B$; normal points from $A \to B$.
- **One-Sided Plane:** $\hat{\mathbf{n}} \cdot \mathbf{x} = d$ with $\hat{\mathbf{n}}$ pointing into the valid half-space.

### 5.2 Separating Axis Theorem (SAT) & Sutherland-Hodgman Clipping
Two convex shapes in 2D are separated if any candidate face normal projects their vertices into disjoint intervals. On minimum-overlap collision:
1. Pick the axis with shallowest penetration (using a `0.999` bias to stabilize tied faces).
2. Choose the most anti-parallel incident edge on the opposing shape.
3. Clip the incident edge against the two side planes of the reference face to generate a 1–2 point tangent-ordered `ContactManifold` with geometric `featureId`s.

### 5.3 Capsule, Compound & Ghost-Vertex Chain Terrain
- **Capsule:** Minkowski sum of segment $[\mathbf{p}_0, \mathbf{p}_1]$ and radius $r$, resolved via exact segment-segment closest points (`closestPointsBetweenSegments`) and parallel segment clipping.
- **`ChainCollider` Ghost-Vertex Smoothing:** Joining flat terrain segments creates artificial internal vertices that can catch sliding wheels or boxes ("ghost collisions"). By passing adjacent vertices `prev` and `next` via `ChainCollider::getSegment`, edge contact normals are clamped smoothly within the Voronoi cone bounded by neighboring edge normals:

  $$\hat{\mathbf{n}}_{\text{clamped}} \in [\text{smoothLeft}, \text{smoothRight}]$$

  Combined with tangent-span manifold reduction across adjacent segments, crates glide seamlessly over multi-segment seams.

---

## 6. Sequential Impulse & 2×2 Block LCP Solver (`ContactSolver`)

### 6.1 Contact Velocity & Effective Mass
For contact point $\mathbf{p}$ with moment arms $\mathbf{r}_A = \mathbf{p} - \mathbf{x}_A$ and $\mathbf{r}_B = \mathbf{p} - \mathbf{x}_B$, relative contact velocity is $\mathbf{v}_{\text{rel}} = (\mathbf{v}_B + \boldsymbol{\omega}_B \times \mathbf{r}_B) - (\mathbf{v}_A + \boldsymbol{\omega}_A \times \mathbf{r}_A)$, and directional inverse effective mass is:

$$K_{\hat{\mathbf{u}}} = m_A^{-1} + m_B^{-1} + (\mathbf{r}_A \times \hat{\mathbf{u}})^2 I_A^{-1} + (\mathbf{r}_B \times \hat{\mathbf{u}})^2 I_B^{-1}$$

### 6.2 2×2 Active-Set Block LCP Solver (`solveNormalImpulsePair`)
Resolving a 2-point flat manifold one point at a time introduces artificial rocking torque when heavy boxes sit on light supports. Instead, `solveNormalImpulsePair` solves both contact normal impulses $(J_{n0}, J_{n1}) \ge 0$ simultaneously using the symmetric $2 \times 2$ Delassus matrix $\mathbf{K} = \mathbf{J}\mathbf{M}^{-1}\mathbf{J}^T$:

$$\begin{pmatrix} k_{00} & k_{01} \\ k_{01} & k_{11} \end{pmatrix} \begin{pmatrix} x_0 \\ x_1 \end{pmatrix} + \begin{pmatrix} b_0 \\ b_1 \end{pmatrix} = \begin{pmatrix} w_0 \\ w_1 \end{pmatrix}, \qquad x_i \ge 0,\ w_i \ge 0,\ x_i w_i = 0$$

evaluating the 4 complementarity active-set regimes (both active, point 0 active, point 1 active, or both separating) unless ill-conditioned, eliminating asymmetric bounce/wobble in a single pass.

### 6.3 Clamped Accumulated Impulses, Friction, Warm Starting & `PreSolve`
- **Restitution & Warm Starting:** `prepareContact` activates restitution $e$ below `-0.5 m/s` approach velocity (`restitutionOverride` honored if $\ge 0$). `warmStart` re-applies `contactCache` impulses keyed by `featureId` scaled by $\Delta t / \Delta t_{\text{prev}}$.
- **Coulomb Friction & Conveyors (`tangentSpeed`):** Using $\hat{\mathbf{t}} = (-n_y, n_x)$, shifting the tangential constraint velocity target by `contact.tangentSpeed`:

  $$\Delta j_t = -\frac{\mathbf{v}_{\text{rel}} \cdot \hat{\mathbf{t}} - v_{\text{tangent}}}{K_{\hat{\mathbf{t}}}}$$

  lets resting bodies accelerate naturally along conveyor belts within Coulomb cone limits $[-\mu_d J_n, +\mu_d J_n]$. Setting `modification.enabled = false` in `PhysicsWorld::setPreSolveCallback` strips contacts cleanly before impulse or position solving (enabling one-way platforms).

---

## 7. Continuous Collision Detection (Conservative Advancement)

When a fast projectile travels further than its minimum collider extent within $\Delta t$, discrete stepping risks tunneling. Conservative Advancement iterates along the relative sweep `[0, 1]` using exact minimum shape distance $d(t)$ (`CollisionDetector::computeDistance`, `computePlaneDistance`) and conservative closing-speed upper bound $v_{\text{max}}$, advancing $t \leftarrow t + d(t) / v_{\max}$ until touching within tolerance and resolving the Time-of-Impact substep (`computeTimeOfImpact`, `computePlaneTimeOfImpact`).

---

## 8. Bilateral Constraints, Breakable Joints & Verlet Soft Bodies

All 7 joints solve bilateral $(\pm)$ impulse constraints inside `PhysicsWorld`:
- **`DistanceJoint`**, **`RevoluteJoint`** (coupled $2\times 2$ + limits + motor), **`WeldJoint`** (coupled $3\times 3$ + soft compliance), **`PrismaticJoint`** (coupled $2\times 2$ moving lever arm + limits + motor), **`PulleyJoint`** (cable ratio $L_A + r L_B = C$), **`GearJoint`** (links $\theta_1 + r\theta_2 = C$ or $\theta_1 + r d_2 = C$), and **`WheelJoint`** (suspension spring + drive torque).
- **Joint Breakage:** Exceeding peak reaction force/torque (`|J| / dt > maxForce` or `maxTorque`) marks joints broken and detaches islands cleanly.
- **Verlet / PBD `SoftBody`:** Integrates point particles via Verlet velocity recovery ($\mathbf{x} - \mathbf{x}_{\text{prev}}$), projects distance constraints, and preserves closed polygon signed area via PBD pressure gradients against rigid bodies.

---

## 9. Archimedes Buoyancy, Aerodynamic Drag & Thrusters

For every `FluidVolume` overlapping a dynamic body in `broadPhaseTree`:
1. **Submerged Area & Buoyancy Centroid:** Circles use exact analytical circular-segment geometry when interior ($A_{\text{sub}} = r^2(\theta - \sin\theta\cos\theta)$, offset $d_y = \frac{2 r^3 \sin^3\theta}{3 A_{\text{sub}}}$); polygons, OBBs, capsules, and boundary circles clip their world hull against the fluid AABB via **Sutherland–Hodgman clipping** and evaluate Shoelace centroid $\mathbf{c}_{\text{sub}}$.
2. **Archimedes Righting Torque:** Applying $\mathbf{F}_b = -\rho_{\text{fluid}}\,A_{\text{sub}}\,\mathbf{g}$ at $\mathbf{c}_{\text{sub}}$ generates restoring torque $\boldsymbol{\tau} = (\mathbf{c}_{\text{sub}} - \mathbf{x}_{\text{cm}}) \times \mathbf{F}_b$ that levels tilted rafts automatically.
3. **Stability-Clamped Fluid Drag & Ambient Flow:** Relative velocity $\mathbf{v}_{\text{rel}} = \mathbf{v}(\mathbf{c}_{\text{sub}}) - \mathbf{v}_{\text{flow}}$ drives linear/quadratic damping capped below $0.9m/\Delta t$ so wind tunnels (`enableBuoyancy = false`) and fluids remain stable at any mass ratio.
4. **Local Rocket Propulsion & Shockwaves:** `BodyThruster` pushes continuously along rotated body axes via `applyLocalForceAtLocalPoint`; `applyExplosion` applies $1 - d/R$ falloff radial impulses with slight tangential scatter across BVH blast neighbors.

---

## 10. Island Sleeping, Conservation Diagnostics & Replay Telemetry

- **Union-Find Island Sleeping:** Connected components sleep coherently when every member stays below linear (`0.02 m/s`) and angular (`0.04 rad/s`) thresholds for `0.5 s`.
- **Conservation & Replay (`PhysicsDiagnostics`, `SimulationRecorder`):** Tracks kinetic energy $K$, potential energy $U = -m\mathbf{g}\cdot(\mathbf{r} - \mathbf{r}_0)$, total mechanical energy $E = K + U$, and momentum, storing 180 rolling oscilloscope samples and up to 600 compact `ReplayFrame` snapshots for reversible timeline scrubbing.

---

## 11. Next Horizon: Phase 16 (3D Physics Engine)

Expanding into 3D generalizes these exact principles cleanly:
- **Linear & Angular Math:** `Vector3`, `Matrix3x3`, and unit **Quaternions** ($\dot{q} = \frac{1}{2}\omega q$) replacing scalar $\theta$.
- **3D Inertia Tensor:** $I_{\text{world}}^{-1} = R\, I_{\text{local}}^{-1}\, R^T$ transforming body inertia into world space every step.
- **3D Narrow Phase:** GJK simplex distance + Expanding Polytope Algorithm (EPA) and Sutherland-Hodgman 3D face clipping for multi-point contact manifolds.
