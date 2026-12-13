# Physics Concepts

This document explains the physics and mathematical principles implemented in the engine, along with advanced concepts planned for upcoming phases.

---

## 1. Vector Mathematics & Coordinate Convention

The engine uses a custom `Vector2` class representing $\mathbf{v} = (x, y)$.

In the SDL visualization, $+x$ points right and $+y$ points downward (`gravity = (0, 9.8)`), which forms a right-handed 2D basis where positive rotation advances clockwise on screen.

- **Magnitude:** $|\mathbf{v}| = \sqrt{x^2 + y^2}$ (squared magnitude $|\mathbf{v}|^2$ avoids `sqrt` in distance and threshold comparisons).
- **Normalization:** $\hat{\mathbf{v}} = \mathbf{v} / |\mathbf{v}|$, returning $(0, 0)$ if $|\mathbf{v}| = 0$.
- **Dot Product:** $\mathbf{a} \cdot \mathbf{b} = a_x b_x + a_y b_y$ (used for projections, half-space tests, and relative velocity along normals).
- **2D Scalar Cross Product:** $\mathbf{a} \times \mathbf{b} = a_x b_y - a_y b_x$ (used for torque $\tau = \mathbf{r} \times \mathbf{F}$, tangential velocity $\boldsymbol{\omega} \times \mathbf{r} = (-\omega r_y, \omega r_x)$, angular momentum, and polygon winding/area).

---

## 2. Rigid Body Dynamics & Numerical Integration

Using Newton's second law for translation and rotation:

$$\mathbf{a} = \mathbf{F}_{\text{net}} \, m^{-1}, \qquad \alpha = \tau_{\text{net}} \, I^{-1}$$

- Static/immovable bodies use $m = 0 \implies m^{-1} = 0$ and $I^{-1} = 0$, eliminating special cases in the solver.
- Forces and torques are accumulated over the frame and cleared immediately after integration.

The engine integrates motion with **Semi-Implicit (Symplectic) Euler** at a fixed timestep $\Delta t = \frac{1}{60}\text{ s}$ driven by a time accumulator:

$$\mathbf{v}_{n+1} = \mathbf{v}_n + \mathbf{a}_n \Delta t, \qquad \mathbf{x}_{n+1} = \mathbf{x}_n + \mathbf{v}_{n+1} \Delta t$$
$$\omega_{n+1} = \omega_n + \alpha_n \Delta t, \qquad \theta_{n+1} = \theta_n + \omega_{n+1} \Delta t$$

Updating velocity before position makes semi-implicit Euler dramatically more stable than explicit Euler under oscillatory contacts.

### Linear & Angular Damping

To prevent exponential blowup or dependence on timestep size, damping is applied analytically over $\Delta t$:

$$\mathbf{v}_{\text{damped}} = \mathbf{v}\,e^{-c_{\text{lin}} \Delta t}, \qquad \omega_{\text{damped}} = \omega\,e^{-c_{\text{ang}} \Delta t}$$

---

## 3. Shape-Specific Moments of Inertia

Each collider computes an exact uniform-density moment of inertia about its **center of mass**:

| Shape | Unit Inertia $I/m$ | Physical Basis |
|---|---|---|
| **Circle** (radius $r$) | $\frac{1}{2}r^2$ | Solid uniform disk |
| **AABB** | $0$ ($I^{-1} = 0$) | Non-rotating axis-aligned box |
| **OBB** (half-extents $h_x, h_y$) | $\frac{1}{3}(h_x^2 + h_y^2)$ | Equivalent to $\frac{1}{12}(w^2 + h^2)$ for a rectangle |
| **Convex Polygon** | $\frac{\sum_i |\mathbf{a}_i \times \mathbf{b}_i|(\mathbf{a}_i\cdot\mathbf{a}_i + \mathbf{a}_i\cdot\mathbf{b}_i + \mathbf{b}_i\cdot\mathbf{b}_i)}{6 \sum_i |\mathbf{a}_i \times \mathbf{b}_i|}$ | Fan-triangulation around the centroid $\mathbf{C}$ |
| **Capsule** ($r$, half-length $h$) | $\frac{A_{\text{rect}}\frac{r^2 + h^2}{3} + A_{\text{caps}}\left(\frac{r^2}{2} + h^2 + \frac{8rh}{3\pi}\right)}{A_{\text{rect}} + A_{\text{caps}}}$ | Center rectangle + two semicircles ($d_{cm} = \frac{4r}{3\pi}$) via parallel-axis theorem |

For arbitrary `PolygonCollider` inputs, the constructor automatically computes area and centroid, shifts vertices so `(0, 0)` equals the center of mass, normalizes winding to positive signed area (so edge outward normals are $(e_y, -e_x).\text{normalized}()$), and rejects concave or degenerate polygons.

---

## 4. Broad-Phase Collision Detection (Sweep-and-Prune)

Testing all pairs naively takes $\mathcal{O}(N^2)$ narrow-phase checks. Instead, `BroadPhase` encloses each body in a tight world-space AABB and sorts bodies along the $x$-axis (`min.x`). As soon as `entryB.aabb.min.x > entryA.aabb.max.x`, no later body can overlap `entryA` along $x$, terminating the inner loop early. Static-static pairs are skipped immediately.

---

## 5. Narrow-Phase Collision Detection & Manifolds

### 5.1 Circle & Plane Primitives

- **Circle-Circle:** Overlap when $|\mathbf{c}_B - \mathbf{c}_A| \le r_A + r_B$; normal points from $A \to B$.
- **One-Sided Plane:** Defined by $\hat{\mathbf{n}} \cdot \mathbf{x} = d$ with $\hat{\mathbf{n}}$ pointing into the permitted half-space (e.g., floor $\hat{\mathbf{n}} = (0, -1),\, d = -\text{floorY}$).

### 5.2 Separating Axis Theorem (SAT) & Sutherland-Hodgman Clipping

Two convex shapes in 2D do not intersect if and only if there exists at least one axis onto which their projections do not overlap. For two convex polygons (covering `Polygon`, `OBB`, and `AABB`), all candidate separating axes are the **outward face normals** of both polygons.

1. **Axis of Minimum Penetration:** Evaluate the signed separation along each face normal of $A$ and $B$. If any face has positive separation ($s > 0$), the shapes are separated. Otherwise pick the axis with least overlap (largest negative $s$, using a `0.999` relative hysteresis bias to avoid reference-edge flickering on nearly tied faces).
2. **Incident Face Selection:** On the non-reference polygon, choose the edge whose outward normal is most anti-parallel ($\min \hat{\mathbf{n}}_{\text{inc}} \cdot \hat{\mathbf{n}}_{\text{ref}}$) to the reference normal.
3. **Half-Space Clipping:** Clip the incident segment against the two perpendicular side planes bounding the reference edge, keep points at or behind the reference face, and sort the resulting 1–2 contact points along the contact tangent to build a coherent `ContactManifold`.

Why 2-point manifolds matter: resting boxes, wedges, and flat-sided polygons need impulses at **both support corners** so torque balances and stacks do not tip or vibrate.

### 5.3 Capsule & Circle-Polygon Closest-Point Queries

- **Circle vs Polygon:** Tests half-space separations first (fast early-out or interior push-out along the shallowest face), then projects onto all polygon edges when exterior to capture exact Voronoi edge and corner normals.
- **Capsule vs Circle / Capsule / Polygon / Plane:** A capsule is the Minkowski sum of a line segment $[\mathbf{p}_0, \mathbf{p}_1]$ and a disk of radius $r$. Using exact 2D segment-segment closest points (`closestPointsBetweenSegments`) gives smooth endcap and side contacts without corner snagging, and clipping parallel capsule-edge / capsule-capsule segments yields 2-point manifolds for horizontal resting or stacked capsules.

---

## 6. Sequential Impulse Constraint Solver (`ContactSolver`)

Single-pass resolution fails when three or more bodies stack because resolving one contact invalidates neighboring contacts. The engine therefore solves contacts iteratively using **Projected Gauss-Seidel (Sequential Impulses)**.

### 6.1 Contact Velocity & Effective Mass

For contact point $\mathbf{p}$ with moment arms $\mathbf{r}_A = \mathbf{p} - \mathbf{x}_A$ and $\mathbf{r}_B = \mathbf{p} - \mathbf{x}_B$:

$$\mathbf{v}_{c,A} = \mathbf{v}_A + \boldsymbol{\omega}_A \times \mathbf{r}_A, \qquad \mathbf{v}_{\text{rel}} = \mathbf{v}_{c,B} - \mathbf{v}_{c,A}$$

The effective mass inverse along any unit constraint direction $\hat{\mathbf{u}}$ (normal $\hat{\mathbf{n}}$ or tangent $\hat{\mathbf{t}}$) combines linear and rotational compliance:

$$K_{\hat{\mathbf{u}}} = m_A^{-1} + m_B^{-1} + (\mathbf{r}_A \times \hat{\mathbf{u}})^2 I_A^{-1} + (\mathbf{r}_B \times \hat{\mathbf{u}})^2 I_B^{-1}$$

### 6.2 Restitution Velocity Threshold & Clamped Accumulated Impulses

- **Pre-Warm-Start Restitution Target:** Before warm starting, `prepareContact` computes $v_n = \mathbf{v}_{\text{rel}} \cdot \hat{\mathbf{n}}$. Effective restitution $e = \min(e_A, e_B)$ is only enabled when $v_n < -0.5\text{ m/s}$ (`restitutionTargetVelocity = -e * v_n`), preventing resting contacts from micro-bouncing under gravity.
- **Incremental Clamping on Total Accumulated Impulse:** Instead of clamping each iteration's $\Delta j_n$ independently, the solver updates the **total** accumulated normal impulse $J_n$:

  $$J_n^{\text{new}} = \max\!\left(J_n^{\text{old}} + \frac{v_{\text{target}} - v_n}{K_{\hat{\mathbf{n}}}},\; 0\right), \qquad \Delta j_n = J_n^{\text{new}} - J_n^{\text{old}}$$

  Because $\Delta j_n$ can be negative as long as $J_n^{\text{new}} \ge 0$, stacked contacts can redistribute load across iterations cleanly while remaining purely non-pulling ($J_n \ge 0$).

### 6.3 Coulomb Friction & Warm Starting

- **Friction Cone:** Tangent impulses clamp against total accumulated normal impulse $J_n$ using effective friction $\mu_s = \sqrt{\mu_{s,A}\mu_{s,B}}$ and $\mu_d = \sqrt{\mu_{d,A}\mu_{d,B}}$: within $|\text{candidate}| \le \mu_s J_n$, static friction holds; otherwise it clamps to $[-\mu_d J_n, +\mu_d J_n]$.
- **Warm Starting (`contactCache`):** At the end of each step, converged `(J_n, J_t)` pairs are cached by `(bodyA, bodyB, plane, manifoldIndex)`. On the next frame, cached impulses (scaled by $\Delta t / \Delta t_{\text{prev}}$) are re-applied immediately before the `solverIterations` loop, giving persistent stacks fast convergence and eliminating the need for artificial gravity "support impulse" hacks.

### 6.4 Iterative Positional Correction

Velocity constraints alone do not fix existing overlap caused by finite timesteps. After velocity iterations, `PhysicsWorld` runs `positionIterations = 4` passes, recomputing current overlaps from updated transforms and separating penetration beyond `slop = 0.01 m` at `percent = 0.8` weighted by inverse mass.

---

## 7. Rolling Resistance

For circular bodies resting on approximately horizontal planes (`|normal.y| >= 0.9`), `PhysicsWorld` applies a simplified horizontal rolling resistance force $F_{\text{roll}} = \mu_{\text{roll}} \, m |\mathbf{g} \cdot \hat{\mathbf{n}}|$ capped at $m |v_x| / \Delta t$ so resistance cannot reverse horizontal motion within a step.

---

## 8. Island-Based Sleeping & Wake Propagation

Resting stacks subject to continuous gravity and floating-point drift benefit from sleeping:

- **Rest Thresholds & Hysteresis:** A dynamic body advances `sleepTimer` while $|\mathbf{v}| \le 0.02\text{ m/s}$ and $|\omega| \le 0.04\text{ rad/s}$, and resets it otherwise. Requiring `sleepTimer >= 0.5 s` prevents projectiles from sleeping at zero-velocity trajectory apexes.
- **Island Sleeping (Union-Find):** Putting bodies in a stack to sleep independently creates a wake/sleep ping-pong cycle (a still-awake top crate wakes an asleep bottom crate via `contactCache`, and vice versa). Grouping awake dynamic bodies connected by active contacts via Union-Find ensures an entire connected island transitions to `awake = false` together only when every body in the island is ready.
- **Waking & Cache Preservation:** Applying non-zero force/torque, modifying velocity/position/rotation, losing a cached supporting neighbor (`contactCache` propagation), or receiving a narrow-phase impact cascades wakefulness instantaneously across touching islands while preserving cached impulses between sleeping pairs.

---

## 9. Physics Diagnostics & Conservation Metrics

`PhysicsDiagnostics` provides verification observables directly tied to physical laws:

- **Kinetic Energy:** $K = \sum \left(\frac{1}{2} m |\mathbf{v}|^2 + \frac{1}{2} I \omega^2\right)$
- **Potential Energy:** $U = \sum \left(-m \, \mathbf{g} \cdot (\mathbf{r} - \mathbf{r}_0)\right)$ (matching $mgh$ when $\mathbf{g}$ points downward in $+y$)
- **Linear & Angular Momentum:** $\mathbf{P} = \sum m\mathbf{v}$ and $L = \sum \left((\mathbf{r} - \mathbf{r}_0) \times m\mathbf{v} + I\omega\right)$

`PhysicsWorld::StepStats` tracks `broadPhasePairCount`, `activeContactCount`, `warmStartedContactCount`, `sleepingBodyCount`, `maxPenetration`, and `averagePenetration` per fixed step.

---

## 10. Bilateral Constraints & Joints

Unlike contacts (unilateral $J_n \ge 0$), joints impose **bilateral constraints** allowing impulses in both directions ($\pm$) inside the sequential impulse loop:

- **Split Velocity / Position Integration:** Integrating velocities (`integrateVelocities`), solving velocity constraints (contacts + joints), and then integrating positions (`integratePositions`) prevents gravity sag on resting stacks and allows damped springs supporting gravity to settle to $v = 0$ at exact Hookean equilibrium ($k\Delta x = mg$).
- **Rigid & Soft `DistanceJoint`:** Enforces $|\mathbf{p}_B - \mathbf{p}_A| = L_0$ along unit axis $\hat{\mathbf{u}}$ with rotational effective mass $K$. When `frequencyHz > 0`, soft-constraint parameters $\gamma = \frac{1}{\Delta t(c + \Delta t k)}$ and bias $b = \Delta t k \gamma (L - L_0)$ model an unconditionally stable damped spring ($k = m_{\text{eff}}\omega_n^2$, $c = 2 m_{\text{eff}}\zeta \omega_n$). Rigid rods (`frequencyHz = 0`) apply direct Nonlinear Gauss-Seidel position stabilization during `positionIterations`.
- **Coupled `RevoluteJoint` (2-DOF Pin + Motor):** Locks world anchors $\mathbf{p}_A = \mathbf{p}_B$ in $(x, y)$ simultaneously by solving the coupled $2\times 2$ effective mass system:

  $$\mathbf{K} = \begin{pmatrix} m_A^{-1}+m_B^{-1}+r_{Ay}^2 I_A^{-1}+r_{By}^2 I_B^{-1} & -r_{Ax}r_{Ay}I_A^{-1}-r_{Bx}r_{By}I_B^{-1} \\ -r_{Ax}r_{Ay}I_A^{-1}-r_{Bx}r_{By}I_B^{-1} & m_A^{-1}+m_B^{-1}+r_{Ax}^2 I_A^{-1}+r_{Bx}^2 I_B^{-1} \end{pmatrix}$$

  Includes torque-clamped angular motors ($|\tau| \le \tau_{\max}$), unilateral rotational limits (`lowerAngle <= angle <= upperAngle`), `collideConnected == false` pair suppression, and island-sleep integration.
- **Rigid & Soft `WeldJoint` (3-DOF Lock):** Constrains both relative anchor translation $(x, y)$ and relative orientation $\theta_B - \theta_A = \theta_{\text{ref}}$ simultaneously via a symmetric $3\times 3$ effective mass matrix (`frequencyHz = 0`), or switches row 3 to soft spring/damper compliance (`frequencyHz > 0`) for bendable structures.
- **Sliding `PrismaticJoint` (1-DOF Piston + Limits + Motor):** Permits translation solely along a body-attached axis $\hat{\mathbf{u}}$ while locking perpendicular offset and relative rotation via a coupled $2\times 2$ system using moving lever arm $(\mathbf{r}_A + \mathbf{d}) \times \hat{\mathbf{n}}_{\perp}$ (accounting for $\dot{\hat{\mathbf{n}}}_\perp = -\omega_A \hat{\mathbf{u}}$), plus axial translation stops `[lower, upper]` and a force-clamped linear motor.

---

## 11. Advanced Concepts Planned for Future Phases

- **Continuous Collision Detection (CCD / Time of Impact):** Swept circle/convex conservative advancement so high-speed bodies cannot tunnel through thin obstacles.
- **Additional Joint Types:** Pulley, gear, and wheel suspension constraints.
- **Spatial Queries & Collision Filtering:** Raycasting, point/shape overlap queries, layer bitmasks (`categoryBits` / `maskBits`), and non-resolving sensor triggers.
- **Renderer Gizmos:** On-screen contact point/normal arrows and interactive cursor drag-picking joints.
- **Soft-Body Physics & 3D Expansion:** Verlet/position-based particle cloth and chains, followed by `Vector3`, quaternions, inertia tensors, and 3D GJK/EPA collision detection.
