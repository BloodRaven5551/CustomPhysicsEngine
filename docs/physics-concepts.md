<div align="center">

# Physics &amp; Mathematical Concepts

**First-principles derivations implemented across `CustomPhysicsEngine` — from rigid-body Euler integration and 2×2 block LCP contacts to joint-link breakage recoil and Archimedes buoyancy.**

[Back to README](../README.md) · [Architecture](architecture.md) · [Roadmap](roadmap.md) · [Styled HTML Docs](html/physics-concepts.html)

</div>

---

## 1. Vector Mathematics &amp; Coordinate Convention

The engine operates on a custom 2D vector type (`Vector2`) representing $\mathbf{v} = (x, y)$.

In the SDL2 viewport, $+x$ points right and $+y$ points downward (`gravity = (0, 9.8)`), forming a right-handed 2D screen basis where positive angular velocity rotates clockwise on screen.

<table>
  <thead>
    <tr>
      <th width="25%">Operation</th>
      <th width="35%">Definition</th>
      <th width="40%">Engine Usage</th>
    </tr>
  </thead>
  <tbody>
    <tr>
      <td><strong>Magnitude</strong></td>
      <td>$|\mathbf{v}| = \sqrt{x^2 + y^2}$</td>
      <td>Distance checks; <code>squaredMagnitude()</code> avoids <code>sqrt</code> in hot inner loops.</td>
    </tr>
    <tr>
      <td><strong>Safe Normalization</strong></td>
      <td>$\hat{\mathbf{v}} = \mathbf{v} / |\mathbf{v}|$ (or $\mathbf{0}$ if zero)</td>
      <td>Axis unit vectors, collision normals, ray directions.</td>
    </tr>
    <tr>
      <td><strong>Dot Product</strong></td>
      <td>$\mathbf{a} \cdot \mathbf{b} = a_x b_x + a_y b_y$</td>
      <td>Half-space projection, SAT interval bounds, normal approach speed.</td>
    </tr>
    <tr>
      <td><strong>2D Scalar Cross</strong></td>
      <td>$\mathbf{a} \times \mathbf{b} = a_x b_y - a_y b_x$</td>
      <td>Torque $\tau = \mathbf{r} \times \mathbf{F}$, surface velocity $\boldsymbol{\omega} \times \mathbf{r} = (-\omega r_y, \omega r_x)$, Shoelace areas.</td>
    </tr>
  </tbody>
</table>

---

## 2. Rigid Body Dynamics, Body Types &amp; Integration

Newton's second law for translation and rotation:

$$\mathbf{a} = \mathbf{F}_{\text{net}} \, m^{-1}, \qquad \alpha = \tau_{\text{net}} \, I^{-1}$$

- **`BodyType::Static` &amp; `Kinematic`:** Both enforce $m^{-1} = 0$ and $I^{-1} = 0$ inside contact and joint solvers so immovable walls and animated platforms carry infinite inertia; `Kinematic` bodies integrate positions via `integratePositions(dt)`. `RigidBody` retains `dynamicMass` across live type switches.
- **Local &amp; Point Force Helpers:** `applyForceAtPoint` adds $\mathbf{F}$ and $\tau = (\mathbf{p} - \mathbf{x}) \times \mathbf{F}$; `applyLocalForceAtLocalPoint` rotates body-local offsets and vectors by $R(\theta)$ for gimbaled thrusters.
- **Semi-Implicit (Symplectic) Euler** ($\Delta t = \frac{1}{60}\text{ s}$):

$$\mathbf{v}_{n+1} = \mathbf{v}_n + \mathbf{a}_n \Delta t, \qquad \mathbf{x}_{n+1} = \mathbf{x}_n + \mathbf{v}_{n+1} \Delta t$$
$$\omega_{n+1} = \omega_n + \alpha_n \Delta t, \qquad \theta_{n+1} = \theta_n + \omega_{n+1} \Delta t$$

- **Exponential Linear &amp; Angular Damping:** Frame-rate-independent exponential decay:

$$\mathbf{v}_{\text{damped}} = \mathbf{v}\,e^{-c_{\text{lin}} \Delta t}, \qquad \omega_{\text{damped}} = \omega\,e^{-c_{\text{ang}} \Delta t}$$

---

## 3. Shape-Specific &amp; Composite Moments of Inertia

Every collider computes an exact uniform-density unit moment of inertia $I / m$ recentered about its **center of mass**:

| Shape | Unit Inertia $I/m$ | Physical Derivation |
|---|---|---|
| **Circle** ($r$) | $\frac{1}{2}r^2$ | Solid uniform disk |
| **AABB** | $0$ ($I^{-1} = 0$) | Non-rotating axis-aligned box |
| **OBB** ($h_x, h_y$) | $\frac{1}{3}(h_x^2 + h_y^2)$ | Equivalent to $\frac{1}{12}(w^2 + h^2)$ |
| **Convex Polygon** | $\frac{\sum_i |\mathbf{a}_i \times \mathbf{b}_i|(\mathbf{a}_i\cdot\mathbf{a}_i + \mathbf{a}_i\cdot\mathbf{b}_i + \mathbf{b}_i\cdot\mathbf{b}_i)}{6 \sum_i |\mathbf{a}_i \times \mathbf{b}_i|}$ | Signed fan-triangulation around centroid $\mathbf{C}$ |
| **Capsule** ($r, h$) | $\frac{A_{\text{rect}}\frac{r^2 + h^2}{3} + A_{\text{caps}}\left(\frac{r^2}{2} + h^2 + \frac{8rh}{3\pi}\right)}{A_{\text{rect}} + A_{\text{caps}}}$ | Rectangle + two semicircles ($d_{\text{cm}} = \frac{4r}{3\pi}$) via parallel-axis theorem |
| **Compound** | $\frac{\sum_k A_k\rho_k \left(I_{k,\text{unit}} + \|\mathbf{d}_k\|^2\right)}{\sum_k A_k\rho_k}$ | Parallel-axis aggregation shifted to composite CoM |

---

## 4. Broad-Phase BVH (`DynamicAABBTree`)

`PhysicsWorld` maintains a persistent **Dynamic AABB Tree** (`DynamicAABBTree`) alongside 1D Sweep-and-Prune (`BroadPhase`):

- **Fat AABBs &amp; Velocity Lead:** Each leaf stores bounds padded by `kFatMargin = 0.1 m` plus `displacement * 4.0`, avoiding reinsertion during micro-motion.
- **SAH Insertion &amp; AVL Rebalancing:** Chooses siblings minimizing 2D node perimeter $P = 2(w+h)$ and performs bottom-up AVL rotations ($|\Delta h| \le 1$) to preserve $\mathcal{O}(\log N)$ query height.
- **Fraction-Clipped Slab Raycasts:** Tightens $[t_{\min}, t_{\max}]$ on each closest hit to prune trailing BVH subtrees early.

---

## 5. Narrow-Phase Manifolds &amp; Chain Terrain Smoothing

- **SAT + Sutherland–Hodgman Clipping:** Projects convex hulls along candidate face normals (with a `0.999` face-stability bias), selects the most anti-parallel incident face, and clips against side planes to produce 1–2 point tangent-ordered `ContactManifold`s with geometric `featureId`s.
- **Capsule Colliders:** Minkowski sum of segment $[\mathbf{p}_0, \mathbf{p}_1]$ and radius $r$, resolved via exact segment-segment closest points (`closestPointsBetweenSegments`) and parallel segment clipping.
- **Two-Sided &amp; One-Sided `ChainCollider` Smoothing:**
  - `detectChainSegVsSphere` enforces exact radial Euclidean gating (`distSq <= (shapeRadius + edgeRadius)^2`) so distant curved segments cannot generate phantom contacts.
  - One-sided chains (`isOneSided() == true`) reject back-side contacts *before* vertex clamping (`clampChainVertexNormal`), preventing bodies behind a joint from being clamped forward through the edge.
  - Two-sided chains (`isOneSided() == false`, used by Terrain Bowls and two-way walls) clamp front-side joint contacts to $[\hat{\mathbf{n}}_{\text{prev}}, \hat{\mathbf{n}}_{\text{edge}}]$ and back-side joint contacts to $[-\hat{\mathbf{n}}_{\text{prev}}, -\hat{\mathbf{n}}_{\text{edge}}]$, eliminating ghost-vertex snags on both sides cleanly.

---

## 6. Sequential Impulse &amp; 2×2 Block LCP Solver (`ContactSolver`)

For contact point $\mathbf{p}$ with moment arms $\mathbf{r}_A = \mathbf{p} - \mathbf{x}_A$ and $\mathbf{r}_B = \mathbf{p} - \mathbf{x}_B$, directional inverse effective mass along $\hat{\mathbf{u}}$ is:

$$K_{\hat{\mathbf{u}}} = m_A^{-1} + m_B^{-1} + (\mathbf{r}_A \times \hat{\mathbf{u}})^2 I_A^{-1} + (\mathbf{r}_B \times \hat{\mathbf{u}})^2 I_B^{-1}$$

- **2×2 Active-Set Block LCP Solver (`solveNormalImpulsePair`):** Solves two same-pair manifold normal impulses $(x_0, x_1) \ge 0$ simultaneously using the symmetric $2\times 2$ Delassus matrix $\mathbf{K} = \mathbf{J}\mathbf{M}^{-1}\mathbf{J}^T$, eliminating artificial rocking torque on stacked boxes:

$$\begin{pmatrix} k_{00} &amp; k_{01} \\ k_{01} &amp; k_{11} \end{pmatrix} \begin{pmatrix} x_0 \\ x_1 \end{pmatrix} + \begin{pmatrix} b_0 \\ b_1 \end{pmatrix} = \begin{pmatrix} w_0 \\ w_1 \end{pmatrix}, \qquad x_i \ge 0,\ w_i \ge 0,\ x_i w_i = 0$$

- **Warm Starting, Friction &amp; `PreSolve`:** Re-applies `contactCache` impulses keyed by `featureId` scaled by $\Delta t / \Delta t_{\text{prev}}$; applies Coulomb cone limits $[-\mu_d J_n, +\mu_d J_n]$ with `tangentSpeed` target shifts for conveyor belts and `enabled = false` filtering for one-way platforms.

---

## 7. Conservative Advancement CCD

High-speed and `bullet` bodies sweep across $[0, 1]$ using exact minimum distance queries (`CollisionDetector::computeDistance`, `computePlaneDistance`) divided by conservative closing-speed upper bounds $v_{\max}$ (`computeTimeOfImpact`, `computePlaneTimeOfImpact`), integrating bodies up to earliest Time-of-Impact against other rigid bodies, planes, and active joint links before completing the step.

---

## 8. Bilateral Joints, Collidable Links &amp; Snap Recoil

### 8.1 Bilateral Joint Constraints
All 7 joints (`DistanceJoint`, `RevoluteJoint`, `WeldJoint`, `PrismaticJoint`, `PulleyJoint`, `GearJoint`, `WheelJoint`) solve bilateral velocity and position constraints with limits, motors, and `maxForce`/`maxTorque` fracture thresholds.

### 8.2 Physical Joint-Link Collisions
Active collidable joints expose capsule proxies along their physical spans (spring coils, rigid distance rods, weld beams, hinge arms, slider rails, wheel struts, pulley ropes). When body $C$ contacts link $[\mathbf{s}_A, \mathbf{s}_B]$ at interpolation fraction $t \in [0, 1]$:

- **Distributed Effective Mass:** Weight $w_A = 1 - t$ maps impulse to $\text{body}_A$ at $\mathbf{s}_A$ and $w_B = t$ maps impulse to $\text{body}_B$ at $\mathbf{s}_B$:

$$K_{\text{link}}(\hat{\mathbf{u}}) = K_C(\hat{\mathbf{u}}) + w_A^2 K_A(\hat{\mathbf{u}}) + w_B^2 K_B(\hat{\mathbf{u}})$$

- **CCD Sweeps &amp; Elastic Bounce:** Fast projectiles sweep against joint links inside the CCD TOI loop; elastic spring links (`frequencyHz > 0`) apply buoyant restitution (`0.78`) while rigid links apply firm structural bounce.

### 8.3 Impact Breakage, Bowstring Tug &amp; Snap Recoil
- **Impact Yield &amp; Bowstring Pull (`applyJointBreakSnapImpulse`):** When an impact impulse exceeds `maxForce * dt`, the contact caps at the failure threshold so the projectile bursts through, transmits a bounded impact yield kick to `bodyA`/`bodyB`, and applies an inward **bowstring tug** along $\hat{\mathbf{d}} = (\mathbf{s}_B - \mathbf{s}_A)/|\mathbf{s}_B - \mathbf{s}_A|$.
- **Axial Strain Recoil (`DistanceJoint::evaluateBreakage`):** When an elastic spring (`frequencyHz > 0`) breaks from internal tension or compression ($|L - L_0| > 0.02\text{ m}$), stored strain imparts a proportional recoil impulse along the spring axis.

---

## 9. Verlet Soft Bodies, Archimedes Buoyancy &amp; Thrusters

- **Verlet / PBD `SoftBody`:** Recovers velocity via $\mathbf{x} - \mathbf{x}_{\text{prev}}$, projects distance constraints, preserves closed-loop signed area via radial PBD pressure gradients (with interior rigid-body ejection and pinched-node velocity damping), resolves continuous edge-capsule collisions (`ClothSheet` &amp; `Rope`), and performs two-way `SoftBody`-vs-`SoftBody` contact impulses.
- **Hydrostatics &amp; Aerodynamics (`FluidVolume`):** Evaluates submerged area $A_{\text{sub}}$ and exact centroid $\mathbf{c}_{\text{sub}}$ via analytical circular segments or Sutherland–Hodgman polygon clipping, applying Archimedes buoyancy $\mathbf{F}_b = -\rho_{\text{fluid}}\,A_{\text{sub}}\,\mathbf{g}$ at $\mathbf{c}_{\text{sub}}$ for natural righting torque alongside stability-clamped relative drag.
- **Propulsion &amp; Shockwaves:** `BodyThruster` drives local-frame rocket thrust/torques; `applyExplosion` distributes $1 - d/R$ blast impulses across BVH-queried neighbors.

---

## 10. Island Sleeping, Diagnostics &amp; Phase 16 (3D Horizon)

- **Union-Find Island Sleeping:** Coherently sleeps resting contact/joint graphs past `timeToSleep = 0.5 s` below linear (`0.02 m/s`) and angular (`0.04 rad/s`) thresholds.
- **Telemetry &amp; Replay (`PhysicsDiagnostics`, `SimulationRecorder`):** Computes linear/angular KE, gravitational PE, total energy $E = K + U$, and momentum over 180 live oscilloscope samples and 600 scrubbable replay frames.

> [!NOTE]
> **Phase 16 (3D Physics Expansion):** Generalizes these foundations to `Vector3`, `Matrix3x3`, unit **Quaternions** ($\dot{q} = \frac{1}{2}\omega q$), world inertia tensors $I_{\text{world}}^{-1} = R I_{\text{local}}^{-1} R^T$, 3D BVHs, and GJK/EPA + 3D face-clipping manifolds.
