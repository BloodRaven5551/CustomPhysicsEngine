<div align="center">

# Physics &amp; Mathematical Concepts

**First-principles derivations powering `CustomPhysicsEngine` — rigid dynamics, LCP solver, CCD, joints, soft bodies, SPH fluids &amp; chemistry, electromagnetism, thermodynamics, IK, and orbital mechanics.**

[Back to README](../README.md) · [Architecture](architecture.md) · [Roadmap](roadmap.md) · [Styled HTML Docs](html/physics-concepts.html)

</div>

---

## 1. Vector Mathematics &amp; Coordinate Convention

All simulation math runs in a consistent screen-aligned right-handed 2D frame where $+X$ points right and $+Y$ points downward (standard gravity is $\mathbf{g} = (0, +9.8)\text{ m/s}^2$).

$$\mathbf{a} \cdot \mathbf{b} = a_x b_x + a_y b_y, \qquad \mathbf{a} \times \mathbf{b} = a_x b_y - a_y b_x$$

For angular velocity $\omega$ and lever arm $\mathbf{r}$ from the center of mass:

$$\boldsymbol{\omega} \times \mathbf{r} = (-\omega r_y,\; +\omega r_x), \qquad \mathbf{r} \times \mathbf{F} = r_x F_y - r_y F_x$$

---

## 2. Rigid Body Dynamics &amp; Semi-Implicit Euler

`Static` bodies have $m^{-1}=0, I^{-1}=0$. `Kinematic` bodies are driven by explicit velocities/paths (`KinematicDriver`: `ManualVelocity`, `PingPongPath`, `LoopPath`, `CircularOrbit`, `SwingPendulum`) with infinite effective mass. `Dynamic` bodies preserve `dynamicMass` across mode switches and integrate via symplectic (semi-implicit) Euler:

$$\mathbf{v}_{t+\Delta t} = \mathbf{v}_t + \left(\mathbf{g} + m^{-1}\mathbf{F}_{\text{net}}\right)\Delta t_b, \qquad \mathbf{x}_{t+\Delta t} = \mathbf{x}_t + \mathbf{v}_{t+\Delta t}\,\Delta t_b$$

where $\Delta t_b = s_z\,\Delta t$ incorporates any overlapping localized `TimeZone` scale $s_z \in [0.05, 4.0]$.

---

## 3. Shape-Specific &amp; Composite Moments of Inertia

| Shape | Inertia Formula $I$ | Notes |
|---|---|---|
| Circle ($r$) | $\frac{1}{2} m r^2$ | Solid disk |
| Box / OBB ($w, h$) | $\frac{1}{12} m (w^2 + h^2)$ | Centered rectangle |
| Convex Polygon | $\frac{m}{6}\,\frac{\sum |\mathbf{p}_i \times \mathbf{p}_{i+1}|(\mathbf{p}_i^2 + \mathbf{p}_i \cdot \mathbf{p}_{i+1} + \mathbf{p}_{i+1}^2)}{\sum |\mathbf{p}_i \times \mathbf{p}_{i+1}|}$ | Centroid-recentered shoelace |
| Compound Shape | $\sum_k \left(I_k + m_k \|\mathbf{d}_k\|^2\right)$ | Parallel-axis theorem |

---

## 4. Broad-Phase BVH (`DynamicAABBTree`) &amp; Collision Detection

- **Fat AABBs &amp; Balancing:** Persistent index-based AVL tree inflating each proxy by $0.1\text{ m}$ plus a $4\times$ velocity lead vector to eliminate per-frame churn. Insertion minimizes Surface Area Heuristic (SAH) perimeter growth; slab tests prune raycasts in $O(\log N)$.
- **Unified Narrow Phase:** SAT + Sutherland–Hodgman 2-point clipping for convex hulls, closest-segment tests for capsules, and Voronoi ghost-vertex normal clamping (`clampChainVertexNormal`) across both sides of two-sided `ChainCollider` terrain segments.
- **Conservative Advancement CCD:** Advances `bullet` and fast bodies along linear/angular sweeps to the earliest `computeTimeOfImpact` event against bodies, planes, and active joint links.

---

## 5. Sequential Impulse &amp; 2×2 Block LCP Solver

For contact normal $\mathbf{n}$, lever arms $\mathbf{r}_A, \mathbf{r}_B$, and relative velocity $\mathbf{v}_{\text{rel}}$:

$$j = -\frac{(1+e)\,\mathbf{v}_{\text{rel}}\cdot\mathbf{n}}{m_A^{-1} + m_B^{-1} + I_A^{-1}(\mathbf{r}_A\times\mathbf{n})^2 + I_B^{-1}(\mathbf{r}_B\times\mathbf{n})^2}$$

When two coplanar manifold points coexist, `ContactSolver::solveNormalImpulsePair` solves the active-set $2\times 2$ Delassus LCP $\mathbf{K}\mathbf{a} = -\mathbf{b}$ simultaneously to eliminate stacking jitter and rocking. Persistent contacts warm-start cached impulses keyed by geometric `featureId`s, and `PreSolveCallback` enables one-way platforms and moving conveyor belts (`tangentSpeed`).

---

## 6. Bilateral Joints, Link Collisions, Fracture &amp; Adhesion

- **7 Bilateral Constraints:** `Distance`, `Revolute`, `Weld`, `Prismatic`, `Pulley`, `Gear`, and `Wheel` with motors, limits, and `maxForce`/`maxTorque` breakage thresholds.
- **Physical Links &amp; Recoil:** Active spans behave as collidable capsules distributing impulses via $(1-t, t)$ barycentric weights, producing bowstring inward tug on perpendicular impacts and axial snap recoil upon failure.
- **Voronoi Fracture &amp; Slicing:** Sutherland–Hodgman clipping partitions convex shapes into area-weighted shards conserving mass, momentum, charge, and angular velocity ($\mathbf{v}_i = \mathbf{v}_p + \boldsymbol{\omega}_p \times \mathbf{r}_i$). Slicing severs polygons, tearable cloth/ropes, and joints (leaving persistent spring/rod/finite-unwrapping pulley remnants).
- **Sticky Contact Welds:** Contacts exceeding `stickyThreshold` absorb normal rebound inelastically and latch via owned breakable `WeldJoint`s onto bodies or hidden static plane anchors (`0.45 s` post-break cooldown).

---

## 7. Verlet Soft Bodies &amp; Archimedes Buoyancy

- **Verlet / PBD `SoftBody`:** Distance constraints, radial PBD area-preservation for closed rings (with interior body ejection and pinched-node damping), continuous edge-capsule cloth/rope collisions, tear stress thresholds, and two-way `SoftBody`-vs-`SoftBody` coupling.
- **Hydrostatics (`FluidVolume`):** Analytical circular segments and clipped polygons yield submerged area $A_{\text{sub}}$ and centroid $\mathbf{c}_{\text{sub}}$, applying $\mathbf{F}_b = -\rho_{\text{fluid}}\,A_{\text{sub}}\,\mathbf{g}$ at $\mathbf{c}_{\text{sub}}$ for natural righting torque plus stability-clamped relative drag.

---

## 8. 2D SPH Fluids &amp; Phase-Change Chemistry (`SPHFluid`)

An $O(N)$ spatial hash (`kHashTableSize = 4096`, 2 internal substeps) evaluates 2D smoothing kernels over radius $h$:

$$W_{\text{poly6}}(r, h) = \frac{4}{\pi h^8}(h^2 - r^2)^3, \qquad \nabla W_{\text{spiky}}(\mathbf{r}, h) = -\frac{30}{\pi h^5}(h - r)^2 \frac{\mathbf{r}}{r}, \qquad \nabla^2 W_{\text{visc}}(r, h) = \frac{40}{\pi h^5}(h - r)$$

- **Material Stratification:** `Water` (clear pale aqua, $\rho_0$), hydrophobic golden `Oil` (repulsive immiscible interface + upward buoyant lift over Water), viscous glowing `Lava` (dense crimson→red→yellow), and fine granular `Sand`.
- **Real-Life Reactions:** `Water + Lava` boils Water into rising steam (`VFXSystem::emitSteam`); `Oil + Lava` ignites Oil into flames (`emitFirePuff`); Water dousing a burning body extinguishes it once sufficient water volume contacts it (small splashes boil away while excess water pools).

---

## 9. Electromagnetism (Coulomb &amp; Lorentz Forces)

Each rigid body carries conserved electric charge $q \in [-50, +50]\text{ C}$:

$$\mathbf{F}_{\text{Coulomb}} = k_e\,\frac{q_A q_B}{r^2 + \varepsilon^2}\,\hat{\mathbf{r}}, \qquad \mathbf{F}_{\text{Lorentz}} = q\left(\mathbf{v} \times B_z\hat{\mathbf{z}}\right) = q\,B_z\,(v_y, -v_x)$$

Softening ($\varepsilon = 0.35\text{ m}$) prevents singularities during close encounters; magnetic force is strictly perpendicular to $\mathbf{v}$, curving trajectories without altering kinetic energy.

---

## 10. Thermodynamics, Ignition &amp; Chain-Reaction Explosives

Bodies evolve temperature $T$ under Newton cooling, high-energy impacts, fast sliding friction, aerodynamic/re-entry drag, thruster exhaust plumes, SPH `Lava`, radiative fire spread, and water extinguishing:

$$\frac{dT}{dt} = -k_{\text{cool}}(T - T_{\text{amb}}) + \dot{q}_{\text{contact}} + \dot{q}_{\text{aero}} + \dot{q}_{\text{rad}} - \dot{q}_{\text{water}}$$

Exceeding `ignitionTemp` starts combustion; explosive fuel barrels count down `explosiveFuse` before calling `detonateBody()` to trigger radial $(1 - d/R)$ blast impulses, Voronoi shattering, and cascading thermal shockwaves (`ThermalBlastEvent`).

---

## 11. Portals, Planetary Orbits &amp; Analytical 2-Bone IK

- **Portals (`PortalPair`):** Segment gates mirror local entry offset across the exit frame, rotate $\mathbf{v}$ and $\theta$ by the gate-frame delta $\Delta\phi$, apply `exitSpeedBoost`, and enforce a `0.22 s` bidirectional cooldown.
- **Planetary Gravity &amp; Kepler Conics:** Radial `GravityWell`s apply $\mathbf{F} = -G M m\,\hat{\mathbf{r}} / r^2$. From specific orbital energy $\varepsilon = \frac{v^2}{2} - \frac{\mu}{r}$ and angular momentum $h = \mathbf{r}\times\mathbf{v}$, the engine plots live analytical ellipses/hyperbolas with Periapsis/Apoapsis markers.
- **2-Bone Inverse Kinematics (`solveTwoBoneIK`):** Given upper/forearm lengths $L_1, L_2$ and clamped target distance $d$, the law of cosines yields shoulder/elbow angles driving proportional revolute motors:

$$\cos\alpha = \frac{L_1^2 + d^2 - L_2^2}{2 L_1 d}, \qquad \cos\beta = \frac{L_1^2 + L_2^2 - d^2}{2 L_1 L_2}$$

---

## 12. Future 3D Horizon (Phase 16)

Generalizes this 2D core to `Vector3`, `Matrix3x3`, unit Quaternions ($\dot{q} = \frac{1}{2}\omega q$), world inertia tensors $I_{\text{world}}^{-1} = R I_{\text{local}}^{-1} R^T$, 3D BVHs, and GJK/EPA + 3D Sutherland–Hodgman clipping manifolds.
