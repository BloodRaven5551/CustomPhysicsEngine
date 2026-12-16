<div align="center">

# System Architecture

**Module boundaries, dependency layering, file inventory, and the 10-stage fixed-timestep simulation pipeline.**

[Back to README](../README.md) · [Physics & Math](physics-concepts.md) · [Roadmap](roadmap.md) · [Styled HTML Docs](html/architecture.html)

</div>

---

## 1. Architectural Layering

`CustomPhysicsEngine` separates pure simulation logic (`Math/`, `Collision/`, `Physics/`) from presentation and window management (`Renderer/`, `src/main.cpp`). All simulation subsystems operate in metric units ($\text{m}, \text{kg}, \text{s}, \text{rad}$) with zero dependency on SDL2.

```mermaid
flowchart TD
    UI["Studio Host & UI Layer<br/>main.cpp · EditorUI · Renderer · TextRenderer · FileDialog"] --> PW["Simulation World & Registry<br/>PhysicsWorld · SceneSerializer · SimulationRecorder · PhysicsDiagnostics"]
    PW --> COL["Collision & Constraint Solvers<br/>DynamicAABBTree · BroadPhase · CollisionDetector · ContactSolver"]
    PW --> ENT["Bodies, Joints & Media<br/>RigidBody · 7 Joints · SoftBody · Material"]
    COL --> SHAPE["8 Collider Primitives<br/>Circle · AABB · OBB · Polygon · Capsule · Compound · Chain · Plane"]
    COL --> MATH["Math Foundation<br/>Vector2"]
    ENT --> MATH
    SHAPE --> MATH
```

> [!IMPORTANT]
> **Ownership Model:** `PhysicsWorld` holds non-owning pointers (`RigidBody*`, `PlaneCollider*`, joint pointers, `SoftBody*`, `FluidVolume*`, `BodyThruster*`). When loading JSON scenes or restoring undo/replay snapshots, `SerializedSceneData` owns the materialized object containers cleanly.

---

## 2. Repository File Map

<details>
<summary><strong>Click to expand complete directory &amp; module inventory</strong></summary>

```text
CustomPhysicsEngine/
├── CMakeLists.txt
├── LICENSE
├── README.md
├── scripts/
│   └── package_release.ps1
│
├── include/
│   ├── Math/
│   │   └── Vector2.h
│   ├── Collision/
│   │   ├── AABBCollider.h         BroadPhase.h          CapsuleCollider.h
│   │   ├── ChainCollider.h        CircleCollider.h      CollisionDetector.h
│   │   ├── CollisionFilter.h      CollisionResolver.h   CompoundCollider.h
│   │   ├── Contact.h              ContactSolver.h       DynamicAABBTree.h
│   │   ├── OBBCollider.h          PlaneCollider.h       PolygonCollider.h
│   └── Physics/
│   │   ├── DistanceJoint.h        GearJoint.h           Material.h
│   │   ├── PhysicsDiagnostics.h   PhysicsWorld.h        PrismaticJoint.h
│   │   ├── PulleyJoint.h          RevoluteJoint.h       RigidBody.h
│   │   ├── SceneSerializer.h      SimulationRecorder.h  SoftBody.h
│   │   └── WeldJoint.h            WheelJoint.h
│   └── Renderer/
│       ├── BitmapFont.h           EditorUI.h            FileDialog.h
│       ├── Renderer.h             TextRenderer.h
│
├── src/
│   ├── main.cpp
│   ├── Math/          (Vector2.cpp)
│   ├── Collision/     (10 implementation units matching Collision headers)
│   ├── Physics/       (14 implementation units matching Physics headers)
│   └── Renderer/      (EditorUI.cpp, FileDialog.cpp, Renderer.cpp, TextRenderer.cpp)
│
├── tests/             (9 independent CTest executables)
└── docs/              (architecture.md, physics-concepts.md, roadmap.md, html/)
```

</details>

---

## 3. Subsystem Breakdown

<table>
  <thead>
    <tr>
      <th width="22%">Module</th>
      <th width="36%">Key Types</th>
      <th width="42%">Responsibilities</th>
    </tr>
  </thead>
  <tbody>
    <tr>
      <td><strong>Math</strong></td>
      <td><code>Vector2</code></td>
      <td>2D vector arithmetic, squared magnitude fast paths, zero-safe normalization, dot and 2D scalar cross products, Euclidean distance.</td>
    </tr>
    <tr>
      <td><strong>Colliders</strong></td>
      <td><code>Circle</code>, <code>AABB</code>, <code>OBB</code>, <code>Polygon</code>, <code>Capsule</code>, <code>Compound</code>, <code>Chain</code>, <code>Plane</code></td>
      <td>Exact local-space geometry, centroid recentering, analytical/composite moments of inertia, scaling, and two-sided or one-sided chain terrain segments.</td>
    </tr>
    <tr>
      <td><strong>Broad Phase</strong></td>
      <td><code>DynamicAABBTree</code>, <code>BroadPhase</code></td>
      <td>Persistent index-based BVH with fat AABBs (<code>0.1 m</code> margin + <code>4×</code> velocity lead), SAH perimeter insertion, AVL balancing, and slab-pruned raycasts alongside 1D Sweep-and-Prune.</td>
    </tr>
    <tr>
      <td><strong>Narrow Phase &amp; Queries</strong></td>
      <td><code>CollisionDetector</code></td>
      <td>Unified SAT + Sutherland–Hodgman clipping, capsule closest segments, <code>clampChainVertexNormal</code> Voronoi smoothing (supporting both sides of two-sided chains), Conservative-Advancement TOI, and ray/AABB/point/shape queries.</td>
    </tr>
    <tr>
      <td><strong>Solver</strong></td>
      <td><code>ContactSolver</code>, <code>Contact</code></td>
      <td>Projected Gauss-Seidel sequential impulses, active-set 2×2 Delassus block solver (<code>solveNormalImpulsePair</code>), geometric <code>featureId</code> warm starting, Coulomb friction, and <code>PreSolve</code> surface modifiers.</td>
    </tr>
    <tr>
      <td><strong>Joints &amp; Links</strong></td>
      <td><code>DistanceJoint</code>, <code>RevoluteJoint</code>, <code>WeldJoint</code>, <code>PrismaticJoint</code>, <code>PulleyJoint</code>, <code>GearJoint</code>, <code>WheelJoint</code></td>
      <td>Bilateral velocity/position constraints with motors and limits, threshold breakage (<code>maxForce</code>/<code>maxTorque</code>), physical capsule-link collisions &amp; CCD sweeps, and snap recoil / bowstring tug on fracture.</td>
    </tr>
    <tr>
      <td><strong>Soft Bodies &amp; Environments</strong></td>
      <td><code>SoftBody</code>, <code>PhysicsWorld::FluidVolume</code>, <code>BodyThruster</code></td>
      <td>Verlet/PBD ropes, cloth sheets (with continuous edge-capsule collision &amp; weight sag), and area-preserving rings with two-way rigid/soft coupling; Archimedes buoyancy/wind drag; local gimbaled thrusters &amp; radial explosions.</td>
    </tr>
    <tr>
      <td><strong>Persistence &amp; Telemetry</strong></td>
      <td><code>SceneSerializer</code>, <code>SimulationRecorder</code>, <code>PhysicsDiagnostics</code></td>
      <td>Dependency-free JSON round-trip persistence across all entities and surface tags, live 180-sample KE/U/E metrics, and a 600-frame timeline replay buffer.</td>
    </tr>
    <tr>
      <td><strong>Studio UI &amp; Renderer</strong></td>
      <td><code>Renderer</code>, <code>EditorUI</code>, <code>TextRenderer</code>, <code>FileDialog</code>, <code>main.cpp</code></td>
      <td>4-zone workbench chrome, 7-menu bar, multi-scene workspace tabs, 12-tool vector dock, interactive gizmos, scrollable Scene Outliner, filled value-bar inspector, per-tab 50-step Undo/Redo, native OS dialogs, and manual modal.</td>
    </tr>
  </tbody>
</table>

---

## 4. 10-Stage Simulation Step (`PhysicsWorld::update`)

Every fixed-timestep tick (`dt = 1/60 s`, scaled by time scale) executes deterministically in the following stages:

| Stage | Phase | Description |
|---|---|---|
| **1** | **Spatial Sync &amp; Wake Flood** | Syncs `broadPhaseTree`, wakes bodies with active thrusters or motorized joints, and propagates wakefulness across `contactCache` and active joints. |
| **2** | **Fluids, Thrusters &amp; Integration** | Applies `BodyThruster` local forces, queries BVH for `FluidVolume` buoyancy centroids &amp; stability-clamped drag, adds gravity &amp; rolling resistance, and calls `integrateVelocities(dt)`. |
| **3** | **BVH Broad-Phase Filtering** | Updates fat AABB proxies (`moveProxy`), collects overlapping candidate pairs, and filters non-colliding joint pairs and `CollisionFilter` masks/groups. |
| **4** | **Narrow-Phase &amp; Joint Links** | Evaluates `SensorOverlapEvent` lifecycles, wakes hit islands, builds body/plane `ContactManifold`s, and builds `JointPhysicalLink` capsule contacts against active collidable joints. |
| **5** | **`PreSolve` &amp; Preparation** | Runs `preSolveCallback` (enabling one-way pass-through and conveyor `tangentSpeed`), computes restitution targets, and warm-starts cached impulses (`dtScale`). |
| **6** | **Iterative Constraint Solve** | Runs `solverIterations` passes of 2×2 block LCP / sequential contact impulses, joint link distributed impulses (`(1-t, t)`), and all 7 bilateral joint velocity solvers. |
| **7** | **Breakage &amp; Snap Recoil** | Feeds link impact impulses into `evaluateBreakage`, triggering `applyJointBreakSnapImpulse` (bowstring tug + yield kick) and axial spring snap recoil when thresholds are exceeded. |
| **8** | **Swept CCD TOI &amp; Integration** | Advances `bullet` and fast bodies through earliest `computeTimeOfImpact` events against bodies, planes, and active joint links (breaking or reflecting cleanly), then integrates remaining `dt`. |
| **9** | **Positional Correction** | Runs `positionIterations` passes separating remaining rigid, joint-link, and bilateral joint positional drift. |
| **10** | **Cache, Events &amp; Sleeping** | Updates `contactCache`, syncs post-step BVH AABBs, puts settled Union-Find islands to sleep, emits `CollisionCallback` (`Begin`/`Stay`/`End`), and publishes `StepStats`. |

---

## 5. Studio Workbench Chrome Architecture

```text
┌──────────────────────────────────────────────────────────────────────────────┐
│ Menu Bar: File  Edit  View  Select  Add  Object  Help                        │
├──────────────────────────────────────────────────────────────────────────────┤
│ Action Bar: Undo │ Redo │ Presets (Blank, F1..F6) │ Simulation Status        │
├──────────────────────────────────────────────────────────────────────────────┤
│ Workspace Tabs: [ Blank Arena * ] [ Scene 2 ] [ + ]                          │
├───┬──────────────────────────────────────────────────────┬───────────────────┤
│ D │                                                      │ Scene Outliner    │
│ r │                                                      │  ▾ RigidBodies    │
│ a │                                                      │  ▾ SoftBodies     │
│ g │                                                      │  ▾ Joints         │
│ … │              2D Interactive Viewport                 │  ▾ Fluids         │
│ S │         (Grid, Gizmos, Trajectories, Lasers)         ├───────────────────┤
│ p │                                                      │ Inspector Tabs    │
│ a │                                                      │ [Create|Joints|   │
│ w │                                                      │  World|Inspect]   │
│ n │          ┌───────────────────────────────┐           │  • Filled Sliders │
│ … │          │ Play │ Step │ 1.0x │ Snap │Rec│           │  • ? Tooltips     │
├───┴──────────┴───────────────────────────────┴───────────┴───────────────────┤
│ Status Bar: Controls Summary │ FPS / Substeps │ Active Tool │ Objects Count  │
└──────────────────────────────────────────────────────────────────────────────┘
```
