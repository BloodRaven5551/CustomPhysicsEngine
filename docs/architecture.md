<div align="center">

# System Architecture

**Layering, module layout, 10-stage simulation pipeline, and Studio Workbench design for `CustomPhysicsEngine` &amp; `Physics Studio`.**

[Back to README](../README.md) · [Physics &amp; Math](physics-concepts.md) · [Roadmap](roadmap.md) · [Styled HTML Docs](html/architecture.html)

</div>

---

## 1. Architectural Layering

The repository strictly separates the **headless C++20 physics engine** (zero SDL dependencies, directly linked by all 9 CTest executables) from the **SDL2 Physics Studio frontend**.

```mermaid
flowchart TB
    subgraph Frontend["Physics Studio Frontend (SDL2)"]
        MAIN["src/main.cpp (Loop, Presets, Hotkeys, Exports)"]
        UI["EditorUI + StudioSettings (Chrome, Palette, Node Graph, Pie, Shelf)"]
        REN["Renderer + VFXSystem (Shapes, Heatmaps, Particles, Trails)"]
        IO["FileDialog + TextRenderer + BitmapFont"]
    end

    subgraph Engine["Headless Physics Core (Zero SDL Deps)"]
        WORLD["PhysicsWorld (Step Orchestrator, EM, Portals, Heat, Triggers)"]
        ASM["PhysicsAssembler (Ragdoll, Rover, Rocket, 2-Bone IK)"]
        SPH["SPHFluid (Spatial-Hash Water, Oil, Lava, Sand + Reactions)"]
        SOLVE["ContactSolver + 7 Bilateral Joints + SoftBody"]
        COLL["DynamicAABBTree + BroadPhase + CollisionDetector + 8 Colliders"]
        DATA["RigidBody + Material + SceneSerializer + SimulationRecorder"]
        MATH["Vector2"]
    end

    MAIN --> UI
    MAIN --> REN
    MAIN --> IO
    MAIN --> WORLD
    MAIN --> ASM
    REN --> WORLD
    REN --> SPH
    WORLD --> SPH
    WORLD --> SOLVE
    WORLD --> COLL
    WORLD --> DATA
    ASM --> WORLD
    SOLVE --> COLL
    COLL --> MATH
    DATA --> MATH
```

---

## 2. Repository File Map

<details>
<summary><strong>Click to expand complete directory &amp; module inventory</strong></summary>

```text
CustomPhysicsEngine/
├── CMakeLists.txt
├── LICENSE
├── settings.json                  # Persisted UI theme, accent, heatmap &amp; solver prefs
├── scripts/
│   └── package_release.ps1        # Standalone Windows Release EXE &amp; ZIP packager
├── captures/                      # Output folder for F12 BMP shots &amp; replay strips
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
│   ├── Physics/
│   │   ├── DistanceJoint.h        GearJoint.h           Material.h
│   │   ├── PhysicsAssembler.h     PhysicsDiagnostics.h  PhysicsWorld.h
│   │   ├── PrismaticJoint.h       PulleyJoint.h         RevoluteJoint.h
│   │   ├── RigidBody.h            SceneSerializer.h     SimulationRecorder.h
│   │   ├── SoftBody.h             SPHFluid.h            WeldJoint.h
│   │   └── WheelJoint.h
│   └── Renderer/
│       ├── BitmapFont.h           EditorUI.h            FileDialog.h
│       ├── Renderer.h             StudioSettings.h      TextRenderer.h
│       └── VFXSystem.h
│
├── src/
│   ├── main.cpp
│   ├── Math/          (Vector2.cpp)
│   ├── Collision/     (10 implementation units matching Collision headers)
│   ├── Physics/       (16 implementation units incl. SPHFluid &amp; PhysicsAssembler)
│   └── Renderer/      (EditorUI, FileDialog, Renderer, TextRenderer, VFXSystem)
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
      <th width="34%">Key Types</th>
      <th width="44%">Responsibilities</th>
    </tr>
  </thead>
  <tbody>
    <tr>
      <td><strong>Math</strong></td>
      <td><code>Vector2</code></td>
      <td>2D arithmetic, squared-length fast paths, safe normalization, dot and 2D scalar cross products, Euclidean distance.</td>
    </tr>
    <tr>
      <td><strong>Colliders &amp; BVH</strong></td>
      <td>8 Colliders, <code>DynamicAABBTree</code>, <code>BroadPhase</code></td>
      <td>Exact local-space geometry, centroid recentering, composite parallel-axis inertia, two-sided/one-sided chains, fat-AABB SAH/AVL BVH, and slab-pruned raycasts.</td>
    </tr>
    <tr>
      <td><strong>Narrow Phase &amp; Fracture</strong></td>
      <td><code>CollisionDetector</code>, <code>Voronoi</code> slicer</td>
      <td>SAT + Sutherland–Hodgman clipping, capsule closest segments, <code>clampChainVertexNormal</code> smoothing, Conservative-Advancement TOI, Voronoi shattering, and polygon/joint segment slicing.</td>
    </tr>
    <tr>
      <td><strong>Solver &amp; Joints</strong></td>
      <td><code>ContactSolver</code>, 7 Joint classes</td>
      <td>Sequential Impulse + active-set 2×2 Delassus block solver, <code>featureId</code> warm starting, <code>PreSolve</code> modifiers, collidable physical joint links, breakage snap recoil, and sticky welds.</td>
    </tr>
    <tr>
      <td><strong>Soft Bodies &amp; SPH</strong></td>
      <td><code>SoftBody</code>, <code>SPHFluid</code></td>
      <td>Tearable/sliceable Verlet ropes, cloth, and area-preserving rings; $O(N)$ spatial-hash SPH <code>Water</code>, buoyant <code>Oil</code>, viscous <code>Lava</code>, and <code>Sand</code> with steam, ignition, and fire-extinguishing reactions.</td>
    </tr>
    <tr>
      <td><strong>Fields, Heat &amp; Rockets</strong></td>
      <td><code>MagneticField</code>, <code>PortalPair</code>, <code>TimeZone</code>, <code>GravityWell</code>, <code>BodyThruster</code>, <code>StageDecoupler</code></td>
      <td>Coulomb/Lorentz EM deflection, frame-transformed portals, per-body time scaling (<code>0.05×–4.0×</code>), thermodynamics &amp; chain-reaction barrels, orbital gravity wells, aerodynamics, and Kepler conic prediction.</td>
    </tr>
    <tr>
      <td><strong>Triggers, IK &amp; VFX</strong></td>
      <td><code>TriggerRule</code>, <code>PhysicsAssembler</code>, <code>VFXSystem</code></td>
      <td>No-code event→action wiring with Play-Mode keys; 1-click Ragdoll, Rover, Rocket &amp; 2-bone IK Arm builders; pooled plumes, shock diamonds, steam, sparks, fire puffs, ribbon trails, and CSV export.</td>
    </tr>
    <tr>
      <td><strong>Persistence &amp; Telemetry</strong></td>
      <td><code>SceneSerializer</code>, <code>SimulationRecorder</code>, <code>StudioSettings</code></td>
      <td>Zero-dependency JSON round-trip scene persistence, auto-saved UI/solver preferences (<code>settings.json</code>), 180-sample energy oscilloscope, and 600-frame replay buffer.</td>
    </tr>
    <tr>
      <td><strong>Studio UI &amp; Renderer</strong></td>
      <td><code>Renderer</code>, <code>EditorUI</code>, <code>TextRenderer</code>, <code>FileDialog</code></td>
      <td>Light/Dark + 5-color Accent chrome, Command Palette (<code>Ctrl+K</code>), Trigger Node Graph, Radial Pie Menu (<code>Z</code>), movable/resizable/scrollable Prefab Shelf (<code>Ctrl+P</code>), Heatmaps, Sparklines, 3-tab Manual, and BMP screenshot/strip capture.</td>
    </tr>
  </tbody>
</table>

---

## 4. 10-Stage Simulation Step (`PhysicsWorld::update`)

Every fixed-timestep tick (`dt = 1/60 s`, scaled by global time scale and per-body `TimeZone` multipliers) executes deterministically:

| Stage | Phase | Description |
|---|---|---|
| **1** | **Spatial Sync &amp; Wake Flood** | Syncs `broadPhaseTree`, wakes bodies with active thrusters, kinematic drivers, or motorized joints, and floods wakefulness across contact/joint islands. |
| **2** | **Fields, Fluids &amp; Integration** | Applies `GravityWell` orbits, `BodyThruster` forces, aerodynamic lift/drag/Magnus, Coulomb &amp; Lorentz EM forces, `FluidVolume` buoyancy, and `SPHFluid` two-way coupling, then integrates velocities with per-body `TimeZone` scale. |
| **3** | **BVH Broad-Phase Filtering** | Updates fat AABB proxies, collects overlapping pairs, and filters joint-excluded and `CollisionFilter` mask/group pairs. |
| **4** | **Narrow-Phase &amp; Joint Links** | Evaluates `SensorOverlapEvent`s, builds body/plane `ContactManifold`s, and generates `JointPhysicalLink` capsule contacts against active collidable joints. |
| **5** | **`PreSolve` &amp; Preparation** | Runs `preSolveCallback` (one-way pass-through &amp; conveyor `tangentSpeed`), restitution targets, and `dtScale`-adjusted warm starting. |
| **6** | **Iterative Constraint Solve** | Runs `solverIterations` passes of 2×2 block LCP / sequential impulses, distributed joint-link impulses, sticky welds, and all 7 bilateral joint velocity solvers. |
| **7** | **Breakage, Adhesion &amp; Heat** | Evaluates joint breakage with bowstring tug / snap recoil, latches sticky contact welds, updates `updateThermodynamics` (cooling, friction/impact/aero/Lava heat, water dousing, fuse detonation), and queues Voronoi fractures. |
| **8** | **Swept CCD TOI &amp; Integration** | Advances `bullet` and fast bodies through earliest `computeTimeOfImpact` events against bodies, planes, and joint links, integrates remaining `dt * timeScale`, and applies `PortalPair` transfers. |
| **9** | **Positional Correction** | Runs `positionIterations` passes separating remaining rigid, joint-link, soft-body, and bilateral joint drift. |
| **10** | **Cache, Triggers, Events &amp; Sleep** | Updates `contactCache`, syncs post-step BVH AABBs, evaluates `TriggerRule`s (lighting signal wires), puts settled Union-Find islands to sleep, emits `CollisionCallback`s, and publishes `StepStats`. |

---

## 5. Studio Workbench Chrome Architecture

```text
┌──────────────────────────────────────────────────────────────────────────────────┐
│ Menu: File Edit View Select Add Object Help  │ Search Ctrl+K │ Light │ Manual │T│N│
├──────────────────────────────────────────────────────────────────────────────────┤
│ Action Bar: Presets (Blank, F1..F7) │ Play/Step/1.0x/Reset/Clear │ Grid/CCD/...  │
├──────────────────────────────────────────────────────────────────────────────────┤
│ Workspace Tabs: [ Blank Arena * ] [ Lab 2 ] [ + ]        Undo │ Redo │ Save As   │
├───┬──────────────────────────────────────────────────────────┬───────────────────┤
│ D │ Lab Status &amp; Active Tool          [Heatmap Legend Bar]   │ Scene Collection  │
│ r │                                                          │  ▾ Rigid / Soft   │
│ a │          2D Interactive Viewport (Dark / Light)          │  ▾ Joints / Zones │
│ g │    • Modals: Command Palette (Ctrl+K), Node Graph,       ├───────────────────┤
│ / │      3-Tab Manual, Cursor Radial Pie Menu (Z)            │ Inspector Tabs    │
│ S │    • Floating: Movable/Resizable Prefab Shelf (Ctrl+P)   │ [Create|Joints|   │
│ l │          ┌──────────────────────────────────┐            │  World|Inspect]   │
│ i │          │ Play │ Step │ 1.0x │ Snap │ Rec  │            │  • Spd/Tmp/Alt    │
│ c │          │ (Scrub │ Strip │ Exit in Replay) │            │    Sparklines     │
│ e │          └──────────────────────────────────┘            │  • Accent Swatch  │
├───┴──────────┴──────────────────────────────────┴────────────┴───────────────────┤
│ Hints: W/G/R/S | P Terrain | / Slice | U Fluid | Ctrl+8/9/0 Labs │ KE │ FPS      │
└──────────────────────────────────────────────────────────────────────────────────┘
```
