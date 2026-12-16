<div align="center">

# CustomPhysicsEngine & Physics Studio

**A modular 2D rigid-body, soft-body, fluid, and constraint physics engine written from scratch in C++20 — paired with a modern SDL2 Physics Studio workbench.**

<p>
  <img src="https://img.shields.io/badge/C%2B%2B-20-3b82f6?style=flat-square" alt="C++20" />
  <img src="https://img.shields.io/badge/Build-CMake%20%2B%20Ninja-475569?style=flat-square" alt="CMake + Ninja" />
  <img src="https://img.shields.io/badge/Graphics-SDL2-0ea5e9?style=flat-square" alt="SDL2" />
  <img src="https://img.shields.io/badge/CTest-9%2F9%20Passing-10b981?style=flat-square" alt="9/9 CTest Passing" />
  <img src="https://img.shields.io/badge/Physics%20Deps-Zero%20Third--Party-6366f1?style=flat-square" alt="Zero Third-Party Physics Deps" />
</p>

[Architecture](docs/architecture.md) · [Physics & Math](docs/physics-concepts.md) · [Roadmap](docs/roadmap.md) · [Styled HTML Docs](docs/html/index.html)

</div>

---

> [!NOTE]
> **Built From First Principles:** Vector math, Dynamic AABB Tree BVHs, SAT/Voronoi/Ghost-Vertex collision detection, the 2×2 active-set block LCP solver, Conservative-Advancement CCD, Archimedes hydrostatics, Verlet/PBD soft bodies, JSON serialization, and the Studio UI are implemented natively in C++20 with zero external physics, GUI, or JSON dependencies.

---

## Core Architecture & Capabilities

<table>
  <thead>
    <tr>
      <th width="50%">Physics &amp; Solver Engine</th>
      <th width="50%">Interactive Physics Studio</th>
    </tr>
  </thead>
  <tbody>
    <tr>
      <td valign="top">
        <ul>
          <li><strong>Body Dynamics:</strong> <code>Static</code>, <code>Kinematic</code>, and <code>Dynamic</code> rigid bodies, semi-implicit Euler integration, exponential damping, local/world point forces, and Union-Find island sleeping.</li>
          <li><strong>8 Colliders:</strong> Circle, AABB, OBB, Convex Polygon (<code>N-Gon</code>), Capsule, Composite Compound, Plane, and two-sided / one-sided <code>ChainCollider</code> terrain with Voronoi ghost-vertex smoothing.</li>
          <li><strong>Broad &amp; Narrow Phase:</strong> Persistent SAH-balanced AVL <code>DynamicAABBTree</code> BVH + Sweep-and-Prune, SAT + Sutherland–Hodgman 2-point manifolds, and Conservative-Advancement TOI CCD.</li>
          <li><strong>Block LCP &amp; Hooks:</strong> Sequential Impulse + active-set 2×2 Delassus solver (<code>solveNormalImpulsePair</code>), geometric <code>featureId</code> warm starting, <code>PreSolve</code> contact modifiers, and <code>Begin/Stay/End</code> lifecycle events.</li>
          <li><strong>Interactable Joints:</strong> All 7 bilateral constraints (<code>Distance</code>, <code>Revolute</code>, <code>Weld</code>, <code>Prismatic</code>, <code>Pulley</code>, <code>Gear</code>, <code>Wheel</code>) with collidable link spans, CCD sweeps, breakage thresholds, and elastic snap recoil / bowstring tug.</li>
          <li><strong>Soft Bodies, Fluids &amp; Rockets:</strong> Two-way coupled Verlet/PBD ropes, cloth sheets, and area-preserving rings; Archimedes polygon/circle buoyancy &amp; wind drag; local gimbaled <code>BodyThruster</code>s and BVH shockwaves.</li>
        </ul>
      </td>
      <td valign="top">
        <ul>
          <li><strong>4-Zone Dark Workbench:</strong> Top 7-menu bar + workspace tabs, left 12-tool vector dock, interactive Scene Outliner + 4-tab inspector (<code>Create</code>, <code>Joints</code>, <code>World</code>, <code>Inspect</code>), and bottom transport pill.</li>
          <li><strong>Multi-Scene &amp; Native I/O:</strong> Independent workspace tabs with dirty tracking, per-tab 50-step Undo/Redo, Copy/Paste/Duplicate, and native Windows JSON Save/Open dialogs.</li>
          <li><strong>Viewport Gizmos &amp; Snap:</strong> Direct Move (<code>G</code> + X/Y axis locks), Rotate (<code>R</code>), and Scale (<code>S</code>) handles for both rigid and soft bodies, with <code>0.5 m</code> / <code>15°</code> grid snapping and <code>Home</code>/<code>.</code> framing.</li>
          <li><strong>Full-Link Joint Rendering:</strong> Visual spring coils, rigid distance rods, weld beams, hinge arms, slider guide rails with end stops, suspension struts, and pulley ropes.</li>
          <li><strong>Telemetry &amp; Replay:</strong> Live 180-sample KE / Total Energy oscilloscope and 600-frame timeline scrubber for frame-by-frame impact inspection.</li>
          <li><strong>Built-In Manual &amp; Fullscreen:</strong> Interactive Help Manual modal and inline <code>?</code> concept tooltips, plus <code>F11</code> fullscreen support.</li>
        </ul>
      </td>
    </tr>
  </tbody>
</table>

---

## Simulation Pipeline Overview

```mermaid
flowchart LR
    A[1. Wake Sync & Islands] --> B[2. Fluids, Thrusters & Forces]
    B --> C[3. Dynamic BVH Broad-Phase]
    C --> D[4. Narrow-Phase & Joint Links]
    D --> E[5. PreSolve & Warm Start]
    E --> F[6. Block LCP & Joint Solver]
    F --> G[7. Breakage & Snap Recoil]
    G --> H[8. Swept CCD TOI & Integrate]
    H --> I[9. Position Correction & Sleep]
```

---

## Quick Start (Windows / MSYS2 UCRT64)

### Prerequisites
- Windows 10/11 with the **MSYS2 UCRT64** toolchain (`g++` C++20, `CMake >= 3.20`, `Ninja`, `SDL2`).

### Configure, Build & Test

```powershell
# 1. Configure (first time)
cmake -S . -B build -G Ninja

# 2. Build the Studio and all test executables
cmake --build build

# 3. Run all 9 CTest suites
ctest --test-dir build --output-on-failure

# 4. Launch the interactive Physics Studio
.\build\CustomPhysicsEngine.exe
```

### Package a Standalone Single-File Release `.exe`

Compile a self-contained, GUI-only Windows executable (`dist\CustomPhysicsStudio.exe` + `dist\CustomPhysicsStudio-win64.zip`) with statically linked runtime & SDL2 libraries (runs on Windows 10/11 without MSYS2 installed):

```powershell
# Pass -ToDesktop to copy CustomPhysicsStudio.exe directly to your Desktop
powershell -ExecutionPolicy Bypass -File scripts\package_release.ps1 -ToDesktop
```

---

## Studio Controls & Shortcuts

<details>
<summary><strong>Click to expand keyboard, mouse, and workbench shortcuts</strong></summary>

<br />

| Input / Shortcut | Action |
|---|---|
| **Mouse Wheel** / **Middle-Drag** (or `Alt + Left Drag`) | Cursor-anchored zoom (`0.25×`–`4.0×`) & infinite world pan |
| `Home` / `.` | Reset camera framing / Frame selected body |
| `W` / `G` / `R` / `S` | Switch to Drag, Move (`X`/`Y` axis lock), Rotate, or Scale tool |
| `Shift+0.5` Pill / Snap Toggle | Toggle `0.5 m` position & `15°` rotation grid snapping |
| `Ctrl+Z` / `Ctrl+Y` | Per-tab Undo / Redo (up to 50 snapshots) |
| `Ctrl+C` / `Ctrl+V` / `Shift+D` / `Del` | Copy, Paste, Duplicate, or Delete selected object |
| `Ctrl+N` / `Ctrl+O` / `Ctrl+S` | New workspace tab / Open JSON scene / Save JSON scene |
| `Space` / `N` | Play / Pause simulation, or advance 1 frame (`1/60 s`) while paused |
| `F1`–`F6` / `Tab` / `` ` `` | Load preset scenes (Mixed, CCD, Pyramid, Joints, Soft/Compound, Buoyancy & Rocket Lab) or Blank Arena |
| `1`–`5` | Quick-select spawn shape (Circle, Box, N-Gon, Capsule, Compound L) |
| `F` / `T` / `L` | Fire high-speed bullet / Toggle CCD / Toggle Raycast Laser |
| `B` / `V` / `C` / `K` / `H` | Toggle BVH AABBs / Velocities / CoM markers / Contact gizmos / Sleep tint |
| `F8` / `F9` / `F10` / `F11` | Toggle Replay Record / Quick Snapshot / Rewind / Fullscreen |

</details>

---

## Project Layout & Test Verification

```text
CustomPhysicsEngine/
├── CMakeLists.txt
├── LICENSE
├── scripts/
│   └── package_release.ps1   # Builds standalone Release EXE & ZIP bundle
├── docs/
│   ├── architecture.md       # System design, file map & 10-stage pipeline
│   ├── physics-concepts.md   # Mathematical derivations (BVH, SAT, LCP, joints, fluids)
│   ├── roadmap.md            # Development milestones & stabilization history
│   └── html/                 # Styled offline HTML/CSS documentation portal
├── include/
│   ├── Math/                 # Vector2
│   ├── Collision/            # 8 Colliders, BroadPhase, DynamicAABBTree, CollisionDetector, ContactSolver
│   ├── Physics/              # PhysicsWorld, RigidBody, 7 Joints, SoftBody, SceneSerializer, SimulationRecorder
│   └── Renderer/             # Renderer, EditorUI, TextRenderer, BitmapFont, FileDialog
├── src/                      # Engine & Studio implementation
└── tests/                    # 9 independent CTest suites
```

| Suite | Coverage Highlights | Status |
|---|---|---|
| `Vector2Tests` | Vector arithmetic, dot/2D cross products, normalization, distances | Passed |
| `MaterialTests` | Density, restitution bounds, static/dynamic Coulomb friction invariants | Passed |
| `RigidBodyTests` | Euler integration, local/world forces & torques, body types, inertia tensors, sleep timers | Passed |
| `RotationalPhysicsTests` | Angular impulses, lever arms, rolling behavior | Passed |
| `CollisionTests` | All 8 colliders, SAT manifolds, capsules, raycasts, two-sided & one-sided chains, 500-proxy BVH | Passed |
| `ContactSolverTests` | Sequential impulses, 2×2 block LCP solver, overrides, conveyor `tangentSpeed`, warm starting | Passed |
| `JointTests` | All 7 joint types, motors/limits, link collisions, CCD snaps, bowstring/stretch recoil | Passed |
| `PhysicsDiagnosticsTests` | Linear/rotational KE, gravitational PE, total mechanical energy, momentum conservation | Passed |
| `PhysicsWorldTests` | Broad-phase/CCD TOI, islands, `PreSolve`, `FluidVolume`, `BodyThruster`, `SoftBody` coupling, JSON & replay | Passed |

> [!TIP]
> Open [`docs/html/index.html`](docs/html/index.html) locally in a browser for a styled technical reference portal with sidebar navigation, architectural diagrams, and math formatting.
