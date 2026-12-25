<div align="center">

# CustomPhysicsEngine & Physics Studio

**A production-style 2D physics engine written from scratch in C++20 — rigid bodies, soft bodies, SPH fluids &amp; chemistry, electromagnetism, portals, thermodynamics, rockets, and robotics inside an interactive SDL2 studio.**

<p>
  <img src="https://img.shields.io/badge/C%2B%2B-20-3b82f6?style=flat-square" alt="C++20" />
  <img src="https://img.shields.io/badge/Build-CMake%20%2B%20Ninja-475569?style=flat-square" alt="CMake + Ninja" />
  <img src="https://img.shields.io/badge/Graphics-SDL2-0ea5e9?style=flat-square" alt="SDL2" />
  <img src="https://img.shields.io/badge/CTest-9%2F9%20Passing-10b981?style=flat-square" alt="9/9 CTest Passing" />
  <img src="https://img.shields.io/badge/Roadmap-13%2F13%20Tiers%20Done-8b5cf6?style=flat-square" alt="13/13 Tiers Complete" />
  <img src="https://img.shields.io/badge/Physics%20Deps-Zero%20Third--Party-6366f1?style=flat-square" alt="Zero Third-Party Physics Deps" />
</p>

[Architecture](docs/architecture.md) · [Physics &amp; Math](docs/physics-concepts.md) · [Roadmap](docs/roadmap.md) · [Styled HTML Docs](docs/html/index.html)

</div>

---

> [!NOTE]
> **Built From First Principles:** Vector math, Dynamic AABB Tree BVHs, SAT/Voronoi/Ghost-Vertex narrow-phase collision detection, the 2×2 active-set block LCP solver, Conservative-Advancement CCD, Voronoi fracture, SPH fluids, electromagnetism, thermodynamics, analytical 2-bone IK, JSON serialization, VFX particles, and the Studio UI are implemented natively in C++20 with zero external physics, GUI, or JSON dependencies.

---

## Engine &amp; Studio Highlights

<table>
  <thead>
    <tr>
      <th width="50%">Core Physics &amp; Advanced Systems</th>
      <th width="50%">Interactive Physics Studio UI</th>
    </tr>
  </thead>
  <tbody>
    <tr>
      <td valign="top">
        <ul>
          <li><strong>Rigid Dynamics &amp; 8 Colliders:</strong> <code>Static</code>, <code>Kinematic</code> (path/orbit/pendulum drivers), and <code>Dynamic</code> bodies across Circle, AABB, OBB, N-Gon Polygon, Capsule, Compound, Plane, and freehand/two-sided <code>ChainCollider</code> terrain.</li>
          <li><strong>BVH, Block LCP &amp; CCD:</strong> SAH-balanced AVL <code>DynamicAABBTree</code>, SAT + Sutherland–Hodgman 2-point manifolds, active-set 2×2 Delassus solver, <code>featureId</code> warm starting, <code>PreSolve</code> hooks, and Conservative-Advancement TOI CCD.</li>
          <li><strong>7 Bilateral Joints &amp; Soft Bodies:</strong> Distance, Revolute, Weld, Prismatic, Pulley, Gear, and Wheel constraints with collidable link spans, breakage recoil, and cut remnants; tearable/sliceable Verlet ropes, cloth, and pressure rings.</li>
          <li><strong>Destruction, Slicing &amp; Adhesion:</strong> Real-time Voronoi fracture conserving area/mass, live Slicer Blade (<code>/</code>) cutting shapes, cloth, ropes, and joints, and sticky breakable contact welds.</li>
          <li><strong>SPH Fluids &amp; Phase Chemistry:</strong> Spatial-hash <code>Water</code>, buoyant golden <code>Oil</code>, viscous glowing <code>Lava</code>, and granular <code>Sand</code> — steam boiling on Lava/fire, oil ignition on Lava, and quantity-based water fire extinguishing.</li>
          <li><strong>Fields, Portals, Heat &amp; Rockets:</strong> Coulomb/Lorentz electromagnetism, linked <code>PortalPair</code> gates, localized <code>TimeZone</code> dilation (<code>0.05×–4.0×</code>), thermodynamics &amp; chain-reaction barrels, planetary <code>GravityWell</code>s, multi-stage rockets, and Kepler orbit conics.</li>
          <li><strong>Play Mode, Robotics &amp; VFX:</strong> No-code <code>TriggerRule</code>s wired to <code>WASD</code>/<code>Space</code>/sensors/impacts/timers; 1-click Ragdoll, Rover, Rocket, and 2-bone IK Robotic Arm builders; pooled plumes, shock diamonds, orbit trails, Camera Lock-On, and CSV export.</li>
        </ul>
      </td>
      <td valign="top">
        <ul>
          <li><strong>Command Palette (<code>Ctrl+K</code>):</strong> Fuzzy-search and run 100+ tools, presets, spawns, object actions, cleanups, themes, and help pages from the keyboard.</li>
          <li><strong>Trigger Node-Graph Editor:</strong> Dot-grid visual Event → Action graph with animated cubic-Bézier signal pulses, fire-flash highlights, inline editing, Quick Wire presets, and drag-to-rewire pins.</li>
          <li><strong>Cursor Radial Pie Menu (<code>Z</code>):</strong> Smooth <code>SDL_RenderGeometry</code> 8-slice tool wheel (hold-flick-release or tap-to-click) with a <code>Cir/Box/Poly/Cap</code> quick-spawn strip.</li>
          <li><strong>Prefab Shelf (<code>Ctrl+P</code>):</strong> Hidden by default; toggleable, movable, resizable, and scrollable floating shelf with 10 custom vector mini-icon tiles and live drag-and-drop canvas placement.</li>
          <li><strong>Light / Dark Mode &amp; Accent Picker:</strong> Instant Dark/Light canvas &amp; panel switching plus 5 live accent colors (Blue, Amber, Teal, Rose, Violet) — auto-saved to <code>settings.json</code>.</li>
          <li><strong>Live Heatmaps &amp; Sparklines:</strong> Shape-exact <code>Speed</code>, <code>Temperature</code>, <code>Kinetic Energy</code>, and <code>Sleep/Motion</code> overlays with a canvas legend bar, plus rolling <code>Spd/Tmp/Alt</code> sparklines in <code>Inspect</code>.</li>
          <li><strong>Capture, Replay &amp; Manual:</strong> Viewport BMP screenshots (<code>F12</code>), <code>3×2</code> replay contact-sheet strips, 600-frame replay scrubber, per-tab 50-step Undo/Redo, multi-tab JSON I/O, and a 3-tab User Manual.</li>
        </ul>
      </td>
    </tr>
  </tbody>
</table>

---

## Simulation Step Pipeline

```mermaid
flowchart LR
    A[1. Wake &amp; Islands] --> B[2. Fields, Fluids &amp; Rockets]
    B --> C[3. Dynamic BVH]
    C --> D[4. Narrow-Phase &amp; Links]
    D --> E[5. PreSolve &amp; Warm Start]
    E --> F[6. Block LCP &amp; Joints]
    F --> G[7. Breakage &amp; Heat]
    G --> H[8. Swept CCD &amp; TimeZones]
    H --> I[9. Triggers, IK &amp; VFX]
```

---

## Showcase Presets &amp; Interactive Labs

| Shortcut | Preset | Highlights |
|---|---|---|
| `` ` `` / `0` | **Blank Sandbox** | Clean open canvas ready to sketch, drag prefabs, or pour fluids |
| `F1` | **Mixed Sandbox** | Rigid shapes, collisions, restitution, and friction fundamentals |
| `F2` | **High-Speed CCD** | Fast projectiles &amp; thin obstacles verifying swept TOI anti-tunneling |
| `F3` | **Pyramid Stacking** | Tall box stacking showcasing 2×2 block LCP stability &amp; sleeping |
| `F4` | **Joints Showcase** | Pulley, gear, wheel, spring, weld, revolute, and sliceable links |
| `F5` | **Compound &amp; Soft** | Composite shapes, hanging ropes, cloth sheets, and squishy rings |
| `F6` | **Fluid &amp; Rocket** | Buoyancy tanks, wind tunnels, and local gimbaled rocket thrusters |
| `F7` | **Orbital Rocket** | Planetary gravity wells, staging decouplers, and Kepler orbit conics |
| `Ctrl+8` | **Fluid &amp; Chemistry Lab** | Buoyant Oil over Water, glowing Lava basin, flammable crate, barrels &amp; Sand |
| `Ctrl+9` | **Portals &amp; EM Lab** | Perpetual portal loop with `0.28×` slow-mo zone + Lorentz/Coulomb curves |
| `Ctrl+0` | **Robotics &amp; Ragdoll Arena** | Live 2-bone IK arm, rover triggering barrel blast, ragdoll &amp; `Space` jump |

---

## Quick Start (Windows / MSYS2 UCRT64)

### Prerequisites
- Windows 10/11 with **MSYS2 UCRT64** (`g++` C++20, `CMake >= 3.20`, `Ninja`, `SDL2`).

### Configure, Build &amp; Test

```powershell
# 1. Configure (first time)
cmake -S . -B build -G Ninja

# 2. Build the Studio and all test targets
cmake --build build

# 3. Run all 9 CTest suites
ctest --test-dir build --output-on-failure

# 4. Launch Physics Studio
.\build\CustomPhysicsEngine.exe
```

### Package a Standalone Release `.exe`

Compile a self-contained, GUI-only Windows executable (`dist\CustomPhysicsStudio.exe` + `dist\CustomPhysicsStudio-win64.zip`) with statically linked runtime &amp; SDL2 libraries (no MSYS2 needed on target machines):

```powershell
powershell -ExecutionPolicy Bypass -File scripts\package_release.ps1 -ToDesktop
```

---

## Studio Controls &amp; Shortcuts

<details>
<summary><strong>Click to expand complete keyboard, mouse, and tool shortcuts</strong></summary>

<br />

| Input / Shortcut | Action |
|---|---|
| `Ctrl+K` | Open **Command Palette** (fuzzy search 100+ commands &amp; actions) |
| `Z` (hold or tap) | Open **Cursor Radial Pie Menu** (8 tools + quick-spawn strip) |
| `Ctrl+P` | Toggle movable/resizable/scrollable **Prefab Shelf** |
| **Mouse Wheel** / **MMB Drag** (`Alt+Drag`) | Zoom at cursor (`0.25×`–`4.0×`) / infinite world pan |
| `Home` / `.` / `Shift+Home` | Frame all objects / frame selected / reset default camera |
| `W` / `G` / `R` / `S` | Drag / Move (`X`/`Y` lock) / Rotate / Scale active tool |
| `P` / `/` / `U` | Sketch Terrain chain / Slicer Blade / Pour SPH Water, Oil, Lava, Sand |
| `Q` / `E` &nbsp;\|&nbsp; `[` / `]` | Tilt `±5°` (`Shift` `±15°`) \| Scale `0.9×` / `1.1×` |
| `Ctrl+Z` / `Ctrl+Y` | Per-tab Undo / Redo (up to 50 snapshots) |
| `Ctrl+C` / `Ctrl+V` / `Shift+D` / `Del` (`X`) | Copy, Paste at cursor, Duplicate, or Delete selected object |
| `Ctrl+N` / `Ctrl+O` / `Ctrl+S` / `Ctrl+Shift+S` | New blank tab / Open JSON scene / Save / Save As |
| `Space` / `Right` | Play / Pause (or Play-Mode Jump input) / Step 1 frame |
| `WASD` / `Arrows` / `E` | Live Play-Mode inputs wired to `TriggerRule` actuators |
| `1`–`5` / `F` | Quick-select spawn shape (Circle, Box, N-Gon, Capsule, L-Shape) / Fire bullet |
| `K` / `B` / `V` / `C` / `L` / `Alt+S` | Contacts / BVH AABBs / Velocity vectors / CoM / Raycast laser / Sleep tint |
| `Alt+G` / `T` / `N` | Snap to grid (`0.5 m` / `15°`) / Toggle left dock / Toggle right dock |
| `F8` / `F9` / `F10` / `F11` / `F12` | Replay Record / Snapshot / Rewind / Fullscreen / Save BMP Screenshot |

</details>

---

## Project Layout &amp; Verification

```text
CustomPhysicsEngine/
├── CMakeLists.txt
├── LICENSE
├── settings.json             # Auto-saved UI theme, accent, heatmap &amp; solver prefs
├── scripts/
│   └── package_release.ps1   # Builds standalone Release EXE &amp; ZIP bundle
├── docs/
│   ├── architecture.md       # System design, file map &amp; 10-stage step pipeline
│   ├── physics-concepts.md   # Math derivations (LCP, SPH, EM, heat, IK, orbits)
│   ├── roadmap.md            # Phases 1–15, Tiers 1–4 (13/13), Stages 0–8 &amp; Phase 16
│   └── html/                 # Styled offline HTML/CSS documentation portal
├── include/
│   ├── Math/                 # Vector2
│   ├── Collision/            # 8 Colliders, BroadPhase, DynamicAABBTree, ContactSolver
│   ├── Physics/              # PhysicsWorld, RigidBody, 7 Joints, SoftBody, SPHFluid,
│   │                         # PhysicsAssembler, SceneSerializer, SimulationRecorder
│   └── Renderer/             # Renderer, EditorUI, VFXSystem, StudioSettings, FileDialog
├── src/                      # Engine &amp; Studio implementation
└── tests/                    # 9 independent CTest suites (81+ targeted checks)
```

| Suite | Coverage Highlights | Status |
|---|---|---|
| `Vector2Tests` | Vector arithmetic, dot/2D cross products, normalization, distances | Passed |
| `MaterialTests` | Density, restitution bounds, static/dynamic Coulomb friction invariants | Passed |
| `RigidBodyTests` | Euler integration, local/world forces &amp; torques, body types, inertia, sleep | Passed |
| `RotationalPhysicsTests` | Angular impulses, lever arms, rolling resistance | Passed |
| `CollisionTests` | All 8 colliders, SAT manifolds, capsules, raycasts, chains, 500-proxy BVH | Passed |
| `ContactSolverTests` | Sequential impulses, 2×2 block LCP solver, overrides, conveyors, warm start | Passed |
| `JointTests` | All 7 joints, motors/limits, link collisions, CCD snaps, breakage recoil | Passed |
| `PhysicsDiagnosticsTests` | Linear/rotational KE, gravitational PE, total energy, momentum | Passed |
| `PhysicsWorldTests` | CCD TOI, islands, fluids, rockets, fracture, slicing, sticky welds, SPH &amp; phase reactions, EM, portals, time zones, thermodynamics, triggers, IK, VFX | Passed |

> [!TIP]
> Open [`docs/html/index.html`](docs/html/index.html) locally in a browser for the styled engineering portal with sticky navigation, dark/light reading mode, architecture diagrams, and full math reference.
