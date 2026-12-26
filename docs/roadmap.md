<div align="center">

# Development Roadmap

**Engineering milestones for `CustomPhysicsEngine` &amp; `Physics Studio` — Phases 1–15, Stages 0–8, Tiers 1–4 (13/13), and Phase 16 (3D).**

[Back to README](../README.md) · [Architecture](architecture.md) · [Physics &amp; Math](physics-concepts.md) · [Styled HTML Docs](html/roadmap.html)

</div>

---

## Progress Summary

| Track | Scope | Status |
|---|---|---|
| **Phases 1–15** | Core C++20 2D math, 8 colliders, BVH, 2×2 LCP solver, CCD, 7 joints, queries, soft bodies | **Completed** |
| **Stages 0–5** | Standalone packaging, body types, events, Chain/BVH/`PreSolve`, fluids/rockets, JSON &amp; replay | **Completed** |
| **Stage 6** | 4-Zone Studio Workbench UI (menus, tabs, gizmos, outliner, undo/redo, snap, manual) | **Completed** |
| **Stage 7** | Soft-body edge-capsule &amp; ring stabilization, two-sided chain fix, collidable joint links &amp; recoil | **Completed** |
| **Tiers 1–4 (1–13)** | Kinematics, rocketry/orbits, fracture, slicing, adhesion, SPH, EM, portals, heat, triggers, IK, VFX | **Completed (13/13)** |
| **Stage 8** | Showcase Labs (`Ctrl+8/9/0`), Light/Dark + Accent theme, `settings.json`, Command Palette, Node Graph, Pie Menu, Prefab Shelf, Heatmaps, Sparklines &amp; BMP Exports | **Completed (7/7)** |
| **Stages 9–10** | Multi-Format Spatial Audio (`miniaudio` + `stb_vorbis`), Acoustic Ripples, Blueprints, A/B Compare, GIF Export, Streamlines, Onion-Skinning, Impact Cam &amp; Readout Pins | **In Progress (5/12)** |
| **Phase 16** | 3D Math (`Vector3`, Quaternions), 3D Inertia, GJK/EPA &amp; 3D Viewport | **Planned** |

---

## Core 2D Engine Milestones (Phases 1–15)

<details>
<summary><strong>Phases 1–11 — Math, Rigid Bodies, Collisions, Restitution, Friction &amp; Damping</strong> (Completed)</summary>

- [x] **Phase 1:** C++20 CMake + Ninja + MSYS2 UCRT64 project setup and SDL2 integration.
- [x] **Phase 2:** `Vector2` math foundation (arithmetic, dot/cross, magnitude, safe normalization) + `Vector2Tests`.
- [x] **Phase 3:** `RigidBody` mass/inertia, force/torque integration, semi-implicit Euler + `RigidBodyTests`.
- [x] **Phase 4:** `PhysicsWorld` fixed-timestep accumulator loop, gravity, planes + `PhysicsWorldTests`.
- [x] **Phase 5–7:** `CircleCollider`, `PlaneCollider`, impulse resolution, and validated `[0, 1]` restitution.
- [x] **Phase 8:** `Material` class with static/dynamic Coulomb friction invariants + `MaterialTests`.
- [x] **Phase 9–11:** Rotational impulses, solid-disk inertia, bounded arenas, exponential damping, rolling resistance + `RotationalPhysicsTests`.

</details>

- [x] **Phase 12 — Persistent Sequential Impulse Solver &amp; CCD:** `Contact`, `contactCache` (`featureId` warm starting), 2-point clipped manifolds, 1D Sweep-and-Prune `BroadPhase`, Conservative Advancement TOI CCD (`setBullet`), and `ContactSolverTests`.
- [x] **Phase 13 — Multi-Shape Colliders &amp; Composite Shapes:** `AABBCollider`, `OBBCollider`, `PolygonCollider` (`N-Gon`), `CapsuleCollider`, composite `CompoundCollider` with parallel-axis inertia, and unified SAT / capsule / Voronoi narrow phase.
- [x] **Phase 13B — Diagnostics &amp; Island Sleeping:** `PhysicsDiagnostics` energy/momentum verification, `StepStats` telemetry, rest hysteresis, Union-Find island sleeping, and multi-hop wake propagation.
- [x] **Phase 14 — Decoupled Rendering &amp; Interactive Sandbox:** RAII SDL2 `Renderer`, debug overlays (BVH, velocities, CoM, contacts, sleep tint), cursor drag tether, and preset scenes.
- [x] **Phase 15 — Bilateral Constraints, Spatial Queries, Filtering &amp; Soft Bodies:** All 7 joints (`Distance`, `Revolute`, `Weld`, `Prismatic`, `Pulley`, `Gear`, `Wheel`) + `JointTests`; BVH `raycast`, `raycastAll`, `queryAABB`, `queryPoint`, `queryShape`; `CollisionFilter` &amp; `setSensor` events; Verlet/PBD `SoftBody`.

---

## Production Evolution Milestones (Stages 0–8)

- [x] **Stage 0 — Standalone Distribution Packager:** GUI-only Release build + single-file EXE &amp; ZIP packager ([`scripts/package_release.ps1`](../scripts/package_release.ps1)) with `-ToDesktop` deployment.
- [x] **Stage 1 — Body Types, Collision Events &amp; Joint Breakage:** `Static` / `Kinematic` / `Dynamic` switching preserving `dynamicMass`, `CollisionEvent` `Begin`/`Stay`/`End` lifecycles, and `maxForce`/`maxTorque` breakage thresholds.
- [x] **Stage 2A — Chain Terrain &amp; 2×2 Block LCP Solver:** `ChainCollider` with Voronoi ghost-vertex smoothing (`makeArc`, closed loops) and `ContactSolver::solveNormalImpulsePair` active-set $2\times 2$ Delassus solver.
- [x] **Stage 2B — Dynamic AABB Tree BVH &amp; `PreSolve` Hooks:** SAH-balanced AVL `DynamicAABBTree` (`0.1 m` fat margin, `4×` velocity lead, slab raycasts) and `PreSolveCallback` (`tangentSpeed` conveyors, one-way filtering, overrides).
- [x] **Stage 3 — Fluids, Buoyancy, Thrusters &amp; Camera Navigation:** `FluidVolume` Archimedes buoyancy &amp; drag, `BodyThruster` gimbaled rockets, BVH `applyExplosion`, cursor-anchored zoom, and infinite world pan.
- [x] **Stage 4 — JSON Persistence &amp; Snapshot/Rewind:** Dependency-free `SceneSerializer` round-trip JSON I/O across all colliders, joints, soft bodies, SPH particles, EM fields, portals, time zones, thermodynamics, triggers, fluids, thrusters, and surface tags.
- [x] **Stage 5 — Telemetry Oscilloscope &amp; Replay Scrubber:** `SimulationRecorder` (180 energy samples + 600 replay frames), live `KE`/`E` plot, and replay transport bar.
- [x] **Stage 6 — Modern 4-Zone Studio Workbench UI:** Collapsible docks, 12-tool vector bar, multi-scene workspace tabs with dirty indicators, native Windows JSON Save/Open dialogs, per-tab 50-step Undo/Redo, Copy/Paste/Duplicate, scrollable Scene Outliner, 7-menu bar, `0.5 m`/`15°` grid snap, and `Home`/`.` framing.
- [x] **Stage 7 — Soft-Body, Chain &amp; Joint-Link Physics Stabilization:** Edge-capsule cloth/rope collisions, `SoftRing` stabilization &amp; interior ejection, two-sided `Terrain Bowl` smoothing, collidable physical joint links with CCD sweeps, full connecting-beam rendering, and snap recoil / bowstring tug.
- [x] **Stage 8 — Showcase Labs, Theming &amp; Power-User Studio UI Suite:**
  - [x] **Showcase Labs:** `Ctrl+8` (`Fluid &amp; Chemistry Lab`), `Ctrl+9` (`Portals &amp; EM Lab`), and `Ctrl+0` (`Robotics &amp; Ragdoll Arena`).
  - [x] **3-Tab User Manual &amp; Menu Audit:** `Controls &amp; Shortcuts`, `All Features`, and `Physics Guide` modal; all dropdown menu handlers verified wired.
  - [x] **Light / Dark Mode + `settings.json` + 5-Color Accent Picker:** Theme switcher in top bar, `View` menu, and `World` tab; Blue/Amber/Teal/Rose/Violet accents with dynamic chrome wiring and auto-persisted `settings.json`.
  - [x] **Command Palette (`Ctrl+K`):** 100+ fuzzy-searchable commands with keyboard navigation and input gating.
  - [x] **Visual Trigger Node-Graph Editor:** Dot-grid Event → Action graph with animated cubic-Bézier signal pulses, fire-flashes, inline steppers, Quick Wire presets, and drag-to-rewire pins.
  - [x] **Cursor Radial Pie Menu (`Z`):** Smooth `SDL_RenderGeometry` 8-slice tool wheel (hold-flick-release or tap-to-click) with `Cir/Box/Poly/Cap` quick-spawn strip.
  - [x] **Prefab Shelf (`Ctrl+P`):** Closed by default; movable via grip header, resizable with auto-wrapping grid, mouse-wheel/draggable scrollbar, 10 vector mini-icons, and live drag-and-drop canvas placement.
  - [x] **Live Heatmap Overlays &amp; Legend:** Shape-exact `Speed`, `Temperature`, `Kinetic Energy`, and `Sleep/Motion` modes with top-right canvas gradient legend.
  - [x] **Property Sparklines &amp; BMP Exports:** Rolling `Spd`/`Tmp`/`Alt` mini-plots inside `Inspect`, viewport BMP screenshots (`F12`), and `3×2` (`1200×450`) replay contact-sheet strips.

---

## Advanced 2D Capabilities Roadmap (Tiers 1–4 · Items 1–13)

### Tier 1 — Foundation Upgrades
- [x] **1. Advanced Kinematics &amp; Keyframe Animator:** Velocity-coupled `KinematicDriver`s (`ManualVelocity`, `PingPongPath`, `LoopPath`, `CircularOrbit`, `SwingPendulum`) with `Linear`/`EaseInOut` timing, endpoint dwell timers, auto-orientation &amp; spin, automatic waking of sleeping contacts, interactive viewport gizmos, JSON serialization, and `Inspect` UI controls.
- [x] **2. Multi-Stage Rocketry, Aerodynamics &amp; Planetary Orbits:** Radial `GravityWell` planets/moons ($GM/r^2$) + atmospheric shells, multi-thruster &amp; RCS mounts (staging `1..4`, burn delays, fuel depletion), breakable `StageDecoupler`s, aerodynamic lift/drag/Magnus spin, live analytical Keplerian orbit conic prediction, and `F7 Orbit` lab.
- [x] **3. Interactive Fluids, Terrain Sketching &amp; Collision Layers:** Selectable/resizable `FluidVolume` tanks &amp; wind zones, freehand/polyline `ChainCollider` terrain drawing (`P`), and interactive `CollisionFilter` (`categoryBits`, `maskBits`, `groupIndex`) matrix UI.

### Tier 2 — Destructible Physics &amp; Soft-Material Mechanics
- [x] **4. Real-Time Voronoi Fracture:** Impact- &amp; explosion-triggered Sutherland–Hodgman convex Voronoi shard splitting conserving area/mass and inheriting linear + rotational ($\boldsymbol{\omega} \times \mathbf{r}$) velocities, with multi-generation depth control and JSON persistence.
- [x] **5. Interactive Slicer Tool &amp; Tearable Soft Bodies:** Tearable `SoftBody` cloth/ropes/rings snapping past `maxStretchRatio`/`tearForce`, real-time Slicer Blade (`/`), persistent cut-joint remnants (springs, rods, finite-length unwrapping pulley ropes), and convex polygon slicing.
- [x] **6. Sticky / Adhesive Materials &amp; Breakable Contact Welds:** Toggleable contact adhesion with inelastic splat-latching via owned breakable `WeldJoint`s onto bodies and `PlaneCollider`s, `0.45 s` break cooldown, strain-tinted bond rendering, and `Detach Sticky Bonds`.

### Tier 3 — Field Physics, Pourable Liquids &amp; Thermodynamics
- [x] **7. 2D SPH Fluid &amp; Granular Particle Solver:** $O(N)$ spatial-hash Smoothed-Particle Hydrodynamics (`SPHFluid`) with 2D Poly6/Spiky/Viscosity kernels, 2 substeps, seamless `Water`, buoyant golden `Oil`, viscous glowing `Lava`, and fine `Sand`, plus `Water+Lava → Steam`, `Oil+Lava → Ignition`, and quantity-based fire extinguishing.
- [x] **8. Electromagnetism (Charge, Coulomb &amp; Lorentz Forces):** Per-body electric charge $q \in [-50, +50]\text{ C}$, softened $1/r^2$ Coulomb forces, uniform `MagneticField` Lorentz deflection $\mathbf{F} = q\,\mathbf{v}\times\mathbf{B}$, charge conservation on fracture/slice, and field/badge/link rendering.
- [x] **9. Portals &amp; Time-Dilation Zones:** Bidirectional `PortalPair` segment gates transforming position, velocity (`exitSpeedBoost`), and rotation with cooldowns, plus localized `TimeZone` scaling (`[0.05×, 4.0×]`) per body.
- [x] **10. Temperature, Ignition &amp; Chain-Reaction Explosives:** Per-body thermodynamics with ambient cooling, impact/sliding/aero/exhaust/Lava/blast heating, radiative fire spread, cascading barrel detonations (`ThermalBlastEvent`), and subtle heat rim / flame / hazard diamond rendering.

### Tier 4 — Playable Game Logic, Robotics &amp; VFX Studio
- [x] **11. No-Code Trigger Wiring &amp; Playable Game Mode:** `TriggerRule` event-to-action system linking `SensorEnter`, `ImpactThreshold`, `TimerInterval`, and live Play-Mode `KeyPressed` inputs (`WASD`/Arrows/`Space`/`E`) directly to physics actuators, with animated signal wires and visual Node-Graph editing.
- [x] **12. Ragdoll / Articulated Robot &amp; IK Builder:** Reusable `PhysicsAssembler` module spawning 1-click 11-part Ragdolls, suspension Rovers, 2-Stage Rockets, and motorized 2-bone Robotic Arms driven by analytical law-of-cosines IK (`solveTwoBoneIK`) with live cursor tracking.
- [x] **13. Multi-Layer VFX Particles, Orbit Trails &amp; Camera Tracking:** Pure C++ `VFXSystem` emitting exhaust plumes, Mach shock diamonds, smoke, steam, sparks, dust, splashes, and fire puffs; speed-tinted ribbon trails (`kMaxTrailPoints = 96`); smooth Camera Lock-On; and CSV export (`telemetry_export.csv`).

---

## Stages 9–10 — Spatial Audio &amp; Standout Studio Features (Steps 1–12)

### Stage 9 — Multi-Format Spatial Audio Engine (`miniaudio.h` + `stb_vorbis`)
- [x] **Step 1 — Audio Engine Core &amp; Built-In Procedural SFX:** Vendor `third_party/miniaudio.h` (+ `stb_vorbis.c` for `.ogg`), add `include/Renderer/SoundEngine.h` &amp; `src/Renderer/SoundEngine.cpp` (`CustomPhysicsEngine` target only), thread-safe voice mixer, 8 procedural SFX (`Impact`, `Blast`, `Shatter`, `Slice/Snap`, `Thruster`, `Steam/Splash`, `Portal`, `Trigger`), cooldown limiting, and headless silent fallback.
- [x] **Step 2 — Multi-Format Custom Sound Import &amp; `World` Audio Panel:** Decode `.wav`/`.mp3`/`.flac`/`.ogg`, native `FileDialog` import filters, `World` tab `AUDIO &amp; SFX` panel (Master ON/OFF, Volume, per-event Mute/Preview/Import/Reset), `Ctrl+K` commands, and `settings.json` persistence.
- [x] **Step 3 — Live Physics Hooks, Stereo Panning, Material Presets &amp; Slow-Mo Pitch Shift:** Wire collisions, fracture, slicing, joint snaps, thermal blasts, continuous rocket thrust, SPH steam/splash/fire crackle, portals, and triggers with screen-space stereo panning, zoom attenuation, material tones, and time-dilation pitch shifting.
- [x] **Step 4 — Per-Object Sound Controls &amp; Scene JSON Persistence:** Pure-data `soundEnabled`, `soundMaterial`, and `customImpactSoundPath` on `RigidBody`, `Inspect` tab controls, `SceneSerializer` JSON round-trip, and Duplicate/Paste/shard propagation.
- [x] **Step 5 — Acoustic Sound-Wave Visualizer Rings &amp; Audio Polish:** Expanding intensity-coded ripple rings from loud impacts/blasts/shatters, toggleable in `World`/`View`/`Ctrl+K`, plus anti-clipping/spam stress tuning.

### Stage 10 — Standout Creative &amp; Engineering Studio Features
- [ ] **Step 6 — Physics Blueprints (Custom Saved Prefabs):** Save any selected contraption to `blueprints/*.json` and drag-and-drop it directly from the `Ctrl+P` Prefab Shelf across scenes.
- [ ] **Step 7 — Live Split-Screen A/B Comparison Mode:** Two synchronized side-by-side arenas from one snapshot with varied parameter(s) and live comparative delta telemetry.
- [ ] **Step 8 — Animated GIF Clip Exporter:** Pure C++ zero-dependency GIF encoder inside the Replay scrubber exporting `captures/clip_NNN.gif`.
- [ ] **Step 9 — Vector Field Streamlines &amp; Flow Visualizer:** Animated streamline ribbons/arrows across `GravityWell`, `MagneticField`, `FluidVolume`, and `TimeZone` fields.
- [ ] **Step 10 — Motion Onion-Skinning &amp; Cinematic Impact Cam:** Fading pose silhouettes behind fast bodies/ragdolls/rockets plus optional brief auto-slow-mo (`0.22×`), micro shake, and focus pulse on massive impacts.
- [ ] **Step 11 — Interactive Experiment Pins &amp; On-Canvas Callouts:** Pinnable live readout tags (`v`, `a`, `KE`, `T`, `q`, altitude) attached to moving bodies with peak markers.
- [ ] **Step 12 — Final Verification, Packaging &amp; Docs Refresh:** Standalone `scripts/package_release.ps1 -ToDesktop` check, **9/9 CTest suites**, refreshed `README.md` / `docs/` / HTML portal, and updated 3-Tab Manual.

---

## Next Up: Future 3D Expansion (Phase 16)

- [ ] **Release Package Refresh:** Re-run `scripts/package_release.ps1 -ToDesktop` to publish updated Stage 8 standalone binaries.
- [ ] **Phase 16A — 3D Math &amp; Kinematics:** `Vector3`, `Matrix3x3`, unit Quaternions ($\dot{q} = \frac{1}{2}\omega q$), and world-space 3D inertia tensors ($I_{\text{world}}^{-1} = R I_{\text{local}}^{-1} R^T$).
- [ ] **Phase 16B — 3D Broad &amp; Narrow Phase:** 3D `DynamicAABBTree`, GJK distance + Expanding Polytope Algorithm (EPA), and 3D Sutherland–Hodgman face clipping.
- [ ] **Phase 16C — 3D Viewport:** Hardware-accelerated 3D rendering frontend decoupled cleanly from the 3D physics core.

---

> [!NOTE]
> **Verification Status:** All **9/9 CTest suites** pass (`Vector2Tests`, `MaterialTests`, `RigidBodyTests`, `RotationalPhysicsTests`, `CollisionTests`, `ContactSolverTests`, `JointTests`, `PhysicsDiagnosticsTests`, `PhysicsWorldTests`).
