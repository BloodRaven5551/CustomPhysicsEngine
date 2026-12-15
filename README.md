# CustomPhysicsEngine & Physics Studio

A modular **2D rigid-body, soft-body, fluid, and constraint physics engine** written from scratch in **C++20**, paired with an interactive **SDL2 Physics Simulation Studio** for real-time experimentation, frame-by-frame replay analysis, and JSON scene authoring.

No third-party physics library (such as Box2D) or external GUI/JSON library is used—vector math, broad-phase BVH trees, SAT/Voronoi/Ghost-Vertex collision detection, a 2×2 block LCP sequential impulse solver, Conservative-Advancement CCD, Archimedes hydrostatics, Verlet soft bodies, JSON serialization, and the Studio workbench UI are built cleanly from first principles.

---

## Key Engine Capabilities

### Rigid Body Dynamics & Constraint Solver
- **Dynamic, Kinematic & Static Bodies (`BodyType`)** with semi-implicit Euler integration, exponential linear/angular damping, local/world point forces & impulses (`applyForceAtPoint`, `applyLocalForceAtLocalPoint`, `applyImpulseAtPoint`), and velocity queries at arbitrary world points.
- **Sequential Impulse + 2×2 Block LCP Solver (`ContactSolver`)** combining Gauss-Seidel iterations with an exact active-set $2\times 2$ Delassus block solver (`solveNormalImpulsePair`) for stable heavy stacking, Coulomb static/dynamic friction, restitution threshold clamping, iterative positional correction, and **geometric `featureId` warm starting**.
- **`PreSolve` Contact Modification Hooks (`PhysicsWorld::setPreSolveCallback`)** supporting per-contact enable/disable filtering (one-way platforms), target tangent surface speed (`Contact::tangentSpeed` conveyor belts), and per-contact friction/restitution overrides.
- **Collision Lifecycle Events (`CollisionEvent`)** tracking `Begin`, `Stay`, and `End` contact transitions across awake and sleeping islands via callbacks and per-step getters.
- **Continuous Collision Detection (`CCD`)** using Conservative Advancement swept Time-of-Impact (`computeTimeOfImpact`, `computePlaneTimeOfImpact`) and `RigidBody::setBullet(true)` tunneling prevention.
- **Union-Find Island Sleeping & Wake Propagation** across cached contacts, joints, thrusters, and fluid currents.

### Broad Phase, Narrow Phase & Spatial Queries
- **Dynamic AABB Tree BVH (`DynamicAABBTree`)** with fat AABBs, velocity displacement prediction, Surface Area Heuristic (SAH) insertion, AVL balancing, and slab-pruned $O(\log N)$ AABB/raycast traversal (alongside `BroadPhase` 1D Sweep-and-Prune).
- **8 Collider Types**:
  - `CircleCollider`
  - `AABBCollider` (non-rotating axis-aligned boxes)
  - `OBBCollider` (oriented bounding boxes)
  - `PolygonCollider` (arbitrary convex hulls with winding normalization, centroid recentering, and `makeRegular`)
  - `CapsuleCollider` (stadium shape with composite parallel-axis inertia)
  - `CompoundCollider` (multi-child rigid shapes with CoM recentering & parallel-axis inertia)
  - `ChainCollider` (continuous open terrain, `makeArc` half-pipes, and closed loops with Voronoi **ghost-vertex smoothing** & tangent-span manifolds)
  - `PlaneCollider` (infinite half-space boundaries & walls)
- **Spatial Queries & Filtering**: BVH-accelerated `raycast`, `raycastAll`, `queryAABB`, `queryPoint`, `queryShape`, `CollisionFilter` (`categoryBits`, `maskBits`, `groupIndex`), and non-resolving `setSensor` trigger zones with `Begin` / `Active` / `End` overlap events.

### Joints, Soft Bodies, Fluids & Propulsion
- **7 Bilateral Joint Types**:
  - `DistanceJoint` (rigid rods & unconditionally stable damped springs, breakable via `setMaxForce`)
  - `RevoluteJoint` (2-DOF hinge with angle limits, torque-limited motor, and breakable `setMaxForce`/`setMaxTorque`)
  - `WeldJoint` (3-DOF rigid & flexible lock, breakable via `setMaxForce`/`setMaxTorque`)
  - `PrismaticJoint` (1-DOF axis slider with travel limits & force-limited motor)
  - `PulleyJoint` (block-and-tackle mechanical advantage ratio)
  - `GearJoint` (couples revolute/prismatic joint coordinates)
  - `WheelJoint` (damped suspension spring + limits + drive motor)
- **Verlet / Position-Based Soft Bodies (`SoftBody`)**: Ropes (`makeRope`), cloth grids (`makeClothGrid`), and area-preserving squishy rings (`makeSquishyRing`) with two-way rigid-body coupling.
- **Fluid & Wind Volumes (`PhysicsWorld::FluidVolume`)**: Analytical circular-segment and Sutherland–Hodgman polygon buoyancy clipping (`applyForceAtPoint` at exact displaced centroid for Archimedes righting torque), ambient flow currents, and stability-clamped hydrodynamic/aerodynamic drag.
- **Rocket Thrusters & Explosions**: Local-frame `BodyThruster` forces/gimbals (`addThruster`) and BVH-accelerated radial shockwaves (`applyExplosion`).

### Persistence, Telemetry & Replay
- **Dependency-Free JSON Serialization (`SceneSerializer`)**: Lossless export/import of world configuration, planes, all 8 colliders, all 7 joints, soft bodies, fluids, thrusters, and conveyor/one-way `SceneSurfaceTag`s (`serializeToJson`, `deserializeFromJson`, `saveToFile`, `loadFromFile`).
- **Telemetry & Replay Recording (`SimulationRecorder`)**: Rolling 180-sample kinetic/potential/total mechanical energy telemetry plus a compact 600-frame transform/velocity replay buffer for timeline scrubbing.

---

## Interactive Physics Studio

Launching `CustomPhysicsEngine.exe` (or the standalone `CustomPhysicsStudio.exe`) opens a **resizable, fullscreen-capable (`F11` / Maximize)** workbench with infinite pan/zoom navigation starting on a clean **Blank Canvas**:

- **Top Toolbar**: Switch between **Blank** and presets (**F1–F6**), **Play / Pause**, **Step (`1/60s`)**, **0.25× Slow-Mo**, **Reset**, **Clear**, **Grid**, **Contacts**, **CCD**, **Snap (`F9`)**, **Rewind (`F10`)**, **Save**, **Load**, **Rec (`F8`)**, and **Fullscreen (`F11`)**.
- **Left Workbench (4 Tabs with inline `?` explanations & step-by-step guides)**:
  - **Create**: `Drag / Grab`, `Spawn`, `Launch` (gravity-compensated parabolic preview & speed readout), `Measure` (distance + raycast ruler), 6 shape presets (including variable `N-Gon` sides), physics sliders, collapsible advanced flags (`Bullet`, `Sensor`, `Initial Spin`), and 1-click prefabs (`Soft Ring`, `Cloth Sheet`, `Rope`, `Crate Tower`, `Bowl`, `Conveyor`, `1-Way`).
  - **Joints**: **Joint Builder** (`Spring/Rod`, `Hinge`, `Weld`, `Slider`, `Wheel`, `Pin World`) and **Force Effects** (`Blast` shockwaves, `Vortex` pull, `Repel` field).
  - **World**: Gravity presets (`0G`, `Moon`, `Earth`, `2.5x`, `Flip`) + continuous `Gravity X/Y`, `Time Scale`, solver iteration sliders, `CCD` / `Warm Starting` / `Sleeping` / `Arena Bounds`, debug overlays, and **Fluids & Camera** (`+ Pool`, `+ Wind`, `Clear`, `Camera Zoom`, `Reset Camera`).
  - **Inspect**: Edit body type (`Dynamic` / `Kinematic` / `Static`), velocity, spin, bounce, friction, `Bullet` CCD mode, **Rocket Thruster + Thrust Force** on movable bodies, **One-Way Platform / Conveyor Speed** on static platforms, and monitor a **Live KE & Total Energy Oscilloscope** alongside contact telemetry.
- **Floating Replay Transport Bar**: Appears at the bottom of the canvas during recording or replay to **Play / Pause** or **scrub frame-by-frame** through recorded impacts.

### Controls & Shortcuts

| Input / Key | Action |
|---|---|
| **Mouse Wheel** / **Middle-Drag** (or `Alt+Left Drag`) | Cursor-anchored zoom (`0.25x`–`4.0x`) & infinite world pan |
| `Home` | Reset camera zoom and center |
| `F11` | Toggle Fullscreen |
| `0` / `` ` `` | Load Blank Sandbox |
| `F1`–`F6` / `Tab` | Switch Presets (Mixed, CCD, Pyramid, Joints, Compound/Soft, **Buoyancy & Rocket Lab**) |
| `Space` / `N` | Play / Pause, or Step 1 frame while paused |
| `F8` | Start / Stop Replay Recording |
| `F9` / `F10` | Capture in-memory Snapshot / Rewind to Snapshot |
| `Ctrl+S` / `Ctrl+L` | Save / Load `studio_scene.json` |
| `R` | Reset current preset |
| `1`–`5` | Select Circle / Box / N-Gon / Capsule / Compound L |
| `F` | Fire high-speed bullet toward cursor |
| `L` / `T` | Toggle cursor Raycast Laser / Toggle CCD |
| `B` / `V` / `C` / `K` / `S` | Toggle BVH AABBs / Velocities / CoM / Contacts / Sleep Tint |
| `Delete` / `Esc` | Delete selected body / Cancel active link or aim |

---

## Project Structure

```text
CustomPhysicsEngine/
├── CMakeLists.txt
├── LICENSE
├── scripts/
│   └── package_release.ps1   # Builds single-file standalone Release EXE & ZIP
├── docs/
│   ├── architecture.md       # System design, file map & 12-stage simulation pipeline
│   ├── physics-concepts.md   # Mathematical derivations (BVH, SAT, LCP block solver, buoyancy)
│   └── roadmap.md            # Development milestones (Phases 1–16)
├── include/
│   ├── Math/                 # Vector2
│   ├── Collision/            # 8 Colliders, BroadPhase, DynamicAABBTree, CollisionDetector, ContactSolver
│   ├── Physics/              # RigidBody, PhysicsWorld, 7 Joints, SoftBody, SceneSerializer, SimulationRecorder, Diagnostics
│   └── Renderer/             # SDL2 Renderer, TextRenderer, BitmapFont, EditorUI
├── src/                      # Engine & Studio implementation
└── tests/                    # 9 independent CTest suites
```

---

## Building & Testing (Windows / MSYS2 UCRT64)

### Prerequisites
- Windows with **MSYS2 UCRT64** toolchain (`GCC` / `g++` C++20, `CMake`, `Ninja`, `SDL2`)

### Build & Run Tests

```powershell
# Configure (first time)
cmake -S . -B build -G Ninja

# Build engine + tests
cmake --build build

# Run all 9 test suites
ctest --test-dir build --output-on-failure

# Launch interactive studio (dev build)
.\build\CustomPhysicsEngine.exe
```

### Build a Single Standalone `.exe` (No DLLs Required)

To compile a standalone, GUI-only Release executable (`dist/CustomPhysicsStudio.exe` and `dist/CustomPhysicsStudio-win64.zip`) that runs on any Windows 10/11 PC without MSYS2 installed:

```powershell
# Add -ToDesktop to copy CustomPhysicsStudio.exe directly to your Desktop
powershell -ExecutionPolicy Bypass -File scripts\package_release.ps1 -ToDesktop
```

---

## Test Suites (`9/9` Passing)

1. `Vector2Tests` — Vector arithmetic, dot/cross products, normalization, orthogonality
2. `MaterialTests` — Density, restitution, static/dynamic friction invariant enforcement
3. `RigidBodyTests` — Integration, local/world forces & torques, body types, inertia tensors, sleep timers, compound CoM
4. `RotationalPhysicsTests` — Angular impulses, lever arms, rolling behavior
5. `CollisionTests` — All 8 shape families, SAT manifolds, capsules, raycasting, compounds, ghost-vertex chains, and 500-proxy `DynamicAABBTree` BVH queries
6. `ContactSolverTests` — Sequential impulses, 2×2 block LCP solver, restitution/friction overrides, conveyor `tangentSpeed`, warm starting
7. `JointTests` — Distance, Revolute, Weld, Prismatic, Pulley, Gear, Wheel, and breakable joint constraints
8. `PhysicsDiagnosticsTests` — Kinetic/potential/mechanical energy, linear & angular momentum
9. `PhysicsWorldTests` — World stepping, island sleeping, CCD TOI, BVH spatial queries, `CollisionEvent` / `PreSolve` (one-way & conveyors), `FluidVolume` buoyancy/wind, `BodyThruster`, `applyExplosion`, `SceneSerializer` JSON round-trip determinism, and `SimulationRecorder` replay scrubbing

---

## Documentation

- [Architecture Guide](docs/architecture.md)
- [Physics & Mathematical Concepts](docs/physics-concepts.md)
- [Development Roadmap](docs/roadmap.md)
