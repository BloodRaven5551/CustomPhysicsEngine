# CustomPhysicsEngine & Physics Studio

A modular **2D rigid-body and soft-body physics engine** written from scratch in **C++20**, featuring an interactive **SDL2 Physics Simulation Studio** for real-time experimentation, visualization, and validation.

No third-party physics engine (such as Box2D) or external GUI toolkit is used—the math, collision detection, sequential impulse constraint solver, continuous collision detection, soft bodies, and studio UI are built cleanly from first principles.

---

## Key Engine Capabilities

### Rigid Body Dynamics & Solver
- **Semi-Implicit Euler Integration** with linear/angular damping, force/torque accumulation, and split velocity/position solver loops (`PhysicsWorld`).
- **Sequential Impulse Solver (`ContactSolver`)** with Coulomb static/dynamic friction, restitution, iterative penetration resolution, and **geometric `featureId` warm starting** across 2-point Sutherland-Hodgman contact manifolds.
- **Continuous Collision Detection (`CCD`)** using Conservative Advancement swept Time-of-Impact (`computeTimeOfImpact`, `computePlaneTimeOfImpact`) and `RigidBody::setBullet(true)` tunneling prevention.
- **Island Sleeping & Wake Propagation** using Union-Find connected-component islands across active contacts and joints.

### Collision Detection & Spatial Queries
- **Broad Phase (`BroadPhase`)**: Sweep-and-Prune AABB pair generation with `WorldAABB` debug overlays.
- **7 Collider Types**:
  - `CircleCollider`
  - `AABBCollider` (non-rotating axis-aligned boxes)
  - `OBBCollider` (oriented bounding boxes)
  - `PolygonCollider` (arbitrary convex hulls with winding normalization, centroid recentering, and `makeRegular`)
  - `CapsuleCollider` (stadium shape with composite parallel-axis inertia)
  - `CompoundCollider` (multi-child rigid shapes with CoM recentering & parallel-axis inertia)
  - `PlaneCollider` (half-space boundaries & walls)
- **Spatial Queries & Filtering**: `raycast`, `raycastAll`, `queryAABB`, `queryPoint`, `queryShape`, `CollisionFilter` (`categoryBits`, `maskBits`, `groupIndex`), and non-resolving `setSensor` trigger zones with `Begin` / `Active` / `End` events.

### Constraints, Joints & Soft Bodies
- **7 Bilateral Joint Types**:
  - `DistanceJoint` (rigid rods & unconditionally stable damped springs)
  - `RevoluteJoint` (2-DOF hinge with optional angle limits & torque-limited motor)
  - `WeldJoint` (3-DOF rigid & flexible lock)
  - `PrismaticJoint` (1-DOF axis slider with travel limits & force-limited motor)
  - `PulleyJoint` (block-and-tackle mechanical advantage ratio)
  - `GearJoint` (couples revolute/prismatic joint coordinates)
  - `WheelJoint` (damped suspension spring + limits + drive motor)
- **Verlet / Position-Based Soft Bodies (`SoftBody`)**:
  - Ropes (`makeRope`), cloth grids (`makeClothGrid`), and area-preserving squishy rings (`makeSquishyRing`) with two-way rigid body coupling.

---

## Interactive Physics Studio

Launching `CustomPhysicsEngine.exe` (or the standalone `CustomPhysicsStudio.exe`) opens a **resizable, fullscreen-capable (`F11` / Maximize)** workbench starting on a clean **Blank Canvas**:

- **Top Toolbar**: Switch instantly between **Blank**, demo presets (**F1–F5**), **Play / Pause**, single **Step (`1/60s`)**, **0.25× Slow-Mo**, **Reset**, **Clear**, **Grid**, **Contacts**, **CCD**, and **Fullscreen (`F11`)**, plus a collapsible (`<`) sidebar.
- **Left Workbench (4 Tabs with inline `?` explanations & step-by-step guides)**:
  - **Create**: `Drag / Grab`, `Spawn`, `Launch` (with live gravity-compensated parabolic arc & speed readout), `Measure` (distance + raycast ruler), 6 shape presets (including variable `N-Gon` sides), physics sliders, collapsible advanced flags (`Bullet`, `Sensor`, `Initial Spin`), and 1-click prefabs (`Soft Ring`, `Cloth Sheet`, `Rope`, `Crate Tower`).
  - **Joints**: **Joint Builder** (`Spring/Rod`, `Hinge`, `Weld`, `Slider`, `Wheel`, `Pin World` with step-by-step linking) and **Force Effects** (`Blast` shockwaves, `Vortex` pull, `Repel` field).
  - **World**: Gravity presets (`0G`, `Moon`, `Earth`, `2.5x`, `Flip`) + continuous `Gravity X/Y`, `Time Scale`, solver iteration sliders, `CCD` / `Warm Starting` / `Sleeping` / `Arena Bounds`, and debug overlays.
  - **Inspect**: Live selection inspector to view and edit position, velocity, angular velocity, restitution, friction, `Bullet` mode, duplicate/delete bodies, and monitor Linear/Rotational Kinetic Energy and contact telemetry.

### Keyboard Shortcuts

| Key | Action |
|---|---|
| `F11` | Toggle Fullscreen |
| `0` / `` ` `` | Load Blank Sandbox |
| `F1`–`F5` / `Tab` | Switch Showcase Presets (Mixed, CCD Lab, Pyramid, Joints, Compound & Soft) |
| `Space` / `N` | Play / Pause, or Step 1 frame while paused |
| `R` | Reset current scene |
| `1`–`5` | Select Circle / Box / N-Gon / Capsule / Compound L |
| `F` | Fire high-speed bullet toward cursor |
| `L` / `T` | Toggle cursor Raycast Laser / Toggle CCD |
| `B` / `V` / `C` / `K` / `S` | Toggle Broad-Phase AABBs / Velocities / CoM / Contacts / Sleep Tint |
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
│   ├── architecture.md       # System design & module responsibilities
│   ├── physics-concepts.md   # Mathematical derivations (impulses, SAT, constraints)
│   └── roadmap.md            # Development milestones (Phases 1–16)
├── include/
│   ├── Math/                 # Vector2
│   ├── Collision/            # Colliders, BroadPhase, CollisionDetector, ContactSolver
│   ├── Physics/              # RigidBody, PhysicsWorld, Joints, SoftBody, Diagnostics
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
3. `RigidBodyTests` — Integration, forces/torques, inertia tensors, sleep timers, compound CoM
4. `RotationalPhysicsTests` — Angular impulses, lever arms, rolling behavior
5. `CollisionTests` — All shape pairs, SAT manifolds, capsules, raycasting, compounds
6. `ContactSolverTests` — Sequential impulses, restitution, friction cones, warm starting
7. `JointTests` — Distance, Revolute, Weld, Prismatic, Pulley, Gear, and Wheel constraints
8. `PhysicsDiagnosticsTests` — Kinetic/potential/mechanical energy, linear & angular momentum
9. `PhysicsWorldTests` — World stepping, island sleeping, CCD TOI, spatial queries, sensors, soft bodies

---

## Documentation

- [Architecture Guide](docs/architecture.md)
- [Physics & Mathematical Concepts](docs/physics-concepts.md)
- [Development Roadmap](docs/roadmap.md)
