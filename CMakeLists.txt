
cmake_minimum_required(VERSION 3.20)

project(CustomPhysicsEngine VERSION 0.1.0 LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

find_package(SDL2 REQUIRED)

# Main Physics Engine

add_executable(CustomPhysicsEngine
    src/main.cpp
    src/Math/Vector2.cpp
    src/Physics/Material.cpp
    src/Physics/RigidBody.cpp
    src/Physics/DistanceJoint.cpp
    src/Physics/GearJoint.cpp
    src/Physics/PrismaticJoint.cpp
    src/Physics/PulleyJoint.cpp
    src/Physics/RevoluteJoint.cpp
    src/Physics/WeldJoint.cpp
    src/Physics/WheelJoint.cpp
    src/Physics/PhysicsWorld.cpp
    src/Physics/PhysicsAssembler.cpp
    src/Physics/SceneSerializer.cpp
    src/Physics/SimulationRecorder.cpp
    src/Physics/SoftBody.cpp
    src/Physics/SPHFluid.cpp
    src/Renderer/VFXSystem.cpp
    src/Collision/BroadPhase.cpp
    src/Collision/DynamicAABBTree.cpp
    src/Collision/CollisionDetector.cpp
    src/Collision/CollisionResolver.cpp
    src/Collision/ContactSolver.cpp
    src/Collision/PlaneCollider.cpp
    src/Collision/CapsuleCollider.cpp
    src/Collision/ChainCollider.cpp
    src/Collision/CompoundCollider.cpp
    src/Collision/PolygonCollider.cpp
    src/Physics/PhysicsDiagnostics.cpp
    src/Renderer/TextRenderer.cpp
    src/Renderer/EditorUI.cpp
    src/Renderer/FileDialog.cpp
    src/Renderer/SoundEngine.cpp
    src/Renderer/Renderer.cpp
)

target_include_directories(CustomPhysicsEngine
    PRIVATE include
)

target_compile_definitions(CustomPhysicsEngine
    PRIVATE SDL_MAIN_HANDLED
)

option(CUSTOM_PHYSICS_STATIC_RUNTIME "Statically link C/C++ standard runtime libraries on MinGW" OFF)
option(CUSTOM_PHYSICS_WIN32_GUI "Build CustomPhysicsEngine as a Windows GUI app without a console window" OFF)
option(CUSTOM_PHYSICS_SINGLE_EXE "Statically link SDL2 and C/C++ runtime into one self-contained executable" OFF)

if(CUSTOM_PHYSICS_SINGLE_EXE AND TARGET SDL2::SDL2-static)
    target_link_libraries(CustomPhysicsEngine
        PRIVATE SDL2::SDL2-static
    )
else()
    target_link_libraries(CustomPhysicsEngine
        PRIVATE SDL2::SDL2
    )
endif()

if(WIN32)
    target_link_libraries(CustomPhysicsEngine
        PRIVATE gdi32 comdlg32 ole32 winmm
    )
    if(CUSTOM_PHYSICS_WIN32_GUI)
        set_target_properties(CustomPhysicsEngine PROPERTIES
            WIN32_EXECUTABLE TRUE
        )
    endif()
endif()

if(MINGW)
    if(CUSTOM_PHYSICS_SINGLE_EXE)
        target_link_options(CustomPhysicsEngine PRIVATE
            -static
            -static-libgcc
            -static-libstdc++
        )
    elseif(CUSTOM_PHYSICS_STATIC_RUNTIME)
        target_link_options(CustomPhysicsEngine PRIVATE
            -static-libgcc
            -static-libstdc++
        )
    endif()
endif()

# Testing

enable_testing()

# Vector2 Tests

add_executable(Vector2Tests
    tests/Vector2Tests.cpp
    src/Math/Vector2.cpp
)

target_include_directories(Vector2Tests
    PRIVATE include
)

add_test(NAME Vector2Tests COMMAND Vector2Tests)

# RigidBody Tests

add_executable(RigidBodyTests
    tests/RigidBodyTests.cpp
    src/Math/Vector2.cpp
    src/Physics/Material.cpp
    src/Physics/RigidBody.cpp
    src/Collision/CapsuleCollider.cpp
    src/Collision/ChainCollider.cpp
    src/Collision/CompoundCollider.cpp
    src/Collision/PolygonCollider.cpp
)

target_include_directories(RigidBodyTests
    PRIVATE include
)

add_test(NAME RigidBodyTests COMMAND RigidBodyTests)

# PhysicsWorld Tests

add_executable(PhysicsWorldTests
    tests/PhysicsWorldTests.cpp
    src/Math/Vector2.cpp
    src/Physics/Material.cpp
    src/Physics/RigidBody.cpp
    src/Physics/DistanceJoint.cpp
    src/Physics/GearJoint.cpp
    src/Physics/PrismaticJoint.cpp
    src/Physics/PulleyJoint.cpp
    src/Physics/RevoluteJoint.cpp
    src/Physics/WeldJoint.cpp
    src/Physics/WheelJoint.cpp
    src/Physics/PhysicsWorld.cpp
    src/Physics/PhysicsAssembler.cpp
    src/Physics/SceneSerializer.cpp
    src/Physics/SimulationRecorder.cpp
    src/Physics/SoftBody.cpp
    src/Physics/SPHFluid.cpp
    src/Renderer/VFXSystem.cpp
    src/Collision/BroadPhase.cpp
    src/Collision/DynamicAABBTree.cpp
    src/Collision/CollisionDetector.cpp
    src/Collision/CollisionResolver.cpp
    src/Collision/PlaneCollider.cpp
    src/Collision/CapsuleCollider.cpp
    src/Collision/ChainCollider.cpp
    src/Collision/CompoundCollider.cpp
    src/Collision/PolygonCollider.cpp
    src/Collision/ContactSolver.cpp
)

target_include_directories(PhysicsWorldTests
    PRIVATE include
)

add_test(NAME PhysicsWorldTests COMMAND PhysicsWorldTests)

# Collision Tests

add_executable(CollisionTests
    tests/CollisionTests.cpp
    src/Math/Vector2.cpp
    src/Physics/Material.cpp
    src/Physics/RigidBody.cpp
    src/Collision/BroadPhase.cpp
    src/Collision/DynamicAABBTree.cpp
    src/Collision/CollisionDetector.cpp
    src/Collision/CollisionResolver.cpp
    src/Collision/PlaneCollider.cpp
    src/Collision/CapsuleCollider.cpp
    src/Collision/ChainCollider.cpp
    src/Collision/CompoundCollider.cpp
    src/Collision/PolygonCollider.cpp
)

target_include_directories(CollisionTests PRIVATE include)

add_test(NAME CollisionTests COMMAND CollisionTests)

# Material Tests

add_executable(MaterialTests
    tests/MaterialTests.cpp
    src/Physics/Material.cpp
)

target_include_directories(MaterialTests
    PRIVATE include
)

add_test(NAME MaterialTests COMMAND MaterialTests)

# Rotational Physics Tests

add_executable(
    RotationalPhysicsTests
    tests/RotationalPhysicsTests.cpp
    src/Physics/RigidBody.cpp
    src/Physics/Material.cpp
    src/Math/Vector2.cpp
    src/Collision/PlaneCollider.cpp
    src/Collision/CapsuleCollider.cpp
    src/Collision/ChainCollider.cpp
    src/Collision/CompoundCollider.cpp
    src/Collision/PolygonCollider.cpp
    src/Collision/CollisionDetector.cpp
    src/Collision/CollisionResolver.cpp
)

target_include_directories(
    RotationalPhysicsTests
    PRIVATE include
)

add_test(
    NAME RotationalPhysicsTests
    COMMAND RotationalPhysicsTests
)

# Contact Solver Tests

add_executable(
    ContactSolverTests
    tests/ContactSolverTests.cpp
    src/Math/Vector2.cpp
    src/Physics/Material.cpp
    src/Physics/RigidBody.cpp
    src/Collision/PlaneCollider.cpp
    src/Collision/CapsuleCollider.cpp
    src/Collision/ChainCollider.cpp
    src/Collision/CompoundCollider.cpp
    src/Collision/PolygonCollider.cpp
    src/Collision/ContactSolver.cpp
)

target_include_directories(
    ContactSolverTests
    PRIVATE include
)

add_test(
    NAME ContactSolverTests
    COMMAND ContactSolverTests
)

# Physics Diagnostics Tests

add_executable(
    PhysicsDiagnosticsTests
    tests/PhysicsDiagnosticsTests.cpp
    src/Math/Vector2.cpp
    src/Physics/Material.cpp
    src/Physics/RigidBody.cpp
    src/Physics/DistanceJoint.cpp
    src/Physics/GearJoint.cpp
    src/Physics/PrismaticJoint.cpp
    src/Physics/PulleyJoint.cpp
    src/Physics/RevoluteJoint.cpp
    src/Physics/WeldJoint.cpp
    src/Physics/WheelJoint.cpp
    src/Physics/PhysicsWorld.cpp
    src/Physics/PhysicsAssembler.cpp
    src/Physics/SceneSerializer.cpp
    src/Physics/SimulationRecorder.cpp
    src/Physics/SoftBody.cpp
    src/Physics/SPHFluid.cpp
    src/Physics/PhysicsDiagnostics.cpp
    src/Collision/BroadPhase.cpp
    src/Collision/DynamicAABBTree.cpp
    src/Collision/PlaneCollider.cpp
    src/Collision/CapsuleCollider.cpp
    src/Collision/ChainCollider.cpp
    src/Collision/CompoundCollider.cpp
    src/Collision/PolygonCollider.cpp
    src/Collision/CollisionDetector.cpp
    src/Collision/ContactSolver.cpp
)

target_include_directories(
    PhysicsDiagnosticsTests
    PRIVATE include
)

add_test(
    NAME PhysicsDiagnosticsTests
    COMMAND PhysicsDiagnosticsTests
)

# Joint Tests

add_executable(
    JointTests
    tests/JointTests.cpp
    src/Math/Vector2.cpp
    src/Physics/Material.cpp
    src/Physics/RigidBody.cpp
    src/Physics/DistanceJoint.cpp
    src/Physics/GearJoint.cpp
    src/Physics/PrismaticJoint.cpp
    src/Physics/PulleyJoint.cpp
    src/Physics/RevoluteJoint.cpp
    src/Physics/WeldJoint.cpp
    src/Physics/WheelJoint.cpp
    src/Physics/PhysicsWorld.cpp
    src/Physics/PhysicsAssembler.cpp
    src/Physics/SceneSerializer.cpp
    src/Physics/SimulationRecorder.cpp
    src/Physics/SoftBody.cpp
    src/Physics/SPHFluid.cpp
    src/Renderer/VFXSystem.cpp
    src/Collision/BroadPhase.cpp
    src/Collision/DynamicAABBTree.cpp
    src/Collision/PlaneCollider.cpp
    src/Collision/CapsuleCollider.cpp
    src/Collision/ChainCollider.cpp
    src/Collision/CompoundCollider.cpp
    src/Collision/PolygonCollider.cpp
    src/Collision/CollisionDetector.cpp
    src/Collision/ContactSolver.cpp
)

target_include_directories(
    JointTests
    PRIVATE include
)

add_test(
    NAME JointTests
    COMMAND JointTests
)
