#include <algorithm>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <memory>
#include <sstream>
#include <string>
#include <unordered_map>
#include <unordered_set>
#include <vector>

#include "Collision/BroadPhase.h"
#include "Physics/PhysicsAssembler.h"
#include "Physics/PhysicsDiagnostics.h"
#include "Physics/PhysicsWorld.h"
#include "Physics/SceneSerializer.h"
#include "Physics/SimulationRecorder.h"
#include "Renderer/EditorUI.h"
#include "Renderer/FileDialog.h"
#include "Renderer/Renderer.h"
#include "Renderer/SoundEngine.h"
#include "Renderer/StudioSettings.h"
#include "Renderer/VFXSystem.h"

namespace
{
    enum class ScenePreset : int
    {
        EmptySandbox = 0,
        MixedSandbox = 1,
        HighSpeedCCD = 2,
        PyramidStacking = 3,
        JointsShowcase = 4,
        CompoundAndSoft = 5,
        FluidAndRocketLab = 6,
        OrbitalRocketLab = 7,
        FluidChemistryLab = 8,
        PortalsAndEMLab = 9,
        RoboticsArenaLab = 10,
        Count = 11
    };

    const char* getPresetName(ScenePreset preset)
    {
        switch (preset)
        {
        case ScenePreset::EmptySandbox:
            return "Blank Sandbox";
        case ScenePreset::MixedSandbox:
            return "Mixed Sandbox & Joints";
        case ScenePreset::HighSpeedCCD:
            return "High-Speed CCD Tunneling Lab";
        case ScenePreset::PyramidStacking:
            return "Pyramid Stacking & Sleeping";
        case ScenePreset::JointsShowcase:
            return "Joints, Motors & Springs";
        case ScenePreset::CompoundAndSoft:
            return "Compound Shapes & Soft Bodies";
        case ScenePreset::FluidAndRocketLab:
            return "Buoyancy, Wind & Thrusters";
        case ScenePreset::OrbitalRocketLab:
            return "Orbital Rockets & Aerodynamics";
        case ScenePreset::FluidChemistryLab:
            return "Fluid & Chemistry Lab (Water/Oil/Lava/Sand)";
        case ScenePreset::PortalsAndEMLab:
            return "Portals, Time Dilation & Electromagnetism";
        case ScenePreset::RoboticsArenaLab:
            return "Play-Mode Robotics & Ragdoll Arena";
        default:
            return "Unknown Preset";
        }
    }

    const char* getShapeName(ColliderType type)
    {
        switch (type)
        {
        case ColliderType::OBB:
            return "OBB";
        case ColliderType::Polygon:
            return "Pentagon";
        case ColliderType::Capsule:
            return "Capsule";
        case ColliderType::Compound:
            return "Compound L";
        case ColliderType::Circle:
        default:
            return "Circle";
        }
    }

    void printControls()
    {
        std::cout
            << "\nControls:\n"
            << "  F1-F5 / Tab : Switch scene preset\n"
            << "  Space       : Pause / Resume\n"
            << "  N           : Step one frame (when paused)\n"
            << "  R           : Reset current preset\n"
            << "  T           : Toggle Continuous Collision Detection (CCD)\n"
            << "  F           : Fire high-speed bullet projectile\n"
            << "  L           : Toggle live cursor Raycast Laser\n"
            << "  B           : Toggle Broad-Phase AABBs\n"
            << "  V           : Toggle Velocity vectors\n"
            << "  C           : Toggle Center-of-mass markers\n"
            << "  S           : Toggle Sleeping body highlight\n"
            << "  K           : Toggle Contact points & normals\n"
            << "  1/2/3/4/5   : Select spawn shape (Circle / OBB / Pentagon / Capsule / Compound L)\n"
            << "  Left Drag   : Grab & drag dynamic body (empty space spawns)\n"
            << "  Right Click : Spawn selected shape at cursor\n\n";
    }

    void printDiagnostics(
        const std::vector<RigidBody>& bodies,
        const PhysicsWorld::StepStats& stats
    )
    {
        std::cout << "\n========== SIMULATION DIAGNOSTICS ==========\n";
        std::cout << "Kinetic Energy: "
                  << PhysicsDiagnostics::getTotalKineticEnergy(bodies)
                  << " J\n";
        std::cout << "Maximum Linear Speed: "
                  << PhysicsDiagnostics::getMaximumLinearSpeed(bodies)
                  << " m/s\n";
        std::cout << "Maximum Angular Speed: "
                  << PhysicsDiagnostics::getMaximumAngularSpeed(bodies)
                  << " rad/s\n";
        std::cout << "Broad-Phase Candidate Pairs: "
                  << stats.broadPhasePairCount << "\n";
        std::cout << "Active Contacts: "
                  << stats.activeContactCount
                  << " (Warm-Started: " << stats.warmStartedContactCount << ")\n";
        std::cout << "CCD TOI Events: "
                  << stats.continuousCollisionCount << "\n";
        std::cout << "Active Sensor Overlaps: "
                  << stats.activeSensorOverlapCount << "\n";
        std::cout << "Sleeping Dynamic Bodies: "
                  << stats.sleepingBodyCount << "\n";
        std::cout << "Max Penetration: "
                  << stats.maxPenetration
                  << " m (Avg: " << stats.averagePenetration << " m)\n";
        std::cout << "============================================\n";
    }

    void buildMixedSandboxScene(
        PhysicsWorld& world,
        std::vector<RigidBody>& bodies,
        std::vector<DistanceJoint>& distanceJoints,
        std::vector<RevoluteJoint>& revoluteJoints,
        std::vector<WeldJoint>& weldJoints,
        std::vector<PrismaticJoint>& prismaticJoints
    )
    {

        // Static AABB platform (left) and static tilted OBB ramp (right).
        bodies.emplace_back(
            0.0f,
            Vector2(5.5f, 7.8f),
            AABBCollider(2.4f, 0.35f),
            0.3f
        );
        bodies.emplace_back(
            0.0f,
            Vector2(14.5f, 8.6f),
            OBBCollider(2.8f, 0.3f),
            -0.25f,
            0.3f
        );
        bodies.back().getMaterial().setStaticFriction(0.7f);
        bodies.back().getMaterial().setDynamicFriction(0.5f);

        // Vertical stack of 3 dynamic OBB crates on the left platform.
        const OBBCollider crateShape(0.6f, 0.5f);
        for (int i = 0; i < 3; ++i)
        {
            bodies.emplace_back(
                1.5f,
                Vector2(5.0f, 6.9f - static_cast<float>(i) * 1.1f),
                crateShape,
                0.0f,
                0.1f
            );
            bodies.back().getMaterial().setStaticFriction(0.8f);
            bodies.back().getMaterial().setDynamicFriction(0.6f);
            bodies.back().setLinearDamping(0.05f);
            bodies.back().setAngularDamping(0.25f);
        }

        // Sliding OBB crate on the floor.
        bodies.emplace_back(
            2.0f,
            Vector2(11.0f, 11.4f),
            OBBCollider(0.75f, 0.6f),
            0.0f,
            0.2f
        );
        bodies.back().setVelocity(Vector2(-3.0f, 0.0f));
        bodies.back().getMaterial().setStaticFriction(0.5f);
        bodies.back().getMaterial().setDynamicFriction(0.3f);
        bodies.back().setLinearDamping(0.05f);
        bodies.back().setAngularDamping(0.25f);

        // Dynamic rotating OBB boxes dropping onto the ramp, floor, and stack.
        const OBBCollider obbBox(0.65f, 0.35f);
        const float obbStartX[] = { 15.2f, 13.6f, 7.2f };
        const float obbStartY[] = { 4.0f, 5.2f, 2.2f };
        const float obbAngles[] = { 0.35f, -0.45f, 0.55f };

        for (int i = 0; i < 3; ++i)
        {
            bodies.emplace_back(
                1.2f,
                Vector2(obbStartX[i], obbStartY[i]),
                obbBox,
                obbAngles[i],
                0.2f
            );
            bodies.back().getMaterial().setStaticFriction(0.7f);
            bodies.back().getMaterial().setDynamicFriction(0.5f);
            bodies.back().setLinearDamping(0.05f);
            bodies.back().setAngularDamping(0.3f);
        }

        // Circles dropping onto platform corners, ramp, crates, and floor.
        const Vector2 circlePositions[] = {
            Vector2(7.6f, 3.8f),
            Vector2(5.7f, 2.0f),
            Vector2(12.2f, 3.0f),
            Vector2(14.8f, 2.5f),
            Vector2(16.4f, 4.8f),
            Vector2(9.2f, 1.5f)
        };

        for (int i = 0; i < 6; ++i)
        {
            bodies.emplace_back(1.0f, circlePositions[i], 0.5f, 0.4f);
            bodies.back().getMaterial().setStaticFriction(0.7f);
            bodies.back().getMaterial().setDynamicFriction(0.5f);
            bodies.back().getMaterial().setRollingResistance(0.02f);
            bodies.back().setLinearDamping(0.05f);
            bodies.back().setAngularDamping(0.2f);
        }

        bodies[9].setVelocity(Vector2(-1.2f, 0.0f));
        bodies[11].setVelocity(Vector2(1.0f, 0.0f));

        // Static convex triangle wedge + dynamic pentagon and hexagon.
        const PolygonCollider wedge({
            Vector2(-1.4f, 0.6f),
            Vector2(1.4f, 0.6f),
            Vector2(-0.4f, -0.5f)
        });
        bodies.emplace_back(0.0f, Vector2(9.2f, 11.633f), wedge, 0.0f, 0.3f);
        bodies.back().getMaterial().setStaticFriction(0.7f);
        bodies.back().getMaterial().setDynamicFriction(0.5f);

        const PolygonCollider pentagon = PolygonCollider::makeRegular(5, 0.55f);
        bodies.emplace_back(1.4f, Vector2(9.8f, 3.5f), pentagon, 0.25f, 0.25f);
        bodies.back().getMaterial().setStaticFriction(0.7f);
        bodies.back().getMaterial().setDynamicFriction(0.5f);
        bodies.back().setLinearDamping(0.05f);
        bodies.back().setAngularDamping(0.25f);

        const PolygonCollider hexagon = PolygonCollider::makeRegular(6, 0.5f);
        bodies.emplace_back(1.3f, Vector2(3.1f, 3.0f), hexagon, 0.1f, 0.25f);
        bodies.back().getMaterial().setStaticFriction(0.7f);
        bodies.back().getMaterial().setDynamicFriction(0.5f);
        bodies.back().setLinearDamping(0.05f);
        bodies.back().setAngularDamping(0.25f);

        // Dynamic capsules dropping onto the ramp and floor.
        const CapsuleCollider capsuleShape(0.32f, 0.55f);
        bodies.emplace_back(1.2f, Vector2(14.0f, 2.2f), capsuleShape, 0.6f, 0.25f);
        bodies.back().getMaterial().setStaticFriction(0.6f);
        bodies.back().getMaterial().setDynamicFriction(0.4f);
        bodies.back().setLinearDamping(0.05f);
        bodies.back().setAngularDamping(0.2f);

        bodies.emplace_back(1.2f, Vector2(4.2f, 1.8f), capsuleShape, 1.5708f, 0.2f);
        bodies.back().getMaterial().setStaticFriction(0.7f);
        bodies.back().getMaterial().setDynamicFriction(0.5f);
        bodies.back().setLinearDamping(0.05f);
        bodies.back().setAngularDamping(0.2f);

        // Coil spring DistanceJoint suspending a dynamic OBB weight from a ceiling pin.
        const std::size_t springAnchorIndex = bodies.size();
        bodies.emplace_back(0.0f, Vector2(11.0f, 1.0f), 0.16f, 0.2f);
        const std::size_t springBobIndex = bodies.size();
        bodies.emplace_back(
            1.2f,
            Vector2(11.6f, 2.3f),
            OBBCollider(0.45f, 0.3f),
            -0.2f,
            0.2f
        );
        bodies.back().setLinearDamping(0.15f);
        bodies.back().setAngularDamping(0.25f);

        // Chaotic double pendulum connected by two RevoluteJoints.
        const std::size_t hingeAnchorIndex = bodies.size();
        bodies.emplace_back(0.0f, Vector2(16.8f, 1.2f), 0.14f, 0.2f);
        const std::size_t upperArmIndex = bodies.size();
        bodies.emplace_back(
            1.2f,
            Vector2(16.8f, 1.75f),
            OBBCollider(0.13f, 0.55f),
            0.0f,
            0.2f
        );
        bodies.back().setLinearDamping(0.35f);
        bodies.back().setAngularDamping(0.35f);
        const std::size_t lowerArmIndex = bodies.size();
        bodies.emplace_back(
            1.0f,
            Vector2(16.8f, 2.75f),
            OBBCollider(0.11f, 0.45f),
            0.0f,
            0.2f
        );
        bodies.back().setVelocity(Vector2(-3.2f, 0.0f));
        bodies.back().setLinearDamping(0.35f);
        bodies.back().setAngularDamping(0.35f);

        // Non-resolving sensor trigger zone near the floor path.
        bodies.emplace_back(0.0f, Vector2(12.2f, 11.2f), AABBCollider(0.55f, 0.75f), 0.0f);
        bodies.back().setSensor(true);

        for (RigidBody& body : bodies)
        {
            world.addBody(&body);
        }

        distanceJoints.emplace_back(
            &bodies[springAnchorIndex],
            &bodies[springBobIndex],
            Vector2(11.0f, 1.0f),
            Vector2(11.6f, 2.3f),
            2.2f,
            0.25f,
            true
        );
        distanceJoints.back().setRestLength(1.0f);
        world.addDistanceJoint(&distanceJoints.back());

        revoluteJoints.emplace_back(
            &bodies[hingeAnchorIndex],
            &bodies[upperArmIndex],
            Vector2(16.8f, 1.2f),
            false
        );
        world.addRevoluteJoint(&revoluteJoints.back());

        revoluteJoints.emplace_back(
            &bodies[upperArmIndex],
            &bodies[lowerArmIndex],
            Vector2(16.8f, 2.3f),
            false
        );
        world.addRevoluteJoint(&revoluteJoints.back());

        // Tilted PrismaticJoint rail with travel limits in the upper-left corner.
        const std::size_t railAnchorIndex = bodies.size();
        bodies.emplace_back(0.0f, Vector2(1.6f, 0.9f), 0.14f, 0.2f);
        const std::size_t sliderBoxIndex = bodies.size();
        bodies.emplace_back(
            1.2f,
            Vector2(1.6f, 0.9f),
            OBBCollider(0.35f, 0.22f),
            0.34f,
            0.2f
        );
        bodies.back().setLinearDamping(0.35f);
        world.addBody(&bodies[railAnchorIndex]);
        world.addBody(&bodies[sliderBoxIndex]);

        prismaticJoints.emplace_back(
            &bodies[railAnchorIndex],
            &bodies[sliderBoxIndex],
            Vector2(1.6f, 0.9f),
            Vector2(0.94f, 0.34f),
            false
        );
        prismaticJoints.back().setLimits(0.0f, 1.5f);
        prismaticJoints.back().enableLimit(true);
        world.addPrismaticJoint(&prismaticJoints.back());
    }

    void buildHighSpeedCCDScene(
        PhysicsWorld& world,
        std::vector<RigidBody>& bodies
    )
    {
        // Thin static vertical shield walls to expose tunneling when CCD is OFF.
        bodies.emplace_back(0.0f, Vector2(9.0f, 9.2f), AABBCollider(0.08f, 2.8f), 0.7f);
        bodies.emplace_back(0.0f, Vector2(15.2f, 8.8f), OBBCollider(0.08f, 3.2f), 0.15f, 0.7f);
        bodies.emplace_back(0.0f, Vector2(12.2f, 5.2f), OBBCollider(2.2f, 0.08f), -0.1f, 0.5f);

        // Target stack standing between the two thin walls.
        const OBBCollider targetBox(0.45f, 0.45f);
        for (int row = 0; row < 3; ++row)
        {
            bodies.emplace_back(
                1.2f,
                Vector2(12.2f, 11.55f - static_cast<float>(row) * 0.92f),
                targetBox,
                0.0f,
                0.2f
            );
            bodies.back().getMaterial().setStaticFriction(0.6f);
            bodies.back().getMaterial().setDynamicFriction(0.4f);
            bodies.back().setLinearDamping(0.05f);
            bodies.back().setAngularDamping(0.2f);
        }

        // Fast horizontal projectile aimed at the first thin wall (95 m/s -> 1.58 m/step).
        bodies.emplace_back(0.8f, Vector2(2.2f, 8.2f), 0.18f, 0.8f);
        bodies.back().setBullet(true);
        bodies.back().setVelocity(Vector2(95.0f, -2.5f));
        bodies.back().getMaterial().setDynamicFriction(0.15f);
        bodies.back().getMaterial().setStaticFriction(0.2f);

        // Second angled fast OBB projectile fired above toward the tilted shelf.
        bodies.emplace_back(
            1.0f,
            Vector2(2.4f, 3.8f),
            OBBCollider(0.22f, 0.16f),
            0.35f,
            0.75f
        );
        bodies.back().setBullet(true);
        bodies.back().setVelocity(Vector2(80.0f, 5.0f));
        bodies.back().setAngularVelocity(8.0f);

        for (RigidBody& body : bodies)
        {
            world.addBody(&body);
        }
    }

    void buildPyramidScene(
        PhysicsWorld& world,
        std::vector<RigidBody>& bodies
    )
    {
        const OBBCollider block(0.55f, 0.4f);
        const int rows = 5;
        const float spacingX = 1.18f;
        const float stepY = 0.81f;
        const float centerX = 10.5f;
        const float baseY = 11.59f;

        for (int row = 0; row < rows; ++row)
        {
            const int cols = rows - row;
            const float startX = centerX - 0.5f * static_cast<float>(cols - 1) * spacingX;
            for (int col = 0; col < cols; ++col)
            {
                bodies.emplace_back(
                    1.4f,
                    Vector2(startX + static_cast<float>(col) * spacingX, baseY - static_cast<float>(row) * stepY),
                    block,
                    0.0f,
                    0.05f
                );
                bodies.back().getMaterial().setStaticFriction(0.75f);
                bodies.back().getMaterial().setDynamicFriction(0.55f);
                bodies.back().setLinearDamping(0.05f);
                bodies.back().setAngularDamping(0.25f);
            }
        }

        // Static launch ramp on the left with a heavy rolling sphere.
        bodies.emplace_back(0.0f, Vector2(3.6f, 6.2f), OBBCollider(2.4f, 0.25f), 0.35f, 0.2f);
        bodies.back().getMaterial().setStaticFriction(0.6f);
        bodies.back().getMaterial().setDynamicFriction(0.4f);

        bodies.emplace_back(5.5f, Vector2(2.2f, 4.4f), 0.6f, 0.35f);
        bodies.back().getMaterial().setStaticFriction(0.6f);
        bodies.back().getMaterial().setDynamicFriction(0.4f);
        bodies.back().getMaterial().setRollingResistance(0.01f);

        for (RigidBody& body : bodies)
        {
            world.addBody(&body);
        }
    }

    void buildJointsShowcaseScene(
        PhysicsWorld& world,
        std::vector<RigidBody>& bodies,
        std::vector<DistanceJoint>& distanceJoints,
        std::vector<RevoluteJoint>& revoluteJoints,
        std::vector<WeldJoint>& weldJoints,
        std::vector<PrismaticJoint>& prismaticJoints,
        std::vector<PulleyJoint>& pulleyJoints,
        std::vector<GearJoint>& gearJoints,
        std::vector<WheelJoint>& wheelJoints
    )
    {
        // 1. Overhead PulleyJoint Atwood mechanism on the left.
        const std::size_t pulleyLeftIdx = bodies.size();
        bodies.emplace_back(1.8f, Vector2(2.6f, 6.4f), OBBCollider(0.35f, 0.35f), 0.0f, 0.1f);
        const std::size_t pulleyRightIdx = bodies.size();
        bodies.emplace_back(1.4f, Vector2(4.2f, 5.2f), OBBCollider(0.35f, 0.35f), 0.0f, 0.1f);

        // 2. Coupled RevoluteJoint pair linked by a GearJoint (meshing 2:1 speed ratio).
        const std::size_t gearPinAIdx = bodies.size();
        bodies.emplace_back(0.0f, Vector2(7.0f, 3.8f), 0.14f, 0.2f);
        const std::size_t gearBodyAIdx = bodies.size();
        bodies.emplace_back(1.5f, Vector2(7.0f, 3.8f), OBBCollider(0.65f, 0.22f), 0.0f, 0.2f);

        const std::size_t gearPinBIdx = bodies.size();
        bodies.emplace_back(0.0f, Vector2(9.2f, 3.8f), 0.14f, 0.2f);
        const std::size_t gearBodyBIdx = bodies.size();
        bodies.emplace_back(2.0f, Vector2(9.2f, 3.8f), OBBCollider(0.95f, 0.24f), 0.0f, 0.2f);

        // 3. Flexible welded bridge beam spanning between two static anchors.
        const std::size_t leftAnchorIdx = bodies.size();
        bodies.emplace_back(0.0f, Vector2(11.4f, 7.8f), AABBCollider(0.35f, 0.35f), 0.2f);
        const std::size_t plankAIdx = bodies.size();
        bodies.emplace_back(1.2f, Vector2(12.6f, 7.8f), OBBCollider(0.75f, 0.14f), 0.0f, 0.2f);
        const std::size_t plankBIdx = bodies.size();
        bodies.emplace_back(1.2f, Vector2(14.2f, 7.8f), OBBCollider(0.75f, 0.14f), 0.0f, 0.2f);
        const std::size_t rightAnchorIdx = bodies.size();
        bodies.emplace_back(0.0f, Vector2(15.4f, 7.8f), AABBCollider(0.35f, 0.35f), 0.2f);

        // 4. Prismatic slider rail + damped DistanceJoint spring pendulum.
        const std::size_t pistonPinIdx = bodies.size();
        bodies.emplace_back(0.0f, Vector2(13.0f, 2.4f), 0.14f, 0.2f);
        const std::size_t pistonBoxIdx = bodies.size();
        bodies.emplace_back(1.4f, Vector2(13.2f, 2.4f), OBBCollider(0.45f, 0.26f), 0.0f, 0.2f);

        const std::size_t springPinIdx = bodies.size();
        bodies.emplace_back(0.0f, Vector2(17.2f, 2.2f), 0.15f, 0.2f);
        const std::size_t springBobIdx = bodies.size();
        bodies.emplace_back(1.5f, Vector2(17.5f, 3.8f), OBBCollider(0.5f, 0.32f), 0.25f, 0.3f);

        // 5. Two-wheel suspension rover (WheelJoints) + floor bump obstacle.
        const std::size_t chassisIdx = bodies.size();
        bodies.emplace_back(2.8f, Vector2(7.0f, 10.6f), OBBCollider(1.1f, 0.28f), 0.0f, 0.1f);
        const std::size_t rearWheelIdx = bodies.size();
        bodies.emplace_back(0.8f, Vector2(6.1f, 11.35f), 0.42f, 0.2f);
        const std::size_t frontWheelIdx = bodies.size();
        bodies.emplace_back(0.8f, Vector2(7.9f, 11.35f), 0.42f, 0.2f);

        // Gentle bump ramp on the floor for the rover suspension to traverse.
        const PolygonCollider speedBump({
            Vector2(-1.4f, 0.35f),
            Vector2(1.4f, 0.35f),
            Vector2(0.0f, -0.25f)
        });
        bodies.emplace_back(0.0f, Vector2(12.8f, 11.83f), speedBump, 0.0f, 0.2f);

        for (RigidBody& body : bodies)
        {
            body.getMaterial().setStaticFriction(0.85f);
            body.getMaterial().setDynamicFriction(0.65f);
            world.addBody(&body);
        }

        pulleyJoints.emplace_back(
            &bodies[pulleyLeftIdx],
            &bodies[pulleyRightIdx],
            Vector2(2.6f, 2.6f),
            Vector2(4.2f, 2.6f),
            Vector2(2.6f, 6.05f),
            Vector2(4.2f, 4.85f),
            1.0f,
            true
        );
        world.addPulleyJoint(&pulleyJoints.back());

        revoluteJoints.emplace_back(&bodies[gearPinAIdx], &bodies[gearBodyAIdx], Vector2(7.0f, 3.8f), false);
        revoluteJoints.back().enableMotor(true);
        revoluteJoints.back().setMotorSpeed(2.6f);
        revoluteJoints.back().setMaxMotorTorque(30.0f);
        RevoluteJoint* revGearA = &revoluteJoints.back();
        world.addRevoluteJoint(revGearA);

        revoluteJoints.emplace_back(&bodies[gearPinBIdx], &bodies[gearBodyBIdx], Vector2(9.2f, 3.8f), false);
        RevoluteJoint* revGearB = &revoluteJoints.back();
        world.addRevoluteJoint(revGearB);

        gearJoints.emplace_back(revGearA, revGearB, 2.0f, false);
        world.addGearJoint(&gearJoints.back());

        weldJoints.emplace_back(&bodies[leftAnchorIdx], &bodies[plankAIdx], Vector2(11.8f, 7.8f), 5.0f, 0.45f, false);
        world.addWeldJoint(&weldJoints.back());
        weldJoints.emplace_back(&bodies[plankAIdx], &bodies[plankBIdx], Vector2(13.4f, 7.8f), 5.0f, 0.45f, false);
        world.addWeldJoint(&weldJoints.back());
        weldJoints.emplace_back(&bodies[plankBIdx], &bodies[rightAnchorIdx], Vector2(15.0f, 7.8f), 5.0f, 0.45f, false);
        world.addWeldJoint(&weldJoints.back());

        prismaticJoints.emplace_back(
            &bodies[pistonPinIdx],
            &bodies[pistonBoxIdx],
            Vector2(13.0f, 2.4f),
            Vector2(1.0f, 0.0f),
            false
        );
        prismaticJoints.back().setLimits(-1.2f, 1.4f);
        prismaticJoints.back().enableLimit(true);
        prismaticJoints.back().enableMotor(true);
        prismaticJoints.back().setMotorSpeed(1.5f);
        prismaticJoints.back().setMaxMotorForce(20.0f);
        world.addPrismaticJoint(&prismaticJoints.back());

        distanceJoints.emplace_back(
            &bodies[springPinIdx],
            &bodies[springBobIdx],
            Vector2(17.2f, 2.2f),
            Vector2(17.5f, 3.8f),
            2.4f,
            0.25f,
            true
        );
        distanceJoints.back().setRestLength(1.2f);
        world.addDistanceJoint(&distanceJoints.back());

        wheelJoints.emplace_back(
            &bodies[chassisIdx],
            &bodies[rearWheelIdx],
            Vector2(6.1f, 11.35f),
            Vector2(0.0f, 1.0f),
            4.5f,
            0.7f,
            false
        );
        wheelJoints.back().setLimits(-0.35f, 0.35f);
        wheelJoints.back().enableLimit(true);
        wheelJoints.back().enableMotor(true);
        wheelJoints.back().setMotorSpeed(6.0f);
        wheelJoints.back().setMaxMotorTorque(22.0f);
        world.addWheelJoint(&wheelJoints.back());

        wheelJoints.emplace_back(
            &bodies[chassisIdx],
            &bodies[frontWheelIdx],
            Vector2(7.9f, 11.35f),
            Vector2(0.0f, 1.0f),
            4.5f,
            0.7f,
            false
        );
        wheelJoints.back().setLimits(-0.35f, 0.35f);
        wheelJoints.back().enableLimit(true);
        wheelJoints.back().enableMotor(true);
        wheelJoints.back().setMotorSpeed(6.0f);
        wheelJoints.back().setMaxMotorTorque(22.0f);
        world.addWheelJoint(&wheelJoints.back());
    }

    void buildCompoundAndSoftScene(
        PhysicsWorld& world,
        std::vector<RigidBody>& bodies,
        std::vector<SoftBody>& softBodies
    )
    {
        // Static tilted landing platform on the left.
        bodies.emplace_back(0.0f, Vector2(4.6f, 8.8f), OBBCollider(2.2f, 0.28f), -0.18f, 0.2f);
        bodies.back().getMaterial().setStaticFriction(0.75f);
        bodies.back().getMaterial().setDynamicFriction(0.55f);

        // Compound L-shaped tetromino dropping onto the tilted platform.
        const CompoundCollider lTetromino({
            CompoundCollider::makeBox(0.9f, 0.25f, Vector2(0.0f, 0.0f)),
            CompoundCollider::makeBox(0.25f, 0.7f, Vector2(-0.65f, -0.8f))
        });
        bodies.emplace_back(2.6f, Vector2(4.5f, 4.0f), lTetromino, 0.25f, 0.2f);
        bodies.back().getMaterial().setStaticFriction(0.7f);
        bodies.back().getMaterial().setDynamicFriction(0.5f);

        // Compound weighted dumbbell resting stably on two circular ends.
        const float halfPi = 1.57079632679f;
        const CompoundCollider dumbbell({
            CompoundCollider::makeCircle(0.38f, Vector2(-0.9f, 0.0f), 1.8f),
            CompoundCollider::makeCapsule(0.14f, 0.78f, Vector2(0.0f, 0.0f), halfPi, 1.0f),
            CompoundCollider::makeCircle(0.38f, Vector2(0.9f, 0.0f), 1.0f)
        });
        bodies.emplace_back(2.4f, Vector2(5.2f, 10.6f), dumbbell, 0.0f, 0.25f);
        bodies.back().getMaterial().setStaticFriction(0.75f);
        bodies.back().getMaterial().setDynamicFriction(0.55f);

        // Rigid objects dropping onto the PBD cloth trampoline & squishy ring.
        bodies.emplace_back(1.4f, Vector2(10.8f, 3.0f), 0.5f, 0.35f);
        bodies.emplace_back(1.6f, Vector2(12.2f, 2.2f), OBBCollider(0.45f, 0.35f), 0.3f, 0.25f);

        for (RigidBody& body : bodies)
        {
            body.setLinearDamping(0.05f);
            body.setAngularDamping(0.2f);
            world.addBody(&body);
        }

        // Hanging Verlet rope anchored at upper-left.
        softBodies.push_back(SoftBody::makeRope(
            Vector2(2.2f, 2.0f),
            Vector2(5.2f, 2.5f),
            12,
            1.2f,
            true,
            false,
            0.05f,
            0.96f
        ));

        // Pinned cloth trampoline across the center.
        softBodies.push_back(SoftBody::makeClothGrid(
            Vector2(8.2f, 7.6f),
            4,
            9,
            0.65f,
            0.45f,
            1.8f,
            true,
            0.055f,
            0.94f
        ));
        softBodies.back().setRestitution(0.35f);

        // Inflatable squishy soft ring blob on the right.
        softBodies.push_back(SoftBody::makeSquishyRing(
            Vector2(16.2f, 5.2f),
            0.95f,
            16,
            2.0f,
            1.06f,
            0.9f,
            0.85f,
            0.06f
        ));
        softBodies.back().setRestitution(0.35f);

        for (SoftBody& sb : softBodies)
        {
            world.addSoftBody(&sb);
        }
    }

    void buildFluidAndRocketScene(
        PhysicsWorld& world,
        std::vector<RigidBody>& bodies,
        std::vector<PhysicsWorld::FluidVolume>& fluidVolumes,
        std::vector<PhysicsWorld::BodyThruster>& thrusters
    )
    {
        // Deep calm water tank at the bottom of the arena (y in [7.6, 12.0]).
        fluidVolumes.push_back(PhysicsWorld::FluidVolume{
            WorldAABB{ Vector2(1.0f, 7.6f), Vector2(19.0f, 12.0f) },
            2.4f,
            2.8f,
            2.2f,
            Vector2(0.0f, 0.0f),
            true
        });
        world.addFluidVolume(&fluidVolumes.back());

        // Upper horizontal wind tunnel carrying airborne objects rightward.
        fluidVolumes.push_back(PhysicsWorld::FluidVolume{
            WorldAABB{ Vector2(1.5f, 1.4f), Vector2(12.0f, 4.4f) },
            0.0f,
            2.6f,
            0.8f,
            Vector2(7.5f, 0.0f),
            false
        });
        world.addFluidVolume(&fluidVolumes.back());

        // Tilted floating wooden plank (low mass relative to displaced area -> center-of-buoyancy
        // torque automatically levels the raft horizontally!).
        bodies.emplace_back(0.95f, Vector2(5.4f, 6.8f), OBBCollider(1.75f, 0.22f), 0.38f, 0.1f);
        bodies.back().getMaterial().setStaticFriction(0.6f);
        bodies.back().getMaterial().setDynamicFriction(0.4f);
        world.addBody(&bodies.back());

        // Light floating buoy vs heavy sinking iron anchor block.
        bodies.emplace_back(0.75f, Vector2(9.2f, 5.8f), 0.55f, 0.25f);
        world.addBody(&bodies.back());

        bodies.emplace_back(7.2f, Vector2(11.6f, 6.0f), OBBCollider(0.45f, 0.45f), 0.12f, 0.1f);
        world.addBody(&bodies.back());

        // Wind-carried lightweight pentagons dropping through the upper wind stream.
        const PolygonCollider pent = PolygonCollider::makeRegular(5, 0.48f);
        bodies.emplace_back(0.8f, Vector2(2.6f, 2.2f), pent, 0.2f, 0.25f);
        world.addBody(&bodies.back());
        bodies.emplace_back(0.7f, Vector2(4.4f, 2.7f), 0.42f, 0.3f);
        world.addBody(&bodies.back());

        // Vertical gimbal-thruster capsule rocket (1.6 kg, weight ~ 15.7 N, thrust = 21 N up).
        bodies.emplace_back(1.6f, Vector2(15.5f, 10.6f), CapsuleCollider(0.28f, 0.55f), -1.5707963f, 0.2f);
        bodies.back().setAngularDamping(0.4f);
        world.addBody(&bodies.back());

        thrusters.push_back(PhysicsWorld::BodyThruster{
            &bodies.back(),
            Vector2(-0.55f, 0.0f),
            Vector2(1.0f, 0.0f),
            20.5f,
            true
        });
        world.addThruster(&thrusters.back());
    }

    RigidBody* spawnTwoStageRocketAt(
        PhysicsWorld& world,
        std::vector<RigidBody>& bodies,
        std::vector<WeldJoint>& weldJoints,
        std::vector<PhysicsWorld::BodyThruster>& thrusters,
        std::vector<PhysicsWorld::StageDecoupler>& stageDecouplers,
        const Vector2& origin,
        float angleRad,
        const Vector2& initialVelocity,
        bool autoIgniteStage1
    )
    {
        if (bodies.size() + 2 > bodies.capacity() ||
            weldJoints.size() >= weldJoints.capacity() ||
            thrusters.size() + 4 > thrusters.capacity() ||
            stageDecouplers.size() >= stageDecouplers.capacity())
        {
            return nullptr;
        }

        const Vector2 fwd(std::cos(angleRad), std::sin(angleRad));

        // Stage 1 Booster
        bodies.emplace_back(1.4f, origin, OBBCollider(0.46f, 0.22f), angleRad, 0.2f);
        RigidBody* booster = &bodies.back();
        booster->setAngularDamping(0.35f);
        booster->setLinearDamping(0.01f);
        booster->setAerodynamicsEnabled(true);
        booster->setAeroLiftCoefficient(0.8f);
        booster->setAeroDragCoefficient(0.25f);
        booster->setVelocity(initialVelocity);
        world.addBody(booster);

        PhysicsWorld::BodyThruster s1;
        s1.body = booster;
        s1.localPoint = Vector2(-0.46f, 0.0f);
        s1.localDirection = Vector2(1.0f, 0.0f);
        s1.thrustForce = 68.0f;
        s1.enabled = autoIgniteStage1;
        s1.stage = 1;
        s1.fuelCapacity = 3.2f;
        s1.fuelRemaining = 3.2f;
        s1.burnRate = 1.0f;
        thrusters.push_back(s1);
        world.addThruster(&thrusters.back());

        // Stage 2 Orbital Payload Capsule
        const Vector2 stage2Pos = origin + fwd * 1.02f;
        bodies.emplace_back(0.75f, stage2Pos, CapsuleCollider(0.20f, 0.30f), angleRad, 0.2f);
        RigidBody* upper = &bodies.back();
        upper->setAngularDamping(0.35f);
        upper->setLinearDamping(0.01f);
        upper->setAerodynamicsEnabled(true);
        upper->setAeroLiftCoefficient(1.1f);
        upper->setAeroDragCoefficient(0.20f);
        upper->setVelocity(initialVelocity);
        world.addBody(upper);

        PhysicsWorld::BodyThruster s2;
        s2.body = upper;
        s2.localPoint = Vector2(-0.30f, 0.0f);
        s2.localDirection = Vector2(1.0f, 0.0f);
        s2.thrustForce = 32.0f;
        s2.enabled = false;
        s2.stage = 2;
        s2.fuelCapacity = 6.0f;
        s2.fuelRemaining = 6.0f;
        s2.burnRate = 1.0f;
        s2.burnDelay = 0.25f;
        thrusters.push_back(s2);
        world.addThruster(&thrusters.back());

        // Nose RCS Attitude Jets (CCW / CW pairs driven by A/D)
        PhysicsWorld::BodyThruster rcsCCW;
        rcsCCW.body = upper;
        rcsCCW.localPoint = Vector2(0.34f, -0.14f);
        rcsCCW.localDirection = Vector2(0.0f, -1.0f);
        rcsCCW.thrustForce = 4.5f;
        rcsCCW.enabled = false;
        rcsCCW.isRCS = true;
        thrusters.push_back(rcsCCW);
        world.addThruster(&thrusters.back());

        PhysicsWorld::BodyThruster rcsCW;
        rcsCW.body = upper;
        rcsCW.localPoint = Vector2(0.34f, 0.14f);
        rcsCW.localDirection = Vector2(0.0f, 1.0f);
        rcsCW.thrustForce = 4.5f;
        rcsCW.enabled = false;
        rcsCW.isRCS = true;
        thrusters.push_back(rcsCW);
        world.addThruster(&thrusters.back());

        const Vector2 jointAnchor = origin + fwd * 0.48f;
        weldJoints.emplace_back(booster, upper, jointAnchor, 0.0f, 0.0f, false);
        WeldJoint* decoupleWeld = &weldJoints.back();
        world.addWeldJoint(decoupleWeld);

        PhysicsWorld::StageDecoupler dec;
        dec.weldJoint = decoupleWeld;
        dec.stage = 2;
        dec.separationImpulse = 3.2f;
        dec.triggered = false;
        stageDecouplers.push_back(dec);
        world.addStageDecoupler(&stageDecouplers.back());

        return upper;
    }

    void buildOrbitalRocketScene(
        PhysicsWorld& world,
        std::vector<RigidBody>& bodies,
        std::vector<WeldJoint>& weldJoints,
        std::vector<PhysicsWorld::BodyThruster>& thrusters,
        std::vector<PhysicsWorld::GravityWell>& gravityWells,
        std::vector<PhysicsWorld::StageDecoupler>& stageDecouplers
    )
    {
        // Central planet with radial gravity (GM = 280) and atmospheric shell
        const Vector2 planetPos(10.0f, 6.5f);
        bodies.emplace_back(0.0f, planetPos, 2.2f, 0.25f);
        RigidBody* planet = &bodies.back();
        world.addBody(planet);

        PhysicsWorld::GravityWell well;
        well.body = planet;
        well.center = planetPos;
        well.strengthMu = 280.0f;
        well.minRadius = 2.2f;
        well.maxRadius = 75.0f;
        well.atmosphereRadius = 3.55f;
        well.atmosphereDensity = 1.1f;
        well.enabled = true;
        gravityWells.push_back(well);
        world.addGravityWell(&gravityWells.back());

        // Circularly orbiting probe at r = 5.0m (v_circ = sqrt(280 / 5) ~ 7.483 m/s)
        bodies.emplace_back(0.9f, Vector2(10.0f, 1.5f), 0.26f, 0.3f);
        bodies.back().setVelocity(Vector2(7.48f, 0.0f));
        bodies.back().setLinearDamping(0.0f);
        bodies.back().setAerodynamicsEnabled(true);
        world.addBody(&bodies.back());

        // Elliptical high-altitude glider / airfoil skimming upper atmosphere
        bodies.emplace_back(0.65f, Vector2(10.0f, 12.6f), OBBCollider(0.45f, 0.11f), 0.10f, 0.2f);
        bodies.back().setVelocity(Vector2(-6.1f, 0.0f));
        bodies.back().setLinearDamping(0.0f);
        bodies.back().setAerodynamicsEnabled(true);
        bodies.back().setAeroLiftCoefficient(1.8f);
        bodies.back().setAeroDragCoefficient(0.22f);
        world.addBody(&bodies.back());

        // Two-stage orbital rocket pitching off from planetary surface gravity turn
        spawnTwoStageRocketAt(
            world,
            bodies,
            weldJoints,
            thrusters,
            stageDecouplers,
            Vector2(10.0f, 3.65f),
            -1.22f,
            Vector2(2.2f, 0.0f),
            true
        );
    }

    void setupDemoScene(
        ScenePreset preset,
        PhysicsWorld& world,
        std::vector<RigidBody>& bodies,
        std::vector<DistanceJoint>& distanceJoints,
        std::vector<RevoluteJoint>& revoluteJoints,
        std::vector<WeldJoint>& weldJoints,
        std::vector<PrismaticJoint>& prismaticJoints,
        std::vector<PulleyJoint>& pulleyJoints,
        std::vector<GearJoint>& gearJoints,
        std::vector<WheelJoint>& wheelJoints,
        std::vector<SoftBody>& softBodies,
        std::vector<PhysicsWorld::FluidVolume>& fluidVolumes,
        std::vector<PhysicsWorld::BodyThruster>& thrusters,
        std::vector<PhysicsWorld::KinematicDriver>& kinematicDrivers,
        std::vector<PhysicsWorld::GravityWell>& gravityWells,
        std::vector<PhysicsWorld::StageDecoupler>& stageDecouplers,
        PlaneCollider& floor,
        PlaneCollider& leftWall,
        PlaneCollider& rightWall,
        bool ccdEnabled,
        const Vector2& gravity
    )
    {
        world = PhysicsWorld();
        world.setGravity(gravity);
        world.setContinuousCollisionEnabled(ccdEnabled);

        world.addPlane(&floor);
        world.addPlane(&leftWall);
        world.addPlane(&rightWall);

        distanceJoints.clear();
        distanceJoints.reserve(128);
        revoluteJoints.clear();
        revoluteJoints.reserve(128);
        weldJoints.clear();
        weldJoints.reserve(128);
        prismaticJoints.clear();
        prismaticJoints.reserve(128);
        pulleyJoints.clear();
        pulleyJoints.reserve(64);
        gearJoints.clear();
        gearJoints.reserve(64);
        wheelJoints.clear();
        wheelJoints.reserve(128);
        softBodies.clear();
        softBodies.reserve(64);
        fluidVolumes.clear();
        fluidVolumes.reserve(32);
        thrusters.clear();
        thrusters.reserve(128);
        kinematicDrivers.clear();
        kinematicDrivers.reserve(128);
        gravityWells.clear();
        gravityWells.reserve(32);
        stageDecouplers.clear();
        stageDecouplers.reserve(64);

        bodies.clear();
        bodies.reserve(512);

        switch (preset)
        {
        case ScenePreset::EmptySandbox:
            break;
        case ScenePreset::HighSpeedCCD:
            buildHighSpeedCCDScene(world, bodies);
            break;
        case ScenePreset::PyramidStacking:
            buildPyramidScene(world, bodies);
            break;
        case ScenePreset::JointsShowcase:
            buildJointsShowcaseScene(
                world,
                bodies,
                distanceJoints,
                revoluteJoints,
                weldJoints,
                prismaticJoints,
                pulleyJoints,
                gearJoints,
                wheelJoints
            );
            break;
        case ScenePreset::CompoundAndSoft:
            buildCompoundAndSoftScene(world, bodies, softBodies);
            break;
        case ScenePreset::FluidAndRocketLab:
            buildFluidAndRocketScene(world, bodies, fluidVolumes, thrusters);
            break;
        case ScenePreset::OrbitalRocketLab:
            buildOrbitalRocketScene(
                world,
                bodies,
                weldJoints,
                thrusters,
                gravityWells,
                stageDecouplers
            );
            break;
        case ScenePreset::FluidChemistryLab:
        case ScenePreset::PortalsAndEMLab:
        case ScenePreset::RoboticsArenaLab:
            // Populated in loadPreset() with full access to fields, portals, triggers & IK arms.
            break;
        case ScenePreset::MixedSandbox:
        default:
            buildMixedSandboxScene(
                world,
                bodies,
                distanceJoints,
                revoluteJoints,
                weldJoints,
                prismaticJoints
            );
            break;
        }
    }

    void applySafeFriction(RigidBody& body, float friction)
    {
        const float dyn = std::clamp(friction, 0.0f, 1.0f);
        const float stat = std::min(1.0f, dyn + 0.05f);
        body.getMaterial().setDynamicFriction(0.0f);
        body.getMaterial().setStaticFriction(stat);
        body.getMaterial().setDynamicFriction(dyn);
    }

    void fireProjectileToward(
        PhysicsWorld& world,
        std::vector<RigidBody>& bodies,
        const Vector2& targetWorld
    )
    {
        if (bodies.size() >= bodies.capacity())
        {
            return;
        }

        const Vector2 origin(2.0f, 6.0f);
        Vector2 dir = targetWorld - origin;
        if (dir.squaredMagnitude() > 1e-4f)
        {
            dir = dir.normalized();
        }
        else
        {
            dir = Vector2(1.0f, 0.0f);
        }

        bodies.emplace_back(0.9f, origin, 0.18f, 0.75f);
        bodies.back().setBullet(true);
        bodies.back().setVelocity(dir * 95.0f);
        applySafeFriction(bodies.back(), 0.15f);
        world.addBody(&bodies.back());
    }

    RigidBody* spawnConfiguredBody(
        PhysicsWorld& world,
        std::vector<RigidBody>& bodies,
        const SpawnConfig& cfg,
        const Vector2& worldPos,
        const Vector2& initialVelocity = Vector2(0.0f, 0.0f)
    )
    {
        if (bodies.size() >= bodies.capacity())
        {
            return nullptr;
        }

        const BodyType targetType =
            (cfg.shape == SpawnPresetShape::Platform && cfg.bodyType == BodyType::Dynamic)
                ? BodyType::Static
                : cfg.bodyType;
        const float mass = (targetType == BodyType::Dynamic)
            ? std::max(0.1f, cfg.mass)
            : 0.0f;
        const float s = std::clamp(cfg.scale, 0.3f, 2.5f);
        const float rest = std::clamp(cfg.restitution, 0.0f, 1.0f);
        constexpr float kDegToRad = 3.14159265358979323846f / 180.0f;
        const float spawnRot = cfg.angleDeg * kDegToRad;

        switch (cfg.shape)
        {
        case SpawnPresetShape::BoxOBB:
            bodies.emplace_back(mass, worldPos, OBBCollider(0.55f * s, 0.35f * s), spawnRot, rest);
            break;
        case SpawnPresetShape::Polygon:
            bodies.emplace_back(
                mass,
                worldPos,
                PolygonCollider::makeRegular(
                    std::clamp(cfg.polygonSides, 3, 8),
                    0.52f * s
                ),
                spawnRot,
                rest
            );
            break;
        case SpawnPresetShape::Capsule:
            bodies.emplace_back(
                mass,
                worldPos,
                CapsuleCollider(0.28f * s, 0.5f * s),
                spawnRot,
                rest
            );
            break;
        case SpawnPresetShape::CompoundL:
            bodies.emplace_back(
                mass,
                worldPos,
                CompoundCollider({
                    CompoundCollider::makeBox(0.55f * s, 0.18f * s, Vector2(0.0f, 0.0f)),
                    CompoundCollider::makeBox(0.18f * s, 0.45f * s, Vector2(-0.37f * s, -0.5f * s))
                }),
                spawnRot,
                rest
            );
            break;
        case SpawnPresetShape::Platform:
            bodies.emplace_back(
                mass,
                worldPos,
                OBBCollider(2.2f * s, 0.22f),
                spawnRot,
                rest
            );
            break;
        case SpawnPresetShape::Circle:
        default:
            bodies.emplace_back(mass, worldPos, 0.45f * s, rest);
            bodies.back().setRotation(spawnRot);
            bodies.back().getMaterial().setRollingResistance(0.02f);
            break;
        }

        RigidBody& created = bodies.back();
        if (targetType == BodyType::Kinematic)
        {
            created.setBodyType(BodyType::Kinematic);
        }
        applySafeFriction(created, cfg.friction);
        created.setLinearDamping(0.05f);
        created.setAngularDamping(0.25f);
        created.setBullet(cfg.isBullet);
        created.setSensor(cfg.isSensor);
        created.setFracturable(cfg.fracturable);
        created.setSticky(cfg.sticky);
        if (targetType != BodyType::Static)
        {
            created.setVelocity(initialVelocity);
            created.setAngularVelocity(cfg.initialSpin);
        }
        world.addBody(&created);
        return &created;
    }

    RigidBody* duplicateBodyCopy(
        PhysicsWorld& world,
        std::vector<RigidBody>& bodies,
        const RigidBody& src
    )
    {
        if (bodies.size() >= bodies.capacity())
        {
            return nullptr;
        }

        const float mass = src.getInverseMass() > 0.0f ? src.getMass() : 0.0f;
        const Vector2 pos = src.getPosition() + Vector2(0.75f, -0.75f);
        const float rest = src.getRestitution();
        const float rot = src.getRotation();

        switch (src.getColliderType())
        {
        case ColliderType::AABB:
            bodies.emplace_back(mass, pos, src.getAABBCollider(), rest);
            break;
        case ColliderType::OBB:
            bodies.emplace_back(mass, pos, src.getOBBCollider(), rot, rest);
            break;
        case ColliderType::Polygon:
            bodies.emplace_back(mass, pos, src.getPolygonCollider(), rot, rest);
            break;
        case ColliderType::Capsule:
            bodies.emplace_back(mass, pos, src.getCapsuleCollider(), rot, rest);
            break;
        case ColliderType::Compound:
            bodies.emplace_back(mass, pos, src.getCompoundCollider(), rot, rest);
            break;
        case ColliderType::Chain:
            bodies.emplace_back(mass, pos, src.getChainCollider(), rot, rest);
            break;
        case ColliderType::Circle:
        default:
            bodies.emplace_back(mass, pos, src.getCollider().getRadius(), rest);
            break;
        }

        RigidBody& copy = bodies.back();
        copy.getMaterial().setDynamicFriction(0.0f);
        copy.getMaterial().setStaticFriction(src.getStaticFriction());
        copy.getMaterial().setDynamicFriction(src.getDynamicFriction());
        copy.getMaterial().setRollingResistance(src.getMaterial().getRollingResistance());
        copy.setLinearDamping(src.getLinearDamping());
        copy.setAngularDamping(src.getAngularDamping());
        copy.setBullet(src.isBullet());
        copy.setSensor(src.isSensor());
        copy.setFracturable(src.isFracturable());
        copy.setFractureImpulseThreshold(src.getFractureImpulseThreshold());
        copy.setFractureShardCount(src.getFractureShardCount());
        copy.setMaxFractureDepth(src.getMaxFractureDepth());
        copy.setSticky(src.isSticky());
        copy.setStickyThreshold(src.getStickyThreshold());
        copy.setStickyBreakForce(src.getStickyBreakForce());
        copy.setStickyBreakTorque(src.getStickyBreakTorque());
        copy.setElectricCharge(src.getElectricCharge());
        copy.setTemperature(src.getTemperature());
        copy.setIgnitionTemp(src.getIgnitionTemp());
        copy.setFlammable(src.isFlammable());
        copy.setBurning(src.isBurning());
        copy.setBurnTimer(src.getBurnTimer());
        copy.setExplosive(src.isExplosive());
        copy.setExplosiveRadius(src.getExplosiveRadius());
        copy.setExplosiveStrength(src.getExplosiveStrength());
        copy.setExplosiveFuse(src.getExplosiveFuse());
        copy.setSoundEnabled(src.isSoundEnabled());
        copy.setSoundMaterial(src.getSoundMaterial());
        copy.setCustomImpactSoundPath(src.getCustomImpactSoundPath());
        copy.setCollisionFilter(src.getCollisionFilter());
        if (src.isKinematic())
        {
            copy.setBodyType(BodyType::Kinematic);
        }
        if (!src.isStatic())
        {
            copy.setVelocity(src.getVelocity());
            copy.setAngularVelocity(src.getAngularVelocity());
        }
        world.addBody(&copy);
        return &copy;
    }

    struct ShockwaveFX
    {
        Vector2 center;
        float age = 0.0f;
        float duration = 0.45f;
        float maxRadius = 4.5f;
    };

    struct AcousticRippleFX
    {
        Vector2 center;
        float age = 0.0f;
        float duration = 0.45f;
        float maxRadius = 2.0f;
        SDL_Color color{ 86, 198, 240, 255 };
    };

    void triggerRadialBlast(
        PhysicsWorld& world,
        std::vector<SoftBody>& softBodies,
        std::vector<ShockwaveFX>& shockwaves,
        const Vector2& origin,
        float strength,
        float radius
    )
    {
        shockwaves.push_back(ShockwaveFX{ origin, 0.0f, 0.42f, radius });

        world.applyExplosion(origin, radius, strength * 0.28f, 0.25f);

        const float radiusSq = radius * radius;

        for (SoftBody& sb : softBodies)
        {
            for (SoftBodyParticle& p : sb.getParticles())
            {
                if (p.inverseMass <= 0.0f)
                {
                    continue;
                }
                Vector2 delta = p.position - origin;
                const float distSq = delta.squaredMagnitude();
                if (distSq > radiusSq)
                {
                    continue;
                }
                const float dist = std::sqrt(distSq);
                const Vector2 dir = dist > 1e-4f ? (delta / dist) : Vector2(0.0f, -1.0f);
                const float falloff = 1.0f - (dist / std::max(0.01f, radius));
                const float dv = strength * 0.03f * falloff;
                p.previousPosition -= dir * dv;
            }
        }
    }

    void applyContinuousFieldForce(
        std::vector<RigidBody>& bodies,
        const std::unordered_set<const RigidBody*>& removedBodies,
        const Vector2& origin,
        float strength,
        float radius,
        bool vortexMode
    )
    {
        const float radiusSq = radius * radius;
        for (RigidBody& body : bodies)
        {
            if (removedBodies.contains(&body) || body.getInverseMass() <= 0.0f)
            {
                continue;
            }
            Vector2 toCenter = origin - body.getPosition();
            const float distSq = toCenter.squaredMagnitude();
            if (distSq > radiusSq)
            {
                continue;
            }
            const float dist = std::sqrt(distSq);
            const Vector2 radial = dist > 1e-3f ? (toCenter / dist) : Vector2(0.0f, 0.0f);
            const float falloff = 0.25f + 0.75f * (1.0f - dist / std::max(0.01f, radius));
            body.setAwake(true);

            if (vortexMode)
            {
                const Vector2 swirl(-radial.y, radial.x);
                const Vector2 force =
                    (radial * 0.85f + swirl * 0.75f) * (strength * falloff);
                body.applyForce(force);
            }
            else
            {
                const Vector2 force = radial * (-strength * 1.15f * falloff);
                body.applyForce(force);
            }
        }
    }

    void computeKineticEnergyBreakdown(
        const std::vector<RigidBody>& bodies,
        const std::unordered_set<const RigidBody*>& removedBodies,
        float& outLinearKE,
        float& outAngularKE
    )
    {
        outLinearKE = 0.0f;
        outAngularKE = 0.0f;
        for (const RigidBody& body : bodies)
        {
            if (removedBodies.contains(&body) || body.getInverseMass() <= 0.0f)
            {
                continue;
            }
            outLinearKE +=
                0.5f * body.getMass() * body.getVelocity().squaredMagnitude();
            const float w = body.getAngularVelocity();
            outAngularKE +=
                0.5f * body.getMomentOfInertia() * w * w;
        }
    }
}

int main()
{
    try
    {
        Renderer renderer(
            "Custom Physics Engine - Studio Workbench",
            EditorUI::kDefaultWindowWidth,
            EditorUI::kDefaultWindowHeight,
            46.0f
        );

        PlaneCollider floor(Vector2(0.0f, -1.0f), -12.0f, 0.2f, 0.8f, 0.6f);
        PlaneCollider leftWall(Vector2(1.0f, 0.0f), 1.0f, 0.2f, 0.8f, 0.6f);
        PlaneCollider rightWall(Vector2(-1.0f, 0.0f), -19.0f, 0.2f, 0.8f, 0.6f);

        EditorUI editorUI;
        editorUI.init(renderer.getSDLRenderer());

        EditorViewState viewState;
        viewState.activeSceneIndex = static_cast<int>(ScenePreset::EmptySandbox);

        struct StoredWorkspaceTab
        {
            std::string title;
            std::string filePath;
            std::string serializedJson;
            int activeSceneIndex = 0;
            Vector2 cameraCenter = Vector2(10.0f, 6.0f);
            float cameraZoom = 1.0f;
            bool paused = false;
            float timeScale = 1.0f;
            bool arenaBoundsEnabled = true;
            bool dirty = false;
            std::vector<std::string> undoStack;
            std::vector<std::string> redoStack;
        };
        std::vector<StoredWorkspaceTab> workspaceTabs;
        int activeTabIndex = 0;
        int nextBlankTabNumber = 2;
        workspaceTabs.push_back(StoredWorkspaceTab{
            "Blank Scene",
            "",
            "",
            viewState.activeSceneIndex,
            viewState.cameraCenterWorld,
            viewState.cameraZoom,
            viewState.paused,
            viewState.timeScale,
            viewState.arenaBoundsEnabled,
            false
        });

        struct ClipboardData
        {
            enum class Kind
            {
                None,
                Rigid,
                Soft
            };
            Kind kind = Kind::None;

            // Rigid payload
            ColliderType colliderType = ColliderType::Circle;
            float circleRadius = 0.5f;
            AABBCollider aabb{ 0.5f, 0.5f };
            OBBCollider obb{ 0.5f, 0.5f };
            PolygonCollider poly = PolygonCollider::makeRegular(5, 0.5f);
            CapsuleCollider capsule{ 0.25f, 0.5f };
            CompoundCollider compound;
            ChainCollider chain;
            BodyType bodyType = BodyType::Dynamic;
            float mass = 1.5f;
            float rotation = 0.0f;
            float restitution = 0.35f;
            float staticFriction = 0.4f;
            float dynamicFriction = 0.35f;
            float rollingResistance = 0.0f;
            float linearDamping = 0.0f;
            float angularDamping = 0.0f;
            bool isBullet = false;
            bool isSensor = false;
            bool fracturable = false;
            float fractureImpulseThreshold = 14.0f;
            int fractureShardCount = 6;
            int maxFractureDepth = 2;
            bool sticky = false;
            float stickyThreshold = 1.0f;
            float stickyBreakForce = 35.0f;
            float stickyBreakTorque = 18.0f;
            float electricCharge = 0.0f;
            float ignitionTemp = 260.0f;
            bool flammable = false;
            bool explosive = false;
            float explosiveRadius = 4.2f;
            float explosiveStrength = 28.0f;
            float explosiveFuse = 0.65f;
            bool soundEnabled = true;
            int soundMaterial = 0;
            std::string customImpactSoundPath;
            CollisionFilter filter;
            Vector2 originalPos{ 0.0f, 0.0f };
            float scaleFactor = 1.0f;
            float conveyorSpeed = 0.0f;
            bool oneWayPlatform = false;
            bool hasThruster = false;
            float thrusterForce = 28.0f;
            bool hasKinematicDriver = false;
            PhysicsWorld::KinematicDriver kinematicDriver;

            // Soft payload
            SoftBody softBody;
            float softAngleDeg = 0.0f;
            float softScale = 1.0f;
            Vector2 softCenter{ 0.0f, 0.0f };
        };
        ClipboardData clipboard;
        int clipboardPasteCount = 0;

        constexpr std::size_t kMaxUndoSteps = 50;
        std::string pendingGizmoUndoJson;
        bool wasSliderDragging = false;
        std::string pendingSliderUndoJson;

        auto extractFileName = [](const std::string& path) -> std::string
        {
            const std::size_t pos = path.find_last_of("\\/");
            return (pos == std::string::npos) ? path : path.substr(pos + 1);
        };

        auto getPresetShortTitle = [](ScenePreset preset) -> std::string
        {
            switch (preset)
            {
            case ScenePreset::EmptySandbox: return "Blank Scene";
            case ScenePreset::MixedSandbox: return "F1 Mixed";
            case ScenePreset::HighSpeedCCD: return "F2 Siege";
            case ScenePreset::PyramidStacking: return "F3 Pendulum";
            case ScenePreset::JointsShowcase: return "F4 Vehicle";
            case ScenePreset::CompoundAndSoft: return "F5 Fluids";
            case ScenePreset::FluidAndRocketLab: return "F6 Factory";
            case ScenePreset::OrbitalRocketLab: return "F7 Orbit";
            default: return "Scene";
            }
        };

        PhysicsWorld world;
        SerializedSceneData studioScene;
        studioScene.clearAndReserve();
        auto& bodies = studioScene.bodies;
        auto& distanceJoints = studioScene.distanceJoints;
        auto& revoluteJoints = studioScene.revoluteJoints;
        auto& weldJoints = studioScene.weldJoints;
        auto& prismaticJoints = studioScene.prismaticJoints;
        auto& pulleyJoints = studioScene.pulleyJoints;
        auto& gearJoints = studioScene.gearJoints;
        auto& wheelJoints = studioScene.wheelJoints;
        auto& softBodies = studioScene.softBodies;
        auto& fluidVolumes = studioScene.fluidVolumes;
        auto& magneticFields = studioScene.magneticFields;
        auto& portalPairs = studioScene.portalPairs;
        auto& timeZones = studioScene.timeZones;
        auto& triggerRules = studioScene.triggerRules;
        std::vector<RoboticArmHandle> activeRobotArms;
        VFXSystem vfx;
        auto& thrusters = studioScene.thrusters;
        auto& kinematicDrivers = studioScene.kinematicDrivers;
        auto& gravityWells = studioScene.gravityWells;
        auto& stageDecouplers = studioScene.stageDecouplers;
        std::unordered_set<const RigidBody*> removedBodies;
        std::unordered_map<const RigidBody*, float> conveyorSpeeds;
        std::unordered_set<const RigidBody*> oneWayPlatforms;
        std::vector<ShockwaveFX> shockwaves;
        std::string sceneSnapshotJson;
        std::string statusToastText;
        float statusToastTimer = 0.0f;
        SimulationRecorder recorder;
        float simAccumulator = 0.0f;
        float totalSimSeconds = 0.0f;
        float replayPlaybackAccum = 0.0f;

        bool isPanningCamera = false;
        int lastPanMouseX = 0;
        int lastPanMouseY = 0;
        float totalAnimSeconds = 0.0f;

        RigidBody mouseAnchor(0.0f, Vector2(0.0f, 0.0f), 0.05f);
        RigidBody studioGroundAnchor(0.0f, Vector2(0.0f, 0.0f), 0.05f);
        std::unique_ptr<DistanceJoint> dragJoint;
        RigidBody* selectedBody = nullptr;
        SoftBody* selectedSoftBody = nullptr;
        PhysicsWorld::FluidVolume* selectedFluidVolume = nullptr;
        std::unordered_set<const SoftBody*> removedSoftBodies;
        std::vector<Vector2> terrainSketchPoints;
        bool isSketchingFreehand = false;

        enum class GizmoDragMode
        {
            None,
            MoveRigid,
            RotateRigid,
            ResizeRigid,
            MoveSoft,
            RotateSoft,
            ResizeSoft,
            MoveKinematicWaypoint,
            MoveKinematicOrbitCenter,
            MoveFluid,
            ResizeFluidCorner
        };
        GizmoDragMode gizmoDragMode = GizmoDragMode::None;
        PhysicsWorld::KinematicDriver* draggedKinematicDriver = nullptr;
        int draggedKinematicWaypointIndex = -1;
        int draggedFluidCorner = -1; // 0=TL, 1=TR, 2=BR, 3=BL
        WorldAABB fluidDragStartBounds;
        int gizmoMoveAxisLock = 0; // 0 = Free XY, 1 = X only, 2 = Y only
        bool gizmoScaleProportional = false;
        Vector2 gizmoDragStartWorld(0.0f, 0.0f);
        Vector2 gizmoStartPos(0.0f, 0.0f);
        Vector2 gizmoPivotWorld(0.0f, 0.0f);
        Vector2 gizmoLastWorld(0.0f, 0.0f);
        float gizmoLastAngle = 0.0f;
        float gizmoStartBodyAngle = 0.0f;
        float gizmoStartDist = 1.0f;
        float gizmoStartScale = 1.0f;
        std::unordered_map<const SoftBody*, float> softBodyAnglesDeg;
        std::unordered_map<const SoftBody*, float> softBodyScales;
        std::unordered_map<const RigidBody*, float> rigidScaleFactors;

        constexpr float kPiConst = 3.14159265358979323846f;
        constexpr float kDegToRad = kPiConst / 180.0f;
        constexpr float kRadToDeg = 180.0f / kPiConst;

        auto wrapDegrees = [](float deg) -> float
        {
            float d = std::fmod(deg + 180.0f, 360.0f);
            if (d < 0.0f) d += 360.0f;
            return d - 180.0f;
        };

        auto selectRigid = [&](RigidBody* b)
        {
            selectedBody = b;
            if (b != nullptr)
            {
                selectedSoftBody = nullptr;
                selectedFluidVolume = nullptr;
            }
        };

        auto selectSoft = [&](SoftBody* sb)
        {
            selectedSoftBody = sb;
            if (sb != nullptr)
            {
                selectedBody = nullptr;
                selectedFluidVolume = nullptr;
            }
        };

        auto selectFluid = [&](PhysicsWorld::FluidVolume* fv)
        {
            selectedFluidVolume = fv;
            if (fv != nullptr)
            {
                selectedBody = nullptr;
                selectedSoftBody = nullptr;
            }
        };

        auto findFluidVolumeAtPoint = [&](const Vector2& worldPt) -> PhysicsWorld::FluidVolume*
        {
            const auto& vols = world.getFluidVolumes();
            for (auto it = vols.rbegin(); it != vols.rend(); ++it)
            {
                PhysicsWorld::FluidVolume* fv = *it;
                if (fv != nullptr &&
                    worldPt.x >= fv->bounds.min.x && worldPt.x <= fv->bounds.max.x &&
                    worldPt.y >= fv->bounds.min.y && worldPt.y <= fv->bounds.max.y)
                {
                    return fv;
                }
            }
            return nullptr;
        };

        auto applyRigidRotation = [&](RigidBody& body, float newAngleRad)
        {
            if (body.getColliderType() == ColliderType::AABB && std::fabs(newAngleRad) > 1e-4f)
            {
                const AABBCollider& aabb = body.getAABBCollider();
                body.setOBBCollider(OBBCollider(aabb.getHalfWidth(), aabb.getHalfHeight()));
            }
            body.setRotation(newAngleRad);
            if (!body.isStatic())
            {
                body.setAwake(true);
            }
        };

        auto applyRigidScaleFactor = [&](RigidBody& body, float newScale)
        {
            const float clamped = std::clamp(newScale, 0.25f, 4.0f);
            const float prev = rigidScaleFactors.contains(&body) ? rigidScaleFactors[&body] : 1.0f;
            const float ratio = clamped / std::max(0.05f, prev);
            if (std::fabs(ratio - 1.0f) <= 1e-4f)
            {
                return;
            }
            switch (body.getColliderType())
            {
            case ColliderType::Circle:
                body.setCircleCollider(CircleCollider(std::clamp(body.getCollider().getRadius() * ratio, 0.15f, 4.0f)));
                break;
            case ColliderType::OBB:
                body.setOBBCollider(OBBCollider(
                    std::clamp(body.getOBBCollider().getHalfWidth() * ratio, 0.10f, 7.0f),
                    std::clamp(body.getOBBCollider().getHalfHeight() * ratio, 0.075f, 4.0f)
                ));
                break;
            case ColliderType::AABB:
                body.setOBBCollider(OBBCollider(
                    std::clamp(body.getAABBCollider().getHalfWidth() * ratio, 0.10f, 7.0f),
                    std::clamp(body.getAABBCollider().getHalfHeight() * ratio, 0.075f, 4.0f)
                ));
                break;
            case ColliderType::Polygon:
                body.setPolygonCollider(body.getPolygonCollider().scaled(ratio));
                break;
            case ColliderType::Capsule:
                body.setCapsuleCollider(CapsuleCollider(
                    std::clamp(body.getCapsuleCollider().getRadius() * ratio, 0.08f, 2.0f),
                    std::clamp(body.getCapsuleCollider().getHalfLength() * ratio, 0.05f, 3.0f)
                ));
                break;
            case ColliderType::Compound:
                body.setCompoundCollider(body.getCompoundCollider().scaled(ratio));
                break;
            case ColliderType::Chain:
                body.setChainCollider(body.getChainCollider().scaled(ratio));
                break;
            }
            rigidScaleFactors[&body] = clamped;
            if (!body.isStatic())
            {
                body.setAwake(true);
            }
        };

        auto findSoftBodyAtPoint = [&](const Vector2& worldPt) -> SoftBody*
        {
            const float hitTol = 0.25f / std::max(0.4f, viewState.cameraZoom);
            for (auto it = softBodies.rbegin(); it != softBodies.rend(); ++it)
            {
                SoftBody* sb = &(*it);
                if (!removedSoftBodies.contains(sb) && sb->containsPoint(worldPt, hitTol))
                {
                    return sb;
                }
            }
            return nullptr;
        };

        RigidBody* pendingJointBodyA = nullptr;
        Vector2 pendingJointAnchorA(0.0f, 0.0f);

        bool isAimingLaunch = false;
        Vector2 launchOriginWorld(0.0f, 0.0f);
        Vector2 launchCurrentWorld(0.0f, 0.0f);
        constexpr float kLaunchVelocityScale = 4.5f;

        bool isMeasuringRay = false;
        Vector2 measureStartWorld(0.0f, 0.0f);
        Vector2 measureEndWorld(0.0f, 0.0f);

        bool isSlicingBlade = false;
        Vector2 sliceStartWorld(0.0f, 0.0f);
        Vector2 sliceEndWorld(0.0f, 0.0f);
        struct SliceFlash
        {
            Vector2 a;
            Vector2 b;
            float age = 0.0f;
            float duration = 0.28f;
        };
        std::vector<SliceFlash> sliceFlashes;

        bool isFieldActive = false;
        Vector2 fieldCursorWorld(0.0f, 0.0f);

        auto syncCanvasLayout = [&]() -> SDL_Rect
        {
            renderer.syncWindowSize();
            const SDL_Rect canvas = EditorUI::getCanvasRect(
                renderer.getWindowWidth(),
                renderer.getWindowHeight(),
                viewState.leftToolbarCollapsed,
                viewState.sidebarCollapsed
            );
            const float fitScaleX = (static_cast<float>(canvas.w) * 0.88f) / 18.0f;
            const float fitScaleY = (static_cast<float>(canvas.h) * 0.86f) / 12.0f;
            const float basePpu = std::max(32.0f, std::min(fitScaleX, fitScaleY));
            viewState.cameraZoom = std::clamp(viewState.cameraZoom, 0.25f, 4.0f);
            const float ppu = basePpu * viewState.cameraZoom;
            renderer.setPixelsPerUnit(ppu);

            const float canvasCenterScreenX =
                static_cast<float>(canvas.x) + static_cast<float>(canvas.w) * 0.5f;
            const float canvasCenterScreenY =
                static_cast<float>(canvas.y) + static_cast<float>(canvas.h) * 0.5f;
            renderer.setCameraOffset(Vector2(
                viewState.cameraCenterWorld.x - canvasCenterScreenX / ppu,
                viewState.cameraCenterWorld.y - canvasCenterScreenY / ppu
            ));
            return canvas;
        };

        auto snapWorldIfEnabled = [&](const Vector2& p) -> Vector2
        {
            if (!viewState.snapToGrid)
            {
                return p;
            }
            return Vector2(std::round(p.x * 2.0f) * 0.5f, std::round(p.y * 2.0f) * 0.5f);
        };

        auto releaseDrag = [&]()
        {
            if (dragJoint)
            {
                world.removeDistanceJoint(dragJoint.get());
                dragJoint.reset();
            }
        };

        auto applyWorldBounds = [&]()
        {
            world.removePlane(&floor);
            world.removePlane(&leftWall);
            world.removePlane(&rightWall);
            if (viewState.arenaBoundsEnabled)
            {
                world.addPlane(&floor);
                world.addPlane(&leftWall);
                world.addPlane(&rightWall);
            }
            world.wakeAllBodies();
        };

        auto applySolverSettings = [&]()
        {
            world.setContinuousCollisionEnabled(viewState.ccdEnabled);
            world.setWarmStarting(viewState.warmStartingEnabled);
            world.setSleepingEnabled(viewState.sleepingEnabled);
            world.setSolverIterations(viewState.solverIterations);
            world.setPositionIterations(viewState.positionIterations);
        };

        auto syncRendererOptions = [&]()
        {
            RenderOptions& opts = renderer.getOptions();
            opts.drawContacts = viewState.drawContacts;
            opts.drawBroadPhaseAABBs = viewState.drawBroadPhaseAABBs;
            opts.drawVelocityVectors = viewState.drawVelocityVectors;
            opts.drawCenterMarkers = viewState.drawCenterMarkers;
            opts.highlightSleepingBodies = viewState.highlightSleepingBodies;
            opts.heatmapMode = viewState.heatmapMode;
        };

        auto syncWindowTitle = [&]()
        {
            const ScenePreset preset = static_cast<ScenePreset>(viewState.activeSceneIndex);
            const std::string title =
                std::string("Custom Physics Studio | ") +
                getPresetName(preset) +
                " | CCD: " + (viewState.ccdEnabled ? "ON" : "OFF") +
                (viewState.paused ? " | PAUSED" : "");
            renderer.setWindowTitle(title);
        };

        float diagnosticTimer = 0.0f;
        auto setToast = [&](const std::string& msg)
        {
            statusToastText = msg;
            statusToastTimer = 2.6f;
        };

        auto frameWorldBounds = [&](const Vector2& minPt, const Vector2& maxPt, float maxZoom)
        {
            const SDL_Rect canvas = EditorUI::getCanvasRect(
                renderer.getWindowWidth(),
                renderer.getWindowHeight(),
                viewState.leftToolbarCollapsed,
                viewState.sidebarCollapsed
            );
            const float fitScaleX = (static_cast<float>(canvas.w) * 0.88f) / 18.0f;
            const float fitScaleY = (static_cast<float>(canvas.h) * 0.86f) / 12.0f;
            const float basePpu = std::max(32.0f, std::min(fitScaleX, fitScaleY));

            const float spanX = std::max(2.0f, (maxPt.x - minPt.x) + 2.0f);
            const float spanY = std::max(2.0f, (maxPt.y - minPt.y) + 2.0f);
            const float desiredPpu = std::min(
                (static_cast<float>(canvas.w) * 0.78f) / spanX,
                (static_cast<float>(canvas.h) * 0.76f) / spanY
            );
            viewState.cameraCenterWorld = (minPt + maxPt) * 0.5f;
            viewState.cameraZoom = std::clamp(desiredPpu / basePpu, 0.25f, maxZoom);
        };

        auto frameAllObjects = [&]()
        {
            bool any = false;
            Vector2 minPt(0.0f, 0.0f);
            Vector2 maxPt(0.0f, 0.0f);
            auto includePt = [&](const Vector2& lo, const Vector2& hi)
            {
                if (!any)
                {
                    minPt = lo;
                    maxPt = hi;
                    any = true;
                }
                else
                {
                    minPt.x = std::min(minPt.x, lo.x);
                    minPt.y = std::min(minPt.y, lo.y);
                    maxPt.x = std::max(maxPt.x, hi.x);
                    maxPt.y = std::max(maxPt.y, hi.y);
                }
            };
            for (const RigidBody* b : world.getBodies())
            {
                if (b != nullptr && b != &studioGroundAnchor && !removedBodies.contains(b))
                {
                    const WorldAABB box = BroadPhase::computeBodyAABB(*b);
                    includePt(box.min, box.max);
                }
            }
            for (const SoftBody* sb : world.getSoftBodies())
            {
                if (sb == nullptr || removedSoftBodies.contains(sb))
                {
                    continue;
                }
                for (const SoftBodyParticle& p : sb->getParticles())
                {
                    includePt(p.position - Vector2(p.radius, p.radius), p.position + Vector2(p.radius, p.radius));
                }
            }
            if (!any)
            {
                viewState.cameraZoom = 1.0f;
                viewState.cameraCenterWorld = Vector2(10.0f, 6.0f);
                setToast("Reset Camera View (Home)");
                return;
            }
            frameWorldBounds(minPt, maxPt, 1.8f);
            setToast("Framed all objects (Home)");
        };

        auto frameSelectedObject = [&]()
        {
            if (selectedBody != nullptr && !removedBodies.contains(selectedBody))
            {
                const WorldAABB box = BroadPhase::computeBodyAABB(*selectedBody);
                frameWorldBounds(box.min, box.max, 2.6f);
                setToast("Framed selected body (.)");
            }
            else if (selectedSoftBody != nullptr && !removedSoftBodies.contains(selectedSoftBody))
            {
                const auto& pts = selectedSoftBody->getParticles();
                if (!pts.empty())
                {
                    Vector2 lo = pts[0].position;
                    Vector2 hi = pts[0].position;
                    for (const SoftBodyParticle& p : pts)
                    {
                        lo.x = std::min(lo.x, p.position.x - p.radius);
                        lo.y = std::min(lo.y, p.position.y - p.radius);
                        hi.x = std::max(hi.x, p.position.x + p.radius);
                        hi.y = std::max(hi.y, p.position.y + p.radius);
                    }
                    frameWorldBounds(lo, hi, 2.6f);
                    setToast("Framed selected soft body (.)");
                }
            }
            else
            {
                setToast("Select an object to frame (.)");
            }
        };

        auto installPreSolveHandler = [&]()
        {
            world.setPreSolveCallback(
                [&](const Contact& contact, PhysicsWorld::ContactModification& mod)
                {
                    auto handleOneWay = [&](const RigidBody* plat, const RigidBody* other)
                    {
                        if (plat == nullptr || other == nullptr || !oneWayPlatforms.contains(plat))
                        {
                            return false;
                        }
                        const WorldAABB platBox = BroadPhase::computeBodyAABB(*plat);
                        const WorldAABB otherBox = BroadPhase::computeBodyAABB(*other);
                        if (other->getVelocity().y < 0.0f || otherBox.max.y > (platBox.min.y + 0.14f))
                        {
                            mod.enabled = false;
                            return true;
                        }
                        return false;
                    };

                    if (handleOneWay(contact.bodyA, contact.bodyB) ||
                        handleOneWay(contact.bodyB, contact.bodyA))
                    {
                        return;
                    }

                    const bool aConv = (contact.bodyA != nullptr && conveyorSpeeds.contains(contact.bodyA));
                    const bool bConv = (contact.bodyB != nullptr && conveyorSpeeds.contains(contact.bodyB));
                    if (aConv || bConv)
                    {
                        const Vector2 tangent(-contact.collision.normal.y, contact.collision.normal.x);
                        float netBeltSpeed = 0.0f;
                        if (aConv)
                        {
                            netBeltSpeed += conveyorSpeeds.at(contact.bodyA) * tangent.x;
                        }
                        if (bConv)
                        {
                            netBeltSpeed -= conveyorSpeeds.at(contact.bodyB) * tangent.x;
                        }
                        mod.tangentSpeed = netBeltSpeed;
                    }
                }
            );
        };

        auto buildSurfaceTags = [&]() -> std::vector<SceneSurfaceTag>
        {
            std::vector<SceneSurfaceTag> tags;
            const auto& activeBodies = world.getBodies();
            for (std::size_t i = 0; i < activeBodies.size(); ++i)
            {
                const RigidBody* b = activeBodies[i];
                const float conv = conveyorSpeeds.contains(b) ? conveyorSpeeds.at(b) : 0.0f;
                const bool oneWay = oneWayPlatforms.contains(b);
                if (std::fabs(conv) > 1e-4f || oneWay)
                {
                    tags.push_back(SceneSurfaceTag{ static_cast<int>(i), conv, oneWay });
                }
            }
            return tags;
        };

        auto restoreFromJsonString = [&](const std::string& jsonText, const std::string& toastMsg) -> bool
        {
            releaseDrag();
            isAimingLaunch = false;
            isMeasuringRay = false;
            isFieldActive = false;
            pendingJointBodyA = nullptr;
            selectedBody = nullptr;
            selectedSoftBody = nullptr;
            selectedFluidVolume = nullptr;
            terrainSketchPoints.clear();
            isSketchingFreehand = false;
            gizmoDragMode = GizmoDragMode::None;
            removedBodies.clear();
            removedSoftBodies.clear();
            softBodyAnglesDeg.clear();
            softBodyScales.clear();
            rigidScaleFactors.clear();
            conveyorSpeeds.clear();
            oneWayPlatforms.clear();
            shockwaves.clear();
            sliceFlashes.clear();
            isSlicingBlade = false;
            vfx.clearAll();
            activeRobotArms.clear();
            magneticFields.clear();
            magneticFields.reserve(32);
            portalPairs.clear();
            portalPairs.reserve(32);
            timeZones.clear();
            timeZones.reserve(32);
            triggerRules.clear();
            triggerRules.reserve(64);
            viewState.playModeEnabled = false;
            viewState.armIKFollowCursor = false;

            std::string err;
            if (!SceneSerializer::deserializeFromJson(jsonText, world, studioScene, &studioGroundAnchor, &err))
            {
                setToast(err.empty() ? "Scene load failed" : err);
                return false;
            }

            // Re-sync arena bound toggle cleanly so floor/leftWall/rightWall are not duplicated.
            auto isArenaPlane = [](const PlaneCollider* p)
            {
                if (p == nullptr) return false;
                const Vector2 n = p->getNormal();
                const float d = p->getDistance();
                return (std::fabs(n.y + 1.0f) < 1e-3f && std::fabs(d + 12.0f) < 1e-3f) ||
                       (std::fabs(n.x - 1.0f) < 1e-3f && std::fabs(d - 1.0f) < 1e-3f) ||
                       (std::fabs(n.x + 1.0f) < 1e-3f && std::fabs(d + 19.0f) < 1e-3f);
            };
            for (PlaneCollider& p : studioScene.planes)
            {
                if (isArenaPlane(&p))
                {
                    world.removePlane(&p);
                }
            }

            const auto& loadedBodies = world.getBodies();
            for (const SceneSurfaceTag& tag : studioScene.surfaceTags)
            {
                if (tag.bodyIndex >= 0 && static_cast<std::size_t>(tag.bodyIndex) < loadedBodies.size())
                {
                    RigidBody* b = loadedBodies[static_cast<std::size_t>(tag.bodyIndex)];
                    if (std::fabs(tag.conveyorSpeed) > 1e-4f)
                    {
                        conveyorSpeeds[b] = tag.conveyorSpeed;
                    }
                    if (tag.oneWayPlatform)
                    {
                        oneWayPlatforms.insert(b);
                    }
                }
            }

            viewState.gravity = world.getGravity();
            viewState.ccdEnabled = world.isContinuousCollisionEnabled();
            viewState.warmStartingEnabled = world.isWarmStartingEnabled();
            viewState.sleepingEnabled = world.isSleepingEnabled();
            viewState.solverIterations = world.getSolverIterations();
            viewState.positionIterations = world.getPositionIterations();

            installPreSolveHandler();
            applyWorldBounds();
            recorder.clearReplay();
            recorder.clearTelemetry();
            simAccumulator = 0.0f;
            totalSimSeconds = 0.0f;
            replayPlaybackAccum = 0.0f;
            viewState.isRecordingReplay = false;
            viewState.isReplaying = false;
            viewState.replayPlaying = false;
            viewState.replayFrameCount = 0;
            viewState.replayCursor = 0;
            viewState.replayCurrentTime = 0.0f;
            syncWindowTitle();
            if (!toastMsg.empty())
            {
                setToast(toastMsg);
            }
            return true;
        };

        auto loadSceneFromFile = [&](const std::string& path) -> bool
        {
            std::ifstream in(path, std::ios::binary);
            if (!in.is_open())
            {
                setToast("Could not open " + path);
                return false;
            }
            std::ostringstream buf;
            buf << in.rdbuf();
            return restoreFromJsonString(buf.str(), "Opened " + extractFileName(path));
        };

        auto loadPreset = [&](ScenePreset preset)
        {
            releaseDrag();
            isAimingLaunch = false;
            isMeasuringRay = false;
            isFieldActive = false;
            pendingJointBodyA = nullptr;
            selectedBody = nullptr;
            selectedSoftBody = nullptr;
            selectedFluidVolume = nullptr;
            terrainSketchPoints.clear();
            isSketchingFreehand = false;
            gizmoDragMode = GizmoDragMode::None;
            removedBodies.clear();
            removedSoftBodies.clear();
            softBodyAnglesDeg.clear();
            softBodyScales.clear();
            rigidScaleFactors.clear();
            conveyorSpeeds.clear();
            oneWayPlatforms.clear();
            shockwaves.clear();
            sliceFlashes.clear();
            isSlicingBlade = false;
            vfx.clearAll();
            activeRobotArms.clear();
            magneticFields.clear();
            magneticFields.reserve(32);
            portalPairs.clear();
            portalPairs.reserve(32);
            timeZones.clear();
            timeZones.reserve(32);
            triggerRules.clear();
            triggerRules.reserve(64);
            viewState.playModeEnabled = false;
            viewState.armIKFollowCursor = false;

            viewState.activeSceneIndex = static_cast<int>(preset);
            if (preset == ScenePreset::OrbitalRocketLab)
            {
                viewState.gravity = Vector2(0.0f, 0.0f);
                viewState.arenaBoundsEnabled = false;
            }
            else if (preset == ScenePreset::PortalsAndEMLab)
            {
                viewState.gravity = Vector2(0.0f, 4.2f);
                viewState.arenaBoundsEnabled = true;
            }
            else if (preset != ScenePreset::EmptySandbox)
            {
                viewState.gravity = Vector2(0.0f, 9.8f);
                viewState.arenaBoundsEnabled = true;
            }

            setupDemoScene(
                preset,
                world,
                bodies,
                distanceJoints,
                revoluteJoints,
                weldJoints,
                prismaticJoints,
                pulleyJoints,
                gearJoints,
                wheelJoints,
                softBodies,
                fluidVolumes,
                thrusters,
                kinematicDrivers,
                gravityWells,
                stageDecouplers,
                floor,
                leftWall,
                rightWall,
                viewState.ccdEnabled,
                viewState.gravity
            );

            // Showcase Preset 8: Fluid & Chemistry Lab (Oil on Water, Lava + Barrels, Sand Ramp)
            if (preset == ScenePreset::FluidChemistryLab)
            {
                // Left glass-style tank holding layered Water (bottom) + Golden Oil (floating top)
                bodies.emplace_back(0.0f, Vector2(4.2f, 10.6f), OBBCollider(2.6f, 0.25f), 0.0f, 0.1f); // tank base
                bodies.emplace_back(0.0f, Vector2(1.75f, 8.2f), OBBCollider(0.22f, 2.5f), 0.0f, 0.1f); // left wall
                bodies.emplace_back(0.0f, Vector2(6.65f, 8.2f), OBBCollider(0.22f, 2.5f), 0.0f, 0.1f); // right wall
                // Light floating crate bobbing on the oil/water layers
                bodies.emplace_back(0.8f, Vector2(4.2f, 6.2f), OBBCollider(0.45f, 0.35f), 0.08f, 0.1f);

                // Center volcanic basin holding thick red-yellow Lava + adjacent flammable & explosive barrels
                bodies.emplace_back(0.0f, Vector2(10.4f, 10.8f), OBBCollider(2.3f, 0.25f), 0.0f, 0.1f); // basin floor
                bodies.emplace_back(0.0f, Vector2(8.2f, 9.2f), OBBCollider(0.22f, 1.8f), 0.0f, 0.1f);   // basin left
                bodies.emplace_back(0.0f, Vector2(12.6f, 9.2f), OBBCollider(0.22f, 1.8f), 0.0f, 0.1f);  // basin right
                // Ledge next to lava with flammable crate + 2 explosive fuel barrels
                bodies.emplace_back(0.0f, Vector2(13.9f, 9.0f), OBBCollider(1.1f, 0.22f), 0.0f, 0.1f);
                bodies.emplace_back(1.2f, Vector2(13.4f, 8.2f), OBBCollider(0.42f, 0.48f), 0.0f, 0.2f);
                RigidBody& crate = bodies.back();
                crate.setFlammable(true);
                crate.setIgnitionTemp(200.0f);
                bodies.emplace_back(1.6f, Vector2(14.3f, 8.15f), OBBCollider(0.36f, 0.52f), 0.0f, 0.2f);
                RigidBody& barrelA = bodies.back();
                barrelA.setFlammable(true); barrelA.setExplosive(true);
                barrelA.setIgnitionTemp(210.0f); barrelA.setExplosiveRadius(4.8f); barrelA.setExplosiveStrength(32.0f);
                barrelA.setExplosiveFuse(0.8f); barrelA.setFracturable(true); barrelA.setFractureShardCount(6);
                bodies.emplace_back(1.6f, Vector2(15.2f, 10.4f), OBBCollider(0.36f, 0.52f), 0.0f, 0.2f);
                RigidBody& barrelB = bodies.back();
                barrelB.setFlammable(true); barrelB.setExplosive(true);
                barrelB.setIgnitionTemp(210.0f); barrelB.setExplosiveRadius(4.8f); barrelB.setExplosiveStrength(32.0f);
                barrelB.setExplosiveFuse(0.65f); barrelB.setFracturable(true); barrelB.setFractureShardCount(6);

                // Right sand chute ramp
                bodies.emplace_back(0.0f, Vector2(17.1f, 6.9f), OBBCollider(1.8f, 0.18f), -0.36f, 0.1f);

                for (RigidBody& b : bodies)
                {
                    b.getMaterial().setStaticFriction(0.65f);
                    b.getMaterial().setDynamicFriction(0.45f);
                    world.addBody(&b);
                }

                // Clear Water (bottom) + Golden Oil (floating top)
                world.getSPHFluid().emitBlock(Vector2(4.2f, 9.2f), 28, 12, 0.13f, SPHMaterial::Water);
                world.getSPHFluid().emitBlock(Vector2(4.2f, 7.65f), 26, 6, 0.13f, SPHMaterial::Oil);
                // Thick molten red-yellow Lava pool
                world.getSPHFluid().emitBlock(Vector2(10.4f, 9.8f), 22, 8, 0.13f, SPHMaterial::Lava);
                // Granular Sand pile sliding down the ramp
                world.getSPHFluid().emitBlock(Vector2(17.6f, 5.4f), 16, 8, 0.11f, SPHMaterial::Sand);

                viewState.sphMaterial = 0; // Water ready on 'U' for steam/dousing fun!
                setToast("Fluid & Chemistry Lab — Press U to pour Water/Oil/Lava/Sand!");
            }
            // Showcase Preset 9: Portals, Time Dilation & Electromagnetism Playground
            else if (preset == ScenePreset::PortalsAndEMLab)
            {
                world.setCoulombConstant(28.0f);

                // Left: Perpetual Portal Loop + Slow-Motion Time Zone
                PhysicsWorld::PortalPair pp;
                pp.centerA = Vector2(4.2f, 10.6f);
                pp.normalA = Vector2(0.0f, -1.0f);
                pp.halfLengthA = 1.45f;
                pp.centerB = Vector2(7.6f, 2.8f);
                pp.normalB = Vector2(-0.78f, 0.62f);
                pp.halfLengthB = 1.35f;
                pp.enabled = true;
                pp.bidirectional = true;
                pp.exitSpeedBoost = 1.04f;
                portalPairs.push_back(pp);
                world.addPortalPair(&portalPairs.back());

                timeZones.push_back(PhysicsWorld::TimeZone{
                    WorldAABB{ Vector2(2.2f, 4.4f), Vector2(6.6f, 7.8f) },
                    0.28f,
                    true
                });
                world.addTimeZone(&timeZones.back());

                // Balls dropping through the portal + slow-mo loop
                bodies.emplace_back(1.2f, Vector2(4.2f, 3.2f), 0.36f, 0.55f);
                bodies.back().setLinearDamping(0.01f);
                bodies.emplace_back(1.2f, Vector2(4.8f, 5.6f), 0.32f, 0.55f);
                bodies.back().setLinearDamping(0.01f);

                // Right: Uniform Magnetic Field (⊙ out of screen) + Opposing Charges
                magneticFields.push_back(PhysicsWorld::MagneticField{
                    WorldAABB{ Vector2(10.0f, 1.8f), Vector2(18.6f, 9.8f) },
                    1.8f,
                    true
                });
                world.addMagneticField(&magneticFields.back());

                // Fixed central +3 C anchor deflector
                bodies.emplace_back(0.0f, Vector2(14.3f, 5.8f), 0.42f, 0.3f);
                bodies.back().setElectricCharge(3.0f);

                // Orbiting/curving charged projectiles
                bodies.emplace_back(1.0f, Vector2(11.4f, 4.2f), 0.30f, 0.4f);
                bodies.back().setElectricCharge(-2.5f);
                bodies.back().setVelocity(Vector2(5.2f, -1.0f));
                bodies.back().setLinearDamping(0.01f);

                bodies.emplace_back(1.0f, Vector2(16.8f, 7.4f), 0.30f, 0.4f);
                bodies.back().setElectricCharge(2.5f);
                bodies.back().setVelocity(Vector2(-4.8f, 1.2f));
                bodies.back().setLinearDamping(0.01f);

                for (RigidBody& b : bodies)
                {
                    world.addBody(&b);
                }
                viewState.motionTrailsEnabled = true;
                setToast("Portals, Slow-Mo & Electromagnetism Lab!");
            }
            // Showcase Preset 10: Play-Mode Robotics, IK Arm & Ragdoll Arena
            else if (preset == ScenePreset::RoboticsArenaLab)
            {
                // Left: Grounded 2-Bone IK Robotic Arm following cursor
                RoboticArmHandle arm = PhysicsAssembler::spawnRoboticArm(
                    world, bodies, revoluteJoints, Vector2(4.0f, 8.8f), 1.65f, 1.45f
                );
                if (arm.base != nullptr)
                {
                    activeRobotArms.push_back(arm);
                }

                // Brittle destructible crate stack right in reach of the IK arm
                for (int row = 0; row < 3; ++row)
                {
                    bodies.emplace_back(1.2f, Vector2(6.6f, 10.6f - row * 0.92f), OBBCollider(0.45f, 0.45f), 0.0f, 0.15f);
                    bodies.back().setFracturable(true);
                    bodies.back().setFractureImpulseThreshold(7.5f);
                    bodies.back().setFractureShardCount(5);
                    world.addBody(&bodies.back());
                }

                // Center: Suspension Rover driving over a bump into a Sensor-wired blast barrel!
                PhysicsAssembler::spawnSuspensionRover(world, bodies, wheelJoints, Vector2(9.2f, 10.4f), 5.5f, 0.92f);

                // Floor bump ramp
                const PolygonCollider bumpPoly({ Vector2(-1.0f, 0.25f), Vector2(1.0f, 0.25f), Vector2(0.0f, -0.25f) });
                bodies.emplace_back(0.0f, Vector2(12.2f, 11.2f), bumpPoly, 0.0f, 0.2f);
                world.addBody(&bodies.back());

                // Sensor Trigger Pad wired -> Explosive Barrel
                bodies.emplace_back(0.0f, Vector2(14.8f, 10.6f), OBBCollider(0.65f, 0.65f), 0.0f, 0.0f);
                RigidBody* sensorPad = &bodies.back();
                sensorPad->setSensor(true);
                world.addBody(sensorPad);

                bodies.emplace_back(1.6f, Vector2(16.6f, 10.6f), OBBCollider(0.38f, 0.54f), 0.0f, 0.2f);
                RigidBody* barrel = &bodies.back();
                barrel->setExplosive(true); barrel->setFlammable(true);
                barrel->setExplosiveRadius(4.8f); barrel->setExplosiveStrength(32.0f); barrel->setExplosiveFuse(0.1f);
                barrel->setFracturable(true); barrel->setFractureShardCount(6);
                world.addBody(barrel);

                PhysicsWorld::TriggerRule trig;
                trig.eventType = PhysicsWorld::TriggerEventType::SensorEnter;
                trig.actionType = PhysicsWorld::TriggerActionType::DetonateBlast;
                trig.sourceBody = sensorPad;
                trig.targetBody = barrel;
                trig.oneShot = true;
                triggerRules.push_back(trig);
                world.addTriggerRule(&triggerRules.back());

                // Playable Jump Sphere wired to Space!
                bodies.emplace_back(1.4f, Vector2(2.2f, 10.2f), 0.42f, 0.45f);
                RigidBody* playerBall = &bodies.back();
                world.addBody(playerBall);
                PhysicsWorld::TriggerRule jumpRule;
                jumpRule.eventType = PhysicsWorld::TriggerEventType::KeyPressed;
                jumpRule.actionType = PhysicsWorld::TriggerActionType::SpawnImpulse;
                jumpRule.targetBody = playerBall;
                jumpRule.keyCode = 4; // Space
                jumpRule.actionValue = 9.5f;
                triggerRules.push_back(jumpRule);
                world.addTriggerRule(&triggerRules.back());

                // Right: 11-Part Articulated Ragdoll standing above a springboard ledge
                PhysicsAssembler::spawnRagdoll(world, bodies, revoluteJoints, Vector2(17.8f, 5.4f), 0.95f);

                viewState.playModeEnabled = true;
                viewState.armIKFollowCursor = true;
                selectedBody = playerBall;
                setToast("Play-Mode Arena — Move cursor for IK Arm, press Space to Jump!");
            }
            viewState.cameraZoom = (preset == ScenePreset::OrbitalRocketLab) ? 0.72f : 1.0f;
            viewState.cameraCenterWorld = (preset == ScenePreset::OrbitalRocketLab)
                ? Vector2(10.0f, 6.5f)
                : Vector2(10.0f, 6.0f);
            installPreSolveHandler();
            applyWorldBounds();
            applySolverSettings();
            diagnosticTimer = 0.0f;
            recorder.clearReplay();
            recorder.clearTelemetry();
            simAccumulator = 0.0f;
            totalSimSeconds = 0.0f;
            replayPlaybackAccum = 0.0f;
            viewState.isRecordingReplay = false;
            viewState.isReplaying = false;
            viewState.replayPlaying = false;
            viewState.replayFrameCount = 0;
            viewState.replayCursor = 0;
            viewState.replayCurrentTime = 0.0f;
            if (activeTabIndex >= 0 && activeTabIndex < static_cast<int>(workspaceTabs.size()))
            {
                StoredWorkspaceTab& tab = workspaceTabs[static_cast<std::size_t>(activeTabIndex)];
                if (tab.filePath.empty())
                {
                    tab.title = getPresetShortTitle(preset);
                }
                tab.activeSceneIndex = viewState.activeSceneIndex;
                tab.dirty = false;
            }
            syncWindowTitle();
        };

        auto saveActiveTabSnapshot = [&]()
        {
            if (activeTabIndex < 0 || activeTabIndex >= static_cast<int>(workspaceTabs.size()))
            {
                return;
            }
            StoredWorkspaceTab& tab = workspaceTabs[static_cast<std::size_t>(activeTabIndex)];
            tab.serializedJson = SceneSerializer::serializeToJson(world, buildSurfaceTags());
            tab.activeSceneIndex = viewState.activeSceneIndex;
            tab.cameraCenter = viewState.cameraCenterWorld;
            tab.cameraZoom = viewState.cameraZoom;
            tab.paused = viewState.paused;
            tab.timeScale = viewState.timeScale;
            tab.arenaBoundsEnabled = viewState.arenaBoundsEnabled;
        };

        auto switchToWorkspaceTab = [&](int targetIdx)
        {
            if (targetIdx < 0 || targetIdx >= static_cast<int>(workspaceTabs.size()) ||
                targetIdx == activeTabIndex)
            {
                return;
            }
            saveActiveTabSnapshot();
            activeTabIndex = targetIdx;
            const StoredWorkspaceTab& nextTab = workspaceTabs[static_cast<std::size_t>(activeTabIndex)];
            viewState.activeSceneIndex = nextTab.activeSceneIndex;
            viewState.arenaBoundsEnabled = nextTab.arenaBoundsEnabled;
            if (!nextTab.serializedJson.empty())
            {
                restoreFromJsonString(nextTab.serializedJson, "");
            }
            else
            {
                loadPreset(static_cast<ScenePreset>(nextTab.activeSceneIndex));
            }
            viewState.cameraCenterWorld = nextTab.cameraCenter;
            viewState.cameraZoom = nextTab.cameraZoom;
            viewState.paused = nextTab.paused;
            viewState.timeScale = nextTab.timeScale;
            viewState.arenaBoundsEnabled = nextTab.arenaBoundsEnabled;
            applyWorldBounds();
            syncWindowTitle();
            setToast("Workspace: " + nextTab.title);
        };

        auto createNewBlankTab = [&]()
        {
            saveActiveTabSnapshot();
            StoredWorkspaceTab fresh;
            fresh.title = "Blank " + std::to_string(nextBlankTabNumber++);
            fresh.activeSceneIndex = static_cast<int>(ScenePreset::EmptySandbox);
            fresh.paused = false;
            fresh.timeScale = 1.0f;
            fresh.arenaBoundsEnabled = true;
            workspaceTabs.push_back(fresh);
            activeTabIndex = static_cast<int>(workspaceTabs.size()) - 1;
            viewState.paused = false;
            viewState.timeScale = 1.0f;
            viewState.arenaBoundsEnabled = true;
            loadPreset(ScenePreset::EmptySandbox);
            workspaceTabs[static_cast<std::size_t>(activeTabIndex)].title = fresh.title;
            workspaceTabs[static_cast<std::size_t>(activeTabIndex)].filePath.clear();
            workspaceTabs[static_cast<std::size_t>(activeTabIndex)].dirty = false;
            setToast("New Blank Workspace: " + fresh.title);
        };

        auto closeWorkspaceTabAt = [&](int idx)
        {
            if (workspaceTabs.size() <= 1 || idx < 0 || idx >= static_cast<int>(workspaceTabs.size()))
            {
                return;
            }
            if (idx == activeTabIndex)
            {
                const int nextIdx = (idx > 0) ? (idx - 1) : 1;
                const int newActiveAfterErase = (nextIdx > idx) ? (nextIdx - 1) : nextIdx;
                workspaceTabs.erase(workspaceTabs.begin() + idx);
                activeTabIndex = newActiveAfterErase;
                const StoredWorkspaceTab& nextTab = workspaceTabs[static_cast<std::size_t>(activeTabIndex)];
                viewState.activeSceneIndex = nextTab.activeSceneIndex;
                viewState.arenaBoundsEnabled = nextTab.arenaBoundsEnabled;
                if (!nextTab.serializedJson.empty())
                {
                    restoreFromJsonString(nextTab.serializedJson, "");
                }
                else
                {
                    loadPreset(static_cast<ScenePreset>(nextTab.activeSceneIndex));
                }
                viewState.cameraCenterWorld = nextTab.cameraCenter;
                viewState.cameraZoom = nextTab.cameraZoom;
                viewState.paused = nextTab.paused;
                viewState.timeScale = nextTab.timeScale;
                applyWorldBounds();
                syncWindowTitle();
                setToast("Closed tab -> " + nextTab.title);
            }
            else
            {
                workspaceTabs.erase(workspaceTabs.begin() + idx);
                if (idx < activeTabIndex)
                {
                    --activeTabIndex;
                }
            }
        };

        auto saveActiveTabToFile = [&](bool forceSaveAs)
        {
            StoredWorkspaceTab& tab = workspaceTabs[static_cast<std::size_t>(activeTabIndex)];
            std::string targetPath = tab.filePath;
            if (forceSaveAs || targetPath.empty())
            {
                const std::string suggested = tab.filePath.empty() ? "studio_scene.json" : extractFileName(tab.filePath);
                targetPath = FileDialog::saveSceneFile(suggested, renderer.getSDLWindow());
                if (targetPath.empty())
                {
                    return;
                }
            }
            std::string err;
            if (SceneSerializer::saveToFile(targetPath, world, buildSurfaceTags(), &err))
            {
                tab.filePath = targetPath;
                tab.title = extractFileName(targetPath);
                tab.dirty = false;
                setToast("Saved " + tab.title);
            }
            else
            {
                setToast(err.empty() ? "Save failed" : err);
            }
        };

        auto openSceneDialogIntoActiveTab = [&]()
        {
            const std::string pickedPath = FileDialog::openSceneFile(renderer.getSDLWindow());
            if (pickedPath.empty())
            {
                return;
            }
            if (loadSceneFromFile(pickedPath))
            {
                StoredWorkspaceTab& tab = workspaceTabs[static_cast<std::size_t>(activeTabIndex)];
                tab.filePath = pickedPath;
                tab.title = extractFileName(pickedPath);
                tab.dirty = false;
                tab.undoStack.clear();
                tab.redoStack.clear();
            }
        };

        auto pushUndoSnapshotString = [&](const std::string& beforeJson)
        {
            if (beforeJson.empty() || activeTabIndex < 0 || activeTabIndex >= static_cast<int>(workspaceTabs.size()))
            {
                return;
            }
            StoredWorkspaceTab& tab = workspaceTabs[static_cast<std::size_t>(activeTabIndex)];
            if (!tab.undoStack.empty() && tab.undoStack.back() == beforeJson)
            {
                return;
            }
            tab.undoStack.push_back(beforeJson);
            if (tab.undoStack.size() > kMaxUndoSteps)
            {
                tab.undoStack.erase(tab.undoStack.begin());
            }
            tab.redoStack.clear();
            tab.dirty = true;
        };

        auto recordUndoSnapshot = [&]()
        {
            pushUndoSnapshotString(SceneSerializer::serializeToJson(world, buildSurfaceTags()));
        };

        auto performUndo = [&]()
        {
            StoredWorkspaceTab& tab = workspaceTabs[static_cast<std::size_t>(activeTabIndex)];
            if (tab.undoStack.empty())
            {
                setToast("Nothing to undo");
                return;
            }
            const std::string currentJson = SceneSerializer::serializeToJson(world, buildSurfaceTags());
            tab.redoStack.push_back(currentJson);
            if (tab.redoStack.size() > kMaxUndoSteps)
            {
                tab.redoStack.erase(tab.redoStack.begin());
            }
            const std::string targetJson = std::move(tab.undoStack.back());
            tab.undoStack.pop_back();
            restoreFromJsonString(targetJson, "Undo (Ctrl+Z)");
            tab.dirty = true;
        };

        auto performRedo = [&]()
        {
            StoredWorkspaceTab& tab = workspaceTabs[static_cast<std::size_t>(activeTabIndex)];
            if (tab.redoStack.empty())
            {
                setToast("Nothing to redo");
                return;
            }
            const std::string currentJson = SceneSerializer::serializeToJson(world, buildSurfaceTags());
            tab.undoStack.push_back(currentJson);
            if (tab.undoStack.size() > kMaxUndoSteps)
            {
                tab.undoStack.erase(tab.undoStack.begin());
            }
            const std::string targetJson = std::move(tab.redoStack.back());
            tab.redoStack.pop_back();
            restoreFromJsonString(targetJson, "Redo (Ctrl+Y)");
            tab.dirty = true;
        };

        auto captureRigidToClipboard = [&](const RigidBody& src, ClipboardData& dst)
        {
            dst.kind = ClipboardData::Kind::Rigid;
            dst.colliderType = src.getColliderType();
            switch (dst.colliderType)
            {
            case ColliderType::Circle: dst.circleRadius = src.getCollider().getRadius(); break;
            case ColliderType::AABB: dst.aabb = src.getAABBCollider(); break;
            case ColliderType::OBB: dst.obb = src.getOBBCollider(); break;
            case ColliderType::Polygon: dst.poly = src.getPolygonCollider(); break;
            case ColliderType::Capsule: dst.capsule = src.getCapsuleCollider(); break;
            case ColliderType::Compound: dst.compound = src.getCompoundCollider(); break;
            case ColliderType::Chain: dst.chain = src.getChainCollider(); break;
            }
            dst.bodyType = src.isDynamic() ? BodyType::Dynamic : (src.isKinematic() ? BodyType::Kinematic : BodyType::Static);
            dst.mass = src.isDynamic() ? src.getMass() : src.getDynamicMass();
            dst.rotation = src.getRotation();
            dst.restitution = src.getRestitution();
            dst.staticFriction = src.getStaticFriction();
            dst.dynamicFriction = src.getDynamicFriction();
            dst.rollingResistance = src.getMaterial().getRollingResistance();
            dst.linearDamping = src.getLinearDamping();
            dst.angularDamping = src.getAngularDamping();
            dst.isBullet = src.isBullet();
            dst.isSensor = src.isSensor();
            dst.fracturable = src.isFracturable();
            dst.fractureImpulseThreshold = src.getFractureImpulseThreshold();
            dst.fractureShardCount = src.getFractureShardCount();
            dst.maxFractureDepth = src.getMaxFractureDepth();
            dst.sticky = src.isSticky();
            dst.stickyThreshold = src.getStickyThreshold();
            dst.stickyBreakForce = src.getStickyBreakForce();
            dst.stickyBreakTorque = src.getStickyBreakTorque();
            dst.electricCharge = src.getElectricCharge();
            dst.ignitionTemp = src.getIgnitionTemp();
            dst.flammable = src.isFlammable();
            dst.explosive = src.isExplosive();
            dst.explosiveRadius = src.getExplosiveRadius();
            dst.explosiveStrength = src.getExplosiveStrength();
            dst.explosiveFuse = src.getExplosiveFuse();
            dst.soundEnabled = src.isSoundEnabled();
            dst.soundMaterial = src.getSoundMaterial();
            dst.customImpactSoundPath = src.getCustomImpactSoundPath();
            dst.filter = src.getCollisionFilter();
            dst.originalPos = src.getPosition();
            dst.scaleFactor = rigidScaleFactors.contains(&src) ? rigidScaleFactors[&src] : 1.0f;
            dst.conveyorSpeed = conveyorSpeeds.contains(&src) ? conveyorSpeeds[&src] : 0.0f;
            dst.oneWayPlatform = oneWayPlatforms.contains(&src);
            dst.hasThruster = false;
            dst.thrusterForce = viewState.selectedThrusterForce;
            for (const PhysicsWorld::BodyThruster& t : thrusters)
            {
                if (t.body == &src && t.enabled)
                {
                    dst.hasThruster = true;
                    dst.thrusterForce = t.thrustForce;
                    break;
                }
            }
            dst.hasKinematicDriver = false;
            dst.kinematicDriver = PhysicsWorld::KinematicDriver{};
            for (const PhysicsWorld::KinematicDriver& kd : kinematicDrivers)
            {
                if (kd.body == &src && !removedBodies.contains(kd.body))
                {
                    dst.hasKinematicDriver = true;
                    dst.kinematicDriver = kd;
                    break;
                }
            }
        };

        auto spawnRigidFromClipboard = [&](const ClipboardData& src, const Vector2& spawnPos) -> RigidBody*
        {
            if (bodies.size() >= bodies.capacity())
            {
                return nullptr;
            }
            const float spawnMass = (src.bodyType == BodyType::Dynamic) ? std::max(0.1f, src.mass) : 0.0f;
            switch (src.colliderType)
            {
            case ColliderType::AABB: bodies.emplace_back(spawnMass, spawnPos, src.aabb, src.restitution); break;
            case ColliderType::OBB: bodies.emplace_back(spawnMass, spawnPos, src.obb, src.rotation, src.restitution); break;
            case ColliderType::Polygon: bodies.emplace_back(spawnMass, spawnPos, src.poly, src.rotation, src.restitution); break;
            case ColliderType::Capsule: bodies.emplace_back(spawnMass, spawnPos, src.capsule, src.rotation, src.restitution); break;
            case ColliderType::Compound: bodies.emplace_back(spawnMass, spawnPos, src.compound, src.rotation, src.restitution); break;
            case ColliderType::Chain: bodies.emplace_back(spawnMass, spawnPos, src.chain, src.rotation, src.restitution); break;
            case ColliderType::Circle:
            default: bodies.emplace_back(spawnMass, spawnPos, src.circleRadius, src.restitution); break;
            }
            RigidBody& copy = bodies.back();
            copy.getMaterial().setDynamicFriction(0.0f);
            copy.getMaterial().setStaticFriction(src.staticFriction);
            copy.getMaterial().setDynamicFriction(src.dynamicFriction);
            copy.getMaterial().setRollingResistance(src.rollingResistance);
            copy.setLinearDamping(src.linearDamping);
            copy.setAngularDamping(src.angularDamping);
            copy.setBullet(src.isBullet);
            copy.setSensor(src.isSensor);
            copy.setFracturable(src.fracturable);
            copy.setFractureImpulseThreshold(src.fractureImpulseThreshold);
            copy.setFractureShardCount(src.fractureShardCount);
            copy.setMaxFractureDepth(src.maxFractureDepth);
            copy.setSticky(src.sticky);
            copy.setStickyThreshold(src.stickyThreshold);
            copy.setStickyBreakForce(src.stickyBreakForce);
            copy.setStickyBreakTorque(src.stickyBreakTorque);
            copy.setElectricCharge(src.electricCharge);
            copy.setIgnitionTemp(src.ignitionTemp);
            copy.setFlammable(src.flammable);
            copy.setExplosive(src.explosive);
            copy.setExplosiveRadius(src.explosiveRadius);
            copy.setExplosiveStrength(src.explosiveStrength);
            copy.setExplosiveFuse(src.explosiveFuse);
            copy.setSoundEnabled(src.soundEnabled);
            copy.setSoundMaterial(src.soundMaterial);
            copy.setCustomImpactSoundPath(src.customImpactSoundPath);
            copy.setCollisionFilter(src.filter);
            if (src.bodyType == BodyType::Kinematic)
            {
                copy.setBodyType(BodyType::Kinematic);
            }
            world.addBody(&copy);
            rigidScaleFactors[&copy] = src.scaleFactor;
            if (std::fabs(src.conveyorSpeed) > 1e-4f)
            {
                conveyorSpeeds[&copy] = src.conveyorSpeed;
            }
            if (src.oneWayPlatform)
            {
                oneWayPlatforms.insert(&copy);
            }
            if (src.hasThruster && !copy.isStatic() && thrusters.size() < thrusters.capacity())
            {
                const float localOffsetY = (copy.getColliderType() == ColliderType::Circle)
                    ? copy.getCollider().getRadius()
                    : 0.45f;
                thrusters.push_back(PhysicsWorld::BodyThruster{
                    &copy,
                    Vector2(0.0f, localOffsetY),
                    Vector2(0.0f, -1.0f),
                    src.thrusterForce,
                    true
                });
                world.addThruster(&thrusters.back());
            }
            if (src.hasKinematicDriver &&
                copy.isKinematic() &&
                kinematicDrivers.size() < kinematicDrivers.capacity())
            {
                PhysicsWorld::KinematicDriver cloned = src.kinematicDriver;
                cloned.body = &copy;
                const Vector2 delta = spawnPos - src.originalPos;
                for (Vector2& wp : cloned.waypoints)
                {
                    wp += delta;
                }
                cloned.orbitCenter += delta;
                kinematicDrivers.push_back(cloned);
                world.addKinematicDriver(&kinematicDrivers.back());
            }
            return &copy;
        };

        auto copySelectionToClipboard = [&]() -> bool
        {
            if (selectedBody != nullptr && !removedBodies.contains(selectedBody))
            {
                captureRigidToClipboard(*selectedBody, clipboard);
                clipboardPasteCount = 0;
                setToast("Copied RigidBody (Ctrl+V to paste)");
                return true;
            }
            if (selectedSoftBody != nullptr && !removedSoftBodies.contains(selectedSoftBody))
            {
                clipboard.kind = ClipboardData::Kind::Soft;
                clipboard.softBody = *selectedSoftBody;
                clipboard.softAngleDeg = softBodyAnglesDeg.contains(selectedSoftBody) ? softBodyAnglesDeg[selectedSoftBody] : 0.0f;
                clipboard.softScale = softBodyScales.contains(selectedSoftBody) ? softBodyScales[selectedSoftBody] : 1.0f;
                clipboard.softCenter = selectedSoftBody->getCenterOfMass();
                clipboardPasteCount = 0;
                setToast("Copied SoftBody (Ctrl+V to paste)");
                return true;
            }
            setToast("Nothing selected to copy");
            return false;
        };

        auto pasteClipboardAt = [&](const Vector2& cursorWorld, bool cursorOverCanvas)
        {
            if (clipboard.kind == ClipboardData::Kind::None)
            {
                setToast("Clipboard is empty");
                return;
            }
            ++clipboardPasteCount;
            const Vector2 stepOffset(0.75f * static_cast<float>(clipboardPasteCount), -0.75f * static_cast<float>(clipboardPasteCount));

            if (clipboard.kind == ClipboardData::Kind::Rigid)
            {
                recordUndoSnapshot();
                const Vector2 pos = cursorOverCanvas ? cursorWorld : (clipboard.originalPos + stepOffset);
                if (RigidBody* pasted = spawnRigidFromClipboard(clipboard, pos))
                {
                    selectedSoftBody = nullptr;
                    selectedBody = pasted;
                    setToast("Pasted RigidBody");
                }
            }
            else if (clipboard.kind == ClipboardData::Kind::Soft && softBodies.size() < softBodies.capacity())
            {
                recordUndoSnapshot();
                softBodies.push_back(clipboard.softBody);
                SoftBody& copy = softBodies.back();
                const Vector2 targetCenter = cursorOverCanvas ? cursorWorld : (clipboard.softCenter + stepOffset);
                copy.translate(targetCenter - copy.getCenterOfMass());
                world.addSoftBody(&copy);
                softBodyAnglesDeg[&copy] = clipboard.softAngleDeg;
                softBodyScales[&copy] = clipboard.softScale;
                selectedBody = nullptr;
                selectedSoftBody = &copy;
                setToast("Pasted SoftBody");
            }
        };

        auto duplicateSelection = [&]()
        {
            if (selectedBody != nullptr && !removedBodies.contains(selectedBody))
            {
                recordUndoSnapshot();
                ClipboardData temp;
                captureRigidToClipboard(*selectedBody, temp);
                if (RigidBody* dup = spawnRigidFromClipboard(temp, temp.originalPos + Vector2(0.75f, -0.75f)))
                {
                    selectedSoftBody = nullptr;
                    selectedBody = dup;
                    setToast("Duplicated RigidBody (Shift+D)");
                }
            }
            else if (selectedSoftBody != nullptr && !removedSoftBodies.contains(selectedSoftBody) &&
                     softBodies.size() < softBodies.capacity())
            {
                recordUndoSnapshot();
                const float ang = softBodyAnglesDeg.contains(selectedSoftBody) ? softBodyAnglesDeg[selectedSoftBody] : 0.0f;
                const float sc = softBodyScales.contains(selectedSoftBody) ? softBodyScales[selectedSoftBody] : 1.0f;
                softBodies.push_back(*selectedSoftBody);
                SoftBody& copy = softBodies.back();
                copy.translate(Vector2(0.85f, -0.85f));
                world.addSoftBody(&copy);
                softBodyAnglesDeg[&copy] = ang;
                softBodyScales[&copy] = sc;
                selectedBody = nullptr;
                selectedSoftBody = &copy;
                setToast("Duplicated SoftBody (Shift+D)");
            }
        };

        auto deleteBody = [&](RigidBody* target)
        {
            if (target == nullptr)
            {
                return;
            }
            if (recorder.isRecording())
            {
                recorder.stopRecording();
                viewState.isRecordingReplay = false;
            }
            if (dragJoint && dragJoint->getBodyB() == target)
            {
                releaseDrag();
            }
            if (pendingJointBodyA == target)
            {
                pendingJointBodyA = nullptr;
            }
            conveyorSpeeds.erase(target);
            oneWayPlatforms.erase(target);
            rigidScaleFactors.erase(target);
            world.removeBody(target);
            removedBodies.insert(target);
            if (selectedBody == target)
            {
                selectedBody = nullptr;
            }
        };

        auto deleteSoftBody = [&](SoftBody* target)
        {
            if (target == nullptr)
            {
                return;
            }
            world.removeSoftBody(target);
            removedSoftBodies.insert(target);
            softBodyAnglesDeg.erase(target);
            softBodyScales.erase(target);
            if (selectedSoftBody == target)
            {
                selectedSoftBody = nullptr;
            }
        };

        auto cleanupFracturedResults = [&](const std::vector<PhysicsWorld::FractureResult>& results)
        {
            for (const PhysicsWorld::FractureResult& res : results)
            {
                if (res.parentBody == nullptr)
                {
                    continue;
                }
                if (dragJoint && dragJoint->getBodyB() == res.parentBody)
                {
                    releaseDrag();
                }
                if (pendingJointBodyA == res.parentBody)
                {
                    pendingJointBodyA = nullptr;
                }
                conveyorSpeeds.erase(res.parentBody);
                oneWayPlatforms.erase(res.parentBody);
                rigidScaleFactors.erase(res.parentBody);
                removedBodies.insert(res.parentBody);
                if (selectedBody == res.parentBody)
                {
                    selectRigid(res.shards.empty() ? nullptr : res.shards[0]);
                }
            }
        };

        SoundEngine soundEngine;
        const bool audioReady = soundEngine.init();
        std::vector<AcousticRippleFX> acousticRipples;
        acousticRipples.reserve(48);
        auto emitAcousticRipple = [&](const Vector2& wp, float radius, float duration, SDL_Color col)
        {
            if (!viewState.showSoundRipples)
            {
                return;
            }
            if (acousticRipples.size() >= 40)
            {
                acousticRipples.erase(acousticRipples.begin());
            }
            acousticRipples.push_back(AcousticRippleFX{ wp, 0.0f, duration, radius, col });
        };
        std::unordered_map<const PhysicsWorld::PortalPair*, float> prevPortalFlash;
        std::unordered_map<const PhysicsWorld::TriggerRule*, float> prevTriggerFlash;

        auto sampleLocalTimeScale = [&](const Vector2& wp) -> float
        {
            float scale = viewState.timeScale;
            for (const PhysicsWorld::TimeZone* tz : world.getTimeZones())
            {
                if (tz != nullptr && tz->enabled &&
                    wp.x >= tz->bounds.min.x && wp.x <= tz->bounds.max.x &&
                    wp.y >= tz->bounds.min.y && wp.y <= tz->bounds.max.y)
                {
                    scale *= std::clamp(tz->timeScale, 0.1f, 3.0f);
                }
            }
            return std::clamp(scale, 0.28f, 1.85f);
        };

        auto makeSpatialParams = [&](const Vector2& wp, float baseVol, float basePitch, SoundMaterial mat = SoundMaterial::Default) -> SoundPlayParams
        {
            SoundPlayParams p;
            const Vector2 sp = renderer.worldToScreen(wp);
            const float winW = std::max(1.0f, static_cast<float>(renderer.getWindowWidth()));
            const float normX = (sp.x / winW) * 2.0f - 1.0f;
            p.pan = std::clamp(normX, -0.92f, 0.92f);

            const float zoomAtten = std::clamp(0.45f + viewState.cameraZoom * 0.42f, 0.35f, 1.15f);
            p.volume = std::clamp(baseVol * zoomAtten, 0.0f, 1.25f);
            p.pitch = std::clamp(basePitch * sampleLocalTimeScale(wp), 0.28f, 2.2f);
            p.material = mat;
            return p;
        };

        auto autoImpactMaterial = [](const RigidBody* a, const RigidBody* b) -> SoundMaterial
        {
            const bool anyFragile = (a && a->isFracturable()) || (b && b->isFracturable());
            if (anyFragile) return SoundMaterial::Glass;
            const float maxDynMass = std::max(
                (a && a->isDynamic()) ? a->getMass() : 0.0f,
                (b && b->isDynamic()) ? b->getMass() : 0.0f
            );
            if (maxDynMass >= 5.5f) return SoundMaterial::Heavy;
            const bool anyBox = (a && (a->getColliderType() == ColliderType::OBB || a->getColliderType() == ColliderType::Compound)) ||
                                (b && (b->getColliderType() == ColliderType::OBB || b->getColliderType() == ColliderType::Compound));
            if (anyBox) return SoundMaterial::Metal;
            return SoundMaterial::Default;
        };

        auto flushPendingFractures = [&]()
        {
            std::vector<PhysicsWorld::FractureResult> fractured;
            if (world.processPendingFractures(bodies, &fractured) > 0)
            {
                if (!fractured.empty() && fractured[0].parentBody != nullptr)
                {
                    const Vector2 fp = fractured[0].parentBody->getPosition();
                    soundEngine.play(
                        SoundEvent::Shatter,
                        makeSpatialParams(fp, 0.85f, 1.0f)
                    );
                    emitAcousticRipple(fp, 2.8f, 0.48f, SDL_Color{ 138, 224, 255, 255 });
                }
                cleanupFracturedResults(fractured);
                setToast("Shattered into Voronoi shards!");
            }
        };

        auto commitTerrainSketchPolyline = [&]() -> bool
        {
            if (terrainSketchPoints.size() < 2 || bodies.size() >= bodies.capacity())
            {
                terrainSketchPoints.clear();
                isSketchingFreehand = false;
                return false;
            }

            Vector2 center(0.0f, 0.0f);
            for (const Vector2& pt : terrainSketchPoints)
            {
                center += pt;
            }
            center = center * (1.0f / static_cast<float>(terrainSketchPoints.size()));

            std::vector<Vector2> localVerts;
            localVerts.reserve(terrainSketchPoints.size());
            for (const Vector2& pt : terrainSketchPoints)
            {
                localVerts.push_back(pt - center);
            }

            recordUndoSnapshot();
            ChainCollider chain(
                localVerts,
                viewState.sketchClosedLoop,
                viewState.sketchOneSided,
                viewState.sketchEdgeRadius
            );
            bodies.emplace_back(0.0f, center, chain, 0.0f, 0.25f);
            applySafeFriction(bodies.back(), 0.55f);
            world.addBody(&bodies.back());
            selectRigid(&bodies.back());
            terrainSketchPoints.clear();
            isSketchingFreehand = false;
            setToast("Created Terrain Chain (" + std::to_string(localVerts.size()) + " pts)");
            return true;
        };

        loadPreset(ScenePreset::EmptySandbox);
        StudioSettings studioSettings;
        if (studioSettings.loadFromFile("settings.json"))
        {
            studioSettings.applyTo(viewState);
            applySolverSettings();
            syncWindowTitle();
        }
        viewState.audioDeviceAvailable = audioReady;
        auto syncSoundSettings = [&]()
        {
            soundEngine.setEnabled(viewState.audioEnabled);
            soundEngine.setMasterVolume(viewState.masterVolume);
            for (std::size_t i = 0; i < SoundEngine::kEventCount; ++i)
            {
                soundEngine.setEventMuted(static_cast<SoundEvent>(i), viewState.audioEventMuted[i]);
            }
        };
        syncSoundSettings();
        for (std::size_t i = 0; i < SoundEngine::kEventCount; ++i)
        {
            if (!viewState.audioCustomPaths[i].empty())
            {
                std::string loadErr;
                if (!soundEngine.loadCustomEventSound(static_cast<SoundEvent>(i), viewState.audioCustomPaths[i], &loadErr))
                {
                    viewState.audioCustomPaths[i].clear();
                }
            }
        }
        StudioSettings lastSavedSettings;
        lastSavedSettings.captureFrom(viewState);
        printControls();

        Uint64 previousTime = SDL_GetPerformanceCounter();
        float smoothedFps = 60.0f;
        bool running = true;
        bool pendingScreenshotCapture = false;
        int captureCounter = 1;
        SDL_Event event;

        while (running)
        {
            while (SDL_PollEvent(&event))
            {
                const bool paletteWasOpen = editorUI.isCommandPaletteOpen();
                const bool pieWasOpen = editorUI.isRadialPieOpen();
                editorUI.handleEvent(event);

                if (event.type == SDL_QUIT)
                {
                    running = false;
                }
                else if ((paletteWasOpen || editorUI.isCommandPaletteOpen() ||
                          pieWasOpen || editorUI.isRadialPieOpen()) &&
                         (event.type == SDL_KEYDOWN ||
                          event.type == SDL_KEYUP ||
                          event.type == SDL_TEXTINPUT ||
                          event.type == SDL_MOUSEWHEEL ||
                          event.type == SDL_MOUSEBUTTONDOWN))
                {
                    continue;
                }
                else if (event.type == SDL_KEYDOWN)
                {
                    switch (event.key.keysym.sym)
                    {
                    case SDLK_0:
                        if ((event.key.keysym.mod & KMOD_CTRL) != 0)
                        {
                            loadPreset(ScenePreset::RoboticsArenaLab);
                        }
                        else
                        {
                            loadPreset(ScenePreset::EmptySandbox);
                        }
                        break;
                    case SDLK_BACKQUOTE:
                        loadPreset(ScenePreset::EmptySandbox);
                        break;
                    case SDLK_F1:
                        loadPreset(ScenePreset::MixedSandbox);
                        break;
                    case SDLK_F2:
                        loadPreset(ScenePreset::HighSpeedCCD);
                        break;
                    case SDLK_F3:
                        loadPreset(ScenePreset::PyramidStacking);
                        break;
                    case SDLK_F4:
                        loadPreset(ScenePreset::JointsShowcase);
                        break;
                    case SDLK_F5:
                        loadPreset(ScenePreset::CompoundAndSoft);
                        break;
                    case SDLK_F6:
                        loadPreset(ScenePreset::FluidAndRocketLab);
                        break;
                    case SDLK_F7:
                        loadPreset(ScenePreset::OrbitalRocketLab);
                        break;
                    case SDLK_8:
                        if ((event.key.keysym.mod & KMOD_CTRL) != 0)
                        {
                            loadPreset(ScenePreset::FluidChemistryLab);
                        }
                        break;
                    case SDLK_9:
                        if ((event.key.keysym.mod & KMOD_CTRL) != 0)
                        {
                            loadPreset(ScenePreset::PortalsAndEMLab);
                        }
                        break;
                    case SDLK_F8:
                        if (!recorder.isRecording())
                        {
                            recorder.startRecording(world, buildSurfaceTags());
                            totalSimSeconds = 0.0f;
                            viewState.isReplaying = false;
                            viewState.replayPlaying = false;
                            setToast("Recording Replay (F8 to Stop)");
                        }
                        else
                        {
                            recorder.stopRecording();
                            viewState.replayCursor =
                                recorder.getFrameCount() > 0 ? (recorder.getFrameCount() - 1) : 0;
                            setToast("Replay captured");
                        }
                        break;
                    case SDLK_F9:
                        sceneSnapshotJson = SceneSerializer::serializeToJson(world, buildSurfaceTags());
                        viewState.hasSnapshot = true;
                        setToast("Snapshot saved (F9)");
                        break;
                    case SDLK_F10:
                        if (!sceneSnapshotJson.empty())
                        {
                            restoreFromJsonString(sceneSnapshotJson, "Rewound to snapshot (F10)");
                        }
                        break;
                    case SDLK_HOME:
                        if ((event.key.keysym.mod & KMOD_SHIFT) != 0)
                        {
                            viewState.cameraZoom = 1.0f;
                            viewState.cameraCenterWorld = Vector2(10.0f, 6.0f);
                            setToast("Reset Camera View");
                        }
                        else
                        {
                            frameAllObjects();
                        }
                        break;
                    case SDLK_PERIOD:
                    case SDLK_KP_PERIOD:
                        frameSelectedObject();
                        break;
                    case SDLK_F11:
                        renderer.setFullscreen(!renderer.isFullscreen());
                        break;
                    case SDLK_F12:
                        pendingScreenshotCapture = true;
                        break;
                    case SDLK_TAB:
                    {
                        const int nextIdx =
                            (viewState.activeSceneIndex + 1) %
                            static_cast<int>(ScenePreset::Count);
                        loadPreset(static_cast<ScenePreset>(nextIdx));
                        break;
                    }
                    case SDLK_SPACE:
                        if (!viewState.playModeEnabled)
                        {
                            viewState.paused = !viewState.paused;
                            syncWindowTitle();
                        }
                        break;
                    case SDLK_n:
                        if ((event.key.keysym.mod & KMOD_CTRL) != 0)
                        {
                            createNewBlankTab();
                        }
                        else
                        {
                            viewState.sidebarCollapsed = !viewState.sidebarCollapsed;
                        }
                        break;
                    case SDLK_o:
                        if ((event.key.keysym.mod & KMOD_CTRL) != 0)
                        {
                            openSceneDialogIntoActiveTab();
                        }
                        break;
                    case SDLK_RIGHT:
                        if (viewState.paused)
                        {
                            world.update(1.0f / 60.0f);
                        }
                        break;
                    case SDLK_w:
                        viewState.activeTool = WorkbenchTool::Drag;
                        setToast("Select / Drag Tool (W)");
                        break;
                    case SDLK_p:
                        if ((event.key.keysym.mod & KMOD_CTRL) != 0)
                        {
                            viewState.showPrefabShelf = !viewState.showPrefabShelf;
                            setToast(viewState.showPrefabShelf ? "Prefab Shelf Opened (Ctrl+P)" : "Prefab Shelf Closed");
                        }
                        else
                        {
                            viewState.activeTool = WorkbenchTool::SketchTerrain;
                            setToast("Terrain Sketch Tool (P)");
                        }
                        break;
                    case SDLK_SLASH:
                        viewState.activeTool = WorkbenchTool::Slice;
                        setToast("Slicer Blade Tool (/)");
                        break;
                    case SDLK_u:
                        viewState.activeTool = WorkbenchTool::PourFluid;
                        setToast("Pour Fluid / Sand Tool (U)");
                        break;
                    case SDLK_g:
                        if ((event.key.keysym.mod & KMOD_ALT) != 0)
                        {
                            viewState.snapToGrid = !viewState.snapToGrid;
                            setToast(viewState.snapToGrid ? "Snap-to-Grid: ON (0.5m / 15d)" : "Snap-to-Grid: OFF");
                        }
                        else
                        {
                            viewState.activeTool = WorkbenchTool::Move;
                            setToast("Move Tool (G)");
                        }
                        break;
                    case SDLK_r:
                        if ((event.key.keysym.mod & KMOD_SHIFT) != 0)
                        {
                            loadPreset(static_cast<ScenePreset>(viewState.activeSceneIndex));
                        }
                        else
                        {
                            viewState.activeTool = WorkbenchTool::Rotate;
                            setToast("Rotate Tool (R)");
                        }
                        break;
                    case SDLK_t:
                        if ((event.key.keysym.mod & KMOD_SHIFT) != 0)
                        {
                            viewState.ccdEnabled = !viewState.ccdEnabled;
                            applySolverSettings();
                            syncWindowTitle();
                            setToast(viewState.ccdEnabled ? "CCD Enabled" : "CCD Disabled");
                        }
                        else
                        {
                            viewState.leftToolbarCollapsed = !viewState.leftToolbarCollapsed;
                        }
                        break;
                    case SDLK_f:
                    {
                        int mx = 0;
                        int my = 0;
                        SDL_GetMouseState(&mx, &my);
                        recordUndoSnapshot();
                        fireProjectileToward(
                            world,
                            bodies,
                            renderer.screenToWorld(mx, my)
                        );
                        break;
                    }
                    case SDLK_b:
                        viewState.drawBroadPhaseAABBs = !viewState.drawBroadPhaseAABBs;
                        break;
                    case SDLK_v:
                        if ((event.key.keysym.mod & KMOD_CTRL) != 0)
                        {
                            int mx = 0;
                            int my = 0;
                            SDL_GetMouseState(&mx, &my);
                            pasteClipboardAt(renderer.screenToWorld(mx, my), !editorUI.isPointerOverUI(mx, my));
                        }
                        else
                        {
                            viewState.drawVelocityVectors = !viewState.drawVelocityVectors;
                        }
                        break;
                    case SDLK_c:
                        if ((event.key.keysym.mod & KMOD_CTRL) != 0)
                        {
                            copySelectionToClipboard();
                        }
                        else
                        {
                            viewState.drawCenterMarkers = !viewState.drawCenterMarkers;
                        }
                        break;
                    case SDLK_d:
                        if ((event.key.keysym.mod & KMOD_SHIFT) != 0)
                        {
                            duplicateSelection();
                        }
                        break;
                    case SDLK_z:
                        if ((event.key.keysym.mod & KMOD_CTRL) != 0)
                        {
                            if ((event.key.keysym.mod & KMOD_SHIFT) != 0)
                            {
                                performRedo();
                            }
                            else
                            {
                                performUndo();
                            }
                        }
                        break;
                    case SDLK_y:
                        if ((event.key.keysym.mod & KMOD_CTRL) != 0)
                        {
                            performRedo();
                        }
                        break;
                    case SDLK_x:
                        if (selectedBody != nullptr || selectedSoftBody != nullptr)
                        {
                            if ((event.key.keysym.mod & KMOD_CTRL) != 0)
                            {
                                copySelectionToClipboard();
                            }
                            recordUndoSnapshot();
                            if (selectedBody != nullptr)
                            {
                                deleteBody(selectedBody);
                                setToast((event.key.keysym.mod & KMOD_CTRL) != 0 ? "Cut body" : "Deleted body (X)");
                            }
                            else
                            {
                                deleteSoftBody(selectedSoftBody);
                                setToast((event.key.keysym.mod & KMOD_CTRL) != 0 ? "Cut soft body" : "Deleted soft body (X)");
                            }
                        }
                        break;
                    case SDLK_s:
                        if ((event.key.keysym.mod & KMOD_CTRL) != 0)
                        {
                            saveActiveTabToFile((event.key.keysym.mod & KMOD_SHIFT) != 0);
                        }
                        else if ((event.key.keysym.mod & KMOD_ALT) != 0)
                        {
                            viewState.highlightSleepingBodies = !viewState.highlightSleepingBodies;
                        }
                        else
                        {
                            viewState.activeTool = WorkbenchTool::Scale;
                            setToast("Scale Tool (S)");
                        }
                        break;
                    case SDLK_k:
                        viewState.drawContacts = !viewState.drawContacts;
                        break;
                    case SDLK_l:
                        if ((event.key.keysym.mod & KMOD_CTRL) != 0)
                        {
                            openSceneDialogIntoActiveTab();
                        }
                        else
                        {
                            viewState.raycastLaserEnabled = !viewState.raycastLaserEnabled;
                        }
                        break;
                    case SDLK_1:
                        viewState.spawn.shape = SpawnPresetShape::Circle;
                        break;
                    case SDLK_2:
                        viewState.spawn.shape = SpawnPresetShape::BoxOBB;
                        break;
                    case SDLK_3:
                        viewState.spawn.shape = SpawnPresetShape::Polygon;
                        break;
                    case SDLK_4:
                        viewState.spawn.shape = SpawnPresetShape::Capsule;
                        break;
                    case SDLK_5:
                        viewState.spawn.shape = SpawnPresetShape::CompoundL;
                        break;
                    case SDLK_q:
                    case SDLK_e:
                    {
                        const float stepDeg = ((event.key.keysym.mod & KMOD_SHIFT) != 0 ? 15.0f : 5.0f) *
                                              (event.key.keysym.sym == SDLK_q ? -1.0f : 1.0f);
                        if (selectedBody != nullptr)
                        {
                            recordUndoSnapshot();
                            applyRigidRotation(*selectedBody, selectedBody->getRotation() + stepDeg * kDegToRad);
                        }
                        else if (selectedSoftBody != nullptr)
                        {
                            recordUndoSnapshot();
                            selectedSoftBody->rotateAround(selectedSoftBody->getCenterOfMass(), stepDeg * kDegToRad);
                            softBodyAnglesDeg[selectedSoftBody] = wrapDegrees(
                                (softBodyAnglesDeg.contains(selectedSoftBody) ? softBodyAnglesDeg[selectedSoftBody] : 0.0f) + stepDeg
                            );
                        }
                        break;
                    }
                    case SDLK_LEFTBRACKET:
                    case SDLK_RIGHTBRACKET:
                    {
                        const float factor = (event.key.keysym.sym == SDLK_LEFTBRACKET) ? 0.90f : 1.10f;
                        if (selectedBody != nullptr)
                        {
                            recordUndoSnapshot();
                            const float cur = rigidScaleFactors.contains(selectedBody) ? rigidScaleFactors[selectedBody] : 1.0f;
                            applyRigidScaleFactor(*selectedBody, cur * factor);
                        }
                        else if (selectedSoftBody != nullptr)
                        {
                            recordUndoSnapshot();
                            const float cur = softBodyScales.contains(selectedSoftBody) ? softBodyScales[selectedSoftBody] : 1.0f;
                            const float next = std::clamp(cur * factor, 0.35f, 2.50f);
                            const float ratio = next / std::max(0.05f, cur);
                            selectedSoftBody->scaleAround(selectedSoftBody->getCenterOfMass(), ratio);
                            softBodyScales[selectedSoftBody] = next;
                        }
                        break;
                    }
                    case SDLK_DELETE:
                    case SDLK_BACKSPACE:
                        if (selectedBody != nullptr)
                        {
                            recordUndoSnapshot();
                            deleteBody(selectedBody);
                            setToast("Deleted body");
                        }
                        else if (selectedSoftBody != nullptr)
                        {
                            recordUndoSnapshot();
                            deleteSoftBody(selectedSoftBody);
                            setToast("Deleted soft body");
                        }
                        break;
                    case SDLK_RETURN:
                    case SDLK_KP_ENTER:
                        if (viewState.activeTool == WorkbenchTool::SketchTerrain &&
                            terrainSketchPoints.size() >= 2)
                        {
                            commitTerrainSketchPolyline();
                        }
                        break;
                    case SDLK_ESCAPE:
                        pendingJointBodyA = nullptr;
                        viewState.pendingPrefab = PrefabPlacementType::None;
                        terrainSketchPoints.clear();
                        isSketchingFreehand = false;
                        isSlicingBlade = false;
                        isAimingLaunch = false;
                        isMeasuringRay = false;
                        break;
                    default:
                        break;
                    }
                }
                else if (event.type == SDL_MOUSEWHEEL)
                {
                    int mx = 0;
                    int my = 0;
                    SDL_GetMouseState(&mx, &my);
                    if (!editorUI.isPointerOverUI(mx, my) && event.wheel.y != 0)
                    {
                        syncCanvasLayout();
                        const Vector2 beforeWorld = renderer.screenToWorld(mx, my);
                        viewState.cameraZoom = std::clamp(
                            viewState.cameraZoom * std::pow(1.12f, static_cast<float>(event.wheel.y)),
                            0.25f,
                            4.0f
                        );
                        syncCanvasLayout();
                        const Vector2 afterWorld = renderer.screenToWorld(mx, my);
                        viewState.cameraCenterWorld += (beforeWorld - afterWorld);
                        syncCanvasLayout();
                    }
                }
                else if (event.type == SDL_MOUSEBUTTONDOWN)
                {
                    if (editorUI.isPointerOverUI(event.button.x, event.button.y))
                    {
                        continue;
                    }

                    const bool altPressed = (SDL_GetModState() & KMOD_ALT) != 0;
                    if (event.button.button == SDL_BUTTON_MIDDLE ||
                        (event.button.button == SDL_BUTTON_LEFT && altPressed))
                    {
                        isPanningCamera = true;
                        lastPanMouseX = event.button.x;
                        lastPanMouseY = event.button.y;
                        continue;
                    }

                    const Vector2 worldPos = renderer.screenToWorld(
                        event.button.x,
                        event.button.y
                    );

                    if (viewState.pendingPrefab != PrefabPlacementType::None)
                    {
                        if (event.button.button == SDL_BUTTON_RIGHT)
                        {
                            viewState.pendingPrefab = PrefabPlacementType::None;
                            setToast("Cancelled prefab placement");
                            continue;
                        }
                        if (event.button.button == SDL_BUTTON_LEFT)
                        {
                            recordUndoSnapshot();
                            const float sc = std::clamp(viewState.spawn.scale, 0.5f, 1.8f);
                            switch (viewState.pendingPrefab)
                            {
                            case PrefabPlacementType::SoftRing:
                                if (softBodies.size() < softBodies.capacity())
                                {
                                    softBodies.push_back(SoftBody::makeSquishyRing(
                                        worldPos,
                                        0.85f * sc,
                                        14,
                                        std::max(0.5f, viewState.spawn.mass),
                                        1.05f,
                                        0.88f,
                                        0.82f,
                                        0.06f
                                    ));
                                    softBodies.back().setRestitution(viewState.spawn.restitution);
                                    if (viewState.spawn.tearableSoft)
                                    {
                                        softBodies.back().setTearable(true);
                                        softBodies.back().setMaxStretchRatio(2.0f);
                                    }
                                    world.addSoftBody(&softBodies.back());
                                    selectSoft(&softBodies.back());
                                    softBodyAnglesDeg[selectedSoftBody] = 0.0f;
                                    softBodyScales[selectedSoftBody] = 1.0f;
                                    setToast("Placed Soft Ring");
                                }
                                break;
                            case PrefabPlacementType::ClothSheet:
                                if (softBodies.size() < softBodies.capacity())
                                {
                                    const Vector2 topLeft(worldPos.x - 0.5f * 9.0f * 0.52f * sc, worldPos.y);
                                    softBodies.push_back(SoftBody::makeClothGrid(
                                        topLeft,
                                        4,
                                        10,
                                        0.52f * sc,
                                        0.38f * sc,
                                        3.6f,
                                        true,
                                        0.06f,
                                        0.96f
                                    ));
                                    if (std::fabs(viewState.spawn.angleDeg) > 1e-3f)
                                    {
                                        softBodies.back().rotateAround(worldPos, viewState.spawn.angleDeg * kDegToRad);
                                    }
                                    softBodies.back().setRestitution(0.12f);
                                    softBodies.back().setFriction(0.65f);
                                    if (viewState.spawn.tearableSoft)
                                    {
                                        softBodies.back().setTearable(true);
                                        softBodies.back().setMaxStretchRatio(2.0f);
                                    }
                                    world.addSoftBody(&softBodies.back());
                                    selectSoft(&softBodies.back());
                                    softBodyAnglesDeg[selectedSoftBody] = viewState.spawn.angleDeg;
                                    softBodyScales[selectedSoftBody] = sc;
                                    setToast("Placed Cloth Sheet");
                                }
                                break;
                            case PrefabPlacementType::Rope:
                                if (softBodies.size() < softBodies.capacity())
                                {
                                    softBodies.push_back(SoftBody::makeRope(
                                        worldPos - Vector2(1.8f * sc, 0.0f),
                                        worldPos + Vector2(1.8f * sc, 0.0f),
                                        10,
                                        1.2f,
                                        true,
                                        false,
                                        0.06f,
                                        0.98f
                                    ));
                                    if (std::fabs(viewState.spawn.angleDeg) > 1e-3f)
                                    {
                                        softBodies.back().rotateAround(worldPos, viewState.spawn.angleDeg * kDegToRad);
                                    }
                                    if (viewState.spawn.tearableSoft)
                                    {
                                        softBodies.back().setTearable(true);
                                        softBodies.back().setMaxStretchRatio(2.0f);
                                    }
                                    world.addSoftBody(&softBodies.back());
                                    selectSoft(&softBodies.back());
                                    softBodyAnglesDeg[selectedSoftBody] = viewState.spawn.angleDeg;
                                    softBodyScales[selectedSoftBody] = sc;
                                    setToast("Placed Hanging Rope");
                                }
                                break;
                            case PrefabPlacementType::CrateTower:
                            {
                                SpawnConfig crateCfg = viewState.spawn;
                                crateCfg.shape = SpawnPresetShape::BoxOBB;
                                crateCfg.bodyType = BodyType::Dynamic;
                                for (int i = 0; i < 4; ++i)
                                {
                                    selectRigid(spawnConfiguredBody(
                                        world,
                                        bodies,
                                        crateCfg,
                                        Vector2(worldPos.x, worldPos.y - static_cast<float>(i) * (0.75f * crateCfg.scale))
                                    ));
                                }
                                setToast("Placed Crate Tower");
                                break;
                            }
                            case PrefabPlacementType::TerrainBowl:
                                if (bodies.size() < bodies.capacity())
                                {
                                    const ChainCollider bowl = ChainCollider::makeArc(
                                        Vector2(0.0f, 0.0f),
                                        4.2f * sc,
                                        3.14159265f,
                                        0.0f,
                                        18,
                                        false,
                                        0.03f
                                    );
                                    bodies.emplace_back(0.0f, worldPos, bowl, viewState.spawn.angleDeg * kDegToRad, 0.25f);
                                    applySafeFriction(bodies.back(), 0.2f);
                                    world.addBody(&bodies.back());
                                    selectRigid(&bodies.back());
                                    setToast("Placed Terrain Bowl");
                                }
                                break;
                            case PrefabPlacementType::ConveyorBelt:
                                if (bodies.size() < bodies.capacity())
                                {
                                    bodies.emplace_back(0.0f, worldPos, OBBCollider(3.0f * sc, 0.25f), viewState.spawn.angleDeg * kDegToRad, 0.1f);
                                    applySafeFriction(bodies.back(), 0.9f);
                                    world.addBody(&bodies.back());
                                    conveyorSpeeds[&bodies.back()] = 3.5f;
                                    selectRigid(&bodies.back());
                                    setToast("Placed Conveyor Belt (3.5 m/s)");
                                }
                                break;
                            case PrefabPlacementType::OneWayPlatform:
                                if (bodies.size() < bodies.capacity())
                                {
                                    bodies.emplace_back(0.0f, worldPos, OBBCollider(2.6f * sc, 0.2f), viewState.spawn.angleDeg * kDegToRad, 0.15f);
                                    applySafeFriction(bodies.back(), 0.6f);
                                    world.addBody(&bodies.back());
                                    oneWayPlatforms.insert(&bodies.back());
                                    selectRigid(&bodies.back());
                                    setToast("Placed One-Way Platform");
                                }
                                break;
                            case PrefabPlacementType::PlanetWell:
                                if (bodies.size() < bodies.capacity() &&
                                    gravityWells.size() < gravityWells.capacity())
                                {
                                    const float planetR = 2.0f * sc;
                                    bodies.emplace_back(0.0f, worldPos, planetR, 0.25f);
                                    applySafeFriction(bodies.back(), 0.5f);
                                    world.addBody(&bodies.back());
                                    PhysicsWorld::GravityWell gw;
                                    gw.body = &bodies.back();
                                    gw.center = worldPos;
                                    gw.strengthMu = 260.0f * sc;
                                    gw.minRadius = planetR;
                                    gw.maxRadius = 45.0f * sc;
                                    gw.atmosphereRadius = planetR * 1.65f;
                                    gw.atmosphereDensity = 1.15f;
                                    gw.enabled = true;
                                    gravityWells.push_back(gw);
                                    world.addGravityWell(&gravityWells.back());
                                    selectRigid(&bodies.back());
                                    setToast("Placed Planet Gravity Well");
                                }
                                break;
                            case PrefabPlacementType::TwoStageRocket:
                                if (RigidBody* rocketUpper = spawnTwoStageRocketAt(
                                        world,
                                        bodies,
                                        weldJoints,
                                        thrusters,
                                        stageDecouplers,
                                        worldPos,
                                        (viewState.spawn.angleDeg - 90.0f) * kDegToRad,
                                        Vector2(0.0f, 0.0f),
                                        true
                                    ))
                                {
                                    selectRigid(rocketUpper);
                                    setToast("Placed 2-Stage Rocket (Stage 1 Ignited)");
                                }
                                break;
                            case PrefabPlacementType::None:
                            default:
                                break;
                            }
                            viewState.pendingPrefab = PrefabPlacementType::None;
                            continue;
                        }
                    }

                    if (event.button.button == SDL_BUTTON_RIGHT)
                    {
                        if (viewState.activeTool == WorkbenchTool::SketchTerrain &&
                            terrainSketchPoints.size() >= 2)
                        {
                            commitTerrainSketchPolyline();
                            continue;
                        }
                        recordUndoSnapshot();
                        selectRigid(spawnConfiguredBody(
                            world,
                            bodies,
                            viewState.spawn,
                            snapWorldIfEnabled(worldPos)
                        ));
                    }
                    else if (event.button.button == SDL_BUTTON_LEFT)
                    {
                        if (viewState.activeTool == WorkbenchTool::SketchTerrain)
                        {
                            const Vector2 snapped = snapWorldIfEnabled(worldPos);
                            isSketchingFreehand = true;
                            if (terrainSketchPoints.empty() ||
                                (snapped - terrainSketchPoints.back()).squaredMagnitude() >= 0.04f)
                            {
                                terrainSketchPoints.push_back(snapped);
                            }
                            continue;
                        }
                        // 1) Check interactive on-canvas Transform Gizmo handles & dedicated Move/Rotate/Scale tools
                        bool handledGizmoClick = false;
                        const GizmoDragMode prevGizmoMode = gizmoDragMode;
                        std::string preClickSnapshot;
                        const float knobHitRadius = 0.28f / std::max(0.4f, viewState.cameraZoom);
                        const float knobHitSq = knobHitRadius * knobHitRadius;
                        const bool isTransformTool =
                            viewState.activeTool == WorkbenchTool::Drag ||
                            viewState.activeTool == WorkbenchTool::Inspect ||
                            viewState.activeTool == WorkbenchTool::Move ||
                            viewState.activeTool == WorkbenchTool::Rotate ||
                            viewState.activeTool == WorkbenchTool::Scale;

                        if (isTransformTool)
                        {
                            preClickSnapshot = SceneSerializer::serializeToJson(world, buildSurfaceTags());
                            if (selectedBody != nullptr && !removedBodies.contains(selectedBody))
                            {
                                PhysicsWorld::KinematicDriver* selKD = nullptr;
                                for (PhysicsWorld::KinematicDriver& kd : kinematicDrivers)
                                {
                                    if (kd.body == selectedBody && !removedBodies.contains(kd.body))
                                    {
                                        selKD = &kd;
                                        break;
                                    }
                                }
                                if (selKD != nullptr &&
                                    (selKD->mode == PhysicsWorld::KinematicMotionMode::PingPongPath ||
                                     selKD->mode == PhysicsWorld::KinematicMotionMode::LoopPath))
                                {
                                    for (std::size_t wi = 0; wi < selKD->waypoints.size(); ++wi)
                                    {
                                        if ((worldPos - selKD->waypoints[wi]).squaredMagnitude() <= knobHitSq)
                                        {
                                            gizmoDragMode = GizmoDragMode::MoveKinematicWaypoint;
                                            draggedKinematicDriver = selKD;
                                            draggedKinematicWaypointIndex = static_cast<int>(wi);
                                            handledGizmoClick = true;
                                            break;
                                        }
                                    }
                                }
                                else if (selKD != nullptr &&
                                         selKD->mode == PhysicsWorld::KinematicMotionMode::CircularOrbit &&
                                         (worldPos - selKD->orbitCenter).squaredMagnitude() <= knobHitSq)
                                {
                                    gizmoDragMode = GizmoDragMode::MoveKinematicOrbitCenter;
                                    draggedKinematicDriver = selKD;
                                    handledGizmoClick = true;
                                }
                            }
                            if (!handledGizmoClick && selectedFluidVolume != nullptr)
                            {
                                const auto& activeFVs = world.getFluidVolumes();
                                if (std::find(activeFVs.begin(), activeFVs.end(), selectedFluidVolume) != activeFVs.end())
                                {
                                    const Vector2 fMin = selectedFluidVolume->bounds.min;
                                    const Vector2 fMax = selectedFluidVolume->bounds.max;
                                    const Vector2 fMid = (fMin + fMax) * 0.5f;
                                    const std::array<Vector2, 4> corners{
                                        fMin,
                                        Vector2(fMax.x, fMin.y),
                                        fMax,
                                        Vector2(fMin.x, fMax.y)
                                    };
                                    for (int ci = 0; ci < 4; ++ci)
                                    {
                                        if ((worldPos - corners[static_cast<std::size_t>(ci)]).squaredMagnitude() <= knobHitSq)
                                        {
                                            gizmoDragMode = GizmoDragMode::ResizeFluidCorner;
                                            draggedFluidCorner = ci;
                                            fluidDragStartBounds = selectedFluidVolume->bounds;
                                            gizmoDragStartWorld = worldPos;
                                            handledGizmoClick = true;
                                            break;
                                        }
                                    }
                                    if (!handledGizmoClick && (worldPos - fMid).squaredMagnitude() <= knobHitSq)
                                    {
                                        gizmoDragMode = GizmoDragMode::MoveFluid;
                                        fluidDragStartBounds = selectedFluidVolume->bounds;
                                        gizmoDragStartWorld = worldPos;
                                        handledGizmoClick = true;
                                    }
                                }
                            }
                            if (!handledGizmoClick && selectedBody != nullptr && !removedBodies.contains(selectedBody))
                            {
                                Vector2 rotH, resH;
                                Renderer::getBodyGizmoHandles(*selectedBody, rotH, resH);
                                const Vector2 centerW = selectedBody->getPosition();

                                if (viewState.activeTool == WorkbenchTool::Move)
                                {
                                    const float axisLen = std::clamp((resH - centerW).magnitude() * 1.05f, 0.85f, 2.5f);
                                    Vector2 xEndW, yEndW;
                                    Renderer::getMoveGizmoHandles(centerW, axisLen, xEndW, yEndW);
                                    if ((worldPos - xEndW).squaredMagnitude() <= knobHitSq)
                                    {
                                        gizmoDragMode = GizmoDragMode::MoveRigid;
                                        gizmoMoveAxisLock = 1;
                                        gizmoDragStartWorld = worldPos;
                                        gizmoStartPos = centerW;
                                        handledGizmoClick = true;
                                    }
                                    else if ((worldPos - yEndW).squaredMagnitude() <= knobHitSq)
                                    {
                                        gizmoDragMode = GizmoDragMode::MoveRigid;
                                        gizmoMoveAxisLock = 2;
                                        gizmoDragStartWorld = worldPos;
                                        gizmoStartPos = centerW;
                                        handledGizmoClick = true;
                                    }
                                    else if ((worldPos - centerW).squaredMagnitude() <= knobHitSq)
                                    {
                                        gizmoDragMode = GizmoDragMode::MoveRigid;
                                        gizmoMoveAxisLock = 0;
                                        gizmoDragStartWorld = worldPos;
                                        gizmoStartPos = centerW;
                                        handledGizmoClick = true;
                                    }
                                }
                                else if (viewState.activeTool == WorkbenchTool::Rotate)
                                {
                                    const float ringR = std::max(0.65f, (rotH - centerW).magnitude());
                                    const float cursorR = (worldPos - centerW).magnitude();
                                    if ((worldPos - rotH).squaredMagnitude() <= knobHitSq ||
                                        std::fabs(cursorR - ringR) <= knobHitRadius)
                                    {
                                        gizmoDragMode = GizmoDragMode::RotateRigid;
                                        gizmoPivotWorld = centerW;
                                        gizmoLastAngle = std::atan2(worldPos.y - centerW.y, worldPos.x - centerW.x);
                                        gizmoStartBodyAngle = selectedBody->getRotation();
                                        handledGizmoClick = true;
                                    }
                                }
                                else if (viewState.activeTool == WorkbenchTool::Scale)
                                {
                                    if ((worldPos - resH).squaredMagnitude() <= knobHitSq)
                                    {
                                        gizmoDragMode = GizmoDragMode::ResizeRigid;
                                        gizmoScaleProportional = false;
                                        gizmoPivotWorld = centerW;
                                        gizmoStartDist = std::max(0.15f, (worldPos - gizmoPivotWorld).magnitude());
                                        gizmoStartScale = rigidScaleFactors.contains(selectedBody) ? rigidScaleFactors[selectedBody] : 1.0f;
                                        handledGizmoClick = true;
                                    }
                                }
                                else // Drag or Inspect compact handles
                                {
                                    if ((worldPos - rotH).squaredMagnitude() <= knobHitSq)
                                    {
                                        gizmoDragMode = GizmoDragMode::RotateRigid;
                                        gizmoPivotWorld = centerW;
                                        gizmoLastAngle = std::atan2(worldPos.y - centerW.y, worldPos.x - centerW.x);
                                        gizmoStartBodyAngle = selectedBody->getRotation();
                                        handledGizmoClick = true;
                                    }
                                    else if ((worldPos - resH).squaredMagnitude() <= knobHitSq)
                                    {
                                        gizmoDragMode = GizmoDragMode::ResizeRigid;
                                        gizmoScaleProportional = false;
                                        gizmoPivotWorld = centerW;
                                        gizmoStartDist = std::max(0.15f, (worldPos - gizmoPivotWorld).magnitude());
                                        gizmoStartScale = rigidScaleFactors.contains(selectedBody) ? rigidScaleFactors[selectedBody] : 1.0f;
                                        handledGizmoClick = true;
                                    }
                                }
                            }
                            else if (selectedSoftBody != nullptr && !removedSoftBodies.contains(selectedSoftBody))
                            {
                                const float dispAngle = (softBodyAnglesDeg.contains(selectedSoftBody) ? softBodyAnglesDeg[selectedSoftBody] : 0.0f) * kDegToRad;
                                Vector2 rotH, resH, centerW;
                                Renderer::getSoftBodyGizmoHandles(*selectedSoftBody, dispAngle, rotH, resH, centerW);

                                if (viewState.activeTool == WorkbenchTool::Move)
                                {
                                    const float axisLen = std::clamp((resH - centerW).magnitude() * 1.05f, 0.85f, 2.5f);
                                    Vector2 xEndW, yEndW;
                                    Renderer::getMoveGizmoHandles(centerW, axisLen, xEndW, yEndW);
                                    if ((worldPos - xEndW).squaredMagnitude() <= knobHitSq)
                                    {
                                        gizmoDragMode = GizmoDragMode::MoveSoft;
                                        gizmoMoveAxisLock = 1;
                                        gizmoLastWorld = worldPos;
                                        handledGizmoClick = true;
                                    }
                                    else if ((worldPos - yEndW).squaredMagnitude() <= knobHitSq)
                                    {
                                        gizmoDragMode = GizmoDragMode::MoveSoft;
                                        gizmoMoveAxisLock = 2;
                                        gizmoLastWorld = worldPos;
                                        handledGizmoClick = true;
                                    }
                                    else if ((worldPos - centerW).squaredMagnitude() <= knobHitSq)
                                    {
                                        gizmoDragMode = GizmoDragMode::MoveSoft;
                                        gizmoMoveAxisLock = 0;
                                        gizmoLastWorld = worldPos;
                                        handledGizmoClick = true;
                                    }
                                }
                                else if (viewState.activeTool == WorkbenchTool::Rotate)
                                {
                                    const float ringR = std::max(0.65f, (rotH - centerW).magnitude());
                                    const float cursorR = (worldPos - centerW).magnitude();
                                    if ((worldPos - rotH).squaredMagnitude() <= knobHitSq ||
                                        std::fabs(cursorR - ringR) <= knobHitRadius)
                                    {
                                        gizmoDragMode = GizmoDragMode::RotateSoft;
                                        gizmoPivotWorld = centerW;
                                        gizmoLastAngle = std::atan2(worldPos.y - centerW.y, worldPos.x - centerW.x);
                                        handledGizmoClick = true;
                                    }
                                }
                                else if (viewState.activeTool == WorkbenchTool::Scale)
                                {
                                    if ((worldPos - resH).squaredMagnitude() <= knobHitSq)
                                    {
                                        gizmoDragMode = GizmoDragMode::ResizeSoft;
                                        gizmoPivotWorld = centerW;
                                        gizmoStartDist = std::max(0.2f, (worldPos - centerW).magnitude());
                                        gizmoStartScale = softBodyScales.contains(selectedSoftBody) ? softBodyScales[selectedSoftBody] : 1.0f;
                                        handledGizmoClick = true;
                                    }
                                }
                                else
                                {
                                    if ((worldPos - rotH).squaredMagnitude() <= knobHitSq)
                                    {
                                        gizmoDragMode = GizmoDragMode::RotateSoft;
                                        gizmoPivotWorld = centerW;
                                        gizmoLastAngle = std::atan2(worldPos.y - centerW.y, worldPos.x - centerW.x);
                                        handledGizmoClick = true;
                                    }
                                    else if ((worldPos - resH).squaredMagnitude() <= knobHitSq)
                                    {
                                        gizmoDragMode = GizmoDragMode::ResizeSoft;
                                        gizmoPivotWorld = centerW;
                                        gizmoStartDist = std::max(0.2f, (worldPos - centerW).magnitude());
                                        gizmoStartScale = softBodyScales.contains(selectedSoftBody) ? softBodyScales[selectedSoftBody] : 1.0f;
                                        handledGizmoClick = true;
                                    }
                                }
                            }
                        }

                        if (!handledGizmoClick &&
                            (viewState.activeTool == WorkbenchTool::Move ||
                             viewState.activeTool == WorkbenchTool::Rotate ||
                             viewState.activeTool == WorkbenchTool::Scale))
                        {
                            if (RigidBody* hit = world.findBodyAtPoint(worldPos, true))
                            {
                                selectRigid(hit);
                                if (viewState.activeTool == WorkbenchTool::Move)
                                {
                                    gizmoDragMode = GizmoDragMode::MoveRigid;
                                    gizmoMoveAxisLock = 0;
                                    gizmoDragStartWorld = worldPos;
                                    gizmoStartPos = hit->getPosition();
                                }
                                else if (viewState.activeTool == WorkbenchTool::Rotate)
                                {
                                    gizmoDragMode = GizmoDragMode::RotateRigid;
                                    gizmoPivotWorld = hit->getPosition();
                                    gizmoLastAngle = std::atan2(worldPos.y - gizmoPivotWorld.y, worldPos.x - gizmoPivotWorld.x);
                                    gizmoStartBodyAngle = hit->getRotation();
                                }
                                else
                                {
                                    gizmoDragMode = GizmoDragMode::ResizeRigid;
                                    gizmoScaleProportional = true;
                                    gizmoPivotWorld = hit->getPosition();
                                    gizmoStartDist = std::max(0.20f, (worldPos - gizmoPivotWorld).magnitude());
                                    gizmoStartScale = rigidScaleFactors.contains(hit) ? rigidScaleFactors[hit] : 1.0f;
                                }
                            }
                            else if (SoftBody* sbHit = findSoftBodyAtPoint(worldPos))
                            {
                                selectSoft(sbHit);
                                const Vector2 centerW = sbHit->getCenterOfMass();
                                if (viewState.activeTool == WorkbenchTool::Move)
                                {
                                    gizmoDragMode = GizmoDragMode::MoveSoft;
                                    gizmoMoveAxisLock = 0;
                                    gizmoLastWorld = worldPos;
                                }
                                else if (viewState.activeTool == WorkbenchTool::Rotate)
                                {
                                    gizmoDragMode = GizmoDragMode::RotateSoft;
                                    gizmoPivotWorld = centerW;
                                    gizmoLastAngle = std::atan2(worldPos.y - centerW.y, worldPos.x - centerW.x);
                                }
                                else
                                {
                                    gizmoDragMode = GizmoDragMode::ResizeSoft;
                                    gizmoPivotWorld = centerW;
                                    gizmoStartDist = std::max(0.20f, (worldPos - centerW).magnitude());
                                    gizmoStartScale = softBodyScales.contains(sbHit) ? softBodyScales[sbHit] : 1.0f;
                                }
                            }
                            else if (PhysicsWorld::FluidVolume* fvHit = findFluidVolumeAtPoint(worldPos))
                            {
                                selectFluid(fvHit);
                                if (viewState.activeTool == WorkbenchTool::Move)
                                {
                                    gizmoDragMode = GizmoDragMode::MoveFluid;
                                    fluidDragStartBounds = fvHit->bounds;
                                    gizmoDragStartWorld = worldPos;
                                }
                            }
                            else
                            {
                                selectedBody = nullptr;
                                selectedSoftBody = nullptr;
                                selectedFluidVolume = nullptr;
                            }
                            handledGizmoClick = true;
                        }

                        if (!handledGizmoClick && viewState.activeTool == WorkbenchTool::Drag)
                        {
                            const bool altDirectMove = ((SDL_GetModState() & KMOD_ALT) != 0);
                            RigidBody* picked = altDirectMove ? nullptr : world.findBodyAtPoint(worldPos, false);
                            if (picked != nullptr)
                            {
                                releaseDrag();
                                selectRigid(picked);
                                mouseAnchor.setPosition(worldPos);
                                picked->setAwake(true);

                                dragJoint = std::make_unique<DistanceJoint>(
                                    &mouseAnchor,
                                    picked,
                                    worldPos,
                                    worldPos,
                                    4.5f,
                                    0.7f,
                                    true
                                );
                                dragJoint->setRestLength(0.0f);
                                dragJoint->setCollidable(false);
                                world.addDistanceJoint(dragJoint.get());
                            }
                            else
                            {
                                RigidBody* anyBody = world.findBodyAtPoint(worldPos, true);
                                if (anyBody != nullptr)
                                {
                                    selectRigid(anyBody);
                                    gizmoDragMode = GizmoDragMode::MoveRigid;
                                    gizmoDragStartWorld = worldPos;
                                    gizmoStartPos = anyBody->getPosition();
                                }
                                else if (SoftBody* sbHit = findSoftBodyAtPoint(worldPos))
                                {
                                    selectSoft(sbHit);
                                    gizmoDragMode = GizmoDragMode::MoveSoft;
                                    gizmoLastWorld = worldPos;
                                }
                                else
                                {
                                    recordUndoSnapshot();
                                    selectRigid(spawnConfiguredBody(
                                        world,
                                        bodies,
                                        viewState.spawn,
                                        snapWorldIfEnabled(worldPos)
                                    ));
                                }
                            }
                        }
                        else if (!handledGizmoClick && viewState.activeTool == WorkbenchTool::Spawn)
                        {
                            recordUndoSnapshot();
                            selectRigid(spawnConfiguredBody(
                                world,
                                bodies,
                                viewState.spawn,
                                snapWorldIfEnabled(worldPos)
                            ));
                        }
                        else if (viewState.activeTool == WorkbenchTool::Launch)
                        {
                            isAimingLaunch = true;
                            launchOriginWorld = worldPos;
                            launchCurrentWorld = worldPos;
                        }
                        else if (viewState.activeTool == WorkbenchTool::Measure)
                        {
                            isMeasuringRay = true;
                            measureStartWorld = worldPos;
                            measureEndWorld = worldPos;
                        }
                        else if (viewState.activeTool == WorkbenchTool::Slice)
                        {
                            isSlicingBlade = true;
                            sliceStartWorld = worldPos;
                            sliceEndWorld = worldPos;
                        }
                        else if (viewState.activeTool == WorkbenchTool::PourFluid)
                        {
                            world.getSPHFluid().emitStream(
                                worldPos,
                                0.16f,
                                10,
                                static_cast<SPHMaterial>(std::clamp(viewState.sphMaterial, 0, 3)),
                                Vector2(0.0f, 1.5f)
                            );
                        }
                        else if (viewState.activeTool == WorkbenchTool::Blast)
                        {
                            triggerRadialBlast(
                                world,
                                softBodies,
                                shockwaves,
                                worldPos,
                                viewState.forceField.strength,
                                viewState.forceField.radius
                            );
                        }
                        else if (viewState.activeTool == WorkbenchTool::Vortex ||
                                 viewState.activeTool == WorkbenchTool::Repel)
                        {
                            isFieldActive = true;
                            fieldCursorWorld = worldPos;
                        }
                        else if (viewState.activeTool == WorkbenchTool::BuildJoint)
                        {
                            RigidBody* hitBody = world.findBodyAtPoint(worldPos, true);
                            const JointBuildConfig& jcfg = viewState.jointBuild;

                            if (jcfg.type == JointBuildType::PinWorld)
                            {
                                if (hitBody != nullptr &&
                                    hitBody->getInverseMass() > 0.0f &&
                                    revoluteJoints.size() < revoluteJoints.capacity())
                                {
                                    recordUndoSnapshot();
                                    revoluteJoints.emplace_back(
                                        &studioGroundAnchor,
                                        hitBody,
                                        worldPos,
                                        false
                                    );
                                    if (jcfg.enableMotor)
                                    {
                                        revoluteJoints.back().enableMotor(true);
                                        revoluteJoints.back().setMotorSpeed(jcfg.motorSpeed);
                                        revoluteJoints.back().setMaxMotorTorque(25.0f);
                                    }
                                    world.addRevoluteJoint(&revoluteJoints.back());
                                    hitBody->setAwake(true);
                                    selectedBody = hitBody;
                                }
                            }
                            else if (pendingJointBodyA == nullptr)
                            {
                                if (hitBody != nullptr)
                                {
                                    pendingJointBodyA = hitBody;
                                    pendingJointAnchorA = worldPos;
                                    selectedBody = hitBody;
                                }
                            }
                            else
                            {
                                RigidBody* bodyB = (hitBody != nullptr) ? hitBody : &studioGroundAnchor;
                                if (bodyB != pendingJointBodyA)
                                {
                                    recordUndoSnapshot();
                                    const Vector2 midAnchor = (pendingJointAnchorA + worldPos) * 0.5f;
                                    switch (jcfg.type)
                                    {
                                    case JointBuildType::Revolute:
                                        if (revoluteJoints.size() < revoluteJoints.capacity())
                                        {
                                            revoluteJoints.emplace_back(
                                                pendingJointBodyA,
                                                bodyB,
                                                midAnchor,
                                                jcfg.collideConnected
                                            );
                                            if (jcfg.enableMotor)
                                            {
                                                revoluteJoints.back().enableMotor(true);
                                                revoluteJoints.back().setMotorSpeed(jcfg.motorSpeed);
                                                revoluteJoints.back().setMaxMotorTorque(25.0f);
                                            }
                                            if (jcfg.maxForce > 0.0f)
                                            {
                                                revoluteJoints.back().setMaxForce(jcfg.maxForce);
                                            }
                                            world.addRevoluteJoint(&revoluteJoints.back());
                                        }
                                        break;
                                    case JointBuildType::Weld:
                                        if (weldJoints.size() < weldJoints.capacity())
                                        {
                                            weldJoints.emplace_back(
                                                pendingJointBodyA,
                                                bodyB,
                                                midAnchor,
                                                jcfg.frequencyHz,
                                                0.7f,
                                                jcfg.collideConnected
                                            );
                                            if (jcfg.maxForce > 0.0f)
                                            {
                                                weldJoints.back().setMaxForce(jcfg.maxForce);
                                            }
                                            world.addWeldJoint(&weldJoints.back());
                                        }
                                        break;
                                    case JointBuildType::Prismatic:
                                        if (prismaticJoints.size() < prismaticJoints.capacity())
                                        {
                                            Vector2 axis = worldPos - pendingJointAnchorA;
                                            axis = axis.squaredMagnitude() > 1e-4f
                                                ? axis.normalized()
                                                : Vector2(0.0f, 1.0f);
                                            prismaticJoints.emplace_back(
                                                pendingJointBodyA,
                                                bodyB,
                                                midAnchor,
                                                axis,
                                                jcfg.collideConnected
                                            );
                                            if (jcfg.enableMotor)
                                            {
                                                prismaticJoints.back().enableMotor(true);
                                                prismaticJoints.back().setMotorSpeed(jcfg.motorSpeed);
                                                prismaticJoints.back().setMaxMotorForce(40.0f);
                                            }
                                            world.addPrismaticJoint(&prismaticJoints.back());
                                        }
                                        break;
                                    case JointBuildType::Wheel:
                                        if (wheelJoints.size() < wheelJoints.capacity())
                                        {
                                            Vector2 axis = worldPos - pendingJointAnchorA;
                                            axis = axis.squaredMagnitude() > 1e-4f
                                                ? axis.normalized()
                                                : Vector2(0.0f, 1.0f);
                                            wheelJoints.emplace_back(
                                                pendingJointBodyA,
                                                bodyB,
                                                worldPos,
                                                axis,
                                                jcfg.frequencyHz > 0.1f ? jcfg.frequencyHz : 4.0f,
                                                0.7f,
                                                jcfg.collideConnected
                                            );
                                            if (jcfg.enableMotor)
                                            {
                                                wheelJoints.back().enableMotor(true);
                                                wheelJoints.back().setMotorSpeed(jcfg.motorSpeed);
                                                wheelJoints.back().setMaxMotorTorque(30.0f);
                                            }
                                            world.addWheelJoint(&wheelJoints.back());
                                        }
                                        break;
                                    case JointBuildType::Distance:
                                    default:
                                        if (distanceJoints.size() < distanceJoints.capacity())
                                        {
                                            distanceJoints.emplace_back(
                                                pendingJointBodyA,
                                                bodyB,
                                                pendingJointAnchorA,
                                                worldPos,
                                                jcfg.frequencyHz,
                                                0.65f,
                                                jcfg.collideConnected
                                            );
                                            if (jcfg.maxForce > 0.0f)
                                            {
                                                distanceJoints.back().setMaxForce(jcfg.maxForce);
                                            }
                                            world.addDistanceJoint(&distanceJoints.back());
                                        }
                                        break;
                                    }

                                    pendingJointBodyA->setAwake(true);
                                    if (bodyB != &studioGroundAnchor)
                                    {
                                        bodyB->setAwake(true);
                                    }
                                    pendingJointBodyA = nullptr;
                                }
                            }
                        }
                        else if (!handledGizmoClick && viewState.activeTool == WorkbenchTool::Inspect)
                        {
                            if (RigidBody* hit = world.findBodyAtPoint(worldPos, true))
                            {
                                selectRigid(hit);
                                gizmoDragMode = GizmoDragMode::MoveRigid;
                                gizmoDragStartWorld = worldPos;
                                gizmoStartPos = hit->getPosition();
                            }
                            else if (SoftBody* sbHit = findSoftBodyAtPoint(worldPos))
                            {
                                selectSoft(sbHit);
                                gizmoDragMode = GizmoDragMode::MoveSoft;
                                gizmoLastWorld = worldPos;
                            }
                            else if (PhysicsWorld::FluidVolume* fvHit = findFluidVolumeAtPoint(worldPos))
                            {
                                selectFluid(fvHit);
                                gizmoDragMode = GizmoDragMode::MoveFluid;
                                fluidDragStartBounds = fvHit->bounds;
                                gizmoDragStartWorld = worldPos;
                            }
                            else
                            {
                                selectedBody = nullptr;
                                selectedSoftBody = nullptr;
                                selectedFluidVolume = nullptr;
                            }
                        }

                        if (prevGizmoMode == GizmoDragMode::None && gizmoDragMode != GizmoDragMode::None)
                        {
                            pendingGizmoUndoJson = preClickSnapshot;
                        }
                    }
                }
                else if (event.type == SDL_MOUSEMOTION)
                {
                    if (isPanningCamera)
                    {
                        const float dxPx = static_cast<float>(event.motion.x - lastPanMouseX);
                        const float dyPx = static_cast<float>(event.motion.y - lastPanMouseY);
                        lastPanMouseX = event.motion.x;
                        lastPanMouseY = event.motion.y;
                        const float ppu = std::max(1.0f, renderer.getPixelsPerUnit());
                        viewState.cameraCenterWorld.x -= dxPx / ppu;
                        viewState.cameraCenterWorld.y -= dyPx / ppu;
                        continue;
                    }
                    const Vector2 worldPos = renderer.screenToWorld(
                        event.motion.x,
                        event.motion.y
                    );
                    if (isSketchingFreehand && viewState.activeTool == WorkbenchTool::SketchTerrain)
                    {
                        const Vector2 snapped = snapWorldIfEnabled(worldPos);
                        if (terrainSketchPoints.empty() ||
                            (snapped - terrainSketchPoints.back()).squaredMagnitude() >= (0.45f * 0.45f))
                        {
                            terrainSketchPoints.push_back(snapped);
                        }
                    }
                    if (gizmoDragMode != GizmoDragMode::None)
                    {
                        const bool snapActive = viewState.snapToGrid || ((SDL_GetModState() & KMOD_SHIFT) != 0);
                        if (gizmoDragMode == GizmoDragMode::MoveFluid && selectedFluidVolume != nullptr)
                        {
                            Vector2 delta = worldPos - gizmoDragStartWorld;
                            if (snapActive)
                            {
                                delta.x = std::round(delta.x * 2.0f) * 0.5f;
                                delta.y = std::round(delta.y * 2.0f) * 0.5f;
                            }
                            selectedFluidVolume->bounds.min = fluidDragStartBounds.min + delta;
                            selectedFluidVolume->bounds.max = fluidDragStartBounds.max + delta;
                        }
                        else if (gizmoDragMode == GizmoDragMode::ResizeFluidCorner && selectedFluidVolume != nullptr)
                        {
                            Vector2 p = worldPos;
                            if (snapActive)
                            {
                                p.x = std::round(p.x * 2.0f) * 0.5f;
                                p.y = std::round(p.y * 2.0f) * 0.5f;
                            }
                            constexpr float kMinExtent = 0.45f;
                            WorldAABB next = fluidDragStartBounds;
                            if (draggedFluidCorner == 0 || draggedFluidCorner == 3)
                            {
                                next.min.x = std::min(p.x, fluidDragStartBounds.max.x - kMinExtent);
                            }
                            else
                            {
                                next.max.x = std::max(p.x, fluidDragStartBounds.min.x + kMinExtent);
                            }
                            if (draggedFluidCorner == 0 || draggedFluidCorner == 1)
                            {
                                next.min.y = std::min(p.y, fluidDragStartBounds.max.y - kMinExtent);
                            }
                            else
                            {
                                next.max.y = std::max(p.y, fluidDragStartBounds.min.y + kMinExtent);
                            }
                            selectedFluidVolume->bounds = next;
                        }
                        else if (gizmoDragMode == GizmoDragMode::MoveKinematicWaypoint &&
                            draggedKinematicDriver != nullptr &&
                            draggedKinematicWaypointIndex >= 0 &&
                            static_cast<std::size_t>(draggedKinematicWaypointIndex) < draggedKinematicDriver->waypoints.size())
                        {
                            Vector2 nextWP = worldPos;
                            if (snapActive)
                            {
                                nextWP.x = std::round(nextWP.x * 2.0f) * 0.5f;
                                nextWP.y = std::round(nextWP.y * 2.0f) * 0.5f;
                            }
                            draggedKinematicDriver->waypoints[static_cast<std::size_t>(draggedKinematicWaypointIndex)] = nextWP;
                        }
                        else if (gizmoDragMode == GizmoDragMode::MoveKinematicOrbitCenter &&
                                 draggedKinematicDriver != nullptr)
                        {
                            Vector2 nextCenter = worldPos;
                            if (snapActive)
                            {
                                nextCenter.x = std::round(nextCenter.x * 2.0f) * 0.5f;
                                nextCenter.y = std::round(nextCenter.y * 2.0f) * 0.5f;
                            }
                            draggedKinematicDriver->orbitCenter = nextCenter;
                        }
                        else if (selectedBody != nullptr && !removedBodies.contains(selectedBody))
                        {
                            if (gizmoDragMode == GizmoDragMode::MoveRigid)
                            {
                                Vector2 delta = worldPos - gizmoDragStartWorld;
                                if (gizmoMoveAxisLock == 1) delta.y = 0.0f;
                                else if (gizmoMoveAxisLock == 2) delta.x = 0.0f;
                                Vector2 nextPos = gizmoStartPos + delta;
                                if (snapActive)
                                {
                                    if (gizmoMoveAxisLock != 2) nextPos.x = std::round(nextPos.x * 2.0f) * 0.5f;
                                    if (gizmoMoveAxisLock != 1) nextPos.y = std::round(nextPos.y * 2.0f) * 0.5f;
                                }
                                selectedBody->setPosition(nextPos);
                                selectedBody->setVelocity(Vector2(0.0f, 0.0f));
                                selectedBody->setAngularVelocity(0.0f);
                                if (!selectedBody->isStatic()) selectedBody->setAwake(true);
                            }
                            else if (gizmoDragMode == GizmoDragMode::RotateRigid)
                            {
                                const float curAngle = std::atan2(worldPos.y - gizmoPivotWorld.y, worldPos.x - gizmoPivotWorld.x);
                                float delta = curAngle - gizmoLastAngle;
                                if (delta > kPiConst) delta -= 2.0f * kPiConst;
                                else if (delta < -kPiConst) delta += 2.0f * kPiConst;
                                gizmoLastAngle = curAngle;
                                gizmoStartBodyAngle += delta;

                                float nextAngle = gizmoStartBodyAngle;
                                if (snapActive)
                                {
                                    constexpr float kSnapRad = 15.0f * (3.14159265358979323846f / 180.0f);
                                    nextAngle = std::round(nextAngle / kSnapRad) * kSnapRad;
                                }
                                applyRigidRotation(*selectedBody, nextAngle);
                                selectedBody->setAngularVelocity(0.0f);
                            }
                            else if (gizmoDragMode == GizmoDragMode::ResizeRigid)
                            {
                                const Vector2 rel = worldPos - gizmoPivotWorld;
                                const ColliderType ct = selectedBody->getColliderType();
                                if (gizmoScaleProportional || ct == ColliderType::Compound || ct == ColliderType::Chain)
                                {
                                    const float dist = std::max(0.15f, rel.magnitude());
                                    applyRigidScaleFactor(*selectedBody, gizmoStartScale * (dist / gizmoStartDist));
                                }
                                else
                                {
                                    const float rot = selectedBody->getRotation();
                                    const Vector2 localX(std::cos(rot), std::sin(rot));
                                    const Vector2 localY(-std::sin(rot), std::cos(rot));
                                    if (ct == ColliderType::OBB || ct == ColliderType::AABB)
                                    {
                                        const float newHW = std::clamp(std::fabs(rel.dot(localX)), 0.10f, 7.0f);
                                        const float newHH = std::clamp(std::fabs(rel.dot(localY)), 0.075f, 4.0f);
                                        selectedBody->setOBBCollider(OBBCollider(newHW, newHH));
                                        if (!selectedBody->isStatic()) selectedBody->setAwake(true);
                                    }
                                    else if (ct == ColliderType::Circle)
                                    {
                                        const float r = std::clamp(rel.magnitude(), 0.15f, 4.0f);
                                        selectedBody->setCircleCollider(CircleCollider(r));
                                        if (!selectedBody->isStatic()) selectedBody->setAwake(true);
                                    }
                                    else if (ct == ColliderType::Polygon)
                                    {
                                        const int sides = std::clamp(static_cast<int>(selectedBody->getPolygonCollider().getVertexCount()), 3, 8);
                                        const float r = std::clamp(rel.magnitude(), 0.20f, 4.0f);
                                        selectedBody->setPolygonCollider(PolygonCollider::makeRegular(sides, r));
                                        if (!selectedBody->isStatic()) selectedBody->setAwake(true);
                                    }
                                    else if (ct == ColliderType::Capsule)
                                    {
                                        const float r = std::clamp(std::fabs(rel.dot(localX)), 0.10f, 2.0f);
                                        const float hl = std::clamp(std::fabs(rel.dot(localY)) - r, 0.05f, 3.0f);
                                        selectedBody->setCapsuleCollider(CapsuleCollider(r, hl));
                                        if (!selectedBody->isStatic()) selectedBody->setAwake(true);
                                    }
                                }
                            }
                        }
                        else if (selectedSoftBody != nullptr && !removedSoftBodies.contains(selectedSoftBody))
                        {
                            if (gizmoDragMode == GizmoDragMode::MoveSoft)
                            {
                                Vector2 delta = worldPos - gizmoLastWorld;
                                if (gizmoMoveAxisLock == 1) delta.y = 0.0f;
                                else if (gizmoMoveAxisLock == 2) delta.x = 0.0f;
                                if (snapActive)
                                {
                                    const Vector2 curC = selectedSoftBody->getCenterOfMass();
                                    Vector2 targetC = curC + delta;
                                    if (gizmoMoveAxisLock != 2) targetC.x = std::round(targetC.x * 2.0f) * 0.5f;
                                    if (gizmoMoveAxisLock != 1) targetC.y = std::round(targetC.y * 2.0f) * 0.5f;
                                    const Vector2 snappedDelta = targetC - curC;
                                    selectedSoftBody->translate(snappedDelta);
                                    gizmoLastWorld += snappedDelta;
                                }
                                else
                                {
                                    selectedSoftBody->translate(delta);
                                    gizmoLastWorld = worldPos;
                                }
                            }
                            else if (gizmoDragMode == GizmoDragMode::RotateSoft)
                            {
                                float angle = std::atan2(worldPos.y - gizmoPivotWorld.y, worldPos.x - gizmoPivotWorld.x);
                                if (snapActive)
                                {
                                    constexpr float kSnapRad = 15.0f * (3.14159265358979323846f / 180.0f);
                                    angle = std::round(angle / kSnapRad) * kSnapRad;
                                }
                                const float delta = angle - gizmoLastAngle;
                                if (std::fabs(delta) > 1e-5f)
                                {
                                    selectedSoftBody->rotateAround(gizmoPivotWorld, delta);
                                    softBodyAnglesDeg[selectedSoftBody] = wrapDegrees(
                                        (softBodyAnglesDeg.contains(selectedSoftBody) ? softBodyAnglesDeg[selectedSoftBody] : 0.0f) +
                                        delta * kRadToDeg
                                    );
                                    gizmoLastAngle = angle;
                                }
                            }
                            else if (gizmoDragMode == GizmoDragMode::ResizeSoft)
                            {
                                const float dist = std::max(0.2f, (worldPos - gizmoPivotWorld).magnitude());
                                const float nextScale = std::clamp(gizmoStartScale * (dist / gizmoStartDist), 0.35f, 2.50f);
                                const float prevScale = softBodyScales.contains(selectedSoftBody) ? softBodyScales[selectedSoftBody] : 1.0f;
                                const float ratio = nextScale / std::max(0.05f, prevScale);
                                if (std::fabs(ratio - 1.0f) > 1e-4f)
                                {
                                    selectedSoftBody->scaleAround(gizmoPivotWorld, ratio);
                                    softBodyScales[selectedSoftBody] = nextScale;
                                }
                            }
                        }
                    }
                    if (dragJoint)
                    {
                        mouseAnchor.setPosition(worldPos);
                        dragJoint->getBodyB()->setAwake(true);
                    }
                    if (isAimingLaunch)
                    {
                        launchCurrentWorld = worldPos;
                    }
                    if (isMeasuringRay)
                    {
                        measureEndWorld = worldPos;
                    }
                    if (isSlicingBlade)
                    {
                        sliceEndWorld = worldPos;
                    }
                    if (isFieldActive)
                    {
                        fieldCursorWorld = worldPos;
                    }
                }
                else if (event.type == SDL_MOUSEBUTTONUP &&
                         (event.button.button == SDL_BUTTON_MIDDLE || isPanningCamera))
                {
                    isPanningCamera = false;
                }
                else if (event.type == SDL_MOUSEBUTTONUP &&
                         event.button.button == SDL_BUTTON_LEFT)
                {
                    if (isSketchingFreehand)
                    {
                        isSketchingFreehand = false;
                        if (viewState.activeTool == WorkbenchTool::SketchTerrain &&
                            terrainSketchPoints.size() >= 4)
                        {
                            commitTerrainSketchPolyline();
                        }
                    }
                    if (gizmoDragMode != GizmoDragMode::None && !pendingGizmoUndoJson.empty())
                    {
                        const std::string afterJson = SceneSerializer::serializeToJson(world, buildSurfaceTags());
                        if (afterJson != pendingGizmoUndoJson)
                        {
                            pushUndoSnapshotString(pendingGizmoUndoJson);
                        }
                        pendingGizmoUndoJson.clear();
                    }
                    gizmoDragMode = GizmoDragMode::None;
                    draggedKinematicDriver = nullptr;
                    draggedKinematicWaypointIndex = -1;
                    draggedFluidCorner = -1;
                    gizmoMoveAxisLock = 0;
                    gizmoScaleProportional = false;
                    releaseDrag();
                    isFieldActive = false;
                    if (isAimingLaunch)
                    {
                        isAimingLaunch = false;
                        recordUndoSnapshot();
                        Vector2 launchVel =
                            (launchOriginWorld - launchCurrentWorld) * kLaunchVelocityScale;
                        const float speed = launchVel.magnitude();
                        if (speed > 120.0f)
                        {
                            launchVel = launchVel * (120.0f / speed);
                        }
                        selectedBody = spawnConfiguredBody(
                            world,
                            bodies,
                            viewState.spawn,
                            launchOriginWorld,
                            launchVel
                        );
                    }
                    if (isMeasuringRay)
                    {
                        isMeasuringRay = false;
                    }
                    if (isSlicingBlade)
                    {
                        isSlicingBlade = false;
                        if ((sliceEndWorld - sliceStartWorld).magnitude() > 0.12f)
                        {
                            recordUndoSnapshot();
                            std::vector<PhysicsWorld::FractureResult> slicedBodies;
                            const std::size_t cutCount = world.sliceAllWithSegment(
                                sliceStartWorld,
                                sliceEndWorld,
                                bodies,
                                &slicedBodies
                            );
                            cleanupFracturedResults(slicedBodies);
                            sliceFlashes.push_back(SliceFlash{ sliceStartWorld, sliceEndWorld, 0.0f, 0.28f });
                            const Vector2 sliceMid = (sliceStartWorld + sliceEndWorld) * 0.5f;
                            soundEngine.play(
                                SoundEvent::SliceSnap,
                                makeSpatialParams(sliceMid, cutCount > 0 ? 0.82f : 0.35f, cutCount > 0 ? 1.08f : 0.82f)
                            );
                            if (cutCount > 0)
                            {
                                emitAcousticRipple(sliceMid, 2.1f, 0.36f, SDL_Color{ 192, 146, 255, 255 });
                                setToast("Sliced " + std::to_string(cutCount) + " target(s)!");
                            }
                        }
                    }
                }
            }

            const Uint64 currentTime = SDL_GetPerformanceCounter();
            float deltaTime = static_cast<float>(
                currentTime - previousTime
            ) / SDL_GetPerformanceFrequency();
            previousTime = currentTime;

            if (deltaTime > 1e-4f)
            {
                const float instFps = 1.0f / deltaTime;
                smoothedFps = smoothedFps * 0.92f + std::min(instFps, 240.0f) * 0.08f;
            }
            if (deltaTime > 0.05f)
            {
                deltaTime = 0.05f;
            }
            if (statusToastTimer > 0.0f)
            {
                statusToastTimer = std::max(0.0f, statusToastTimer - deltaTime);
            }
            for (SliceFlash& sf : sliceFlashes)
            {
                sf.age += deltaTime;
            }
            std::erase_if(
                sliceFlashes,
                [](const SliceFlash& sf) { return sf.age >= sf.duration; }
            );
            if (!viewState.paused)
            {
                totalAnimSeconds += deltaTime;
            }

            for (ShockwaveFX& fx : shockwaves)
            {
                fx.age += deltaTime;
            }
            std::erase_if(
                shockwaves,
                [](const ShockwaveFX& fx) { return fx.age >= fx.duration; }
            );

            if (viewState.isReplaying && viewState.replayPlaying && recorder.hasReplay())
            {
                constexpr float kReplayStep = 1.0f / 60.0f;
                replayPlaybackAccum += deltaTime * std::clamp(viewState.timeScale, 0.1f, 2.5f);
                while (replayPlaybackAccum >= kReplayStep)
                {
                    replayPlaybackAccum -= kReplayStep;
                    if (viewState.replayCursor + 1 < recorder.getFrameCount())
                    {
                        ++viewState.replayCursor;
                        recorder.applyFrameToWorld(viewState.replayCursor, world);
                    }
                    else
                    {
                        viewState.replayPlaying = false;
                        break;
                    }
                }
            }
            else if (!viewState.paused && !viewState.isReplaying)
            {
                constexpr float kFixedDt = 1.0f / 60.0f;
                simAccumulator += deltaTime * std::clamp(viewState.timeScale, 0.05f, 2.5f);
                int substeps = 0;
                while (simAccumulator >= kFixedDt && substeps < 6)
                {
                    if (isFieldActive)
                    {
                        applyContinuousFieldForce(
                            bodies,
                            removedBodies,
                            fieldCursorWorld,
                            viewState.forceField.strength,
                            viewState.forceField.radius,
                            viewState.activeTool == WorkbenchTool::Vortex
                        );
                    }
                    if (viewState.activeTool == WorkbenchTool::PourFluid)
                    {
                        int pmx = 0;
                        int pmy = 0;
                        const Uint32 buttons = SDL_GetMouseState(&pmx, &pmy);
                        if ((buttons & SDL_BUTTON(SDL_BUTTON_LEFT)) != 0 &&
                            !editorUI.isPointerOverUI(pmx, pmy))
                        {
                            const Vector2 pourWorld = renderer.screenToWorld(pmx, pmy);
                            world.getSPHFluid().emitStream(
                                pourWorld,
                                0.18f,
                                6,
                                static_cast<SPHMaterial>(std::clamp(viewState.sphMaterial, 0, 3)),
                                Vector2(0.0f, 1.7f)
                            );
                        }
                    }
                    if (!activeRobotArms.empty())
                    {
                        int ikx = 0;
                        int iky = 0;
                        SDL_GetMouseState(&ikx, &iky);
                        const Vector2 ikCursor = renderer.screenToWorld(ikx, iky);
                        const bool cursorOnCanvas = !editorUI.isPointerOverUI(ikx, iky);
                        const auto& liveBodies = world.getBodies();
                        for (RoboticArmHandle& arm : activeRobotArms)
                        {
                            if (arm.base == nullptr || arm.upperArm == nullptr || arm.foreArm == nullptr ||
                                removedBodies.contains(arm.base) || removedBodies.contains(arm.upperArm) || removedBodies.contains(arm.foreArm) ||
                                std::find(liveBodies.begin(), liveBodies.end(), arm.base) == liveBodies.end() ||
                                std::find(liveBodies.begin(), liveBodies.end(), arm.upperArm) == liveBodies.end() ||
                                std::find(liveBodies.begin(), liveBodies.end(), arm.foreArm) == liveBodies.end())
                            {
                                continue;
                            }
                            if (viewState.armIKFollowCursor && cursorOnCanvas)
                            {
                                arm.target = ikCursor;
                                arm.ikEnabled = true;
                            }
                            PhysicsAssembler::updateRoboticArmIK(arm);
                        }
                    }

                    // Apply upward air-current force to bodies inside a sensor trigger.
                    for (const auto& overlap : world.getActiveSensorOverlaps())
                    {
                        if (overlap.other != nullptr &&
                            overlap.other->getInverseMass() > 0.0f)
                        {
                            overlap.other->applyForce(
                                Vector2(0.0f, -15.5f * overlap.other->getMass())
                            );
                        }
                    }

                    // Apply RCS attitude jets from A/D keys (without modifiers) on the selected body.
                    {
                        const SDL_Keymod mods = SDL_GetModState();
                        const bool noMods = ((mods & (KMOD_CTRL | KMOD_SHIFT | KMOD_ALT)) == 0);
                        const Uint8* kb = SDL_GetKeyboardState(nullptr);
                        const int rcsCmd = noMods
                            ? ((kb[SDL_SCANCODE_A] ? -1 : 0) + (kb[SDL_SCANCODE_D] ? 1 : 0))
                            : 0;
                        if (viewState.playModeEnabled)
                        {
                            world.setTriggerKeyState(0, kb[SDL_SCANCODE_W] != 0);
                            world.setTriggerKeyState(1, kb[SDL_SCANCODE_A] != 0);
                            world.setTriggerKeyState(2, kb[SDL_SCANCODE_S] != 0);
                            world.setTriggerKeyState(3, kb[SDL_SCANCODE_D] != 0);
                            world.setTriggerKeyState(4, kb[SDL_SCANCODE_SPACE] != 0);
                            world.setTriggerKeyState(5, kb[SDL_SCANCODE_UP] != 0);
                            world.setTriggerKeyState(6, kb[SDL_SCANCODE_DOWN] != 0);
                            world.setTriggerKeyState(7, kb[SDL_SCANCODE_LEFT] != 0);
                            world.setTriggerKeyState(8, kb[SDL_SCANCODE_RIGHT] != 0);
                            world.setTriggerKeyState(9, kb[SDL_SCANCODE_E] != 0);
                        }
                        else
                        {
                            world.clearTriggerKeys();
                        }
                        for (PhysicsWorld::BodyThruster* t : world.getThrusters())
                        {
                            if (t == nullptr || !t->isRCS || t->body == nullptr || removedBodies.contains(t->body))
                            {
                                continue;
                            }
                            if (selectedBody != nullptr && t->body != selectedBody)
                            {
                                t->enabled = false;
                                continue;
                            }
                            const float localTorque =
                                t->localPoint.x * t->localDirection.y -
                                t->localPoint.y * t->localDirection.x;
                            if (rcsCmd != 0 && localTorque * static_cast<float>(rcsCmd) > 1e-4f)
                            {
                                t->enabled = true;
                            }
                            else
                            {
                                t->enabled = false;
                            }
                        }
                    }

                    world.update(kFixedDt);
                    flushPendingFractures();

                    // Live spatial collision audio (top 3 loudest impacts per substep prevents collapse mud)
                    struct ImpactCandidate { const PhysicsWorld::CollisionEvent* ev; float imp; };
                    std::vector<ImpactCandidate> loudImpacts;
                    loudImpacts.reserve(8);
                    for (const PhysicsWorld::CollisionEvent& ev : world.getCollisionBeginEvents())
                    {
                        const bool aSnd = (ev.bodyA != nullptr) && ev.bodyA->isSoundEnabled();
                        const bool bSnd = (ev.bodyB != nullptr) && ev.bodyB->isSoundEnabled();
                        if (!aSnd && !bSnd)
                        {
                            continue;
                        }
                        const float imp = std::fabs(ev.normalImpulse);
                        if (imp > 1.15f)
                        {
                            loudImpacts.push_back(ImpactCandidate{ &ev, imp });
                        }
                    }
                    std::sort(loudImpacts.begin(), loudImpacts.end(), [](const ImpactCandidate& a, const ImpactCandidate& b)
                    {
                        return a.imp > b.imp;
                    });
                    const std::size_t maxPerStep = std::min<std::size_t>(3, loudImpacts.size());
                    for (std::size_t ci = 0; ci < maxPerStep; ++ci)
                    {
                        const PhysicsWorld::CollisionEvent& ev = *loudImpacts[ci].ev;
                        const float imp = loudImpacts[ci].imp;
                        const bool aSnd = (ev.bodyA != nullptr) && ev.bodyA->isSoundEnabled();
                        const bool bSnd = (ev.bodyB != nullptr) && ev.bodyB->isSoundEnabled();
                        const float vol = std::clamp((imp - 0.85f) / 14.0f, 0.12f, 0.92f);
                        const float massRef = std::max(
                            (ev.bodyA && ev.bodyA->isDynamic()) ? ev.bodyA->getMass() : 0.0f,
                            (ev.bodyB && ev.bodyB->isDynamic()) ? ev.bodyB->getMass() : 0.0f
                        );
                        const float massPitch = std::clamp(1.18f - massRef * 0.04f, 0.72f, 1.24f);

                        auto pickSoundOwner = [&]() -> const RigidBody*
                        {
                            if (aSnd && ev.bodyA->isDynamic() && (!ev.bodyA->getCustomImpactSoundPath().empty() || ev.bodyA->getSoundMaterial() != 0))
                                return ev.bodyA;
                            if (bSnd && ev.bodyB->isDynamic() && (!ev.bodyB->getCustomImpactSoundPath().empty() || ev.bodyB->getSoundMaterial() != 0))
                                return ev.bodyB;
                            if (aSnd && !ev.bodyA->getCustomImpactSoundPath().empty())
                                return ev.bodyA;
                            if (bSnd && !ev.bodyB->getCustomImpactSoundPath().empty())
                                return ev.bodyB;
                            if (aSnd && ev.bodyA->getSoundMaterial() != 0)
                                return ev.bodyA;
                            if (bSnd && ev.bodyB->getSoundMaterial() != 0)
                                return ev.bodyB;
                            return nullptr;
                        };
                        const RigidBody* owner = pickSoundOwner();
                        SoundMaterial mat = autoImpactMaterial(ev.bodyA, ev.bodyB);
                        if (owner != nullptr && owner->getSoundMaterial() > 0)
                        {
                            mat = static_cast<SoundMaterial>(owner->getSoundMaterial() - 1);
                        }
                        const SoundPlayParams sp = makeSpatialParams(ev.contactPoint, vol, massPitch, mat);
                        if (owner != nullptr && !owner->getCustomImpactSoundPath().empty())
                        {
                            soundEngine.playCustomFile(owner->getCustomImpactSoundPath(), SoundEvent::Impact, sp);
                        }
                        else
                        {
                            soundEngine.play(SoundEvent::Impact, sp);
                        }
                        if (imp > 2.2f)
                        {
                            const SDL_Color rCol = (imp > 10.0f)
                                ? SDL_Color{ 248, 178, 56, 255 }
                                : SDL_Color{ 86, 198, 240, 255 };
                            emitAcousticRipple(ev.contactPoint, std::clamp(0.7f + imp * 0.14f, 0.85f, 3.2f), 0.38f, rCol);
                        }
                    }

                    // Portal warp chime & TriggerRule blip rising-edge detection
                    for (const PhysicsWorld::PortalPair* pp : world.getPortalPairs())
                    {
                        if (pp == nullptr) continue;
                        const float prev = prevPortalFlash[pp];
                        if (pp->flashTimer > prev + 0.08f)
                        {
                            soundEngine.play(SoundEvent::Portal, makeSpatialParams(pp->centerA, 0.65f, 1.0f));
                            emitAcousticRipple(pp->centerA, 2.2f, 0.42f, SDL_Color{ 56, 224, 196, 255 });
                        }
                        prevPortalFlash[pp] = pp->flashTimer;
                    }
                    for (const PhysicsWorld::TriggerRule* tr : world.getTriggerRules())
                    {
                        if (tr == nullptr) continue;
                        const float prev = prevTriggerFlash[tr];
                        if (tr->flashTimer > prev + 0.08f)
                        {
                            const Vector2 wp = (tr->targetBody != nullptr)
                                ? tr->targetBody->getPosition()
                                : ((tr->sourceBody != nullptr) ? tr->sourceBody->getPosition() : viewState.cameraCenterWorld);
                            soundEngine.play(SoundEvent::Trigger, makeSpatialParams(wp, 0.45f, 1.05f));
                        }
                        prevTriggerFlash[tr] = tr->flashTimer;
                    }

                    // Continuous rocket thruster roar scaled by active thrust & slow-mo time scale
                    float maxThrustLevel = 0.0f;
                    for (const PhysicsWorld::BodyThruster* t : world.getThrusters())
                    {
                        if (t == nullptr || !t->enabled || t->body == nullptr || removedBodies.contains(t->body)) continue;
                        if (t->fuelCapacity > 0.0f && t->fuelRemaining <= 0.0f) continue;
                        maxThrustLevel = std::max(maxThrustLevel, std::clamp(t->thrustForce / 45.0f, 0.25f, 1.0f));
                    }
                    soundEngine.setThrusterLevel(maxThrustLevel, std::clamp(viewState.timeScale, 0.4f, 1.5f));

                    if (viewState.vfxEnabled)
                    {
                        for (const PhysicsWorld::BodyThruster* t : world.getThrusters())
                        {
                            if (t == nullptr || !t->enabled || t->body == nullptr || removedBodies.contains(t->body)) continue;
                            if (t->fuelCapacity > 0.0f && t->fuelRemaining <= 0.0f) continue;
                            const Vector2 origin = t->body->getWorldPoint(t->localPoint);
                            const Vector2 exDir = t->body->getWorldVector(t->localDirection * -1.0f);
                            vfx.emitExhaustPlume(origin, exDir, std::clamp(t->thrustForce / 45.0f, 0.5f, 2.0f), true);
                        }
                        for (const PhysicsWorld::CollisionEvent& ev : world.getCollisionBeginEvents())
                        {
                            if (std::fabs(ev.normalImpulse) > 5.0f)
                            {
                                vfx.emitSparks(ev.contactPoint, ev.normal, 7, std::clamp(std::fabs(ev.normalImpulse) * 0.55f, 3.5f, 9.0f));
                            }
                        }
                    }
                    if (viewState.motionTrailsEnabled)
                    {
                        for (RigidBody* b : world.getBodies())
                        {
                            if (b == nullptr || !b->isDynamic() || removedBodies.contains(b)) continue;
                            const float spd = b->getVelocity().magnitude();
                            if (b == selectedBody || b->isAerodynamicsEnabled() || spd > 2.2f)
                            {
                                vfx.recordTrailPoint(b, b->getPosition(), spd);
                            }
                        }
                    }
                    vfx.update(kFixedDt, world.getGravity());
                    for (const SPHReactionEvent& rx : world.getSPHFluid().drainReactionEvents())
                    {
                        if (rx.type == SPHReactionType::Steam)
                        {
                            if (viewState.vfxEnabled) vfx.emitSteam(rx.position, 2, rx.intensity);
                            soundEngine.play(SoundEvent::SteamSplash, makeSpatialParams(rx.position, 0.28f * std::clamp(rx.intensity, 0.4f, 1.4f), 1.08f));
                        }
                        else if (rx.type == SPHReactionType::FireDouse)
                        {
                            if (viewState.vfxEnabled) vfx.emitSteam(rx.position, 6, 1.5f);
                            soundEngine.play(SoundEvent::SteamSplash, makeSpatialParams(rx.position, 0.62f, 0.92f));
                        }
                        else if (rx.type == SPHReactionType::OilIgnition)
                        {
                            if (viewState.vfxEnabled) vfx.emitFirePuff(rx.position, 2, rx.intensity);
                            soundEngine.play(SoundEvent::Blast, makeSpatialParams(rx.position, 0.24f, 1.45f));
                        }
                    }
                    totalSimSeconds += kFixedDt;
                    recorder.pushTelemetry(world, totalSimSeconds);
                    if (recorder.isRecording())
                    {
                        recorder.captureFrame(world, totalSimSeconds);
                    }
                    simAccumulator -= kFixedDt;
                    ++substeps;
                }

                diagnosticTimer += deltaTime;
                if (diagnosticTimer >= 1.0f)
                {
                    diagnosticTimer = 0.0f;
                    if (!bodies.empty() && bodies.size() > removedBodies.size())
                    {
                        printDiagnostics(bodies, world.getLastStepStats());
                    }
                }
            }

            flushPendingFractures();
            if (viewState.cameraTrackSelected && selectedBody != nullptr && !removedBodies.contains(selectedBody))
            {
                const float blend = std::clamp(1.0f - std::exp(-8.0f * deltaTime), 0.0f, 1.0f);
                viewState.cameraCenterWorld =
                    viewState.cameraCenterWorld +
                    (selectedBody->getPosition() - viewState.cameraCenterWorld) * blend;
            }
            syncRendererOptions();
            const SDL_Rect canvasRect = syncCanvasLayout();

            if (viewState.lightMode)
            {
                renderer.beginFrame(236, 241, 247);
            }
            else
            {
                renderer.beginFrame(17, 20, 26);
            }

            // Clip physics world rendering strictly to the canvas area.
            renderer.setViewportClip(&canvasRect);

            if (viewState.showGrid)
            {
                renderer.drawWorldGrid(canvasRect, 0.5f, 1.0f, viewState.lightMode);
            }

            if (viewState.arenaBoundsEnabled)
            {
                const Vector2 roomTopLeft = renderer.worldToScreen(Vector2(1.0f, 0.0f));
                const Vector2 roomBottomRight = renderer.worldToScreen(Vector2(19.0f, 12.0f));
                const SDL_Rect arenaRect{
                    static_cast<int>(roomTopLeft.x),
                    static_cast<int>(roomTopLeft.y),
                    static_cast<int>(roomBottomRight.x - roomTopLeft.x),
                    static_cast<int>(roomBottomRight.y - roomTopLeft.y)
                };
                SDL_SetRenderDrawColor(renderer.getSDLRenderer(), 52, 60, 76, 255);
                SDL_RenderDrawRect(renderer.getSDLRenderer(), &arenaRect);

                renderer.drawPlane(floor);
                renderer.drawPlane(leftWall);
                renderer.drawPlane(rightWall);
            }

            for (const PhysicsWorld::GravityWell* gw : world.getGravityWells())
            {
                if (gw != nullptr && (gw->body == nullptr || !removedBodies.contains(gw->body)))
                {
                    renderer.drawGravityWell(*gw);
                }
            }

            if (viewState.drawOrbitPredictions && !world.getGravityWells().empty())
            {
                if (selectedBody != nullptr && !removedBodies.contains(selectedBody) && selectedBody->isDynamic())
                {
                    const PhysicsWorld::OrbitPrediction pred = world.computeOrbitPrediction(*selectedBody);
                    renderer.drawOrbitPrediction(pred);
                }
                else
                {
                    for (const RigidBody& body : bodies)
                    {
                        if (!removedBodies.contains(&body) && body.isDynamic())
                        {
                            const PhysicsWorld::OrbitPrediction pred = world.computeOrbitPrediction(body, 56);
                            renderer.drawOrbitPrediction(pred);
                        }
                    }
                }
            }

            for (const PhysicsWorld::FluidVolume* fluid : world.getFluidVolumes())
            {
                if (fluid != nullptr)
                {
                    renderer.drawFluidVolume(*fluid, totalAnimSeconds);
                    if (fluid == selectedFluidVolume)
                    {
                        renderer.drawFluidVolumeSelection(*fluid);
                    }
                }
            }
            for (const PhysicsWorld::MagneticField* mf : world.getMagneticFields())
            {
                if (mf != nullptr)
                {
                    renderer.drawMagneticField(*mf, totalAnimSeconds, false);
                }
            }
            for (const PhysicsWorld::TimeZone* tz : world.getTimeZones())
            {
                if (tz != nullptr)
                {
                    renderer.drawTimeZone(*tz, totalAnimSeconds);
                }
            }
            for (const PhysicsWorld::PortalPair* pp : world.getPortalPairs())
            {
                if (pp != nullptr)
                {
                    renderer.drawPortalPair(*pp, totalAnimSeconds);
                }
            }
            for (const PhysicsWorld::TriggerRule* tr : world.getTriggerRules())
            {
                if (tr != nullptr)
                {
                    renderer.drawTriggerWire(*tr, totalAnimSeconds);
                }
            }
            renderer.drawCoulombLinks(world);
            renderer.drawSPHFluid(world.getSPHFluid(), totalAnimSeconds);
            renderer.drawVFX(vfx, viewState.motionTrailsEnabled, viewState.vfxEnabled);
            viewState.sphParticleCount = world.getSPHFluid().size();
            viewState.magneticFieldCount = world.getMagneticFields().size();
            viewState.portalPairCount = world.getPortalPairs().size();
            viewState.timeZoneCount = world.getTimeZones().size();
            viewState.triggerRuleCount = world.getTriggerRules().size();
            viewState.coulombConstant = world.getCoulombConstant();
            if (viewState.activeTool == WorkbenchTool::SketchTerrain && !terrainSketchPoints.empty())
            {
                int mx = 0;
                int my = 0;
                SDL_GetMouseState(&mx, &my);
                Vector2 cursorWorld = renderer.screenToWorld(mx, my);
                const bool hoverCanvas = !editorUI.isPointerOverUI(mx, my) && !isSketchingFreehand;
                renderer.drawTerrainSketchPreview(
                    terrainSketchPoints,
                    hoverCanvas ? &cursorWorld : nullptr,
                    viewState.sketchClosedLoop
                );
            }

            std::size_t activeBodyCount = 0;
            for (const RigidBody& body : bodies)
            {
                if (removedBodies.contains(&body))
                {
                    continue;
                }
                ++activeBodyCount;
                renderer.drawBody(body);
                renderer.drawChargeBadge(body);
                renderer.drawThermalOverlay(body, totalAnimSeconds);

                if (conveyorSpeeds.contains(&body))
                {
                    const float speed = conveyorSpeeds.at(&body);
                    const WorldAABB box = BroadPhase::computeBodyAABB(body);
                    const float dir = (speed >= 0.0f) ? 1.0f : -1.0f;
                    const float y = box.min.y - 0.08f;
                    const float stepX = 0.7f;
                    const float shift = std::fmod(totalAnimSeconds * std::fabs(speed) * 0.45f, stepX);
                    for (float x = box.min.x + 0.35f + (dir > 0 ? shift : stepX - shift);
                         x <= box.max.x - 0.35f;
                         x += stepX)
                    {
                        const Vector2 tip(x + dir * 0.14f, y);
                        renderer.drawLineWorld(Vector2(x - dir * 0.10f, y - 0.08f), tip, SDL_Color{ 255, 200, 70, 235 });
                        renderer.drawLineWorld(Vector2(x - dir * 0.10f, y + 0.08f), tip, SDL_Color{ 255, 200, 70, 235 });
                    }
                }
                if (oneWayPlatforms.contains(&body))
                {
                    const WorldAABB box = BroadPhase::computeBodyAABB(body);
                    for (float x = box.min.x; x < box.max.x; x += 0.45f)
                    {
                        const float xEnd = std::min(box.max.x, x + 0.28f);
                        renderer.drawLineWorld(Vector2(x, box.min.y - 0.03f), Vector2(xEnd, box.min.y - 0.03f), SDL_Color{ 70, 235, 160, 240 });
                    }
                }
            }

            for (const PhysicsWorld::KinematicDriver* kd : world.getKinematicDrivers())
            {
                if (kd != nullptr &&
                    kd->body != nullptr &&
                    !removedBodies.contains(kd->body))
                {
                    renderer.drawKinematicDriverPath(*kd, kd->body == selectedBody);
                }
            }

            for (const PhysicsWorld::BodyThruster* thruster : world.getThrusters())
            {
                if (thruster != nullptr &&
                    thruster->body != nullptr &&
                    !removedBodies.contains(thruster->body))
                {
                    renderer.drawThruster(*thruster, totalAnimSeconds);
                }
            }

            for (const SoftBody& sb : softBodies)
            {
                if (!removedSoftBodies.contains(&sb))
                {
                    renderer.drawSoftBody(sb);
                }
            }

            auto isJointActive = [&](const auto& joint)
            {
                return !removedBodies.contains(joint.getBodyA()) &&
                       !removedBodies.contains(joint.getBodyB());
            };

            for (const DistanceJoint* joint : world.getDistanceJoints())
            {
                if (joint != nullptr && isJointActive(*joint)) renderer.drawDistanceJoint(*joint);
            }
            for (const RevoluteJoint* joint : world.getRevoluteJoints())
            {
                if (joint != nullptr && isJointActive(*joint)) renderer.drawRevoluteJoint(*joint);
            }
            for (const WeldJoint* joint : world.getWeldJoints())
            {
                if (joint != nullptr && isJointActive(*joint)) renderer.drawWeldJoint(*joint);
            }
            for (const PrismaticJoint* joint : world.getPrismaticJoints())
            {
                if (joint != nullptr && isJointActive(*joint)) renderer.drawPrismaticJoint(*joint);
            }
            for (const PulleyJoint* joint : world.getPulleyJoints())
            {
                if (joint != nullptr && isJointActive(*joint)) renderer.drawPulleyJoint(*joint);
            }
            for (const GearJoint* joint : world.getGearJoints())
            {
                if (joint == nullptr) continue;
                const auto connected = joint->getConnectedBodies();
                const bool ok = std::none_of(
                    connected.begin(),
                    connected.end(),
                    [&](RigidBody* b) { return removedBodies.contains(b); }
                );
                if (ok) renderer.drawGearJoint(*joint);
            }
            for (const WheelJoint* joint : world.getWheelJoints())
            {
                if (joint != nullptr && isJointActive(*joint)) renderer.drawWheelJoint(*joint);
            }
            for (const PhysicsWorld::CutJointRemnant& remnant : world.getCutJointRemnants())
            {
                renderer.drawCutJointRemnant(remnant);
            }
            for (const PhysicsWorld::StageDecoupler* dec : world.getStageDecouplers())
            {
                if (dec != nullptr)
                {
                    renderer.drawStageDecoupler(*dec);
                }
            }

            renderer.drawContactGizmos(world.getLastContactDebugInfo());

            Renderer::GizmoMode activeGizmoMode = Renderer::GizmoMode::Compact;
            if (viewState.activeTool == WorkbenchTool::Move) activeGizmoMode = Renderer::GizmoMode::Move;
            else if (viewState.activeTool == WorkbenchTool::Rotate) activeGizmoMode = Renderer::GizmoMode::Rotate;
            else if (viewState.activeTool == WorkbenchTool::Scale) activeGizmoMode = Renderer::GizmoMode::Scale;

            if (selectedBody != nullptr && !removedBodies.contains(selectedBody))
            {
                renderer.drawSelectionHighlight(*selectedBody);
                Vector2 rotH, resH;
                Renderer::getBodyGizmoHandles(*selectedBody, rotH, resH);
                const float moveAxisLen = std::clamp((resH - selectedBody->getPosition()).magnitude() * 1.05f, 0.85f, 2.5f);
                const int activeAxis = (gizmoDragMode == GizmoDragMode::MoveRigid)
                    ? (gizmoMoveAxisLock == 0 ? 3 : gizmoMoveAxisLock)
                    : 0;
                renderer.drawTransformGizmo(
                    selectedBody->getPosition(),
                    rotH,
                    resH,
                    gizmoDragMode == GizmoDragMode::RotateRigid,
                    gizmoDragMode == GizmoDragMode::ResizeRigid,
                    activeGizmoMode,
                    moveAxisLen,
                    activeAxis
                );
            }
            else if (selectedSoftBody != nullptr && !removedSoftBodies.contains(selectedSoftBody))
            {
                renderer.drawSoftBodySelectionHighlight(*selectedSoftBody);
                const float dispAngle =
                    (softBodyAnglesDeg.contains(selectedSoftBody) ? softBodyAnglesDeg[selectedSoftBody] : 0.0f) *
                    kDegToRad;
                Vector2 rotH, resH, centerW;
                Renderer::getSoftBodyGizmoHandles(*selectedSoftBody, dispAngle, rotH, resH, centerW);
                const float moveAxisLen = std::clamp((resH - centerW).magnitude() * 1.05f, 0.85f, 2.5f);
                const int activeAxis = (gizmoDragMode == GizmoDragMode::MoveSoft)
                    ? (gizmoMoveAxisLock == 0 ? 3 : gizmoMoveAxisLock)
                    : 0;
                renderer.drawTransformGizmo(
                    centerW,
                    rotH,
                    resH,
                    gizmoDragMode == GizmoDragMode::RotateSoft,
                    gizmoDragMode == GizmoDragMode::ResizeSoft,
                    activeGizmoMode,
                    moveAxisLen,
                    activeAxis
                );
            }

            if (dragJoint)
            {
                renderer.drawDragTether(
                    dragJoint->getWorldAnchorB(),
                    dragJoint->getWorldAnchorA()
                );
            }

            if (pendingJointBodyA != nullptr)
            {
                int mx = 0;
                int my = 0;
                SDL_GetMouseState(&mx, &my);
                const Vector2 cursorWorld = renderer.screenToWorld(mx, my);
                renderer.drawLineWorld(
                    pendingJointAnchorA,
                    cursorWorld,
                    SDL_Color{ 80, 225, 235, 220 }
                );
            }

            for (const ShockwaveFX& fx : shockwaves)
            {
                const float progress = std::clamp(fx.age / fx.duration, 0.0f, 1.0f);
                renderer.drawShockwaveRing(
                    fx.center,
                    fx.maxRadius * progress,
                    1.0f - progress
                );
            }
            for (auto it = acousticRipples.begin(); it != acousticRipples.end(); )
            {
                it->age += deltaTime;
                if (it->age >= it->duration)
                {
                    it = acousticRipples.erase(it);
                }
                else
                {
                    const float p = std::clamp(it->age / it->duration, 0.0f, 1.0f);
                    const float ease = 1.0f - (1.0f - p) * (1.0f - p);
                    renderer.drawAcousticRipple(it->center, it->maxRadius * ease, 1.0f - p, it->color);
                    ++it;
                }
            }
            for (const SliceFlash& sf : sliceFlashes)
            {
                const float alpha = 1.0f - std::clamp(sf.age / sf.duration, 0.0f, 1.0f);
                renderer.drawSliceLinePreview(sf.a, sf.b, alpha);
            }
            if (isSlicingBlade)
            {
                renderer.drawSliceLinePreview(sliceStartWorld, sliceEndWorld, 1.0f);
            }

            if (viewState.activeTool == WorkbenchTool::Blast ||
                viewState.activeTool == WorkbenchTool::Vortex ||
                viewState.activeTool == WorkbenchTool::Repel)
            {
                int mx = 0;
                int my = 0;
                SDL_GetMouseState(&mx, &my);
                if (!editorUI.isPointerOverUI(mx, my))
                {
                    const Vector2 cw = renderer.screenToWorld(mx, my);
                    renderer.drawFieldCursor(
                        cw,
                        viewState.forceField.radius,
                        viewState.activeTool == WorkbenchTool::Vortex
                    );
                }
            }

            if (isAimingLaunch)
            {
                Vector2 previewVel =
                    (launchOriginWorld - launchCurrentWorld) * kLaunchVelocityScale;
                const float speed = previewVel.magnitude();
                if (speed > 120.0f)
                {
                    previewVel = previewVel * (120.0f / speed);
                }
                renderer.drawLaunchTrajectory(
                    launchOriginWorld,
                    previewVel,
                    viewState.gravity
                );
                renderer.drawLaunchPreview(launchOriginWorld, previewVel);

                std::ostringstream oss;
                oss << std::fixed << std::setprecision(1) << previewVel.magnitude() << " m/s";
                const Vector2 sCursor = renderer.worldToScreen(launchCurrentWorld);
                editorUI.getTextRenderer().drawText(
                    static_cast<int>(sCursor.x) + 12,
                    static_cast<int>(sCursor.y) - 18,
                    oss.str(),
                    SDL_Color{ 255, 220, 100, 255 },
                    TextStyle::Mono
                );
            }

            if (isMeasuringRay)
            {
                const RaycastHit hit = world.raycast(measureStartWorld, measureEndWorld);
                renderer.drawRaycast(measureStartWorld, measureEndWorld, hit);
                const float span = (measureEndWorld - measureStartWorld).magnitude();
                std::ostringstream oss;
                oss << std::fixed << std::setprecision(2) << "L=" << span << "m";
                if (hit.hit)
                {
                    const float hitDist = (hit.point - measureStartWorld).magnitude();
                    oss << "  Hit=" << hitDist << "m";
                }
                const Vector2 sCursor = renderer.worldToScreen(measureEndWorld);
                editorUI.getTextRenderer().drawText(
                    static_cast<int>(sCursor.x) + 12,
                    static_cast<int>(sCursor.y) - 18,
                    oss.str(),
                    SDL_Color{ 95, 235, 210, 255 },
                    TextStyle::Mono
                );
            }

            if (viewState.raycastLaserEnabled)
            {
                int mx = 0;
                int my = 0;
                SDL_GetMouseState(&mx, &my);
                const Vector2 rayOrigin(10.0f, 0.5f);
                const Vector2 cursorWorld = renderer.screenToWorld(mx, my);
                Vector2 dir = cursorWorld - rayOrigin;
                dir = dir.squaredMagnitude() > 1e-4f
                    ? dir.normalized()
                    : Vector2(0.0f, 1.0f);
                const Vector2 rayEnd = rayOrigin + dir * 24.0f;
                const RaycastHit hit = world.raycast(rayOrigin, rayEnd);
                renderer.drawRaycast(rayOrigin, rayEnd, hit);
            }

            if (viewState.pendingPrefab != PrefabPlacementType::None)
            {
                int mx = 0;
                int my = 0;
                SDL_GetMouseState(&mx, &my);
                if (!editorUI.isPointerOverUI(mx, my))
                {
                    const Vector2 cw = renderer.screenToWorld(mx, my);
                    float hw = 1.5f;
                    float hh = 0.8f;
                    if (viewState.pendingPrefab == PrefabPlacementType::ClothSheet) { hw = 2.34f; hh = 0.6f; }
                    else if (viewState.pendingPrefab == PrefabPlacementType::Rope) { hw = 1.8f; hh = 0.12f; }
                    else if (viewState.pendingPrefab == PrefabPlacementType::SoftRing) { hw = 0.85f; hh = 0.85f; }
                    else if (viewState.pendingPrefab == PrefabPlacementType::CrateTower) { hw = 0.6f; hh = 1.4f; }
                    else if (viewState.pendingPrefab == PrefabPlacementType::TerrainBowl) { hw = 4.2f; hh = 2.1f; }
                    else if (viewState.pendingPrefab == PrefabPlacementType::ConveyorBelt) { hw = 3.0f; hh = 0.25f; }
                    else if (viewState.pendingPrefab == PrefabPlacementType::OneWayPlatform) { hw = 2.6f; hh = 0.2f; }
                    else if (viewState.pendingPrefab == PrefabPlacementType::PlanetWell) { hw = 3.2f; hh = 3.2f; }
                    else if (viewState.pendingPrefab == PrefabPlacementType::TwoStageRocket) { hw = 0.55f; hh = 1.25f; }

                    const Vector2 tl(cw.x - hw, cw.y - hh);
                    const Vector2 tr(cw.x + hw, cw.y - hh);
                    const Vector2 br(cw.x + hw, cw.y + hh);
                    const Vector2 bl(cw.x - hw, cw.y + hh);
                    const SDL_Color ghostCol{ 72, 220, 245, 210 };
                    renderer.drawLineWorld(tl, tr, ghostCol);
                    renderer.drawLineWorld(tr, br, ghostCol);
                    renderer.drawLineWorld(br, bl, ghostCol);
                    renderer.drawLineWorld(bl, tl, ghostCol);
                }

                const std::string placeHint = "Click canvas to place Prefab (Right-Click / Esc cancels)";
                const int pw = editorUI.getTextRenderer().measureWidth(placeHint, TextStyle::Header);
                const SDL_Rect hintRect{ canvasRect.x + (canvasRect.w - pw - 22) / 2, canvasRect.y + 12, pw + 22, 28 };
                SDL_SetRenderDrawColor(renderer.getSDLRenderer(), 18, 28, 42, 232);
                SDL_RenderFillRect(renderer.getSDLRenderer(), &hintRect);
                SDL_SetRenderDrawColor(renderer.getSDLRenderer(), 56, 200, 240, 230);
                SDL_RenderDrawRect(renderer.getSDLRenderer(), &hintRect);
                editorUI.getTextRenderer().drawText(hintRect.x + 11, hintRect.y + 6, placeHint, SDL_Color{ 185, 242, 255, 255 }, TextStyle::Header);
            }

            if (activeBodyCount == 0 && softBodies.empty())
            {
                editorUI.drawEmptyCanvasHint(renderer.getSDLRenderer(), canvasRect);
            }
            if (statusToastTimer > 0.0f && !statusToastText.empty())
            {
                const int tw = editorUI.getTextRenderer().measureWidth(statusToastText, TextStyle::Header);
                const int toastY = (viewState.pendingPrefab != PrefabPlacementType::None)
                    ? (canvasRect.y + 46)
                    : (canvasRect.y + 12);
                const SDL_Rect toastRect{ canvasRect.x + (canvasRect.w - tw - 22) / 2, toastY, tw + 22, 28 };
                SDL_SetRenderDrawColor(renderer.getSDLRenderer(), 26, 26, 26, 235);
                SDL_RenderFillRect(renderer.getSDLRenderer(), &toastRect);
                SDL_SetRenderDrawColor(renderer.getSDLRenderer(), 71, 114, 179, 230);
                SDL_RenderDrawRect(renderer.getSDLRenderer(), &toastRect);
                editorUI.getTextRenderer().drawText(
                    toastRect.x + 11,
                    toastRect.y + 6,
                    statusToastText,
                    SDL_Color{ 234, 238, 245, 255 },
                    TextStyle::Header
                );
            }

            // Restore full-window clip before drawing Top Bar & Left Studio Panel.
            renderer.setViewportClip(nullptr);

            float linearKE = 0.0f;
            float angularKE = 0.0f;
            computeKineticEnergyBreakdown(bodies, removedBodies, linearKE, angularKE);

            auto findSelectedThruster = [&](RigidBody* target) -> PhysicsWorld::BodyThruster*
            {
                if (target == nullptr)
                {
                    return nullptr;
                }
                for (PhysicsWorld::BodyThruster& t : thrusters)
                {
                    if (t.body == target && !t.isRCS)
                    {
                        return &t;
                    }
                }
                for (PhysicsWorld::BodyThruster& t : thrusters)
                {
                    if (t.body == target)
                    {
                        return &t;
                    }
                }
                return nullptr;
            };
            PhysicsWorld::BodyThruster* activeThruster = findSelectedThruster(selectedBody);
            auto findSelectedGravityWell = [&](RigidBody* target) -> PhysicsWorld::GravityWell*
            {
                if (target == nullptr)
                {
                    return nullptr;
                }
                for (PhysicsWorld::GravityWell& gw : gravityWells)
                {
                    if (gw.body == target && !removedBodies.contains(gw.body))
                    {
                        return &gw;
                    }
                }
                return nullptr;
            };
            PhysicsWorld::GravityWell* activeGravityWell = findSelectedGravityWell(selectedBody);
            auto findSelectedKinematicDriver = [&](RigidBody* target) -> PhysicsWorld::KinematicDriver*
            {
                if (target == nullptr)
                {
                    return nullptr;
                }
                for (PhysicsWorld::KinematicDriver& kd : kinematicDrivers)
                {
                    if (kd.body == target && !removedBodies.contains(kd.body))
                    {
                        return &kd;
                    }
                }
                return nullptr;
            };
            PhysicsWorld::KinematicDriver* activeKinematicDriver = findSelectedKinematicDriver(selectedBody);
            if (activeThruster != nullptr && activeThruster->enabled)
            {
                viewState.selectedThrusterForce = activeThruster->thrustForce;
            }
            if (selectedBody != nullptr)
            {
                viewState.selectedOneWayPlatform = oneWayPlatforms.contains(selectedBody);
                viewState.selectedConveyorSpeed =
                    conveyorSpeeds.contains(selectedBody) ? conveyorSpeeds.at(selectedBody) : 0.0f;
                viewState.selectedMass = std::clamp(
                    selectedBody->isDynamic() ? selectedBody->getMass() : selectedBody->getDynamicMass(),
                    0.20f,
                    25.0f
                );
                viewState.selectedPosX = std::clamp(selectedBody->getPosition().x, -20.0f, 40.0f);
                viewState.selectedPosY = std::clamp(selectedBody->getPosition().y, -15.0f, 25.0f);
                viewState.selectedAngleDeg = wrapDegrees(selectedBody->getRotation() * kRadToDeg);
                viewState.selectedScale = rigidScaleFactors.contains(selectedBody)
                    ? rigidScaleFactors[selectedBody]
                    : 1.0f;

                switch (selectedBody->getColliderType())
                {
                case ColliderType::Circle:
                    viewState.selectedSize = selectedBody->getCollider().getRadius();
                    viewState.selectedWidth = viewState.selectedSize * 2.0f;
                    viewState.selectedHeight = viewState.selectedSize * 2.0f;
                    break;
                case ColliderType::OBB:
                    viewState.selectedWidth = selectedBody->getOBBCollider().getWidth();
                    viewState.selectedHeight = selectedBody->getOBBCollider().getHeight();
                    viewState.selectedSize = std::max(
                        selectedBody->getOBBCollider().getHalfWidth(),
                        selectedBody->getOBBCollider().getHalfHeight()
                    );
                    break;
                case ColliderType::AABB:
                    viewState.selectedWidth = selectedBody->getAABBCollider().getHalfWidth() * 2.0f;
                    viewState.selectedHeight = selectedBody->getAABBCollider().getHalfHeight() * 2.0f;
                    viewState.selectedSize = std::max(
                        selectedBody->getAABBCollider().getHalfWidth(),
                        selectedBody->getAABBCollider().getHalfHeight()
                    );
                    break;
                case ColliderType::Polygon:
                    viewState.selectedSize = selectedBody->getPolygonCollider().getBoundingRadius();
                    viewState.selectedPolySides = std::clamp(
                        static_cast<int>(selectedBody->getPolygonCollider().getVertexCount()),
                        3,
                        8
                    );
                    break;
                case ColliderType::Capsule:
                    viewState.selectedSize = selectedBody->getCapsuleCollider().getRadius();
                    viewState.selectedWidth = selectedBody->getCapsuleCollider().getHalfLength() * 2.0f;
                    break;
                default:
                    break;
                }
            }
            else if (selectedSoftBody != nullptr)
            {
                const Vector2 c = selectedSoftBody->getCenterOfMass();
                viewState.softPosX = std::clamp(c.x, -20.0f, 40.0f);
                viewState.softPosY = std::clamp(c.y, -15.0f, 25.0f);
                viewState.softAngleDeg = softBodyAnglesDeg.contains(selectedSoftBody)
                    ? softBodyAnglesDeg[selectedSoftBody]
                    : 0.0f;
                viewState.softScale = softBodyScales.contains(selectedSoftBody)
                    ? softBodyScales[selectedSoftBody]
                    : 1.0f;
                viewState.softPressure = selectedSoftBody->getPressure();
            }
            else
            {
                viewState.selectedOneWayPlatform = false;
                viewState.selectedConveyorSpeed = 0.0f;
            }

            viewState.isRecordingReplay = recorder.isRecording();
            viewState.replayFrameCount = recorder.getFrameCount();
            if (recorder.isRecording() && viewState.replayFrameCount > 0)
            {
                viewState.replayCursor = viewState.replayFrameCount - 1;
                viewState.replayCurrentTime =
                    recorder.getFrame(viewState.replayCursor).timeSeconds;
            }
            else if (viewState.replayFrameCount > 0 &&
                     viewState.replayCursor < viewState.replayFrameCount)
            {
                viewState.replayCurrentTime =
                    recorder.getFrame(viewState.replayCursor).timeSeconds;
            }

            viewState.workspaceTabs.clear();
            viewState.workspaceTabs.reserve(workspaceTabs.size());
            for (const StoredWorkspaceTab& t : workspaceTabs)
            {
                viewState.workspaceTabs.push_back(WorkspaceTabInfo{ t.title, t.dirty });
            }
            viewState.activeWorkspaceTabIndex = activeTabIndex;
            viewState.currentScenePath = workspaceTabs[static_cast<std::size_t>(activeTabIndex)].filePath;
            viewState.canUndo = !workspaceTabs[static_cast<std::size_t>(activeTabIndex)].undoStack.empty();
            viewState.canRedo = !workspaceTabs[static_cast<std::size_t>(activeTabIndex)].redoStack.empty();
            viewState.hasClipboard = (clipboard.kind != ClipboardData::Kind::None);

            const bool sliderActiveNow = editorUI.isSliderActive();
            if (!wasSliderDragging && sliderActiveNow)
            {
                pendingSliderUndoJson = SceneSerializer::serializeToJson(world, buildSurfaceTags());
            }
            else if (wasSliderDragging && !sliderActiveNow && !pendingSliderUndoJson.empty())
            {
                const std::string afterSliderJson = SceneSerializer::serializeToJson(world, buildSurfaceTags());
                if (afterSliderJson != pendingSliderUndoJson)
                {
                    pushUndoSnapshotString(pendingSliderUndoJson);
                }
                pendingSliderUndoJson.clear();
            }
            wasSliderDragging = sliderActiveNow;

            std::vector<OutlinerEntry> outlinerItems;
            {
                const auto& worldBodies = world.getBodies();
                const auto& worldSoft = world.getSoftBodies();
                const auto& worldDist = world.getDistanceJoints();
                const auto& worldRev = world.getRevoluteJoints();
                const auto& worldWeld = world.getWeldJoints();
                const auto& worldPris = world.getPrismaticJoints();
                const auto& worldPulley = world.getPulleyJoints();
                const auto& worldGear = world.getGearJoints();
                const auto& worldWheel = world.getWheelJoints();
                const auto& worldFluids = world.getFluidVolumes();

                const std::size_t totalJoints =
                    worldDist.size() + worldRev.size() + worldWeld.size() +
                    worldPris.size() + worldPulley.size() + worldGear.size() + worldWheel.size();

                outlinerItems.push_back(OutlinerEntry{
                    OutlinerItemKind::CollectionHeader,
                    0,
                    0,
                    "RigidBodies",
                    std::to_string(activeBodyCount),
                    false,
                    true,
                    false,
                    false
                });
                if (viewState.outlinerShowRigid)
                {
                    int idx = 1;
                    for (RigidBody* b : worldBodies)
                    {
                        if (b == nullptr || b == &studioGroundAnchor || removedBodies.contains(b))
                        {
                            continue;
                        }
                        const char* cname = "Body";
                        switch (b->getColliderType())
                        {
                        case ColliderType::Circle: cname = "Circle"; break;
                        case ColliderType::AABB: cname = "StaticBox"; break;
                        case ColliderType::OBB: cname = "Box"; break;
                        case ColliderType::Polygon: cname = "Polygon"; break;
                        case ColliderType::Capsule: cname = "Capsule"; break;
                        case ColliderType::Compound: cname = "Compound"; break;
                        case ColliderType::Chain: cname = "Chain"; break;
                        }
                        std::string lbl = std::string(cname) + " #" + std::to_string(idx++);
                        if (conveyorSpeeds.contains(b)) lbl += " (Conv)";
                        else if (oneWayPlatforms.contains(b)) lbl += " (1Way)";

                        outlinerItems.push_back(OutlinerEntry{
                            OutlinerItemKind::RigidBody,
                            0,
                            reinterpret_cast<std::uintptr_t>(b),
                            lbl,
                            b->isDynamic() ? (b->isAwake() ? "Dyn" : "Zzz") : (b->isKinematic() ? "Kin" : "Stat"),
                            selectedBody == b,
                            b->isAwake(),
                            b->isDynamic(),
                            true
                        });
                    }
                }

                outlinerItems.push_back(OutlinerEntry{
                    OutlinerItemKind::CollectionHeader,
                    1,
                    0,
                    "SoftBodies",
                    std::to_string(worldSoft.size()),
                    false,
                    true,
                    false,
                    false
                });
                if (viewState.outlinerShowSoft)
                {
                    int idx = 1;
                    for (SoftBody* sb : worldSoft)
                    {
                        if (sb == nullptr || removedSoftBodies.contains(sb))
                        {
                            continue;
                        }
                        const std::string lbl = std::string(sb->isClosedShape() ? "SoftRing #" : "SoftCloth #") + std::to_string(idx++);
                        outlinerItems.push_back(OutlinerEntry{
                            OutlinerItemKind::SoftBody,
                            1,
                            reinterpret_cast<std::uintptr_t>(sb),
                            lbl,
                            std::to_string(sb->getParticles().size()) + "p",
                            selectedSoftBody == sb,
                            true,
                            false,
                            true
                        });
                    }
                }

                outlinerItems.push_back(OutlinerEntry{
                    OutlinerItemKind::CollectionHeader,
                    2,
                    0,
                    "Joints",
                    std::to_string(totalJoints),
                    false,
                    true,
                    false,
                    false
                });
                if (viewState.outlinerShowJoints)
                {
                    int jIdx = 1;
                    for (DistanceJoint* dj : worldDist)
                    {
                        outlinerItems.push_back(OutlinerEntry{
                            OutlinerItemKind::Joint,
                            2,
                            reinterpret_cast<std::uintptr_t>(dj),
                            "Distance #" + std::to_string(jIdx++),
                            dj->getFrequencyHz() > 0.0f ? "Spring" : "Rod",
                            false,
                            true,
                            false,
                            true
                        });
                    }
                    for (RevoluteJoint* rj : worldRev)
                    {
                        outlinerItems.push_back(OutlinerEntry{
                            OutlinerItemKind::Joint,
                            2,
                            reinterpret_cast<std::uintptr_t>(rj),
                            "Hinge #" + std::to_string(jIdx++),
                            rj->isMotorEnabled() ? "Motor" : "Pin",
                            false,
                            true,
                            false,
                            false
                        });
                    }
                    for (WeldJoint* wj : worldWeld)
                    {
                        outlinerItems.push_back(OutlinerEntry{
                            OutlinerItemKind::Joint,
                            2,
                            reinterpret_cast<std::uintptr_t>(wj),
                            "Weld #" + std::to_string(jIdx++),
                            "Rigid",
                            false,
                            true,
                            false,
                            false
                        });
                    }
                    for (PrismaticJoint* pj : worldPris)
                    {
                        outlinerItems.push_back(OutlinerEntry{
                            OutlinerItemKind::Joint,
                            2,
                            reinterpret_cast<std::uintptr_t>(pj),
                            "Slider #" + std::to_string(jIdx++),
                            pj->isMotorEnabled() ? "Motor" : "Axis",
                            false,
                            true,
                            false,
                            false
                        });
                    }
                    for (PulleyJoint* puj : worldPulley)
                    {
                        outlinerItems.push_back(OutlinerEntry{
                            OutlinerItemKind::Joint,
                            2,
                            reinterpret_cast<std::uintptr_t>(puj),
                            "Pulley #" + std::to_string(jIdx++),
                            "Rope",
                            false,
                            true,
                            false,
                            false
                        });
                    }
                    for (GearJoint* gj : worldGear)
                    {
                        outlinerItems.push_back(OutlinerEntry{
                            OutlinerItemKind::Joint,
                            2,
                            reinterpret_cast<std::uintptr_t>(gj),
                            "Gear #" + std::to_string(jIdx++),
                            "Ratio",
                            false,
                            true,
                            false,
                            false
                        });
                    }
                    for (WheelJoint* whj : worldWheel)
                    {
                        outlinerItems.push_back(OutlinerEntry{
                            OutlinerItemKind::Joint,
                            2,
                            reinterpret_cast<std::uintptr_t>(whj),
                            "Wheel #" + std::to_string(jIdx++),
                            whj->isMotorEnabled() ? "Drive" : "Susp",
                            false,
                            true,
                            false,
                            false
                        });
                    }
                }

                outlinerItems.push_back(OutlinerEntry{
                    OutlinerItemKind::CollectionHeader,
                    3,
                    0,
                    "Fluid Zones",
                    std::to_string(worldFluids.size()),
                    false,
                    true,
                    false,
                    false
                });
                if (viewState.outlinerShowFluids)
                {
                    int fIdx = 1;
                    for (PhysicsWorld::FluidVolume* fv : worldFluids)
                    {
                        outlinerItems.push_back(OutlinerEntry{
                            OutlinerItemKind::Fluid,
                            3,
                            reinterpret_cast<std::uintptr_t>(fv),
                            std::string(fv->enableBuoyancy ? "Water Pool #" : "Wind Zone #") + std::to_string(fIdx++),
                            std::to_string(static_cast<int>(std::round(fv->density))) + "d",
                            selectedFluidVolume == fv,
                            true,
                            false,
                            true
                        });
                    }
                }
            }

            const EditorActions actions = editorUI.render(
                renderer.getSDLRenderer(),
                renderer.getWindowWidth(),
                renderer.getWindowHeight(),
                renderer.isFullscreen(),
                viewState,
                selectedBody,
                selectedSoftBody,
                activeThruster,
                activeKinematicDriver,
                activeGravityWell,
                selectedFluidVolume,
                pendingJointBodyA != nullptr,
                world.getLastStepStats(),
                linearKE,
                angularKE,
                recorder.getTelemetry(),
                outlinerItems,
                activeBodyCount,
                world.getSoftBodies().size(),
                smoothedFps,
                &world.getTriggerRules()
            );

            if (activeThruster != nullptr)
            {
                activeThruster->thrustForce = viewState.selectedThrusterForce;
            }

            if (actions.toggleFullscreen)
            {
                renderer.setFullscreen(!renderer.isFullscreen());
            }

            if (actions.requestedSceneIndex >= 0 &&
                actions.requestedSceneIndex < static_cast<int>(ScenePreset::Count))
            {
                recordUndoSnapshot();
                workspaceTabs[static_cast<std::size_t>(activeTabIndex)].filePath.clear();
                loadPreset(static_cast<ScenePreset>(actions.requestedSceneIndex));
            }
            if (actions.newBlankWorkspaceTab)
            {
                createNewBlankTab();
            }
            if (actions.switchWorkspaceTab >= 0)
            {
                switchToWorkspaceTab(actions.switchWorkspaceTab);
            }
            if (actions.closeWorkspaceTab >= 0)
            {
                closeWorkspaceTabAt(actions.closeWorkspaceTab);
            }
            if (actions.undo)
            {
                performUndo();
            }
            if (actions.redo)
            {
                performRedo();
            }
            if (actions.copySelected)
            {
                copySelectionToClipboard();
            }
            if (actions.pasteClipboard)
            {
                int mx = 0;
                int my = 0;
                SDL_GetMouseState(&mx, &my);
                pasteClipboardAt(renderer.screenToWorld(mx, my), !editorUI.isPointerOverUI(mx, my));
            }
            if (actions.togglePause)
            {
                viewState.paused = !viewState.paused;
                syncWindowTitle();
            }
            if (actions.stepFrame && viewState.paused)
            {
                world.update(1.0f / 60.0f);
                totalSimSeconds += 1.0f / 60.0f;
                recorder.pushTelemetry(world, totalSimSeconds);
                if (recorder.isRecording())
                {
                    recorder.captureFrame(world, totalSimSeconds);
                }
            }
            if (actions.resetScene)
            {
                recordUndoSnapshot();
                loadPreset(static_cast<ScenePreset>(viewState.activeSceneIndex));
            }
            if (actions.clearScene)
            {
                recordUndoSnapshot();
                loadPreset(ScenePreset::EmptySandbox);
            }
            if (actions.gravityChanged)
            {
                world.setGravity(viewState.gravity);
                world.wakeAllBodies();
                syncWindowTitle();
            }
            if (actions.solverConfigChanged)
            {
                applySolverSettings();
                syncWindowTitle();
            }
            if (actions.boundsChanged)
            {
                applyWorldBounds();
            }
            if (actions.wakeAllBodies)
            {
                world.wakeAllBodies();
            }
            if (actions.cancelPendingJoint)
            {
                pendingJointBodyA = nullptr;
            }
            if (actions.spawnSoftRing && softBodies.size() < softBodies.capacity())
            {
                recordUndoSnapshot();
                softBodies.push_back(SoftBody::makeSquishyRing(
                    Vector2(10.0f, 4.5f),
                    0.85f * std::clamp(viewState.spawn.scale, 0.5f, 1.5f),
                    14,
                    std::max(0.5f, viewState.spawn.mass),
                    1.05f,
                    0.88f,
                    0.82f,
                    0.06f
                ));
                softBodies.back().setRestitution(viewState.spawn.restitution);
                world.addSoftBody(&softBodies.back());
            }
            if (actions.spawnCloth && softBodies.size() < softBodies.capacity())
            {
                recordUndoSnapshot();
                softBodies.push_back(SoftBody::makeClothGrid(
                    Vector2(7.0f, 3.2f),
                    4,
                    10,
                    0.52f,
                    0.38f,
                    3.6f,
                    true,
                    0.06f,
                    0.96f
                ));
                softBodies.back().setRestitution(0.12f);
                softBodies.back().setFriction(0.65f);
                world.addSoftBody(&softBodies.back());
            }
            if (actions.spawnRope && softBodies.size() < softBodies.capacity())
            {
                recordUndoSnapshot();
                softBodies.push_back(SoftBody::makeRope(
                    Vector2(5.2f, 2.2f),
                    Vector2(8.8f, 2.8f),
                    10,
                    0.8f,
                    true,
                    0.06f,
                    0.98f
                ));
                world.addSoftBody(&softBodies.back());
            }
            if (actions.spawnTower)
            {
                recordUndoSnapshot();
                SpawnConfig crateCfg = viewState.spawn;
                crateCfg.shape = SpawnPresetShape::BoxOBB;
                crateCfg.bodyType = BodyType::Dynamic;
                for (int i = 0; i < 4; ++i)
                {
                    selectedBody = spawnConfiguredBody(
                        world,
                        bodies,
                        crateCfg,
                        Vector2(10.0f, 11.4f - static_cast<float>(i) * (0.75f * crateCfg.scale))
                    );
                }
            }
            if (actions.spawnTerrainBowl && bodies.size() < bodies.capacity())
            {
                recordUndoSnapshot();
                // Half-pipe bowl centered at (10, 5.8) so rotation & scaling pivot around its center
                const ChainCollider bowl = ChainCollider::makeArc(
                    Vector2(0.0f, 0.0f),
                    5.2f,
                    3.14159265f,
                    0.0f,
                    18,
                    false,
                    0.03f
                );
                bodies.emplace_back(0.0f, Vector2(10.0f, 5.8f), bowl, 0.0f, 0.25f);
                applySafeFriction(bodies.back(), 0.2f);
                world.addBody(&bodies.back());
                selectRigid(&bodies.back());
            }
            if (actions.spawnConveyorBelt && bodies.size() < bodies.capacity())
            {
                recordUndoSnapshot();
                bodies.emplace_back(0.0f, Vector2(9.5f, 9.2f), OBBCollider(3.4f, 0.25f), 0.0f, 0.1f);
                applySafeFriction(bodies.back(), 0.9f);
                world.addBody(&bodies.back());
                conveyorSpeeds[&bodies.back()] = 3.5f;
                selectRigid(&bodies.back());
                setToast("Spawned Conveyor Belt (3.5 m/s)");
            }
            if (actions.spawnOneWayPlatform && bodies.size() < bodies.capacity())
            {
                recordUndoSnapshot();
                bodies.emplace_back(0.0f, Vector2(10.0f, 7.2f), OBBCollider(2.6f, 0.2f), 0.0f, 0.15f);
                applySafeFriction(bodies.back(), 0.6f);
                world.addBody(&bodies.back());
                oneWayPlatforms.insert(&bodies.back());
                selectRigid(&bodies.back());
                setToast("Spawned One-Way Platform");
            }
            if (actions.selectedTransformChanged && selectedBody != nullptr)
            {
                selectedBody->setPosition(Vector2(viewState.selectedPosX, viewState.selectedPosY));
                applyRigidRotation(*selectedBody, viewState.selectedAngleDeg * kDegToRad);
                selectedBody->setVelocity(Vector2(0.0f, 0.0f));
                selectedBody->setAngularVelocity(0.0f);
            }
            if (actions.selectedScaleChanged && selectedBody != nullptr)
            {
                applyRigidScaleFactor(*selectedBody, viewState.selectedScale);
            }
            if (actions.selectedMassChanged && selectedBody != nullptr)
            {
                selectedBody->setMass(std::max(0.2f, viewState.selectedMass));
            }
            if ((actions.requestedSelectedShape >= 0 ||
                 actions.selectedSizeChanged ||
                 actions.selectedPolySidesChanged) &&
                selectedBody != nullptr)
            {
                if (actions.requestedSelectedShape >= 0)
                {
                    recordUndoSnapshot();
                }
                const float sz = std::clamp(viewState.selectedSize, 0.15f, 4.0f);
                const float w = std::clamp(viewState.selectedWidth, 0.20f, 14.0f);
                const float h = std::clamp(viewState.selectedHeight, 0.15f, 8.0f);
                const ColliderType currentType = selectedBody->getColliderType();
                int targetShape = actions.requestedSelectedShape;
                if (targetShape < 0)
                {
                    if (currentType == ColliderType::Circle) targetShape = 0;
                    else if (currentType == ColliderType::OBB || currentType == ColliderType::AABB) targetShape = 1;
                    else if (currentType == ColliderType::Polygon) targetShape = 2;
                    else if (currentType == ColliderType::Capsule) targetShape = 3;
                }

                if (targetShape == 0)
                {
                    selectedBody->setCircleCollider(CircleCollider(sz));
                }
                else if (targetShape == 1)
                {
                    selectedBody->setOBBCollider(OBBCollider(
                        actions.requestedSelectedShape >= 0 ? sz : (w * 0.5f),
                        actions.requestedSelectedShape >= 0 ? (sz * 0.72f) : (h * 0.5f)
                    ));
                }
                else if (targetShape == 2)
                {
                    const int sides = std::clamp(viewState.selectedPolySides, 3, 8);
                    selectedBody->setPolygonCollider(PolygonCollider::makeRegular(sides, sz));
                }
                else if (targetShape == 3)
                {
                    const float capR = actions.requestedSelectedShape >= 0
                        ? std::max(0.14f, sz * 0.45f)
                        : std::clamp(sz, 0.10f, 2.0f);
                    const float capHL = actions.requestedSelectedShape >= 0
                        ? sz
                        : std::clamp(w * 0.5f, 0.05f, 3.0f);
                    selectedBody->setCapsuleCollider(CapsuleCollider(capR, capHL));
                }
                if (!selectedBody->isStatic()) selectedBody->setAwake(true);
            }
            if (actions.softTransformChanged && selectedSoftBody != nullptr)
            {
                const Vector2 curC = selectedSoftBody->getCenterOfMass();
                const Vector2 targetC(viewState.softPosX, viewState.softPosY);
                if ((targetC - curC).squaredMagnitude() > 1e-8f)
                {
                    selectedSoftBody->translate(targetC - curC);
                }
                const float prevDeg = softBodyAnglesDeg.contains(selectedSoftBody)
                    ? softBodyAnglesDeg[selectedSoftBody]
                    : 0.0f;
                const float deltaDeg = viewState.softAngleDeg - prevDeg;
                if (std::fabs(deltaDeg) > 1e-3f)
                {
                    selectedSoftBody->rotateAround(selectedSoftBody->getCenterOfMass(), deltaDeg * kDegToRad);
                    softBodyAnglesDeg[selectedSoftBody] = viewState.softAngleDeg;
                }
            }
            if (actions.softScaleChanged && selectedSoftBody != nullptr)
            {
                const float prevS = softBodyScales.contains(selectedSoftBody)
                    ? softBodyScales[selectedSoftBody]
                    : 1.0f;
                const float nextS = std::clamp(viewState.softScale, 0.35f, 2.50f);
                const float ratio = nextS / std::max(0.05f, prevS);
                if (std::fabs(ratio - 1.0f) > 1e-4f)
                {
                    selectedSoftBody->scaleAround(selectedSoftBody->getCenterOfMass(), ratio);
                    softBodyScales[selectedSoftBody] = nextS;
                }
            }
            if (actions.toggleSelectedOneWay && selectedBody != nullptr)
            {
                if (viewState.selectedOneWayPlatform)
                {
                    oneWayPlatforms.insert(selectedBody);
                }
                else
                {
                    oneWayPlatforms.erase(selectedBody);
                }
            }
            if (actions.conveyorSpeedChanged && selectedBody != nullptr)
            {
                if (std::fabs(viewState.selectedConveyorSpeed) > 0.05f)
                {
                    conveyorSpeeds[selectedBody] = viewState.selectedConveyorSpeed;
                    selectedBody->setAwake(true);
                    world.wakeAllBodies();
                }
                else
                {
                    conveyorSpeeds.erase(selectedBody);
                }
            }
            if (actions.captureSnapshot)
            {
                sceneSnapshotJson = SceneSerializer::serializeToJson(world, buildSurfaceTags());
                viewState.hasSnapshot = true;
                setToast("Snapshot captured");
            }
            if (actions.restoreSnapshot && !sceneSnapshotJson.empty())
            {
                restoreFromJsonString(sceneSnapshotJson, "Rewound to snapshot");
            }
            if (actions.saveSceneFile)
            {
                saveActiveTabToFile(false);
            }
            if (actions.saveSceneAsFile)
            {
                saveActiveTabToFile(true);
            }
            if (actions.loadSceneFile)
            {
                openSceneDialogIntoActiveTab();
            }
            if (actions.zeroSelectedVelocity && selectedBody != nullptr)
            {
                selectedBody->setVelocity(Vector2(0.0f, 0.0f));
                selectedBody->setAngularVelocity(0.0f);
                selectedBody->setAwake(true);
            }
            if (actions.nudgeSelectedUp && selectedBody != nullptr && selectedBody->getInverseMass() > 0.0f)
            {
                selectedBody->setVelocity(selectedBody->getVelocity() + Vector2(0.0f, -10.0f));
                selectedBody->setAwake(true);
            }
            if (actions.duplicateSelectedBody && (selectedBody != nullptr || selectedSoftBody != nullptr))
            {
                duplicateSelection();
            }
            if (actions.selectLatestBody)
            {
                for (auto it = bodies.rbegin(); it != bodies.rend(); ++it)
                {
                    if (!removedBodies.contains(&(*it)))
                    {
                        selectRigid(&(*it));
                        break;
                    }
                }
            }
            if (actions.selectNextBody)
            {
                const auto& worldBodies = world.getBodies();
                std::vector<RigidBody*> activeList;
                activeList.reserve(worldBodies.size());
                int curPos = -1;
                for (RigidBody* b : worldBodies)
                {
                    if (b != nullptr && b != &studioGroundAnchor && !removedBodies.contains(b))
                    {
                        if (b == selectedBody) curPos = static_cast<int>(activeList.size());
                        activeList.push_back(b);
                    }
                }
                if (!activeList.empty())
                {
                    const int nextPos = (curPos + 1) % static_cast<int>(activeList.size());
                    selectRigid(activeList[static_cast<std::size_t>(nextPos)]);
                }
            }
            if (actions.deselectAll)
            {
                selectedBody = nullptr;
                selectedSoftBody = nullptr;
                selectedFluidVolume = nullptr;
                terrainSketchPoints.clear();
            }
            if (actions.quickSpawnShape >= 0 && actions.quickSpawnShape <= 5)
            {
                recordUndoSnapshot();
                viewState.spawn.shape = static_cast<SpawnPresetShape>(actions.quickSpawnShape);
                selectRigid(spawnConfiguredBody(
                    world,
                    bodies,
                    viewState.spawn,
                    viewState.cameraCenterWorld
                ));
                setToast("Added shape to viewport");
            }
            if (std::fabs(actions.nudgeSelectedRotateDeg) > 1e-4f)
            {
                if (selectedBody != nullptr)
                {
                    recordUndoSnapshot();
                    applyRigidRotation(*selectedBody, selectedBody->getRotation() + actions.nudgeSelectedRotateDeg * kDegToRad);
                }
                else if (selectedSoftBody != nullptr)
                {
                    recordUndoSnapshot();
                    selectedSoftBody->rotateAround(selectedSoftBody->getCenterOfMass(), actions.nudgeSelectedRotateDeg * kDegToRad);
                    softBodyAnglesDeg[selectedSoftBody] = wrapDegrees(
                        (softBodyAnglesDeg.contains(selectedSoftBody) ? softBodyAnglesDeg[selectedSoftBody] : 0.0f) +
                        actions.nudgeSelectedRotateDeg
                    );
                }
            }
            if (std::fabs(actions.nudgeSelectedScaleFactor - 1.0f) > 1e-4f)
            {
                const float factor = actions.nudgeSelectedScaleFactor;
                if (selectedBody != nullptr)
                {
                    recordUndoSnapshot();
                    const float cur = rigidScaleFactors.contains(selectedBody) ? rigidScaleFactors[selectedBody] : 1.0f;
                    applyRigidScaleFactor(*selectedBody, cur * factor);
                }
                else if (selectedSoftBody != nullptr)
                {
                    recordUndoSnapshot();
                    const float cur = softBodyScales.contains(selectedSoftBody) ? softBodyScales[selectedSoftBody] : 1.0f;
                    const float next = std::clamp(cur * factor, 0.35f, 2.50f);
                    const float ratio = next / std::max(0.05f, cur);
                    selectedSoftBody->scaleAround(selectedSoftBody->getCenterOfMass(), ratio);
                    softBodyScales[selectedSoftBody] = next;
                }
            }
            if (actions.toggleSelectedSleep && selectedBody != nullptr)
            {
                selectedBody->setAwake(!selectedBody->isAwake());
            }
            if (actions.resetCamera)
            {
                viewState.cameraZoom = 1.0f;
                viewState.cameraCenterWorld = Vector2(10.0f, 6.0f);
            }
            if (actions.frameAll)
            {
                frameAllObjects();
            }
            if (actions.frameSelected)
            {
                frameSelectedObject();
            }
            if (actions.spawnWaterPool && fluidVolumes.size() < fluidVolumes.capacity())
            {
                recordUndoSnapshot();
                fluidVolumes.push_back(PhysicsWorld::FluidVolume{
                    WorldAABB{ Vector2(1.0f, 8.2f), Vector2(19.0f, 12.0f) },
                    2.4f,
                    2.8f,
                    2.2f,
                    Vector2(0.0f, 0.0f),
                    true
                });
                world.addFluidVolume(&fluidVolumes.back());
                selectFluid(&fluidVolumes.back());
                world.wakeAllBodies();
            }
            if (actions.spawnWindTunnel && fluidVolumes.size() < fluidVolumes.capacity())
            {
                recordUndoSnapshot();
                fluidVolumes.push_back(PhysicsWorld::FluidVolume{
                    WorldAABB{ Vector2(2.0f, 2.0f), Vector2(12.5f, 4.8f) },
                    0.0f,
                    2.5f,
                    0.8f,
                    Vector2(8.0f, 0.0f),
                    false
                });
                world.addFluidVolume(&fluidVolumes.back());
                selectFluid(&fluidVolumes.back());
                world.wakeAllBodies();
            }
            if (actions.clearFluids)
            {
                recordUndoSnapshot();
                world.clearFluidVolumes();
                fluidVolumes.clear();
                selectedFluidVolume = nullptr;
            }
            if (actions.emitSPHPool)
            {
                const int cx = canvasRect.x + canvasRect.w / 2;
                const int cy = canvasRect.y + canvasRect.h / 2;
                const Vector2 centerWorld = renderer.screenToWorld(cx, cy);
                const std::size_t added = world.getSPHFluid().emitBlock(
                    centerWorld + Vector2(0.0f, -1.5f),
                    24,
                    11,
                    0.10f,
                    static_cast<SPHMaterial>(std::clamp(viewState.sphMaterial, 0, 3))
                );
                setToast(added > 0 ? ("Poured " + std::to_string(added) + " SPH particles") : "SPH particle cap reached");
            }
            if (actions.clearSPHParticles)
            {
                world.clearSPHParticles();
                setToast("Cleared SPH particles");
            }
            if (actions.magneticConfigChanged)
            {
                world.setCoulombConstant(viewState.coulombConstant);
                world.wakeAllBodies();
            }
            if (actions.spawnMagneticFieldPos || actions.spawnMagneticFieldNeg)
            {
                if (magneticFields.size() < magneticFields.capacity())
                {
                    recordUndoSnapshot();
                    const int cx = canvasRect.x + canvasRect.w / 2;
                    const int cy = canvasRect.y + canvasRect.h / 2;
                    const Vector2 cw = renderer.screenToWorld(cx, cy);
                    const float sign = actions.spawnMagneticFieldPos ? 1.0f : -1.0f;
                    magneticFields.push_back(PhysicsWorld::MagneticField{
                        WorldAABB{ cw + Vector2(-3.2f, -2.2f), cw + Vector2(3.2f, 2.2f) },
                        sign * std::max(0.5f, viewState.magneticFieldStrength),
                        true
                    });
                    world.addMagneticField(&magneticFields.back());
                    world.wakeAllBodies();
                    setToast(actions.spawnMagneticFieldPos ? "Added B-Field (Out of screen)" : "Added B-Field (Into screen)");
                }
            }
            if (actions.clearMagneticFields)
            {
                recordUndoSnapshot();
                world.clearMagneticFields();
                magneticFields.clear();
                setToast("Cleared magnetic fields");
            }
            if (actions.spawnPortalPair)
            {
                if (portalPairs.size() < portalPairs.capacity())
                {
                    recordUndoSnapshot();
                    const int cx = canvasRect.x + canvasRect.w / 2;
                    const int cy = canvasRect.y + canvasRect.h / 2;
                    const Vector2 cw = renderer.screenToWorld(cx, cy);
                    PhysicsWorld::PortalPair pp;
                    pp.centerA = cw + Vector2(-3.2f, 2.0f);
                    pp.normalA = Vector2(0.0f, -1.0f); // floor portal facing up
                    pp.halfLengthA = 1.15f;
                    pp.centerB = cw + Vector2(3.2f, -2.0f);
                    pp.normalB = Vector2(-0.7071f, 0.7071f); // angled exit launcher
                    pp.halfLengthB = 1.15f;
                    pp.enabled = true;
                    pp.bidirectional = true;
                    pp.exitSpeedBoost = 1.0f;
                    portalPairs.push_back(pp);
                    world.addPortalPair(&portalPairs.back());
                    setToast("Added linked Portal Pair (Cyan <-> Orange)");
                }
            }
            if (actions.clearPortalPairs)
            {
                recordUndoSnapshot();
                world.clearPortalPairs();
                portalPairs.clear();
                setToast("Cleared portal pairs");
            }
            if (actions.spawnSlowMoZone || actions.spawnFastFwdZone)
            {
                if (timeZones.size() < timeZones.capacity())
                {
                    recordUndoSnapshot();
                    const int cx = canvasRect.x + canvasRect.w / 2;
                    const int cy = canvasRect.y + canvasRect.h / 2;
                    const Vector2 cw = renderer.screenToWorld(cx, cy);
                    const float ts = actions.spawnSlowMoZone
                        ? std::clamp(viewState.newTimeZoneScale, 0.1f, 0.9f)
                        : std::clamp(viewState.newTimeZoneScale < 1.1f ? 2.25f : viewState.newTimeZoneScale, 1.1f, 3.0f);
                    timeZones.push_back(PhysicsWorld::TimeZone{
                        WorldAABB{ cw + Vector2(-3.0f, -2.2f), cw + Vector2(3.0f, 2.2f) },
                        ts,
                        true
                    });
                    world.addTimeZone(&timeZones.back());
                    world.wakeAllBodies();
                    setToast(actions.spawnSlowMoZone ? "Added Slow-Mo Time Zone" : "Added Fast-Forward Time Zone");
                }
            }
            if (actions.clearTimeZones)
            {
                recordUndoSnapshot();
                world.clearTimeZones();
                timeZones.clear();
                setToast("Cleared time-dilation zones");
            }
            if (actions.spawnExplosiveBarrel)
            {
                if (bodies.size() < bodies.capacity())
                {
                    recordUndoSnapshot();
                    const int cx = canvasRect.x + canvasRect.w / 2;
                    const int cy = canvasRect.y + canvasRect.h / 2;
                    const Vector2 cw = renderer.screenToWorld(cx, cy);
                    bodies.emplace_back(1.8f, cw, OBBCollider(0.38f, 0.54f), 0.0f, 0.2f);
                    RigidBody& barrel = bodies.back();
                    barrel.setFlammable(true);
                    barrel.setExplosive(true);
                    barrel.setIgnitionTemp(220.0f);
                    barrel.setExplosiveRadius(4.8f);
                    barrel.setExplosiveStrength(32.0f);
                    barrel.setExplosiveFuse(0.55f);
                    barrel.setFracturable(true);
                    barrel.setFractureShardCount(6);
                    world.addBody(&barrel);
                    selectedBody = &barrel;
                    setToast("Spawned Explosive Fuel Barrel");
                }
            }
            if (actions.igniteSelectedBody && selectedBody != nullptr)
            {
                selectedBody->setFlammable(true);
                selectedBody->setTemperature(std::max(selectedBody->getTemperature(), selectedBody->getIgnitionTemp() + 120.0f));
                selectedBody->setBurning(true);
                selectedBody->setBurnTimer(selectedBody->isExplosive() ? selectedBody->getExplosiveFuse() : 6.0f);
                selectedBody->setAwake(true);
                setToast("Ignited body!");
            }
            if (actions.detonateSelectedBody && selectedBody != nullptr)
            {
                recordUndoSnapshot();
                world.detonateBody(selectedBody);
                flushPendingFractures();
                setToast("Detonated!");
            }
            for (const PhysicsWorld::ThermalBlastEvent& be : world.drainThermalBlastEvents())
            {
                shockwaves.push_back(ShockwaveFX{ be.center, 0.0f, 0.42f, be.radius });
                soundEngine.play(SoundEvent::Blast, makeSpatialParams(be.center, 0.95f, 0.95f));
                emitAcousticRipple(be.center, std::max(3.6f, be.radius * 1.15f), 0.62f, SDL_Color{ 248, 118, 48, 255 });
                if (viewState.vfxEnabled)
                {
                    vfx.emitBlastFX(be.center, be.radius);
                }
            }
            if (actions.wireSpaceJumpSelected && selectedBody != nullptr && triggerRules.size() < triggerRules.capacity())
            {
                PhysicsWorld::TriggerRule rule;
                rule.eventType = PhysicsWorld::TriggerEventType::KeyPressed;
                rule.actionType = PhysicsWorld::TriggerActionType::SpawnImpulse;
                rule.targetBody = selectedBody;
                rule.keyCode = 4; // Space
                rule.actionValue = 8.5f;
                triggerRules.push_back(rule);
                world.addTriggerRule(&triggerRules.back());
                viewState.playModeEnabled = true;
                setToast("Wired Space -> Jump (Play Mode ON)");
            }
            if (actions.wireSpaceBlastSelected && selectedBody != nullptr && triggerRules.size() < triggerRules.capacity())
            {
                PhysicsWorld::TriggerRule rule;
                rule.eventType = PhysicsWorld::TriggerEventType::KeyPressed;
                rule.actionType = PhysicsWorld::TriggerActionType::DetonateBlast;
                rule.targetBody = selectedBody;
                rule.keyCode = 4; // Space
                rule.actionValue = 28.0f;
                triggerRules.push_back(rule);
                world.addTriggerRule(&triggerRules.back());
                viewState.playModeEnabled = true;
                setToast("Wired Space -> Blast (Play Mode ON)");
            }
            if (actions.wireTimerStage2 && triggerRules.size() < triggerRules.capacity())
            {
                PhysicsWorld::TriggerRule rule;
                rule.eventType = PhysicsWorld::TriggerEventType::TimerInterval;
                rule.actionType = PhysicsWorld::TriggerActionType::TriggerDecoupler;
                rule.threshold = 2.0f;
                rule.actionValue = 2.0f;
                rule.oneShot = true;
                triggerRules.push_back(rule);
                world.addTriggerRule(&triggerRules.back());
                setToast("Wired 2.0s Timer -> Stage 2 Decouple");
            }
            if (actions.clearTriggerRules)
            {
                world.clearTriggerRules();
                triggerRules.clear();
                setToast("Cleared trigger rules");
            }
            if (actions.addTriggerRulePreset >= 0 && triggerRules.size() < triggerRules.capacity())
            {
                PhysicsWorld::TriggerRule rule;
                switch (actions.addTriggerRulePreset)
                {
                case 0: // Key -> Jump
                    rule.eventType = PhysicsWorld::TriggerEventType::KeyPressed;
                    rule.actionType = PhysicsWorld::TriggerActionType::SpawnImpulse;
                    rule.keyCode = 4;
                    rule.targetBody = selectedBody;
                    rule.actionValue = 8.5f;
                    viewState.playModeEnabled = true;
                    break;
                case 1: // Sensor -> Blast
                    rule.eventType = PhysicsWorld::TriggerEventType::SensorEnter;
                    rule.actionType = PhysicsWorld::TriggerActionType::DetonateBlast;
                    rule.sourceBody = selectedBody;
                    rule.targetBody = selectedBody;
                    rule.actionValue = 28.0f;
                    rule.oneShot = true;
                    break;
                case 2: // Impact -> Blast
                    rule.eventType = PhysicsWorld::TriggerEventType::ImpactThreshold;
                    rule.actionType = PhysicsWorld::TriggerActionType::DetonateBlast;
                    rule.sourceBody = selectedBody;
                    rule.targetBody = selectedBody;
                    rule.threshold = 4.0f;
                    rule.actionValue = 24.0f;
                    rule.oneShot = true;
                    break;
                case 3: // Key -> Thruster
                    rule.eventType = PhysicsWorld::TriggerEventType::KeyPressed;
                    rule.actionType = PhysicsWorld::TriggerActionType::FireThruster;
                    rule.keyCode = 0; // W
                    rule.targetBody = selectedBody;
                    rule.actionValue = 28.0f;
                    viewState.playModeEnabled = true;
                    break;
                case 4: // Timer -> Stage 2
                default:
                    rule.eventType = PhysicsWorld::TriggerEventType::TimerInterval;
                    rule.actionType = PhysicsWorld::TriggerActionType::TriggerDecoupler;
                    rule.threshold = 2.0f;
                    rule.actionValue = 2.0f;
                    rule.oneShot = true;
                    break;
                }
                triggerRules.push_back(rule);
                world.addTriggerRule(&triggerRules.back());
                setToast("Added trigger wire node");
            }
            if (actions.deleteTriggerRuleIndex >= 0 &&
                actions.deleteTriggerRuleIndex < static_cast<int>(triggerRules.size()))
            {
                const int rmIdx = actions.deleteTriggerRuleIndex;
                world.clearTriggerRules();
                triggerRules.erase(triggerRules.begin() + rmIdx);
                for (PhysicsWorld::TriggerRule& tr : triggerRules)
                {
                    world.addTriggerRule(&tr);
                }
                setToast("Deleted trigger wire");
            }
            if (actions.rewireTriggerSourceIndex >= 0 &&
                actions.rewireTriggerTargetIndex >= 0 &&
                actions.rewireTriggerSourceIndex < static_cast<int>(triggerRules.size()) &&
                actions.rewireTriggerTargetIndex < static_cast<int>(triggerRules.size()) &&
                actions.rewireTriggerSourceIndex != actions.rewireTriggerTargetIndex)
            {
                PhysicsWorld::TriggerRule& a = triggerRules[static_cast<std::size_t>(actions.rewireTriggerSourceIndex)];
                PhysicsWorld::TriggerRule& b = triggerRules[static_cast<std::size_t>(actions.rewireTriggerTargetIndex)];
                std::swap(a.actionType, b.actionType);
                std::swap(a.targetBody, b.targetBody);
                std::swap(a.actionValue, b.actionValue);
                a.flashTimer = 0.35f;
                b.flashTimer = 0.35f;
                setToast("Rewired trigger action nodes!");
            }
            if (actions.bindTriggerSourceBodyIndex >= 0 &&
                actions.bindTriggerSourceBodyIndex < static_cast<int>(triggerRules.size()))
            {
                triggerRules[static_cast<std::size_t>(actions.bindTriggerSourceBodyIndex)].sourceBody =
                    actions.bindTriggerClearBody ? nullptr : selectedBody;
                setToast(actions.bindTriggerClearBody ? "Source set to Any" : "Bound Source to selected body");
            }
            if (actions.bindTriggerTargetBodyIndex >= 0 &&
                actions.bindTriggerTargetBodyIndex < static_cast<int>(triggerRules.size()))
            {
                triggerRules[static_cast<std::size_t>(actions.bindTriggerTargetBodyIndex)].targetBody =
                    actions.bindTriggerClearBody ? nullptr : selectedBody;
                setToast(actions.bindTriggerClearBody ? "Target set to Any" : "Bound Target to selected body");
            }
            if (actions.spawnRagdollTemplate)
            {
                recordUndoSnapshot();
                const int cx = canvasRect.x + canvasRect.w / 2;
                const int cy = canvasRect.y + canvasRect.h / 2;
                const Vector2 cw = renderer.screenToWorld(cx, cy);
                const RagdollHandle rd = PhysicsAssembler::spawnRagdoll(world, bodies, revoluteJoints, cw + Vector2(0.0f, -1.0f));
                if (!rd.bodies.empty())
                {
                    selectedBody = rd.bodies[1];
                    setToast("Spawned 11-part Articulated Ragdoll");
                }
            }
            if (actions.spawnRoverTemplate)
            {
                recordUndoSnapshot();
                const int cx = canvasRect.x + canvasRect.w / 2;
                const int cy = canvasRect.y + canvasRect.h / 2;
                const Vector2 cw = renderer.screenToWorld(cx, cy);
                const RoverHandle rv = PhysicsAssembler::spawnSuspensionRover(world, bodies, wheelJoints, cw, 6.0f);
                if (rv.chassis != nullptr)
                {
                    selectedBody = rv.chassis;
                    setToast("Spawned Motorized Suspension Rover");
                }
            }
            if (actions.spawnRobotArmTemplate)
            {
                recordUndoSnapshot();
                const int cx = canvasRect.x + canvasRect.w / 2;
                const int cy = canvasRect.y + canvasRect.h / 2;
                const Vector2 cw = renderer.screenToWorld(cx, cy);
                RoboticArmHandle arm = PhysicsAssembler::spawnRoboticArm(world, bodies, revoluteJoints, cw + Vector2(0.0f, 1.2f));
                if (arm.base != nullptr)
                {
                    activeRobotArms.push_back(arm);
                    viewState.armIKFollowCursor = true;
                    selectedBody = arm.foreArm;
                    setToast("Spawned 2-Bone IK Robotic Arm (Follows Cursor)");
                }
            }
            if (actions.spawnRocketTemplate)
            {
                recordUndoSnapshot();
                const int cx = canvasRect.x + canvasRect.w / 2;
                const int cy = canvasRect.h / 2 + canvasRect.y;
                const Vector2 cw = renderer.screenToWorld(cx, cy);
                const RocketAssemblyHandle rk = PhysicsAssembler::spawnRocketAssembly(world, bodies, weldJoints, thrusters, stageDecouplers, cw);
                if (rk.stage1 != nullptr)
                {
                    selectedBody = rk.stage1;
                    setToast("Spawned 2-Stage Rocket Assembly");
                }
            }
            if (actions.dropShelfPrefabId >= 0)
            {
                recordUndoSnapshot();
                Vector2 wp = renderer.screenToWorld(actions.dropShelfScreenX, actions.dropShelfScreenY);
                if (viewState.snapToGrid)
                {
                    wp.x = std::round(wp.x * 2.0f) * 0.5f;
                    wp.y = std::round(wp.y * 2.0f) * 0.5f;
                }
                const float sc = std::clamp(viewState.spawn.scale, 0.5f, 1.8f);
                switch (actions.dropShelfPrefabId)
                {
                case 0: // Rocket
                {
                    const RocketAssemblyHandle rk = PhysicsAssembler::spawnRocketAssembly(world, bodies, weldJoints, thrusters, stageDecouplers, wp);
                    if (rk.stage1 != nullptr) { selectedBody = rk.stage1; setToast("Dropped 2-Stage Rocket"); }
                    break;
                }
                case 1: // Rover
                {
                    const RoverHandle rv = PhysicsAssembler::spawnSuspensionRover(world, bodies, wheelJoints, wp, 6.0f);
                    if (rv.chassis != nullptr) { selectedBody = rv.chassis; setToast("Dropped Suspension Rover"); }
                    break;
                }
                case 2: // Ragdoll
                {
                    const RagdollHandle rd = PhysicsAssembler::spawnRagdoll(world, bodies, revoluteJoints, wp);
                    if (!rd.bodies.empty()) { selectedBody = rd.bodies[1]; setToast("Dropped Articulated Ragdoll"); }
                    break;
                }
                case 3: // IK Arm
                {
                    RoboticArmHandle arm = PhysicsAssembler::spawnRoboticArm(world, bodies, revoluteJoints, wp);
                    if (arm.base != nullptr)
                    {
                        activeRobotArms.push_back(arm);
                        viewState.armIKFollowCursor = true;
                        selectedBody = arm.foreArm;
                        setToast("Dropped 2-Bone IK Robotic Arm");
                    }
                    break;
                }
                case 4: // Explosive Barrel
                    if (bodies.size() < bodies.capacity())
                    {
                        bodies.emplace_back(1.8f, wp, OBBCollider(0.38f, 0.54f), 0.0f, 0.2f);
                        RigidBody& barrel = bodies.back();
                        barrel.setFlammable(true);
                        barrel.setExplosive(true);
                        barrel.setIgnitionTemp(220.0f);
                        barrel.setExplosiveRadius(4.8f);
                        barrel.setExplosiveStrength(32.0f);
                        barrel.setExplosiveFuse(0.55f);
                        barrel.setFracturable(true);
                        barrel.setFractureShardCount(6);
                        world.addBody(&barrel);
                        selectedBody = &barrel;
                        setToast("Dropped Explosive Fuel Barrel");
                    }
                    break;
                case 5: // Soft Ring
                    if (softBodies.size() < softBodies.capacity())
                    {
                        softBodies.push_back(SoftBody::makeSquishyRing(wp, 0.85f * sc, 14, std::max(0.5f, viewState.spawn.mass), 1.05f, 0.88f, 0.82f, 0.06f));
                        softBodies.back().setRestitution(viewState.spawn.restitution);
                        world.addSoftBody(&softBodies.back());
                        selectSoft(&softBodies.back());
                        softBodyAnglesDeg[selectedSoftBody] = 0.0f;
                        softBodyScales[selectedSoftBody] = 1.0f;
                        setToast("Dropped Soft Ring");
                    }
                    break;
                case 6: // Cloth Sheet
                    if (softBodies.size() < softBodies.capacity())
                    {
                        const Vector2 topLeft(wp.x - 0.5f * 9.0f * 0.52f * sc, wp.y);
                        softBodies.push_back(SoftBody::makeClothGrid(topLeft, 4, 10, 0.52f * sc, 0.38f * sc, 3.6f, true, 0.06f, 0.96f));
                        softBodies.back().setRestitution(0.12f);
                        softBodies.back().setFriction(0.65f);
                        world.addSoftBody(&softBodies.back());
                        selectSoft(&softBodies.back());
                        softBodyAnglesDeg[selectedSoftBody] = 0.0f;
                        softBodyScales[selectedSoftBody] = sc;
                        setToast("Dropped Cloth Sheet");
                    }
                    break;
                case 7: // Rope
                    if (softBodies.size() < softBodies.capacity())
                    {
                        softBodies.push_back(SoftBody::makeRope(wp - Vector2(1.8f * sc, 0.0f), wp + Vector2(1.8f * sc, 0.0f), 10, 1.2f, true, false, 0.06f, 0.98f));
                        world.addSoftBody(&softBodies.back());
                        selectSoft(&softBodies.back());
                        softBodyAnglesDeg[selectedSoftBody] = 0.0f;
                        softBodyScales[selectedSoftBody] = sc;
                        setToast("Dropped Hanging Rope");
                    }
                    break;
                case 8: // Crate Tower
                {
                    SpawnConfig crateCfg = viewState.spawn;
                    crateCfg.shape = SpawnPresetShape::BoxOBB;
                    crateCfg.bodyType = BodyType::Dynamic;
                    for (int i = 0; i < 4; ++i)
                    {
                        selectRigid(spawnConfiguredBody(world, bodies, crateCfg, Vector2(wp.x, wp.y - static_cast<float>(i) * (0.75f * crateCfg.scale))));
                    }
                    setToast("Dropped Crate Tower");
                    break;
                }
                case 9: // Terrain Bowl
                    if (bodies.size() < bodies.capacity())
                    {
                        const ChainCollider bowl = ChainCollider::makeArc(Vector2(0.0f, 0.0f), 4.2f * sc, 3.14159265f, 0.0f, 18, false, 0.03f);
                        bodies.emplace_back(0.0f, wp, bowl, 0.0f, 0.25f);
                        applySafeFriction(bodies.back(), 0.2f);
                        world.addBody(&bodies.back());
                        selectRigid(&bodies.back());
                        setToast("Dropped Terrain Bowl");
                    }
                    break;
                default:
                    break;
                }
            }
            if (actions.clearVFX)
            {
                vfx.clearAll();
                setToast("Cleared VFX & motion trails");
            }
            if (actions.exportCSV)
            {
                std::string csvErr;
                const std::string csvPath = "telemetry_export.csv";
                if (VFXSystem::exportBodyStateCSV(csvPath, totalSimSeconds, world.getBodies(), &csvErr))
                {
                    setToast("Exported " + csvPath);
                }
                else
                {
                    setToast("CSV export failed");
                }
            }
            if (actions.commitTerrainSketch)
            {
                commitTerrainSketchPolyline();
            }
            if (actions.clearTerrainSketch)
            {
                terrainSketchPoints.clear();
                isSketchingFreehand = false;
                setToast("Cleared terrain draft");
            }
            if (actions.applyCollisionFilter && selectedBody != nullptr)
            {
                recordUndoSnapshot();
                selectedBody->setCollisionFilter(actions.newCollisionFilter);
                selectedBody->setAwake(true);
            }
            if (actions.shatterSelectedBody && selectedBody != nullptr)
            {
                recordUndoSnapshot();
                selectedBody->setFracturable(true);
                selectedBody->setMaxFractureDepth(std::max(selectedBody->getMaxFractureDepth(), selectedBody->getFractureGeneration() + 1));
                world.queueFracture(
                    selectedBody,
                    selectedBody->getPosition(),
                    Vector2(0.0f, -1.0f),
                    selectedBody->getFractureImpulseThreshold() + 2.0f
                );
                flushPendingFractures();
            }
            if (actions.detachSelectedSticky && selectedBody != nullptr)
            {
                const std::size_t detached = world.detachStickyWelds(selectedBody);
                setToast(detached > 0 ? ("Detached " + std::to_string(detached) + " sticky bond(s)") : "No sticky bonds on body");
            }
            if (actions.deleteSelectedFluidVolume && selectedFluidVolume != nullptr)
            {
                recordUndoSnapshot();
                world.removeFluidVolume(selectedFluidVolume);
                selectedFluidVolume = nullptr;
                setToast("Deleted Fluid Zone");
            }
            if (actions.toggleSelectedThruster &&
                selectedBody != nullptr &&
                !selectedBody->isStatic())
            {
                recordUndoSnapshot();
                PhysicsWorld::BodyThruster* existing = findSelectedThruster(selectedBody);
                if (existing != nullptr)
                {
                    existing->enabled = !existing->enabled;
                    if (existing->enabled)
                    {
                        existing->thrustForce = viewState.selectedThrusterForce;
                        selectedBody->setAwake(true);
                    }
                }
                else if (thrusters.size() < thrusters.capacity())
                {
                    const float localOffsetY =
                        (selectedBody->getColliderType() == ColliderType::Circle)
                            ? selectedBody->getCollider().getRadius()
                            : 0.45f;
                    thrusters.push_back(PhysicsWorld::BodyThruster{
                        selectedBody,
                        Vector2(0.0f, localOffsetY),
                        Vector2(0.0f, -1.0f),
                        viewState.selectedThrusterForce,
                        true
                    });
                    world.addThruster(&thrusters.back());
                    selectedBody->setAwake(true);
                }
            }
            if (actions.triggerRocketStage > 0)
            {
                recordUndoSnapshot();
                const std::size_t fired = world.triggerRocketStage(actions.triggerRocketStage);
                setToast("Triggered Stage " + std::to_string(actions.triggerRocketStage) +
                         " (" + std::to_string(fired) + " actions)");
            }
            if (actions.toggleSelectedGravityWell && selectedBody != nullptr)
            {
                recordUndoSnapshot();
                PhysicsWorld::GravityWell* existingGW = findSelectedGravityWell(selectedBody);
                if (existingGW != nullptr)
                {
                    existingGW->enabled = !existingGW->enabled;
                    setToast(existingGW->enabled ? "Enabled Planet GravityWell" : "Paused Planet GravityWell");
                }
                else if (gravityWells.size() < gravityWells.capacity())
                {
                    PhysicsWorld::GravityWell gw;
                    gw.body = selectedBody;
                    gw.center = selectedBody->getPosition();
                    gw.minRadius = std::max(0.5f, selectedBody->getBoundingRadius());
                    gw.atmosphereRadius = gw.minRadius * 1.65f;
                    gw.maxRadius = 45.0f;
                    gw.strengthMu = 260.0f;
                    gw.enabled = true;
                    gravityWells.push_back(gw);
                    world.addGravityWell(&gravityWells.back());
                    setToast("Added Radial GravityWell to Body");
                }
            }
            if (actions.toggleSelectedDecoupler && selectedBody != nullptr)
            {
                bool found = false;
                for (WeldJoint& wj : weldJoints)
                {
                    if (!wj.isBroken() && (wj.getBodyA() == selectedBody || wj.getBodyB() == selectedBody))
                    {
                        bool already = false;
                        for (PhysicsWorld::StageDecoupler& sd : stageDecouplers)
                        {
                            if (sd.weldJoint == &wj)
                            {
                                sd.stage = actions.selectedDecouplerStage;
                                sd.triggered = false;
                                already = true;
                                break;
                            }
                        }
                        if (!already && stageDecouplers.size() < stageDecouplers.capacity())
                        {
                            recordUndoSnapshot();
                            stageDecouplers.push_back(PhysicsWorld::StageDecoupler{
                                &wj,
                                actions.selectedDecouplerStage,
                                4.0f,
                                false
                            });
                            world.addStageDecoupler(&stageDecouplers.back());
                        }
                        found = true;
                        setToast("Flagged WeldJoint as Stage " + std::to_string(actions.selectedDecouplerStage) + " Decoupler");
                        break;
                    }
                }
                if (!found)
                {
                    setToast("No active WeldJoint attached to this body");
                }
            }
            if (actions.kinematicModeRequested >= 0 &&
                selectedBody != nullptr &&
                selectedBody->isKinematic())
            {
                recordUndoSnapshot();
                PhysicsWorld::KinematicDriver* existing = findSelectedKinematicDriver(selectedBody);
                if (actions.kinematicModeRequested == 0)
                {
                    if (existing != nullptr)
                    {
                        existing->mode = PhysicsWorld::KinematicMotionMode::ManualVelocity;
                        existing->enabled = false;
                    }
                    setToast("Kinematic: Manual Velocity");
                }
                else
                {
                    if (existing == nullptr)
                    {
                        if (kinematicDrivers.size() >= kinematicDrivers.capacity())
                        {
                            setToast("Kinematic driver limit reached");
                        }
                        else
                        {
                            PhysicsWorld::KinematicDriver fresh;
                            fresh.body = selectedBody;
                            kinematicDrivers.push_back(fresh);
                            world.addKinematicDriver(&kinematicDrivers.back());
                            existing = &kinematicDrivers.back();
                        }
                    }
                    if (existing != nullptr)
                    {
                        const auto newMode = static_cast<PhysicsWorld::KinematicMotionMode>(actions.kinematicModeRequested);
                        if ((newMode == PhysicsWorld::KinematicMotionMode::PingPongPath ||
                             newMode == PhysicsWorld::KinematicMotionMode::LoopPath) &&
                            existing->waypoints.size() < 2)
                        {
                            const Vector2 p = selectedBody->getPosition();
                            existing->waypoints = { p, p + Vector2(3.5f, 0.0f) };
                            existing->distanceTraveled = 0.0f;
                            existing->forward = true;
                            existing->dwellTimer = 0.0f;
                        }
                        else if (newMode == PhysicsWorld::KinematicMotionMode::CircularOrbit &&
                                 (existing->mode != PhysicsWorld::KinematicMotionMode::CircularOrbit ||
                                  existing->orbitRadius < 0.2f))
                        {
                            existing->orbitRadius = std::clamp(existing->orbitRadius, 0.5f, 12.0f);
                            existing->orbitCenter = selectedBody->getPosition() - Vector2(existing->orbitRadius, 0.0f);
                        }
                        else if (newMode == PhysicsWorld::KinematicMotionMode::SwingPendulum &&
                                 existing->mode != PhysicsWorld::KinematicMotionMode::SwingPendulum)
                        {
                            existing->baseAngle = selectedBody->getRotation();
                            existing->distanceTraveled = 0.0f;
                        }
                        existing->mode = newMode;
                        existing->enabled = true;
                    }
                }
            }
            if (activeKinematicDriver != nullptr && selectedBody != nullptr && selectedBody->isKinematic())
            {
                if (actions.kinematicAddWaypoint)
                {
                    recordUndoSnapshot();
                    const Vector2 anchor = activeKinematicDriver->waypoints.empty()
                        ? selectedBody->getPosition()
                        : activeKinematicDriver->waypoints.back();
                    activeKinematicDriver->waypoints.push_back(anchor + Vector2(2.0f, 0.0f));
                    setToast("Added kinematic waypoint");
                }
                if (actions.kinematicPopWaypoint)
                {
                    if (activeKinematicDriver->waypoints.size() > 2)
                    {
                        recordUndoSnapshot();
                        activeKinematicDriver->waypoints.pop_back();
                        activeKinematicDriver->distanceTraveled = 0.0f;
                        activeKinematicDriver->forward = true;
                        setToast("Removed last waypoint");
                    }
                    else
                    {
                        setToast("Minimum 2 waypoints required");
                    }
                }
                if (actions.kinematicPresetSpanX)
                {
                    recordUndoSnapshot();
                    const Vector2 p = selectedBody->getPosition();
                    activeKinematicDriver->waypoints = { p, p + Vector2(4.0f, 0.0f) };
                    activeKinematicDriver->distanceTraveled = 0.0f;
                    activeKinematicDriver->forward = true;
                    activeKinematicDriver->dwellTimer = 0.0f;
                    setToast("Reset track to 4 m horizontal span");
                }
                if (actions.kinematicResetProgress)
                {
                    recordUndoSnapshot();
                    activeKinematicDriver->distanceTraveled = 0.0f;
                    activeKinematicDriver->forward = true;
                    activeKinematicDriver->dwellTimer = 0.0f;
                    if ((activeKinematicDriver->mode == PhysicsWorld::KinematicMotionMode::PingPongPath ||
                         activeKinematicDriver->mode == PhysicsWorld::KinematicMotionMode::LoopPath) &&
                        !activeKinematicDriver->waypoints.empty())
                    {
                        selectedBody->setPosition(activeKinematicDriver->waypoints.front());
                        selectedBody->setVelocity(Vector2(0.0f, 0.0f));
                    }
                    setToast("Reset kinematic progress");
                }
            }
            if (actions.deleteSelectedBody && selectedBody != nullptr)
            {
                recordUndoSnapshot();
                deleteBody(selectedBody);
                setToast("Deleted body");
            }
            if (actions.deleteSelectedSoftBody && selectedSoftBody != nullptr)
            {
                recordUndoSnapshot();
                deleteSoftBody(selectedSoftBody);
                setToast("Deleted soft body");
            }
            if (actions.deleteSelectedAny)
            {
                if (selectedBody != nullptr)
                {
                    recordUndoSnapshot();
                    deleteBody(selectedBody);
                    setToast("Deleted body");
                }
                else if (selectedSoftBody != nullptr)
                {
                    recordUndoSnapshot();
                    deleteSoftBody(selectedSoftBody);
                    setToast("Deleted soft body");
                }
            }
            if (actions.quitApplication)
            {
                running = false;
            }
            if (actions.outlinerSelectHandle != 0)
            {
                if (actions.outlinerSelectKind == OutlinerItemKind::RigidBody)
                {
                    for (RigidBody* b : world.getBodies())
                    {
                        if (reinterpret_cast<std::uintptr_t>(b) == actions.outlinerSelectHandle &&
                            !removedBodies.contains(b))
                        {
                            selectRigid(b);
                            break;
                        }
                    }
                }
                else if (actions.outlinerSelectKind == OutlinerItemKind::SoftBody)
                {
                    for (SoftBody* sb : world.getSoftBodies())
                    {
                        if (reinterpret_cast<std::uintptr_t>(sb) == actions.outlinerSelectHandle &&
                            !removedSoftBodies.contains(sb))
                        {
                            selectSoft(sb);
                            break;
                        }
                    }
                }
                else if (actions.outlinerSelectKind == OutlinerItemKind::Fluid)
                {
                    for (PhysicsWorld::FluidVolume* fv : world.getFluidVolumes())
                    {
                        if (reinterpret_cast<std::uintptr_t>(fv) == actions.outlinerSelectHandle)
                        {
                            selectFluid(fv);
                            viewState.activeTab = StudioTab::Inspect;
                            break;
                        }
                    }
                }
                else if (actions.outlinerSelectKind == OutlinerItemKind::Joint)
                {
                    auto selectJointEndpoint = [&](RigidBody* a, RigidBody* b)
                    {
                        RigidBody* target = (b != nullptr && b != &studioGroundAnchor && !removedBodies.contains(b))
                            ? b
                            : ((a != nullptr && a != &studioGroundAnchor && !removedBodies.contains(a)) ? a : nullptr);
                        if (target != nullptr)
                        {
                            selectRigid(target);
                        }
                    };
                    for (DistanceJoint* dj : world.getDistanceJoints())
                        if (reinterpret_cast<std::uintptr_t>(dj) == actions.outlinerSelectHandle)
                            selectJointEndpoint(dj->getBodyA(), dj->getBodyB());
                    for (RevoluteJoint* rj : world.getRevoluteJoints())
                        if (reinterpret_cast<std::uintptr_t>(rj) == actions.outlinerSelectHandle)
                            selectJointEndpoint(rj->getBodyA(), rj->getBodyB());
                    for (WeldJoint* wj : world.getWeldJoints())
                        if (reinterpret_cast<std::uintptr_t>(wj) == actions.outlinerSelectHandle)
                            selectJointEndpoint(wj->getBodyA(), wj->getBodyB());
                    for (PrismaticJoint* pj : world.getPrismaticJoints())
                        if (reinterpret_cast<std::uintptr_t>(pj) == actions.outlinerSelectHandle)
                            selectJointEndpoint(pj->getBodyA(), pj->getBodyB());
                    for (PulleyJoint* puj : world.getPulleyJoints())
                        if (reinterpret_cast<std::uintptr_t>(puj) == actions.outlinerSelectHandle)
                            selectJointEndpoint(puj->getBodyA(), puj->getBodyB());
                    for (GearJoint* gj : world.getGearJoints())
                        if (reinterpret_cast<std::uintptr_t>(gj) == actions.outlinerSelectHandle)
                            selectJointEndpoint(gj->getBodyA(), gj->getBodyB());
                    for (WheelJoint* whj : world.getWheelJoints())
                        if (reinterpret_cast<std::uintptr_t>(whj) == actions.outlinerSelectHandle)
                            selectJointEndpoint(whj->getBodyA(), whj->getBodyB());
                }
            }
            if (actions.outlinerToggleWakeHandle != 0)
            {
                for (RigidBody* b : world.getBodies())
                {
                    if (reinterpret_cast<std::uintptr_t>(b) == actions.outlinerToggleWakeHandle &&
                        b->isDynamic() &&
                        !removedBodies.contains(b))
                    {
                        b->setAwake(!b->isAwake());
                        break;
                    }
                }
            }
            if (actions.outlinerDeleteHandle != 0)
            {
                if (actions.outlinerDeleteKind == OutlinerItemKind::RigidBody)
                {
                    for (RigidBody* b : world.getBodies())
                    {
                        if (reinterpret_cast<std::uintptr_t>(b) == actions.outlinerDeleteHandle &&
                            !removedBodies.contains(b))
                        {
                            recordUndoSnapshot();
                            deleteBody(b);
                            setToast("Deleted body");
                            break;
                        }
                    }
                }
                else if (actions.outlinerDeleteKind == OutlinerItemKind::SoftBody)
                {
                    for (SoftBody* sb : world.getSoftBodies())
                    {
                        if (reinterpret_cast<std::uintptr_t>(sb) == actions.outlinerDeleteHandle &&
                            !removedSoftBodies.contains(sb))
                        {
                            recordUndoSnapshot();
                            deleteSoftBody(sb);
                            setToast("Deleted soft body");
                            break;
                        }
                    }
                }
                else if (actions.outlinerDeleteKind == OutlinerItemKind::Joint)
                {
                    for (DistanceJoint* dj : world.getDistanceJoints())
                    {
                        if (reinterpret_cast<std::uintptr_t>(dj) == actions.outlinerDeleteHandle)
                        {
                            recordUndoSnapshot();
                            world.removeDistanceJoint(dj);
                            setToast("Removed Distance Joint");
                            break;
                        }
                    }
                }
                else if (actions.outlinerDeleteKind == OutlinerItemKind::Fluid)
                {
                    for (PhysicsWorld::FluidVolume* fv : world.getFluidVolumes())
                    {
                        if (reinterpret_cast<std::uintptr_t>(fv) == actions.outlinerDeleteHandle)
                        {
                            recordUndoSnapshot();
                            world.removeFluidVolume(fv);
                            if (selectedFluidVolume == fv) selectedFluidVolume = nullptr;
                            setToast("Removed Fluid Zone");
                            break;
                        }
                    }
                }
            }
            if (actions.toggleRecord)
            {
                if (!recorder.isRecording())
                {
                    recorder.startRecording(world, buildSurfaceTags());
                    totalSimSeconds = 0.0f;
                    viewState.isReplaying = false;
                    viewState.replayPlaying = false;
                    setToast("Recording Replay (Press Stop when done)");
                }
                else
                {
                    recorder.stopRecording();
                    viewState.isReplaying = recorder.getFrameCount() > 1;
                    viewState.replayPlaying = false;
                    viewState.replayCursor =
                        recorder.getFrameCount() > 0 ? (recorder.getFrameCount() - 1) : 0;
                    setToast("Replay ready — drag timeline to scrub!");
                }
            }
            if (actions.scrubReplay && recorder.hasReplay())
            {
                if (recorder.isRecording())
                {
                    recorder.stopRecording();
                }
                viewState.isReplaying = true;
                viewState.replayPlaying = false;
                recorder.applyFrameToWorld(viewState.replayCursor, world);
            }
            if (actions.toggleReplayPlay && recorder.hasReplay())
            {
                viewState.isReplaying = true;
                if (!viewState.replayPlaying &&
                    viewState.replayCursor + 1 >= recorder.getFrameCount())
                {
                    viewState.replayCursor = 0;
                    recorder.applyFrameToWorld(0, world);
                }
                viewState.replayPlaying = !viewState.replayPlaying;
                replayPlaybackAccum = 0.0f;
            }
            if (actions.exitReplay)
            {
                recorder.clearReplay();
                viewState.isRecordingReplay = false;
                viewState.isReplaying = false;
                viewState.replayPlaying = false;
                viewState.replayFrameCount = 0;
                viewState.replayCursor = 0;
                viewState.replayCurrentTime = 0.0f;
                setToast("Exited Replay Mode");
            }

            if (actions.captureScreenshot)
            {
                pendingScreenshotCapture = true;
            }
            if (actions.exportReplayStrip && recorder.hasReplay() && recorder.getFrameCount() >= 2)
            {
                std::error_code ec;
                std::filesystem::create_directories("captures", ec);
                std::ostringstream pathOss;
                pathOss << "captures/replay_strip_" << std::setw(3) << std::setfill('0') << captureCounter++ << ".bmp";
                const std::string stripPath = pathOss.str();

                const std::size_t savedCursor = viewState.replayCursor;
                const bool savedReplaying = viewState.isReplaying;
                const bool savedPlaying = viewState.replayPlaying;
                const std::size_t totalFrames = recorder.getFrameCount();
                constexpr int kCols = 3;
                constexpr int kRows = 2;
                constexpr int kTileW = 400;
                constexpr int kTileH = 225;
                SDL_Surface* sheet = SDL_CreateRGBSurfaceWithFormat(0, kCols * kTileW, kRows * kTileH, 32, SDL_PIXELFORMAT_ARGB8888);
                if (sheet != nullptr)
                {
                    SDL_FillRect(sheet, nullptr, SDL_MapRGBA(sheet->format, 18, 22, 28, 255));
                    SDL_Renderer* sdlR = renderer.getSDLRenderer();
                    const SDL_Rect srcRect = canvasRect;
                    SDL_Surface* frameSurf = SDL_CreateRGBSurfaceWithFormat(0, srcRect.w, srcRect.h, 32, SDL_PIXELFORMAT_ARGB8888);
                    if (frameSurf != nullptr)
                    {
                        for (int fi = 0; fi < kCols * kRows; ++fi)
                        {
                            const std::size_t idx = (totalFrames <= 1) ? 0 : (static_cast<std::size_t>(fi) * (totalFrames - 1)) / static_cast<std::size_t>(kCols * kRows - 1);
                            recorder.applyFrameToWorld(idx, world);
                            if (viewState.lightMode) renderer.beginFrame(236, 241, 247);
                            else renderer.beginFrame(17, 20, 26);
                            SDL_RenderSetClipRect(sdlR, &srcRect);
                            if (viewState.showGrid) renderer.drawWorldGrid(srcRect, 0.5f, 2.0f, viewState.lightMode);
                            for (const RigidBody& rb : bodies)
                            {
                                if (!removedBodies.contains(&rb)) renderer.drawBody(rb);
                            }
                            for (const SoftBody& sb : softBodies)
                            {
                                if (!removedSoftBodies.contains(&sb)) renderer.drawSoftBody(sb);
                            }
                            for (const DistanceJoint* dj : world.getDistanceJoints()) renderer.drawDistanceJoint(*dj);
                            for (const RevoluteJoint* rj : world.getRevoluteJoints()) renderer.drawRevoluteJoint(*rj);
                            for (const WeldJoint* wj : world.getWeldJoints()) renderer.drawWeldJoint(*wj);
                            SDL_RenderSetClipRect(sdlR, nullptr);
                            SDL_RenderReadPixels(sdlR, &srcRect, SDL_PIXELFORMAT_ARGB8888, frameSurf->pixels, frameSurf->pitch);
                            SDL_Rect dst{ (fi % kCols) * kTileW + 2, (fi / kCols) * kTileH + 2, kTileW - 4, kTileH - 4 };
                            SDL_BlitScaled(frameSurf, nullptr, sheet, &dst);
                        }
                        SDL_FreeSurface(frameSurf);
                    }
                    if (SDL_SaveBMP(sheet, stripPath.c_str()) == 0)
                    {
                        setToast("Saved " + stripPath);
                    }
                    else
                    {
                        setToast("Failed to save replay strip");
                    }
                    SDL_FreeSurface(sheet);
                }
                viewState.replayCursor = savedCursor;
                viewState.isReplaying = savedReplaying;
                viewState.replayPlaying = savedPlaying;
                if (savedReplaying)
                {
                    recorder.applyFrameToWorld(savedCursor, world);
                }
            }

            if (actions.audioSettingsChanged)
            {
                syncSoundSettings();
            }
            if (actions.toggleMuteSoundEvent >= 0 && actions.toggleMuteSoundEvent < 8)
            {
                const std::size_t idx = static_cast<std::size_t>(actions.toggleMuteSoundEvent);
                viewState.audioEventMuted[idx] = !viewState.audioEventMuted[idx];
                soundEngine.setEventMuted(static_cast<SoundEvent>(idx), viewState.audioEventMuted[idx]);
                setToast(std::string(SoundEngine::getEventLabel(static_cast<SoundEvent>(idx))) +
                         (viewState.audioEventMuted[idx] ? " sound muted" : " sound unmuted"));
            }
            if (actions.previewSoundEvent >= 0 && actions.previewSoundEvent < 8)
            {
                soundEngine.preview(static_cast<SoundEvent>(actions.previewSoundEvent));
                setToast(std::string("Previewing ") + SoundEngine::getEventLabel(static_cast<SoundEvent>(actions.previewSoundEvent)));
            }
            if (actions.importSoundEvent >= 0 && actions.importSoundEvent < 8)
            {
                const std::string picked = FileDialog::openAudioFile(renderer.getSDLWindow());
                if (!picked.empty())
                {
                    std::string err;
                    const SoundEvent ev = static_cast<SoundEvent>(actions.importSoundEvent);
                    if (soundEngine.loadCustomEventSound(ev, picked, &err))
                    {
                        viewState.audioCustomPaths[static_cast<std::size_t>(actions.importSoundEvent)] = picked;
                        setToast(std::string("Loaded custom ") + SoundEngine::getEventLabel(ev) + " sound");
                        soundEngine.preview(ev);
                    }
                    else
                    {
                        setToast("Audio import failed: " + err);
                    }
                }
            }
            if (actions.resetSoundEvent >= 0 && actions.resetSoundEvent < 8)
            {
                const SoundEvent ev = static_cast<SoundEvent>(actions.resetSoundEvent);
                soundEngine.resetEventSound(ev);
                viewState.audioCustomPaths[static_cast<std::size_t>(actions.resetSoundEvent)].clear();
                setToast(std::string("Reset ") + SoundEngine::getEventLabel(ev) + " to built-in SFX");
            }
            if (actions.importSelectedSound && selectedBody != nullptr)
            {
                const std::string picked = FileDialog::openAudioFile(renderer.getSDLWindow());
                if (!picked.empty())
                {
                    selectedBody->setCustomImpactSoundPath(picked);
                    selectedBody->setSoundEnabled(true);
                    SoundPlayParams p = makeSpatialParams(selectedBody->getPosition(), 0.85f, 1.0f);
                    p.bypassCooldown = true;
                    soundEngine.playCustomFile(picked, SoundEvent::Impact, p);
                    setToast("Assigned custom impact sound to body");
                }
            }
            if (actions.previewSelectedSound && selectedBody != nullptr)
            {
                const int m = selectedBody->getSoundMaterial();
                const SoundMaterial mat = (m > 0) ? static_cast<SoundMaterial>(m - 1) : autoImpactMaterial(selectedBody, nullptr);
                SoundPlayParams p = makeSpatialParams(selectedBody->getPosition(), 0.85f, 1.0f, mat);
                p.bypassCooldown = true;
                if (!selectedBody->getCustomImpactSoundPath().empty())
                {
                    soundEngine.playCustomFile(selectedBody->getCustomImpactSoundPath(), SoundEvent::Impact, p);
                }
                else
                {
                    soundEngine.play(SoundEvent::Impact, p);
                }
            }
            if (actions.resetSelectedSound && selectedBody != nullptr)
            {
                selectedBody->setCustomImpactSoundPath("");
                selectedBody->setSoundMaterial(0);
                setToast("Reset object sound to Auto default");
            }
            soundEngine.update(deltaTime);
            if (viewState.paused)
            {
                soundEngine.setThrusterLevel(0.0f, 1.0f);
            }

            {
                StudioSettings currentSettings;
                currentSettings.captureFrom(viewState);
                if (!currentSettings.equals(lastSavedSettings))
                {
                    currentSettings.saveToFile("settings.json");
                    lastSavedSettings = currentSettings;
                }
            }

            editorUI.endFrame();
            if (pendingScreenshotCapture)
            {
                pendingScreenshotCapture = false;
                std::error_code ec;
                std::filesystem::create_directories("captures", ec);
                std::ostringstream pathOss;
                pathOss << "captures/capture_" << std::setw(3) << std::setfill('0') << captureCounter++ << ".bmp";
                const std::string shotPath = pathOss.str();
                const int w = renderer.getWindowWidth();
                const int h = renderer.getWindowHeight();
                SDL_Surface* shot = SDL_CreateRGBSurfaceWithFormat(0, w, h, 32, SDL_PIXELFORMAT_ARGB8888);
                if (shot != nullptr)
                {
                    if (SDL_RenderReadPixels(renderer.getSDLRenderer(), nullptr, SDL_PIXELFORMAT_ARGB8888, shot->pixels, shot->pitch) == 0 &&
                        SDL_SaveBMP(shot, shotPath.c_str()) == 0)
                    {
                        setToast("Saved " + shotPath);
                    }
                    else
                    {
                        setToast("Screenshot capture failed");
                    }
                    SDL_FreeSurface(shot);
                }
            }
            renderer.endFrame();
            SDL_Delay(1);
        }

        {
            StudioSettings finalSettings;
            finalSettings.captureFrom(viewState);
            finalSettings.saveToFile("settings.json");
        }
        soundEngine.shutdown();
        editorUI.shutdown();
    }
    catch (const std::exception& error)
    {
        std::cerr << error.what() << std::endl;
        SDL_ShowSimpleMessageBox(
            SDL_MESSAGEBOX_ERROR,
            "Custom Physics Studio Error",
            error.what(),
            nullptr
        );
        return 1;
    }

    return 0;
}
