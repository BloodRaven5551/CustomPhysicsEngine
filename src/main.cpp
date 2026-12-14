#include <algorithm>
#include <iostream>
#include <memory>
#include <string>
#include <vector>

#include "Physics/PhysicsDiagnostics.h"
#include "Physics/PhysicsWorld.h"
#include "Renderer/Renderer.h"

namespace
{
    enum class ScenePreset : int
    {
        MixedSandbox = 0,
        HighSpeedCCD = 1,
        PyramidStacking = 2,
        JointsShowcase = 3,
        CompoundAndSoft = 4,
        Count = 5
    };

    const char* getPresetName(ScenePreset preset)
    {
        switch (preset)
        {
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
        PlaneCollider& floor,
        PlaneCollider& leftWall,
        PlaneCollider& rightWall,
        bool ccdEnabled
    )
    {
        world = PhysicsWorld();
        world.setGravity(Vector2(0.0f, 9.8f));
        world.setContinuousCollisionEnabled(ccdEnabled);

        world.addPlane(&floor);
        world.addPlane(&leftWall);
        world.addPlane(&rightWall);

        distanceJoints.clear();
        distanceJoints.reserve(16);
        revoluteJoints.clear();
        revoluteJoints.reserve(16);
        weldJoints.clear();
        weldJoints.reserve(16);
        prismaticJoints.clear();
        prismaticJoints.reserve(16);
        pulleyJoints.clear();
        pulleyJoints.reserve(16);
        gearJoints.clear();
        gearJoints.reserve(16);
        wheelJoints.clear();
        wheelJoints.reserve(16);
        softBodies.clear();
        softBodies.reserve(16);

        bodies.clear();
        bodies.reserve(256);

        switch (preset)
        {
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
        bodies.back().getMaterial().setDynamicFriction(0.15f);
        bodies.back().getMaterial().setStaticFriction(0.25f);
        world.addBody(&bodies.back());
    }

    void spawnShapeAt(
        PhysicsWorld& world,
        std::vector<RigidBody>& bodies,
        ColliderType shapeType,
        const Vector2& worldPos
    )
    {
        if (bodies.size() >= bodies.capacity())
        {
            return;
        }

        switch (shapeType)
        {
        case ColliderType::OBB:
            bodies.emplace_back(1.2f, worldPos, OBBCollider(0.55f, 0.35f), 0.3f, 0.25f);
            break;
        case ColliderType::Polygon:
            bodies.emplace_back(
                1.3f,
                worldPos,
                PolygonCollider::makeRegular(5, 0.5f),
                0.2f,
                0.25f
            );
            break;
        case ColliderType::Capsule:
            bodies.emplace_back(
                1.2f,
                worldPos,
                CapsuleCollider(0.3f, 0.5f),
                0.4f,
                0.25f
            );
            break;
        case ColliderType::Compound:
            bodies.emplace_back(
                1.8f,
                worldPos,
                CompoundCollider({
                    CompoundCollider::makeBox(0.55f, 0.18f, Vector2(0.0f, 0.0f)),
                    CompoundCollider::makeBox(0.18f, 0.45f, Vector2(-0.37f, -0.5f))
                }),
                0.15f,
                0.25f
            );
            break;
        case ColliderType::Circle:
        default:
            bodies.emplace_back(1.0f, worldPos, 0.45f, 0.4f);
            bodies.back().getMaterial().setRollingResistance(0.02f);
            break;
        }

        bodies.back().getMaterial().setStaticFriction(0.7f);
        bodies.back().getMaterial().setDynamicFriction(0.5f);
        bodies.back().setLinearDamping(0.05f);
        bodies.back().setAngularDamping(0.25f);
        world.addBody(&bodies.back());
    }
}

int main()
{
    try
    {
        Renderer renderer(
            "Custom Physics Engine - Circle, AABB, OBB, Polygon & Capsule Simulation",
            1000,
            700,
            50.0f
        );

        PlaneCollider floor(Vector2(0.0f, -1.0f), -12.0f, 0.2f, 0.8f, 0.6f);
        PlaneCollider leftWall(Vector2(1.0f, 0.0f), 1.0f, 0.2f, 0.8f, 0.6f);
        PlaneCollider rightWall(Vector2(-1.0f, 0.0f), -19.0f, 0.2f, 0.8f, 0.6f);

        ScenePreset activePreset = ScenePreset::MixedSandbox;
        bool ccdEnabled = true;
        bool raycastLaserEnabled = false;
        bool paused = false;
        ColliderType spawnType = ColliderType::Circle;

        PhysicsWorld world;
        std::vector<RigidBody> bodies;
        std::vector<DistanceJoint> distanceJoints;
        std::vector<RevoluteJoint> revoluteJoints;
        std::vector<WeldJoint> weldJoints;
        std::vector<PrismaticJoint> prismaticJoints;
        std::vector<PulleyJoint> pulleyJoints;
        std::vector<GearJoint> gearJoints;
        std::vector<WheelJoint> wheelJoints;
        std::vector<SoftBody> softBodies;

        RigidBody mouseAnchor(0.0f, Vector2(0.0f, 0.0f), 0.05f);
        std::unique_ptr<DistanceJoint> dragJoint;

        auto releaseDrag = [&]()
        {
            if (dragJoint)
            {
                world.removeDistanceJoint(dragJoint.get());
                dragJoint.reset();
            }
        };

        auto syncWindowTitle = [&]()
        {
            const std::string title =
                std::string("Custom Physics Engine | [F") +
                std::to_string(static_cast<int>(activePreset) + 1) +
                "] " + getPresetName(activePreset) +
                " | CCD: " + (ccdEnabled ? "ON" : "OFF") +
                " | Spawn: " + getShapeName(spawnType) +
                (paused ? " | PAUSED" : "");
            renderer.setWindowTitle(title);
        };

        float diagnosticTimer = 0.0f;
        auto loadPreset = [&](ScenePreset preset)
        {
            releaseDrag();
            activePreset = preset;
            setupDemoScene(
                activePreset,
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
                floor,
                leftWall,
                rightWall,
                ccdEnabled
            );
            diagnosticTimer = 0.0f;
            syncWindowTitle();
            std::cout << "\n[Preset F" << (static_cast<int>(activePreset) + 1)
                      << "] " << getPresetName(activePreset) << "\n";
        };

        loadPreset(ScenePreset::MixedSandbox);
        printControls();

        Uint64 previousTime = SDL_GetPerformanceCounter();
        bool running = true;
        SDL_Event event;

        while (running)
        {
            while (SDL_PollEvent(&event))
            {
                if (event.type == SDL_QUIT)
                {
                    running = false;
                }
                else if (event.type == SDL_KEYDOWN)
                {
                    RenderOptions& opts = renderer.getOptions();
                    switch (event.key.keysym.sym)
                    {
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
                    case SDLK_TAB:
                    {
                        const int nextIdx =
                            (static_cast<int>(activePreset) + 1) %
                            static_cast<int>(ScenePreset::Count);
                        loadPreset(static_cast<ScenePreset>(nextIdx));
                        break;
                    }
                    case SDLK_SPACE:
                        paused = !paused;
                        syncWindowTitle();
                        break;
                    case SDLK_n:
                        if (paused)
                        {
                            world.update(1.0f / 60.0f);
                            printDiagnostics(bodies, world.getLastStepStats());
                        }
                        break;
                    case SDLK_r:
                        loadPreset(activePreset);
                        break;
                    case SDLK_t:
                        ccdEnabled = !ccdEnabled;
                        world.setContinuousCollisionEnabled(ccdEnabled);
                        syncWindowTitle();
                        std::cout << "\n[CCD] "
                                  << (ccdEnabled ? "ENABLED" : "DISABLED")
                                  << "\n";
                        break;
                    case SDLK_f:
                    {
                        int mx = 0;
                        int my = 0;
                        SDL_GetMouseState(&mx, &my);
                        fireProjectileToward(
                            world,
                            bodies,
                            renderer.screenToWorld(mx, my)
                        );
                        break;
                    }
                    case SDLK_b:
                        opts.drawBroadPhaseAABBs = !opts.drawBroadPhaseAABBs;
                        break;
                    case SDLK_v:
                        opts.drawVelocityVectors = !opts.drawVelocityVectors;
                        break;
                    case SDLK_c:
                        opts.drawCenterMarkers = !opts.drawCenterMarkers;
                        break;
                    case SDLK_s:
                        opts.highlightSleepingBodies = !opts.highlightSleepingBodies;
                        break;
                    case SDLK_k:
                        opts.drawContacts = !opts.drawContacts;
                        break;
                    case SDLK_l:
                        raycastLaserEnabled = !raycastLaserEnabled;
                        std::cout << "\n[Raycast Laser] "
                                  << (raycastLaserEnabled ? "ON" : "OFF")
                                  << "\n";
                        break;
                    case SDLK_1:
                        spawnType = ColliderType::Circle;
                        syncWindowTitle();
                        break;
                    case SDLK_2:
                        spawnType = ColliderType::OBB;
                        syncWindowTitle();
                        break;
                    case SDLK_3:
                        spawnType = ColliderType::Polygon;
                        syncWindowTitle();
                        break;
                    case SDLK_4:
                        spawnType = ColliderType::Capsule;
                        syncWindowTitle();
                        break;
                    case SDLK_5:
                        spawnType = ColliderType::Compound;
                        syncWindowTitle();
                        break;
                    default:
                        break;
                    }
                }
                else if (event.type == SDL_MOUSEBUTTONDOWN)
                {
                    if (event.button.button == SDL_BUTTON_LEFT &&
                        event.button.y >= 656 &&
                        event.button.y <= 674)
                    {
                        const int relX = event.button.x - 24;
                        if (relX >= 0)
                        {
                            const int pillIndex = relX / 42;
                            const int pillOffset = relX % 42;
                            if (pillIndex >= 0 &&
                                pillIndex < static_cast<int>(ScenePreset::Count) &&
                                pillOffset <= 34)
                            {
                                loadPreset(static_cast<ScenePreset>(pillIndex));
                                continue;
                            }
                        }

                        const int ccdStartX =
                            24 + static_cast<int>(ScenePreset::Count) * 42 + 16;
                        if (event.button.x >= ccdStartX &&
                            event.button.x <= ccdStartX + 22)
                        {
                            ccdEnabled = !ccdEnabled;
                            world.setContinuousCollisionEnabled(ccdEnabled);
                            syncWindowTitle();
                            continue;
                        }
                    }

                    const Vector2 worldPos = renderer.screenToWorld(
                        event.button.x,
                        event.button.y
                    );

                    if (event.button.button == SDL_BUTTON_LEFT)
                    {
                        RigidBody* pickedBody = world.findBodyAtPoint(worldPos);
                        if (pickedBody != nullptr)
                        {
                            releaseDrag();
                            mouseAnchor.setPosition(worldPos);
                            pickedBody->setAwake(true);

                            dragJoint = std::make_unique<DistanceJoint>(
                                &mouseAnchor,
                                pickedBody,
                                worldPos,
                                worldPos,
                                4.5f,
                                0.7f,
                                true
                            );
                            dragJoint->setRestLength(0.0f);
                            world.addDistanceJoint(dragJoint.get());
                        }
                        else
                        {
                            spawnShapeAt(world, bodies, spawnType, worldPos);
                        }
                    }
                    else if (event.button.button == SDL_BUTTON_RIGHT)
                    {
                        spawnShapeAt(world, bodies, spawnType, worldPos);
                    }
                }
                else if (event.type == SDL_MOUSEMOTION && dragJoint)
                {
                    const Vector2 worldPos = renderer.screenToWorld(
                        event.motion.x,
                        event.motion.y
                    );
                    mouseAnchor.setPosition(worldPos);
                    dragJoint->getBodyB()->setAwake(true);
                }
                else if (event.type == SDL_MOUSEBUTTONUP &&
                         event.button.button == SDL_BUTTON_LEFT)
                {
                    releaseDrag();
                }
            }

            const Uint64 currentTime = SDL_GetPerformanceCounter();
            float deltaTime = static_cast<float>(
                currentTime - previousTime
            ) / SDL_GetPerformanceFrequency();
            previousTime = currentTime;

            if (deltaTime > 0.05f)
            {
                deltaTime = 0.05f;
            }

            if (!paused)
            {
                // Apply a subtle upward air-current force to any body inside a sensor trigger.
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

                world.step(deltaTime);

                diagnosticTimer += deltaTime;
                if (diagnosticTimer >= 1.0f)
                {
                    diagnosticTimer = 0.0f;
                    printDiagnostics(bodies, world.getLastStepStats());
                }
            }

            renderer.beginFrame();
            renderer.drawPlane(floor);
            renderer.drawPlane(leftWall);
            renderer.drawPlane(rightWall);

            for (const RigidBody& body : bodies)
            {
                renderer.drawBody(body);
            }

            for (const SoftBody& sb : softBodies)
            {
                renderer.drawSoftBody(sb);
            }

            for (const DistanceJoint& joint : distanceJoints)
            {
                renderer.drawDistanceJoint(joint);
            }

            for (const RevoluteJoint& joint : revoluteJoints)
            {
                renderer.drawRevoluteJoint(joint);
            }

            for (const WeldJoint& joint : weldJoints)
            {
                renderer.drawWeldJoint(joint);
            }

            for (const PrismaticJoint& joint : prismaticJoints)
            {
                renderer.drawPrismaticJoint(joint);
            }

            for (const PulleyJoint& joint : pulleyJoints)
            {
                renderer.drawPulleyJoint(joint);
            }

            for (const GearJoint& joint : gearJoints)
            {
                renderer.drawGearJoint(joint);
            }

            for (const WheelJoint& joint : wheelJoints)
            {
                renderer.drawWheelJoint(joint);
            }

            renderer.drawContactGizmos(world.getLastContactDebugInfo());

            if (dragJoint)
            {
                renderer.drawDragTether(
                    dragJoint->getWorldAnchorB(),
                    dragJoint->getWorldAnchorA()
                );
            }

            if (raycastLaserEnabled)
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

            renderer.drawStatusOverlay(
                static_cast<int>(activePreset),
                static_cast<int>(ScenePreset::Count),
                ccdEnabled,
                paused,
                spawnType
            );

            renderer.endFrame();
            SDL_Delay(1);
        }
    }
    catch (const std::exception& error)
    {
        std::cerr << error.what() << std::endl;
        return 1;
    }

    return 0;
}
