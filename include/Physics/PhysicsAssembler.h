#pragma once

#include <cstddef>
#include <vector>

#include "Math/Vector2.h"
#include "Physics/PhysicsWorld.h"
#include "Physics/RevoluteJoint.h"
#include "Physics/RigidBody.h"
#include "Physics/WeldJoint.h"
#include "Physics/WheelJoint.h"

struct TwoBoneIKSolution
{
    float shoulderAngle = 0.0f; // World angle of upper arm segment
    float elbowAngle = 0.0f;    // Relative angle of forearm wrt upper arm
    bool reachable = true;
};

struct RoboticArmHandle
{
    RigidBody* base = nullptr;
    RigidBody* upperArm = nullptr;
    RigidBody* foreArm = nullptr;
    RevoluteJoint* shoulderJoint = nullptr;
    RevoluteJoint* elbowJoint = nullptr;
    float length1 = 1.4f;
    float length2 = 1.25f;
    Vector2 target;
    bool ikEnabled = true;
    bool elbowUp = false;
};

struct RagdollHandle
{
    std::vector<RigidBody*> bodies;
    std::vector<RevoluteJoint*> joints;
};

struct RoverHandle
{
    RigidBody* chassis = nullptr;
    RigidBody* rearWheel = nullptr;
    RigidBody* frontWheel = nullptr;
    WheelJoint* rearJoint = nullptr;
    WheelJoint* frontJoint = nullptr;
};

struct RocketAssemblyHandle
{
    RigidBody* stage1 = nullptr;
    RigidBody* stage2 = nullptr;
    WeldJoint* decouplerWeld = nullptr;
    PhysicsWorld::BodyThruster* thruster1 = nullptr;
    PhysicsWorld::BodyThruster* thruster2 = nullptr;
    PhysicsWorld::StageDecoupler* decoupler = nullptr;
};

class PhysicsAssembler
{
public:
    static TwoBoneIKSolution solveTwoBoneIK(
        const Vector2& shoulderPos,
        float length1,
        float length2,
        const Vector2& targetPos,
        bool elbowUp = false
    );

    static void updateRoboticArmIK(
        RoboticArmHandle& arm,
        float gain = 6.5f,
        float maxSpeed = 8.0f
    );

    static RagdollHandle spawnRagdoll(
        PhysicsWorld& world,
        std::vector<RigidBody>& bodyStorage,
        std::vector<RevoluteJoint>& revStorage,
        const Vector2& origin,
        float scale = 1.0f
    );

    static RoverHandle spawnSuspensionRover(
        PhysicsWorld& world,
        std::vector<RigidBody>& bodyStorage,
        std::vector<WheelJoint>& wheelStorage,
        const Vector2& origin,
        float motorSpeed = 6.0f,
        float scale = 1.0f
    );

    static RoboticArmHandle spawnRoboticArm(
        PhysicsWorld& world,
        std::vector<RigidBody>& bodyStorage,
        std::vector<RevoluteJoint>& revStorage,
        const Vector2& origin,
        float length1 = 1.4f,
        float length2 = 1.25f
    );

    static RocketAssemblyHandle spawnRocketAssembly(
        PhysicsWorld& world,
        std::vector<RigidBody>& bodyStorage,
        std::vector<WeldJoint>& weldStorage,
        std::vector<PhysicsWorld::BodyThruster>& thrusterStorage,
        std::vector<PhysicsWorld::StageDecoupler>& decouplerStorage,
        const Vector2& origin
    );
};
