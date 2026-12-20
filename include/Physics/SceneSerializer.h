#pragma once

#include <cstddef>
#include <string>
#include <vector>

#include "Collision/PlaneCollider.h"
#include "Physics/DistanceJoint.h"
#include "Physics/GearJoint.h"
#include "Physics/PhysicsWorld.h"
#include "Physics/PrismaticJoint.h"
#include "Physics/PulleyJoint.h"
#include "Physics/RevoluteJoint.h"
#include "Physics/RigidBody.h"
#include "Physics/SoftBody.h"
#include "Physics/WeldJoint.h"
#include "Physics/WheelJoint.h"

/**
 * @brief Optional per-body PreSolve surface behavior persisted with a scene.
 */
struct SceneSurfaceTag
{
    int bodyIndex = -1;
    float conveyorSpeed = 0.0f;
    bool oneWayPlatform = false;
};

/**
 * @brief Owning object storage backing a deserialized PhysicsWorld.
 *
 * Joint, thruster, and body pointers held by PhysicsWorld point directly into
 * these contiguous containers, which are pre-reserved before construction.
 */
struct SerializedSceneData
{
    std::vector<RigidBody> bodies;
    std::vector<PlaneCollider> planes;
    std::vector<DistanceJoint> distanceJoints;
    std::vector<RevoluteJoint> revoluteJoints;
    std::vector<WeldJoint> weldJoints;
    std::vector<PrismaticJoint> prismaticJoints;
    std::vector<PulleyJoint> pulleyJoints;
    std::vector<GearJoint> gearJoints;
    std::vector<WheelJoint> wheelJoints;
    std::vector<SoftBody> softBodies;
    std::vector<PhysicsWorld::FluidVolume> fluidVolumes;
    std::vector<PhysicsWorld::MagneticField> magneticFields;
    std::vector<PhysicsWorld::PortalPair> portalPairs;
    std::vector<PhysicsWorld::TimeZone> timeZones;
    std::vector<PhysicsWorld::TriggerRule> triggerRules;
    std::vector<PhysicsWorld::BodyThruster> thrusters;
    std::vector<PhysicsWorld::GravityWell> gravityWells;
    std::vector<PhysicsWorld::StageDecoupler> stageDecouplers;
    std::vector<PhysicsWorld::KinematicDriver> kinematicDrivers;
    std::vector<SceneSurfaceTag> surfaceTags;

    void clearAndReserve(
        std::size_t minBodies = 512,
        std::size_t minJoints = 128,
        std::size_t minSoft = 64,
        std::size_t minFluids = 32,
        std::size_t minThrusters = 128,
        std::size_t minPlanes = 16,
        std::size_t minDrivers = 128,
        std::size_t minWells = 32,
        std::size_t minDecouplers = 64
    );
};

/**
 * @brief Dependency-free JSON serializer/deserializer for PhysicsWorld scenes.
 */
class SceneSerializer
{
public:
    /**
     * @brief Serializes world settings, planes, bodies, joints, soft bodies,
     *        fluids, thrusters, and optional surface tags to formatted JSON.
     */
    static std::string serializeToJson(
        const PhysicsWorld& world,
        const std::vector<SceneSurfaceTag>& surfaceTags = {}
    );

    /**
     * @brief Parses JSON and rebuilds the complete PhysicsWorld + owning containers.
     *
     * Any joint endpoint whose serialized index is -1 is attached to externalGroundBody
     * (falling back to a hidden static ground anchor if null) or skipped if neither exists.
     */
    static bool deserializeFromJson(
        const std::string& jsonText,
        PhysicsWorld& outWorld,
        SerializedSceneData& outData,
        RigidBody* externalGroundBody = nullptr,
        std::string* outError = nullptr
    );

    static bool saveToFile(
        const std::string& filePath,
        const PhysicsWorld& world,
        const std::vector<SceneSurfaceTag>& surfaceTags = {},
        std::string* outError = nullptr
    );

    static bool loadFromFile(
        const std::string& filePath,
        PhysicsWorld& outWorld,
        SerializedSceneData& outData,
        RigidBody* externalGroundBody = nullptr,
        std::string* outError = nullptr
    );
};
