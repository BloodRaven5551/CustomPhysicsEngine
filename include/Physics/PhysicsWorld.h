
#pragma once

#include <cstddef>
#include <cstdint>
#include <functional>
#include <unordered_map>
#include <vector>

#include "Physics/DistanceJoint.h"
#include "Physics/GearJoint.h"
#include "Physics/PrismaticJoint.h"
#include "Physics/PulleyJoint.h"
#include "Physics/RevoluteJoint.h"
#include "Physics/RigidBody.h"
#include "Physics/SoftBody.h"
#include "Physics/WeldJoint.h"
#include "Physics/WheelJoint.h"
#include "Collision/CollisionDetector.h"
#include "Collision/Contact.h"
#include "Collision/DynamicAABBTree.h"
#include "Collision/PlaneCollider.h"

class PhysicsWorld
{
private:
    struct ContactKey
    {
        const RigidBody* bodyA = nullptr;
        const RigidBody* bodyB = nullptr;
        const PlaneCollider* plane = nullptr;
        std::uint32_t featureId = 0;

        bool operator==(const ContactKey& other) const = default;
    };

    struct ContactKeyHash
    {
        std::size_t operator()(const ContactKey& key) const noexcept;
    };

    struct CachedContactImpulse
    {
        float normalImpulse = 0.0f;
        float tangentImpulse = 0.0f;
    };

    std::vector<RigidBody*> bodies;
    std::vector<PlaneCollider*> planes;
    std::vector<DistanceJoint*> distanceJoints;
    std::vector<RevoluteJoint*> revoluteJoints;
    std::vector<WeldJoint*> weldJoints;
    std::vector<PrismaticJoint*> prismaticJoints;
    std::vector<PulleyJoint*> pulleyJoints;
    std::vector<GearJoint*> gearJoints;
    std::vector<WheelJoint*> wheelJoints;
    std::vector<SoftBody*> softBodies;

    std::unordered_map<ContactKey, CachedContactImpulse, ContactKeyHash>
        contactCache;

    Vector2 gravity;

    float accumulator;
    float fixedTimeStep;
    float previousDeltaTime;

    int solverIterations;
    int positionIterations;
    int softBodyIterations;
    bool warmStartingEnabled;
    bool sleepingEnabled;
    bool continuousCollisionEnabled;

    float linearSleepThreshold;
    float angularSleepThreshold;
    float timeToSleep;

public:
    struct StepStats
    {
        std::size_t broadPhasePairCount = 0;
        std::size_t activeContactCount = 0;
        std::size_t warmStartedContactCount = 0;
        std::size_t sleepingBodyCount = 0;
        std::size_t continuousCollisionCount = 0;
        std::size_t activeSensorOverlapCount = 0;
        float maxPenetration = 0.0f;
        float averagePenetration = 0.0f;
        float lastTimeStep = 0.0f;
        int solverIterationsUsed = 0;
    };

    struct ContactDebugInfo
    {
        Vector2 point;
        Vector2 normal;
        float penetration = 0.0f;
        float normalImpulse = 0.0f;
    };

    struct SensorOverlapEvent
    {
        RigidBody* sensor = nullptr;
        RigidBody* other = nullptr;

        bool operator==(const SensorOverlapEvent& otherEvent) const = default;
    };

    struct CollisionEvent
    {
        RigidBody* bodyA = nullptr;
        RigidBody* bodyB = nullptr;
        const PlaneCollider* plane = nullptr;
        Vector2 contactPoint;
        Vector2 normal;
        float normalImpulse = 0.0f;
        float tangentImpulse = 0.0f;
    };

    using CollisionCallback =
        std::function<void(const CollisionEvent&, bool isBegin)>;

    /**
     * @brief Mutable surface/activation settings evaluated per contact before solving.
     */
    struct ContactModification
    {
        bool enabled = true;
        float tangentSpeed = 0.0f;
        float frictionOverride = -1.0f;
        float restitutionOverride = -1.0f;
    };

    using PreSolveCallback =
        std::function<void(const Contact& contact, ContactModification& modification)>;

    /**
     * @brief Axis-aligned fluid or wind zone applying Archimedes buoyancy,
     *        hydrodynamic/aerodynamic drag, and ambient flow velocity.
     */
    struct FluidVolume
    {
        WorldAABB bounds;
        float density = 2.0f;
        float linearDrag = 2.5f;
        float angularDrag = 1.5f;
        Vector2 flowVelocity = Vector2(0.0f, 0.0f);
        bool enableBuoyancy = true;
    };

    /**
     * @brief Directional rocket thruster attached in a body's local coordinate frame.
     */
    struct BodyThruster
    {
        RigidBody* body = nullptr;
        Vector2 localPoint = Vector2(0.0f, 0.0f);
        Vector2 localDirection = Vector2(0.0f, -1.0f);
        float thrustForce = 25.0f;
        bool enabled = true;
    };

    enum class KinematicMotionMode : int
    {
        ManualVelocity = 0,
        PingPongPath = 1,
        LoopPath = 2,
        CircularOrbit = 3,
        SwingPendulum = 4
    };

    enum class KinematicEasing : int
    {
        Linear = 0,
        EaseInOut = 1
    };

    /**
     * @brief Procedural keyframe/path/oscillator controller driving a Kinematic RigidBody
     *        via exact per-step velocity & angular velocity targets for physical contact friction.
     */
    struct KinematicDriver
    {
        RigidBody* body = nullptr;
        KinematicMotionMode mode = KinematicMotionMode::PingPongPath;
        KinematicEasing easing = KinematicEasing::EaseInOut;
        std::vector<Vector2> waypoints;
        float speed = 2.5f;
        float distanceTraveled = 0.0f; // meters along path or radians for orbit/swing
        float waitTime = 0.0f;
        float dwellTimer = 0.0f;
        bool forward = true;
        Vector2 orbitCenter = Vector2(0.0f, 0.0f);
        float orbitRadius = 3.0f;
        float angularSpeed = 1.4f;
        bool orientAlongPath = false;
        float baseAngle = 0.0f;
        float swingAmplitudeRad = 0.785398f;
        float targetSpinRate = 0.0f;
        bool enabled = true;
    };

private:
    StepStats lastStepStats;
    std::vector<ContactDebugInfo> lastContactDebugInfo;
    std::vector<SensorOverlapEvent> activeSensorOverlaps;
    std::vector<SensorOverlapEvent> sensorBeginEvents;
    std::vector<SensorOverlapEvent> sensorEndEvents;
    std::vector<CollisionEvent> activeCollisionEvents;
    std::vector<CollisionEvent> collisionBeginEvents;
    std::vector<CollisionEvent> collisionEndEvents;
    CollisionCallback collisionCallback;
    PreSolveCallback preSolveCallback;
    std::vector<FluidVolume*> fluidVolumes;
    std::vector<BodyThruster*> thrusters;
    std::vector<KinematicDriver*> kinematicDrivers;
    mutable DynamicAABBTree broadPhaseTree;
    mutable std::unordered_map<RigidBody*, int> bodyProxies;

    void syncSpatialProxies(float velocityLeadTime = 0.0f) const;
    void applyKinematicDrivers(float deltaTime);
    void applyFluidsAndThrusters(float deltaTime);

    void applyRollingResistance(
        RigidBody& body,
        const PlaneCollider& plane,
        float deltaTime
    );

public:
    PhysicsWorld();

    void addBody(RigidBody* body);
    void removeBody(RigidBody* body);
    void wakeAllBodies();
    void addPlane(PlaneCollider* plane);
    void removePlane(PlaneCollider* plane);
    void addDistanceJoint(DistanceJoint* joint);
    void removeDistanceJoint(DistanceJoint* joint);
    void addRevoluteJoint(RevoluteJoint* joint);
    void addWeldJoint(WeldJoint* joint);
    void addPrismaticJoint(PrismaticJoint* joint);
    void addPulleyJoint(PulleyJoint* joint);
    void addGearJoint(GearJoint* joint);
    void addWheelJoint(WheelJoint* joint);
    void addSoftBody(SoftBody* softBody);
    void removeSoftBody(SoftBody* softBody);
    void addFluidVolume(FluidVolume* volume);
    void removeFluidVolume(FluidVolume* volume);
    void clearFluidVolumes();
    const std::vector<FluidVolume*>& getFluidVolumes() const;
    void addThruster(BodyThruster* thruster);
    void removeThruster(BodyThruster* thruster);
    void clearThrusters();
    const std::vector<BodyThruster*>& getThrusters() const;
    void addKinematicDriver(KinematicDriver* driver);
    void removeKinematicDriver(KinematicDriver* driver);
    void clearKinematicDrivers();
    const std::vector<KinematicDriver*>& getKinematicDrivers() const;
    std::size_t applyExplosion(
        const Vector2& center,
        float radius,
        float peakImpulse,
        float angularScatter = 0.2f
    );

    const std::vector<RigidBody*>& getBodies() const;
    const std::vector<PlaneCollider*>& getPlanes() const;
    const std::vector<DistanceJoint*>& getDistanceJoints() const;
    const std::vector<RevoluteJoint*>& getRevoluteJoints() const;
    const std::vector<WeldJoint*>& getWeldJoints() const;
    const std::vector<PrismaticJoint*>& getPrismaticJoints() const;
    const std::vector<PulleyJoint*>& getPulleyJoints() const;
    const std::vector<GearJoint*>& getGearJoints() const;
    const std::vector<WheelJoint*>& getWheelJoints() const;
    const std::vector<SoftBody*>& getSoftBodies() const;

    void update(float deltaTime);

    void setGravity(const Vector2& gravity);
    const Vector2& getGravity() const;
    void setSolverIterations(int iterations);
    int getSolverIterations() const;
    void setPositionIterations(int iterations);
    int getPositionIterations() const;
    void setSoftBodyIterations(int iterations);
    int getSoftBodyIterations() const;
    void setWarmStarting(bool enabled);
    bool isWarmStartingEnabled() const;
    void setSleepingEnabled(bool enabled);
    bool isSleepingEnabled() const;
    void setContinuousCollisionEnabled(bool enabled);
    bool isContinuousCollisionEnabled() const;
    const StepStats& getLastStepStats() const;
    const std::vector<ContactDebugInfo>& getLastContactDebugInfo() const;
    const std::vector<SensorOverlapEvent>& getActiveSensorOverlaps() const;
    const std::vector<SensorOverlapEvent>& getSensorBeginEvents() const;
    const std::vector<SensorOverlapEvent>& getSensorEndEvents() const;
    const std::vector<CollisionEvent>& getCollisionBeginEvents() const;
    const std::vector<CollisionEvent>& getCollisionStayEvents() const;
    const std::vector<CollisionEvent>& getCollisionEndEvents() const;
    void setCollisionCallback(CollisionCallback callback);
    void setPreSolveCallback(PreSolveCallback callback);
    const DynamicAABBTree& getBroadPhaseTree() const;

    RigidBody* findBodyAtPoint(
        const Vector2& worldPoint,
        bool includeStatic = false
    ) const;

    RaycastHit raycast(
        const Vector2& start,
        const Vector2& end,
        bool includePlanes = true,
        bool includeStatic = true,
        std::uint16_t collisionMask = 0xFFFFU,
        bool includeSensors = true
    ) const;

    std::vector<RaycastHit> raycastAll(
        const Vector2& start,
        const Vector2& end,
        bool includePlanes = true,
        bool includeStatic = true,
        std::uint16_t collisionMask = 0xFFFFU,
        bool includeSensors = true
    ) const;

    std::vector<RigidBody*> queryAABB(
        const WorldAABB& aabb,
        bool includeStatic = true,
        bool exactShapeTest = true,
        std::uint16_t collisionMask = 0xFFFFU,
        bool includeSensors = true
    ) const;

    std::vector<RigidBody*> queryPoint(
        const Vector2& worldPoint,
        bool includeStatic = true,
        std::uint16_t collisionMask = 0xFFFFU,
        bool includeSensors = true
    ) const;

    std::vector<RigidBody*> queryShape(
        const RigidBody& probeShape,
        bool includeStatic = true,
        std::uint16_t collisionMask = 0xFFFFU,
        bool includeSensors = true
    ) const;

    void step(float frameTime);
};
