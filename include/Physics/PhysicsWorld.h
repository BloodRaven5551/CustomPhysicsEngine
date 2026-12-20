
#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <memory>
#include <unordered_map>
#include <vector>

#include "Physics/DistanceJoint.h"
#include "Physics/GearJoint.h"
#include "Physics/PrismaticJoint.h"
#include "Physics/PulleyJoint.h"
#include "Physics/RevoluteJoint.h"
#include "Physics/RigidBody.h"
#include "Physics/SPHFluid.h"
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
    SPHFluid sphFluid;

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
     * @brief Out-of-plane uniform magnetic field zone curving moving charges via F = q (v x B).
     *        Positive strengthB points out of the screen (+Z); negative points into the screen (-Z).
     */
    struct MagneticField
    {
        WorldAABB bounds;
        float strengthB = 2.0f;
        bool enabled = true;
    };

    /**
     * @brief Linked portal segment pair transforming position, velocity, and orientation
     *        cleanly between portal A and portal B exit frames.
     */
    struct PortalPair
    {
        Vector2 centerA;
        Vector2 normalA = Vector2(1.0f, 0.0f);
        float halfLengthA = 0.85f;

        Vector2 centerB;
        Vector2 normalB = Vector2(-1.0f, 0.0f);
        float halfLengthB = 0.85f;

        bool enabled = true;
        bool bidirectional = true;
        float exitSpeedBoost = 1.0f;
        float flashTimer = 0.0f;
    };

    /**
     * @brief Localized slow-motion (<1.0) or fast-forward (>1.0) time-dilation zone.
     */
    struct TimeZone
    {
        WorldAABB bounds;
        float timeScale = 0.25f;
        bool enabled = true;
    };

    /**
     * @brief Visual/diagnostic record emitted when an explosive body detonates.
     */
    struct ThermalBlastEvent
    {
        Vector2 center;
        float radius = 4.2f;
        float peakImpulse = 28.0f;
    };

    enum class TriggerEventType : int
    {
        SensorEnter = 0,
        ImpactThreshold = 1,
        TimerInterval = 2,
        KeyPressed = 3
    };

    enum class TriggerActionType : int
    {
        FireThruster = 0,
        TriggerDecoupler = 1,
        SetMotorSpeed = 2,
        TogglePortal = 3,
        SpawnImpulse = 4,
        DetonateBlast = 5
    };

    /**
     * @brief No-code event-to-action rule linking sensors, impacts, timers, and
     *        Play-Mode keys (WASD/Arrows/Space/E) to physics actuators.
     */
    struct TriggerRule
    {
        TriggerEventType eventType = TriggerEventType::SensorEnter;
        TriggerActionType actionType = TriggerActionType::DetonateBlast;
        RigidBody* sourceBody = nullptr;
        RigidBody* targetBody = nullptr;
        float threshold = 2.0f;
        float actionValue = 16.0f;
        int keyCode = 4; // 0=W,1=A,2=S,3=D,4=Space,5=Up,6=Down,7=Left,8=Right,9=E
        bool oneShot = false;
        bool fired = false;
        bool enabled = true;
        float timerAccum = 0.0f;
        float flashTimer = 0.0f;
    };

    /**
     * @brief Directional rocket / RCS thruster attached in a body's local coordinate frame.
     */
    struct BodyThruster
    {
        RigidBody* body = nullptr;
        Vector2 localPoint = Vector2(0.0f, 0.0f);
        Vector2 localDirection = Vector2(0.0f, -1.0f);
        float thrustForce = 25.0f;
        bool enabled = true;
        int stage = 1;                  // 1..4 staging index
        float fuelCapacity = 0.0f;      // 0 = infinite fuel; >0 = finite fuel reserve
        float fuelRemaining = 0.0f;     // Remaining fuel drained while thrusting
        float burnRate = 1.0f;          // Fuel units per second
        float burnDelay = 0.0f;         // Seconds delay after ignition trigger
        float ignitionTimer = 0.0f;     // Elapsed time since ignition
        bool isRCS = false;             // True for attitude/reaction-control jets
    };

    /**
     * @brief Radial gravity source (planet/moon) with optional atmospheric drag shell.
     */
    struct GravityWell
    {
        RigidBody* body = nullptr;       // Optional body anchor (tracks body->getPosition())
        Vector2 center = Vector2(0.0f, 0.0f);
        float strengthMu = 260.0f;       // Gravitational parameter G*M
        float minRadius = 2.0f;          // Softening/core radius
        float maxRadius = 45.0f;         // Outer sphere of influence (0 = unlimited)
        float atmosphereRadius = 3.4f;   // 0 = airless; > minRadius = atmospheric shell
        float atmosphereDensity = 1.2f;  // Surface air density inside shell
        bool enabled = true;

        Vector2 effectiveCenter() const
        {
            return (body != nullptr) ? body->getPosition() : center;
        }
    };

    /**
     * @brief Breakable rocket stage decoupler bound to a WeldJoint.
     */
    struct StageDecoupler
    {
        WeldJoint* weldJoint = nullptr;
        int stage = 2;                   // Separates when this stage triggers
        float separationImpulse = 4.5f;  // Push-apart impulse between stages
        bool triggered = false;
    };

    /**
     * @brief Analytical Keplerian conic prediction around the strongest GravityWell.
     */
    struct OrbitPrediction
    {
        bool valid = false;
        bool boundEllipse = false;
        bool suborbitalImpact = false;
        const GravityWell* primaryWell = nullptr;
        Vector2 center = Vector2(0.0f, 0.0f);
        float apoapsisRadius = 0.0f;
        float periapsisRadius = 0.0f;
        float eccentricity = 0.0f;
        Vector2 apoapsisPoint = Vector2(0.0f, 0.0f);
        Vector2 periapsisPoint = Vector2(0.0f, 0.0f);
        std::vector<Vector2> points;
    };

    /**
     * @brief Queued Voronoi shatter event produced by exceeding body fracture threshold.
     */
    struct PendingFracture
    {
        RigidBody* body = nullptr;
        Vector2 impactPoint = Vector2(0.0f, 0.0f);
        Vector2 impactNormal = Vector2(0.0f, -1.0f);
        float impactImpulse = 0.0f;
    };

    /**
     * @brief Output summary from processing one fractured RigidBody into convex shards.
     */
    struct FractureResult
    {
        RigidBody* parentBody = nullptr;
        Vector2 impactPoint = Vector2(0.0f, 0.0f);
        std::vector<RigidBody*> shards;
    };

    /**
     * @brief Animated 2-piece cut/snapped joint remnant (springs, pulley ropes, rods/beams)
     *        showing live physical recoil and falling tails after a blade cut or overload snap.
     */
    struct CutJointRemnant
    {
        enum class Kind : int
        {
            Spring = 0,
            Rod = 1,
            PulleyRope = 2,
            Beam = 3
        };
        Kind kind = Kind::Rod;
        RigidBody* bodyA = nullptr;
        RigidBody* bodyB = nullptr;
        Vector2 localAnchorA;
        Vector2 localAnchorB;
        Vector2 groundA;
        Vector2 groundB;
        Vector2 cutPoint;
        Vector2 freeEndA;
        Vector2 freeVelA;
        Vector2 freeEndB;
        Vector2 freeVelB;
        float restLenA = 0.5f;
        float restLenB = 0.5f;
        int cutSegment = 0; // PulleyRope: 0=left, 1=top, 2=right
        int stageA = 0;     // PulleyRope: wheels left on A side (0, 1, or 2)
        int stageB = 0;     // PulleyRope: wheels left on B side (0, 1, or 2)
        bool persistent = false;
        float age = 0.0f;
        float duration = 2.6f;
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
    std::vector<MagneticField*> magneticFields;
    std::vector<PortalPair*> portalPairs;
    std::vector<TimeZone*> timeZones;
    struct PortalCooldown
    {
        RigidBody* body = nullptr;
        const PortalPair* portal = nullptr;
        float timer = 0.0f;
    };
    std::vector<PortalCooldown> portalCooldowns;
    std::vector<ThermalBlastEvent> thermalBlastEvents;
    std::vector<TriggerRule*> triggerRules;
    std::array<bool, 10> triggerKeyStates{};
    std::array<bool, 10> prevTriggerKeyStates{};
    float coulombConstant = 25.0f;
    std::vector<BodyThruster*> thrusters;
    std::vector<GravityWell*> gravityWells;
    std::vector<StageDecoupler*> stageDecouplers;
    std::vector<KinematicDriver*> kinematicDrivers;
    std::vector<PendingFracture> pendingFractures;
    std::vector<CutJointRemnant> cutJointRemnants;
    struct StickyCooldown
    {
        RigidBody* bodyA = nullptr;
        RigidBody* bodyB = nullptr;
        const PlaneCollider* plane = nullptr;
        float timer = 0.0f;
    };
    std::vector<std::unique_ptr<WeldJoint>> ownedStickyWelds;
    std::vector<std::unique_ptr<RigidBody>> ownedStickyPlaneAnchors;
    std::unordered_map<const WeldJoint*, const PlaneCollider*> stickyWeldPlanes;
    std::vector<StickyCooldown> stickyCooldowns;
    mutable DynamicAABBTree broadPhaseTree;
    mutable std::unordered_map<RigidBody*, int> bodyProxies;

    void syncSpatialProxies(float velocityLeadTime = 0.0f) const;
    void applyKinematicDrivers(float deltaTime);
    void applyFluidsAndThrusters(float deltaTime);
    void applyElectromagnetism();
    void updatePortals(float deltaTime);
    void updateThermodynamics(float deltaTime);
    void evaluateTriggerRules(float deltaTime);
    float getBodyTimeScale(const RigidBody* body) const;
    void updateCutJointRemnants(float deltaTime);
    void cleanupBrokenStickyWelds(float deltaTime, float cooldownSeconds = 0.45f);
    void processStickyContacts();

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
    void addMagneticField(MagneticField* field);
    void removeMagneticField(MagneticField* field);
    void clearMagneticFields();
    const std::vector<MagneticField*>& getMagneticFields() const;
    void setCoulombConstant(float k);
    float getCoulombConstant() const;
    void addPortalPair(PortalPair* portal);
    void removePortalPair(PortalPair* portal);
    void clearPortalPairs();
    const std::vector<PortalPair*>& getPortalPairs() const;
    void addTimeZone(TimeZone* zone);
    void removeTimeZone(TimeZone* zone);
    void clearTimeZones();
    const std::vector<TimeZone*>& getTimeZones() const;
    std::vector<ThermalBlastEvent> drainThermalBlastEvents();
    void detonateBody(RigidBody* body);
    void addTriggerRule(TriggerRule* rule);
    void removeTriggerRule(TriggerRule* rule);
    void clearTriggerRules();
    const std::vector<TriggerRule*>& getTriggerRules() const;
    void setTriggerKeyState(int keyIndex, bool pressed);
    void clearTriggerKeys();
    void addThruster(BodyThruster* thruster);
    void removeThruster(BodyThruster* thruster);
    void clearThrusters();
    const std::vector<BodyThruster*>& getThrusters() const;
    void addGravityWell(GravityWell* well);
    void removeGravityWell(GravityWell* well);
    void clearGravityWells();
    const std::vector<GravityWell*>& getGravityWells() const;
    void addStageDecoupler(StageDecoupler* decoupler);
    void removeStageDecoupler(StageDecoupler* decoupler);
    void clearStageDecouplers();
    const std::vector<StageDecoupler*>& getStageDecouplers() const;
    std::size_t triggerRocketStage(int stageNumber);
    OrbitPrediction computeOrbitPrediction(
        const RigidBody& body,
        std::size_t sampleCount = 72
    ) const;
    void queueFracture(
        RigidBody* body,
        const Vector2& impactPoint,
        const Vector2& impactNormal,
        float impulse
    );
    const std::vector<PendingFracture>& getPendingFractures() const;
    std::size_t processPendingFractures(
        std::vector<RigidBody>& shardStorage,
        std::vector<FractureResult>* outResults = nullptr
    );
    std::size_t sliceBodiesWithSegment(
        const Vector2& segA,
        const Vector2& segB,
        std::vector<RigidBody>& shardStorage,
        std::vector<FractureResult>* outResults = nullptr
    );
    std::size_t sliceAllWithSegment(
        const Vector2& segA,
        const Vector2& segB,
        std::vector<RigidBody>& shardStorage,
        std::vector<FractureResult>* outBodySlices = nullptr
    );
    const std::vector<CutJointRemnant>& getCutJointRemnants() const;
    void clearCutJointRemnants();
    SPHFluid& getSPHFluid();
    const SPHFluid& getSPHFluid() const;
    void clearSPHParticles();
    std::size_t getStickyWeldCount() const;
    std::size_t detachStickyWelds(RigidBody* body);
    void clearStickyWelds();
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
