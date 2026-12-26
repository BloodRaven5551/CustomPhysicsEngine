
#pragma once

#include <string>

#include "Math/Vector2.h"
#include "Collision/AABBCollider.h"
#include "Collision/CapsuleCollider.h"
#include "Collision/ChainCollider.h"
#include "Collision/CircleCollider.h"
#include "Collision/CollisionFilter.h"
#include "Collision/CompoundCollider.h"
#include "Collision/OBBCollider.h"
#include "Collision/PolygonCollider.h"
#include "Physics/Material.h"

enum class BodyType
{
    Static,
    Kinematic,
    Dynamic
};

enum class ColliderType
{
    Circle,
    AABB,
    OBB,
    Polygon,
    Capsule,
    Compound,
    Chain
};

class RigidBody
{
private:
    Vector2 position;
    Vector2 velocity;
    Vector2 acceleration;

    Vector2 force;

    float mass;
    float inverseMass;
    BodyType bodyType;
    float dynamicMass;
    float dynamicMomentOfInertia;

    float rotation;
    float angularVelocity;
    float angularAcceleration;

    float torque;

    float momentOfInertia;
    float inverseMomentOfInertia;

    float linearDamping;
    float angularDamping;

    bool awake;
    float computeShapeInertia(float targetMass) const;
    void syncMassAndInertiaForType();
    void finalizeColliderChange();
    bool allowSleep;
    float sleepTimer;
    bool bullet = false;
    bool sensor = false;
    bool aeroEnabled = false;
    float aeroLiftCoefficient = 1.4f;
    float aeroDragCoefficient = 0.35f;
    float aeroMagnusCoefficient = 0.45f;

    bool fracturable = false;
    float fractureImpulseThreshold = 14.0f;
    int fractureShardCount = 6;
    int fractureGeneration = 0;
    int maxFractureDepth = 2;

    bool sticky = false;
    float stickyThreshold = 1.0f;
    float stickyBreakForce = 35.0f;
    float stickyBreakTorque = 18.0f;

    float electricCharge = 0.0f;

    float temperature = 20.0f;
    float ignitionTemp = 260.0f;
    float coolingRate = 18.0f;
    bool flammable = false;
    bool burning = false;
    float burnTimer = 0.0f;
    bool explosive = false;
    float explosiveRadius = 4.2f;
    float explosiveStrength = 28.0f;
    float explosiveFuse = 0.65f;

    // Pure-data per-object audio settings (zero audio dependencies in Physics core)
    bool soundEnabled = true;
    int soundMaterial = 0; // 0=Auto, 1=Default, 2=Metal, 3=Glass, 4=Heavy
    std::string customImpactSoundPath;

    Material material;
    CollisionFilter filter;

    ColliderType colliderType;
    CircleCollider collider;
    AABBCollider aabbCollider;
    OBBCollider obbCollider;
    PolygonCollider polygonCollider;
    CapsuleCollider capsuleCollider;
    CompoundCollider compoundCollider;
    ChainCollider chainCollider;

public:
    RigidBody(
        float mass,
        Vector2 position,
        float radius = 0.4f,
        float restitution = 0.2f
    );

    RigidBody(
        float mass,
        Vector2 position,
        const AABBCollider& aabb,
        float restitution = 0.2f
    );

    RigidBody(
        float mass,
        Vector2 position,
        const OBBCollider& obb,
        float rotation = 0.0f,
        float restitution = 0.2f
    );

    RigidBody(
        float mass,
        Vector2 position,
        const PolygonCollider& polygon,
        float rotation = 0.0f,
        float restitution = 0.2f
    );

    RigidBody(
        float mass,
        Vector2 position,
        const CapsuleCollider& capsule,
        float rotation = 0.0f,
        float restitution = 0.2f
    );

    RigidBody(
        float mass,
        Vector2 position,
        const CompoundCollider& compound,
        float rotation = 0.0f,
        float restitution = 0.2f
    );

    RigidBody(
        float mass,
        Vector2 position,
        const ChainCollider& chain,
        float rotation = 0.0f,
        float restitution = 0.2f
    );

    void applyForce(const Vector2& force);
    void applyForceAtPoint(
        const Vector2& appliedForce,
        const Vector2& worldPoint
    );
    void applyLocalForce(const Vector2& localForce);
    void applyLocalForceAtLocalPoint(
        const Vector2& localForce,
        const Vector2& localPoint
    );
    void applyTorque(float appliedTorque);

    void applyImpulse(const Vector2& impulse);
    void applyAngularImpulse(float angularImpulse);
    void applyImpulseAtPoint(
        const Vector2& impulse,
        const Vector2& worldPoint
    );

    Vector2 getWorldPoint(const Vector2& localPoint) const;
    Vector2 getWorldVector(const Vector2& localVector) const;
    Vector2 getVelocityAtWorldPoint(const Vector2& worldPoint) const;

    void integrateVelocities(float deltaTime);
    void integratePositions(float deltaTime);
    void update(float deltaTime);

    Vector2 getPosition() const;
    Vector2 getVelocity() const;
    Vector2 getAcceleration() const;

    float getMass() const;
    float getDynamicMass() const;
    float getInverseMass() const;

    BodyType getBodyType() const;
    void setBodyType(BodyType type);
    bool isStatic() const;
    bool isKinematic() const;
    bool isDynamic() const;

    float getRotation() const;
    float getAngularVelocity() const;
    float getAngularAcceleration() const;

    float getTorque() const;

    float getMomentOfInertia() const;
    float getInverseMomentOfInertia() const;

    float getLinearDamping() const;
    float getAngularDamping() const;

    float getRestitution() const;
    float getStaticFriction() const;
    float getDynamicFriction() const;

    Material& getMaterial();
    const Material& getMaterial() const;

    void setPosition(const Vector2& newPosition);
    void setVelocity(const Vector2& newVelocity);

    void setRotation(float newRotation);
    void setAngularVelocity(float newAngularVelocity);

    void setLinearDamping(float damping);
    void setAngularDamping(float damping);

    bool isAwake() const;
    void setAwake(bool isAwake);

    bool canSleep() const;
    void setCanSleep(bool allowed);

    float getSleepTimer() const;
    void advanceSleepTimer(float deltaTime);
    void resetSleepTimer();

    bool isBullet() const;
    void setBullet(bool isBulletBody);

    bool isSensor() const;
    void setSensor(bool isSensorBody);

    bool isAerodynamicsEnabled() const;
    void setAerodynamicsEnabled(bool enabled);
    float getAeroLiftCoefficient() const;
    void setAeroLiftCoefficient(float liftCoeff);
    float getAeroDragCoefficient() const;
    void setAeroDragCoefficient(float dragCoeff);
    float getAeroMagnusCoefficient() const;
    void setAeroMagnusCoefficient(float magnusCoeff);

    bool isFracturable() const;
    void setFracturable(bool enabled);
    float getFractureImpulseThreshold() const;
    void setFractureImpulseThreshold(float impulseThreshold);
    int getFractureShardCount() const;
    void setFractureShardCount(int count);
    int getFractureGeneration() const;
    void setFractureGeneration(int generation);
    int getMaxFractureDepth() const;
    void setMaxFractureDepth(int depth);

    bool isSticky() const;
    void setSticky(bool enabled);
    float getStickyThreshold() const;
    void setStickyThreshold(float impulseThreshold);
    float getStickyBreakForce() const;
    void setStickyBreakForce(float breakForce);
    float getStickyBreakTorque() const;
    void setStickyBreakTorque(float breakTorque);

    float getElectricCharge() const;
    void setElectricCharge(float charge);

    float getTemperature() const;
    void setTemperature(float tempCelsius);
    void addHeat(float deltaCelsius);
    float getIgnitionTemp() const;
    void setIgnitionTemp(float tempCelsius);
    float getCoolingRate() const;
    void setCoolingRate(float rate);
    bool isFlammable() const;
    void setFlammable(bool enabled);
    bool isBurning() const;
    void setBurning(bool enabled);
    float getBurnTimer() const;
    void setBurnTimer(float seconds);
    bool isExplosive() const;
    void setExplosive(bool enabled);
    float getExplosiveRadius() const;
    void setExplosiveRadius(float radius);
    float getExplosiveStrength() const;
    void setExplosiveStrength(float strength);
    float getExplosiveFuse() const;
    void setExplosiveFuse(float seconds);

    bool isSoundEnabled() const;
    void setSoundEnabled(bool enabled);
    int getSoundMaterial() const;
    void setSoundMaterial(int matIndex);
    const std::string& getCustomImpactSoundPath() const;
    void setCustomImpactSoundPath(const std::string& path);

    const CollisionFilter& getCollisionFilter() const;
    void setCollisionFilter(const CollisionFilter& newFilter);
    void setCategoryBits(std::uint16_t bits);
    void setMaskBits(std::uint16_t bits);
    void setGroupIndex(std::int16_t group);

    float getBoundingRadius() const;
    float getMinimumExtent() const;

    void setRestitution(float restitution);
    void setMass(float newMass);

    void setCircleCollider(const CircleCollider& newCircle);
    void setOBBCollider(const OBBCollider& newOBB);
    void setPolygonCollider(const PolygonCollider& newPolygon);
    void setCapsuleCollider(const CapsuleCollider& newCapsule);
    void setCompoundCollider(const CompoundCollider& newCompound);
    void setChainCollider(const ChainCollider& newChain);

    ColliderType getColliderType() const;

    CircleCollider& getCollider();
    const CircleCollider& getCollider() const;

    AABBCollider& getAABBCollider();
    const AABBCollider& getAABBCollider() const;

    OBBCollider& getOBBCollider();
    const OBBCollider& getOBBCollider() const;

    PolygonCollider& getPolygonCollider();
    const PolygonCollider& getPolygonCollider() const;

    CapsuleCollider& getCapsuleCollider();
    const CapsuleCollider& getCapsuleCollider() const;

    CompoundCollider& getCompoundCollider();
    const CompoundCollider& getCompoundCollider() const;

    ChainCollider& getChainCollider();
    const ChainCollider& getChainCollider() const;
};
