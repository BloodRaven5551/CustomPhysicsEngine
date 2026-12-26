
#include "Physics/RigidBody.h"

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>

RigidBody::RigidBody(
    float mass,
    Vector2 position,
    float radius,
    float restitution
)
    : position(position),
      velocity(0.0f, 0.0f),
      acceleration(0.0f, 0.0f),
      force(0.0f, 0.0f),
      mass(mass),
      inverseMass(mass > 0.0f ? 1.0f / mass : 0.0f),
      bodyType(mass > 0.0f ? BodyType::Dynamic : BodyType::Static),
      dynamicMass(mass),
      dynamicMomentOfInertia(
          mass > 0.0f
              ? 0.5f * mass * radius * radius
              : 0.0f
      ),
      rotation(0.0f),
      angularVelocity(0.0f),
      angularAcceleration(0.0f),
      torque(0.0f),
      momentOfInertia(
          mass > 0.0f
              ? 0.5f * mass * radius * radius
              : 0.0f
      ),
      inverseMomentOfInertia(
          mass > 0.0f && radius > 0.0f
              ? 1.0f / (0.5f * mass * radius * radius)
              : 0.0f
      ),
      linearDamping(0.0f),
      angularDamping(0.0f),
      awake(mass > 0.0f),
      allowSleep(true),
      sleepTimer(0.0f),
      material(restitution),
      colliderType(ColliderType::Circle),
      collider(radius),
      aabbCollider(0.5f, 0.5f),
      obbCollider(0.5f, 0.5f),
      polygonCollider(PolygonCollider::makeRegular(3, 0.5f)),
      capsuleCollider(0.25f, 0.5f)
{
    if (mass < 0.0f)
    {
        throw std::invalid_argument(
            "Mass cannot be negative"
        );
    }
}

RigidBody::RigidBody(
    float mass,
    Vector2 position,
    const AABBCollider& aabb,
    float restitution
)
    : position(position),
      velocity(0.0f, 0.0f),
      acceleration(0.0f, 0.0f),
      force(0.0f, 0.0f),
      mass(mass),
      inverseMass(mass > 0.0f ? 1.0f / mass : 0.0f),
      bodyType(mass > 0.0f ? BodyType::Dynamic : BodyType::Static),
      dynamicMass(mass),
      dynamicMomentOfInertia(0.0f),
      rotation(0.0f),
      angularVelocity(0.0f),
      angularAcceleration(0.0f),
      torque(0.0f),
      momentOfInertia(0.0f),
      inverseMomentOfInertia(0.0f),
      linearDamping(0.0f),
      angularDamping(0.0f),
      awake(mass > 0.0f),
      allowSleep(true),
      sleepTimer(0.0f),
      material(restitution),
      colliderType(ColliderType::AABB),
      collider(0.5f),
      aabbCollider(aabb),
      obbCollider(0.5f, 0.5f),
      polygonCollider(PolygonCollider::makeRegular(3, 0.5f)),
      capsuleCollider(0.25f, 0.5f)
{
    if (mass < 0.0f)
    {
        throw std::invalid_argument(
            "Mass cannot be negative"
        );
    }
}

RigidBody::RigidBody(
    float mass,
    Vector2 position,
    const OBBCollider& obb,
    float rotation,
    float restitution
)
    : position(position),
      velocity(0.0f, 0.0f),
      acceleration(0.0f, 0.0f),
      force(0.0f, 0.0f),
      mass(mass),
      inverseMass(mass > 0.0f ? 1.0f / mass : 0.0f),
      bodyType(mass > 0.0f ? BodyType::Dynamic : BodyType::Static),
      dynamicMass(mass),
      dynamicMomentOfInertia(
          mass > 0.0f
              ? (1.0f / 3.0f) * mass *
                    (obb.getHalfWidth() * obb.getHalfWidth() +
                     obb.getHalfHeight() * obb.getHalfHeight())
              : 0.0f
      ),
      rotation(rotation),
      angularVelocity(0.0f),
      angularAcceleration(0.0f),
      torque(0.0f),
      momentOfInertia(
          mass > 0.0f
              ? (1.0f / 3.0f) * mass *
                    (obb.getHalfWidth() * obb.getHalfWidth() +
                     obb.getHalfHeight() * obb.getHalfHeight())
              : 0.0f
      ),
      inverseMomentOfInertia(
          mass > 0.0f
              ? 1.0f /
                    ((1.0f / 3.0f) * mass *
                     (obb.getHalfWidth() * obb.getHalfWidth() +
                      obb.getHalfHeight() * obb.getHalfHeight()))
              : 0.0f
      ),
      linearDamping(0.0f),
      angularDamping(0.0f),
      awake(mass > 0.0f),
      allowSleep(true),
      sleepTimer(0.0f),
      material(restitution),
      colliderType(ColliderType::OBB),
      collider(0.5f),
      aabbCollider(0.5f, 0.5f),
      obbCollider(obb),
      polygonCollider(PolygonCollider::makeRegular(3, 0.5f)),
      capsuleCollider(0.25f, 0.5f)
{
    if (mass < 0.0f)
    {
        throw std::invalid_argument(
            "Mass cannot be negative"
        );
    }
}

RigidBody::RigidBody(
    float mass,
    Vector2 position,
    const PolygonCollider& polygon,
    float rotation,
    float restitution
)
    : position(position),
      velocity(0.0f, 0.0f),
      acceleration(0.0f, 0.0f),
      force(0.0f, 0.0f),
      mass(mass),
      inverseMass(mass > 0.0f ? 1.0f / mass : 0.0f),
      bodyType(mass > 0.0f ? BodyType::Dynamic : BodyType::Static),
      dynamicMass(mass),
      dynamicMomentOfInertia(
          mass > 0.0f
              ? mass * polygon.getUnitMomentOfInertia()
              : 0.0f
      ),
      rotation(rotation),
      angularVelocity(0.0f),
      angularAcceleration(0.0f),
      torque(0.0f),
      momentOfInertia(
          mass > 0.0f
              ? mass * polygon.getUnitMomentOfInertia()
              : 0.0f
      ),
      inverseMomentOfInertia(
          mass > 0.0f && polygon.getUnitMomentOfInertia() > 0.0f
              ? 1.0f / (mass * polygon.getUnitMomentOfInertia())
              : 0.0f
      ),
      linearDamping(0.0f),
      angularDamping(0.0f),
      awake(mass > 0.0f),
      allowSleep(true),
      sleepTimer(0.0f),
      material(restitution),
      colliderType(ColliderType::Polygon),
      collider(0.5f),
      aabbCollider(0.5f, 0.5f),
      obbCollider(0.5f, 0.5f),
      polygonCollider(polygon),
      capsuleCollider(0.25f, 0.5f)
{
    if (mass < 0.0f)
    {
        throw std::invalid_argument(
            "Mass cannot be negative"
        );
    }
}

RigidBody::RigidBody(
    float mass,
    Vector2 position,
    const CapsuleCollider& capsule,
    float rotation,
    float restitution
)
    : position(position),
      velocity(0.0f, 0.0f),
      acceleration(0.0f, 0.0f),
      force(0.0f, 0.0f),
      mass(mass),
      inverseMass(mass > 0.0f ? 1.0f / mass : 0.0f),
      bodyType(mass > 0.0f ? BodyType::Dynamic : BodyType::Static),
      dynamicMass(mass),
      dynamicMomentOfInertia(
          mass > 0.0f
              ? mass * capsule.getUnitMomentOfInertia()
              : 0.0f
      ),
      rotation(rotation),
      angularVelocity(0.0f),
      angularAcceleration(0.0f),
      torque(0.0f),
      momentOfInertia(
          mass > 0.0f
              ? mass * capsule.getUnitMomentOfInertia()
              : 0.0f
      ),
      inverseMomentOfInertia(
          mass > 0.0f && capsule.getUnitMomentOfInertia() > 0.0f
              ? 1.0f / (mass * capsule.getUnitMomentOfInertia())
              : 0.0f
      ),
      linearDamping(0.0f),
      angularDamping(0.0f),
      awake(mass > 0.0f),
      allowSleep(true),
      sleepTimer(0.0f),
      material(restitution),
      colliderType(ColliderType::Capsule),
      collider(0.5f),
      aabbCollider(0.5f, 0.5f),
      obbCollider(0.5f, 0.5f),
      polygonCollider(PolygonCollider::makeRegular(3, 0.5f)),
      capsuleCollider(capsule)
{
    if (mass < 0.0f)
    {
        throw std::invalid_argument(
            "Mass cannot be negative"
        );
    }
}

RigidBody::RigidBody(
    float mass,
    Vector2 position,
    const CompoundCollider& compound,
    float rotation,
    float restitution
)
    : position(position),
      velocity(0.0f, 0.0f),
      acceleration(0.0f, 0.0f),
      force(0.0f, 0.0f),
      mass(mass),
      inverseMass(mass > 0.0f ? 1.0f / mass : 0.0f),
      bodyType(mass > 0.0f ? BodyType::Dynamic : BodyType::Static),
      dynamicMass(mass),
      dynamicMomentOfInertia(
          mass > 0.0f
              ? mass * compound.getUnitMomentOfInertia()
              : 0.0f
      ),
      rotation(rotation),
      angularVelocity(0.0f),
      angularAcceleration(0.0f),
      torque(0.0f),
      momentOfInertia(
          mass > 0.0f
              ? mass * compound.getUnitMomentOfInertia()
              : 0.0f
      ),
      inverseMomentOfInertia(
          mass > 0.0f && compound.getUnitMomentOfInertia() > 0.0f
              ? 1.0f / (mass * compound.getUnitMomentOfInertia())
              : 0.0f
      ),
      linearDamping(0.0f),
      angularDamping(0.0f),
      awake(mass > 0.0f),
      allowSleep(true),
      sleepTimer(0.0f),
      material(restitution),
      colliderType(ColliderType::Compound),
      collider(0.5f),
      aabbCollider(0.5f, 0.5f),
      obbCollider(0.5f, 0.5f),
      polygonCollider(PolygonCollider::makeRegular(3, 0.5f)),
      capsuleCollider(0.25f, 0.5f),
      compoundCollider(compound)
{
    if (mass < 0.0f)
    {
        throw std::invalid_argument(
            "Mass cannot be negative"
        );
    }
}

RigidBody::RigidBody(
    float mass,
    Vector2 position,
    const ChainCollider& chain,
    float rotation,
    float restitution
)
    : position(position),
      velocity(0.0f, 0.0f),
      acceleration(0.0f, 0.0f),
      force(0.0f, 0.0f),
      mass(mass),
      inverseMass(mass > 0.0f ? 1.0f / mass : 0.0f),
      bodyType(mass > 0.0f ? BodyType::Dynamic : BodyType::Static),
      dynamicMass(mass),
      dynamicMomentOfInertia(
          mass > 0.0f
              ? mass * chain.getUnitMomentOfInertia()
              : 0.0f
      ),
      rotation(rotation),
      angularVelocity(0.0f),
      angularAcceleration(0.0f),
      torque(0.0f),
      momentOfInertia(
          mass > 0.0f
              ? mass * chain.getUnitMomentOfInertia()
              : 0.0f
      ),
      inverseMomentOfInertia(
          mass > 0.0f && chain.getUnitMomentOfInertia() > 0.0f
              ? 1.0f / (mass * chain.getUnitMomentOfInertia())
              : 0.0f
      ),
      linearDamping(0.0f),
      angularDamping(0.0f),
      awake(mass > 0.0f),
      allowSleep(true),
      sleepTimer(0.0f),
      material(restitution),
      colliderType(ColliderType::Chain),
      collider(0.5f),
      aabbCollider(0.5f, 0.5f),
      obbCollider(0.5f, 0.5f),
      polygonCollider(PolygonCollider::makeRegular(3, 0.5f)),
      capsuleCollider(0.25f, 0.5f),
      chainCollider(chain)
{
    if (mass < 0.0f)
    {
        throw std::invalid_argument(
            "Mass cannot be negative"
        );
    }
}

void RigidBody::applyForce(const Vector2& appliedForce)
{
    if (!awake && inverseMass > 0.0f &&
        appliedForce.squaredMagnitude() > 0.0f)
    {
        setAwake(true);
    }

    force += appliedForce;
}

void RigidBody::applyTorque(float appliedTorque)
{
    if (!awake && inverseMomentOfInertia > 0.0f && appliedTorque != 0.0f)
    {
        setAwake(true);
    }

    torque += appliedTorque;
}

void RigidBody::integrateVelocities(float deltaTime)
{
    acceleration = force * inverseMass;

    velocity += acceleration * deltaTime;

    if (inverseMass > 0.0f && linearDamping > 0.0f)
    {
        float dampingFactor = std::exp(
            -linearDamping * deltaTime
        );

        velocity = velocity * dampingFactor;
    }

    angularAcceleration = torque * inverseMomentOfInertia;

    angularVelocity += angularAcceleration * deltaTime;

    if (inverseMomentOfInertia > 0.0f && angularDamping > 0.0f)
    {
        float dampingFactor = std::exp(
            -angularDamping * deltaTime
        );

        angularVelocity *= dampingFactor;
    }

    force = Vector2(0.0f, 0.0f);
    torque = 0.0f;
}

void RigidBody::integratePositions(float deltaTime)
{
    position += velocity * deltaTime;
    rotation += angularVelocity * deltaTime;
}

void RigidBody::update(float deltaTime)
{
    integrateVelocities(deltaTime);
    integratePositions(deltaTime);
}

Vector2 RigidBody::getPosition() const { return position; }
Vector2 RigidBody::getVelocity() const { return velocity; }
Vector2 RigidBody::getAcceleration() const { return acceleration; }

float RigidBody::getMass() const { return mass; }
float RigidBody::getDynamicMass() const { return dynamicMass; }
float RigidBody::getInverseMass() const { return inverseMass; }

float RigidBody::getRotation() const { return rotation; }
float RigidBody::getAngularVelocity() const { return angularVelocity; }
float RigidBody::getAngularAcceleration() const { return angularAcceleration; }

float RigidBody::getTorque() const { return torque; }

float RigidBody::getMomentOfInertia() const
{
    return momentOfInertia;
}

float RigidBody::getInverseMomentOfInertia() const
{
    return inverseMomentOfInertia;
}

float RigidBody::getLinearDamping() const
{
    return linearDamping;
}

float RigidBody::getAngularDamping() const
{
    return angularDamping;
}

float RigidBody::getRestitution() const
{
    return material.getRestitution();
}

float RigidBody::getStaticFriction() const
{
    return material.getStaticFriction();
}

float RigidBody::getDynamicFriction() const
{
    return material.getDynamicFriction();
}

Material& RigidBody::getMaterial()
{
    return material;
}

const Material& RigidBody::getMaterial() const
{
    return material;
}

void RigidBody::setPosition(const Vector2& newPosition)
{
    if (!awake && bodyType != BodyType::Static &&
        (newPosition - position).squaredMagnitude() > 0.0f)
    {
        setAwake(true);
    }

    position = newPosition;
}

void RigidBody::setVelocity(const Vector2& newVelocity)
{
    if (!awake && bodyType != BodyType::Static &&
        newVelocity.squaredMagnitude() > 0.0f)
    {
        setAwake(true);
    }

    velocity = newVelocity;
}

void RigidBody::setRotation(float newRotation)
{
    if (!awake && bodyType != BodyType::Static && newRotation != rotation)
    {
        setAwake(true);
    }

    rotation = newRotation;
}

void RigidBody::setAngularVelocity(float newAngularVelocity)
{
    if (!awake && (inverseMomentOfInertia > 0.0f || bodyType == BodyType::Kinematic) &&
        newAngularVelocity != 0.0f)
    {
        setAwake(true);
    }

    angularVelocity = newAngularVelocity;
}

void RigidBody::setLinearDamping(float damping)
{
    if (damping < 0.0f)
    {
        throw std::invalid_argument(
            "Linear damping cannot be negative"
        );
    }

    linearDamping = damping;
}

void RigidBody::setAngularDamping(float damping)
{
    if (damping < 0.0f)
    {
        throw std::invalid_argument(
            "Angular damping cannot be negative"
        );
    }

    angularDamping = damping;
}

bool RigidBody::isAwake() const
{
    return awake;
}

void RigidBody::setAwake(bool isAwakeNow)
{
    if (bodyType == BodyType::Static)
    {
        awake = false;
        sleepTimer = 0.0f;
        return;
    }

    if (bodyType == BodyType::Kinematic)
    {
        awake = isAwakeNow;
        sleepTimer = 0.0f;
        return;
    }

    if (isAwakeNow)
    {
        awake = true;
        sleepTimer = 0.0f;
    }
    else
    {
        awake = false;
        sleepTimer = 0.0f;
        velocity = Vector2(0.0f, 0.0f);
        acceleration = Vector2(0.0f, 0.0f);
        force = Vector2(0.0f, 0.0f);
        angularVelocity = 0.0f;
        angularAcceleration = 0.0f;
        torque = 0.0f;
    }
}

bool RigidBody::canSleep() const
{
    return allowSleep;
}

void RigidBody::setCanSleep(bool allowed)
{
    allowSleep = allowed;
    if (!allowSleep && inverseMass > 0.0f)
    {
        setAwake(true);
    }
}

float RigidBody::getSleepTimer() const
{
    return sleepTimer;
}

void RigidBody::advanceSleepTimer(float deltaTime)
{
    if (deltaTime > 0.0f)
    {
        sleepTimer += deltaTime;
    }
}

void RigidBody::resetSleepTimer()
{
    sleepTimer = 0.0f;
}

bool RigidBody::isBullet() const
{
    return bullet;
}

void RigidBody::setBullet(bool isBulletBody)
{
    bullet = isBulletBody;
}

bool RigidBody::isSensor() const
{
    return sensor;
}

void RigidBody::setSensor(bool isSensorBody)
{
    sensor = isSensorBody;
}

bool RigidBody::isAerodynamicsEnabled() const
{
    return aeroEnabled;
}

void RigidBody::setAerodynamicsEnabled(bool enabled)
{
    aeroEnabled = enabled;
}

float RigidBody::getAeroLiftCoefficient() const
{
    return aeroLiftCoefficient;
}

void RigidBody::setAeroLiftCoefficient(float liftCoeff)
{
    aeroLiftCoefficient = std::max(0.0f, liftCoeff);
}

float RigidBody::getAeroDragCoefficient() const
{
    return aeroDragCoefficient;
}

void RigidBody::setAeroDragCoefficient(float dragCoeff)
{
    aeroDragCoefficient = std::max(0.0f, dragCoeff);
}

float RigidBody::getAeroMagnusCoefficient() const
{
    return aeroMagnusCoefficient;
}

void RigidBody::setAeroMagnusCoefficient(float magnusCoeff)
{
    aeroMagnusCoefficient = std::max(0.0f, magnusCoeff);
}

bool RigidBody::isFracturable() const
{
    return fracturable;
}

void RigidBody::setFracturable(bool enabled)
{
    fracturable = enabled;
}

float RigidBody::getFractureImpulseThreshold() const
{
    return fractureImpulseThreshold;
}

void RigidBody::setFractureImpulseThreshold(float impulseThreshold)
{
    fractureImpulseThreshold = std::max(0.5f, impulseThreshold);
}

int RigidBody::getFractureShardCount() const
{
    return fractureShardCount;
}

void RigidBody::setFractureShardCount(int count)
{
    fractureShardCount = std::clamp(count, 2, 16);
}

int RigidBody::getFractureGeneration() const
{
    return fractureGeneration;
}

bool RigidBody::isSticky() const
{
    return sticky;
}

void RigidBody::setSticky(bool enabled)
{
    sticky = enabled;
}

float RigidBody::getStickyThreshold() const
{
    return stickyThreshold;
}

void RigidBody::setStickyThreshold(float impulseThreshold)
{
    stickyThreshold = std::max(0.0f, impulseThreshold);
}

float RigidBody::getStickyBreakForce() const
{
    return stickyBreakForce;
}

void RigidBody::setStickyBreakForce(float breakForce)
{
    stickyBreakForce = std::max(0.0f, breakForce);
}

float RigidBody::getStickyBreakTorque() const
{
    return stickyBreakTorque;
}

void RigidBody::setStickyBreakTorque(float breakTorque)
{
    stickyBreakTorque = std::max(0.0f, breakTorque);
}

float RigidBody::getElectricCharge() const
{
    return electricCharge;
}

void RigidBody::setElectricCharge(float charge)
{
    electricCharge = std::clamp(charge, -50.0f, 50.0f);
}

float RigidBody::getTemperature() const { return temperature; }
void RigidBody::setTemperature(float tempCelsius) { temperature = std::clamp(tempCelsius, 0.0f, 3000.0f); }
void RigidBody::addHeat(float deltaCelsius) { temperature = std::clamp(temperature + deltaCelsius, 0.0f, 3000.0f); }
float RigidBody::getIgnitionTemp() const { return ignitionTemp; }
void RigidBody::setIgnitionTemp(float tempCelsius) { ignitionTemp = std::clamp(tempCelsius, 40.0f, 2500.0f); }
float RigidBody::getCoolingRate() const { return coolingRate; }
void RigidBody::setCoolingRate(float rate) { coolingRate = std::max(0.0f, rate); }
bool RigidBody::isFlammable() const { return flammable; }
void RigidBody::setFlammable(bool enabled) { flammable = enabled; }
bool RigidBody::isBurning() const { return burning; }
void RigidBody::setBurning(bool enabled) { burning = enabled; }
float RigidBody::getBurnTimer() const { return burnTimer; }
void RigidBody::setBurnTimer(float seconds) { burnTimer = std::max(0.0f, seconds); }
bool RigidBody::isExplosive() const { return explosive; }
void RigidBody::setExplosive(bool enabled) { explosive = enabled; }
float RigidBody::getExplosiveRadius() const { return explosiveRadius; }
void RigidBody::setExplosiveRadius(float radius) { explosiveRadius = std::clamp(radius, 0.5f, 20.0f); }
float RigidBody::getExplosiveStrength() const { return explosiveStrength; }
void RigidBody::setExplosiveStrength(float strength) { explosiveStrength = std::clamp(strength, 1.0f, 200.0f); }
float RigidBody::getExplosiveFuse() const { return explosiveFuse; }
void RigidBody::setExplosiveFuse(float seconds) { explosiveFuse = std::clamp(seconds, 0.0f, 10.0f); }

bool RigidBody::isSoundEnabled() const { return soundEnabled; }
void RigidBody::setSoundEnabled(bool enabled) { soundEnabled = enabled; }
int RigidBody::getSoundMaterial() const { return soundMaterial; }
void RigidBody::setSoundMaterial(int matIndex) { soundMaterial = std::clamp(matIndex, 0, 4); }
const std::string& RigidBody::getCustomImpactSoundPath() const { return customImpactSoundPath; }
void RigidBody::setCustomImpactSoundPath(const std::string& path) { customImpactSoundPath = path; }

void RigidBody::setFractureGeneration(int generation)
{
    fractureGeneration = std::max(0, generation);
}

int RigidBody::getMaxFractureDepth() const
{
    return maxFractureDepth;
}

void RigidBody::setMaxFractureDepth(int depth)
{
    maxFractureDepth = std::clamp(depth, 1, 4);
}

const CollisionFilter& RigidBody::getCollisionFilter() const
{
    return filter;
}

void RigidBody::setCollisionFilter(const CollisionFilter& newFilter)
{
    filter = newFilter;
}

void RigidBody::setCategoryBits(std::uint16_t bits)
{
    filter.categoryBits = bits;
}

void RigidBody::setMaskBits(std::uint16_t bits)
{
    filter.maskBits = bits;
}

void RigidBody::setGroupIndex(std::int16_t group)
{
    filter.groupIndex = group;
}

float RigidBody::getBoundingRadius() const
{
    switch (colliderType)
    {
    case ColliderType::Circle:
        return collider.getRadius();
    case ColliderType::AABB:
        return aabbCollider.getHalfExtents().magnitude();
    case ColliderType::OBB:
        return obbCollider.getHalfExtents().magnitude();
    case ColliderType::Polygon:
        return polygonCollider.getBoundingRadius();
    case ColliderType::Capsule:
        return capsuleCollider.getBoundingRadius();
    case ColliderType::Compound:
        return compoundCollider.getBoundingRadius();
    case ColliderType::Chain:
        return chainCollider.getBoundingRadius();
    default:
        return 0.0f;
    }
}

float RigidBody::getMinimumExtent() const
{
    switch (colliderType)
    {
    case ColliderType::Circle:
        return collider.getRadius();
    case ColliderType::AABB:
        return std::min(aabbCollider.getHalfWidth(), aabbCollider.getHalfHeight());
    case ColliderType::OBB:
        return std::min(obbCollider.getHalfWidth(), obbCollider.getHalfHeight());
    case ColliderType::Polygon:
    {
        const auto& verts = polygonCollider.getVertices();
        const auto& norms = polygonCollider.getNormals();
        float minExtent = std::numeric_limits<float>::max();
        for (std::size_t i = 0; i < verts.size(); ++i)
        {
            minExtent = std::min(minExtent, std::fabs(verts[i].dot(norms[i])));
        }
        return minExtent < std::numeric_limits<float>::max()
            ? minExtent
            : polygonCollider.getBoundingRadius();
    }
    case ColliderType::Capsule:
        return capsuleCollider.getRadius();
    case ColliderType::Compound:
        return compoundCollider.getMinimumExtent();
    case ColliderType::Chain:
        return std::max(0.01f, chainCollider.getEdgeRadius());
    default:
        return 0.0f;
    }
}

void RigidBody::setRestitution(float restitution)
{
    material.setRestitution(restitution);
}

ColliderType RigidBody::getColliderType() const
{
    return colliderType;
}

CircleCollider& RigidBody::getCollider()
{
    return collider;
}

const CircleCollider& RigidBody::getCollider() const
{
    return collider;
}

AABBCollider& RigidBody::getAABBCollider()
{
    return aabbCollider;
}

const AABBCollider& RigidBody::getAABBCollider() const
{
    return aabbCollider;
}

OBBCollider& RigidBody::getOBBCollider()
{
    return obbCollider;
}

const OBBCollider& RigidBody::getOBBCollider() const
{
    return obbCollider;
}

PolygonCollider& RigidBody::getPolygonCollider()
{
    return polygonCollider;
}

const PolygonCollider& RigidBody::getPolygonCollider() const
{
    return polygonCollider;
}

CapsuleCollider& RigidBody::getCapsuleCollider()
{
    return capsuleCollider;
}

const CapsuleCollider& RigidBody::getCapsuleCollider() const
{
    return capsuleCollider;
}

CompoundCollider& RigidBody::getCompoundCollider()
{
    return compoundCollider;
}

const CompoundCollider& RigidBody::getCompoundCollider() const
{
    return compoundCollider;
}

ChainCollider& RigidBody::getChainCollider()
{
    return chainCollider;
}

const ChainCollider& RigidBody::getChainCollider() const
{
    return chainCollider;
}

void RigidBody::applyForceAtPoint(
    const Vector2& appliedForce,
    const Vector2& worldPoint
)
{
    applyForce(appliedForce);

    Vector2 radiusVector = worldPoint - position;

    float appliedTorque = radiusVector.cross(appliedForce);

    applyTorque(appliedTorque);
}

void RigidBody::applyLocalForce(const Vector2& localForce)
{
    applyForce(getWorldVector(localForce));
}

void RigidBody::applyLocalForceAtLocalPoint(
    const Vector2& localForce,
    const Vector2& localPoint
)
{
    applyForceAtPoint(getWorldVector(localForce), getWorldPoint(localPoint));
}

void RigidBody::applyImpulse(const Vector2& impulse)
{
    if (inverseMass <= 0.0f)
    {
        return;
    }
    if (!awake && impulse.squaredMagnitude() > 0.0f)
    {
        setAwake(true);
    }
    velocity += impulse * inverseMass;
}

void RigidBody::applyAngularImpulse(float angularImpulse)
{
    if (inverseMomentOfInertia <= 0.0f)
    {
        return;
    }
    if (!awake && angularImpulse != 0.0f)
    {
        setAwake(true);
    }
    angularVelocity += angularImpulse * inverseMomentOfInertia;
}

void RigidBody::applyImpulseAtPoint(
    const Vector2& impulse,
    const Vector2& worldPoint
)
{
    if (inverseMass <= 0.0f)
    {
        return;
    }
    if (!awake && impulse.squaredMagnitude() > 0.0f)
    {
        setAwake(true);
    }
    velocity += impulse * inverseMass;
    const Vector2 r = worldPoint - position;
    angularVelocity += r.cross(impulse) * inverseMomentOfInertia;
}

Vector2 RigidBody::getWorldVector(const Vector2& localVector) const
{
    const float c = std::cos(rotation);
    const float s = std::sin(rotation);
    return Vector2(
        localVector.x * c - localVector.y * s,
        localVector.x * s + localVector.y * c
    );
}

Vector2 RigidBody::getWorldPoint(const Vector2& localPoint) const
{
    return position + getWorldVector(localPoint);
}

Vector2 RigidBody::getVelocityAtWorldPoint(const Vector2& worldPoint) const
{
    const Vector2 r = worldPoint - position;
    return velocity + Vector2(-r.y * angularVelocity, r.x * angularVelocity);
}

BodyType RigidBody::getBodyType() const
{
    return bodyType;
}

bool RigidBody::isStatic() const
{
    return bodyType == BodyType::Static;
}

bool RigidBody::isKinematic() const
{
    return bodyType == BodyType::Kinematic;
}

bool RigidBody::isDynamic() const
{
    return bodyType == BodyType::Dynamic;
}

float RigidBody::computeShapeInertia(float targetMass) const
{
    if (targetMass <= 0.0f)
    {
        return 0.0f;
    }

    switch (colliderType)
    {
    case ColliderType::Circle:
        return 0.5f * targetMass * collider.getRadius() * collider.getRadius();
    case ColliderType::OBB:
        return (1.0f / 3.0f) * targetMass *
            (obbCollider.getHalfWidth() * obbCollider.getHalfWidth() +
             obbCollider.getHalfHeight() * obbCollider.getHalfHeight());
    case ColliderType::Polygon:
        return targetMass * polygonCollider.getUnitMomentOfInertia();
    case ColliderType::Capsule:
        return targetMass * capsuleCollider.getUnitMomentOfInertia();
    case ColliderType::Compound:
        return targetMass * compoundCollider.getUnitMomentOfInertia();
    case ColliderType::Chain:
        return targetMass * chainCollider.getUnitMomentOfInertia();
    case ColliderType::AABB:
    default:
        return 0.0f;
    }
}

void RigidBody::syncMassAndInertiaForType()
{
    if (bodyType == BodyType::Static)
    {
        mass = 0.0f;
        inverseMass = 0.0f;
        momentOfInertia = 0.0f;
        inverseMomentOfInertia = 0.0f;
        velocity = Vector2(0.0f, 0.0f);
        acceleration = Vector2(0.0f, 0.0f);
        force = Vector2(0.0f, 0.0f);
        angularVelocity = 0.0f;
        angularAcceleration = 0.0f;
        torque = 0.0f;
        awake = false;
        sleepTimer = 0.0f;
    }
    else if (bodyType == BodyType::Kinematic)
    {
        mass = 0.0f;
        inverseMass = 0.0f;
        momentOfInertia = 0.0f;
        inverseMomentOfInertia = 0.0f;
        acceleration = Vector2(0.0f, 0.0f);
        force = Vector2(0.0f, 0.0f);
        angularAcceleration = 0.0f;
        torque = 0.0f;
        allowSleep = false;
        awake = true;
        sleepTimer = 0.0f;
    }
    else
    {
        const float targetMass = (dynamicMass > 0.0f) ? dynamicMass : 1.0f;
        const float targetInertia = computeShapeInertia(targetMass);

        mass = targetMass;
        inverseMass = 1.0f / targetMass;
        momentOfInertia = targetInertia;
        inverseMomentOfInertia = targetInertia > 0.0f ? (1.0f / targetInertia) : 0.0f;
        dynamicMass = mass;
        dynamicMomentOfInertia = momentOfInertia;
        allowSleep = true;
        setAwake(true);
    }
}

void RigidBody::setMass(float newMass)
{
    if (newMass < 0.0f)
    {
        throw std::invalid_argument("Mass cannot be negative");
    }

    if (newMass == 0.0f)
    {
        dynamicMass = 0.0f;
        dynamicMomentOfInertia = 0.0f;
        if (bodyType == BodyType::Dynamic)
        {
            setBodyType(BodyType::Static);
        }
        return;
    }

    dynamicMass = newMass;
    dynamicMomentOfInertia = computeShapeInertia(newMass);
    if (bodyType == BodyType::Dynamic)
    {
        syncMassAndInertiaForType();
    }
}

void RigidBody::finalizeColliderChange()
{
    dynamicMomentOfInertia = computeShapeInertia(dynamicMass);
    if (bodyType == BodyType::Dynamic)
    {
        syncMassAndInertiaForType();
    }
    else if (bodyType == BodyType::Kinematic)
    {
        awake = true;
    }
}

void RigidBody::setCircleCollider(const CircleCollider& newCircle)
{
    colliderType = ColliderType::Circle;
    collider = newCircle;
    finalizeColliderChange();
}

void RigidBody::setOBBCollider(const OBBCollider& newOBB)
{
    colliderType = ColliderType::OBB;
    obbCollider = newOBB;
    finalizeColliderChange();
}

void RigidBody::setPolygonCollider(const PolygonCollider& newPolygon)
{
    colliderType = ColliderType::Polygon;
    polygonCollider = newPolygon;
    finalizeColliderChange();
}

void RigidBody::setCapsuleCollider(const CapsuleCollider& newCapsule)
{
    colliderType = ColliderType::Capsule;
    capsuleCollider = newCapsule;
    finalizeColliderChange();
}

void RigidBody::setCompoundCollider(const CompoundCollider& newCompound)
{
    colliderType = ColliderType::Compound;
    compoundCollider = newCompound;
    finalizeColliderChange();
}

void RigidBody::setChainCollider(const ChainCollider& newChain)
{
    colliderType = ColliderType::Chain;
    chainCollider = newChain;
    finalizeColliderChange();
}

void RigidBody::setBodyType(BodyType type)
{
    if (type == bodyType)
    {
        return;
    }

    if (mass > 0.0f)
    {
        dynamicMass = mass;
        dynamicMomentOfInertia = momentOfInertia;
    }

    bodyType = type;
    syncMassAndInertiaForType();
}
