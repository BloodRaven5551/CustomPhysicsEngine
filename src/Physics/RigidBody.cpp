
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
    if (!awake && inverseMass > 0.0f &&
        (newPosition - position).squaredMagnitude() > 0.0f)
    {
        setAwake(true);
    }

    position = newPosition;
}

void RigidBody::setVelocity(const Vector2& newVelocity)
{
    if (!awake && inverseMass > 0.0f &&
        newVelocity.squaredMagnitude() > 0.0f)
    {
        setAwake(true);
    }

    velocity = newVelocity;
}

void RigidBody::setRotation(float newRotation)
{
    if (!awake && inverseMass > 0.0f && newRotation != rotation)
    {
        setAwake(true);
    }

    rotation = newRotation;
}

void RigidBody::setAngularVelocity(float newAngularVelocity)
{
    if (!awake && inverseMomentOfInertia > 0.0f &&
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
    if (inverseMass <= 0.0f)
    {
        awake = false;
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
