
#include "Physics/RigidBody.h"

#include <cmath>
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
      material(restitution),
      colliderType(ColliderType::Circle),
      collider(radius),
      aabbCollider(0.5f, 0.5f),
      obbCollider(0.5f, 0.5f)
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
      material(restitution),
      colliderType(ColliderType::AABB),
      collider(0.5f),
      aabbCollider(aabb),
      obbCollider(0.5f, 0.5f)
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
      material(restitution),
      colliderType(ColliderType::OBB),
      collider(0.5f),
      aabbCollider(0.5f, 0.5f),
      obbCollider(obb)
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
    force += appliedForce;
}

void RigidBody::applyTorque(float appliedTorque)
{
    torque += appliedTorque;
}

void RigidBody::update(float deltaTime)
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

    position += velocity * deltaTime;

    angularAcceleration = torque * inverseMomentOfInertia;

    angularVelocity += angularAcceleration * deltaTime;

    if (inverseMomentOfInertia > 0.0f && angularDamping > 0.0f)
    {
        float dampingFactor = std::exp(
            -angularDamping * deltaTime
        );

        angularVelocity *= dampingFactor;
    }

    rotation += angularVelocity * deltaTime;

    force = Vector2(0.0f, 0.0f);
    torque = 0.0f;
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
    position = newPosition;
}

void RigidBody::setVelocity(const Vector2& newVelocity)
{
    velocity = newVelocity;
}

void RigidBody::setRotation(float newRotation)
{
    rotation = newRotation;
}

void RigidBody::setAngularVelocity(float newAngularVelocity)
{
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
