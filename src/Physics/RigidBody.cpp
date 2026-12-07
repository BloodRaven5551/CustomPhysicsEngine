
#include "Physics/RigidBody.h"

RigidBody::RigidBody(float mass, Vector2 position, float radius)
    : position(position),
      velocity(0.0f, 0.0f),
      acceleration(0.0f, 0.0f),
      force(0.0f, 0.0f),
      mass(mass),
      inverseMass(mass > 0.0f ? 1.0f / mass : 0.0f),
      collider(radius)
{
}

void RigidBody::applyForce(const Vector2& appliedForce)
{
    force += appliedForce;
}

void RigidBody::update(float deltaTime)
{
    acceleration = force * inverseMass;

    velocity += acceleration * deltaTime;

    position += velocity * deltaTime;

    force = Vector2(0.0f, 0.0f);
}

Vector2 RigidBody::getPosition() const
{
    return position;
}

Vector2 RigidBody::getVelocity() const
{
    return velocity;
}

Vector2 RigidBody::getAcceleration() const
{
    return acceleration;
}

float RigidBody::getMass() const
{
    return mass;
}

void RigidBody::setPosition(const Vector2& newPosition)
{
    position = newPosition;
}

void RigidBody::setVelocity(const Vector2& newVelocity)
{
    velocity = newVelocity;
}

CircleCollider& RigidBody::getCollider()
{
    return collider;
}

const CircleCollider& RigidBody::getCollider() const
{
    return collider;
}

float RigidBody::getInverseMass() const
{
    return inverseMass;
}