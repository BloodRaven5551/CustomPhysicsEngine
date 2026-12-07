
#pragma once

#include "Math/Vector2.h"
#include "Collision/CircleCollider.h"

class RigidBody
{
private:
    Vector2 position;
    Vector2 velocity;
    Vector2 acceleration;

    Vector2 force;

    float mass;
    float inverseMass;

    CircleCollider collider;

public:
    RigidBody(float mass, Vector2 position, float radius = 0.4f);

    void applyForce(const Vector2& force);

    void update(float deltaTime);

    Vector2 getPosition() const;
    Vector2 getVelocity() const;
    Vector2 getAcceleration() const;

    float getMass() const;

    void setPosition(const Vector2& newPosition);
    void setVelocity(const Vector2& newVelocity);

    CircleCollider& getCollider();
    const CircleCollider& getCollider() const;

    float getInverseMass() const;
};
