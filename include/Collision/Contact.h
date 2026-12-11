
#pragma once

#include "Collision/CollisionDetector.h"

struct Contact
{
    RigidBody* bodyA = nullptr;
    RigidBody* bodyB = nullptr;

    const PlaneCollider* plane = nullptr;

    CollisionInfo collision{};

    float accumulatedNormalImpulse = 0.0f;
    float accumulatedTangentImpulse = 0.0f;

    float restitutionTargetVelocity = 0.0f;
    float supportImpulse = 0.0f;
};
