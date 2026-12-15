
#pragma once

#include "Collision/CollisionDetector.h"

struct Contact
{
    RigidBody* bodyA = nullptr;
    RigidBody* bodyB = nullptr;

    const PlaneCollider* plane = nullptr;

    int manifoldIndex = 0;

    CollisionInfo collision{};

    float accumulatedNormalImpulse = 0.0f;
    float accumulatedTangentImpulse = 0.0f;

    float restitutionTargetVelocity = 0.0f;

    // Optional per-contact surface modifiers populated in PreSolve hooks.
    // Negative frictionOverride/restitutionOverride preserves material mixing.
    float tangentSpeed = 0.0f;
    float frictionOverride = -1.0f;
    float restitutionOverride = -1.0f;
};
