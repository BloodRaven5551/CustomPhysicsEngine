#pragma once

#include "Math/Vector2.h"
#include "Physics/RigidBody.h"

class PulleyJoint
{
private:
    RigidBody* bodyA;
    RigidBody* bodyB;

    Vector2 groundAnchorA;
    Vector2 groundAnchorB;

    Vector2 localAnchorA;
    Vector2 localAnchorB;

    float lengthA;
    float lengthB;
    float ratio;
    float constantLength;
    bool collideConnected;

    float accumulatedImpulse;
    float effectiveMass;
    Vector2 cachedDirA;
    Vector2 cachedDirB;
    Vector2 cachedArmA;
    Vector2 cachedArmB;

public:
    PulleyJoint(
        RigidBody* bodyA,
        RigidBody* bodyB,
        const Vector2& groundAnchorA,
        const Vector2& groundAnchorB,
        const Vector2& worldAnchorA,
        const Vector2& worldAnchorB,
        float ratio = 1.0f,
        bool collideConnected = true
    );

    void prepare(float deltaTime);
    void warmStart(float dtScale);
    void solveVelocity();
    void solvePosition();

    RigidBody* getBodyA() const;
    RigidBody* getBodyB() const;

    Vector2 getGroundAnchorA() const;
    Vector2 getGroundAnchorB() const;
    Vector2 getWorldAnchorA() const;
    Vector2 getWorldAnchorB() const;

    float getLengthA() const;
    float getLengthB() const;
    float getCurrentLengthA() const;
    float getCurrentLengthB() const;
    float getRatio() const;
    float getConstantLength() const;

    bool shouldCollideConnected() const;
    float getAccumulatedImpulse() const;
};
