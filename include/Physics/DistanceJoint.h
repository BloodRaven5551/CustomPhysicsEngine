#pragma once

#include "Math/Vector2.h"
#include "Physics/RigidBody.h"

class DistanceJoint
{
private:
    RigidBody* bodyA;
    RigidBody* bodyB;

    Vector2 localAnchorA;
    Vector2 localAnchorB;

    float restLength;
    float frequencyHz;
    float dampingRatio;
    bool collideConnected;

    float maxForce = 0.0f;
    float externalImpactImpulse = 0.0f;
    bool broken = false;
    bool collidable = true;

    float accumulatedImpulse;
    float gamma;
    float bias;
    float effectiveMass;
    Vector2 cachedNormal;
    Vector2 cachedArmA;
    Vector2 cachedArmB;

public:
    DistanceJoint(
        RigidBody* bodyA,
        RigidBody* bodyB,
        const Vector2& worldAnchorA,
        const Vector2& worldAnchorB,
        float frequencyHz = 0.0f,
        float dampingRatio = 0.0f,
        bool collideConnected = true
    );

    void prepare(float deltaTime);
    void warmStart(float dtScale);
    void solveVelocity();
    void solvePosition();

    RigidBody* getBodyA() const;
    RigidBody* getBodyB() const;

    Vector2 getWorldAnchorA() const;
    Vector2 getWorldAnchorB() const;

    void setRestLength(float length);
    float getRestLength() const;

    void setFrequencyHz(float hz);
    float getFrequencyHz() const;

    void setDampingRatio(float ratio);
    float getDampingRatio() const;

    bool shouldCollideConnected() const;
    float getAccumulatedImpulse() const;

    void setMaxForce(float force);
    float getMaxForce() const;
    void setCollidable(bool enabled);
    bool isCollidable() const;
    void addExternalImpactImpulse(float impulse);
    bool isBroken() const;
    void breakJoint();
    void resetBroken();
    bool evaluateBreakage(float deltaTime);
};
