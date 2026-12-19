#pragma once

#include "Math/Vector2.h"
#include "Physics/RigidBody.h"

class WeldJoint
{
private:
    RigidBody* bodyA;
    RigidBody* bodyB;

    Vector2 localAnchorA;
    Vector2 localAnchorB;
    float referenceAngle;

    float frequencyHz;
    float dampingRatio;
    bool collideConnected;

    float maxForce = 0.0f;
    float maxTorque = 0.0f;
    float externalImpactImpulse = 0.0f;
    bool broken = false;
    bool stickyBond = false;

    Vector2 accumulatedLinearImpulse;
    float accumulatedAngularImpulse;

    float kXX;
    float kXY;
    float kYY;
    float kXZ;
    float kYZ;
    float kZZ;
    float angularGamma;
    float angularBias;

    Vector2 cachedArmA;
    Vector2 cachedArmB;

public:
    WeldJoint(
        RigidBody* bodyA,
        RigidBody* bodyB,
        const Vector2& worldAnchor,
        float frequencyHz = 0.0f,
        float dampingRatio = 0.0f,
        bool collideConnected = false
    );

    void prepare(float deltaTime);
    void warmStart(float dtScale);
    void solveVelocity();
    void solvePosition();

    RigidBody* getBodyA() const;
    RigidBody* getBodyB() const;

    Vector2 getWorldAnchorA() const;
    Vector2 getWorldAnchorB() const;
    float getReferenceAngle() const;

    void setFrequencyHz(float hz);
    float getFrequencyHz() const;

    void setDampingRatio(float ratio);
    float getDampingRatio() const;

    bool shouldCollideConnected() const;

    Vector2 getAccumulatedLinearImpulse() const;
    float getAccumulatedAngularImpulse() const;

    void setMaxForce(float force);
    float getMaxForce() const;
    void setMaxTorque(float torque);
    float getMaxTorque() const;
    void addExternalImpactImpulse(float impulse);
    bool isBroken() const;
    void breakJoint();
    void resetBroken();
    bool isStickyBond() const;
    void setStickyBond(bool sticky);
    bool evaluateBreakage(float deltaTime);
};
