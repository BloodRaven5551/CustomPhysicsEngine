#pragma once

#include "Math/Vector2.h"
#include "Physics/RigidBody.h"

class RevoluteJoint
{
private:
    RigidBody* bodyA;
    RigidBody* bodyB;

    Vector2 localAnchorA;
    Vector2 localAnchorB;

    float referenceAngle;
    bool collideConnected;

    float maxForce = 0.0f;
    float maxTorque = 0.0f;
    float externalImpactImpulse = 0.0f;
    bool broken = false;

    bool motorEnabled;
    float motorSpeed;
    float maxMotorTorque;

    bool limitEnabled;
    float lowerAngle;
    float upperAngle;

    Vector2 accumulatedImpulse;
    float motorImpulse;
    float lowerImpulse;
    float upperImpulse;

    float kXX;
    float kXY;
    float kYY;
    float motorMass;
    float cachedDeltaTime;
    Vector2 cachedArmA;
    Vector2 cachedArmB;

    enum class LimitState
    {
        Inactive,
        AtLower,
        AtUpper,
        Equal
    };
    LimitState limitState;

public:
    RevoluteJoint(
        RigidBody* bodyA,
        RigidBody* bodyB,
        const Vector2& worldAnchor,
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
    float getJointAngle() const;
    float getReferenceAngle() const;

    bool shouldCollideConnected() const;

    void enableMotor(bool enabled);
    bool isMotorEnabled() const;

    void setMotorSpeed(float radPerSecond);
    float getMotorSpeed() const;

    void setMaxMotorTorque(float torque);
    float getMaxMotorTorque() const;

    void enableLimit(bool enabled);
    bool isLimitEnabled() const;

    void setLimits(float lowerRadians, float upperRadians);
    float getLowerLimit() const;
    float getUpperLimit() const;

    Vector2 getAccumulatedImpulse() const;
    float getMotorImpulse() const;

    void setMaxForce(float force);
    float getMaxForce() const;
    void setMaxTorque(float torque);
    float getMaxTorque() const;
    void addExternalImpactImpulse(float impulse);
    bool isBroken() const;
    void breakJoint();
    void resetBroken();
    bool evaluateBreakage(float deltaTime);
};
