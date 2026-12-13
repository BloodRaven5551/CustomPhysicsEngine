#pragma once

#include "Math/Vector2.h"
#include "Physics/RigidBody.h"

class PrismaticJoint
{
private:
    RigidBody* bodyA;
    RigidBody* bodyB;

    Vector2 localAnchorA;
    Vector2 localAnchorB;
    Vector2 localAxisA;
    float referenceAngle;

    bool collideConnected;

    bool limitEnabled;
    float lowerTranslation;
    float upperTranslation;

    bool motorEnabled;
    float motorSpeed;
    float maxMotorForce;

    float accumulatedPerpImpulse;
    float accumulatedAngleImpulse;
    float motorImpulse;
    float lowerImpulse;
    float upperImpulse;

    Vector2 cachedAxis;
    Vector2 cachedPerp;
    float cachedS1;
    float cachedS2;
    float cachedA1;
    float cachedA2;
    float k11;
    float k12;
    float k22;
    float axialMass;
    float cachedDeltaTime;

    enum class LimitState
    {
        Inactive,
        AtLower,
        AtUpper,
        Equal
    };
    LimitState limitState;

public:
    PrismaticJoint(
        RigidBody* bodyA,
        RigidBody* bodyB,
        const Vector2& worldAnchor,
        const Vector2& worldAxis,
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
    Vector2 getWorldAxis() const;
    float getJointTranslation() const;
    float getJointSpeed() const;

    bool shouldCollideConnected() const;

    void enableLimit(bool enabled);
    bool isLimitEnabled() const;

    void setLimits(float lowerMeters, float upperMeters);
    float getLowerLimit() const;
    float getUpperLimit() const;

    void enableMotor(bool enabled);
    bool isMotorEnabled() const;

    void setMotorSpeed(float metersPerSecond);
    float getMotorSpeed() const;

    void setMaxMotorForce(float force);
    float getMaxMotorForce() const;

    float getMotorImpulse() const;
};
