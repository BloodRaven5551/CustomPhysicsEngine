#pragma once

#include "Math/Vector2.h"
#include "Physics/RigidBody.h"

class WheelJoint
{
private:
    RigidBody* bodyA;
    RigidBody* bodyB;

    Vector2 localAnchorA;
    Vector2 localAnchorB;
    Vector2 localAxisA;

    float frequencyHz;
    float dampingRatio;
    bool collideConnected;

    bool limitEnabled;
    float lowerTranslation;
    float upperTranslation;

    bool motorEnabled;
    float motorSpeed;
    float maxMotorTorque;

    float perpImpulse;
    float springImpulse;
    float motorImpulse;
    float lowerImpulse;
    float upperImpulse;

    Vector2 cachedAxis;
    Vector2 cachedPerp;
    float cachedS1;
    float cachedS2;
    float cachedA1;
    float cachedA2;

    float perpMass;
    float axialMass;
    float springMass;
    float motorMass;
    float gamma;
    float bias;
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
    WheelJoint(
        RigidBody* bodyA,
        RigidBody* bodyB,
        const Vector2& worldAnchor,
        const Vector2& worldAxis,
        float frequencyHz = 4.0f,
        float dampingRatio = 0.7f,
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

    void setFrequencyHz(float hz);
    float getFrequencyHz() const;

    void setDampingRatio(float ratio);
    float getDampingRatio() const;

    bool shouldCollideConnected() const;

    void enableLimit(bool enabled);
    bool isLimitEnabled() const;
    void setLimits(float lowerMeters, float upperMeters);
    float getLowerLimit() const;
    float getUpperLimit() const;

    void enableMotor(bool enabled);
    bool isMotorEnabled() const;
    void setMotorSpeed(float radPerSecond);
    float getMotorSpeed() const;
    void setMaxMotorTorque(float torque);
    float getMaxMotorTorque() const;

    float getSpringImpulse() const;
    float getMotorImpulse() const;
};
