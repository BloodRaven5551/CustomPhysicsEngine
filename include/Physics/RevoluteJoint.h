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

    bool collideConnected;

    bool motorEnabled;
    float motorSpeed;
    float maxMotorTorque;

    Vector2 accumulatedImpulse;
    float motorImpulse;

    float kXX;
    float kXY;
    float kYY;
    float motorMass;
    float cachedDeltaTime;
    Vector2 cachedArmA;
    Vector2 cachedArmB;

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

    bool shouldCollideConnected() const;

    void enableMotor(bool enabled);
    bool isMotorEnabled() const;

    void setMotorSpeed(float radPerSecond);
    float getMotorSpeed() const;

    void setMaxMotorTorque(float torque);
    float getMaxMotorTorque() const;

    Vector2 getAccumulatedImpulse() const;
    float getMotorImpulse() const;
};
