#include "Physics/RevoluteJoint.h"

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace
{
    Vector2 rotateVector(const Vector2& v, float angle)
    {
        const float c = std::cos(angle);
        const float s = std::sin(angle);
        return Vector2(v.x * c - v.y * s, v.x * s + v.y * c);
    }

    Vector2 getAnchorVelocity(const RigidBody& body, const Vector2& arm)
    {
        return body.getVelocity() +
            Vector2(-arm.y, arm.x) * body.getAngularVelocity();
    }

    void computeEffectiveMatrix(
        const RigidBody& bodyA,
        const RigidBody& bodyB,
        const Vector2& armA,
        const Vector2& armB,
        float& outXX,
        float& outXY,
        float& outYY
    )
    {
        const float invMassSum = bodyA.getInverseMass() + bodyB.getInverseMass();
        const float invIA = bodyA.getInverseMomentOfInertia();
        const float invIB = bodyB.getInverseMomentOfInertia();

        outXX = invMassSum + armA.y * armA.y * invIA + armB.y * armB.y * invIB;
        outXY = -armA.x * armA.y * invIA - armB.x * armB.y * invIB;
        outYY = invMassSum + armA.x * armA.x * invIA + armB.x * armB.x * invIB;
    }

    Vector2 solve2x2(float kXX, float kXY, float kYY, const Vector2& rhs)
    {
        const float det = kXX * kYY - kXY * kXY;
        if (std::fabs(det) <= 1e-10f)
        {
            return Vector2(0.0f, 0.0f);
        }

        const float invDet = 1.0f / det;
        return Vector2(
            invDet * (kYY * rhs.x - kXY * rhs.y),
            invDet * (kXX * rhs.y - kXY * rhs.x)
        );
    }

    void applyImpulsePair(
        RigidBody& bodyA,
        RigidBody& bodyB,
        const Vector2& armA,
        const Vector2& armB,
        const Vector2& impulse
    )
    {
        if (bodyA.getInverseMass() > 0.0f)
        {
            bodyA.setVelocity(
                bodyA.getVelocity() - impulse * bodyA.getInverseMass()
            );
            bodyA.setAngularVelocity(
                bodyA.getAngularVelocity() -
                armA.cross(impulse) * bodyA.getInverseMomentOfInertia()
            );
        }

        if (bodyB.getInverseMass() > 0.0f)
        {
            bodyB.setVelocity(
                bodyB.getVelocity() + impulse * bodyB.getInverseMass()
            );
            bodyB.setAngularVelocity(
                bodyB.getAngularVelocity() +
                armB.cross(impulse) * bodyB.getInverseMomentOfInertia()
            );
        }
    }
}

RevoluteJoint::RevoluteJoint(
    RigidBody* bodyA,
    RigidBody* bodyB,
    const Vector2& worldAnchor,
    bool collideConnected
)
    : bodyA(bodyA),
      bodyB(bodyB),
      localAnchorA(0.0f, 0.0f),
      localAnchorB(0.0f, 0.0f),
      collideConnected(collideConnected),
      motorEnabled(false),
      motorSpeed(0.0f),
      maxMotorTorque(0.0f),
      accumulatedImpulse(0.0f, 0.0f),
      motorImpulse(0.0f),
      kXX(0.0f),
      kXY(0.0f),
      kYY(0.0f),
      motorMass(0.0f),
      cachedDeltaTime(0.0f),
      cachedArmA(0.0f, 0.0f),
      cachedArmB(0.0f, 0.0f)
{
    if (bodyA == nullptr || bodyB == nullptr || bodyA == bodyB)
    {
        throw std::invalid_argument(
            "RevoluteJoint requires two distinct non-null bodies"
        );
    }

    localAnchorA = rotateVector(
        worldAnchor - bodyA->getPosition(),
        -bodyA->getRotation()
    );
    localAnchorB = rotateVector(
        worldAnchor - bodyB->getPosition(),
        -bodyB->getRotation()
    );
}

void RevoluteJoint::prepare(float deltaTime)
{
    cachedDeltaTime = deltaTime;
    cachedArmA = rotateVector(localAnchorA, bodyA->getRotation());
    cachedArmB = rotateVector(localAnchorB, bodyB->getRotation());

    computeEffectiveMatrix(
        *bodyA,
        *bodyB,
        cachedArmA,
        cachedArmB,
        kXX,
        kXY,
        kYY
    );

    const float invInertiaSum =
        bodyA->getInverseMomentOfInertia() + bodyB->getInverseMomentOfInertia();
    motorMass = invInertiaSum > 0.0f ? 1.0f / invInertiaSum : 0.0f;

    if (!motorEnabled || motorMass <= 0.0f)
    {
        motorImpulse = 0.0f;
    }
}

void RevoluteJoint::warmStart(float dtScale)
{
    accumulatedImpulse *= dtScale;
    motorImpulse *= dtScale;

    applyImpulsePair(
        *bodyA,
        *bodyB,
        cachedArmA,
        cachedArmB,
        accumulatedImpulse
    );

    if (motorEnabled && motorMass > 0.0f && motorImpulse != 0.0f)
    {
        if (bodyA->getInverseMomentOfInertia() > 0.0f)
        {
            bodyA->setAngularVelocity(
                bodyA->getAngularVelocity() -
                motorImpulse * bodyA->getInverseMomentOfInertia()
            );
        }
        if (bodyB->getInverseMomentOfInertia() > 0.0f)
        {
            bodyB->setAngularVelocity(
                bodyB->getAngularVelocity() +
                motorImpulse * bodyB->getInverseMomentOfInertia()
            );
        }
    }
}

void RevoluteJoint::solveVelocity()
{
    if (motorEnabled && motorMass > 0.0f)
    {
        const float cDot =
            bodyB->getAngularVelocity() -
            bodyA->getAngularVelocity() -
            motorSpeed;
        const float impulse = -motorMass * cDot;
        const float maxImpulse = maxMotorTorque * cachedDeltaTime;

        const float oldMotorImpulse = motorImpulse;
        motorImpulse = std::clamp(
            oldMotorImpulse + impulse,
            -maxImpulse,
            maxImpulse
        );
        const float appliedMotor = motorImpulse - oldMotorImpulse;

        if (bodyA->getInverseMomentOfInertia() > 0.0f)
        {
            bodyA->setAngularVelocity(
                bodyA->getAngularVelocity() -
                appliedMotor * bodyA->getInverseMomentOfInertia()
            );
        }
        if (bodyB->getInverseMomentOfInertia() > 0.0f)
        {
            bodyB->setAngularVelocity(
                bodyB->getAngularVelocity() +
                appliedMotor * bodyB->getInverseMomentOfInertia()
            );
        }
    }

    const Vector2 vRel =
        getAnchorVelocity(*bodyB, cachedArmB) -
        getAnchorVelocity(*bodyA, cachedArmA);

    const Vector2 impulse = solve2x2(kXX, kXY, kYY, vRel * -1.0f);
    accumulatedImpulse += impulse;

    applyImpulsePair(*bodyA, *bodyB, cachedArmA, cachedArmB, impulse);
}

void RevoluteJoint::solvePosition()
{
    const Vector2 armA = rotateVector(localAnchorA, bodyA->getRotation());
    const Vector2 armB = rotateVector(localAnchorB, bodyB->getRotation());

    Vector2 error =
        (bodyB->getPosition() + armB) -
        (bodyA->getPosition() + armA);

    const float errorMag = error.magnitude();
    if (errorMag <= 0.005f)
    {
        return;
    }

    constexpr float kMaxCorrection = 0.2f;
    if (errorMag > kMaxCorrection)
    {
        error = error * (kMaxCorrection / errorMag);
    }

    float xx = 0.0f;
    float xy = 0.0f;
    float yy = 0.0f;
    computeEffectiveMatrix(*bodyA, *bodyB, armA, armB, xx, xy, yy);

    const Vector2 correction = solve2x2(xx, xy, yy, error * -1.0f);

    if (bodyA->getInverseMass() > 0.0f)
    {
        bodyA->setPosition(
            bodyA->getPosition() - correction * bodyA->getInverseMass()
        );
        bodyA->setRotation(
            bodyA->getRotation() -
            armA.cross(correction) * bodyA->getInverseMomentOfInertia()
        );
    }

    if (bodyB->getInverseMass() > 0.0f)
    {
        bodyB->setPosition(
            bodyB->getPosition() + correction * bodyB->getInverseMass()
        );
        bodyB->setRotation(
            bodyB->getRotation() +
            armB.cross(correction) * bodyB->getInverseMomentOfInertia()
        );
    }
}

RigidBody* RevoluteJoint::getBodyA() const { return bodyA; }
RigidBody* RevoluteJoint::getBodyB() const { return bodyB; }

Vector2 RevoluteJoint::getWorldAnchorA() const
{
    return bodyA->getPosition() + rotateVector(localAnchorA, bodyA->getRotation());
}

Vector2 RevoluteJoint::getWorldAnchorB() const
{
    return bodyB->getPosition() + rotateVector(localAnchorB, bodyB->getRotation());
}

bool RevoluteJoint::shouldCollideConnected() const { return collideConnected; }

void RevoluteJoint::enableMotor(bool enabled) { motorEnabled = enabled; }
bool RevoluteJoint::isMotorEnabled() const { return motorEnabled; }

void RevoluteJoint::setMotorSpeed(float radPerSecond) { motorSpeed = radPerSecond; }
float RevoluteJoint::getMotorSpeed() const { return motorSpeed; }

void RevoluteJoint::setMaxMotorTorque(float torque)
{
    if (torque < 0.0f)
    {
        throw std::invalid_argument("Max motor torque cannot be negative");
    }
    maxMotorTorque = torque;
}

float RevoluteJoint::getMaxMotorTorque() const { return maxMotorTorque; }

Vector2 RevoluteJoint::getAccumulatedImpulse() const { return accumulatedImpulse; }
float RevoluteJoint::getMotorImpulse() const { return motorImpulse; }
