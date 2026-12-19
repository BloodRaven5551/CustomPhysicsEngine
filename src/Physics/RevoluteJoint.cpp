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

    void applyAngularImpulse(
        RigidBody& bodyA,
        RigidBody& bodyB,
        float impulse
    )
    {
        if (bodyA.getInverseMomentOfInertia() > 0.0f)
        {
            bodyA.setAngularVelocity(
                bodyA.getAngularVelocity() -
                impulse * bodyA.getInverseMomentOfInertia()
            );
        }

        if (bodyB.getInverseMomentOfInertia() > 0.0f)
        {
            bodyB.setAngularVelocity(
                bodyB.getAngularVelocity() +
                impulse * bodyB.getInverseMomentOfInertia()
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
      referenceAngle(0.0f),
      collideConnected(collideConnected),
      motorEnabled(false),
      motorSpeed(0.0f),
      maxMotorTorque(0.0f),
      limitEnabled(false),
      lowerAngle(0.0f),
      upperAngle(0.0f),
      accumulatedImpulse(0.0f, 0.0f),
      motorImpulse(0.0f),
      lowerImpulse(0.0f),
      upperImpulse(0.0f),
      kXX(0.0f),
      kXY(0.0f),
      kYY(0.0f),
      motorMass(0.0f),
      cachedDeltaTime(0.0f),
      cachedArmA(0.0f, 0.0f),
      cachedArmB(0.0f, 0.0f),
      limitState(LimitState::Inactive)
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
    referenceAngle = bodyB->getRotation() - bodyA->getRotation();
}

void RevoluteJoint::prepare(float deltaTime)
{
    externalImpactImpulse = 0.0f;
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

    if (limitEnabled && motorMass > 0.0f)
    {
        const float angle = getJointAngle();
        constexpr float kAngularSlop = 0.005f;

        if (std::fabs(upperAngle - lowerAngle) < 2.0f * kAngularSlop)
        {
            limitState = LimitState::Equal;
        }
        else if (angle <= lowerAngle)
        {
            if (limitState != LimitState::AtLower)
            {
                lowerImpulse = 0.0f;
            }
            limitState = LimitState::AtLower;
            upperImpulse = 0.0f;
        }
        else if (angle >= upperAngle)
        {
            if (limitState != LimitState::AtUpper)
            {
                upperImpulse = 0.0f;
            }
            limitState = LimitState::AtUpper;
            lowerImpulse = 0.0f;
        }
        else
        {
            limitState = LimitState::Inactive;
            lowerImpulse = 0.0f;
            upperImpulse = 0.0f;
        }
    }
    else
    {
        limitState = LimitState::Inactive;
        lowerImpulse = 0.0f;
        upperImpulse = 0.0f;
    }
}

void RevoluteJoint::warmStart(float dtScale)
{
    if (broken)
    {
        accumulatedImpulse = Vector2(0.0f, 0.0f);
        motorImpulse = 0.0f;
        lowerImpulse = 0.0f;
        upperImpulse = 0.0f;
        return;
    }

    accumulatedImpulse *= dtScale;
    motorImpulse *= dtScale;
    lowerImpulse *= dtScale;
    upperImpulse *= dtScale;

    applyImpulsePair(
        *bodyA,
        *bodyB,
        cachedArmA,
        cachedArmB,
        accumulatedImpulse
    );

    const float totalAngularImpulse =
        motorImpulse + lowerImpulse - upperImpulse;
    if (motorMass > 0.0f && totalAngularImpulse != 0.0f)
    {
        applyAngularImpulse(*bodyA, *bodyB, totalAngularImpulse);
    }
}

void RevoluteJoint::solveVelocity()
{
    if (broken)
    {
        return;
    }

    if (motorEnabled && motorMass > 0.0f && limitState != LimitState::Equal)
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
        applyAngularImpulse(*bodyA, *bodyB, appliedMotor);
    }

    if (limitEnabled && motorMass > 0.0f && limitState != LimitState::Inactive)
    {
        const float cDot =
            bodyB->getAngularVelocity() - bodyA->getAngularVelocity();

        if (limitState == LimitState::Equal)
        {
            const float impulse = -motorMass * cDot;
            lowerImpulse += impulse;
            applyAngularImpulse(*bodyA, *bodyB, impulse);
        }
        else if (limitState == LimitState::AtLower)
        {
            const float impulse = -motorMass * cDot;
            const float oldImpulse = lowerImpulse;
            lowerImpulse = std::max(oldImpulse + impulse, 0.0f);
            applyAngularImpulse(*bodyA, *bodyB, lowerImpulse - oldImpulse);
        }
        else if (limitState == LimitState::AtUpper)
        {
            const float impulse = motorMass * cDot;
            const float oldImpulse = upperImpulse;
            upperImpulse = std::max(oldImpulse + impulse, 0.0f);
            applyAngularImpulse(*bodyA, *bodyB, -(upperImpulse - oldImpulse));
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
    if (broken)
    {
        return;
    }

    const float invInertiaSum =
        bodyA->getInverseMomentOfInertia() + bodyB->getInverseMomentOfInertia();

    if (limitEnabled && invInertiaSum > 0.0f)
    {
        constexpr float kAngularSlop = 0.005f;
        constexpr float kMaxAngularCorrection = 0.14f;

        const float angle = getJointAngle();
        float angularError = 0.0f;

        if (std::fabs(upperAngle - lowerAngle) < 2.0f * kAngularSlop)
        {
            angularError = std::clamp(
                angle - lowerAngle,
                -kMaxAngularCorrection,
                kMaxAngularCorrection
            );
        }
        else if (angle <= lowerAngle)
        {
            angularError = std::clamp(
                angle - lowerAngle + kAngularSlop,
                -kMaxAngularCorrection,
                0.0f
            );
        }
        else if (angle >= upperAngle)
        {
            angularError = std::clamp(
                angle - upperAngle - kAngularSlop,
                0.0f,
                kMaxAngularCorrection
            );
        }

        if (angularError != 0.0f)
        {
            const float angularCorrection = -angularError / invInertiaSum;
            if (bodyA->getInverseMomentOfInertia() > 0.0f)
            {
                bodyA->setRotation(
                    bodyA->getRotation() -
                    angularCorrection * bodyA->getInverseMomentOfInertia()
                );
            }
            if (bodyB->getInverseMomentOfInertia() > 0.0f)
            {
                bodyB->setRotation(
                    bodyB->getRotation() +
                    angularCorrection * bodyB->getInverseMomentOfInertia()
                );
            }
        }
    }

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

float RevoluteJoint::getJointAngle() const
{
    return bodyB->getRotation() - bodyA->getRotation() - referenceAngle;
}

float RevoluteJoint::getReferenceAngle() const
{
    return referenceAngle;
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

void RevoluteJoint::enableLimit(bool enabled) { limitEnabled = enabled; }
bool RevoluteJoint::isLimitEnabled() const { return limitEnabled; }

void RevoluteJoint::setLimits(float lowerRadians, float upperRadians)
{
    if (lowerRadians > upperRadians)
    {
        throw std::invalid_argument(
            "RevoluteJoint lower limit cannot exceed upper limit"
        );
    }

    if (lowerRadians != lowerAngle || upperRadians != upperAngle)
    {
        lowerImpulse = 0.0f;
        upperImpulse = 0.0f;
    }

    lowerAngle = lowerRadians;
    upperAngle = upperRadians;
}

float RevoluteJoint::getLowerLimit() const { return lowerAngle; }
float RevoluteJoint::getUpperLimit() const { return upperAngle; }

Vector2 RevoluteJoint::getAccumulatedImpulse() const { return accumulatedImpulse; }
float RevoluteJoint::getMotorImpulse() const { return motorImpulse; }

void RevoluteJoint::setMaxForce(float force)
{
    if (force < 0.0f)
    {
        throw std::invalid_argument("RevoluteJoint max force cannot be negative");
    }
    maxForce = force;
}

float RevoluteJoint::getMaxForce() const { return maxForce; }

void RevoluteJoint::setMaxTorque(float torque)
{
    if (torque < 0.0f)
    {
        throw std::invalid_argument("RevoluteJoint max torque cannot be negative");
    }
    maxTorque = torque;
}

float RevoluteJoint::getMaxTorque() const { return maxTorque; }
void RevoluteJoint::addExternalImpactImpulse(float impulse)
{
    if (impulse > 0.0f)
    {
        externalImpactImpulse += impulse;
    }
}
bool RevoluteJoint::isBroken() const { return broken; }

void RevoluteJoint::breakJoint()
{
    broken = true;
    accumulatedImpulse = Vector2(0.0f, 0.0f);
    motorImpulse = 0.0f;
    lowerImpulse = 0.0f;
    upperImpulse = 0.0f;
    externalImpactImpulse = 0.0f;
}

void RevoluteJoint::resetBroken()
{
    broken = false;
    accumulatedImpulse = Vector2(0.0f, 0.0f);
    motorImpulse = 0.0f;
    lowerImpulse = 0.0f;
    upperImpulse = 0.0f;
    externalImpactImpulse = 0.0f;
}

bool RevoluteJoint::evaluateBreakage(float deltaTime)
{
    if (broken || deltaTime <= 0.0f)
    {
        externalImpactImpulse = 0.0f;
        return false;
    }

    const float linearForce =
        std::max(accumulatedImpulse.magnitude(), externalImpactImpulse) / deltaTime;
    externalImpactImpulse = 0.0f;
    const float angularImpulseSum =
        std::fabs(motorImpulse) + std::fabs(lowerImpulse) + std::fabs(upperImpulse);
    const float angularTorque = angularImpulseSum / deltaTime;

    if ((maxForce > 0.0f && linearForce > maxForce) ||
        (maxTorque > 0.0f && angularTorque > maxTorque))
    {
        broken = true;
        accumulatedImpulse = Vector2(0.0f, 0.0f);
        motorImpulse = 0.0f;
        lowerImpulse = 0.0f;
        upperImpulse = 0.0f;
        return true;
    }
    return false;
}
