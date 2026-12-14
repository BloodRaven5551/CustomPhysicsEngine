#include "Physics/WheelJoint.h"

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace
{
    constexpr float kTwoPi = 6.28318530717958647692f;

    Vector2 rotateVector(const Vector2& v, float angle)
    {
        const float c = std::cos(angle);
        const float s = std::sin(angle);
        return Vector2(v.x * c - v.y * s, v.x * s + v.y * c);
    }

    void applyLinearConstraintImpulse(
        RigidBody& bodyA,
        RigidBody& bodyB,
        const Vector2& direction,
        float leverA,
        float leverB,
        float impulse
    )
    {
        const Vector2 linearImpulse = direction * impulse;

        if (bodyA.getInverseMass() > 0.0f)
        {
            bodyA.setVelocity(
                bodyA.getVelocity() - linearImpulse * bodyA.getInverseMass()
            );
            bodyA.setAngularVelocity(
                bodyA.getAngularVelocity() -
                (leverA * impulse) * bodyA.getInverseMomentOfInertia()
            );
        }

        if (bodyB.getInverseMass() > 0.0f)
        {
            bodyB.setVelocity(
                bodyB.getVelocity() + linearImpulse * bodyB.getInverseMass()
            );
            bodyB.setAngularVelocity(
                bodyB.getAngularVelocity() +
                (leverB * impulse) * bodyB.getInverseMomentOfInertia()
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

WheelJoint::WheelJoint(
    RigidBody* bodyA,
    RigidBody* bodyB,
    const Vector2& worldAnchor,
    const Vector2& worldAxis,
    float frequencyHz,
    float dampingRatio,
    bool collideConnected
)
    : bodyA(bodyA),
      bodyB(bodyB),
      localAnchorA(0.0f, 0.0f),
      localAnchorB(0.0f, 0.0f),
      localAxisA(0.0f, 1.0f),
      frequencyHz(frequencyHz),
      dampingRatio(dampingRatio),
      collideConnected(collideConnected),
      limitEnabled(false),
      lowerTranslation(0.0f),
      upperTranslation(0.0f),
      motorEnabled(false),
      motorSpeed(0.0f),
      maxMotorTorque(0.0f),
      perpImpulse(0.0f),
      springImpulse(0.0f),
      motorImpulse(0.0f),
      lowerImpulse(0.0f),
      upperImpulse(0.0f),
      cachedAxis(0.0f, 1.0f),
      cachedPerp(-1.0f, 0.0f),
      cachedS1(0.0f),
      cachedS2(0.0f),
      cachedA1(0.0f),
      cachedA2(0.0f),
      perpMass(0.0f),
      axialMass(0.0f),
      springMass(0.0f),
      motorMass(0.0f),
      gamma(0.0f),
      bias(0.0f),
      cachedDeltaTime(0.0f),
      limitState(LimitState::Inactive)
{
    if (bodyA == nullptr || bodyB == nullptr || bodyA == bodyB)
    {
        throw std::invalid_argument(
            "WheelJoint requires two distinct non-null bodies"
        );
    }

    if (worldAxis.squaredMagnitude() <= 1e-8f)
    {
        throw std::invalid_argument("WheelJoint axis must be non-zero");
    }

    if (frequencyHz < 0.0f || dampingRatio < 0.0f)
    {
        throw std::invalid_argument(
            "WheelJoint frequency and damping ratio must be non-negative"
        );
    }

    const Vector2 unitAxis = worldAxis.normalized();
    localAnchorA = rotateVector(
        worldAnchor - bodyA->getPosition(),
        -bodyA->getRotation()
    );
    localAnchorB = rotateVector(
        worldAnchor - bodyB->getPosition(),
        -bodyB->getRotation()
    );
    localAxisA = rotateVector(unitAxis, -bodyA->getRotation());
}

void WheelJoint::prepare(float deltaTime)
{
    cachedDeltaTime = deltaTime;

    const Vector2 armA = rotateVector(localAnchorA, bodyA->getRotation());
    const Vector2 armB = rotateVector(localAnchorB, bodyB->getRotation());
    const Vector2 d =
        (bodyB->getPosition() + armB) -
        (bodyA->getPosition() + armA);

    cachedAxis = rotateVector(localAxisA, bodyA->getRotation());
    cachedPerp = Vector2(-cachedAxis.y, cachedAxis.x);

    const float invMassSum =
        bodyA->getInverseMass() + bodyB->getInverseMass();
    const float invIA = bodyA->getInverseMomentOfInertia();
    const float invIB = bodyB->getInverseMomentOfInertia();

    cachedS1 = (armA + d).cross(cachedPerp);
    cachedS2 = armB.cross(cachedPerp);

    const float invPerpMass =
        invMassSum + cachedS1 * cachedS1 * invIA + cachedS2 * cachedS2 * invIB;
    perpMass = invPerpMass > 0.0f ? (1.0f / invPerpMass) : 0.0f;

    cachedA1 = (armA + d).cross(cachedAxis);
    cachedA2 = armB.cross(cachedAxis);

    const float invAxialMass =
        invMassSum + cachedA1 * cachedA1 * invIA + cachedA2 * cachedA2 * invIB;
    axialMass = invAxialMass > 0.0f ? (1.0f / invAxialMass) : 0.0f;

    gamma = 0.0f;
    bias = 0.0f;
    springMass = 0.0f;

    if (frequencyHz > 0.0f && deltaTime > 0.0f && axialMass > 0.0f)
    {
        const float omega = kTwoPi * frequencyHz;
        const float dampingCoeff = 2.0f * axialMass * dampingRatio * omega;
        const float springStiffness = axialMass * omega * omega;

        const float h = deltaTime;
        const float rawGamma = h * (dampingCoeff + h * springStiffness);
        gamma = rawGamma > 0.0f ? (1.0f / rawGamma) : 0.0f;

        const float translation = d.dot(cachedAxis);
        bias = translation * h * springStiffness * gamma;
        springMass = 1.0f / (invAxialMass + gamma);
    }
    else
    {
        springImpulse = 0.0f;
    }

    const float invMotorMass = invIA + invIB;
    motorMass = invMotorMass > 0.0f ? (1.0f / invMotorMass) : 0.0f;
    if (!motorEnabled || motorMass <= 0.0f)
    {
        motorImpulse = 0.0f;
    }

    if (limitEnabled && axialMass > 0.0f)
    {
        const float translation = d.dot(cachedAxis);
        constexpr float kLinearSlop = 0.005f;

        if (std::fabs(upperTranslation - lowerTranslation) < 2.0f * kLinearSlop)
        {
            limitState = LimitState::Equal;
        }
        else if (translation <= lowerTranslation)
        {
            if (limitState != LimitState::AtLower)
            {
                lowerImpulse = 0.0f;
            }
            limitState = LimitState::AtLower;
            upperImpulse = 0.0f;
        }
        else if (translation >= upperTranslation)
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

void WheelJoint::warmStart(float dtScale)
{
    perpImpulse *= dtScale;
    springImpulse *= dtScale;
    motorImpulse *= dtScale;
    lowerImpulse *= dtScale;
    upperImpulse *= dtScale;

    if (perpMass > 0.0f)
    {
        applyLinearConstraintImpulse(
            *bodyA,
            *bodyB,
            cachedPerp,
            cachedS1,
            cachedS2,
            perpImpulse
        );
    }

    const float netAxial = springImpulse + lowerImpulse - upperImpulse;
    if (axialMass > 0.0f && netAxial != 0.0f)
    {
        applyLinearConstraintImpulse(
            *bodyA,
            *bodyB,
            cachedAxis,
            cachedA1,
            cachedA2,
            netAxial
        );
    }

    if (motorMass > 0.0f && motorImpulse != 0.0f)
    {
        applyAngularImpulse(*bodyA, *bodyB, motorImpulse);
    }
}

void WheelJoint::solveVelocity()
{
    if (motorEnabled && motorMass > 0.0f)
    {
        const float cDot =
            (bodyB->getAngularVelocity() - bodyA->getAngularVelocity()) -
            motorSpeed;
        float impulse = -motorMass * cDot;

        const float maxImpulse = maxMotorTorque * cachedDeltaTime;
        const float oldImpulse = motorImpulse;
        motorImpulse = std::clamp(oldImpulse + impulse, -maxImpulse, maxImpulse);
        impulse = motorImpulse - oldImpulse;

        applyAngularImpulse(*bodyA, *bodyB, impulse);
    }

    if (springMass > 0.0f)
    {
        const float cDot =
            cachedAxis.dot(bodyB->getVelocity() - bodyA->getVelocity()) +
            cachedA2 * bodyB->getAngularVelocity() -
            cachedA1 * bodyA->getAngularVelocity();
        const float impulse =
            -springMass * (cDot + bias + gamma * springImpulse);
        springImpulse += impulse;

        applyLinearConstraintImpulse(
            *bodyA,
            *bodyB,
            cachedAxis,
            cachedA1,
            cachedA2,
            impulse
        );
    }

    if (limitState != LimitState::Inactive && axialMass > 0.0f)
    {
        auto computeAxialCDot = [&]()
        {
            return cachedAxis.dot(bodyB->getVelocity() - bodyA->getVelocity()) +
                cachedA2 * bodyB->getAngularVelocity() -
                cachedA1 * bodyA->getAngularVelocity();
        };

        if (limitState == LimitState::Equal)
        {
            const float impulse = -axialMass * computeAxialCDot();
            const float oldImpulse = lowerImpulse;
            lowerImpulse += impulse;
            applyLinearConstraintImpulse(
                *bodyA,
                *bodyB,
                cachedAxis,
                cachedA1,
                cachedA2,
                lowerImpulse - oldImpulse
            );
        }
        else if (limitState == LimitState::AtLower)
        {
            const float oldImpulse = lowerImpulse;
            lowerImpulse = std::max(
                oldImpulse - axialMass * computeAxialCDot(),
                0.0f
            );
            applyLinearConstraintImpulse(
                *bodyA,
                *bodyB,
                cachedAxis,
                cachedA1,
                cachedA2,
                lowerImpulse - oldImpulse
            );
        }
        else if (limitState == LimitState::AtUpper)
        {
            const float oldImpulse = upperImpulse;
            upperImpulse = std::max(
                oldImpulse + axialMass * computeAxialCDot(),
                0.0f
            );
            applyLinearConstraintImpulse(
                *bodyA,
                *bodyB,
                cachedAxis,
                cachedA1,
                cachedA2,
                -(upperImpulse - oldImpulse)
            );
        }
    }

    if (perpMass > 0.0f)
    {
        const float cDot =
            cachedPerp.dot(bodyB->getVelocity() - bodyA->getVelocity()) +
            cachedS2 * bodyB->getAngularVelocity() -
            cachedS1 * bodyA->getAngularVelocity();
        const float impulse = -perpMass * cDot;
        perpImpulse += impulse;

        applyLinearConstraintImpulse(
            *bodyA,
            *bodyB,
            cachedPerp,
            cachedS1,
            cachedS2,
            impulse
        );
    }
}

void WheelJoint::solvePosition()
{
    const Vector2 armA = rotateVector(localAnchorA, bodyA->getRotation());
    const Vector2 armB = rotateVector(localAnchorB, bodyB->getRotation());
    const Vector2 d =
        (bodyB->getPosition() + armB) -
        (bodyA->getPosition() + armA);

    const Vector2 axis = rotateVector(localAxisA, bodyA->getRotation());
    const Vector2 perp(-axis.y, axis.x);

    const float invMassSum =
        bodyA->getInverseMass() + bodyB->getInverseMass();
    const float invIA = bodyA->getInverseMomentOfInertia();
    const float invIB = bodyB->getInverseMomentOfInertia();

    constexpr float kLinearSlop = 0.005f;

    // 1. Keep the wheel aligned along its suspension rail perpendicular axis.
    const float perpError = d.dot(perp);
    if (std::fabs(perpError) > kLinearSlop)
    {
        const float s1 = (armA + d).cross(perp);
        const float s2 = armB.cross(perp);
        const float invMass = invMassSum + s1 * s1 * invIA + s2 * s2 * invIB;

        if (invMass > 0.0f)
        {
            const float lambda = -perpError / invMass;
            const Vector2 linImpulse = perp * lambda;

            if (bodyA->getInverseMass() > 0.0f)
            {
                bodyA->setPosition(
                    bodyA->getPosition() - linImpulse * bodyA->getInverseMass()
                );
                bodyA->setRotation(
                    bodyA->getRotation() - s1 * lambda * invIA
                );
            }
            if (bodyB->getInverseMass() > 0.0f)
            {
                bodyB->setPosition(
                    bodyB->getPosition() + linImpulse * bodyB->getInverseMass()
                );
                bodyB->setRotation(
                    bodyB->getRotation() + s2 * lambda * invIB
                );
            }
        }
    }

    // 2. Clamp suspension travel limits if enabled and exceeded.
    if (limitEnabled)
    {
        const Vector2 limArmA = rotateVector(localAnchorA, bodyA->getRotation());
        const Vector2 limArmB = rotateVector(localAnchorB, bodyB->getRotation());
        const Vector2 limD =
            (bodyB->getPosition() + limArmB) -
            (bodyA->getPosition() + limArmA);
        const Vector2 limAxis = rotateVector(localAxisA, bodyA->getRotation());

        const float translation = limD.dot(limAxis);
        float axialError = 0.0f;

        if (std::fabs(upperTranslation - lowerTranslation) < 2.0f * kLinearSlop)
        {
            axialError = translation - lowerTranslation;
        }
        else if (translation < lowerTranslation - kLinearSlop)
        {
            axialError = translation - lowerTranslation + kLinearSlop;
        }
        else if (translation > upperTranslation + kLinearSlop)
        {
            axialError = translation - upperTranslation - kLinearSlop;
        }

        if (axialError != 0.0f)
        {
            const float a1 = (limArmA + limD).cross(limAxis);
            const float a2 = limArmB.cross(limAxis);
            const float invMass =
                invMassSum + a1 * a1 * invIA + a2 * a2 * invIB;

            if (invMass > 0.0f)
            {
                const float lambda = -axialError / invMass;
                const Vector2 linImpulse = limAxis * lambda;

                if (bodyA->getInverseMass() > 0.0f)
                {
                    bodyA->setPosition(
                        bodyA->getPosition() -
                        linImpulse * bodyA->getInverseMass()
                    );
                    bodyA->setRotation(
                        bodyA->getRotation() - a1 * lambda * invIA
                    );
                }
                if (bodyB->getInverseMass() > 0.0f)
                {
                    bodyB->setPosition(
                        bodyB->getPosition() +
                        linImpulse * bodyB->getInverseMass()
                    );
                    bodyB->setRotation(
                        bodyB->getRotation() + a2 * lambda * invIB
                    );
                }
            }
        }
    }
}

RigidBody* WheelJoint::getBodyA() const { return bodyA; }
RigidBody* WheelJoint::getBodyB() const { return bodyB; }

Vector2 WheelJoint::getWorldAnchorA() const
{
    return bodyA->getPosition() +
        rotateVector(localAnchorA, bodyA->getRotation());
}

Vector2 WheelJoint::getWorldAnchorB() const
{
    return bodyB->getPosition() +
        rotateVector(localAnchorB, bodyB->getRotation());
}

Vector2 WheelJoint::getWorldAxis() const
{
    return rotateVector(localAxisA, bodyA->getRotation());
}

float WheelJoint::getJointTranslation() const
{
    return (getWorldAnchorB() - getWorldAnchorA()).dot(getWorldAxis());
}

float WheelJoint::getJointSpeed() const
{
    const Vector2 armA = rotateVector(localAnchorA, bodyA->getRotation());
    const Vector2 armB = rotateVector(localAnchorB, bodyB->getRotation());
    const Vector2 d =
        (bodyB->getPosition() + armB) -
        (bodyA->getPosition() + armA);
    const Vector2 axis = rotateVector(localAxisA, bodyA->getRotation());
    const float a1 = (armA + d).cross(axis);
    const float a2 = armB.cross(axis);

    return axis.dot(bodyB->getVelocity() - bodyA->getVelocity()) +
        a2 * bodyB->getAngularVelocity() -
        a1 * bodyA->getAngularVelocity();
}

void WheelJoint::setFrequencyHz(float hz)
{
    if (hz < 0.0f)
    {
        throw std::invalid_argument(
            "WheelJoint frequency must be non-negative"
        );
    }
    frequencyHz = hz;
}

float WheelJoint::getFrequencyHz() const { return frequencyHz; }

void WheelJoint::setDampingRatio(float ratio)
{
    if (ratio < 0.0f)
    {
        throw std::invalid_argument(
            "WheelJoint damping ratio must be non-negative"
        );
    }
    dampingRatio = ratio;
}

float WheelJoint::getDampingRatio() const { return dampingRatio; }
bool WheelJoint::shouldCollideConnected() const { return collideConnected; }

void WheelJoint::enableLimit(bool enabled) { limitEnabled = enabled; }
bool WheelJoint::isLimitEnabled() const { return limitEnabled; }

void WheelJoint::setLimits(float lowerMeters, float upperMeters)
{
    if (lowerMeters > upperMeters)
    {
        throw std::invalid_argument(
            "WheelJoint lower limit cannot exceed upper limit"
        );
    }
    lowerTranslation = lowerMeters;
    upperTranslation = upperMeters;
}

float WheelJoint::getLowerLimit() const { return lowerTranslation; }
float WheelJoint::getUpperLimit() const { return upperTranslation; }

void WheelJoint::enableMotor(bool enabled) { motorEnabled = enabled; }
bool WheelJoint::isMotorEnabled() const { return motorEnabled; }
void WheelJoint::setMotorSpeed(float radPerSecond) { motorSpeed = radPerSecond; }
float WheelJoint::getMotorSpeed() const { return motorSpeed; }

void WheelJoint::setMaxMotorTorque(float torque)
{
    if (torque < 0.0f)
    {
        throw std::invalid_argument(
            "WheelJoint max motor torque cannot be negative"
        );
    }
    maxMotorTorque = torque;
}

float WheelJoint::getMaxMotorTorque() const { return maxMotorTorque; }
float WheelJoint::getSpringImpulse() const { return springImpulse; }
float WheelJoint::getMotorImpulse() const { return motorImpulse; }
