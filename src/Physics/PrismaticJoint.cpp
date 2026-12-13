#include "Physics/PrismaticJoint.h"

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

    Vector2 solve2x2(float k11, float k12, float k22, const Vector2& rhs)
    {
        const float det = k11 * k22 - k12 * k12;
        if (std::fabs(det) <= 1e-10f)
        {
            return Vector2(0.0f, 0.0f);
        }

        const float invDet = 1.0f / det;
        return Vector2(
            invDet * (k22 * rhs.x - k12 * rhs.y),
            invDet * (k11 * rhs.y - k12 * rhs.x)
        );
    }

    void applyLinearConstraintImpulse(
        RigidBody& bodyA,
        RigidBody& bodyB,
        const Vector2& direction,
        float leverA,
        float leverB,
        float linearMagnitude,
        float angularMagnitude
    )
    {
        const Vector2 linearImpulse = direction * linearMagnitude;

        if (bodyA.getInverseMass() > 0.0f)
        {
            bodyA.setVelocity(
                bodyA.getVelocity() - linearImpulse * bodyA.getInverseMass()
            );
            bodyA.setAngularVelocity(
                bodyA.getAngularVelocity() -
                (leverA * linearMagnitude + angularMagnitude) *
                    bodyA.getInverseMomentOfInertia()
            );
        }

        if (bodyB.getInverseMass() > 0.0f)
        {
            bodyB.setVelocity(
                bodyB.getVelocity() + linearImpulse * bodyB.getInverseMass()
            );
            bodyB.setAngularVelocity(
                bodyB.getAngularVelocity() +
                (leverB * linearMagnitude + angularMagnitude) *
                    bodyB.getInverseMomentOfInertia()
            );
        }
    }
}

PrismaticJoint::PrismaticJoint(
    RigidBody* bodyA,
    RigidBody* bodyB,
    const Vector2& worldAnchor,
    const Vector2& worldAxis,
    bool collideConnected
)
    : bodyA(bodyA),
      bodyB(bodyB),
      localAnchorA(0.0f, 0.0f),
      localAnchorB(0.0f, 0.0f),
      localAxisA(1.0f, 0.0f),
      referenceAngle(0.0f),
      collideConnected(collideConnected),
      limitEnabled(false),
      lowerTranslation(0.0f),
      upperTranslation(0.0f),
      motorEnabled(false),
      motorSpeed(0.0f),
      maxMotorForce(0.0f),
      accumulatedPerpImpulse(0.0f),
      accumulatedAngleImpulse(0.0f),
      motorImpulse(0.0f),
      lowerImpulse(0.0f),
      upperImpulse(0.0f),
      cachedAxis(1.0f, 0.0f),
      cachedPerp(0.0f, 1.0f),
      cachedS1(0.0f),
      cachedS2(0.0f),
      cachedA1(0.0f),
      cachedA2(0.0f),
      k11(0.0f),
      k12(0.0f),
      k22(0.0f),
      axialMass(0.0f),
      cachedDeltaTime(0.0f),
      limitState(LimitState::Inactive)
{
    if (bodyA == nullptr || bodyB == nullptr || bodyA == bodyB)
    {
        throw std::invalid_argument(
            "PrismaticJoint requires two distinct non-null bodies"
        );
    }

    if (worldAxis.squaredMagnitude() <= 1e-8f)
    {
        throw std::invalid_argument(
            "PrismaticJoint axis must be non-zero"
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
    referenceAngle = bodyB->getRotation() - bodyA->getRotation();
}

void PrismaticJoint::prepare(float deltaTime)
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

    k11 = invMassSum + cachedS1 * cachedS1 * invIA + cachedS2 * cachedS2 * invIB;
    k12 = cachedS1 * invIA + cachedS2 * invIB;
    k22 = invIA + invIB;

    cachedA1 = (armA + d).cross(cachedAxis);
    cachedA2 = armB.cross(cachedAxis);

    const float invAxialMass =
        invMassSum + cachedA1 * cachedA1 * invIA + cachedA2 * cachedA2 * invIB;
    axialMass = invAxialMass > 0.0f ? 1.0f / invAxialMass : 0.0f;

    if (!motorEnabled || axialMass <= 0.0f)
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

void PrismaticJoint::warmStart(float dtScale)
{
    accumulatedPerpImpulse *= dtScale;
    accumulatedAngleImpulse *= dtScale;
    motorImpulse *= dtScale;
    lowerImpulse *= dtScale;
    upperImpulse *= dtScale;

    applyLinearConstraintImpulse(
        *bodyA,
        *bodyB,
        cachedPerp,
        cachedS1,
        cachedS2,
        accumulatedPerpImpulse,
        accumulatedAngleImpulse
    );

    const float totalAxialImpulse = motorImpulse + lowerImpulse - upperImpulse;
    if (axialMass > 0.0f && totalAxialImpulse != 0.0f)
    {
        applyLinearConstraintImpulse(
            *bodyA,
            *bodyB,
            cachedAxis,
            cachedA1,
            cachedA2,
            totalAxialImpulse,
            0.0f
        );
    }
}

void PrismaticJoint::solveVelocity()
{
    // 1. Axial motor along slider axis.
    if (motorEnabled && axialMass > 0.0f && limitState != LimitState::Equal)
    {
        const float cDotAxial =
            (bodyB->getVelocity() - bodyA->getVelocity()).dot(cachedAxis) +
            cachedA2 * bodyB->getAngularVelocity() -
            cachedA1 * bodyA->getAngularVelocity();

        const float impulse = -axialMass * (cDotAxial - motorSpeed);
        const float maxImpulse = maxMotorForce * cachedDeltaTime;

        const float oldMotor = motorImpulse;
        motorImpulse = std::clamp(oldMotor + impulse, -maxImpulse, maxImpulse);
        const float appliedMotor = motorImpulse - oldMotor;

        applyLinearConstraintImpulse(
            *bodyA,
            *bodyB,
            cachedAxis,
            cachedA1,
            cachedA2,
            appliedMotor,
            0.0f
        );
    }

    // 2. Axial translation limits.
    if (limitEnabled && axialMass > 0.0f && limitState != LimitState::Inactive)
    {
        const float cDotAxial =
            (bodyB->getVelocity() - bodyA->getVelocity()).dot(cachedAxis) +
            cachedA2 * bodyB->getAngularVelocity() -
            cachedA1 * bodyA->getAngularVelocity();

        if (limitState == LimitState::Equal)
        {
            const float impulse = -axialMass * cDotAxial;
            lowerImpulse += impulse;
            applyLinearConstraintImpulse(
                *bodyA,
                *bodyB,
                cachedAxis,
                cachedA1,
                cachedA2,
                impulse,
                0.0f
            );
        }
        else if (limitState == LimitState::AtLower)
        {
            const float impulse = -axialMass * cDotAxial;
            const float oldImpulse = lowerImpulse;
            lowerImpulse = std::max(oldImpulse + impulse, 0.0f);
            applyLinearConstraintImpulse(
                *bodyA,
                *bodyB,
                cachedAxis,
                cachedA1,
                cachedA2,
                lowerImpulse - oldImpulse,
                0.0f
            );
        }
        else if (limitState == LimitState::AtUpper)
        {
            const float impulse = axialMass * cDotAxial;
            const float oldImpulse = upperImpulse;
            upperImpulse = std::max(oldImpulse + impulse, 0.0f);
            applyLinearConstraintImpulse(
                *bodyA,
                *bodyB,
                cachedAxis,
                cachedA1,
                cachedA2,
                -(upperImpulse - oldImpulse),
                0.0f
            );
        }
    }

    // 3. Coupled perpendicular + angular lock constraint.
    const float cDotPerp =
        (bodyB->getVelocity() - bodyA->getVelocity()).dot(cachedPerp) +
        cachedS2 * bodyB->getAngularVelocity() -
        cachedS1 * bodyA->getAngularVelocity();

    if (k22 > 0.0f)
    {
        const float cDotAngle =
            bodyB->getAngularVelocity() - bodyA->getAngularVelocity();
        const Vector2 impulse = solve2x2(
            k11,
            k12,
            k22,
            Vector2(-cDotPerp, -cDotAngle)
        );

        accumulatedPerpImpulse += impulse.x;
        accumulatedAngleImpulse += impulse.y;

        applyLinearConstraintImpulse(
            *bodyA,
            *bodyB,
            cachedPerp,
            cachedS1,
            cachedS2,
            impulse.x,
            impulse.y
        );
    }
    else if (k11 > 0.0f)
    {
        const float perpImpulse = -cDotPerp / k11;
        accumulatedPerpImpulse += perpImpulse;
        accumulatedAngleImpulse = 0.0f;

        applyLinearConstraintImpulse(
            *bodyA,
            *bodyB,
            cachedPerp,
            cachedS1,
            cachedS2,
            perpImpulse,
            0.0f
        );
    }
}

void PrismaticJoint::solvePosition()
{
    constexpr float kLinearSlop = 0.005f;
    constexpr float kAngularSlop = 0.005f;
    constexpr float kMaxLinear = 0.2f;
    constexpr float kMaxAngular = 0.14f;

    const Vector2 armA = rotateVector(localAnchorA, bodyA->getRotation());
    const Vector2 armB = rotateVector(localAnchorB, bodyB->getRotation());
    const Vector2 d =
        (bodyB->getPosition() + armB) -
        (bodyA->getPosition() + armA);

    const Vector2 axis = rotateVector(localAxisA, bodyA->getRotation());
    const Vector2 perp(-axis.y, axis.x);

    const float invMassSum = bodyA->getInverseMass() + bodyB->getInverseMass();
    const float invIA = bodyA->getInverseMomentOfInertia();
    const float invIB = bodyB->getInverseMomentOfInertia();

    const float s1 = (armA + d).cross(perp);
    const float s2 = armB.cross(perp);

    const float mat11 = invMassSum + s1 * s1 * invIA + s2 * s2 * invIB;
    const float mat12 = s1 * invIA + s2 * invIB;
    const float mat22 = invIA + invIB;

    float perpError = std::clamp(d.dot(perp), -kMaxLinear, kMaxLinear);
    float angleError = std::clamp(
        bodyB->getRotation() - bodyA->getRotation() - referenceAngle,
        -kMaxAngular,
        kMaxAngular
    );

    const bool fixPerp = std::fabs(perpError) > kLinearSlop;
    const bool fixAngle = mat22 > 0.0f && std::fabs(angleError) > kAngularSlop;

    if (fixPerp || fixAngle)
    {
        Vector2 corr(0.0f, 0.0f);
        if (mat22 > 0.0f)
        {
            corr = solve2x2(
                mat11,
                mat12,
                mat22,
                Vector2(
                    fixPerp ? -perpError : 0.0f,
                    fixAngle ? -angleError : 0.0f
                )
            );
        }
        else if (mat11 > 0.0f && fixPerp)
        {
            corr.x = -perpError / mat11;
        }

        const Vector2 shift = perp * corr.x;
        if (bodyA->getInverseMass() > 0.0f)
        {
            bodyA->setPosition(bodyA->getPosition() - shift * bodyA->getInverseMass());
            bodyA->setRotation(
                bodyA->getRotation() - (s1 * corr.x + corr.y) * invIA
            );
        }
        if (bodyB->getInverseMass() > 0.0f)
        {
            bodyB->setPosition(bodyB->getPosition() + shift * bodyB->getInverseMass());
            bodyB->setRotation(
                bodyB->getRotation() + (s2 * corr.x + corr.y) * invIB
            );
        }
    }

    if (limitEnabled)
    {
        const Vector2 updatedArmA = rotateVector(localAnchorA, bodyA->getRotation());
        const Vector2 updatedArmB = rotateVector(localAnchorB, bodyB->getRotation());
        const Vector2 updatedD =
            (bodyB->getPosition() + updatedArmB) -
            (bodyA->getPosition() + updatedArmA);
        const Vector2 updatedAxis = rotateVector(localAxisA, bodyA->getRotation());
        const float translation = updatedD.dot(updatedAxis);

        float axialError = 0.0f;
        if (std::fabs(upperTranslation - lowerTranslation) < 2.0f * kLinearSlop)
        {
            axialError = std::clamp(
                translation - lowerTranslation,
                -kMaxLinear,
                kMaxLinear
            );
        }
        else if (translation <= lowerTranslation)
        {
            axialError = std::clamp(
                translation - lowerTranslation + kLinearSlop,
                -kMaxLinear,
                0.0f
            );
        }
        else if (translation >= upperTranslation)
        {
            axialError = std::clamp(
                translation - upperTranslation - kLinearSlop,
                0.0f,
                kMaxLinear
            );
        }

        if (axialError != 0.0f)
        {
            const float a1 = (updatedArmA + updatedD).cross(updatedAxis);
            const float a2 = updatedArmB.cross(updatedAxis);
            const float denom =
                invMassSum + a1 * a1 * invIA + a2 * a2 * invIB;

            if (denom > 0.0f)
            {
                const float impulseMag = -axialError / denom;
                const Vector2 shift = updatedAxis * impulseMag;
                if (bodyA->getInverseMass() > 0.0f)
                {
                    bodyA->setPosition(
                        bodyA->getPosition() - shift * bodyA->getInverseMass()
                    );
                    bodyA->setRotation(
                        bodyA->getRotation() - a1 * impulseMag * invIA
                    );
                }
                if (bodyB->getInverseMass() > 0.0f)
                {
                    bodyB->setPosition(
                        bodyB->getPosition() + shift * bodyB->getInverseMass()
                    );
                    bodyB->setRotation(
                        bodyB->getRotation() + a2 * impulseMag * invIB
                    );
                }
            }
        }
    }
}

RigidBody* PrismaticJoint::getBodyA() const { return bodyA; }
RigidBody* PrismaticJoint::getBodyB() const { return bodyB; }

Vector2 PrismaticJoint::getWorldAnchorA() const
{
    return bodyA->getPosition() + rotateVector(localAnchorA, bodyA->getRotation());
}

Vector2 PrismaticJoint::getWorldAnchorB() const
{
    return bodyB->getPosition() + rotateVector(localAnchorB, bodyB->getRotation());
}

Vector2 PrismaticJoint::getWorldAxis() const
{
    return rotateVector(localAxisA, bodyA->getRotation());
}

float PrismaticJoint::getJointTranslation() const
{
    const Vector2 d = getWorldAnchorB() - getWorldAnchorA();
    return d.dot(getWorldAxis());
}

float PrismaticJoint::getJointSpeed() const
{
    const Vector2 armA = rotateVector(localAnchorA, bodyA->getRotation());
    const Vector2 armB = rotateVector(localAnchorB, bodyB->getRotation());
    const Vector2 d =
        (bodyB->getPosition() + armB) -
        (bodyA->getPosition() + armA);
    const Vector2 axis = getWorldAxis();
    const float a1 = (armA + d).cross(axis);
    const float a2 = armB.cross(axis);

    return (bodyB->getVelocity() - bodyA->getVelocity()).dot(axis) +
        a2 * bodyB->getAngularVelocity() -
        a1 * bodyA->getAngularVelocity();
}

bool PrismaticJoint::shouldCollideConnected() const { return collideConnected; }

void PrismaticJoint::enableLimit(bool enabled) { limitEnabled = enabled; }
bool PrismaticJoint::isLimitEnabled() const { return limitEnabled; }

void PrismaticJoint::setLimits(float lowerMeters, float upperMeters)
{
    if (lowerMeters > upperMeters)
    {
        throw std::invalid_argument(
            "PrismaticJoint lower limit cannot exceed upper limit"
        );
    }

    if (lowerMeters != lowerTranslation || upperMeters != upperTranslation)
    {
        lowerImpulse = 0.0f;
        upperImpulse = 0.0f;
    }

    lowerTranslation = lowerMeters;
    upperTranslation = upperMeters;
}

float PrismaticJoint::getLowerLimit() const { return lowerTranslation; }
float PrismaticJoint::getUpperLimit() const { return upperTranslation; }

void PrismaticJoint::enableMotor(bool enabled) { motorEnabled = enabled; }
bool PrismaticJoint::isMotorEnabled() const { return motorEnabled; }

void PrismaticJoint::setMotorSpeed(float metersPerSecond)
{
    motorSpeed = metersPerSecond;
}

float PrismaticJoint::getMotorSpeed() const { return motorSpeed; }

void PrismaticJoint::setMaxMotorForce(float force)
{
    if (force < 0.0f)
    {
        throw std::invalid_argument("Max motor force cannot be negative");
    }
    maxMotorForce = force;
}

float PrismaticJoint::getMaxMotorForce() const { return maxMotorForce; }

float PrismaticJoint::getMotorImpulse() const { return motorImpulse; }
