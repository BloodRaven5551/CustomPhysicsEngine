#include "Physics/WeldJoint.h"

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

    Vector2 getAnchorVelocity(const RigidBody& body, const Vector2& arm)
    {
        return body.getVelocity() +
            Vector2(-arm.y, arm.x) * body.getAngularVelocity();
    }

    struct EffectiveMass3x3
    {
        float xx = 0.0f;
        float xy = 0.0f;
        float yy = 0.0f;
        float xz = 0.0f;
        float yz = 0.0f;
        float zz = 0.0f;
    };

    EffectiveMass3x3 computeEffectiveMass3x3(
        const RigidBody& bodyA,
        const RigidBody& bodyB,
        const Vector2& armA,
        const Vector2& armB
    )
    {
        const float invMassSum = bodyA.getInverseMass() + bodyB.getInverseMass();
        const float invIA = bodyA.getInverseMomentOfInertia();
        const float invIB = bodyB.getInverseMomentOfInertia();

        EffectiveMass3x3 k;
        k.xx = invMassSum + armA.y * armA.y * invIA + armB.y * armB.y * invIB;
        k.xy = -armA.x * armA.y * invIA - armB.x * armB.y * invIB;
        k.yy = invMassSum + armA.x * armA.x * invIA + armB.x * armB.x * invIB;
        k.xz = -armA.y * invIA - armB.y * invIB;
        k.yz = armA.x * invIA + armB.x * invIB;
        k.zz = invIA + invIB;
        return k;
    }

    Vector2 solve2x2(const EffectiveMass3x3& k, const Vector2& rhs)
    {
        const float det = k.xx * k.yy - k.xy * k.xy;
        if (std::fabs(det) <= 1e-10f)
        {
            return Vector2(0.0f, 0.0f);
        }

        const float invDet = 1.0f / det;
        return Vector2(
            invDet * (k.yy * rhs.x - k.xy * rhs.y),
            invDet * (k.xx * rhs.y - k.xy * rhs.x)
        );
    }

    void solve3x3(
        const EffectiveMass3x3& k,
        const Vector2& rhsXY,
        float rhsZ,
        Vector2& outXY,
        float& outZ
    )
    {
        const float c11 = k.yy * k.zz - k.yz * k.yz;
        const float c12 = -(k.xy * k.zz - k.yz * k.xz);
        const float c13 = k.xy * k.yz - k.yy * k.xz;
        const float c22 = k.xx * k.zz - k.xz * k.xz;
        const float c23 = -(k.xx * k.yz - k.xy * k.xz);
        const float c33 = k.xx * k.yy - k.xy * k.xy;

        const float det = k.xx * c11 + k.xy * c12 + k.xz * c13;
        if (std::fabs(det) <= 1e-10f)
        {
            outXY = Vector2(0.0f, 0.0f);
            outZ = 0.0f;
            return;
        }

        const float invDet = 1.0f / det;
        outXY.x = invDet * (c11 * rhsXY.x + c12 * rhsXY.y + c13 * rhsZ);
        outXY.y = invDet * (c12 * rhsXY.x + c22 * rhsXY.y + c23 * rhsZ);
        outZ = invDet * (c13 * rhsXY.x + c23 * rhsXY.y + c33 * rhsZ);
    }

    void applyWeldImpulse(
        RigidBody& bodyA,
        RigidBody& bodyB,
        const Vector2& armA,
        const Vector2& armB,
        const Vector2& linearImpulse,
        float angularImpulse
    )
    {
        if (bodyA.getInverseMass() > 0.0f)
        {
            bodyA.setVelocity(
                bodyA.getVelocity() - linearImpulse * bodyA.getInverseMass()
            );
            bodyA.setAngularVelocity(
                bodyA.getAngularVelocity() -
                (armA.cross(linearImpulse) + angularImpulse) *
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
                (armB.cross(linearImpulse) + angularImpulse) *
                    bodyB.getInverseMomentOfInertia()
            );
        }
    }
}

WeldJoint::WeldJoint(
    RigidBody* bodyA,
    RigidBody* bodyB,
    const Vector2& worldAnchor,
    float frequencyHz,
    float dampingRatio,
    bool collideConnected
)
    : bodyA(bodyA),
      bodyB(bodyB),
      localAnchorA(0.0f, 0.0f),
      localAnchorB(0.0f, 0.0f),
      referenceAngle(0.0f),
      frequencyHz(frequencyHz),
      dampingRatio(dampingRatio),
      collideConnected(collideConnected),
      accumulatedLinearImpulse(0.0f, 0.0f),
      accumulatedAngularImpulse(0.0f),
      kXX(0.0f),
      kXY(0.0f),
      kYY(0.0f),
      kXZ(0.0f),
      kYZ(0.0f),
      kZZ(0.0f),
      angularGamma(0.0f),
      angularBias(0.0f),
      cachedArmA(0.0f, 0.0f),
      cachedArmB(0.0f, 0.0f)
{
    if (bodyA == nullptr || bodyB == nullptr || bodyA == bodyB)
    {
        throw std::invalid_argument(
            "WeldJoint requires two distinct non-null bodies"
        );
    }

    if (frequencyHz < 0.0f || dampingRatio < 0.0f)
    {
        throw std::invalid_argument(
            "WeldJoint frequency and damping ratio must be non-negative"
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

void WeldJoint::prepare(float deltaTime)
{
    externalImpactImpulse = 0.0f;
    cachedArmA = rotateVector(localAnchorA, bodyA->getRotation());
    cachedArmB = rotateVector(localAnchorB, bodyB->getRotation());

    const EffectiveMass3x3 k = computeEffectiveMass3x3(
        *bodyA,
        *bodyB,
        cachedArmA,
        cachedArmB
    );
    kXX = k.xx;
    kXY = k.xy;
    kYY = k.yy;
    kXZ = k.xz;
    kYZ = k.yz;
    kZZ = k.zz;

    angularGamma = 0.0f;
    angularBias = 0.0f;

    if (frequencyHz > 0.0f && deltaTime > 0.0f && kZZ > 0.0f)
    {
        const float rotationalInertia = 1.0f / kZZ;
        const float omega = kTwoPi * frequencyHz;
        const float dampingCoeff = 2.0f * rotationalInertia * dampingRatio * omega;
        const float stiffness = rotationalInertia * omega * omega;

        const float rawGamma = deltaTime * (dampingCoeff + deltaTime * stiffness);
        angularGamma = rawGamma > 0.0f ? 1.0f / rawGamma : 0.0f;

        const float angleError =
            bodyB->getRotation() - bodyA->getRotation() - referenceAngle;
        angularBias = angleError * deltaTime * stiffness * angularGamma;
        kZZ += angularGamma;
    }
}

void WeldJoint::warmStart(float dtScale)
{
    if (broken)
    {
        accumulatedLinearImpulse = Vector2(0.0f, 0.0f);
        accumulatedAngularImpulse = 0.0f;
        return;
    }

    accumulatedLinearImpulse *= dtScale;
    accumulatedAngularImpulse *= dtScale;

    applyWeldImpulse(
        *bodyA,
        *bodyB,
        cachedArmA,
        cachedArmB,
        accumulatedLinearImpulse,
        accumulatedAngularImpulse
    );
}

void WeldJoint::solveVelocity()
{
    if (broken)
    {
        return;
    }

    const EffectiveMass3x3 k{ kXX, kXY, kYY, kXZ, kYZ, kZZ };

    if (frequencyHz > 0.0f)
    {
        if (k.zz > 0.0f)
        {
            const float cDotAngle =
                bodyB->getAngularVelocity() - bodyA->getAngularVelocity();
            const float angularImpulse =
                -(cDotAngle + angularBias + angularGamma * accumulatedAngularImpulse) /
                k.zz;
            accumulatedAngularImpulse += angularImpulse;

            if (bodyA->getInverseMomentOfInertia() > 0.0f)
            {
                bodyA->setAngularVelocity(
                    bodyA->getAngularVelocity() -
                    angularImpulse * bodyA->getInverseMomentOfInertia()
                );
            }
            if (bodyB->getInverseMomentOfInertia() > 0.0f)
            {
                bodyB->setAngularVelocity(
                    bodyB->getAngularVelocity() +
                    angularImpulse * bodyB->getInverseMomentOfInertia()
                );
            }
        }

        const Vector2 vRel =
            getAnchorVelocity(*bodyB, cachedArmB) -
            getAnchorVelocity(*bodyA, cachedArmA);
        const Vector2 linearImpulse = solve2x2(k, vRel * -1.0f);
        accumulatedLinearImpulse += linearImpulse;

        applyWeldImpulse(
            *bodyA,
            *bodyB,
            cachedArmA,
            cachedArmB,
            linearImpulse,
            0.0f
        );
        return;
    }

    const Vector2 vRel =
        getAnchorVelocity(*bodyB, cachedArmB) -
        getAnchorVelocity(*bodyA, cachedArmA);

    if (k.zz > 0.0f)
    {
        const float wRel =
            bodyB->getAngularVelocity() - bodyA->getAngularVelocity();

        Vector2 linearImpulse;
        float angularImpulse = 0.0f;
        solve3x3(k, vRel * -1.0f, -wRel, linearImpulse, angularImpulse);

        accumulatedLinearImpulse += linearImpulse;
        accumulatedAngularImpulse += angularImpulse;

        applyWeldImpulse(
            *bodyA,
            *bodyB,
            cachedArmA,
            cachedArmB,
            linearImpulse,
            angularImpulse
        );
    }
    else
    {
        const Vector2 linearImpulse = solve2x2(k, vRel * -1.0f);
        accumulatedLinearImpulse += linearImpulse;
        accumulatedAngularImpulse = 0.0f;
        applyWeldImpulse(
            *bodyA,
            *bodyB,
            cachedArmA,
            cachedArmB,
            linearImpulse,
            0.0f
        );
    }
}

void WeldJoint::solvePosition()
{
    if (broken)
    {
        return;
    }

    const Vector2 armA = rotateVector(localAnchorA, bodyA->getRotation());
    const Vector2 armB = rotateVector(localAnchorB, bodyB->getRotation());

    Vector2 posError =
        (bodyB->getPosition() + armB) -
        (bodyA->getPosition() + armA);
    float angleError =
        bodyB->getRotation() - bodyA->getRotation() - referenceAngle;

    constexpr float kLinearSlop = 0.005f;
    constexpr float kAngularSlop = 0.005f;
    constexpr float kMaxLinear = 0.2f;
    constexpr float kMaxAngular = 0.14f;

    const EffectiveMass3x3 k =
        computeEffectiveMass3x3(*bodyA, *bodyB, armA, armB);

    if (frequencyHz > 0.0f || k.zz <= 0.0f)
    {
        const float errMag = posError.magnitude();
        if (errMag <= kLinearSlop)
        {
            return;
        }

        if (errMag > kMaxLinear)
        {
            posError = posError * (kMaxLinear / errMag);
        }

        const Vector2 linearCorrection = solve2x2(k, posError * -1.0f);
        if (bodyA->getInverseMass() > 0.0f)
        {
            bodyA->setPosition(
                bodyA->getPosition() - linearCorrection * bodyA->getInverseMass()
            );
            bodyA->setRotation(
                bodyA->getRotation() -
                armA.cross(linearCorrection) * bodyA->getInverseMomentOfInertia()
            );
        }
        if (bodyB->getInverseMass() > 0.0f)
        {
            bodyB->setPosition(
                bodyB->getPosition() + linearCorrection * bodyB->getInverseMass()
            );
            bodyB->setRotation(
                bodyB->getRotation() +
                armB.cross(linearCorrection) * bodyB->getInverseMomentOfInertia()
            );
        }
        return;
    }

    const float errMag = posError.magnitude();
    if (errMag <= kLinearSlop && std::fabs(angleError) <= kAngularSlop)
    {
        return;
    }

    if (errMag > kMaxLinear)
    {
        posError = posError * (kMaxLinear / errMag);
    }
    angleError = std::clamp(angleError, -kMaxAngular, kMaxAngular);

    Vector2 linearCorrection;
    float angularCorrection = 0.0f;
    solve3x3(k, posError * -1.0f, -angleError, linearCorrection, angularCorrection);

    if (bodyA->getInverseMass() > 0.0f)
    {
        bodyA->setPosition(
            bodyA->getPosition() - linearCorrection * bodyA->getInverseMass()
        );
        bodyA->setRotation(
            bodyA->getRotation() -
            (armA.cross(linearCorrection) + angularCorrection) *
                bodyA->getInverseMomentOfInertia()
        );
    }

    if (bodyB->getInverseMass() > 0.0f)
    {
        bodyB->setPosition(
            bodyB->getPosition() + linearCorrection * bodyB->getInverseMass()
        );
        bodyB->setRotation(
            bodyB->getRotation() +
            (armB.cross(linearCorrection) + angularCorrection) *
                bodyB->getInverseMomentOfInertia()
        );
    }
}

RigidBody* WeldJoint::getBodyA() const { return bodyA; }
RigidBody* WeldJoint::getBodyB() const { return bodyB; }

Vector2 WeldJoint::getWorldAnchorA() const
{
    return bodyA->getPosition() + rotateVector(localAnchorA, bodyA->getRotation());
}

Vector2 WeldJoint::getWorldAnchorB() const
{
    return bodyB->getPosition() + rotateVector(localAnchorB, bodyB->getRotation());
}

float WeldJoint::getReferenceAngle() const { return referenceAngle; }

void WeldJoint::setFrequencyHz(float hz)
{
    if (hz < 0.0f)
    {
        throw std::invalid_argument("WeldJoint frequency cannot be negative");
    }
    frequencyHz = hz;
}

float WeldJoint::getFrequencyHz() const { return frequencyHz; }

void WeldJoint::setDampingRatio(float ratio)
{
    if (ratio < 0.0f)
    {
        throw std::invalid_argument("WeldJoint damping ratio cannot be negative");
    }
    dampingRatio = ratio;
}

float WeldJoint::getDampingRatio() const { return dampingRatio; }

bool WeldJoint::shouldCollideConnected() const { return collideConnected; }

Vector2 WeldJoint::getAccumulatedLinearImpulse() const
{
    return accumulatedLinearImpulse;
}

float WeldJoint::getAccumulatedAngularImpulse() const
{
    return accumulatedAngularImpulse;
}

void WeldJoint::setMaxForce(float force)
{
    if (force < 0.0f)
    {
        throw std::invalid_argument("WeldJoint max force cannot be negative");
    }
    maxForce = force;
}

float WeldJoint::getMaxForce() const { return maxForce; }

void WeldJoint::setMaxTorque(float torque)
{
    if (torque < 0.0f)
    {
        throw std::invalid_argument("WeldJoint max torque cannot be negative");
    }
    maxTorque = torque;
}

float WeldJoint::getMaxTorque() const { return maxTorque; }
void WeldJoint::addExternalImpactImpulse(float impulse)
{
    if (impulse > 0.0f)
    {
        externalImpactImpulse += impulse;
    }
}
bool WeldJoint::isBroken() const { return broken; }

void WeldJoint::breakJoint()
{
    broken = true;
    accumulatedLinearImpulse = Vector2(0.0f, 0.0f);
    accumulatedAngularImpulse = 0.0f;
    externalImpactImpulse = 0.0f;
}

void WeldJoint::resetBroken()
{
    broken = false;
    accumulatedLinearImpulse = Vector2(0.0f, 0.0f);
    accumulatedAngularImpulse = 0.0f;
    externalImpactImpulse = 0.0f;
}

bool WeldJoint::isStickyBond() const
{
    return stickyBond;
}

void WeldJoint::setStickyBond(bool sticky)
{
    stickyBond = sticky;
}

bool WeldJoint::evaluateBreakage(float deltaTime)
{
    if (broken || deltaTime <= 0.0f)
    {
        externalImpactImpulse = 0.0f;
        return false;
    }

    const float reactionForce =
        std::max(accumulatedLinearImpulse.magnitude(), externalImpactImpulse) / deltaTime;
    externalImpactImpulse = 0.0f;
    const float reactionTorque = std::fabs(accumulatedAngularImpulse) / deltaTime;
    if ((maxForce > 0.0f && reactionForce > maxForce) ||
        (maxTorque > 0.0f && reactionTorque > maxTorque))
    {
        broken = true;
        accumulatedLinearImpulse = Vector2(0.0f, 0.0f);
        accumulatedAngularImpulse = 0.0f;
        return true;
    }
    return false;
}
