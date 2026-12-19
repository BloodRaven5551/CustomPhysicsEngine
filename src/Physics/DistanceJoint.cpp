#include "Physics/DistanceJoint.h"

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

DistanceJoint::DistanceJoint(
    RigidBody* bodyA,
    RigidBody* bodyB,
    const Vector2& worldAnchorA,
    const Vector2& worldAnchorB,
    float frequencyHz,
    float dampingRatio,
    bool collideConnected
)
    : bodyA(bodyA),
      bodyB(bodyB),
      localAnchorA(0.0f, 0.0f),
      localAnchorB(0.0f, 0.0f),
      restLength(0.0f),
      frequencyHz(frequencyHz),
      dampingRatio(dampingRatio),
      collideConnected(collideConnected),
      accumulatedImpulse(0.0f),
      gamma(0.0f),
      bias(0.0f),
      effectiveMass(0.0f),
      cachedNormal(1.0f, 0.0f),
      cachedArmA(0.0f, 0.0f),
      cachedArmB(0.0f, 0.0f)
{
    if (bodyA == nullptr || bodyB == nullptr || bodyA == bodyB)
    {
        throw std::invalid_argument(
            "DistanceJoint requires two distinct non-null bodies"
        );
    }

    if (frequencyHz < 0.0f || dampingRatio < 0.0f)
    {
        throw std::invalid_argument(
            "DistanceJoint frequency and damping ratio must be non-negative"
        );
    }

    localAnchorA = rotateVector(
        worldAnchorA - bodyA->getPosition(),
        -bodyA->getRotation()
    );
    localAnchorB = rotateVector(
        worldAnchorB - bodyB->getPosition(),
        -bodyB->getRotation()
    );
    restLength = (worldAnchorB - worldAnchorA).magnitude();
}

void DistanceJoint::prepare(float deltaTime)
{
    externalImpactImpulse = 0.0f;
    if (broken)
    {
        effectiveMass = 0.0f;
        accumulatedImpulse = 0.0f;
        return;
    }

    gamma = 0.0f;
    bias = 0.0f;
    effectiveMass = 0.0f;

    cachedArmA = rotateVector(localAnchorA, bodyA->getRotation());
    cachedArmB = rotateVector(localAnchorB, bodyB->getRotation());

    const Vector2 delta =
        (bodyB->getPosition() + cachedArmB) -
        (bodyA->getPosition() + cachedArmA);

    const float length = delta.magnitude();
    if (length > 1e-6f)
    {
        cachedNormal = delta / length;
    }
    else
    {
        cachedNormal = Vector2(0.0f, 0.0f);
    }

    const float crA = cachedArmA.cross(cachedNormal);
    const float crB = cachedArmB.cross(cachedNormal);

    const float invMassSum =
        bodyA->getInverseMass() + bodyB->getInverseMass() +
        crA * crA * bodyA->getInverseMomentOfInertia() +
        crB * crB * bodyB->getInverseMomentOfInertia();

    if (invMassSum <= 0.0f)
    {
        accumulatedImpulse = 0.0f;
        return;
    }

    if (frequencyHz > 0.0f && deltaTime > 0.0f)
    {
        const float structuralMass = 1.0f / invMassSum;
        const float omega = kTwoPi * frequencyHz;
        const float dampingCoeff = 2.0f * structuralMass * dampingRatio * omega;
        const float springStiffness = structuralMass * omega * omega;

        const float h = deltaTime;
        const float rawGamma = h * (dampingCoeff + h * springStiffness);
        gamma = rawGamma > 0.0f ? 1.0f / rawGamma : 0.0f;

        const float currentError = length - restLength;
        bias = currentError * h * springStiffness * gamma;
        effectiveMass = 1.0f / (invMassSum + gamma);
    }
    else
    {
        effectiveMass = 1.0f / invMassSum;
    }
}

void DistanceJoint::warmStart(float dtScale)
{
    if (broken || effectiveMass <= 0.0f)
    {
        accumulatedImpulse = 0.0f;
        return;
    }

    accumulatedImpulse *= dtScale;
    applyImpulsePair(
        *bodyA,
        *bodyB,
        cachedArmA,
        cachedArmB,
        cachedNormal * accumulatedImpulse
    );
}

void DistanceJoint::solveVelocity()
{
    if (broken || effectiveMass <= 0.0f)
    {
        return;
    }

    const Vector2 vRel =
        getAnchorVelocity(*bodyB, cachedArmB) -
        getAnchorVelocity(*bodyA, cachedArmA);

    const float cDot = cachedNormal.dot(vRel);
    const float impulse =
        -effectiveMass * (cDot + bias + gamma * accumulatedImpulse);

    accumulatedImpulse += impulse;
    applyImpulsePair(
        *bodyA,
        *bodyB,
        cachedArmA,
        cachedArmB,
        cachedNormal * impulse
    );
}

void DistanceJoint::solvePosition()
{
    // Soft springs resolve compliance dynamically via velocity solver.
    if (broken || frequencyHz > 0.0f)
    {
        return;
    }

    const Vector2 armA = rotateVector(localAnchorA, bodyA->getRotation());
    const Vector2 armB = rotateVector(localAnchorB, bodyB->getRotation());

    Vector2 delta =
        (bodyB->getPosition() + armB) -
        (bodyA->getPosition() + armA);

    const float length = delta.magnitude();
    float error = length - restLength;

    if (std::fabs(error) <= 0.005f || length <= 1e-6f)
    {
        return;
    }

    error = std::clamp(error, -0.2f, 0.2f);
    const Vector2 normal = delta / length;

    const float crA = armA.cross(normal);
    const float crB = armB.cross(normal);
    const float invMassSum =
        bodyA->getInverseMass() + bodyB->getInverseMass() +
        crA * crA * bodyA->getInverseMomentOfInertia() +
        crB * crB * bodyB->getInverseMomentOfInertia();

    if (invMassSum <= 0.0f)
    {
        return;
    }

    const float posImpulse = -error / invMassSum;
    const Vector2 correction = normal * posImpulse;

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

RigidBody* DistanceJoint::getBodyA() const { return bodyA; }
RigidBody* DistanceJoint::getBodyB() const { return bodyB; }

Vector2 DistanceJoint::getWorldAnchorA() const
{
    return bodyA->getPosition() + rotateVector(localAnchorA, bodyA->getRotation());
}

Vector2 DistanceJoint::getWorldAnchorB() const
{
    return bodyB->getPosition() + rotateVector(localAnchorB, bodyB->getRotation());
}

void DistanceJoint::setRestLength(float length)
{
    if (length < 0.0f)
    {
        throw std::invalid_argument("DistanceJoint rest length cannot be negative");
    }
    restLength = length;
}

float DistanceJoint::getRestLength() const { return restLength; }

void DistanceJoint::setFrequencyHz(float hz)
{
    if (hz < 0.0f)
    {
        throw std::invalid_argument("DistanceJoint frequency cannot be negative");
    }
    frequencyHz = hz;
}

float DistanceJoint::getFrequencyHz() const { return frequencyHz; }

void DistanceJoint::setDampingRatio(float ratio)
{
    if (ratio < 0.0f)
    {
        throw std::invalid_argument("DistanceJoint damping ratio cannot be negative");
    }
    dampingRatio = ratio;
}

float DistanceJoint::getDampingRatio() const { return dampingRatio; }

bool DistanceJoint::shouldCollideConnected() const { return collideConnected; }
float DistanceJoint::getAccumulatedImpulse() const { return accumulatedImpulse; }

void DistanceJoint::setMaxForce(float force)
{
    if (force < 0.0f)
    {
        throw std::invalid_argument("DistanceJoint max force cannot be negative");
    }
    maxForce = force;
}

float DistanceJoint::getMaxForce() const { return maxForce; }
void DistanceJoint::setCollidable(bool enabled) { collidable = enabled; }
bool DistanceJoint::isCollidable() const { return collidable; }
void DistanceJoint::addExternalImpactImpulse(float impulse)
{
    if (impulse > 0.0f)
    {
        externalImpactImpulse += impulse;
    }
}
bool DistanceJoint::isBroken() const { return broken; }

void DistanceJoint::breakJoint()
{
    broken = true;
    accumulatedImpulse = 0.0f;
    externalImpactImpulse = 0.0f;
}

void DistanceJoint::resetBroken()
{
    broken = false;
    accumulatedImpulse = 0.0f;
    externalImpactImpulse = 0.0f;
}

bool DistanceJoint::evaluateBreakage(float deltaTime)
{
    if (broken || deltaTime <= 0.0f || maxForce <= 0.0f)
    {
        externalImpactImpulse = 0.0f;
        return false;
    }

    const float reactionForce =
        std::max(std::fabs(accumulatedImpulse), externalImpactImpulse) / deltaTime;
    const bool fromExternalImpact = (externalImpactImpulse > std::fabs(accumulatedImpulse));
    externalImpactImpulse = 0.0f;
    if (reactionForce > maxForce)
    {
        // When an elastic spring snaps from axial stretch or compression, deliver a
        // proportional elastic snap recoil to dynamic endpoints before disconnecting.
        if (!fromExternalImpact && frequencyHz > 0.0f)
        {
            const Vector2 armA = rotateVector(localAnchorA, bodyA->getRotation());
            const Vector2 armB = rotateVector(localAnchorB, bodyB->getRotation());
            const Vector2 delta = (bodyB->getPosition() + armB) - (bodyA->getPosition() + armA);
            const float length = delta.magnitude();
            const float strain = length - restLength;
            if (length > 1e-5f && std::fabs(strain) > 0.02f)
            {
                const Vector2 dir = delta / length;
                const float recoilMag = std::min(
                    std::fabs(accumulatedImpulse) * 2.0f + maxForce * 0.02f,
                    maxForce * 0.045f
                );
                // Tension (strain > 0) pulls endpoints inward; compression pushes outward
                const float sign = (strain > 0.0f) ? -1.0f : 1.0f;
                applyImpulsePair(*bodyA, *bodyB, armA, armB, dir * (recoilMag * sign));
            }
        }

        broken = true;
        accumulatedImpulse = 0.0f;
        return true;
    }
    return false;
}
