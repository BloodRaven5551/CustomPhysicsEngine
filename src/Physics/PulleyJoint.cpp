#include "Physics/PulleyJoint.h"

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

    Vector2 getPointVelocity(const RigidBody& body, const Vector2& arm)
    {
        return body.getVelocity() +
            Vector2(-arm.y, arm.x) * body.getAngularVelocity();
    }

    void applyPulleyImpulse(
        RigidBody& body,
        const Vector2& arm,
        const Vector2& impulse
    )
    {
        if (body.getInverseMass() > 0.0f)
        {
            body.setVelocity(
                body.getVelocity() + impulse * body.getInverseMass()
            );
            body.setAngularVelocity(
                body.getAngularVelocity() +
                arm.cross(impulse) * body.getInverseMomentOfInertia()
            );
        }
    }
}

PulleyJoint::PulleyJoint(
    RigidBody* bodyA,
    RigidBody* bodyB,
    const Vector2& groundAnchorA,
    const Vector2& groundAnchorB,
    const Vector2& worldAnchorA,
    const Vector2& worldAnchorB,
    float ratio,
    bool collideConnected
)
    : bodyA(bodyA),
      bodyB(bodyB),
      groundAnchorA(groundAnchorA),
      groundAnchorB(groundAnchorB),
      localAnchorA(0.0f, 0.0f),
      localAnchorB(0.0f, 0.0f),
      lengthA(0.0f),
      lengthB(0.0f),
      ratio(ratio),
      constantLength(0.0f),
      collideConnected(collideConnected),
      accumulatedImpulse(0.0f),
      effectiveMass(0.0f),
      cachedDirA(0.0f, 1.0f),
      cachedDirB(0.0f, 1.0f),
      cachedArmA(0.0f, 0.0f),
      cachedArmB(0.0f, 0.0f)
{
    if (bodyA == nullptr || bodyB == nullptr || bodyA == bodyB)
    {
        throw std::invalid_argument(
            "PulleyJoint requires two distinct non-null bodies"
        );
    }

    if (ratio <= 0.0f)
    {
        throw std::invalid_argument(
            "PulleyJoint ratio must be positive"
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

    lengthA = (worldAnchorA - groundAnchorA).magnitude();
    lengthB = (worldAnchorB - groundAnchorB).magnitude();

    if (lengthA <= 1e-4f || lengthB <= 1e-4f)
    {
        throw std::invalid_argument(
            "PulleyJoint initial rope segments must be non-zero"
        );
    }

    constantLength = lengthA + ratio * lengthB;
}

void PulleyJoint::prepare(float /*deltaTime*/)
{
    cachedArmA = rotateVector(localAnchorA, bodyA->getRotation());
    cachedArmB = rotateVector(localAnchorB, bodyB->getRotation());

    const Vector2 pA = bodyA->getPosition() + cachedArmA;
    const Vector2 pB = bodyB->getPosition() + cachedArmB;

    const Vector2 segA = pA - groundAnchorA;
    const Vector2 segB = pB - groundAnchorB;

    const float distA = segA.magnitude();
    const float distB = segB.magnitude();

    cachedDirA = distA > 1e-6f ? (segA / distA) : Vector2(0.0f, 0.0f);
    cachedDirB = distB > 1e-6f ? (segB / distB) : Vector2(0.0f, 0.0f);

    const float crA = cachedArmA.cross(cachedDirA);
    const float crB = cachedArmB.cross(cachedDirB);

    const float invMassA =
        bodyA->getInverseMass() + crA * crA * bodyA->getInverseMomentOfInertia();
    const float invMassB =
        bodyB->getInverseMass() + crB * crB * bodyB->getInverseMomentOfInertia();

    const float invEffMass = invMassA + ratio * ratio * invMassB;
    effectiveMass = invEffMass > 0.0f ? (1.0f / invEffMass) : 0.0f;

    if (effectiveMass <= 0.0f)
    {
        accumulatedImpulse = 0.0f;
    }
}

void PulleyJoint::warmStart(float dtScale)
{
    if (effectiveMass <= 0.0f)
    {
        return;
    }

    accumulatedImpulse *= dtScale;

    applyPulleyImpulse(*bodyA, cachedArmA, cachedDirA * accumulatedImpulse);
    applyPulleyImpulse(
        *bodyB,
        cachedArmB,
        cachedDirB * (ratio * accumulatedImpulse)
    );
}

void PulleyJoint::solveVelocity()
{
    if (effectiveMass <= 0.0f)
    {
        return;
    }

    const Vector2 velA = getPointVelocity(*bodyA, cachedArmA);
    const Vector2 velB = getPointVelocity(*bodyB, cachedArmB);

    const float cDot =
        cachedDirA.dot(velA) + ratio * cachedDirB.dot(velB);
    const float impulse = -effectiveMass * cDot;
    accumulatedImpulse += impulse;

    applyPulleyImpulse(*bodyA, cachedArmA, cachedDirA * impulse);
    applyPulleyImpulse(*bodyB, cachedArmB, cachedDirB * (ratio * impulse));
}

void PulleyJoint::solvePosition()
{
    const Vector2 armA = rotateVector(localAnchorA, bodyA->getRotation());
    const Vector2 armB = rotateVector(localAnchorB, bodyB->getRotation());

    const Vector2 pA = bodyA->getPosition() + armA;
    const Vector2 pB = bodyB->getPosition() + armB;

    const Vector2 segA = pA - groundAnchorA;
    const Vector2 segB = pB - groundAnchorB;

    const float distA = segA.magnitude();
    const float distB = segB.magnitude();

    const Vector2 dirA = distA > 1e-6f ? (segA / distA) : Vector2(0.0f, 0.0f);
    const Vector2 dirB = distB > 1e-6f ? (segB / distB) : Vector2(0.0f, 0.0f);

    const float error = (distA + ratio * distB) - constantLength;
    constexpr float kLinearSlop = 0.005f;
    if (std::fabs(error) <= kLinearSlop)
    {
        return;
    }

    const float crA = armA.cross(dirA);
    const float crB = armB.cross(dirB);
    const float invMassA =
        bodyA->getInverseMass() + crA * crA * bodyA->getInverseMomentOfInertia();
    const float invMassB =
        bodyB->getInverseMass() + crB * crB * bodyB->getInverseMomentOfInertia();
    const float invEffMass = invMassA + ratio * ratio * invMassB;

    if (invEffMass <= 0.0f)
    {
        return;
    }

    const float impulse = -error / invEffMass;

    if (bodyA->getInverseMass() > 0.0f)
    {
        const Vector2 pImpulseA = dirA * impulse;
        bodyA->setPosition(
            bodyA->getPosition() + pImpulseA * bodyA->getInverseMass()
        );
        bodyA->setRotation(
            bodyA->getRotation() +
            armA.cross(pImpulseA) * bodyA->getInverseMomentOfInertia()
        );
    }

    if (bodyB->getInverseMass() > 0.0f)
    {
        const Vector2 pImpulseB = dirB * (ratio * impulse);
        bodyB->setPosition(
            bodyB->getPosition() + pImpulseB * bodyB->getInverseMass()
        );
        bodyB->setRotation(
            bodyB->getRotation() +
            armB.cross(pImpulseB) * bodyB->getInverseMomentOfInertia()
        );
    }
}

RigidBody* PulleyJoint::getBodyA() const { return bodyA; }
RigidBody* PulleyJoint::getBodyB() const { return bodyB; }

Vector2 PulleyJoint::getGroundAnchorA() const { return groundAnchorA; }
Vector2 PulleyJoint::getGroundAnchorB() const { return groundAnchorB; }

Vector2 PulleyJoint::getWorldAnchorA() const
{
    return bodyA->getPosition() + rotateVector(localAnchorA, bodyA->getRotation());
}

Vector2 PulleyJoint::getWorldAnchorB() const
{
    return bodyB->getPosition() + rotateVector(localAnchorB, bodyB->getRotation());
}

float PulleyJoint::getLengthA() const { return lengthA; }
float PulleyJoint::getLengthB() const { return lengthB; }

float PulleyJoint::getCurrentLengthA() const
{
    return (getWorldAnchorA() - groundAnchorA).magnitude();
}

float PulleyJoint::getCurrentLengthB() const
{
    return (getWorldAnchorB() - groundAnchorB).magnitude();
}

float PulleyJoint::getRatio() const { return ratio; }
float PulleyJoint::getConstantLength() const { return constantLength; }
bool PulleyJoint::shouldCollideConnected() const { return collideConnected; }
float PulleyJoint::getAccumulatedImpulse() const { return accumulatedImpulse; }
