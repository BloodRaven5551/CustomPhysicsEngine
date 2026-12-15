#include "Physics/GearJoint.h"

#include <cmath>
#include <stdexcept>

namespace
{
    void addJacobianContribution(
        std::array<std::pair<RigidBody*, std::pair<Vector2, float>>, 4>& entries,
        int& count,
        RigidBody* body,
        const Vector2& linear,
        float angular
    )
    {
        if (body == nullptr || (body->getInverseMass() == 0.0f &&
                                body->getInverseMomentOfInertia() == 0.0f))
        {
            return;
        }

        for (int i = 0; i < count; ++i)
        {
            if (entries[i].first == body)
            {
                entries[i].second.first += linear;
                entries[i].second.second += angular;
                return;
            }
        }

        entries[count++] = { body, { linear, angular } };
    }

    void appendJointJacobian(
        std::array<std::pair<RigidBody*, std::pair<Vector2, float>>, 4>& entries,
        int& count,
        GearJoint::LinkedType type,
        RevoluteJoint* rev,
        PrismaticJoint* pris,
        float weight
    )
    {
        if (type == GearJoint::LinkedType::Revolute)
        {
            addJacobianContribution(
                entries,
                count,
                rev->getBodyA(),
                Vector2(0.0f, 0.0f),
                -weight
            );
            addJacobianContribution(
                entries,
                count,
                rev->getBodyB(),
                Vector2(0.0f, 0.0f),
                weight
            );
            return;
        }

        const Vector2 axis = pris->getWorldAxis();
        const Vector2 anchorB = pris->getWorldAnchorB();
        const Vector2 armA = anchorB - pris->getBodyA()->getPosition();
        const Vector2 armB = anchorB - pris->getBodyB()->getPosition();

        addJacobianContribution(
            entries,
            count,
            pris->getBodyA(),
            axis * -weight,
            -weight * armA.cross(axis)
        );
        addJacobianContribution(
            entries,
            count,
            pris->getBodyB(),
            axis * weight,
            weight * armB.cross(axis)
        );
    }
}

GearJoint::GearJoint(
    RevoluteJoint* joint1,
    RevoluteJoint* joint2,
    float ratio,
    bool collideConnected
)
    : type1(LinkedType::Revolute),
      type2(LinkedType::Revolute),
      revolute1(joint1),
      prismatic1(nullptr),
      revolute2(joint2),
      prismatic2(nullptr),
      ratio(ratio),
      constant(0.0f),
      collideConnected(collideConnected),
      accumulatedImpulse(0.0f),
      effectiveMass(0.0f),
      termCount(0)
{
    if (joint1 == nullptr || joint2 == nullptr || joint1 == joint2)
    {
        throw std::invalid_argument(
            "GearJoint requires two distinct non-null joints"
        );
    }
    if (std::fabs(ratio) <= 1e-6f)
    {
        throw std::invalid_argument("GearJoint ratio cannot be zero");
    }

    constant = getCoordinate1() + ratio * getCoordinate2();
}

GearJoint::GearJoint(
    RevoluteJoint* joint1,
    PrismaticJoint* joint2,
    float ratio,
    bool collideConnected
)
    : type1(LinkedType::Revolute),
      type2(LinkedType::Prismatic),
      revolute1(joint1),
      prismatic1(nullptr),
      revolute2(nullptr),
      prismatic2(joint2),
      ratio(ratio),
      constant(0.0f),
      collideConnected(collideConnected),
      accumulatedImpulse(0.0f),
      effectiveMass(0.0f),
      termCount(0)
{
    if (joint1 == nullptr || joint2 == nullptr)
    {
        throw std::invalid_argument("GearJoint requires two non-null joints");
    }
    if (std::fabs(ratio) <= 1e-6f)
    {
        throw std::invalid_argument("GearJoint ratio cannot be zero");
    }

    constant = getCoordinate1() + ratio * getCoordinate2();
}

GearJoint::GearJoint(
    PrismaticJoint* joint1,
    RevoluteJoint* joint2,
    float ratio,
    bool collideConnected
)
    : type1(LinkedType::Prismatic),
      type2(LinkedType::Revolute),
      revolute1(nullptr),
      prismatic1(joint1),
      revolute2(joint2),
      prismatic2(nullptr),
      ratio(ratio),
      constant(0.0f),
      collideConnected(collideConnected),
      accumulatedImpulse(0.0f),
      effectiveMass(0.0f),
      termCount(0)
{
    if (joint1 == nullptr || joint2 == nullptr)
    {
        throw std::invalid_argument("GearJoint requires two non-null joints");
    }
    if (std::fabs(ratio) <= 1e-6f)
    {
        throw std::invalid_argument("GearJoint ratio cannot be zero");
    }

    constant = getCoordinate1() + ratio * getCoordinate2();
}

GearJoint::GearJoint(
    PrismaticJoint* joint1,
    PrismaticJoint* joint2,
    float ratio,
    bool collideConnected
)
    : type1(LinkedType::Prismatic),
      type2(LinkedType::Prismatic),
      revolute1(nullptr),
      prismatic1(joint1),
      revolute2(nullptr),
      prismatic2(joint2),
      ratio(ratio),
      constant(0.0f),
      collideConnected(collideConnected),
      accumulatedImpulse(0.0f),
      effectiveMass(0.0f),
      termCount(0)
{
    if (joint1 == nullptr || joint2 == nullptr || joint1 == joint2)
    {
        throw std::invalid_argument(
            "GearJoint requires two distinct non-null joints"
        );
    }
    if (std::fabs(ratio) <= 1e-6f)
    {
        throw std::invalid_argument("GearJoint ratio cannot be zero");
    }

    constant = getCoordinate1() + ratio * getCoordinate2();
}

float GearJoint::getCoordinate1() const
{
    return type1 == LinkedType::Revolute
        ? revolute1->getJointAngle()
        : prismatic1->getJointTranslation();
}

float GearJoint::getCoordinate2() const
{
    return type2 == LinkedType::Revolute
        ? revolute2->getJointAngle()
        : prismatic2->getJointTranslation();
}

void GearJoint::buildJacobian(
    std::array<JacobianTerm, 4>& outTerms,
    int& outCount,
    float& outInvMass
) const
{
    std::array<std::pair<RigidBody*, std::pair<Vector2, float>>, 4> raw{};
    int rawCount = 0;

    appendJointJacobian(raw, rawCount, type1, revolute1, prismatic1, 1.0f);
    appendJointJacobian(raw, rawCount, type2, revolute2, prismatic2, ratio);

    outCount = rawCount;
    outInvMass = 0.0f;

    for (int i = 0; i < rawCount; ++i)
    {
        RigidBody* b = raw[i].first;
        const Vector2& lin = raw[i].second.first;
        const float ang = raw[i].second.second;

        outTerms[i] = JacobianTerm{ b, lin, ang };
        outInvMass +=
            lin.squaredMagnitude() * b->getInverseMass() +
            ang * ang * b->getInverseMomentOfInertia();
    }
}

void GearJoint::prepare(float /*deltaTime*/)
{
    float invMass = 0.0f;
    buildJacobian(terms, termCount, invMass);

    if (invMass > 1e-10f)
    {
        effectiveMass = 1.0f / invMass;
    }
    else
    {
        effectiveMass = 0.0f;
        accumulatedImpulse = 0.0f;
    }
}

void GearJoint::warmStart(float dtScale)
{
    if (effectiveMass <= 0.0f)
    {
        return;
    }

    accumulatedImpulse *= dtScale;

    for (int i = 0; i < termCount; ++i)
    {
        RigidBody* b = terms[i].body;
        b->setVelocity(
            b->getVelocity() +
            terms[i].linear * (accumulatedImpulse * b->getInverseMass())
        );
        b->setAngularVelocity(
            b->getAngularVelocity() +
            terms[i].angular * (accumulatedImpulse * b->getInverseMomentOfInertia())
        );
    }
}

void GearJoint::solveVelocity()
{
    if (effectiveMass <= 0.0f)
    {
        return;
    }

    float cDot = 0.0f;
    for (int i = 0; i < termCount; ++i)
    {
        const RigidBody* b = terms[i].body;
        cDot += terms[i].linear.dot(b->getVelocity()) +
            terms[i].angular * b->getAngularVelocity();
    }

    const float impulse = -effectiveMass * cDot;
    accumulatedImpulse += impulse;

    for (int i = 0; i < termCount; ++i)
    {
        RigidBody* b = terms[i].body;
        b->setVelocity(
            b->getVelocity() +
            terms[i].linear * (impulse * b->getInverseMass())
        );
        b->setAngularVelocity(
            b->getAngularVelocity() +
            terms[i].angular * (impulse * b->getInverseMomentOfInertia())
        );
    }
}

void GearJoint::solvePosition()
{
    const float error = getCurrentError();
    if (std::fabs(error) <= 0.002f)
    {
        return;
    }

    std::array<JacobianTerm, 4> posTerms{};
    int posCount = 0;
    float invMass = 0.0f;
    buildJacobian(posTerms, posCount, invMass);

    if (invMass <= 1e-10f)
    {
        return;
    }

    const float impulse = -error / invMass;

    for (int i = 0; i < posCount; ++i)
    {
        RigidBody* b = posTerms[i].body;
        b->setPosition(
            b->getPosition() +
            posTerms[i].linear * (impulse * b->getInverseMass())
        );
        b->setRotation(
            b->getRotation() +
            posTerms[i].angular * (impulse * b->getInverseMomentOfInertia())
        );
    }
}

RigidBody* GearJoint::getBodyA() const
{
    return type1 == LinkedType::Revolute
        ? revolute1->getBodyB()
        : prismatic1->getBodyB();
}

RigidBody* GearJoint::getBodyB() const
{
    return type2 == LinkedType::Revolute
        ? revolute2->getBodyB()
        : prismatic2->getBodyB();
}

std::array<RigidBody*, 4> GearJoint::getConnectedBodies() const
{
    return {
        type1 == LinkedType::Revolute ? revolute1->getBodyA() : prismatic1->getBodyA(),
        type1 == LinkedType::Revolute ? revolute1->getBodyB() : prismatic1->getBodyB(),
        type2 == LinkedType::Revolute ? revolute2->getBodyA() : prismatic2->getBodyA(),
        type2 == LinkedType::Revolute ? revolute2->getBodyB() : prismatic2->getBodyB()
    };
}

GearJoint::LinkedType GearJoint::getType1() const { return type1; }
GearJoint::LinkedType GearJoint::getType2() const { return type2; }
const RevoluteJoint* GearJoint::getRevolute1() const { return revolute1; }
const PrismaticJoint* GearJoint::getPrismatic1() const { return prismatic1; }
const RevoluteJoint* GearJoint::getRevolute2() const { return revolute2; }
const PrismaticJoint* GearJoint::getPrismatic2() const { return prismatic2; }

Vector2 GearJoint::getAnchor1() const
{
    return type1 == LinkedType::Revolute
        ? revolute1->getWorldAnchorB()
        : prismatic1->getWorldAnchorB();
}

Vector2 GearJoint::getAnchor2() const
{
    return type2 == LinkedType::Revolute
        ? revolute2->getWorldAnchorB()
        : prismatic2->getWorldAnchorB();
}

float GearJoint::getRatio() const { return ratio; }
float GearJoint::getConstant() const { return constant; }

float GearJoint::getCurrentError() const
{
    return (getCoordinate1() + ratio * getCoordinate2()) - constant;
}

bool GearJoint::shouldCollideConnected() const { return collideConnected; }
float GearJoint::getAccumulatedImpulse() const { return accumulatedImpulse; }
