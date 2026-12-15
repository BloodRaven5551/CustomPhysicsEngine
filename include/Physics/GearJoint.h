#pragma once

#include <array>

#include "Math/Vector2.h"
#include "Physics/PrismaticJoint.h"
#include "Physics/RevoluteJoint.h"
#include "Physics/RigidBody.h"

class GearJoint
{
public:
    enum class LinkedType
    {
        Revolute,
        Prismatic
    };

private:
    struct JacobianTerm
    {
        RigidBody* body = nullptr;
        Vector2 linear;
        float angular = 0.0f;
    };

    LinkedType type1;
    LinkedType type2;

    RevoluteJoint* revolute1;
    PrismaticJoint* prismatic1;
    RevoluteJoint* revolute2;
    PrismaticJoint* prismatic2;

    float ratio;
    float constant;
    bool collideConnected;

    float accumulatedImpulse;
    float effectiveMass;
    std::array<JacobianTerm, 4> terms{};
    int termCount;

    float getCoordinate1() const;
    float getCoordinate2() const;
    void buildJacobian(
        std::array<JacobianTerm, 4>& outTerms,
        int& outCount,
        float& outInvMass
    ) const;

public:
    GearJoint(
        RevoluteJoint* joint1,
        RevoluteJoint* joint2,
        float ratio = 1.0f,
        bool collideConnected = true
    );

    GearJoint(
        RevoluteJoint* joint1,
        PrismaticJoint* joint2,
        float ratio = 1.0f,
        bool collideConnected = true
    );

    GearJoint(
        PrismaticJoint* joint1,
        RevoluteJoint* joint2,
        float ratio = 1.0f,
        bool collideConnected = true
    );

    GearJoint(
        PrismaticJoint* joint1,
        PrismaticJoint* joint2,
        float ratio = 1.0f,
        bool collideConnected = true
    );

    void prepare(float deltaTime);
    void warmStart(float dtScale);
    void solveVelocity();
    void solvePosition();

    RigidBody* getBodyA() const;
    RigidBody* getBodyB() const;
    std::array<RigidBody*, 4> getConnectedBodies() const;

    LinkedType getType1() const;
    LinkedType getType2() const;
    const RevoluteJoint* getRevolute1() const;
    const PrismaticJoint* getPrismatic1() const;
    const RevoluteJoint* getRevolute2() const;
    const PrismaticJoint* getPrismatic2() const;
    Vector2 getAnchor1() const;
    Vector2 getAnchor2() const;

    float getRatio() const;
    float getConstant() const;
    float getCurrentError() const;

    bool shouldCollideConnected() const;
    float getAccumulatedImpulse() const;
};
