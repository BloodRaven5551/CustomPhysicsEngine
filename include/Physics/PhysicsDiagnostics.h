#pragma once

#include <vector>
#include "Physics/RigidBody.h"

class PhysicsDiagnostics
{
public:
    static float getTotalKineticEnergy(
        const std::vector<RigidBody>& bodies
    );

    static float getTotalPotentialEnergy(
        const std::vector<RigidBody>& bodies,
        const Vector2& gravity,
        const Vector2& referencePoint = Vector2(0.0f, 0.0f)
    );

    static float getTotalMechanicalEnergy(
        const std::vector<RigidBody>& bodies,
        const Vector2& gravity,
        const Vector2& referencePoint = Vector2(0.0f, 0.0f)
    );

    static Vector2 getTotalLinearMomentum(
        const std::vector<RigidBody>& bodies
    );

    static float getTotalAngularMomentum(
        const std::vector<RigidBody>& bodies,
        const Vector2& referencePoint = Vector2(0.0f, 0.0f)
    );

    static float getMaximumLinearSpeed(
        const std::vector<RigidBody>& bodies
    );

    static float getMaximumAngularSpeed(
        const std::vector<RigidBody>& bodies
    );
};