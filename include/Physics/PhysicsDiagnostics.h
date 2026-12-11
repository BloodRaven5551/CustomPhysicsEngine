#pragma once

#include <vector>
#include "Physics/RigidBody.h"

class PhysicsDiagnostics
{
public:
    static float getTotalKineticEnergy(
        const std::vector<RigidBody>& bodies
    );

    static float getMaximumLinearSpeed(
        const std::vector<RigidBody>& bodies
    );

    static float getMaximumAngularSpeed(
        const std::vector<RigidBody>& bodies
    );
};