#include "Physics/PhysicsDiagnostics.h"

#include <cmath>

float PhysicsDiagnostics::getTotalKineticEnergy(
    const std::vector<RigidBody>& bodies
)
{
    float totalEnergy = 0.0f;

    for (const RigidBody& body : bodies)
    {
        Vector2 velocity = body.getVelocity();

        float linearSpeedSquared =
            velocity.x * velocity.x +
            velocity.y * velocity.y;

        float linearEnergy =
            0.5f * body.getMass() * linearSpeedSquared;

        float angularEnergy =
            0.5f * body.getMomentOfInertia() *
            body.getAngularVelocity() *
            body.getAngularVelocity();

        totalEnergy += linearEnergy + angularEnergy;
    }

    return totalEnergy;
}

float PhysicsDiagnostics::getMaximumLinearSpeed(
    const std::vector<RigidBody>& bodies
)
{
    float maximumSpeed = 0.0f;

    for (const RigidBody& body : bodies)
    {
        Vector2 velocity = body.getVelocity();

        float speed = std::sqrt(
            velocity.x * velocity.x +
            velocity.y * velocity.y
        );

        if (speed > maximumSpeed)
        {
            maximumSpeed = speed;
        }
    }

    return maximumSpeed;
}

float PhysicsDiagnostics::getMaximumAngularSpeed(
    const std::vector<RigidBody>& bodies
)
{
    float maximumSpeed = 0.0f;

    for (const RigidBody& body : bodies)
    {
        float speed = std::fabs(body.getAngularVelocity());

        if (speed > maximumSpeed)
        {
            maximumSpeed = speed;
        }
    }

    return maximumSpeed;
}