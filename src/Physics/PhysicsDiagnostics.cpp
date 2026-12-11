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

float PhysicsDiagnostics::getTotalPotentialEnergy(
    const std::vector<RigidBody>& bodies,
    const Vector2& gravity,
    const Vector2& referencePoint
)
{
    float totalEnergy = 0.0f;

    for (const RigidBody& body : bodies)
    {
        const Vector2 displacement = body.getPosition() - referencePoint;
        totalEnergy += -body.getMass() * gravity.dot(displacement);
    }

    return totalEnergy;
}

float PhysicsDiagnostics::getTotalMechanicalEnergy(
    const std::vector<RigidBody>& bodies,
    const Vector2& gravity,
    const Vector2& referencePoint
)
{
    return getTotalKineticEnergy(bodies) +
        getTotalPotentialEnergy(bodies, gravity, referencePoint);
}

Vector2 PhysicsDiagnostics::getTotalLinearMomentum(
    const std::vector<RigidBody>& bodies
)
{
    Vector2 totalMomentum(0.0f, 0.0f);

    for (const RigidBody& body : bodies)
    {
        totalMomentum += body.getVelocity() * body.getMass();
    }

    return totalMomentum;
}

float PhysicsDiagnostics::getTotalAngularMomentum(
    const std::vector<RigidBody>& bodies,
    const Vector2& referencePoint
)
{
    float totalAngularMomentum = 0.0f;

    for (const RigidBody& body : bodies)
    {
        const Vector2 radius = body.getPosition() - referencePoint;
        const Vector2 linearMomentum = body.getVelocity() * body.getMass();

        const float orbital = radius.cross(linearMomentum);
        const float spin =
            body.getMomentOfInertia() * body.getAngularVelocity();

        totalAngularMomentum += orbital + spin;
    }

    return totalAngularMomentum;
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