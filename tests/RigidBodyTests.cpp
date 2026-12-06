
#include <iostream>
#include <cassert>
#include <cmath>

#include "Physics/RigidBody.h"

bool nearlyEqual(float a, float b)
{
    return std::fabs(a - b) < 0.0001f;
}

int main()
{
    // Create a body with mass 2 kg
    RigidBody body(2.0f, Vector2(0.0f, 0.0f));

    // Apply a force of 10 N along the x-axis
    body.applyForce(Vector2(10.0f, 0.0f));

    // Simulate for 1 second
    body.update(1.0f);

    // Acceleration = Force / Mass = 5
    assert(nearlyEqual(body.getAcceleration().x, 5.0f));

    // Velocity = Initial velocity + Acceleration * Time = 5
    assert(nearlyEqual(body.getVelocity().x, 5.0f));

    // Position = Initial position + Updated velocity * Time = 5
    assert(nearlyEqual(body.getPosition().x, 5.0f));

    // Force should be cleared after the update
    body.update(1.0f);

    assert(nearlyEqual(body.getAcceleration().x, 0.0f));
    assert(nearlyEqual(body.getVelocity().x, 5.0f));
    assert(nearlyEqual(body.getPosition().x, 10.0f));

    // Test static body
    RigidBody staticBody(0.0f, Vector2(10.0f, 10.0f));

    staticBody.applyForce(Vector2(100.0f, 100.0f));
    staticBody.update(1.0f);

    assert(nearlyEqual(staticBody.getPosition().x, 10.0f));
    assert(nearlyEqual(staticBody.getPosition().y, 10.0f));

    std::cout << "All RigidBody tests passed!" << std::endl;

    return 0;
}
