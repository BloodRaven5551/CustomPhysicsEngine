
#include <iostream>
#include <cassert>
#include <cmath>

#include "Physics/PhysicsWorld.h"

bool nearlyEqual(float a, float b)
{
    return std::fabs(a - b) < 0.0001f;
}

int main()
{
    PhysicsWorld world;

    // Create bodies with different masses
    RigidBody body1(2.0f, Vector2(0.0f, 0.0f));
    RigidBody body2(5.0f, Vector2(100.0f, 0.0f));

    // Create a static body
    RigidBody staticBody(0.0f, Vector2(200.0f, 0.0f));

    // Add bodies to the world
    world.addBody(&body1);
    world.addBody(&body2);
    world.addBody(&staticBody);

    // Simulate one second
    world.update(1.0f);

    // Both dynamic bodies should experience equal gravity
    assert(nearlyEqual(body1.getAcceleration().y, 9.8f));
    assert(nearlyEqual(body2.getAcceleration().y, 9.8f));

    // Both should have equal downward velocity
    assert(nearlyEqual(body1.getVelocity().y, 9.8f));
    assert(nearlyEqual(body2.getVelocity().y, 9.8f));

    // Both should move downward
    assert(nearlyEqual(body1.getPosition().y, 9.8f));
    assert(nearlyEqual(body2.getPosition().y, 9.8f));

    // Static body should remain stationary
    assert(nearlyEqual(staticBody.getPosition().x, 200.0f));
    assert(nearlyEqual(staticBody.getPosition().y, 0.0f));

    // Change gravity and test again
    world.setGravity(Vector2(0.0f, 0.0f));
    world.update(1.0f);

    // Velocity should remain constant without gravity
    assert(nearlyEqual(body1.getVelocity().y, 9.8f));


    // Test fixed timestep consistency

    PhysicsWorld worldA;
    PhysicsWorld worldB;

    RigidBody bodyA(1.0f, Vector2(0.0f, 0.0f));
    RigidBody bodyB(1.0f, Vector2(0.0f, 0.0f));

    worldA.addBody(&bodyA);
    worldB.addBody(&bodyB);

    // World A receives one large frame
    worldA.step(1.0f / 30.0f);

    // World B receives two smaller frames
    worldB.step(1.0f / 60.0f);
    worldB.step(1.0f / 60.0f);

    // Both should produce equivalent results
    assert(nearlyEqual(
        bodyA.getPosition().y,
        bodyB.getPosition().y
    ));

    assert(nearlyEqual(
        bodyA.getVelocity().y,
        bodyB.getVelocity().y
    ));


    std::cout << "All PhysicsWorld tests passed!" << std::endl;

    // Test automatic collision handling through PhysicsWorld

    PhysicsWorld collisionWorld;

    collisionWorld.setGravity(Vector2(0.0f, 0.0f));

    RigidBody collisionBodyA(
        1.0f,
        Vector2(0.0f, 0.0f),
        1.0f
    );

    RigidBody collisionBodyB(
        1.0f,
        Vector2(1.5f, 0.0f),
        1.0f
    );

    collisionBodyA.setVelocity(Vector2(1.0f, 0.0f));
    collisionBodyB.setVelocity(Vector2(-1.0f, 0.0f));

    collisionWorld.addBody(&collisionBodyA);
    collisionWorld.addBody(&collisionBodyB);

    // Direct update performs one physics step
    collisionWorld.update(0.0f);

    // Bodies should have reacted to the collision
    assert(nearlyEqual(collisionBodyA.getVelocity().x, -0.2f));
    assert(nearlyEqual(collisionBodyB.getVelocity().x, 0.2f));

    // Test automatic circle-plane collision through PhysicsWorld

    PhysicsWorld planeWorld;

    planeWorld.setGravity(Vector2(0.0f, 9.8f));

    RigidBody fallingBody(
        1.0f,
        Vector2(0.0f, 5.5f),
        1.0f
    );

    PlaneCollider floor(
        Vector2(0.0f, -1.0f),
        -5.0f
    );

    planeWorld.addBody(&fallingBody);
    planeWorld.addPlane(&floor);

    planeWorld.update(0.0f);

    assert(fallingBody.getPosition().y < 5.5f);

    return 0;
}
