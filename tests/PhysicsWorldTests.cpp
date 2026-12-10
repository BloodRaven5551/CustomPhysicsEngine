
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

    world.addBody(&body1);
    world.addBody(&body2);
    world.addBody(&staticBody);

    // Simulate one second
    world.update(1.0f);

    assert(nearlyEqual(body1.getAcceleration().y, 9.8f));
    assert(nearlyEqual(body2.getAcceleration().y, 9.8f));

    assert(nearlyEqual(body1.getVelocity().y, 9.8f));
    assert(nearlyEqual(body2.getVelocity().y, 9.8f));

    assert(nearlyEqual(body1.getPosition().y, 9.8f));
    assert(nearlyEqual(body2.getPosition().y, 9.8f));

    assert(nearlyEqual(staticBody.getPosition().x, 200.0f));
    assert(nearlyEqual(staticBody.getPosition().y, 0.0f));

    // Change gravity and test again
    world.setGravity(Vector2(0.0f, 0.0f));
    world.update(1.0f);

    assert(nearlyEqual(body1.getVelocity().y, 9.8f));

    // Test fixed timestep consistency
    PhysicsWorld worldA;
    PhysicsWorld worldB;

    RigidBody bodyA(1.0f, Vector2(0.0f, 0.0f));
    RigidBody bodyB(1.0f, Vector2(0.0f, 0.0f));

    worldA.addBody(&bodyA);
    worldB.addBody(&bodyB);

    worldA.step(1.0f / 30.0f);

    worldB.step(1.0f / 60.0f);
    worldB.step(1.0f / 60.0f);

    assert(nearlyEqual(
        bodyA.getPosition().y,
        bodyB.getPosition().y
    ));

    assert(nearlyEqual(
        bodyA.getVelocity().y,
        bodyB.getVelocity().y
    ));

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

    collisionWorld.update(0.0f);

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

    // Test 1: Zero rolling resistance
    PhysicsWorld zeroResistanceWorld;

    zeroResistanceWorld.setGravity(Vector2(0.0f, 9.8f));

    RigidBody zeroResistanceBody(
        1.0f,
        Vector2(0.0f, 4.5f),
        0.5f
    );

    zeroResistanceBody.setVelocity(Vector2(5.0f, 0.0f));
    zeroResistanceBody.getMaterial().setRollingResistance(0.0f);
    zeroResistanceBody.getMaterial().setDynamicFriction(0.0f);
    zeroResistanceBody.getMaterial().setStaticFriction(0.0f);

    PlaneCollider zeroResistanceFloor(
        Vector2(0.0f, -1.0f),
        -5.0f,
        0.2f,
        0.1f,
        0.05f
    );

    zeroResistanceWorld.addBody(&zeroResistanceBody);
    zeroResistanceWorld.addPlane(&zeroResistanceFloor);

    zeroResistanceWorld.update(0.1f);

    assert(nearlyEqual(
        zeroResistanceBody.getVelocity().x,
        5.0f
    ));

    // Test 2: Positive rolling resistance
    PhysicsWorld resistanceWorld;

    resistanceWorld.setGravity(Vector2(0.0f, 9.8f));

    RigidBody resistanceBody(
        1.0f,
        Vector2(0.0f, 4.5f),
        0.5f
    );

    resistanceBody.setVelocity(Vector2(5.0f, 0.0f));
    resistanceBody.getMaterial().setRollingResistance(0.5f);
    resistanceBody.getMaterial().setDynamicFriction(0.0f);
    resistanceBody.getMaterial().setStaticFriction(0.0f);

    PlaneCollider resistanceFloor(
        Vector2(0.0f, -1.0f),
        -5.0f,
        0.2f,
        0.1f,
        0.05f
    );

    resistanceWorld.addBody(&resistanceBody);
    resistanceWorld.addPlane(&resistanceFloor);

    resistanceWorld.update(0.1f);

    assert(resistanceBody.getVelocity().x < 5.0f);

    // Test 3: Resistance opposes reverse movement
    PhysicsWorld reverseWorld;

    reverseWorld.setGravity(Vector2(0.0f, 9.8f));

    RigidBody reverseBody(
        1.0f,
        Vector2(0.0f, 4.5f),
        0.5f
    );

    reverseBody.setVelocity(Vector2(-5.0f, 0.0f));
    reverseBody.getMaterial().setRollingResistance(0.5f);
    reverseBody.getMaterial().setDynamicFriction(0.0f);
    reverseBody.getMaterial().setStaticFriction(0.0f);

    PlaneCollider reverseFloor(
        Vector2(0.0f, -1.0f),
        -5.0f,
        0.2f,
        0.1f,
        0.05f
    );

    reverseWorld.addBody(&reverseBody);
    reverseWorld.addPlane(&reverseFloor);

    reverseWorld.update(0.1f);

    assert(reverseBody.getVelocity().x > -5.0f);

    // Test 4: Vertical walls should not generate rolling resistance
    PhysicsWorld wallWorld;

    wallWorld.setGravity(Vector2(0.0f, 0.0f));

    RigidBody wallBody(
        1.0f,
        Vector2(1.5f, 0.0f),
        0.5f
    );

    wallBody.setVelocity(Vector2(1.0f, 0.0f));
    wallBody.getMaterial().setRollingResistance(0.5f);

    PlaneCollider verticalWall(
        Vector2(1.0f, 0.0f),
        1.0f,
        0.2f,
        0.1f,
        0.05f
    );

    wallWorld.addBody(&wallBody);
    wallWorld.addPlane(&verticalWall);

    wallWorld.update(0.1f);

    assert(nearlyEqual(
        wallBody.getVelocity().x,
        1.0f
    ));

    std::cout << "All PhysicsWorld tests passed!" << std::endl;

        // Test 5: Rolling resistance must not reverse horizontal velocity.

    PhysicsWorld stoppingWorld;

    stoppingWorld.setGravity(Vector2(0.0f, 9.8f));

    RigidBody stoppingBody(
        1.0f,
        Vector2(0.0f, 4.5f),
        0.5f
    );

    stoppingBody.setVelocity(Vector2(0.1f, 0.0f));
    stoppingBody.getMaterial().setRollingResistance(10.0f);

    PlaneCollider stoppingFloor(
        Vector2(0.0f, -1.0f),
        -5.0f
    );

    stoppingWorld.addBody(&stoppingBody);
    stoppingWorld.addPlane(&stoppingFloor);

    stoppingWorld.update(0.1f);

    assert(stoppingBody.getVelocity().x >= -0.0001f);

    return 0;
}
