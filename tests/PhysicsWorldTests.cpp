
#include <algorithm>
#include <chrono>
#include <cstdio>
#include <fstream>
#include <iostream>
#include <cassert>
#include <cmath>

#include "Physics/PhysicsAssembler.h"
#include "Physics/PhysicsWorld.h"
#include "Physics/SceneSerializer.h"
#include "Physics/SimulationRecorder.h"
#include "Renderer/VFXSystem.h"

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

    // Test 6: Warm starting improves convergence for a vertical stack
    auto runStack = [](bool warmStarting) -> float
    {
        PhysicsWorld world;
        world.setGravity(Vector2(0.0f, 9.8f));
        world.setSolverIterations(2);
        world.setWarmStarting(warmStarting);

        PlaneCollider floor(Vector2(0.0f, -1.0f), -10.0f, 0.0f, 0.8f, 0.6f);
        world.addPlane(&floor);

        std::vector<RigidBody> stack;
        stack.reserve(4);
        for (int i = 0; i < 4; ++i)
        {
            stack.emplace_back(
                1.0f,
                Vector2(0.0f, 9.5f - static_cast<float>(i)),
                0.5f,
                0.0f
            );
            world.addBody(&stack.back());
        }

        for (int step = 0; step < 120; ++step)
        {
            world.update(1.0f / 60.0f);
        }

        float maxSpeed = 0.0f;
        for (const RigidBody& body : stack)
        {
            maxSpeed = std::max(maxSpeed, body.getVelocity().magnitude());
        }
        return maxSpeed;
    };

    const float warmMaxSpeed = runStack(true);
    const float coldMaxSpeed = runStack(false);

    assert(warmMaxSpeed < coldMaxSpeed);
    assert(warmMaxSpeed < 0.05f);

    // Test 7: Separated contacts are pruned from the cache
    PhysicsWorld pruneWorld;
    pruneWorld.setGravity(Vector2(0.0f, 9.8f));

    RigidBody pruneBody(1.0f, Vector2(0.0f, 4.5f), 0.5f, 0.0f);
    PlaneCollider pruneFloor(Vector2(0.0f, -1.0f), -5.0f, 0.0f);

    pruneWorld.addBody(&pruneBody);
    pruneWorld.addPlane(&pruneFloor);

    for (int step = 0; step < 10; ++step)
    {
        pruneWorld.update(1.0f / 60.0f);
    }

    // Separate the body so the contact breaks and must be pruned.
    pruneBody.setPosition(Vector2(0.0f, 0.0f));
    pruneBody.setVelocity(Vector2(0.0f, 0.0f));
    pruneWorld.update(1.0f / 60.0f);

    // Re-place on the floor with zero gravity and zero velocity:
    // no stale cached upward impulse should be applied.
    pruneWorld.setGravity(Vector2(0.0f, 0.0f));
    pruneBody.setPosition(Vector2(0.0f, 4.5f));
    pruneBody.setVelocity(Vector2(0.0f, 0.0f));
    pruneWorld.update(1.0f / 60.0f);

    assert(nearlyEqual(pruneBody.getVelocity().y, 0.0f));

    // Test 8: Warm starting toggle state
    assert(pruneWorld.isWarmStartingEnabled());
    pruneWorld.setWarmStarting(false);
    assert(!pruneWorld.isWarmStartingEnabled());

    // Test 9: Resting contact on a flat floor stays stable without drift
    {
        PhysicsWorld restWorld;
        restWorld.setGravity(Vector2(0.0f, 9.8f));

        RigidBody body(2.0f, Vector2(0.0f, 4.5f), 0.5f, 0.0f);
        PlaneCollider floor(Vector2(0.0f, -1.0f), -5.0f, 0.0f, 0.8f, 0.6f);

        restWorld.addBody(&body);
        restWorld.addPlane(&floor);

        for (int step = 0; step < 180; ++step)
        {
            restWorld.update(1.0f / 60.0f);
        }

        assert(body.getVelocity().magnitude() < 0.001f);
        assert(std::fabs(body.getAngularVelocity()) < 0.001f);
        assert(std::fabs(body.getPosition().x) < 0.001f);
        assert(std::fabs(body.getPosition().y - 4.5f) < 0.02f);
    }

    // Test 10: Solid disk rolls down a 30-degree incline without slipping
    // Analytical expectation for solid disk: a = (2/3) * g * sin(30) = g / 3
    {
        PhysicsWorld inclineWorld;
        inclineWorld.setGravity(Vector2(0.0f, 9.8f));

        const Vector2 normal(0.5f, -std::sqrt(3.0f) * 0.5f);
        const Vector2 downSlope(-normal.y, normal.x);
        const float radius = 0.5f;

        PlaneCollider incline(normal, 0.0f, 0.0f, 0.8f, 0.6f);
        RigidBody disk(1.0f, normal * radius, radius, 0.0f);
        disk.getMaterial().setStaticFriction(0.8f);
        disk.getMaterial().setDynamicFriction(0.6f);

        inclineWorld.addPlane(&incline);
        inclineWorld.addBody(&disk);

        for (int step = 0; step < 60; ++step)
        {
            inclineWorld.update(1.0f / 60.0f);
        }

        const float slopeSpeed = disk.getVelocity().dot(downSlope);
        const float normalSpeed = disk.getVelocity().dot(normal);
        const float expectedSlopeSpeed = (2.0f / 3.0f) * 9.8f * 0.5f * 1.0f;
        const float signedDist = disk.getPosition().dot(normal);
        const float contactSlipSpeed =
            slopeSpeed - disk.getAngularVelocity() * signedDist;

        assert(std::fabs(normalSpeed) < 0.05f);
        assert(std::fabs(slopeSpeed - expectedSlopeSpeed) < 0.1f);
        assert(disk.getAngularVelocity() > 0.0f);
        assert(std::fabs(contactSlipSpeed) < 0.05f);
    }

    // Test 11: Low-friction disk slips on a 30-degree incline
    // mu_s = 0.05 < (1/3)*tan(30) ~ 0.192 -> accelerates faster and slips
    {
        PhysicsWorld slipWorld;
        slipWorld.setGravity(Vector2(0.0f, 9.8f));

        const Vector2 normal(0.5f, -std::sqrt(3.0f) * 0.5f);
        const Vector2 downSlope(-normal.y, normal.x);
        const float radius = 0.5f;

        PlaneCollider slickIncline(normal, 0.0f, 0.0f, 0.05f, 0.05f);
        RigidBody disk(1.0f, normal * radius, radius, 0.0f);
        disk.getMaterial().setDynamicFriction(0.05f);
        disk.getMaterial().setStaticFriction(0.05f);

        slipWorld.addPlane(&slickIncline);
        slipWorld.addBody(&disk);

        for (int step = 0; step < 60; ++step)
        {
            slipWorld.update(1.0f / 60.0f);
        }

        const float slopeSpeed = disk.getVelocity().dot(downSlope);
        const float expectedSlidingSpeed =
            9.8f * (0.5f - 0.05f * std::sqrt(3.0f) * 0.5f) * 1.0f;
        const float slipSpeed = slopeSpeed - disk.getAngularVelocity() * radius;

        assert(std::fabs(slopeSpeed - expectedSlidingSpeed) < 0.1f);
        assert(slipSpeed > 0.5f);
    }

    // Test 12: Simultaneous inelastic line collision shares momentum equally
    {
        PhysicsWorld lineWorld;
        lineWorld.setGravity(Vector2(0.0f, 0.0f));
        lineWorld.setSolverIterations(20);

        RigidBody b0(1.0f, Vector2(-1.0f, 0.0f), 0.5f, 0.0f);
        RigidBody b1(1.0f, Vector2(0.0f, 0.0f), 0.5f, 0.0f);
        RigidBody b2(1.0f, Vector2(1.0f, 0.0f), 0.5f, 0.0f);

        b0.getMaterial().setDynamicFriction(0.0f);
        b0.getMaterial().setStaticFriction(0.0f);
        b1.getMaterial().setDynamicFriction(0.0f);
        b1.getMaterial().setStaticFriction(0.0f);
        b2.getMaterial().setDynamicFriction(0.0f);
        b2.getMaterial().setStaticFriction(0.0f);

        b0.setVelocity(Vector2(3.0f, 0.0f));

        lineWorld.addBody(&b0);
        lineWorld.addBody(&b1);
        lineWorld.addBody(&b2);

        lineWorld.update(1.0f / 60.0f);

        const float totalMomentumX =
            b0.getMass() * b0.getVelocity().x +
            b1.getMass() * b1.getVelocity().x +
            b2.getMass() * b2.getVelocity().x;

        assert(nearlyEqual(totalMomentumX, 3.0f));
        assert(std::fabs(b0.getVelocity().x - 1.0f) < 0.01f);
        assert(std::fabs(b1.getVelocity().x - 1.0f) < 0.01f);
        assert(std::fabs(b2.getVelocity().x - 1.0f) < 0.01f);
    }

    // Test 13: Symmetric simultaneous elastic collision preserves symmetry
    {
        PhysicsWorld symWorld;
        symWorld.setGravity(Vector2(0.0f, 0.0f));
        symWorld.setSolverIterations(20);

        RigidBody left(1.0f, Vector2(-1.0f, 0.0f), 0.5f, 1.0f);
        RigidBody center(1.0f, Vector2(0.0f, 0.0f), 0.5f, 1.0f);
        RigidBody right(1.0f, Vector2(1.0f, 0.0f), 0.5f, 1.0f);

        left.getMaterial().setDynamicFriction(0.0f);
        left.getMaterial().setStaticFriction(0.0f);
        center.getMaterial().setDynamicFriction(0.0f);
        center.getMaterial().setStaticFriction(0.0f);
        right.getMaterial().setDynamicFriction(0.0f);
        right.getMaterial().setStaticFriction(0.0f);

        left.setVelocity(Vector2(2.0f, 0.0f));
        right.setVelocity(Vector2(-2.0f, 0.0f));

        symWorld.addBody(&left);
        symWorld.addBody(&center);
        symWorld.addBody(&right);

        symWorld.update(1.0f / 60.0f);

        assert(std::fabs(left.getVelocity().x + 2.0f) < 0.01f);
        assert(std::fabs(center.getVelocity().x) < 0.01f);
        assert(std::fabs(right.getVelocity().x - 2.0f) < 0.01f);
    }

    // Test 14: StepStats tracks contacts, warm-started count, and penetration
    {
        PhysicsWorld statsWorld;
        statsWorld.setGravity(Vector2(0.0f, 0.0f));
        statsWorld.setSolverIterations(7);

        RigidBody bodyA(1.0f, Vector2(0.0f, 0.0f), 0.5f, 0.0f);
        RigidBody bodyB(1.0f, Vector2(0.9f, 0.0f), 0.5f, 0.0f);
        RigidBody bodyC(1.0f, Vector2(1.7f, 0.0f), 0.5f, 0.0f);

        statsWorld.addBody(&bodyA);
        statsWorld.addBody(&bodyB);
        statsWorld.addBody(&bodyC);

        // Step 1: penetrations are 0.1 (A-B) and 0.2 (B-C), no cached contacts yet.
        statsWorld.update(1.0f / 60.0f);
        const PhysicsWorld::StepStats& firstStats = statsWorld.getLastStepStats();

        assert(firstStats.activeContactCount == 2);
        assert(firstStats.warmStartedContactCount == 0);
        assert(nearlyEqual(firstStats.maxPenetration, 0.2f));
        assert(nearlyEqual(firstStats.averagePenetration, 0.15f));
        assert(nearlyEqual(firstStats.lastTimeStep, 1.0f / 60.0f));
        assert(firstStats.solverIterationsUsed == 7);

        // Step 2: both contacts persist and should be warm-started.
        statsWorld.update(1.0f / 60.0f);
        const PhysicsWorld::StepStats& secondStats = statsWorld.getLastStepStats();

        assert(secondStats.activeContactCount == 2);
        assert(secondStats.warmStartedContactCount == 2);

        // Separate all bodies -> contact metrics reset to zero.
        bodyA.setPosition(Vector2(-10.0f, 0.0f));
        bodyB.setPosition(Vector2(0.0f, 0.0f));
        bodyC.setPosition(Vector2(10.0f, 0.0f));

        statsWorld.update(1.0f / 60.0f);
        const PhysicsWorld::StepStats& emptyStats = statsWorld.getLastStepStats();

        assert(emptyStats.activeContactCount == 0);
        assert(emptyStats.warmStartedContactCount == 0);
        assert(nearlyEqual(emptyStats.maxPenetration, 0.0f));
        assert(nearlyEqual(emptyStats.averagePenetration, 0.0f));
    }

    // Test 15: Vertical stack of AABB boxes settles without drifting
    {
        PhysicsWorld boxStackWorld;
        boxStackWorld.setGravity(Vector2(0.0f, 9.8f));

        PlaneCollider floor(Vector2(0.0f, -1.0f), -10.0f, 0.0f, 0.8f, 0.6f);
        boxStackWorld.addPlane(&floor);

        std::vector<RigidBody> boxes;
        boxes.reserve(3);
        const AABBCollider boxShape(0.5f, 0.5f);
        for (int i = 0; i < 3; ++i)
        {
            boxes.emplace_back(
                1.0f,
                Vector2(0.0f, 9.5f - static_cast<float>(i)),
                boxShape,
                0.0f
            );
            boxStackWorld.addBody(&boxes.back());
        }

        for (int step = 0; step < 180; ++step)
        {
            boxStackWorld.update(1.0f / 60.0f);
        }

        for (const RigidBody& box : boxes)
        {
            assert(box.getVelocity().magnitude() < 0.005f);
            assert(std::fabs(box.getPosition().x) < 0.001f);
        }
        assert(boxes[2].getPosition().y < boxes[1].getPosition().y);
        assert(boxes[1].getPosition().y < boxes[0].getPosition().y);
        assert(boxStackWorld.getLastStepStats().maxPenetration < 0.03f);
    }

    // Test 16: AABB stays motionless on a 30-degree incline when mu_s > tan(30)
    // and slides with a = g*(sin(30) - mu_d*cos(30)) when mu_s < tan(30)
    {
        const Vector2 normal(0.5f, -std::sqrt(3.0f) * 0.5f);
        const Vector2 downSlope(-normal.y, normal.x);
        const AABBCollider boxShape(0.5f, 0.5f);
        const float effectiveRadius =
            boxShape.getHalfWidth() * std::fabs(normal.x) +
            boxShape.getHalfHeight() * std::fabs(normal.y);

        // Static hold: mu_s = 0.8 > tan(30) ~ 0.577
        PhysicsWorld holdWorld;
        holdWorld.setGravity(Vector2(0.0f, 9.8f));
        PlaneCollider roughIncline(normal, 0.0f, 0.0f, 0.8f, 0.6f);
        RigidBody holdBox(1.0f, normal * effectiveRadius, boxShape, 0.0f);
        holdBox.getMaterial().setStaticFriction(0.8f);
        holdBox.getMaterial().setDynamicFriction(0.6f);
        holdWorld.addPlane(&roughIncline);
        holdWorld.addBody(&holdBox);

        for (int step = 0; step < 120; ++step)
        {
            holdWorld.update(1.0f / 60.0f);
        }
        assert(holdBox.getVelocity().magnitude() < 0.01f);

        // Sliding: mu_s = mu_d = 0.2 < tan(30)
        PhysicsWorld slideWorld;
        slideWorld.setGravity(Vector2(0.0f, 9.8f));
        PlaneCollider slickIncline(normal, 0.0f, 0.0f, 0.2f, 0.2f);
        RigidBody slideBox(1.0f, normal * effectiveRadius, boxShape, 0.0f);
        slideBox.getMaterial().setDynamicFriction(0.2f);
        slideBox.getMaterial().setStaticFriction(0.2f);
        slideWorld.addPlane(&slickIncline);
        slideWorld.addBody(&slideBox);

        for (int step = 0; step < 60; ++step)
        {
            slideWorld.update(1.0f / 60.0f);
        }

        const float slopeSpeed = slideBox.getVelocity().dot(downSlope);
        const float expectedSpeed =
            9.8f * (0.5f - 0.2f * std::sqrt(3.0f) * 0.5f) * 1.0f;
        assert(std::fabs(slopeSpeed - expectedSpeed) < 0.1f);
    }

    // Test 17: Circle collides with static AABB platform and dynamic AABB
    {
        PhysicsWorld mixedWorld;
        mixedWorld.setGravity(Vector2(0.0f, 0.0f));

        RigidBody platform(
            0.0f,
            Vector2(0.0f, 5.0f),
            AABBCollider(2.0f, 0.5f),
            0.5f
        );
        RigidBody ball(1.0f, Vector2(0.0f, 4.1f), 0.5f, 0.5f);
        ball.setVelocity(Vector2(0.0f, 4.0f));

        mixedWorld.addBody(&platform);
        mixedWorld.addBody(&ball);

        mixedWorld.update(1.0f / 60.0f);

        assert(ball.getVelocity().y < 0.0f);
        assert(nearlyEqual(platform.getPosition().y, 5.0f));
        assert(nearlyEqual(platform.getVelocity().y, 0.0f));

        // Dynamic Circle-AABB momentum conservation
        PhysicsWorld dynamicMixedWorld;
        dynamicMixedWorld.setGravity(Vector2(0.0f, 0.0f));

        RigidBody dynBall(1.0f, Vector2(0.0f, 0.0f), 0.5f, 0.4f);
        RigidBody dynBox(2.0f, Vector2(1.2f, 0.3f), AABBCollider(0.8f, 0.8f), 0.4f);
        dynBall.setVelocity(Vector2(3.0f, 0.0f));
        dynBox.setVelocity(Vector2(-1.0f, 0.0f));

        dynamicMixedWorld.addBody(&dynBall);
        dynamicMixedWorld.addBody(&dynBox);

        const float initialPx =
            dynBall.getMass() * dynBall.getVelocity().x +
            dynBox.getMass() * dynBox.getVelocity().x;

        dynamicMixedWorld.update(1.0f / 60.0f);

        const float finalPx =
            dynBall.getMass() * dynBall.getVelocity().x +
            dynBox.getMass() * dynBox.getVelocity().x;

        assert(nearlyEqual(finalPx, initialPx));
        assert(dynBall.getVelocity().x < 3.0f);
        assert(dynBox.getVelocity().x > -1.0f);
    }

    // Test 18: Iterative position correction reduces stack penetration vs 1 pass
    {
        auto runTallBoxStack = [](int posIterations) -> float
        {
            PhysicsWorld world;
            world.setGravity(Vector2(0.0f, 9.8f));
            world.setPositionIterations(posIterations);
            world.setSleepingEnabled(false);

            PlaneCollider floor(Vector2(0.0f, -1.0f), -10.0f, 0.0f, 0.8f, 0.6f);
            world.addPlane(&floor);

            std::vector<RigidBody> boxes;
            boxes.reserve(6);
            const AABBCollider boxShape(0.5f, 0.5f);
            // Start with compressed pairwise overlap (0.10 m) so position passes are exercised.
            for (int i = 0; i < 6; ++i)
            {
                boxes.emplace_back(
                    1.0f,
                    Vector2(0.0f, 9.58f - static_cast<float>(i) * 0.90f),
                    boxShape,
                    0.0f
                );
                world.addBody(&boxes.back());
            }

            for (int step = 0; step < 12; ++step)
            {
                world.update(1.0f / 60.0f);
            }

            return world.getLastStepStats().maxPenetration;
        };

        const float singlePassPen = runTallBoxStack(1);
        const float multiPassPen = runTallBoxStack(4);
        const float eightPassPen = runTallBoxStack(8);

        assert(multiPassPen < singlePassPen);
        assert(eightPassPen < multiPassPen);
        assert(eightPassPen < 0.02f);
    }

    // Test 19: Broad-phase culls distant pairs in PhysicsWorld
    {
        PhysicsWorld spreadWorld;
        spreadWorld.setGravity(Vector2(0.0f, 0.0f));

        std::vector<RigidBody> bodies;
        bodies.reserve(10);
        for (int i = 0; i < 10; ++i)
        {
            bodies.emplace_back(
                1.0f,
                Vector2(static_cast<float>(i) * 5.0f, 0.0f),
                0.5f
            );
            spreadWorld.addBody(&bodies.back());
        }

        spreadWorld.update(1.0f / 60.0f);
        // 10*9/2 = 45 brute-force pairs; spaced 5 m apart -> 0 candidate pairs
        assert(spreadWorld.getLastStepStats().broadPhasePairCount == 0);
        assert(spreadWorld.getLastStepStats().activeContactCount == 0);
    }

    // Test 20: 100-body mixed Circle + AABB multi-cluster stress test
    {
        PhysicsWorld stressWorld;
        stressWorld.setGravity(Vector2(0.0f, 9.8f));
        stressWorld.setSleepingEnabled(false);

        PlaneCollider floor(Vector2(0.0f, -1.0f), -20.0f, 0.1f, 0.8f, 0.6f);
        PlaneCollider leftWall(Vector2(1.0f, 0.0f), -5.0f, 0.1f, 0.8f, 0.6f);
        PlaneCollider rightWall(Vector2(-1.0f, 0.0f), -105.0f, 0.1f, 0.8f, 0.6f);

        stressWorld.addPlane(&floor);
        stressWorld.addPlane(&leftWall);
        stressWorld.addPlane(&rightWall);

        std::vector<RigidBody> bodies;
        bodies.reserve(100);

        const AABBCollider shelfShape(2.5f, 0.3f);
        const AABBCollider crateShape(0.4f, 0.4f);

        for (int cluster = 0; cluster < 10; ++cluster)
        {
            const float cx = 5.0f + static_cast<float>(cluster) * 10.0f;

            // 1 static shelf
            bodies.emplace_back(0.0f, Vector2(cx, 15.0f), shelfShape, 0.2f);

            // 4 stacked crates on the shelf
            for (int box = 0; box < 4; ++box)
            {
                bodies.emplace_back(
                    1.0f,
                    Vector2(cx - 0.8f, 14.3f - static_cast<float>(box) * 0.85f),
                    crateShape,
                    0.1f
                );
                bodies.back().getMaterial().setStaticFriction(0.8f);
                bodies.back().getMaterial().setDynamicFriction(0.6f);
            }

            // 5 circles dropping onto the shelf and floor
            for (int ball = 0; ball < 5; ++ball)
            {
                const float offsetX = (ball < 3)
                    ? (0.6f + 0.75f * static_cast<float>(ball))
                    : (3.2f + 0.8f * static_cast<float>(ball - 3));
                const float startY = (ball < 3) ? 13.5f : 18.0f;
                bodies.emplace_back(1.0f, Vector2(cx + offsetX, startY), 0.35f, 0.2f);
                bodies.back().getMaterial().setStaticFriction(0.7f);
                bodies.back().getMaterial().setDynamicFriction(0.5f);
                bodies.back().getMaterial().setRollingResistance(0.05f);
            }
        }

        for (RigidBody& body : bodies)
        {
            stressWorld.addBody(&body);
        }

        const auto start = std::chrono::steady_clock::now();
        for (int step = 0; step < 180; ++step)
        {
            stressWorld.update(1.0f / 60.0f);
        }
        const auto end = std::chrono::steady_clock::now();
        const double elapsedMs =
            std::chrono::duration<double, std::milli>(end - start).count();

        const PhysicsWorld::StepStats& stats = stressWorld.getLastStepStats();

        std::cout << "[100-body stress test] 180 steps in " << elapsedMs << " ms | "
                  << "BroadPhase pairs: " << stats.broadPhasePairCount << "/4950 | "
                  << "Active contacts: " << stats.activeContactCount
                  << " (Warm-started: " << stats.warmStartedContactCount << ") | "
                  << "Max pen: " << stats.maxPenetration << " m\n";

        for (const RigidBody& body : bodies)
        {
            assert(std::isfinite(body.getPosition().x));
            assert(std::isfinite(body.getPosition().y));
            assert(std::isfinite(body.getVelocity().x));
            assert(std::isfinite(body.getVelocity().y));
        }

        assert(stats.broadPhasePairCount < 250);
        assert(stats.activeContactCount > 50);
        assert(stats.maxPenetration < 0.025f);
    }

    // Test 21: Elastic/restitution stack does not trigger spurious warm-start bounce
    {
        PhysicsWorld stackWorld;
        stackWorld.setGravity(Vector2(0.0f, 9.8f));

        RigidBody shelf(0.0f, Vector2(5.5f, 7.8f), AABBCollider(2.4f, 0.35f), 0.3f);
        stackWorld.addBody(&shelf);

        std::vector<RigidBody> crates;
        crates.reserve(3);
        const AABBCollider crateShape(0.6f, 0.5f);
        for (int i = 0; i < 3; ++i)
        {
            crates.emplace_back(
                1.5f,
                Vector2(5.0f, 6.95f - static_cast<float>(i) * 1.0f),
                crateShape,
                0.2f
            );
            stackWorld.addBody(&crates.back());
        }

        for (int step = 0; step < 180; ++step)
        {
            stackWorld.update(1.0f / 60.0f);
        }

        for (const RigidBody& crate : crates)
        {
            assert(crate.getVelocity().magnitude() < 0.001f);
        }
    }

    // Test 22: Tilted dynamic OBB tips back toward flat equilibrium on a floor
    {
        PhysicsWorld tipWorld;
        tipWorld.setGravity(Vector2(0.0f, 9.8f));

        PlaneCollider floor(Vector2(0.0f, -1.0f), -10.0f, 0.1f, 0.8f, 0.6f);
        tipWorld.addPlane(&floor);

        // Tilted +0.35 rad (~20 deg) above the floor; should rotate back toward 0 rad.
        RigidBody box(
            2.0f,
            Vector2(0.0f, 9.2f),
            OBBCollider(0.8f, 0.4f),
            0.35f,
            0.1f
        );
        box.getMaterial().setStaticFriction(0.8f);
        box.getMaterial().setDynamicFriction(0.6f);
        box.setAngularDamping(0.5f);
        tipWorld.addBody(&box);

        for (int step = 0; step < 240; ++step)
        {
            tipWorld.update(1.0f / 60.0f);
        }

        assert(std::fabs(box.getRotation()) < 0.08f);
        assert(box.getPosition().y < 10.0f);
    }

    // Test 23: Off-center Circle-OBB collision imparts spin and conserves P & L
    {
        PhysicsWorld spinWorld;
        spinWorld.setGravity(Vector2(0.0f, 0.0f));

        RigidBody box(
            2.0f,
            Vector2(0.0f, 0.0f),
            OBBCollider(1.0f, 0.5f),
            0.0f,
            0.6f
        );
        // Place ball just above the right corner so penetration < slop
        RigidBody ball(1.0f, Vector2(0.85f, -0.905f), 0.4f, 0.6f);
        ball.setVelocity(Vector2(0.0f, 2.0f));

        spinWorld.addBody(&box);
        spinWorld.addBody(&ball);

        const Vector2 initialP =
            box.getVelocity() * box.getMass() +
            ball.getVelocity() * ball.getMass();
        const float initialL =
            box.getPosition().cross(box.getVelocity() * box.getMass()) +
            box.getMomentOfInertia() * box.getAngularVelocity() +
            ball.getPosition().cross(ball.getVelocity() * ball.getMass()) +
            ball.getMomentOfInertia() * ball.getAngularVelocity();

        for (int step = 0; step < 2; ++step)
        {
            spinWorld.update(1.0f / 240.0f);
        }

        const Vector2 finalP =
            box.getVelocity() * box.getMass() +
            ball.getVelocity() * ball.getMass();
        const float finalL =
            box.getPosition().cross(box.getVelocity() * box.getMass()) +
            box.getMomentOfInertia() * box.getAngularVelocity() +
            ball.getPosition().cross(ball.getVelocity() * ball.getMass()) +
            ball.getMomentOfInertia() * ball.getAngularVelocity();

        assert(box.getAngularVelocity() > 0.1f);
        assert(nearlyEqual(finalP.x, initialP.x));
        assert(nearlyEqual(finalP.y, initialP.y));
        assert(nearlyEqual(finalL, initialL));
    }

    // Test 24: Circle rolls down a static tilted OBB ramp
    {
        PhysicsWorld rampWorld;
        rampWorld.setGravity(Vector2(0.0f, 9.8f));

        const float angle = 0.4f; // ~23 degrees
        const Vector2 rampNormal = OBBCollider::getAxisY(angle) * -1.0f;
        const Vector2 downRamp = OBBCollider::getAxisX(angle);

        RigidBody ramp(
            0.0f,
            Vector2(0.0f, 5.0f),
            OBBCollider(3.0f, 0.25f),
            angle,
            0.0f
        );
        ramp.getMaterial().setStaticFriction(0.8f);
        ramp.getMaterial().setDynamicFriction(0.6f);

        const float ballRadius = 0.4f;
        const Vector2 startPos =
            ramp.getPosition() - downRamp * 1.5f +
            rampNormal * (0.25f + ballRadius);
        RigidBody ball(1.0f, startPos, ballRadius, 0.0f);
        ball.getMaterial().setStaticFriction(0.8f);
        ball.getMaterial().setDynamicFriction(0.6f);

        rampWorld.addBody(&ramp);
        rampWorld.addBody(&ball);

        for (int step = 0; step < 60; ++step)
        {
            rampWorld.update(1.0f / 60.0f);
        }

        const float rampSpeed = ball.getVelocity().dot(downRamp);
        const float expectedRollingSpeed =
            (2.0f / 3.0f) * 9.8f * std::sin(angle) * 1.0f;

        assert(rampSpeed > 1.5f);
        assert(std::fabs(rampSpeed - expectedRollingSpeed) < 0.2f);
        assert(ball.getAngularVelocity() > 3.0f);
    }

    // Test 25: Flat OBB resting on floor and on AABB settles with zero rocking
    {
        PhysicsWorld restOBBWorld;
        restOBBWorld.setGravity(Vector2(0.0f, 9.8f));

        PlaneCollider floor(Vector2(0.0f, -1.0f), -10.0f, 0.1f, 0.8f, 0.6f);
        restOBBWorld.addPlane(&floor);

        RigidBody baseCrate(1.5f, Vector2(0.0f, 9.5f), AABBCollider(0.6f, 0.5f), 0.1f);
        baseCrate.getMaterial().setStaticFriction(0.8f);
        baseCrate.getMaterial().setDynamicFriction(0.6f);

        // Start slightly tilted (0.05 rad) on top of the AABB crate
        RigidBody topOBB(1.2f, Vector2(0.0f, 8.6f), OBBCollider(0.65f, 0.35f), 0.05f, 0.1f);
        topOBB.getMaterial().setStaticFriction(0.8f);
        topOBB.getMaterial().setDynamicFriction(0.6f);
        topOBB.setAngularDamping(0.3f);

        restOBBWorld.addBody(&baseCrate);
        restOBBWorld.addBody(&topOBB);

        for (int step = 0; step < 240; ++step)
        {
            restOBBWorld.update(1.0f / 60.0f);
        }

        assert(topOBB.getVelocity().magnitude() < 0.001f);
        assert(std::fabs(topOBB.getAngularVelocity()) < 0.001f);
        assert(std::fabs(topOBB.getRotation()) < 0.02f);
    }

    // Test 26: Settled stack goes to sleep and wakes on impact or support removal
    {
        PhysicsWorld sleepWorld;
        sleepWorld.setGravity(Vector2(0.0f, 9.8f));
        assert(sleepWorld.isSleepingEnabled());

        PlaneCollider floor(Vector2(0.0f, -1.0f), -10.0f, 0.0f, 0.8f, 0.6f);
        sleepWorld.addPlane(&floor);

        std::vector<RigidBody> stack;
        stack.reserve(3);
        const AABBCollider crateShape(0.5f, 0.5f);
        for (int i = 0; i < 3; ++i)
        {
            stack.emplace_back(
                1.0f,
                Vector2(0.0f, 9.5f - static_cast<float>(i)),
                crateShape,
                0.0f
            );
            sleepWorld.addBody(&stack.back());
        }

        // Simulate 2.0 s -> all 3 crates settle and fall asleep
        for (int step = 0; step < 120; ++step)
        {
            sleepWorld.update(1.0f / 60.0f);
        }

        for (const RigidBody& crate : stack)
        {
            assert(!crate.isAwake());
            assert(nearlyEqual(crate.getVelocity().magnitude(), 0.0f));
        }
        assert(sleepWorld.getLastStepStats().sleepingBodyCount == 3);
        assert(sleepWorld.getLastStepStats().activeContactCount == 0);

        // Impact on bottom crate wakes the entire sleeping stack
        RigidBody striker(2.0f, Vector2(-0.95f, 9.5f), 0.4f, 0.5f);
        striker.setVelocity(Vector2(6.0f, 0.0f));
        sleepWorld.addBody(&striker);

        // Step 1 advances striker into contact; step 2 detects impact and wakes the stack
        for (int step = 0; step < 2; ++step)
        {
            sleepWorld.update(1.0f / 60.0f);
        }

        for (const RigidBody& crate : stack)
        {
            assert(crate.isAwake());
        }
        assert(sleepWorld.getLastStepStats().sleepingBodyCount == 0);

        // Support-removal check: pull bottom crate out after re-sleeping
        PhysicsWorld pullWorld;
        pullWorld.setGravity(Vector2(0.0f, 9.8f));
        pullWorld.addPlane(&floor);

        RigidBody bottom(1.0f, Vector2(0.0f, 9.5f), crateShape, 0.0f);
        RigidBody top(1.0f, Vector2(0.0f, 8.5f), crateShape, 0.0f);
        pullWorld.addBody(&bottom);
        pullWorld.addBody(&top);

        for (int step = 0; step < 90; ++step)
        {
            pullWorld.update(1.0f / 60.0f);
        }
        assert(!bottom.isAwake() && !top.isAwake());

        bottom.setVelocity(Vector2(30.0f, 0.0f));
        for (int step = 0; step < 5; ++step)
        {
            pullWorld.update(1.0f / 60.0f);
        }

        assert(top.isAwake());
        assert(top.getVelocity().y > 0.1f);
    }

    // Test 27: Ball thrown upward does not sleep at its trajectory apex
    {
        PhysicsWorld throwWorld;
        throwWorld.setGravity(Vector2(0.0f, 9.8f));

        RigidBody ball(1.0f, Vector2(0.0f, 10.0f), 0.5f);
        ball.setVelocity(Vector2(0.0f, -4.9f)); // Apex at t = 0.5 s
        throwWorld.addBody(&ball);

        for (int step = 0; step < 60; ++step)
        {
            throwWorld.update(1.0f / 60.0f);
            assert(ball.isAwake());
        }
        assert(ball.getVelocity().y > 0.5f);
    }

    // Test 28: Stack of dynamic hexagons/pentagons settles flat, sleeps, and wakes on impact
    {
        PhysicsWorld polyWorld;
        polyWorld.setGravity(Vector2(0.0f, 9.8f));

        PlaneCollider floor(Vector2(0.0f, -1.0f), -10.0f, 0.0f, 0.8f, 0.6f);
        polyWorld.addPlane(&floor);

        // Hexagon oriented with flat horizontal top & bottom edges (angle pi/6)
        const PolygonCollider hex = PolygonCollider::makeRegular(6, 0.6f);
        const float hexRotation = 3.14159265f / 6.0f;

        RigidBody bottomHex(1.5f, Vector2(0.0f, 9.48f), hex, hexRotation, 0.0f);
        RigidBody topHex(1.5f, Vector2(0.0f, 8.44f), hex, hexRotation, 0.0f);
        polyWorld.addBody(&bottomHex);
        polyWorld.addBody(&topHex);

        for (int step = 0; step < 180; ++step)
        {
            polyWorld.update(1.0f / 60.0f);
        }

        assert(!bottomHex.isAwake());
        assert(!topHex.isAwake());
        assert(std::fabs(bottomHex.getPosition().x) < 0.02f);
        assert(std::fabs(topHex.getPosition().x) < 0.02f);

        // Rolling circle wakes the resting hexagon stack
        RigidBody striker(1.0f, Vector2(-1.1f, 9.48f), 0.5f, 0.4f);
        striker.setVelocity(Vector2(8.0f, 0.0f));
        polyWorld.addBody(&striker);

        for (int step = 0; step < 3; ++step)
        {
            polyWorld.update(1.0f / 60.0f);
        }

        assert(bottomHex.isAwake());
        assert(topHex.isAwake());
    }

    // Test 29: Pentagon colliding off-center with a convex triangular wedge spins
    {
        PhysicsWorld spinWorld;
        spinWorld.setGravity(Vector2(0.0f, 9.8f));

        const PolygonCollider wedge({
            Vector2(-1.2f, 0.4f),
            Vector2(1.2f, 0.4f),
            Vector2(0.0f, -0.5f)
        });
        RigidBody staticWedge(0.0f, Vector2(0.0f, 9.0f), wedge, 0.0f, 0.4f);
        spinWorld.addBody(&staticWedge);

        const PolygonCollider pentagon = PolygonCollider::makeRegular(5, 0.55f);
        RigidBody droppingPentagon(1.2f, Vector2(0.55f, 7.6f), pentagon, 0.1f, 0.4f);
        spinWorld.addBody(&droppingPentagon);

        for (int step = 0; step < 45; ++step)
        {
            spinWorld.update(1.0f / 60.0f);
        }

        assert(std::fabs(droppingPentagon.getAngularVelocity()) > 0.2f);
        assert(droppingPentagon.getPosition().x > 0.6f);
    }

    // Test 30: Horizontal capsule settles and sleeps on a floor; stacked capsules sleep cleanly
    {
        PhysicsWorld capWorld;
        capWorld.setGravity(Vector2(0.0f, 9.8f));

        PlaneCollider floor(Vector2(0.0f, -1.0f), -10.0f, 0.0f, 0.8f, 0.6f);
        capWorld.addPlane(&floor);

        const float halfPi = 3.14159265f * 0.5f;
        const CapsuleCollider pill(0.35f, 0.65f);

        RigidBody bottomCap(1.2f, Vector2(0.0f, 9.65f), pill, halfPi, 0.0f);
        RigidBody topCap(1.2f, Vector2(0.0f, 8.95f), pill, halfPi, 0.0f);
        capWorld.addBody(&bottomCap);
        capWorld.addBody(&topCap);

        for (int step = 0; step < 180; ++step)
        {
            capWorld.update(1.0f / 60.0f);
        }

        assert(!bottomCap.isAwake());
        assert(!topCap.isAwake());
        assert(std::fabs(bottomCap.getPosition().x) < 0.02f);
        assert(std::fabs(topCap.getPosition().x) < 0.02f);
    }

    // Test 31: Tilted capsule rolling down an inclined polygon wedge
    {
        PhysicsWorld rollWorld;
        rollWorld.setGravity(Vector2(0.0f, 9.8f));

        const PolygonCollider ramp({
            Vector2(-2.0f, 0.5f),
            Vector2(2.0f, 0.5f),
            Vector2(-2.0f, -0.8f)
        });
        RigidBody staticRamp(0.0f, Vector2(0.0f, 9.5f), ramp, 0.0f, 0.1f);
        rollWorld.addBody(&staticRamp);

        const CapsuleCollider rollerShape(0.35f, 0.55f);
        RigidBody roller(1.0f, Vector2(-0.8f, 7.6f), rollerShape, 1.2f, 0.1f);
        rollWorld.addBody(&roller);

        float maxAngularSpeed = 0.0f;
        for (int step = 0; step < 90; ++step)
        {
            rollWorld.update(1.0f / 60.0f);
            maxAngularSpeed = std::max(
                maxAngularSpeed,
                std::fabs(roller.getAngularVelocity())
            );
        }

        // Initial off-angle contact spins the capsule onto the ramp, then
        // its 2-point contact manifold stabilizes rotation while sliding down.
        assert(maxAngularSpeed > 1.0f);
        assert(roller.getRotation() > 1.7f);
        assert(roller.getPosition().x > 0.5f);
        assert(std::fabs(roller.getAngularVelocity()) < 0.01f);
    }

    // Test 32: findBodyAtPoint picking, removeDistanceJoint, and ContactDebugInfo telemetry
    {
        PhysicsWorld gizmoWorld;
        gizmoWorld.setGravity(Vector2(0.0f, 9.8f));

        PlaneCollider floor(Vector2(0.0f, -1.0f), -5.0f, 0.0f, 0.8f, 0.6f);
        gizmoWorld.addPlane(&floor);

        RigidBody staticAnchor(0.0f, Vector2(0.0f, 3.0f), 0.2f);
        RigidBody crate(2.0f, Vector2(0.0f, 4.5f), OBBCollider(0.6f, 0.5f), 0.0f, 0.0f);
        gizmoWorld.addBody(&staticAnchor);
        gizmoWorld.addBody(&crate);

        assert(gizmoWorld.findBodyAtPoint(Vector2(0.0f, 3.0f)) == nullptr); // static skipped by default
        assert(gizmoWorld.findBodyAtPoint(Vector2(0.0f, 3.0f), true) == &staticAnchor);
        assert(gizmoWorld.findBodyAtPoint(Vector2(0.3f, 4.7f)) == &crate);

        // Resting flat OBB produces 2 active ContactDebugInfo entries with non-zero support impulse
        gizmoWorld.update(1.0f / 60.0f);
        const auto& debugContacts = gizmoWorld.getLastContactDebugInfo();
        assert(debugContacts.size() == 2);
        assert(nearlyEqual(debugContacts[0].normal.y, -1.0f));
        assert(debugContacts[0].normalImpulse > 0.0f);

        // Attach temporary mouse-style pull joint, drag upward, then remove cleanly
        DistanceJoint picker(
            &staticAnchor,
            &crate,
            Vector2(0.0f, 3.0f),
            crate.getPosition(),
            5.0f,
            0.7f,
            true
        );
        picker.setRestLength(0.0f);
        gizmoWorld.addDistanceJoint(&picker);

        for (int step = 0; step < 30; ++step)
        {
            gizmoWorld.update(1.0f / 60.0f);
        }
        assert(crate.getPosition().y < 4.2f);

        gizmoWorld.removeDistanceJoint(&picker);
        assert(gizmoWorld.getDistanceJoints().empty());
    }

    // Test 33: Feature-ID warm starting preserves cache hit when 2-point manifold drops to 1 point
    {
        PhysicsWorld featWorld;
        featWorld.setGravity(Vector2(0.0f, 9.8f));
        featWorld.setSleepingEnabled(false);

        PlaneCollider floor(Vector2(0.0f, -1.0f), -5.0f, 0.0f, 0.6f, 0.4f);
        featWorld.addPlane(&floor);

        RigidBody box(1.0f, Vector2(0.0f, 4.5f), OBBCollider(0.6f, 0.5f), 0.0f, 0.0f);
        featWorld.addBody(&box);

        // Step 1 establishes 2 contacts and caches their accumulated impulses by featureId.
        featWorld.update(1.0f / 60.0f);
        assert(featWorld.getLastStepStats().activeContactCount == 2);

        // Tilt box slightly so left corner lifts off and right corner shifts from index 1 to index 0.
        box.setRotation(0.05f);
        box.setPosition(Vector2(0.0f, 4.49f));
        featWorld.update(1.0f / 60.0f);
        assert(featWorld.getLastStepStats().activeContactCount == 1);
        assert(featWorld.getLastStepStats().warmStartedContactCount == 1);
    }

    // Test 34: Extreme-speed Circle bullet vs thin wall (CCD ON prevents tunneling vs CCD OFF tunnels)
    {
        auto runBulletVsThinWall = [](bool ccdOn, RigidBody& outBullet, std::size_t& outCcdEvents)
        {
            PhysicsWorld w;
            w.setGravity(Vector2(0.0f, 0.0f));
            w.setContinuousCollisionEnabled(ccdOn);

            RigidBody thinWall(0.0f, Vector2(5.0f, 0.0f), AABBCollider(0.05f, 3.0f), 0.8f);
            outBullet = RigidBody(1.0f, Vector2(3.5f, 0.0f), 0.15f, 0.8f);
            outBullet.setBullet(true);
            outBullet.setVelocity(Vector2(180.0f, 0.0f)); // 3.0 m per step across 0.10 m wall

            w.addBody(&thinWall);
            w.addBody(&outBullet);

            w.update(1.0f / 60.0f);
            outCcdEvents = w.getLastStepStats().continuousCollisionCount;
        };

        RigidBody noCcdBullet(1.0f, Vector2(0.0f, 0.0f), 0.15f);
        std::size_t noCcdCount = 0;
        runBulletVsThinWall(false, noCcdBullet, noCcdCount);
        assert(noCcdCount == 0);
        assert(noCcdBullet.getPosition().x > 5.0f); // Tunneled straight through thin wall

        RigidBody ccdBullet(1.0f, Vector2(0.0f, 0.0f), 0.15f);
        std::size_t ccdCount = 0;
        runBulletVsThinWall(true, ccdBullet, ccdCount);
        assert(ccdCount >= 1);
        assert(ccdBullet.getPosition().x < 5.0f);
        assert(ccdBullet.getVelocity().x < 0.0f); // Rebounded cleanly on left side
    }

    // Test 35: Auto-CCD protects fast spinning unflagged OBB against dynamic target and thin wall
    {
        PhysicsWorld autoWorld;
        autoWorld.setGravity(Vector2(0.0f, 0.0f));
        assert(autoWorld.isContinuousCollisionEnabled());

        RigidBody target(1.5f, Vector2(4.5f, 0.0f), OBBCollider(0.35f, 0.6f), 0.0f, 0.4f);
        RigidBody fastBox(1.0f, Vector2(3.2f, 0.0f), OBBCollider(0.25f, 0.25f), 0.3f, 0.6f);
        // Deliberately do NOT call setBullet(true) to test automatic high-speed threshold
        fastBox.setVelocity(Vector2(120.0f, 0.0f)); // 2.0 m/step -> sweeps 3.2 -> 5.2 across target at 4.5
        fastBox.setAngularVelocity(8.0f);

        autoWorld.addBody(&target);
        autoWorld.addBody(&fastBox);

        autoWorld.update(1.0f / 60.0f);
        assert(autoWorld.getLastStepStats().continuousCollisionCount >= 1);
        assert(target.getVelocity().x > 10.0f);
        assert(fastBox.getPosition().x <= target.getPosition().x);
    }

    // Test 36: Fast Capsule projectile vs PlaneCollider wall is caught by Plane TOI
    {
        PhysicsWorld planeWorld;
        planeWorld.setGravity(Vector2(0.0f, 0.0f));

        PlaneCollider rightWall(Vector2(-1.0f, 0.0f), -8.0f, 0.8f);
        planeWorld.addPlane(&rightWall);

        // Vertical capsule hits rightWall flat with zero lever arm -> pure normal rebound
        RigidBody flatCapsule(1.0f, Vector2(6.5f, 0.0f), CapsuleCollider(0.2f, 0.4f), 0.0f, 0.8f);
        flatCapsule.setBullet(true);
        flatCapsule.setVelocity(Vector2(180.0f, 0.0f)); // 3.0 m/step across plane at x = 8.0
        planeWorld.addBody(&flatCapsule);

        // Tilted capsule hits rightWall off-center -> gains strong spin and rebounds cleanly over substeps
        RigidBody angledCapsule(1.0f, Vector2(6.5f, 4.0f), CapsuleCollider(0.2f, 0.4f), 0.4f, 0.8f);
        angledCapsule.setBullet(true);
        angledCapsule.setVelocity(Vector2(180.0f, 0.0f));
        planeWorld.addBody(&angledCapsule);

        for (int step = 0; step < 3; ++step)
        {
            planeWorld.update(1.0f / 60.0f);
            if (step == 0)
            {
                assert(planeWorld.getLastStepStats().continuousCollisionCount >= 2);
            }
            assert(flatCapsule.getPosition().x < 8.0f);
            assert(angledCapsule.getPosition().x < 8.0f);
        }

        assert(flatCapsule.getVelocity().x < 0.0f);
        assert(std::fabs(angledCapsule.getAngularVelocity()) > 10.0f);
        assert(angledCapsule.getVelocity().x < 100.0f);
    }

    // Test 37: PhysicsWorld::raycast and raycastAll filtering + ascending hit order
    {
        PhysicsWorld rayWorld;
        PlaneCollider wall(Vector2(-1.0f, 0.0f), -14.0f);
        rayWorld.addPlane(&wall);

        RigidBody staticBox(0.0f, Vector2(4.0f, 0.0f), AABBCollider(0.5f, 1.0f));
        RigidBody midCircle(1.0f, Vector2(8.0f, 0.0f), 0.5f);
        RigidBody farCap(1.0f, Vector2(11.0f, 0.0f), CapsuleCollider(0.3f, 0.6f), 0.0f);
        rayWorld.addBody(&farCap);
        rayWorld.addBody(&midCircle);
        rayWorld.addBody(&staticBox);

        const RaycastHit closest = rayWorld.raycast(Vector2(0.0f, 0.0f), Vector2(16.0f, 0.0f));
        assert(closest.hit && closest.body == &staticBox);
        assert(std::fabs(closest.point.x - 3.5f) < 1e-3f);

        const RaycastHit skipStatic =
            rayWorld.raycast(Vector2(0.0f, 0.0f), Vector2(16.0f, 0.0f), true, false);
        assert(skipStatic.hit && skipStatic.body == &midCircle);
        assert(std::fabs(skipStatic.point.x - 7.5f) < 1e-3f);

        const std::vector<RaycastHit> bodyHits =
            rayWorld.raycastAll(Vector2(0.0f, 0.0f), Vector2(16.0f, 0.0f), false, true);
        assert(bodyHits.size() == 3);
        assert(bodyHits[0].body == &staticBox);
        assert(bodyHits[1].body == &midCircle);
        assert(bodyHits[2].body == &farCap);

        const std::vector<RaycastHit> allHits =
            rayWorld.raycastAll(Vector2(0.0f, 0.0f), Vector2(16.0f, 0.0f), true, true);
        assert(allHits.size() == 4);
        assert(allHits[3].plane == &wall);
        assert(std::fabs(allHits[3].point.x - 14.0f) < 1e-3f);
    }

    // Test 38: PhysicsWorld::queryAABB, queryPoint, and queryShape spatial queries
    {
        PhysicsWorld queryWorld;
        const float quarterPi = 3.14159265f * 0.25f;

        RigidBody staticAnchor(0.0f, Vector2(0.0f, 0.0f), 0.6f);
        RigidBody diagObb(1.0f, Vector2(5.0f, 0.0f), OBBCollider(2.0f, 0.1f), quarterPi);
        RigidBody poly(1.0f, Vector2(10.0f, 0.0f), PolygonCollider::makeRegular(5, 0.8f), 0.0f);
        queryWorld.addBody(&staticAnchor);
        queryWorld.addBody(&diagObb);
        queryWorld.addBody(&poly);

        // Corner query AABB overlaps diagObb's WorldAABB, but not the rotated OBB itself.
        const WorldAABB cornerRegion{ Vector2(3.55f, 0.95f), Vector2(4.1f, 1.45f) };
        assert(queryWorld.queryAABB(cornerRegion, true, true).empty());
        assert(queryWorld.queryAABB(cornerRegion, true, false).size() == 1);

        // Region spanning staticAnchor and diagObb: static filter works cleanly.
        const WorldAABB wideRegion{ Vector2(-1.0f, -1.0f), Vector2(6.0f, 1.0f) };
        assert(queryWorld.queryAABB(wideRegion, true, true).size() == 2);
        assert(queryWorld.queryAABB(wideRegion, false, true).size() == 1);

        // Point query
        assert(queryWorld.queryPoint(Vector2(0.2f, 0.2f), true).size() == 1);
        assert(queryWorld.queryPoint(Vector2(0.2f, 0.2f), false).empty());

        // Arbitrary Circle shape query overlapping poly only (plus probe-in-world exclusion test)
        const RigidBody sensorCircle(1.0f, Vector2(9.2f, 0.0f), 0.5f);
        const std::vector<RigidBody*> hits = queryWorld.queryShape(sensorCircle, true);
        assert(hits.size() == 1 && hits[0] == &poly);
        assert(queryWorld.queryShape(poly, true).empty());
    }

    // Test 39: Collision filtering (layers/groups) across discrete, CCD, plane, and spatial queries
    {
        PhysicsWorld filterWorld;
        filterWorld.setGravity(Vector2(0.0f, 0.0f));

        PlaneCollider wall(Vector2(-1.0f, 0.0f), -6.0f, 0.8f);
        wall.setCategoryBits(0x0001U);
        filterWorld.addPlane(&wall);

        RigidBody thinWall(0.0f, Vector2(4.0f, 0.0f), AABBCollider(0.1f, 2.0f), 0.8f);
        thinWall.setCategoryBits(0x0001U);

        RigidBody targetWall(0.0f, Vector2(8.0f, 0.0f), AABBCollider(0.1f, 2.0f), 0.8f);
        targetWall.setCategoryBits(0x0004U);

        // Fast bullet on layer 0x0002 only collides with layer 0x0004 -> passes cleanly through 0x0001 wall & plane!
        RigidBody phasedBullet(1.0f, Vector2(1.0f, 0.0f), 0.2f, 0.8f);
        phasedBullet.setBullet(true);
        phasedBullet.setCategoryBits(0x0002U);
        phasedBullet.setMaskBits(0x0004U);
        phasedBullet.setVelocity(Vector2(180.0f, 0.0f)); // 3.0 m/step

        filterWorld.addBody(&thinWall);
        filterWorld.addBody(&targetWall);
        filterWorld.addBody(&phasedBullet);

        // Step 1: 1.0 -> 4.0 sweeps straight through thinWall at x = 4.0 with 0 collisions!
        filterWorld.update(1.0f / 60.0f);
        assert(filterWorld.getLastStepStats().continuousCollisionCount == 0);
        assert(filterWorld.getLastStepStats().activeContactCount == 0);
        assert(phasedBullet.getVelocity().x == 180.0f);

        // Step 2: 4.0 -> 7.0 passes plane at x = 6.0 cleanly!
        filterWorld.update(1.0f / 60.0f);
        assert(phasedBullet.getPosition().x > 6.5f);

        // Step 3: hits targetWall (0x0004) at x = 8.0 via CCD and rebounds!
        filterWorld.update(1.0f / 60.0f);
        assert(filterWorld.getLastStepStats().continuousCollisionCount >= 1);
        assert(phasedBullet.getPosition().x < 8.0f);
        assert(phasedBullet.getVelocity().x < 0.0f);

        // Spatial query layer filtering: raycast masked to 0x0004 skips thinWall (0x0001)
        const RaycastHit maskedRay = filterWorld.raycast(
            Vector2(0.0f, 0.0f),
            Vector2(10.0f, 0.0f),
            false,
            true,
            0x0004U
        );
        assert(maskedRay.hit && maskedRay.body == &targetWall);
    }

    // Test 40: Non-resolving sensor triggers emit Begin/Active/End events without blocking motion
    {
        PhysicsWorld sensorWorld;
        sensorWorld.setGravity(Vector2(0.0f, 10.0f));

        RigidBody trigger(0.0f, Vector2(0.0f, 3.0f), AABBCollider(1.5f, 0.5f));
        trigger.setSensor(true);

        RigidBody traveler(1.0f, Vector2(0.0f, 1.5f), 0.4f);
        sensorWorld.addBody(&trigger);
        sensorWorld.addBody(&traveler);

        bool sawBegin = false;
        bool sawActive = false;
        bool sawEnd = false;

        for (int step = 0; step < 90; ++step)
        {
            sensorWorld.update(1.0f / 60.0f);

            // Sensor must never generate solid physical contacts
            assert(sensorWorld.getLastStepStats().activeContactCount == 0);

            if (!sensorWorld.getSensorBeginEvents().empty())
            {
                assert(!sawBegin);
                sawBegin = true;
                assert(sensorWorld.getSensorBeginEvents()[0].sensor == &trigger);
                assert(sensorWorld.getSensorBeginEvents()[0].other == &traveler);
            }
            if (!sensorWorld.getActiveSensorOverlaps().empty())
            {
                sawActive = true;
            }
            if (!sensorWorld.getSensorEndEvents().empty())
            {
                assert(!sawEnd);
                sawEnd = true;
                assert(sensorWorld.getSensorEndEvents()[0].sensor == &trigger);
                assert(sensorWorld.getSensorEndEvents()[0].other == &traveler);
            }
        }

        assert(sawBegin && sawActive && sawEnd);
        assert(sensorWorld.getActiveSensorOverlaps().empty());
        // Ball accelerated freely under gravity (g = 10 for 1.5 s -> y ≈ 1.5 + 0.5*10*2.25 = 12.75)
        assert(traveler.getPosition().y > 10.0f);
        assert(traveler.getVelocity().y > 14.0f);

        // Include/exclude sensor flag in spatial queries
        assert(sensorWorld.queryPoint(Vector2(0.0f, 3.0f), true, 0xFFFFU, true).size() == 1);
        assert(sensorWorld.queryPoint(Vector2(0.0f, 3.0f), true, 0xFFFFU, false).empty());
    }

    // Test 41: CompoundCollider rigid dynamics, multi-foot stability, and island sleeping
    {
        PhysicsWorld compWorld;
        compWorld.setGravity(Vector2(0.0f, 9.8f));

        PlaneCollider floor(Vector2(0.0f, -1.0f), -5.0f, 0.0f, 0.8f, 0.6f);
        compWorld.addPlane(&floor);

        // Symmetric 2-foot dumbbell rests flat on floor and sleeps coherently
        const CompoundCollider dumbbell({
            CompoundCollider::makeCircle(0.35f, Vector2(-0.9f, 0.0f)),
            CompoundCollider::makeBox(0.8f, 0.12f, Vector2(0.0f, 0.0f)),
            CompoundCollider::makeCircle(0.35f, Vector2(0.9f, 0.0f))
        });
        RigidBody barbell(2.0f, Vector2(0.0f, 4.3f), dumbbell, 0.0f, 0.0f);
        barbell.setLinearDamping(0.2f);
        barbell.setAngularDamping(0.2f);
        compWorld.addBody(&barbell);

        for (int step = 0; step < 120; ++step)
        {
            compWorld.update(1.0f / 60.0f);
        }

        assert(!barbell.isAwake());
        assert(std::fabs(barbell.getPosition().y - 4.65f) < 0.03f);
        assert(std::fabs(barbell.getRotation()) < 0.05f);
    }

    // Test 42: Verlet/PBD SoftBody hanging rope + area-preserving squishy ring
    {
        PhysicsWorld softWorld;
        softWorld.setGravity(Vector2(0.0f, 9.8f));

        PlaneCollider floor(Vector2(0.0f, -1.0f), -6.0f);
        softWorld.addPlane(&floor);

        SoftBody rope = SoftBody::makeRope(
            Vector2(-4.0f, 1.0f),
            Vector2(-1.5f, 1.0f),
            8,
            1.0f,
            true,
            false
        );
        SoftBody blob = SoftBody::makeSquishyRing(
            Vector2(3.0f, 3.0f),
            0.8f,
            14,
            2.0f,
            1.0f,
            0.9f,
            0.85f,
            0.05f
        );

        softWorld.addSoftBody(&rope);
        softWorld.addSoftBody(&blob);

        for (int step = 0; step < 120; ++step)
        {
            softWorld.update(1.0f / 60.0f);
        }

        // Pinned rope root never moves; free end swings downward while keeping length bounded
        assert(nearlyEqual(rope.getParticles().front().position.x, -4.0f));
        assert(nearlyEqual(rope.getParticles().front().position.y, 1.0f));
        assert(rope.getParticles().back().position.y > 2.5f);

        // Squishy ring lands on floor y = 6.0 without crossing below it and preserves area
        float minY = 1e9f;
        float maxY = -1e9f;
        float minX = 1e9f;
        float maxX = -1e9f;
        for (const SoftBodyParticle& p : blob.getParticles())
        {
            assert(p.position.y <= 6.0f + p.radius + 1e-3f);
            minY = std::min(minY, p.position.y);
            maxY = std::max(maxY, p.position.y);
            minX = std::min(minX, p.position.x);
            maxX = std::max(maxX, p.position.x);
        }
        assert((maxX - minX) > (maxY - minY)); // Flattens horizontally under gravity
        const float areaRatio = std::fabs(blob.computeSignedArea()) /
            std::max(std::fabs(blob.getRestArea()), 1e-4f);
        assert(areaRatio > 0.85f && areaRatio < 1.15f);
    }

    // Test 43: Two-way Rigid-Soft coupling (cloth trampoline catches & bounces a falling ball)
    {
        PhysicsWorld coupleWorld;
        coupleWorld.setGravity(Vector2(0.0f, 9.8f));

        SoftBody trampoline = SoftBody::makeClothGrid(
            Vector2(-2.0f, 3.0f),
            3,
            9,
            0.5f,
            0.35f,
            1.5f,
            true,
            0.06f,
            0.95f
        );
        trampoline.setRestitution(0.4f);

        RigidBody ball(1.0f, Vector2(0.0f, 1.0f), 0.45f, 0.4f);
        coupleWorld.addSoftBody(&trampoline);
        coupleWorld.addBody(&ball);

        float maxClothSag = 3.0f;
        for (int step = 0; step < 90; ++step)
        {
            coupleWorld.update(1.0f / 60.0f);
            for (const SoftBodyParticle& p : trampoline.getParticles())
            {
                maxClothSag = std::max(maxClothSag, p.position.y);
            }
        }

        // Cloth visibly deflected downward from weight of ball, yet held ball above y = 5.5!
        assert(maxClothSag > 3.6f);
        assert(ball.getPosition().y < 5.0f);
    }

    // Test 44: Workbench body deletion (removeBody), getGravity, and wakeAllBodies
    {
        PhysicsWorld editWorld;
        editWorld.setGravity(Vector2(2.5f, 12.0f));
        assert(nearlyEqual(editWorld.getGravity().x, 2.5f));
        assert(nearlyEqual(editWorld.getGravity().y, 12.0f));

        RigidBody anchor(0.0f, Vector2(0.0f, 0.0f), 0.3f);
        RigidBody hanging(1.0f, Vector2(0.0f, 2.0f), 0.4f);
        hanging.setAwake(false);

        DistanceJoint rope(&anchor, &hanging, Vector2(0.0f, 0.0f), Vector2(0.0f, 2.0f));
        editWorld.addBody(&anchor);
        editWorld.addBody(&hanging);
        editWorld.addDistanceJoint(&rope);

        editWorld.wakeAllBodies();
        assert(hanging.isAwake());

        hanging.setAwake(false);
        editWorld.removeBody(&anchor);
        assert(editWorld.getDistanceJoints().empty());
        assert(hanging.isAwake());
        assert(editWorld.findBodyAtPoint(Vector2(0.0f, 0.0f), true) == nullptr);

        editWorld.update(1.0f / 60.0f);
        assert(hanging.getVelocity().y > 0.0f);
    }

    // Test 45: Kinematic platform lifts & wakes a resting dynamic box without being deflected
    {
        PhysicsWorld kinWorld;
        kinWorld.setGravity(Vector2(0.0f, 9.8f));

        RigidBody elevator(0.0f, Vector2(0.0f, 5.0f), OBBCollider(2.0f, 0.3f), 0.0f, 0.0f);
        elevator.setBodyType(BodyType::Kinematic);
        elevator.setVelocity(Vector2(0.0f, -2.0f));

        RigidBody crate(3.0f, Vector2(0.0f, 4.3f), OBBCollider(0.4f, 0.4f), 0.0f, 0.0f);
        crate.setAwake(false);

        kinWorld.addBody(&elevator);
        kinWorld.addBody(&crate);

        for (int step = 0; step < 60; ++step)
        {
            kinWorld.update(1.0f / 60.0f);
        }

        // Elevator moves strictly by v * 1s = -2.0 m regardless of crate weight,
        // wakes crate on contact, and lifts it upward cleanly.
        assert(nearlyEqual(elevator.getPosition().y, 3.0f));
        assert(nearlyEqual(elevator.getVelocity().y, -2.0f));
        assert(crate.isAwake());
        assert(crate.getPosition().y < 2.9f);
    }

    // Test 46: CollisionEvent Begin / Stay / End lifecycle and impact impulse reporting
    {
        PhysicsWorld eventWorld;
        eventWorld.setGravity(Vector2(0.0f, 9.8f));

        PlaneCollider floor(Vector2(0.0f, -1.0f), -2.0f, 0.0f, 0.5f, 0.3f);
        RigidBody ball(1.0f, Vector2(0.0f, 0.0f), 0.4f, 0.0f);
        eventWorld.addPlane(&floor);
        eventWorld.addBody(&ball);

        int beginCount = 0;
        int endCount = 0;
        float impactImpulse = 0.0f;
        eventWorld.setCollisionCallback(
            [&](const PhysicsWorld::CollisionEvent& ev, bool isBegin)
            {
                if (isBegin)
                {
                    ++beginCount;
                    impactImpulse = std::max(impactImpulse, ev.normalImpulse);
                }
                else
                {
                    ++endCount;
                }
            }
        );

        for (int step = 0; step < 90; ++step)
        {
            eventWorld.update(1.0f / 60.0f);
        }

        assert(beginCount == 1);
        assert(impactImpulse > 0.5f);
        assert(eventWorld.getCollisionStayEvents().size() == 1);

        // Lifting the ball clear of the floor triggers an End collision event cleanly
        ball.setPosition(Vector2(0.0f, -5.0f));
        ball.setVelocity(Vector2(0.0f, 0.0f));
        eventWorld.update(1.0f / 60.0f);

        assert(endCount == 1);
        assert(eventWorld.getCollisionStayEvents().empty());
        assert(eventWorld.getCollisionEndEvents().size() == 1);
    }

    // Test 47: Smooth ChainCollider sliding (0 ghost-collision snags) & bowl rolling
    {
        PhysicsWorld chainWorld;
        chainWorld.setGravity(Vector2(0.0f, 9.8f));

        // 7-segment flat segmented track (6 internal seams)
        const ChainCollider multiSeamFloor({
            Vector2(0.0f, 5.0f),
            Vector2(2.0f, 5.0f),
            Vector2(4.0f, 5.0f),
            Vector2(6.0f, 5.0f),
            Vector2(8.0f, 5.0f),
            Vector2(10.0f, 5.0f),
            Vector2(12.0f, 5.0f),
            Vector2(14.0f, 5.0f)
        }, false, true, 0.02f);
        RigidBody floorBody(0.0f, Vector2(0.0f, 0.0f), multiSeamFloor, 0.0f, 0.0f);
        floorBody.getMaterial().setDynamicFriction(0.0f);
        floorBody.getMaterial().setStaticFriction(0.0f);

        RigidBody slider(2.0f, Vector2(1.0f, 4.48f), OBBCollider(0.5f, 0.5f), 0.0f, 0.0f);
        slider.getMaterial().setDynamicFriction(0.0f);
        slider.getMaterial().setStaticFriction(0.0f);
        slider.setVelocity(Vector2(8.0f, 0.0f));

        chainWorld.addBody(&floorBody);
        chainWorld.addBody(&slider);

        for (int step = 0; step < 60; ++step)
        {
            chainWorld.update(1.0f / 60.0f);
        }

        // Crosses multiple internal seams cleanly with zero speed loss or rotation tumble!
        assert(slider.getPosition().x > 8.8f);
        assert(slider.getVelocity().x > 7.95f);
        assert(std::fabs(slider.getAngularVelocity()) < 0.01f);
        assert(std::fabs(slider.getRotation()) < 0.01f);
    }

    // Test 48: 2x2 Block Solver keeps 5-box resting tower level even at low iterations
    {
        PhysicsWorld towerWorld;
        towerWorld.setGravity(Vector2(0.0f, 9.8f));
        towerWorld.setSolverIterations(4);

        PlaneCollider floor(Vector2(0.0f, -1.0f), -10.0f, 0.0f, 0.8f, 0.6f);
        towerWorld.addPlane(&floor);

        std::vector<RigidBody> stack;
        stack.reserve(5);
        for (int i = 0; i < 5; ++i)
        {
            stack.emplace_back(
                (i == 4) ? 20.0f : 1.0f, // 20:1 heavy top box!
                Vector2(0.0f, 9.5f - static_cast<float>(i) * 1.0f),
                OBBCollider(0.6f, 0.5f),
                0.0f,
                0.0f
            );
            stack.back().getMaterial().setStaticFriction(0.8f);
            stack.back().getMaterial().setDynamicFriction(0.6f);
            towerWorld.addBody(&stack.back());
        }

        for (int step = 0; step < 120; ++step)
        {
            towerWorld.update(1.0f / 60.0f);
        }

        for (const RigidBody& box : stack)
        {
            assert(std::fabs(box.getRotation()) < 0.05f);
            assert(std::fabs(box.getPosition().x) < 0.05f);
        }
    }

    // Test 49: DynamicAABBTree world integration (250 bodies, BVH height, raycast & queries)
    {
        PhysicsWorld bvhWorld;
        bvhWorld.setGravity(Vector2(0.0f, 0.0f));

        std::vector<RigidBody> gridBodies;
        gridBodies.reserve(250);
        for (int i = 0; i < 250; ++i)
        {
            const float x = static_cast<float>((i % 25) * 4);
            const float y = static_cast<float>((i / 25) * 4);
            gridBodies.emplace_back(1.0f, Vector2(x, y), 0.4f);
            bvhWorld.addBody(&gridBodies.back());
        }

        assert(bvhWorld.getBroadPhaseTree().getProxyCount() == 250);
        assert(bvhWorld.getBroadPhaseTree().getHeight() <= 11);

        bvhWorld.update(1.0f / 60.0f);
        assert(bvhWorld.getLastStepStats().broadPhasePairCount == 0);

        const RaycastHit middleHit =
            bvhWorld.raycast(Vector2(-3.0f, 12.0f), Vector2(99.0f, 12.0f), false);
        assert(middleHit.hit && middleHit.body == &gridBodies[75]);
        assert(std::fabs(middleHit.point.x - (-0.4f)) < 0.01f);

        const auto windowHits = bvhWorld.queryAABB(
            WorldAABB{ Vector2(7.0f, 7.0f), Vector2(17.0f, 13.0f) },
            true,
            true
        );
        assert(windowHits.size() == 6);

        for (int i = 0; i < 50; ++i)
        {
            bvhWorld.removeBody(&gridBodies[static_cast<std::size_t>(i)]);
        }
        assert(bvhWorld.getBroadPhaseTree().getProxyCount() == 200);
    }

    // Test 50: PreSolve One-Way Platform (pass through going up, land solidly coming down)
    {
        PhysicsWorld oneWayWorld;
        oneWayWorld.setGravity(Vector2(0.0f, 9.8f));

        RigidBody platform(0.0f, Vector2(0.0f, 5.0f), OBBCollider(4.0f, 0.2f), 0.0f, 0.0f);
        RigidBody jumper(1.0f, Vector2(0.0f, 7.0f), 0.5f, 0.0f);
        jumper.setVelocity(Vector2(0.0f, -10.5f)); // Jump upward across y = 5 platform

        oneWayWorld.addBody(&platform);
        oneWayWorld.addBody(&jumper);

        oneWayWorld.setPreSolveCallback(
            [&](const Contact& contact, PhysicsWorld::ContactModification& mod)
            {
                const RigidBody* other =
                    (contact.bodyA == &platform) ? contact.bodyB :
                    ((contact.bodyB == &platform) ? contact.bodyA : nullptr);
                if (other == nullptr)
                {
                    return;
                }
                const float platformTopY = platform.getPosition().y - 0.2f;
                const float otherBottomY = BroadPhase::computeBodyAABB(*other).max.y;
                // Disable contact if jumper is rising or its bottom center is already below surface.
                if (other->getVelocity().y < 0.0f ||
                    otherBottomY > (platformTopY + 0.12f))
                {
                    mod.enabled = false;
                }
            }
        );

        float minYReached = jumper.getPosition().y;
        for (int step = 0; step < 180; ++step)
        {
            oneWayWorld.update(1.0f / 60.0f);
            minYReached = std::min(minYReached, jumper.getPosition().y);
        }

        // Rose clearly above the one-way platform, then landed and settled on top (y = 4.3).
        assert(minYReached < 3.0f);
        assert(std::fabs(jumper.getPosition().y - 4.3f) < 0.08f);
        assert(std::fabs(jumper.getVelocity().y) < 0.05f);
    }

    // Test 51: PreSolve Conveyor Belt accelerates resting crate cleanly along belt tangent
    {
        PhysicsWorld conveyorWorld;
        conveyorWorld.setGravity(Vector2(0.0f, 9.8f));

        RigidBody belt(0.0f, Vector2(0.0f, 5.25f), OBBCollider(6.0f, 0.25f), 0.0f, 0.0f);
        belt.getMaterial().setStaticFriction(0.9f);
        belt.getMaterial().setDynamicFriction(0.9f);

        RigidBody crate(1.0f, Vector2(-3.0f, 4.5f), OBBCollider(0.5f, 0.5f), 0.0f, 0.0f);
        crate.getMaterial().setStaticFriction(0.9f);
        crate.getMaterial().setDynamicFriction(0.9f);

        conveyorWorld.addBody(&belt);
        conveyorWorld.addBody(&crate);

        conveyorWorld.setPreSolveCallback(
            [&](const Contact& contact, PhysicsWorld::ContactModification& mod)
            {
                if (contact.bodyA == &belt || contact.bodyB == &belt)
                {
                    // Desired rightward surface tangent direction (+1, 0) in world space:
                    // Contact tangent is (-normal.y, normal.x). Align target speed to match (+1, 0).
                    const Vector2 tangent(-contact.collision.normal.y, contact.collision.normal.x);
                    const float desiredBeltSpeed = 3.5f;
                    const float sign = (contact.bodyB == &belt) ? -1.0f : 1.0f;
                    mod.tangentSpeed = sign * desiredBeltSpeed * tangent.x;
                }
            }
        );

        for (int step = 0; step < 120; ++step)
        {
            conveyorWorld.update(1.0f / 60.0f);
        }

        assert(crate.getPosition().x > 2.5f);
        assert(std::fabs(crate.getVelocity().x - 3.5f) < 0.08f);
    }

    // Test 52: Archimedes Buoyancy Equilibrium, Center-of-Buoyancy Righting Torque & Sinking
    {
        PhysicsWorld fluidWorld;
        fluidWorld.setGravity(Vector2(0.0f, 9.8f));

        PhysicsWorld::FluidVolume water{
            WorldAABB{ Vector2(-10.0f, 5.0f), Vector2(10.0f, 15.0f) },
            2.0f,
            4.5f,
            3.5f,
            Vector2(0.0f, 0.0f),
            true
        };
        fluidWorld.addFluidVolume(&water);

        // Floating plank: Area = 2.0 m^2, mass = 2.0 kg (density = 1.0 = 50% of fluid density 2.0).
        // Dropped tilted at 0.40 rad -> center of buoyancy levels it flat at y = 5.0 m!
        RigidBody plank(2.0f, Vector2(-3.0f, 4.9f), OBBCollider(1.0f, 0.5f), 0.40f, 0.0f);
        // Heavy iron block: Area = 1.0 m^2, mass = 4.0 kg (density = 4.0 > 2.0) sinks deep!
        RigidBody anchor(4.0f, Vector2(3.0f, 5.1f), OBBCollider(0.5f, 0.5f), 0.0f, 0.0f);

        fluidWorld.addBody(&plank);
        fluidWorld.addBody(&anchor);

        for (int step = 0; step < 360; ++step)
        {
            fluidWorld.update(1.0f / 60.0f);
        }

        assert(std::fabs(plank.getPosition().y - 5.0f) < 0.08f);
        assert(std::fabs(plank.getRotation()) < 0.05f);
        assert(anchor.getPosition().y > 8.5f);
    }

    // Test 53: Wind Tunnel Flow & Aerodynamic Drag (enableBuoyancy = false)
    {
        PhysicsWorld windWorld;
        windWorld.setGravity(Vector2(0.0f, 0.0f));

        PhysicsWorld::FluidVolume wind{
            WorldAABB{ Vector2(-2.0f, -2.0f), Vector2(20.0f, 6.0f) },
            0.0f,
            4.0f,
            1.0f,
            Vector2(6.0f, 0.0f),
            false
        };
        windWorld.addFluidVolume(&wind);

        RigidBody glider(1.0f, Vector2(0.0f, 2.0f), 0.5f);
        windWorld.addBody(&glider);

        for (int step = 0; step < 180; ++step)
        {
            windWorld.update(1.0f / 60.0f);
        }

        assert(glider.getPosition().x > 5.0f);
        assert(std::fabs(glider.getVelocity().x - 6.0f) < 0.05f);
        assert(std::fabs(glider.getVelocity().y) < 1e-4f);
    }

    // Test 54: Local-Frame BodyThruster & Gimbal Off-Center Torque
    {
        PhysicsWorld thrustWorld;
        thrustWorld.setGravity(Vector2(0.0f, 0.0f));

        constexpr float kPiOver4 = 0.78539816f;
        RigidBody alignedRocket(2.0f, Vector2(0.0f, 0.0f), CapsuleCollider(0.25f, 0.5f), kPiOver4);
        PhysicsWorld::BodyThruster mainEngine{
            &alignedRocket,
            Vector2(0.0f, 0.0f),
            Vector2(1.0f, 0.0f),
            20.0f,
            true
        };

        RigidBody gimbalRocket(2.0f, Vector2(5.0f, 0.0f), OBBCollider(0.6f, 0.3f), 0.0f);
        PhysicsWorld::BodyThruster gimbalEngine{
            &gimbalRocket,
            Vector2(-0.5f, 0.25f),
            Vector2(1.0f, 0.0f),
            12.0f,
            true
        };

        thrustWorld.addBody(&alignedRocket);
        thrustWorld.addBody(&gimbalRocket);
        thrustWorld.addThruster(&mainEngine);
        thrustWorld.addThruster(&gimbalEngine);

        for (int step = 0; step < 30; ++step)
        {
            thrustWorld.update(1.0f / 60.0f);
        }

        // Acceleration = F/m = 10 m/s^2 for 0.5s -> speed = 5.0 m/s along 45 deg, zero rotation.
        assert(std::fabs(alignedRocket.getVelocity().x - alignedRocket.getVelocity().y) < 0.05f);
        assert(std::fabs(alignedRocket.getVelocity().magnitude() - 5.0f) < 0.1f);
        assert(std::fabs(alignedRocket.getAngularVelocity()) < 1e-4f);

        // Off-center thruster applies torque (r_y * F_x != 0) producing measurable angular spin.
        assert(std::fabs(gimbalRocket.getAngularVelocity()) > 1.0f);
    }

    // Test 55: BVH-Accelerated applyExplosion Shockwave Falloff & Static Filtering
    {
        PhysicsWorld blastWorld;
        blastWorld.setGravity(Vector2(0.0f, 0.0f));

        RigidBody nearBody(1.0f, Vector2(1.0f, 0.0f), 0.4f);
        RigidBody midBody(1.0f, Vector2(3.5f, 0.0f), 0.4f);
        RigidBody farOutside(1.0f, Vector2(8.0f, 0.0f), 0.4f);
        RigidBody staticWall(0.0f, Vector2(0.0f, 2.0f), OBBCollider(1.0f, 0.2f), 0.0f);

        blastWorld.addBody(&nearBody);
        blastWorld.addBody(&midBody);
        blastWorld.addBody(&farOutside);
        blastWorld.addBody(&staticWall);

        const std::size_t hitCount =
            blastWorld.applyExplosion(Vector2(0.0f, 0.0f), 5.0f, 30.0f, 0.2f);
        assert(hitCount == 2);
        assert(nearBody.getVelocity().x > midBody.getVelocity().x);
        assert(midBody.getVelocity().x > 0.0f);
        assert(std::fabs(farOutside.getVelocity().magnitude()) < 1e-6f);
        assert(std::fabs(staticWall.getVelocity().magnitude()) < 1e-6f);
    }

    // Test 56: SceneSerializer JSON Round-Trip & Deterministic Simulation Parity
    {
        PhysicsWorld srcWorld;
        srcWorld.setGravity(Vector2(0.0f, 9.8f));
        srcWorld.setSolverIterations(14);
        srcWorld.setPositionIterations(6);
        srcWorld.setSoftBodyIterations(7);
        srcWorld.setWarmStarting(true);
        srcWorld.setSleepingEnabled(false);
        srcWorld.setContinuousCollisionEnabled(false);

        PlaneCollider floor(Vector2(0.0f, -1.0f), -12.0f, 0.25f, 0.7f, 0.5f);
        srcWorld.addPlane(&floor);

        RigidBody circle(1.5f, Vector2(2.0f, 3.0f), 0.55f, 0.4f);
        circle.setVelocity(Vector2(1.2f, -0.5f));
        circle.setAngularVelocity(0.8f);
        circle.setBullet(true);
        circle.setCategoryBits(0x0002);
        circle.setMaskBits(0x000F);

        RigidBody kinematicBox(3.0f, Vector2(6.0f, 8.0f), OBBCollider(1.2f, 0.3f), 0.1f, 0.2f);
        kinematicBox.setBodyType(BodyType::Kinematic);
        kinematicBox.setVelocity(Vector2(0.5f, 0.0f));

        RigidBody pentagon(2.2f, Vector2(6.0f, 4.0f), PolygonCollider::makeRegular(5, 0.6f), 0.3f, 0.2f);
        RigidBody capsule(1.4f, Vector2(9.0f, 4.0f), CapsuleCollider(0.25f, 0.5f), 0.2f, 0.3f);

        const CompoundCollider compoundL({
            CompoundCollider::makeBox(0.6f, 0.2f, Vector2(0.0f, 0.0f), 0.0f, 1.0f),
            CompoundCollider::makeCircle(0.3f, Vector2(0.5f, -0.4f), 1.5f)
        });
        RigidBody lPiece(2.5f, Vector2(12.0f, 4.0f), compoundL, -0.25f, 0.25f);

        const ChainCollider track({ Vector2(0.0f, 10.5f), Vector2(6.0f, 10.5f), Vector2(12.0f, 9.8f) }, false, true, 0.03f);
        RigidBody trackBody(0.0f, Vector2(0.0f, 0.0f), track, 0.0f, 0.1f);

        RigidBody aabbPlat(0.0f, Vector2(14.0f, 9.0f), AABBCollider(1.5f, 0.25f), 0.1f);

        srcWorld.addBody(&circle);
        srcWorld.addBody(&kinematicBox);
        srcWorld.addBody(&pentagon);
        srcWorld.addBody(&capsule);
        srcWorld.addBody(&lPiece);
        srcWorld.addBody(&trackBody);
        srcWorld.addBody(&aabbPlat);

        DistanceJoint dj(&circle, &pentagon, circle.getPosition(), pentagon.getPosition(), 4.0f, 0.6f, true);
        dj.setMaxForce(150.0f);
        srcWorld.addDistanceJoint(&dj);

        RevoluteJoint rj(&kinematicBox, &capsule, Vector2(7.5f, 6.0f), false);
        rj.enableMotor(true);
        rj.setMotorSpeed(2.5f);
        rj.setMaxMotorTorque(18.0f);
        rj.setMaxForce(220.0f);
        srcWorld.addRevoluteJoint(&rj);

        WeldJoint wj(&pentagon, &lPiece, Vector2(9.0f, 4.0f), 5.0f, 0.7f, false);
        wj.setMaxTorque(90.0f);
        srcWorld.addWeldJoint(&wj);

        PrismaticJoint pj(&trackBody, &capsule, Vector2(9.0f, 4.0f), Vector2(1.0f, 0.0f), false);
        pj.enableLimit(true);
        pj.setLimits(-2.0f, 2.0f);
        srcWorld.addPrismaticJoint(&pj);

        GearJoint gj(&rj, &pj, 0.75f, true);
        srcWorld.addGearJoint(&gj);

        SoftBody blob = SoftBody::makeSquishyRing(Vector2(4.0f, 6.0f), 0.6f, 10, 1.2f, 1.05f, 0.85f, 0.8f, 0.05f);
        srcWorld.addSoftBody(&blob);

        PhysicsWorld::FluidVolume pool{
            WorldAABB{ Vector2(0.0f, 8.5f), Vector2(18.0f, 12.0f) },
            2.2f, 2.5f, 1.8f, Vector2(0.5f, 0.0f), true
        };
        srcWorld.addFluidVolume(&pool);

        PhysicsWorld::BodyThruster thruster{
            &lPiece, Vector2(-0.2f, 0.0f), Vector2(0.0f, -1.0f), 14.0f, true
        };
        srcWorld.addThruster(&thruster);

        const std::vector<SceneSurfaceTag> tags{
            SceneSurfaceTag{ 1, 3.5f, false },
            SceneSurfaceTag{ 6, 0.0f, true }
        };

        std::string saveErr;
        assert(SceneSerializer::saveToFile("test_scene_roundtrip.json", srcWorld, tags, &saveErr));

        PhysicsWorld dstWorld;
        SerializedSceneData dstData;
        std::string loadErr;
        assert(SceneSerializer::loadFromFile("test_scene_roundtrip.json", dstWorld, dstData, nullptr, &loadErr));

        // Verify structural & property round-trip fidelity
        assert(nearlyEqual(dstWorld.getGravity().y, 9.8f));
        assert(dstWorld.getSolverIterations() == 14);
        assert(dstWorld.getPositionIterations() == 6);
        assert(dstWorld.getSoftBodyIterations() == 7);
        assert(dstWorld.isWarmStartingEnabled());
        assert(!dstWorld.isSleepingEnabled());
        assert(!dstWorld.isContinuousCollisionEnabled());
        assert(dstWorld.getPlanes().size() == 1);
        assert(dstWorld.getBodies().size() == 7);
        assert(dstData.bodies[0].getColliderType() == ColliderType::Circle);
        assert(dstData.bodies[0].isBullet());
        assert(dstData.bodies[0].getCollisionFilter().categoryBits == 0x0002);
        assert(dstData.bodies[1].getBodyType() == BodyType::Kinematic);
        assert(nearlyEqual(dstData.bodies[1].getDynamicMass(), 3.0f));
        assert(dstData.bodies[3].getColliderType() == ColliderType::Capsule);
        assert(dstData.bodies[4].getColliderType() == ColliderType::Compound);
        assert(dstData.bodies[5].getColliderType() == ColliderType::Chain);
        assert(dstData.bodies[6].getColliderType() == ColliderType::AABB);
        assert(dstWorld.getDistanceJoints().size() == 1 && nearlyEqual(dstWorld.getDistanceJoints()[0]->getMaxForce(), 150.0f));
        assert(dstWorld.getRevoluteJoints().size() == 1 && dstWorld.getRevoluteJoints()[0]->isMotorEnabled());
        assert(dstWorld.getWeldJoints().size() == 1 && nearlyEqual(dstWorld.getWeldJoints()[0]->getMaxTorque(), 90.0f));
        assert(dstWorld.getPrismaticJoints().size() == 1 && dstWorld.getPrismaticJoints()[0]->isLimitEnabled());
        assert(dstWorld.getGearJoints().size() == 1 && nearlyEqual(dstWorld.getGearJoints()[0]->getRatio(), 0.75f));
        assert(dstWorld.getSoftBodies().size() == 1 && dstWorld.getSoftBodies()[0]->isClosedShape());
        assert(dstWorld.getFluidVolumes().size() == 1 && nearlyEqual(dstWorld.getFluidVolumes()[0]->density, 2.2f));
        assert(dstWorld.getThrusters().size() == 1 && nearlyEqual(dstWorld.getThrusters()[0]->thrustForce, 14.0f));
        assert(dstData.surfaceTags.size() == 2 && dstData.surfaceTags[1].oneWayPlatform);

        // Verify deterministic stepping parity between original and restored worlds
        for (int step = 0; step < 45; ++step)
        {
            srcWorld.update(1.0f / 60.0f);
            dstWorld.update(1.0f / 60.0f);
        }

        assert(nearlyEqual(circle.getPosition().x, dstData.bodies[0].getPosition().x));
        assert(nearlyEqual(circle.getPosition().y, dstData.bodies[0].getPosition().y));
        assert(nearlyEqual(lPiece.getPosition().x, dstData.bodies[4].getPosition().x));
        assert(nearlyEqual(lPiece.getRotation(), dstData.bodies[4].getRotation()));
        std::remove("test_scene_roundtrip.json");
    }

    // Test 57: SimulationRecorder Telemetry Energy Tracking & Replay Timeline Scrubbing
    {
        PhysicsWorld recWorld;
        recWorld.setGravity(Vector2(0.0f, 9.8f));

        RigidBody ball(1.0f, Vector2(0.0f, 2.0f), 0.4f);
        recWorld.addBody(&ball);

        SimulationRecorder recorder;
        recorder.startRecording(recWorld);

        float simTime = 0.0f;
        constexpr float kDt = 1.0f / 60.0f;
        for (int step = 0; step < 60; ++step)
        {
            recWorld.update(kDt);
            simTime += kDt;
            recorder.pushTelemetry(recWorld, simTime, Vector2(0.0f, 12.0f));
            recorder.captureFrame(recWorld, simTime);
        }
        recorder.stopRecording();

        assert(recorder.getTelemetry().size() == 60);
        assert(recorder.getFrameCount() == 61);

        const TelemetrySample& firstSample = recorder.getTelemetry().front();
        const TelemetrySample& lastSample = recorder.getTelemetry().back();
        assert(lastSample.linearKE > firstSample.linearKE + 40.0f);
        assert(lastSample.potentialEnergy < firstSample.potentialEnergy - 40.0f);
        assert(std::fabs(lastSample.totalEnergy - 98.0f) < 2.5f);

        const Vector2 finalPos = ball.getPosition();

        // Scrub back to t = 0 and verify exact initial coordinates
        assert(recorder.applyFrameToWorld(0, recWorld));
        assert(nearlyEqual(ball.getPosition().y, 2.0f));
        assert(nearlyEqual(ball.getVelocity().y, 0.0f));

        // Scrub forward to end of replay and verify exact match
        assert(recorder.applyFrameToWorld(60, recWorld));
        assert(nearlyEqual(ball.getPosition().y, finalPos.y));
    }

    // Test 58: Pinned Rope / Cloth crushed inside overlapping boxes never glitches or over-stretches
    {
        PhysicsWorld crushWorld;
        crushWorld.setGravity(Vector2(0.0f, 9.8f));

        PlaneCollider floor(Vector2(0.0f, -1.0f), -12.0f);
        crushWorld.addPlane(&floor);

        SoftBody rope = SoftBody::makeRope(
            Vector2(5.0f, 3.0f),
            Vector2(8.5f, 3.5f),
            10,
            0.8f,
            true,
            false,
            0.06f,
            0.98f
        );
        crushWorld.addSoftBody(&rope);

        std::vector<RigidBody> heavyCrates;
        heavyCrates.reserve(16);
        for (int i = 0; i < 16; ++i)
        {
            const float x = 5.2f + static_cast<float>(i % 4) * 0.9f;
            const float y = 2.0f + static_cast<float>(i / 4) * 0.9f;
            heavyCrates.emplace_back(2.5f, Vector2(x, y), OBBCollider(0.5f, 0.45f), 0.1f * i, 0.2f);
            crushWorld.addBody(&heavyCrates.back());
        }

        for (int step = 0; step < 180; ++step)
        {
            crushWorld.update(1.0f / 60.0f);
        }

        const auto& pts = rope.getParticles();
        for (const SoftBodyParticle& p : pts)
        {
            assert(std::isfinite(p.position.x) && std::isfinite(p.position.y));
            assert(p.position.y <= 12.1f);
            assert((p.position - p.previousPosition).magnitude() < 0.6f);
        }
        for (const SoftBodyDistanceConstraint& dc : rope.getDistanceConstraints())
        {
            const float stretch =
                (pts[dc.indexB].position - pts[dc.indexA].position).magnitude() /
                std::max(dc.restLength, 1e-4f);
            assert(stretch < 2.2f);
        }
        for (const RigidBody& c : heavyCrates)
        {
            assert(c.getVelocity().magnitude() < 35.0f);
        }
    }

    // Test 59: Gently placed small rigid bodies rest cleanly on cloth edges without falling through gaps
    {
        PhysicsWorld clothPlaceWorld;
        clothPlaceWorld.setGravity(Vector2(0.0f, 9.8f));

        PlaneCollider floor(Vector2(0.0f, -1.0f), -12.0f);
        clothPlaceWorld.addPlane(&floor);

        SoftBody cloth = SoftBody::makeClothGrid(
            Vector2(4.0f, 3.0f),
            4,
            9,
            0.55f,
            0.4f,
            3.6f,
            true,
            0.06f,
            0.96f
        );
        cloth.setRestitution(0.1f);
        cloth.setFriction(0.7f);
        clothPlaceWorld.addSoftBody(&cloth);

        // Place small circle (diameter 0.40 m < 0.55 m node spacing!) directly over gap center
        RigidBody smallBall(1.2f, Vector2(4.0f + 2.5f * 0.55f, 2.74f), 0.20f, 0.1f);
        // Place small box directly over another mid-gap
        RigidBody smallBox(1.2f, Vector2(4.0f + 5.5f * 0.55f, 2.74f), OBBCollider(0.18f, 0.18f), 0.0f, 0.1f);
        clothPlaceWorld.addBody(&smallBall);
        clothPlaceWorld.addBody(&smallBox);

        for (int step = 0; step < 180; ++step)
        {
            clothPlaceWorld.update(1.0f / 60.0f);
        }

        // Both bodies remain cradled by continuous cloth edge segments well above floor y = 12.0
        assert(smallBall.getPosition().y < 5.5f);
        assert(smallBox.getPosition().y < 5.5f);
    }

    // Test 60: Increasing mass while resting on cloth wakes the body and visibly deepens cloth sag
    {
        PhysicsWorld sagWorld;
        sagWorld.setGravity(Vector2(0.0f, 9.8f));

        PlaneCollider floor(Vector2(0.0f, -1.0f), -12.0f);
        sagWorld.addPlane(&floor);

        SoftBody cloth = SoftBody::makeClothGrid(
            Vector2(4.0f, 3.0f),
            4,
            9,
            0.55f,
            0.4f,
            3.6f,
            true,
            0.06f,
            0.96f
        );
        sagWorld.addSoftBody(&cloth);

        RigidBody ball(0.8f, Vector2(6.2f, 2.5f), 0.35f, 0.1f);
        sagWorld.addBody(&ball);

        for (int step = 0; step < 90; ++step)
        {
            sagWorld.update(1.0f / 60.0f);
        }
        const float lightY = ball.getPosition().y;

        // Post-spawn mass increase must wake the body and push deeper into the cloth
        ball.setMass(12.0f);
        assert(ball.isAwake());

        for (int step = 0; step < 90; ++step)
        {
            sagWorld.update(1.0f / 60.0f);
        }
        const float heavyY = ball.getPosition().y;
        assert(ball.isAwake());
        assert(heavyY > lightY + 0.35f);
        assert(heavyY < 10.0f);

        // Post-spawn collider morphing keeps mid-world raycast accurate
        ball.setPolygonCollider(PolygonCollider::makeRegular(6, 0.45f));
        const Vector2 center = ball.getPosition();
        const RaycastHit morphedHit = sagWorld.raycast(
            Vector2(center.x - 2.0f, center.y),
            Vector2(center.x + 2.0f, center.y)
        );
        assert(morphedHit.hit && morphedHit.body == &ball);
    }

    // Test 61: Small 1x heavy ball in stretched edge gap and single 25 kg ball stay supported on cloth
    {
        // 61a: Small 12.8 kg ball dropped into midpoint gap beside a large 12.8 kg ball
        PhysicsWorld gapWorld;
        gapWorld.setGravity(Vector2(0.0f, 9.8f));

        PlaneCollider floor(Vector2(0.0f, -1.0f), -12.0f);
        gapWorld.addPlane(&floor);

        SoftBody cloth = SoftBody::makeClothGrid(
            Vector2(4.0f, 3.0f),
            4,
            10,
            0.52f,
            0.38f,
            3.6f,
            true,
            0.06f,
            0.96f
        );
        gapWorld.addSoftBody(&cloth);

        RigidBody bigBall(12.8f, Vector2(5.10f, 2.0f), 0.75f, 0.1f);
        RigidBody smallBall(12.8f, Vector2(6.34f, 2.3f), 0.22f, 0.1f);
        gapWorld.addBody(&bigBall);
        gapWorld.addBody(&smallBall);

        for (int step = 0; step < 240; ++step)
        {
            gapWorld.update(1.0f / 60.0f);
        }

        // Neither the stretched edge gap nor the 12.8 kg weight may let smallBall drop to floor y = 12.0
        assert(bigBall.getPosition().y < 7.5f);
        assert(smallBall.getPosition().y < 7.5f);

        // 61b: Single concentrated 25 kg ball dropped onto cloth edge midpoint
        PhysicsWorld heavySingleWorld;
        heavySingleWorld.setGravity(Vector2(0.0f, 9.8f));

        PlaneCollider floor2(Vector2(0.0f, -1.0f), -12.0f);
        heavySingleWorld.addPlane(&floor2);

        SoftBody cloth2 = SoftBody::makeClothGrid(
            Vector2(4.0f, 3.0f),
            4,
            10,
            0.52f,
            0.38f,
            3.6f,
            true,
            0.06f,
            0.96f
        );
        heavySingleWorld.addSoftBody(&cloth2);

        RigidBody heavySingle(25.0f, Vector2(6.34f, 2.2f), 0.35f, 0.1f);
        heavySingleWorld.addBody(&heavySingle);

        for (int step = 0; step < 240; ++step)
        {
            heavySingleWorld.update(1.0f / 60.0f);
        }

        assert(heavySingle.getPosition().y < 7.5f);
    }

    // Test 62: SoftBody translate, scaleAround, rotateAround, and containsPoint work cleanly
    {
        PhysicsWorld tiltWorld;
        tiltWorld.setGravity(Vector2(0.0f, 9.8f));

        SoftBody cloth = SoftBody::makeClothGrid(
            Vector2(4.0f, 3.0f),
            3,
            8,
            0.5f,
            0.35f,
            2.4f,
            true,
            0.05f,
            0.96f
        );
        const Vector2 c0 = cloth.getCenterOfMass();
        assert(cloth.containsPoint(c0, 0.15f));

        cloth.translate(Vector2(1.0f, 0.5f));
        assert((cloth.getCenterOfMass() - (c0 + Vector2(1.0f, 0.5f))).magnitude() < 1e-4f);

        const float restBefore = cloth.getDistanceConstraints().front().restLength;
        cloth.scaleAround(cloth.getCenterOfMass(), 1.5f);
        assert(std::fabs(cloth.getDistanceConstraints().front().restLength - restBefore * 1.5f) < 1e-4f);

        // Tilt the cloth ramp +25 deg clockwise (right end lower than left) so ball rolls right (+x)
        const Vector2 pivot = cloth.getCenterOfMass();
        cloth.rotateAround(pivot, 0.44f);
        cloth.setFriction(0.15f);
        tiltWorld.addSoftBody(&cloth);

        RigidBody roller(1.0f, pivot + Vector2(-0.6f, -0.9f), 0.3f, 0.1f);
        tiltWorld.addBody(&roller);

        const float startX = roller.getPosition().x;
        for (int step = 0; step < 90; ++step)
        {
            tiltWorld.update(1.0f / 60.0f);
        }
        assert(roller.getPosition().x > startX + 0.45f);
        assert(roller.getPosition().y < 7.5f);
    }

    // Test 63: Closed SoftRing prevents interior ball trapping and resists sawtooth spikes under heavy piles
    {
        // 63a: A rigid ball spawned directly inside a SoftRing must be ejected outward cleanly
        PhysicsWorld ejectWorld;
        ejectWorld.setGravity(Vector2(0.0f, 9.8f));

        PlaneCollider floor(Vector2(0.0f, -1.0f), -12.0f);
        ejectWorld.addPlane(&floor);

        SoftBody ring = SoftBody::makeSquishyRing(
            Vector2(8.0f, 9.5f),
            0.85f,
            14,
            2.0f,
            1.05f,
            0.88f,
            0.82f,
            0.06f
        );
        ejectWorld.addSoftBody(&ring);

        RigidBody trappedBall(1.5f, Vector2(8.05f, 9.45f), 0.35f, 0.1f);
        ejectWorld.addBody(&trappedBall);

        for (int step = 0; step < 90; ++step)
        {
            ejectWorld.update(1.0f / 60.0f);
        }

        const float distAfterEject = (trappedBall.getPosition() - ring.getCenterOfMass()).magnitude();
        assert(distAfterEject > 0.80f);

        // 63b: Heavy pile crushing a SoftRing produces smooth perimeter without sawtooth star spikes
        PhysicsWorld pileWorld;
        pileWorld.setGravity(Vector2(0.0f, 9.8f));
        PlaneCollider pFloor(Vector2(0.0f, -1.0f), -12.0f);
        PlaneCollider pLeft(Vector2(1.0f, 0.0f), 4.0f);
        PlaneCollider pRight(Vector2(-1.0f, 0.0f), -12.0f);
        pileWorld.addPlane(&pFloor);
        pileWorld.addPlane(&pLeft);
        pileWorld.addPlane(&pRight);

        SoftBody crushedRing = SoftBody::makeSquishyRing(
            Vector2(8.0f, 11.0f),
            0.85f,
            14,
            2.0f,
            1.05f,
            0.88f,
            0.82f,
            0.06f
        );
        pileWorld.addSoftBody(&crushedRing);

        std::vector<RigidBody> pileBalls;
        pileBalls.reserve(8);
        for (int i = 0; i < 8; ++i)
        {
            const float bx = 6.2f + static_cast<float>(i % 4) * 1.15f;
            const float by = 9.0f - static_cast<float>(i / 4) * 1.3f;
            pileBalls.emplace_back(3.0f, Vector2(bx, by), 0.55f, 0.2f);
            pileWorld.addBody(&pileBalls.back());
        }

        for (int step = 0; step < 180; ++step)
        {
            pileWorld.update(1.0f / 60.0f);
        }

        const Vector2 center = crushedRing.getCenterOfMass();
        const auto& pts = crushedRing.getParticles();
        const auto& bnd = crushedRing.getBoundaryIndices();
        // Check adjacent perimeter radial difference stays smooth (no alternating sawtooth spikes)
        float maxAdjRadialJump = 0.0f;
        for (std::size_t i = 0; i < bnd.size(); ++i)
        {
            const float r0 = (pts[bnd[i]].position - center).magnitude();
            const float r1 = (pts[bnd[(i + 1) % bnd.size()]].position - center).magnitude();
            maxAdjRadialJump = std::max(maxAdjRadialJump, std::fabs(r0 - r1));
        }
        assert(maxAdjRadialJump < 0.25f);
        for (const RigidBody& b : pileBalls)
        {
            assert((b.getPosition() - center).magnitude() > 0.70f);
        }
    }

    // Test 64: SoftBody <-> SoftBody collision prevents SoftRings from ghosting through each other or cloth
    {
        // 64a: Two stacked SoftRings collide and stay separated vertically
        PhysicsWorld stackWorld;
        stackWorld.setGravity(Vector2(0.0f, 9.8f));

        PlaneCollider floor(Vector2(0.0f, -1.0f), -12.0f);
        PlaneCollider leftStackWall(Vector2(1.0f, 0.0f), 7.05f);
        PlaneCollider rightStackWall(Vector2(-1.0f, 0.0f), -8.95f);
        stackWorld.addPlane(&floor);
        stackWorld.addPlane(&leftStackWall);
        stackWorld.addPlane(&rightStackWall);

        SoftBody ringBottom = SoftBody::makeSquishyRing(
            Vector2(8.0f, 11.0f),
            0.85f,
            14,
            2.0f,
            1.05f,
            0.88f,
            0.82f,
            0.06f
        );
        SoftBody ringTop = SoftBody::makeSquishyRing(
            Vector2(8.05f, 8.8f),
            0.85f,
            14,
            2.0f,
            1.05f,
            0.88f,
            0.82f,
            0.06f
        );
        stackWorld.addSoftBody(&ringBottom);
        stackWorld.addSoftBody(&ringTop);

        for (int step = 0; step < 150; ++step)
        {
            stackWorld.update(1.0f / 60.0f);
        }

        const float sepY = ringBottom.getCenterOfMass().y - ringTop.getCenterOfMass().y;
        assert(sepY > 1.10f);

        // 64b: A SoftRing dropped onto a suspended ClothSheet is caught by the cloth
        PhysicsWorld catchWorld;
        catchWorld.setGravity(Vector2(0.0f, 9.8f));

        PlaneCollider cFloor(Vector2(0.0f, -1.0f), -12.0f);
        catchWorld.addPlane(&cFloor);

        SoftBody cloth = SoftBody::makeClothGrid(
            Vector2(4.0f, 4.0f),
            4,
            10,
            0.52f,
            0.38f,
            3.6f,
            true,
            0.06f,
            0.96f
        );
        SoftBody dropRing = SoftBody::makeSquishyRing(
            Vector2(6.34f, 2.3f),
            0.75f,
            14,
            1.8f,
            1.05f,
            0.88f,
            0.82f,
            0.06f
        );
        catchWorld.addSoftBody(&cloth);
        catchWorld.addSoftBody(&dropRing);

        for (int step = 0; step < 150; ++step)
        {
            catchWorld.update(1.0f / 60.0f);
        }

        assert(dropRing.getCenterOfMass().y < 6.5f);
    }

    // Test 65: Pinned rope buried inside a dense 360-degree pile of heavy balls settles calmly without jitter/explosion
    {
        PhysicsWorld buriedRopeWorld;
        buriedRopeWorld.setGravity(Vector2(0.0f, 9.8f));

        PlaneCollider floor(Vector2(0.0f, -1.0f), -12.0f);
        PlaneCollider leftWall(Vector2(1.0f, 0.0f), 4.0f);
        PlaneCollider rightWall(Vector2(-1.0f, 0.0f), -12.0f);
        buriedRopeWorld.addPlane(&floor);
        buriedRopeWorld.addPlane(&leftWall);
        buriedRopeWorld.addPlane(&rightWall);

        SoftBody buriedRope = SoftBody::makeRope(
            Vector2(6.2f, 8.2f),
            Vector2(9.8f, 8.2f),
            10,
            1.2f,
            true,
            true,
            0.06f,
            0.98f
        );
        buriedRopeWorld.addSoftBody(&buriedRope);

        std::vector<RigidBody> pile;
        pile.reserve(24);
        for (int i = 0; i < 24; ++i)
        {
            const float bx = 4.6f + static_cast<float>(i % 6) * 1.2f;
            const float by = 11.2f - static_cast<float>(i / 6) * 1.3f;
            pile.emplace_back(2.5f, Vector2(bx, by), 0.55f, 0.2f);
            buriedRopeWorld.addBody(&pile.back());
        }

        for (int step = 0; step < 240; ++step)
        {
            buriedRopeWorld.update(1.0f / 60.0f);
        }

        const auto& pts = buriedRope.getParticles();
        for (const SoftBodyParticle& p : pts)
        {
            assert(std::isfinite(p.position.x) && std::isfinite(p.position.y));
            const float nodeSpeed = (p.position - p.previousPosition).magnitude() * 60.0f;
            assert(nodeSpeed < 2.0f);
        }
        for (const SoftBodyDistanceConstraint& dc : buriedRope.getDistanceConstraints())
        {
            const float stretch =
                (pts[dc.indexB].position - pts[dc.indexA].position).magnitude() /
                std::max(dc.restLength, 1e-4f);
            assert(stretch < 1.8f);
        }
        for (const RigidBody& b : pile)
        {
            assert(b.getVelocity().magnitude() < 3.0f);
        }
    }

    // Test 67: Circle rolling along a platform into the outside of a two-sided TerrainBowl
    // must collide against the outer wall instead of tunneling inside the bowl
    {
        PhysicsWorld bowlWorld;
        bowlWorld.setGravity(Vector2(0.0f, 9.8f));
        bowlWorld.setContinuousCollisionEnabled(true);

        const ChainCollider bowl = ChainCollider::makeArc(
            Vector2(0.0f, 0.0f),
            4.2f,
            3.14159265f,
            0.0f,
            18,
            false,
            0.03f
        );
        RigidBody bowlBody(0.0f, Vector2(12.0f, 6.0f), bowl, 0.0f, 0.25f);
        bowlBody.getMaterial().setDynamicFriction(0.0f);
        bowlBody.getMaterial().setStaticFriction(0.2f);
        bowlBody.getMaterial().setDynamicFriction(0.2f);
        bowlWorld.addBody(&bowlBody);

        // Horizontal platform ending near the outer lower-left curve of the bowl
        RigidBody platform(0.0f, Vector2(6.5f, 8.8f), OBBCollider(2.6f, 0.25f), 0.0f, 0.2f);
        bowlWorld.addBody(&platform);

        RigidBody roller(1.0f, Vector2(6.0f, 8.1f), 0.45f, 0.35f);
        roller.setVelocity(Vector2(4.5f, 0.0f));
        bowlWorld.addBody(&roller);

        for (int step = 0; step < 180; ++step)
        {
            bowlWorld.update(1.0f / 60.0f);
            // Must never enter the interior of the bowl (center at (12, 6))
            const float distFromBowlCenter = (roller.getPosition() - Vector2(12.0f, 6.0f)).magnitude();
            assert(distFromBowlCenter >= 4.2f + 0.45f - 0.10f);
        }
        assert(roller.getPosition().x < 9.5f);
    }

    // Test 68: Advanced Kinematics & Keyframe Animator (PingPongPath, LoopPath,
    // CircularOrbit, SwingPendulum, friction carry/wake, and SceneSerializer round-trip)
    {
        PhysicsWorld kinWorld;
        kinWorld.setGravity(Vector2(0.0f, 9.8f));
        kinWorld.setSleepingEnabled(true);

        // 1) PingPongPath carrying a sleeping dynamic crate via velocity-based friction
        RigidBody elevator(0.0f, Vector2(0.0f, 5.0f), OBBCollider(1.6f, 0.25f), 0.0f, 0.0f);
        elevator.setBodyType(BodyType::Kinematic);
        elevator.getMaterial().setDynamicFriction(0.0f);
        elevator.getMaterial().setStaticFriction(0.85f);
        elevator.getMaterial().setDynamicFriction(0.85f);
        kinWorld.addBody(&elevator);

        RigidBody crate(1.0f, Vector2(0.0f, 4.46f), OBBCollider(0.30f, 0.30f), 0.0f, 0.0f);
        crate.getMaterial().setDynamicFriction(0.0f);
        crate.getMaterial().setStaticFriction(0.85f);
        crate.getMaterial().setDynamicFriction(0.85f);
        crate.setAwake(false); // verify moving kinematic body wakes resting crate
        kinWorld.addBody(&crate);

        PhysicsWorld::KinematicDriver pingPongDriver;
        pingPongDriver.body = &elevator;
        pingPongDriver.mode = PhysicsWorld::KinematicMotionMode::PingPongPath;
        pingPongDriver.easing = PhysicsWorld::KinematicEasing::Linear;
        pingPongDriver.waypoints = { Vector2(0.0f, 5.0f), Vector2(4.0f, 5.0f) };
        pingPongDriver.speed = 3.0f;
        pingPongDriver.waitTime = 0.0f;
        kinWorld.addKinematicDriver(&pingPongDriver);

        // Step 60 frames (1.0s -> elevator moves ~3.0m along +X)
        for (int s = 0; s < 60; ++s)
        {
            kinWorld.update(1.0f / 60.0f);
        }
        assert(elevator.getPosition().x > 2.8f && elevator.getPosition().x < 3.2f);
        assert(crate.isAwake());
        assert(crate.getPosition().x > 1.5f); // carried rightward by contact friction

        // Step more frames so PingPong reaches x=4 and reverses back leftward
        for (int s = 0; s < 60; ++s)
        {
            kinWorld.update(1.0f / 60.0f);
        }
        assert(!pingPongDriver.forward);
        assert(elevator.getPosition().x < 3.2f);

        // 2) LoopPath cycling across triangle waypoints
        RigidBody loopBody(0.0f, Vector2(10.0f, 0.0f), 0.3f, 0.1f);
        loopBody.setBodyType(BodyType::Kinematic);
        kinWorld.addBody(&loopBody);

        PhysicsWorld::KinematicDriver loopDriver;
        loopDriver.body = &loopBody;
        loopDriver.mode = PhysicsWorld::KinematicMotionMode::LoopPath;
        loopDriver.easing = PhysicsWorld::KinematicEasing::EaseInOut;
        loopDriver.waypoints = {
            Vector2(10.0f, 0.0f),
            Vector2(12.0f, 0.0f),
            Vector2(11.0f, 2.0f)
        };
        loopDriver.speed = 4.0f;
        kinWorld.addKinematicDriver(&loopDriver);

        // 3) CircularOrbit maintaining fixed radius
        RigidBody orbitBody(0.0f, Vector2(22.0f, 4.0f), 0.35f, 0.1f);
        orbitBody.setBodyType(BodyType::Kinematic);
        kinWorld.addBody(&orbitBody);

        PhysicsWorld::KinematicDriver orbitDriver;
        orbitDriver.body = &orbitBody;
        orbitDriver.mode = PhysicsWorld::KinematicMotionMode::CircularOrbit;
        orbitDriver.orbitCenter = Vector2(20.0f, 4.0f);
        orbitDriver.orbitRadius = 2.0f;
        orbitDriver.angularSpeed = 2.0f;
        orbitDriver.orientAlongPath = true;
        kinWorld.addKinematicDriver(&orbitDriver);

        // 4) SwingPendulum oscillating smoothly
        RigidBody swingBar(0.0f, Vector2(-6.0f, 4.0f), OBBCollider(1.2f, 0.15f), 0.25f, 0.1f);
        swingBar.setBodyType(BodyType::Kinematic);
        kinWorld.addBody(&swingBar);

        PhysicsWorld::KinematicDriver swingDriver;
        swingDriver.body = &swingBar;
        swingDriver.mode = PhysicsWorld::KinematicMotionMode::SwingPendulum;
        swingDriver.baseAngle = 0.25f;
        swingDriver.swingAmplitudeRad = 0.8f;
        swingDriver.angularSpeed = 3.0f;
        kinWorld.addKinematicDriver(&swingDriver);

        float minSwingAngle = 10.0f;
        float maxSwingAngle = -10.0f;
        for (int s = 0; s < 120; ++s)
        {
            kinWorld.update(1.0f / 60.0f);
            const float orbitDist = (orbitBody.getPosition() - orbitDriver.orbitCenter).magnitude();
            assert(std::fabs(orbitDist - 2.0f) < 0.08f);
            minSwingAngle = std::min(minSwingAngle, swingBar.getRotation());
            maxSwingAngle = std::max(maxSwingAngle, swingBar.getRotation());
        }
        assert(minSwingAngle < 0.25f - 0.5f);
        assert(maxSwingAngle > 0.25f + 0.5f);

        // 5) JSON serialization round-trip preserves all KinematicDrivers
        const std::string json = SceneSerializer::serializeToJson(kinWorld);
        PhysicsWorld restoredWorld;
        SerializedSceneData restoredScene;
        restoredScene.clearAndReserve();
        const bool loaded = SceneSerializer::deserializeFromJson(json, restoredWorld, restoredScene);
        assert(loaded);
        assert(restoredWorld.getKinematicDrivers().size() == 4);
        assert(restoredScene.kinematicDrivers[0].mode == PhysicsWorld::KinematicMotionMode::PingPongPath);
        assert(restoredScene.kinematicDrivers[0].waypoints.size() == 2);
        assert(restoredScene.kinematicDrivers[1].mode == PhysicsWorld::KinematicMotionMode::LoopPath);
        assert(restoredScene.kinematicDrivers[1].easing == PhysicsWorld::KinematicEasing::EaseInOut);
        assert(restoredScene.kinematicDrivers[2].mode == PhysicsWorld::KinematicMotionMode::CircularOrbit);
        assert(nearlyEqual(restoredScene.kinematicDrivers[2].orbitRadius, 2.0f));
        assert(restoredScene.kinematicDrivers[3].mode == PhysicsWorld::KinematicMotionMode::SwingPendulum);
        assert(nearlyEqual(restoredScene.kinematicDrivers[3].swingAmplitudeRad, 0.8f));
    }

    // Test 69: Multi-Stage Rocketry, Aerodynamics & Planetary Orbits
    {
        // 1) Circular orbit conservation + analytical Keplerian conic prediction
        PhysicsWorld orbitWorld;
        orbitWorld.setGravity(Vector2(0.0f, 0.0f));

        RigidBody planet(0.0f, Vector2(0.0f, 0.0f), 2.0f, 0.25f);
        orbitWorld.addBody(&planet);

        PhysicsWorld::GravityWell well;
        well.body = &planet;
        well.center = planet.getPosition();
        well.strengthMu = 200.0f;
        well.minRadius = 2.0f;
        well.maxRadius = 60.0f;
        well.atmosphereRadius = 0.0f; // vacuum orbit
        orbitWorld.addGravityWell(&well);

        RigidBody sat(1.0f, Vector2(0.0f, -5.0f), 0.25f, 0.2f);
        sat.setLinearDamping(0.0f);
        sat.setVelocity(Vector2(std::sqrt(200.0f / 5.0f), 0.0f));
        orbitWorld.addBody(&sat);

        const PhysicsWorld::OrbitPrediction pred = orbitWorld.computeOrbitPrediction(sat, 64);
        assert(pred.valid);
        assert(pred.boundEllipse);
        assert(!pred.suborbitalImpact);
        assert(pred.eccentricity < 0.05f);
        assert(std::fabs(pred.periapsisRadius - 5.0f) < 0.2f);
        assert(std::fabs(pred.apoapsisRadius - 5.0f) < 0.2f);

        for (int s = 0; s < 240; ++s)
        {
            orbitWorld.update(1.0f / 60.0f);
            const float r = (sat.getPosition() - planet.getPosition()).magnitude();
            assert(r > 4.6f && r < 5.4f);
        }

        // 2) Multi-stage rocket: fuel depletion, burn delay & decoupler separation
        PhysicsWorld rocketWorld;
        rocketWorld.setGravity(Vector2(0.0f, 0.0f));

        RigidBody stage1(1.5f, Vector2(0.0f, 0.0f), OBBCollider(0.45f, 0.2f), -1.5707963f, 0.2f);
        RigidBody stage2(0.8f, Vector2(0.0f, -1.0f), CapsuleCollider(0.2f, 0.3f), -1.5707963f, 0.2f);
        rocketWorld.addBody(&stage1);
        rocketWorld.addBody(&stage2);

        WeldJoint stageJoint(&stage1, &stage2, Vector2(0.0f, -0.5f), 0.0f, 0.0f, false);
        rocketWorld.addWeldJoint(&stageJoint);

        PhysicsWorld::StageDecoupler decoupler{ &stageJoint, 2, 4.0f, false };
        rocketWorld.addStageDecoupler(&decoupler);

        PhysicsWorld::BodyThruster thr1;
        thr1.body = &stage1;
        thr1.localPoint = Vector2(-0.45f, 0.0f);
        thr1.localDirection = Vector2(1.0f, 0.0f);
        thr1.thrustForce = 45.0f;
        thr1.stage = 1;
        thr1.fuelCapacity = 0.5f;
        thr1.fuelRemaining = 0.5f;
        thr1.burnRate = 1.0f;
        thr1.enabled = true;
        rocketWorld.addThruster(&thr1);

        PhysicsWorld::BodyThruster thr2;
        thr2.body = &stage2;
        thr2.localPoint = Vector2(-0.30f, 0.0f);
        thr2.localDirection = Vector2(1.0f, 0.0f);
        thr2.thrustForce = 30.0f;
        thr2.stage = 2;
        thr2.fuelCapacity = 3.0f;
        thr2.fuelRemaining = 3.0f;
        thr2.burnDelay = 0.25f;
        thr2.enabled = false;
        rocketWorld.addThruster(&thr2);

        for (int s = 0; s < 36; ++s) // 0.6s -> stage 1 empties fuel
        {
            rocketWorld.update(1.0f / 60.0f);
        }
        assert(thr1.fuelRemaining <= 1e-4f);
        assert(!thr1.enabled);
        assert(stage2.getVelocity().y < -5.0f);

        const std::size_t stage2Actions = rocketWorld.triggerRocketStage(2);
        assert(stage2Actions == 2);
        assert(stageJoint.isBroken());
        assert(decoupler.triggered);
        assert(thr2.enabled);

        const float yAfterSep = stage2.getVelocity().y;
        // Burn delay (0.25s) keeps thr2 waiting initially
        for (int s = 0; s < 10; ++s)
        {
            rocketWorld.update(1.0f / 60.0f);
        }
        assert(std::fabs(stage2.getVelocity().y - yAfterSep) < 0.05f);
        // After 0.25s delay completes, stage 2 accelerates strongly
        for (int s = 0; s < 25; ++s)
        {
            rocketWorld.update(1.0f / 60.0f);
        }
        assert(stage2.getVelocity().y < yAfterSep - 4.0f);
        assert((stage2.getPosition() - stage1.getPosition()).magnitude() > 1.3f);

        // 3) Aerodynamic airfoil lift & spinning Magnus effect
        PhysicsWorld aeroWorld;
        aeroWorld.setGravity(Vector2(0.0f, 0.0f));

        RigidBody wing(1.0f, Vector2(0.0f, 0.0f), OBBCollider(0.5f, 0.1f), -0.30f, 0.2f);
        wing.setAerodynamicsEnabled(true);
        wing.setAeroLiftCoefficient(2.5f);
        wing.setVelocity(Vector2(10.0f, 0.0f));
        aeroWorld.addBody(&wing);

        RigidBody curveBall(1.0f, Vector2(0.0f, 5.0f), 0.35f, 0.2f);
        curveBall.setAerodynamicsEnabled(true);
        curveBall.setAeroMagnusCoefficient(0.8f);
        curveBall.setVelocity(Vector2(10.0f, 0.0f));
        curveBall.setAngularVelocity(-15.0f); // backspin in Y-down lifts ball up (-Y)
        aeroWorld.addBody(&curveBall);

        for (int s = 0; s < 20; ++s)
        {
            aeroWorld.update(1.0f / 60.0f);
        }
        assert(wing.getVelocity().y < -0.5f);
        assert(curveBall.getVelocity().y < -0.3f);

        // 4) JSON round-trip persistence of GravityWell, StageDecoupler, multi-stage Thrusters & Aero
        const std::string rJson = SceneSerializer::serializeToJson(rocketWorld);
        PhysicsWorld restoredRocket;
        SerializedSceneData restoredRocketData;
        restoredRocketData.clearAndReserve();
        assert(SceneSerializer::deserializeFromJson(rJson, restoredRocket, restoredRocketData));
        assert(restoredRocket.getThrusters().size() == 2);
        assert(restoredRocketData.thrusters[1].stage == 2);
        assert(nearlyEqual(restoredRocketData.thrusters[1].burnDelay, 0.25f));

        const std::string oJson = SceneSerializer::serializeToJson(orbitWorld);
        PhysicsWorld restoredOrbit;
        SerializedSceneData restoredOrbitData;
        restoredOrbitData.clearAndReserve();
        assert(SceneSerializer::deserializeFromJson(oJson, restoredOrbit, restoredOrbitData));
        assert(restoredOrbit.getGravityWells().size() == 1);
        assert(nearlyEqual(restoredOrbitData.gravityWells[0].strengthMu, 200.0f));

        const std::string aJson = SceneSerializer::serializeToJson(aeroWorld);
        PhysicsWorld restoredAero;
        SerializedSceneData restoredAeroData;
        restoredAeroData.clearAndReserve();
        assert(SceneSerializer::deserializeFromJson(aJson, restoredAero, restoredAeroData));
        assert(restoredAero.getBodies().size() == 2);
        assert(restoredAero.getBodies()[0]->isAerodynamicsEnabled());
        assert(nearlyEqual(restoredAero.getBodies()[0]->getAeroLiftCoefficient(), 2.5f));
        assert(nearlyEqual(restoredAero.getBodies()[1]->getAeroMagnusCoefficient(), 0.8f));
    }

    // Test 70: Interactive FluidVolume resizing, sketched ChainCollider terrain rolling,
    // and CollisionFilter category/mask/groupIndex filtering
    {
        PhysicsWorld labWorld;
        labWorld.setGravity(Vector2(0.0f, 9.8f));

        // 1) Sketched multi-segment two-sided ChainCollider terrain ramp
        const std::vector<Vector2> rampVerts = {
            Vector2(-4.0f, -1.5f),
            Vector2(-1.5f, -0.5f),
            Vector2(1.5f, 0.2f),
            Vector2(4.0f, 0.2f)
        };
        ChainCollider terrainChain(rampVerts, false, false, 0.04f);
        RigidBody terrainBody(0.0f, Vector2(5.0f, 6.0f), terrainChain, 0.0f, 0.2f);
        labWorld.addBody(&terrainBody);

        RigidBody marble(1.0f, Vector2(1.5f, 4.0f), 0.35f, 0.2f);
        labWorld.addBody(&marble);

        for (int s = 0; s < 120; ++s)
        {
            labWorld.update(1.0f / 60.0f);
        }
        // Marble lands on left ramp (around y ~ 4.5..6.2) and rolls rightward past x = 2.5
        assert(marble.getPosition().x > 2.5f);
        assert(marble.getPosition().y < 6.5f);

        // 2) CollisionFilter layers: Category 0x0002 (Layer 2) vs Mask 0x0001 ignores Layer 1 floor/bodies,
        // and negative groupIndex ignores same negative group even if masks match
        RigidBody ghostFloor(0.0f, Vector2(20.0f, 8.0f), OBBCollider(3.0f, 0.3f), 0.0f, 0.2f);
        ghostFloor.setCategoryBits(0x0002U); // Layer 2
        ghostFloor.setMaskBits(0x0002U);     // Only collides with Layer 2
        labWorld.addBody(&ghostFloor);

        RigidBody layer1Drop(1.0f, Vector2(20.0f, 6.5f), 0.35f, 0.2f);
        layer1Drop.setCategoryBits(0x0001U); // Layer 1 -> passes cleanly through Layer 2 floor
        layer1Drop.setMaskBits(0xFFFFU);
        labWorld.addBody(&layer1Drop);

        RigidBody groupNegA(1.0f, Vector2(28.0f, 6.0f), 0.4f, 0.2f);
        groupNegA.setGroupIndex(-1);
        labWorld.addBody(&groupNegA);

        RigidBody groupNegB(1.0f, Vector2(28.0f, 6.4f), 0.4f, 0.2f); // overlapping initially
        groupNegB.setGroupIndex(-1);
        labWorld.addBody(&groupNegB);

        for (int s = 0; s < 60; ++s)
        {
            labWorld.update(1.0f / 60.0f);
        }
        assert(layer1Drop.getPosition().y > 8.6f); // fell straight through ghostFloor at y=8
        assert(std::fabs(groupNegA.getPosition().y - groupNegB.getPosition().y) < 0.6f);

        // 3) Interactive FluidVolume mutation (bounds resize/move flips buoyancy)
        PhysicsWorld::FluidVolume tank{
            WorldAABB{ Vector2(40.0f, 4.0f), Vector2(44.0f, 9.0f) },
            3.5f,
            2.0f,
            1.5f,
            Vector2(0.0f, 0.0f),
            true
        };
        labWorld.addFluidVolume(&tank);
        RigidBody floater(1.0f, Vector2(42.0f, 7.0f), 0.4f, 0.2f);
        labWorld.addBody(&floater);

        for (int s = 0; s < 45; ++s)
        {
            labWorld.update(1.0f / 60.0f);
        }
        assert(floater.getVelocity().y < -0.5f); // buoyed upward inside fluid tank

        // Move tank completely away -> floater now falls under gravity
        tank.bounds = WorldAABB{ Vector2(50.0f, 4.0f), Vector2(54.0f, 9.0f) };
        for (int s = 0; s < 60; ++s)
        {
            labWorld.update(1.0f / 60.0f);
        }
        assert(floater.getVelocity().y > 0.5f);
    }

    // Test 71: Real-Time Voronoi Fracture (area/mass conservation, angular velocity inheritance,
    // impact & explosion triggers, multi-generation cap, and JSON persistence)
    {
        PhysicsWorld fracWorld;
        fracWorld.setGravity(Vector2(0.0f, 0.0f));

        std::vector<RigidBody> fracStorage;
        fracStorage.reserve(64);

        // Brittle rotating OBB block (mass = 6.0 kg, spinning CW at +5 rad/s)
        fracStorage.emplace_back(6.0f, Vector2(0.0f, 0.0f), OBBCollider(1.2f, 0.8f), 0.15f, 0.3f);
        RigidBody* glassPane = &fracStorage.back();
        glassPane->setFracturable(true);
        glassPane->setFractureImpulseThreshold(8.0f);
        glassPane->setFractureShardCount(7);
        glassPane->setMaxFractureDepth(2);
        glassPane->setVelocity(Vector2(1.5f, 0.0f));
        glassPane->setAngularVelocity(5.0f);
        fracWorld.addBody(glassPane);

        // Fast projectile smashing into glassPane
        fracStorage.emplace_back(2.0f, Vector2(-3.0f, 0.1f), 0.25f, 0.5f);
        RigidBody* striker = &fracStorage.back();
        striker->setBullet(true);
        striker->setVelocity(Vector2(28.0f, 0.0f));
        fracWorld.addBody(striker);

        std::vector<PhysicsWorld::FractureResult> results;
        bool shattered = false;
        for (int s = 0; s < 30; ++s)
        {
            fracWorld.update(1.0f / 60.0f);
            if (fracWorld.processPendingFractures(fracStorage, &results) > 0)
            {
                shattered = true;
                break;
            }
        }
        assert(shattered);
        assert(results.size() == 1);
        assert(results[0].parentBody == glassPane);
        assert(results[0].shards.size() >= 4);

        float sumShardMass = 0.0f;
        Vector2 minPos(1e6f, 1e6f), maxPos(-1e6f, -1e6f);
        for (RigidBody* shard : results[0].shards)
        {
            assert(shard != nullptr);
            assert(shard->getColliderType() == ColliderType::Polygon);
            assert(shard->getPolygonCollider().getVertexCount() >= 3);
            assert(shard->getFractureGeneration() == 1);
            sumShardMass += shard->getMass();
            minPos.x = std::min(minPos.x, shard->getPosition().x);
            minPos.y = std::min(minPos.y, shard->getPosition().y);
            maxPos.x = std::max(maxPos.x, shard->getPosition().x);
            maxPos.y = std::max(maxPos.y, shard->getPosition().y);
        }
        assert(std::fabs(sumShardMass - 6.0f) < 0.08f);
        assert((maxPos - minPos).magnitude() > 0.5f);

        // Explosion triggers Voronoi shatter on a fracturable regular pentagon too
        fracStorage.emplace_back(3.5f, Vector2(15.0f, 0.0f), PolygonCollider::makeRegular(5, 1.1f), 0.0f, 0.25f);
        RigidBody* pentBrick = &fracStorage.back();
        pentBrick->setFracturable(true);
        pentBrick->setFractureImpulseThreshold(5.0f);
        pentBrick->setFractureShardCount(6);
        fracWorld.addBody(pentBrick);

        fracWorld.applyExplosion(Vector2(14.5f, 0.2f), 4.0f, 35.0f);
        std::vector<PhysicsWorld::FractureResult> blastResults;
        const std::size_t blastCount = fracWorld.processPendingFractures(fracStorage, &blastResults);
        assert(blastCount == 1);
        assert(blastResults[0].shards.size() >= 4);

        float pentShardMass = 0.0f;
        for (RigidBody* sh : blastResults[0].shards)
        {
            pentShardMass += sh->getMass();
        }
        assert(std::fabs(pentShardMass - 3.5f) < 0.08f);

        // JSON persistence of fracture attributes
        const std::string fJson = SceneSerializer::serializeToJson(fracWorld);
        PhysicsWorld restoredFrac;
        SerializedSceneData restoredFracData;
        restoredFracData.clearAndReserve();
        assert(SceneSerializer::deserializeFromJson(fJson, restoredFrac, restoredFracData));
        assert(!restoredFrac.getBodies().empty());
        bool foundGen1Shard = false;
        for (const RigidBody* rb : restoredFrac.getBodies())
        {
            if (rb->getFractureGeneration() == 1)
            {
                foundGen1Shard = true;
                assert(rb->getMaxFractureDepth() == 2);
                break;
            }
        }
        assert(foundGen1Shard);
    }

    // Test 72: Interactive Slicer Tool & Tearable Soft Bodies (overstretch tearing,
    // popping closed SoftRing, bisecting OBB/Polygon, severing DistanceJoint & cloth, JSON round-trip)
    {
        PhysicsWorld sliceWorld;
        sliceWorld.setGravity(Vector2(0.0f, 9.8f));

        std::vector<RigidBody> sliceBodies;
        sliceBodies.reserve(32);

        // 1) Overstretch tearing on a Tearable SoftBody rope
        SoftBody tearRope = SoftBody::makeRope(
            Vector2(0.0f, 0.0f),
            Vector2(0.0f, 2.0f),
            6,
            1.2f,
            true,
            false,
            0.05f,
            0.85f
        );
        tearRope.setTearable(true);
        tearRope.setMaxStretchRatio(1.5f);
        const std::size_t initialRopeLinks = tearRope.getDistanceConstraints().size();
        // Pull the bottom node hard past 1.5x segment rest length -> link tears during solveConstraints
        tearRope.getParticles().back().position += Vector2(0.0f, 1.8f);
        tearRope.solveConstraints(2);
        assert(tearRope.getDistanceConstraints().size() < initialRopeLinks);

        // 2) Closed SoftRing deflates cleanly when sliced by blade
        SoftBody ring = SoftBody::makeSquishyRing(Vector2(10.0f, 5.0f), 1.0f, 12, 2.0f);
        ring.setTearable(true);
        assert(ring.isClosedShape());
        sliceWorld.addSoftBody(&ring);

        // 3) Cloth sheet slashed horizontally
        SoftBody cloth = SoftBody::makeClothGrid(Vector2(20.0f, 2.0f), 4, 6, 0.4f, 0.4f, 2.4f, true);
        const std::size_t clothLinksBefore = cloth.getDistanceConstraints().size();
        sliceWorld.addSoftBody(&cloth);

        // 4) Rigid OBB block + DistanceJoint bisected by blade
        sliceBodies.emplace_back(4.0f, Vector2(30.0f, 5.0f), OBBCollider(1.2f, 0.8f), 0.2f, 0.25f);
        RigidBody* plank = &sliceBodies.back();
        sliceWorld.addBody(plank);

        sliceBodies.emplace_back(1.0f, Vector2(40.0f, 3.0f), 0.3f, 0.2f);
        RigidBody* endA = &sliceBodies.back();
        sliceWorld.addBody(endA);
        sliceBodies.emplace_back(1.0f, Vector2(40.0f, 6.0f), 0.3f, 0.2f);
        RigidBody* endB = &sliceBodies.back();
        sliceWorld.addBody(endB);
        DistanceJoint link(endA, endB, endA->getPosition(), endB->getPosition(), 2.0f, 0.2f, false);
        sliceWorld.addDistanceJoint(&link);

        // Partial scratch stopping inside OBB must NOT bisect it
        std::vector<PhysicsWorld::FractureResult> noCuts;
        const std::size_t scratchHits = sliceWorld.sliceBodiesWithSegment(
            Vector2(27.5f, 5.0f),
            Vector2(30.0f, 5.0f),
            sliceBodies,
            &noCuts
        );
        assert(scratchHits == 0);
        assert(noCuts.empty());

        // Clean full diagonal blade cut across OBB, then Ring, Cloth, Joint
        std::vector<PhysicsWorld::FractureResult> sliceOut;
        const std::size_t cutsRing = sliceWorld.sliceAllWithSegment(
            Vector2(8.0f, 5.0f),
            Vector2(12.0f, 5.0f),
            sliceBodies,
            &sliceOut
        );
        assert(cutsRing >= 2);
        assert(!ring.isClosedShape()); // ring deflated when cut!

        const std::size_t cutsCloth = sliceWorld.sliceAllWithSegment(
            Vector2(19.5f, 2.7f),
            Vector2(23.0f, 2.7f),
            sliceBodies,
            &sliceOut
        );
        assert(cutsCloth > 0);
        assert(cloth.getDistanceConstraints().size() < clothLinksBefore);

        const std::size_t cutsPlank = sliceWorld.sliceAllWithSegment(
            Vector2(28.0f, 3.5f),
            Vector2(32.0f, 6.5f),
            sliceBodies,
            &sliceOut
        );
        assert(cutsPlank == 1);
        assert(sliceOut.size() == 1);
        assert(sliceOut[0].parentBody == plank);
        assert(sliceOut[0].shards.size() == 2);
        assert(std::fabs((sliceOut[0].shards[0]->getMass() + sliceOut[0].shards[1]->getMass()) - 4.0f) < 0.05f);

        const std::size_t cutsJoint = sliceWorld.sliceAllWithSegment(
            Vector2(38.5f, 4.5f),
            Vector2(41.5f, 4.5f),
            sliceBodies,
            &sliceOut
        );
        assert(cutsJoint >= 1);
        assert(link.isBroken());

        // 5) JSON persistence of SoftBody tearable configuration
        const std::string sJson = SceneSerializer::serializeToJson(sliceWorld);
        PhysicsWorld restoredSlice;
        SerializedSceneData restoredSliceData;
        restoredSliceData.clearAndReserve();
        assert(SceneSerializer::deserializeFromJson(sJson, restoredSlice, restoredSliceData));
        assert(restoredSlice.getSoftBodies().size() == 2);
        assert(restoredSlice.getSoftBodies()[0]->isTearable());

        // 6) CutJointRemnant persistence, spring recoil & finite-length pulley rope unwrapping
        {
            PhysicsWorld remWorld;
            remWorld.setGravity(Vector2(0.0f, 9.81f));

            PlaneCollider floorPlane(Vector2(0.0f, -1.0f), -22.0f);
            remWorld.addPlane(&floorPlane);

            std::vector<RigidBody> remBodies;
            remBodies.reserve(16);
            remBodies.emplace_back(0.0f, Vector2(-4.0f, 8.0f), 0.25f, 0.2f);
            RigidBody* sA = &remBodies.back();
            remBodies.emplace_back(2.0f, Vector2(-4.0f, 11.0f), 0.4f, 0.2f);
            RigidBody* sB = &remBodies.back();
            remBodies.emplace_back(2.0f, Vector2(0.0f, 11.0f), 0.4f, 0.2f);
            RigidBody* pA = &remBodies.back();
            remBodies.emplace_back(2.0f, Vector2(4.0f, 11.0f), 0.4f, 0.2f);
            RigidBody* pB = &remBodies.back();
            remBodies.emplace_back(0.0f, Vector2(10.0f, 10.0f), OBBCollider(1.5f, 0.5f), 0.0f, 0.2f);
            RigidBody* staticWall = &remBodies.back();

            remWorld.addBody(sA);
            remWorld.addBody(sB);
            remWorld.addBody(pA);
            remWorld.addBody(pB);
            remWorld.addBody(staticWall);

            DistanceJoint springJoint(sA, sB, Vector2(-4.0f, 8.0f), Vector2(-4.0f, 11.0f), 4.0f, 0.2f, false);
            PulleyJoint pulleyJoint(
                pA,
                pB,
                Vector2(0.0f, 8.0f),
                Vector2(4.0f, 8.0f),
                Vector2(0.0f, 11.0f),
                Vector2(4.0f, 11.0f),
                1.0f
            );
            remWorld.addDistanceJoint(&springJoint);
            remWorld.addPulleyJoint(&pulleyJoint);

            std::vector<PhysicsWorld::FractureResult> remOut;
            const std::size_t cutSpring = remWorld.sliceAllWithSegment(
                Vector2(-5.5f, 9.5f),
                Vector2(-2.5f, 9.5f),
                remBodies,
                &remOut
            );
            assert(cutSpring >= 1);
            assert(springJoint.isBroken());

            const std::size_t cutPulley = remWorld.sliceAllWithSegment(
                Vector2(-1.0f, 9.5f),
                Vector2(1.0f, 9.5f),
                remBodies,
                &remOut
            );
            assert(cutPulley >= 1);
            assert(remWorld.getPulleyJoints().empty());

            const std::size_t cutStatic = remWorld.sliceAllWithSegment(
                Vector2(10.0f, 8.5f),
                Vector2(10.0f, 11.5f),
                remBodies,
                &remOut
            );
            assert(cutStatic == 1);
            assert(remOut.size() == 1);
            assert(remOut[0].shards.size() == 2);
            assert(remOut[0].shards[0]->isStatic());
            assert(remOut[0].shards[1]->isStatic());

            const auto& remnants = remWorld.getCutJointRemnants();
            assert(remnants.size() == 2);
            assert(remnants[0].kind == PhysicsWorld::CutJointRemnant::Kind::Spring);
            assert(remnants[0].persistent);
            assert(remnants[1].kind == PhysicsWorld::CutJointRemnant::Kind::PulleyRope);
            assert(remnants[1].persistent);
            assert(remnants[1].cutSegment == 0);
            assert(remnants[1].stageA == 0);
            assert(remnants[1].stageB == 2);
            // Total finite rope for side B: |pB-gB| (3.0) + |gB-gA| (4.0) + |gA-hitPt| (1.5) = 8.5m
            assert(std::fabs(remnants[1].restLenB - 8.5f) < 0.1f);

            bool sawStage1 = false;
            bool sawStage0 = false;
            const Vector2 initialFreeA = remnants[0].freeEndA;
            bool springMoved = false;
            for (int f = 0; f < 220; ++f)
            {
                remWorld.update(1.0f / 60.0f);
                const auto& cur = remWorld.getCutJointRemnants();
                assert(cur.size() == 2);
                if (f == 10)
                {
                    springMoved = (cur[0].freeEndA - initialFreeA).magnitude() > 0.01f;
                }
                if (cur[1].stageB == 1) sawStage1 = true;
                if (cur[1].stageB == 0) sawStage0 = true;
            }
            assert(springMoved);
            assert(sawStage1);
            assert(sawStage0);
            // Finite rope stays attached and does not penetrate below the floor plane (y <= 22)
            assert(remWorld.getCutJointRemnants()[1].freeEndB.y <= 22.01f);
            assert((remWorld.getCutJointRemnants()[1].freeEndB - pB->getPosition()).magnitude() <=
                   remWorld.getCutJointRemnants()[1].restLenB + 0.05f);
        }
    }

    // Test 73: Sticky / Adhesive Materials & Breakable Contact Welds
    {
        // 1) Projectile latches onto static wall on impact & holds against gravity until broken
        PhysicsWorld stickyWorld;
        stickyWorld.setGravity(Vector2(0.0f, 9.81f));

        RigidBody wall(0.0f, Vector2(4.0f, 5.0f), OBBCollider(0.5f, 3.0f), 0.0f, 0.1f);
        RigidBody dart(1.0f, Vector2(1.8f, 5.0f), 0.35f, 0.2f);
        dart.setSticky(true);
        dart.setStickyThreshold(1.0f);
        dart.setStickyBreakForce(45.0f);
        dart.setStickyBreakTorque(25.0f);
        dart.setVelocity(Vector2(9.0f, 0.0f));
        stickyWorld.addBody(&wall);
        stickyWorld.addBody(&dart);

        for (int i = 0; i < 40; ++i)
        {
            stickyWorld.update(1.0f / 60.0f);
        }
        assert(stickyWorld.getStickyWeldCount() == 1);
        assert(stickyWorld.getWeldJoints().size() == 1);
        assert(stickyWorld.getWeldJoints()[0]->isStickyBond());
        const Vector2 stuckPos = dart.getPosition();

        // Remains suspended against gravity for 30 more frames
        for (int i = 0; i < 30; ++i)
        {
            stickyWorld.update(1.0f / 60.0f);
        }
        assert(stickyWorld.getStickyWeldCount() == 1);
        assert((dart.getPosition() - stuckPos).magnitude() < 0.05f);

        // 2) JSON round-trip preserves sticky settings & body-to-body sticky weld
        const std::string stickyJson = SceneSerializer::serializeToJson(stickyWorld);
        PhysicsWorld restoredSticky;
        SerializedSceneData restoredStickyData;
        restoredStickyData.clearAndReserve();
        assert(SceneSerializer::deserializeFromJson(stickyJson, restoredSticky, restoredStickyData));
        assert(restoredSticky.getBodies().size() == 2);
        assert(restoredSticky.getBodies()[1]->isSticky());
        assert(std::fabs(restoredSticky.getBodies()[1]->getStickyThreshold() - 1.0f) < 1e-3f);
        assert(std::fabs(restoredSticky.getBodies()[1]->getStickyBreakForce() - 45.0f) < 1e-3f);
        assert(restoredSticky.getWeldJoints().size() == 1);
        assert(restoredSticky.getWeldJoints()[0]->isStickyBond());

        // 3) Strong pulling force snaps the sticky weld free and activates cooldown
        dart.applyImpulse(Vector2(-15.0f, 0.0f));
        stickyWorld.update(1.0f / 60.0f);
        assert(stickyWorld.getStickyWeldCount() == 0);
        assert(stickyWorld.getWeldJoints().empty());
        // Pull away cleanly while cooldown prevents instant re-latching
        dart.applyImpulse(Vector2(-6.0f, 0.0f));
        for (int i = 0; i < 6; ++i)
        {
            stickyWorld.update(1.0f / 60.0f);
        }
        assert(dart.getPosition().x < stuckPos.x - 0.1f);
        assert(stickyWorld.getStickyWeldCount() == 0);

        // 4) Dynamic sticky body latching onto an infinite PlaneCollider (without adding extra world bodies)
        PhysicsWorld planeStickyWorld;
        planeStickyWorld.setGravity(Vector2(0.0f, 9.81f));
        PlaneCollider stickyFloor(Vector2(0.0f, -1.0f), -6.0f);
        RigidBody slime(1.0f, Vector2(0.0f, 4.5f), 0.35f, 0.1f);
        slime.setSticky(true);
        slime.setStickyThreshold(0.0f); // sticks on gentle touch
        slime.setStickyBreakForce(30.0f);
        slime.setStickyBreakTorque(15.0f);
        planeStickyWorld.addPlane(&stickyFloor);
        planeStickyWorld.addBody(&slime);

        for (int i = 0; i < 45; ++i)
        {
            planeStickyWorld.update(1.0f / 60.0f);
        }
        assert(planeStickyWorld.getBodies().size() == 1); // synthetic anchor stays hidden from world bodies
        assert(planeStickyWorld.getStickyWeldCount() == 1);

        // Plane-anchor sticky weld is cleanly omitted from JSON (no dangling -1 body index)
        const std::string planeJson = SceneSerializer::serializeToJson(planeStickyWorld);
        assert(planeJson.find("\"bodyB\": -1") == std::string::npos);

        // Detach helper clears bond and triggers cooldown
        assert(planeStickyWorld.detachStickyWelds(&slime) == 1);
        assert(planeStickyWorld.getStickyWeldCount() == 0);

        // Re-latch and verify removeBody cleans up owned sticky welds & plane anchors cleanly
        for (int i = 0; i < 35; ++i)
        {
            planeStickyWorld.update(1.0f / 60.0f);
        }
        assert(planeStickyWorld.getStickyWeldCount() == 1);
        planeStickyWorld.removeBody(&slime);
        assert(planeStickyWorld.getStickyWeldCount() == 0);
        assert(planeStickyWorld.getWeldJoints().empty());
    }

    // Test 74: 2D SPH Fluid & Granular Particle Solver (Water, Oil, Lava, Sand, two-way rigid & chain coupling, JSON)
    {
        PhysicsWorld sphWorld;
        sphWorld.setGravity(Vector2(0.0f, 9.81f));

        // 1) Walled tank with mixed Water, Oil, and Lava for containment, stability & stratification
        PlaneCollider floorP(Vector2(0.0f, -1.0f), -8.0f);
        PlaneCollider leftW(Vector2(1.0f, 0.0f), -2.5f);
        PlaneCollider rightW(Vector2(-1.0f, 0.0f), -2.5f);
        sphWorld.addPlane(&floorP);
        sphWorld.addPlane(&leftW);
        sphWorld.addPlane(&rightW);

        SPHFluid& sph = sphWorld.getSPHFluid();
        // Mix Water & Oil cleanly (separate Lava test below since Lava boils Water into steam!)
        const std::size_t waterAdded = sph.emitBlock(Vector2(0.0f, 6.9f), 14, 6, 0.105f, SPHMaterial::Water);
        const std::size_t oilAdded = sph.emitBlock(Vector2(0.0f, 6.1f), 14, 5, 0.105f, SPHMaterial::Oil);
        assert(waterAdded == 84 && oilAdded == 70);
        assert(sph.size() == 154);

        for (int i = 0; i < 120; ++i)
        {
            sphWorld.update(1.0f / 60.0f);
        }

        float sumYWater = 0.0f, sumYOil = 0.0f;
        int cW = 0, cO = 0;
        for (const SPHParticle& p : sph.getParticles())
        {
            assert(std::isfinite(p.position.x) && std::isfinite(p.position.y));
            assert(std::isfinite(p.velocity.x) && std::isfinite(p.velocity.y));
            assert(p.position.y <= 8.05f);
            assert(p.position.x >= -2.55f && p.position.x <= 2.55f);
            if (p.material == SPHMaterial::Water) { sumYWater += p.position.y; ++cW; }
            else if (p.material == SPHMaterial::Oil) { sumYOil += p.position.y; ++cO; }
        }
        const float avgWaterY = sumYWater / static_cast<float>(cW);
        const float avgOilY = sumYOil / static_cast<float>(cO);
        // Smaller y = higher up (screen-down coords): Oil floats cleanly above Water!
        assert(avgOilY < avgWaterY);

        // 2) JSON round-trip persistence for SPH particles
        const std::string sphJson = SceneSerializer::serializeToJson(sphWorld);
        PhysicsWorld restoredSph;
        SerializedSceneData restoredSphData;
        restoredSphData.clearAndReserve();
        assert(SceneSerializer::deserializeFromJson(sphJson, restoredSph, restoredSphData));
        assert(restoredSph.getSPHFluid().size() == 154);
        assert(restoredSph.getSPHFluid().getParticles()[0].material == SPHMaterial::Water);
        assert(restoredSph.getSPHFluid().getParticles()[84].material == SPHMaterial::Oil);

        // 3) Granular Sand forms narrower heap than Water
        PhysicsWorld sandWorld;
        sandWorld.setGravity(Vector2(0.0f, 9.81f));
        PlaneCollider wideFloor(Vector2(0.0f, -1.0f), -6.0f);
        sandWorld.addPlane(&wideFloor);
        sandWorld.getSPHFluid().emitBlock(Vector2(0.0f, 5.2f), 12, 8, 0.10f, SPHMaterial::Sand);

        PhysicsWorld spreadWaterWorld;
        spreadWaterWorld.setGravity(Vector2(0.0f, 9.81f));
        spreadWaterWorld.addPlane(&wideFloor);
        spreadWaterWorld.getSPHFluid().emitBlock(Vector2(0.0f, 5.2f), 12, 8, 0.10f, SPHMaterial::Water);

        for (int i = 0; i < 120; ++i)
        {
            sandWorld.update(1.0f / 60.0f);
            spreadWaterWorld.update(1.0f / 60.0f);
        }
        auto computeSpreadX = [](const SPHFluid& f)
        {
            float minX = 1e9f, maxX = -1e9f;
            for (const SPHParticle& p : f.getParticles())
            {
                minX = std::min(minX, p.position.x);
                maxX = std::max(maxX, p.position.x);
            }
            return maxX - minX;
        };
        assert(computeSpreadX(sandWorld.getSPHFluid()) < computeSpreadX(spreadWaterWorld.getSPHFluid()));

        // 4) Two-way coupling: falling SPH stream wakes sleeping body & imparts momentum
        PhysicsWorld coupleWorld;
        coupleWorld.setGravity(Vector2(0.0f, 9.81f));
        coupleWorld.setSleepingEnabled(true);
        RigidBody targetBox(1.5f, Vector2(0.0f, 4.0f), OBBCollider(0.8f, 0.4f), 0.25f, 0.1f);
        targetBox.setAwake(false);
        coupleWorld.addBody(&targetBox);
        coupleWorld.getSPHFluid().emitStream(Vector2(0.0f, 2.5f), 0.25f, 24, SPHMaterial::Water, Vector2(0.0f, 4.0f));
        for (int i = 0; i < 20; ++i)
        {
            coupleWorld.update(1.0f / 60.0f);
        }
        assert(targetBox.isAwake());
        assert(targetBox.getVelocity().magnitude() > 0.05f);

        // 5) ChainCollider bowl containment
        PhysicsWorld bowlWorld;
        bowlWorld.setGravity(Vector2(0.0f, 9.81f));
        ChainCollider bowl({
            Vector2(-2.5f, -1.5f),
            Vector2(-1.8f, 0.6f),
            Vector2(0.0f, 1.0f),
            Vector2(1.8f, 0.6f),
            Vector2(2.5f, -1.5f)
        }, false, false);
        RigidBody bowlBody(0.0f, Vector2(0.0f, 5.0f), bowl, 0.0f, 0.1f);
        bowlWorld.addBody(&bowlBody);
        bowlWorld.getSPHFluid().emitBlock(Vector2(0.0f, 4.3f), 12, 6, 0.10f, SPHMaterial::Water);
        for (int i = 0; i < 120; ++i)
        {
            bowlWorld.update(1.0f / 60.0f);
        }
        int insideBowl = 0;
        for (const SPHParticle& p : bowlWorld.getSPHFluid().getParticles())
        {
            if (p.position.y >= 3.5f && p.position.y <= 6.2f && std::fabs(p.position.x) <= 2.6f)
            {
                ++insideBowl;
            }
        }
        assert(insideBowl >= 60);
    }

    // Test 75: Electromagnetism (Electric Charge, Coulomb 1/r^2, Lorentz q(v x B), fracture conservation, JSON)
    {
        // 1) Coulomb repulsion (like charges push symmetrically apart)
        PhysicsWorld emRepel;
        emRepel.setGravity(Vector2(0.0f, 0.0f));
        emRepel.setCoulombConstant(25.0f);
        RigidBody p1(1.0f, Vector2(-1.0f, 0.0f), 0.3f, 0.2f);
        RigidBody p2(1.0f, Vector2(1.0f, 0.0f), 0.3f, 0.2f);
        p1.setElectricCharge(2.0f);
        p2.setElectricCharge(2.0f);
        emRepel.addBody(&p1);
        emRepel.addBody(&p2);
        for (int i = 0; i < 30; ++i)
        {
            emRepel.update(1.0f / 60.0f);
        }
        assert(p1.getPosition().x < -1.1f);
        assert(p2.getPosition().x > 1.1f);
        assert(std::fabs(p1.getVelocity().x + p2.getVelocity().x) < 1e-3f);

        // 2) Coulomb attraction (opposite charges pull together cleanly with softening)
        PhysicsWorld emAttract;
        emAttract.setGravity(Vector2(0.0f, 0.0f));
        emAttract.setCoulombConstant(25.0f);
        RigidBody a1(1.0f, Vector2(-1.2f, 0.0f), 0.3f, 0.1f);
        RigidBody a2(1.0f, Vector2(1.2f, 0.0f), 0.3f, 0.1f);
        a1.setElectricCharge(2.0f);
        a2.setElectricCharge(-2.0f);
        emAttract.addBody(&a1);
        emAttract.addBody(&a2);
        for (int i = 0; i < 40; ++i)
        {
            emAttract.update(1.0f / 60.0f);
        }
        assert(std::isfinite(a1.getPosition().x) && std::isfinite(a2.getPosition().x));
        assert((a2.getPosition().x - a1.getPosition().x) < 1.5f);

        // 3) Lorentz deflection: F = q (v x B), B = +1.5 (+Z out of screen) bends (+q, +vx) toward -Y
        PhysicsWorld lorentzWorld;
        lorentzWorld.setGravity(Vector2(0.0f, 0.0f));
        PhysicsWorld::MagneticField bField{ WorldAABB{ Vector2(-5.0f, -5.0f), Vector2(10.0f, 5.0f) }, 1.5f, true };
        lorentzWorld.addMagneticField(&bField);
        lorentzWorld.setCoulombConstant(18.0f);

        RigidBody ion(1.0f, Vector2(0.0f, 0.0f), 0.25f, 0.2f);
        ion.setElectricCharge(2.0f);
        ion.setLinearDamping(0.0f);
        ion.setVelocity(Vector2(5.0f, 0.0f));
        RigidBody neutral(1.0f, Vector2(0.0f, 2.0f), 0.25f, 0.2f);
        neutral.setElectricCharge(0.0f);
        neutral.setLinearDamping(0.0f);
        neutral.setVelocity(Vector2(5.0f, 0.0f));
        lorentzWorld.addBody(&ion);
        lorentzWorld.addBody(&neutral);

        for (int i = 0; i < 15; ++i)
        {
            lorentzWorld.update(1.0f / 60.0f);
        }
        assert(ion.getVelocity().y < -0.5f); // bent downward in math Y (negative Y)
        assert(std::fabs(ion.getVelocity().magnitude() - 5.0f) < 0.35f); // speed nearly conserved
        assert(std::fabs(neutral.getVelocity().y) < 1e-4f); // neutral passes straight through

        // 4) JSON round-trip for coulombConstant, electricCharge, and magneticFields
        const std::string emJson = SceneSerializer::serializeToJson(lorentzWorld);
        PhysicsWorld restoredEm;
        SerializedSceneData restoredEmData;
        restoredEmData.clearAndReserve();
        assert(SceneSerializer::deserializeFromJson(emJson, restoredEm, restoredEmData));
        assert(std::fabs(restoredEm.getCoulombConstant() - 18.0f) < 1e-3f);
        assert(restoredEm.getMagneticFields().size() == 1);
        assert(std::fabs(restoredEm.getMagneticFields()[0]->strengthB - 1.5f) < 1e-3f);
        assert(std::fabs(restoredEm.getBodies()[0]->getElectricCharge() - 2.0f) < 1e-3f);

        // 5) Fracture charge conservation
        PhysicsWorld fracEm;
        std::vector<RigidBody> fracStorage;
        fracStorage.reserve(24);
        fracStorage.emplace_back(4.0f, Vector2(0.0f, 0.0f), OBBCollider(1.2f, 0.8f), 0.0f, 0.2f);
        RigidBody* chargedBlock = &fracStorage.back();
        chargedBlock->setFracturable(true);
        chargedBlock->setFractureShardCount(5);
        chargedBlock->setElectricCharge(6.0f);
        fracEm.addBody(chargedBlock);
        fracEm.queueFracture(chargedBlock, Vector2(0.0f, 0.0f), Vector2(1.0f, 0.0f), 20.0f);
        std::vector<PhysicsWorld::FractureResult> fracResults;
        assert(fracEm.processPendingFractures(fracStorage, &fracResults) == 1);
        float totalCharge = 0.0f;
        for (const RigidBody* sh : fracResults[0].shards)
        {
            totalCharge += sh->getElectricCharge();
        }
        assert(std::fabs(totalCharge - 6.0f) < 1e-3f);
    }

    // Test 76: Linked Portal Pairs & Localized Time-Dilation Zones
    {
        // 1) Portal A (facing -X) -> Portal B (facing -Y upward): momentum conserved & orientation rotated
        PhysicsWorld portalWorld;
        portalWorld.setGravity(Vector2(0.0f, 0.0f));
        PhysicsWorld::PortalPair pp;
        pp.centerA = Vector2(2.0f, 0.0f);
        pp.normalA = Vector2(-1.0f, 0.0f);
        pp.halfLengthA = 1.2f;
        pp.centerB = Vector2(8.0f, 4.0f);
        pp.normalB = Vector2(0.0f, -1.0f);
        pp.halfLengthB = 1.2f;
        pp.enabled = true;
        pp.bidirectional = true;
        pp.exitSpeedBoost = 1.0f;
        portalWorld.addPortalPair(&pp);

        RigidBody runner(1.0f, Vector2(0.0f, 0.0f), 0.35f, 0.2f);
        runner.setLinearDamping(0.0f);
        runner.setVelocity(Vector2(10.0f, 0.0f));
        portalWorld.addBody(&runner);

        for (int i = 0; i < 20; ++i)
        {
            portalWorld.update(1.0f / 60.0f);
        }
        // Should have teleported out of Portal B moving straight upward (-Y) near x=8, speed=10
        assert(runner.getPosition().x > 7.5f && runner.getPosition().x < 8.5f);
        assert(runner.getPosition().y < 4.0f);
        assert(runner.getVelocity().y < -9.5f);
        assert(std::fabs(runner.getVelocity().magnitude() - 10.0f) < 0.05f);
        assert(std::fabs(runner.getRotation() - (-1.5707963f)) < 0.05f);

        // 2) Exit speed boost (1.5x)
        pp.exitSpeedBoost = 1.5f;
        RigidBody booster(1.0f, Vector2(1.0f, 0.0f), 0.35f, 0.2f);
        booster.setLinearDamping(0.0f);
        booster.setVelocity(Vector2(8.0f, 0.0f));
        portalWorld.addBody(&booster);
        for (int i = 0; i < 12; ++i)
        {
            portalWorld.update(1.0f / 60.0f);
        }
        assert(std::fabs(booster.getVelocity().magnitude() - 12.0f) < 0.05f);

        // 3) Localized Time-Dilation Zones (0.25x slow-mo, 1.0x normal, 2.5x fast-forward)
        PhysicsWorld tzWorld;
        tzWorld.setGravity(Vector2(0.0f, 0.0f));
        PhysicsWorld::TimeZone slowZone{ WorldAABB{ Vector2(-2.0f, -2.0f), Vector2(10.0f, 2.0f) }, 0.25f, true };
        PhysicsWorld::TimeZone fastZone{ WorldAABB{ Vector2(-2.0f, 8.0f), Vector2(10.0f, 12.0f) }, 2.5f, true };
        tzWorld.addTimeZone(&slowZone);
        tzWorld.addTimeZone(&fastZone);

        RigidBody bSlow(1.0f, Vector2(0.0f, 0.0f), 0.25f, 0.1f);
        RigidBody bNorm(1.0f, Vector2(0.0f, 5.0f), 0.25f, 0.1f);
        RigidBody bFast(1.0f, Vector2(0.0f, 10.0f), 0.25f, 0.1f);
        bSlow.setLinearDamping(0.0f); bSlow.setVelocity(Vector2(2.0f, 0.0f));
        bNorm.setLinearDamping(0.0f); bNorm.setVelocity(Vector2(2.0f, 0.0f));
        bFast.setLinearDamping(0.0f); bFast.setVelocity(Vector2(2.0f, 0.0f));
        tzWorld.addBody(&bSlow);
        tzWorld.addBody(&bNorm);
        tzWorld.addBody(&bFast);

        for (int i = 0; i < 60; ++i)
        {
            tzWorld.update(1.0f / 60.0f);
        }
        assert(std::fabs(bSlow.getPosition().x - 0.5f) < 0.05f);
        assert(std::fabs(bNorm.getPosition().x - 2.0f) < 0.05f);
        assert(std::fabs(bFast.getPosition().x - 5.0f) < 0.05f);

        // 4) JSON round-trip persistence for portalPairs and timeZones
        tzWorld.addPortalPair(&pp);
        const std::string tzJson = SceneSerializer::serializeToJson(tzWorld);
        PhysicsWorld restoredTz;
        SerializedSceneData restoredTzData;
        restoredTzData.clearAndReserve();
        assert(SceneSerializer::deserializeFromJson(tzJson, restoredTz, restoredTzData));
        assert(restoredTz.getPortalPairs().size() == 1);
        assert(std::fabs(restoredTz.getPortalPairs()[0]->exitSpeedBoost - 1.5f) < 1e-3f);
        assert(restoredTz.getTimeZones().size() == 2);
        assert(std::fabs(restoredTz.getTimeZones()[0]->timeScale - 0.25f) < 1e-3f);
        assert(std::fabs(restoredTz.getTimeZones()[1]->timeScale - 2.5f) < 1e-3f);
    }

    // Test 77: Temperature, Ignition, Lava Heating & Chain-Reaction Explosive Barrels
    {
        // 1) Passive ambient cooling toward 20C
        PhysicsWorld coolWorld;
        coolWorld.setGravity(Vector2(0.0f, 0.0f));
        RigidBody hot(1.0f, Vector2(0.0f, 0.0f), 0.3f, 0.2f);
        hot.setTemperature(400.0f);
        coolWorld.addBody(&hot);
        for (int i = 0; i < 60; ++i)
        {
            coolWorld.update(1.0f / 60.0f);
        }
        assert(hot.getTemperature() < 340.0f && hot.getTemperature() > 20.0f);

        // 1b) Regression: resting bodies on a static floor must stay cool (no phantom glow)
        PhysicsWorld restHeatWorld;
        restHeatWorld.setGravity(Vector2(0.0f, 9.81f));
        RigidBody floorBody(0.0f, Vector2(0.0f, 5.0f), OBBCollider(6.0f, 0.5f), 0.0f, 0.1f);
        RigidBody restingBox(2.0f, Vector2(0.0f, 4.0f), OBBCollider(0.5f, 0.5f), 0.0f, 0.05f);
        restHeatWorld.addBody(&floorBody);
        restHeatWorld.addBody(&restingBox);
        for (int i = 0; i < 180; ++i)
        {
            restHeatWorld.update(1.0f / 60.0f);
        }
        assert(floorBody.getTemperature() <= 21.0f);
        assert(restingBox.getTemperature() < 35.0f);

        // 2) Fire spread between adjacent flammable crates
        PhysicsWorld fireWorld;
        fireWorld.setGravity(Vector2(0.0f, 0.0f));
        RigidBody c1(1.0f, Vector2(0.0f, 0.0f), 0.4f, 0.2f);
        RigidBody c2(1.0f, Vector2(1.2f, 0.0f), 0.4f, 0.2f);
        c1.setFlammable(true); c1.setIgnitionTemp(200.0f); c1.setTemperature(250.0f);
        c2.setFlammable(true); c2.setIgnitionTemp(200.0f); c2.setTemperature(20.0f);
        fireWorld.addBody(&c1);
        fireWorld.addBody(&c2);
        for (int i = 0; i < 240; ++i)
        {
            fireWorld.update(1.0f / 60.0f);
        }
        assert(c1.isBurning());
        assert(c2.isBurning());

        // 3) Chain-reaction explosive barrels (b1 -> b2 -> b3)
        PhysicsWorld chainWorld;
        chainWorld.setGravity(Vector2(0.0f, 0.0f));
        RigidBody b1(2.0f, Vector2(0.0f, 0.0f), 0.4f, 0.2f);
        RigidBody b2(2.0f, Vector2(2.0f, 0.0f), 0.4f, 0.2f);
        RigidBody b3(2.0f, Vector2(4.0f, 0.0f), 0.4f, 0.2f);
        for (RigidBody* b : { &b1, &b2, &b3 })
        {
            b->setExplosive(true);
            b->setIgnitionTemp(200.0f);
            b->setExplosiveRadius(4.8f);
            b->setExplosiveStrength(16.0f);
            b->setExplosiveFuse(0.25f);
            chainWorld.addBody(b);
        }
        b1.setTemperature(260.0f); // spark barrel 1

        int totalBlasts = 0;
        for (int i = 0; i < 120; ++i)
        {
            chainWorld.update(1.0f / 60.0f);
            totalBlasts += static_cast<int>(chainWorld.drainThermalBlastEvents().size());
        }
        assert(totalBlasts == 3);
        assert(!b1.isExplosive() && !b2.isExplosive() && !b3.isExplosive());
        assert(b3.getVelocity().magnitude() > 0.2f);

        // 4) SPH Lava heats a nearby flammable body past ignition
        PhysicsWorld lavaHeatWorld;
        lavaHeatWorld.setGravity(Vector2(0.0f, 0.0f));
        RigidBody crate(1.0f, Vector2(0.0f, 0.0f), 0.5f, 0.2f);
        crate.setFlammable(true);
        crate.setIgnitionTemp(150.0f);
        crate.setTemperature(20.0f);
        lavaHeatWorld.addBody(&crate);
        lavaHeatWorld.getSPHFluid().emitBlock(Vector2(0.0f, 0.65f), 4, 2, 0.16f, SPHMaterial::Lava);
        for (int i = 0; i < 90; ++i)
        {
            lavaHeatWorld.update(1.0f / 60.0f);
        }
        assert(crate.isBurning());

        // 5) JSON round-trip persistence for thermal & explosive properties
        const std::string thJson = SceneSerializer::serializeToJson(lavaHeatWorld);
        PhysicsWorld restoredTh;
        SerializedSceneData restoredThData;
        restoredThData.clearAndReserve();
        assert(SceneSerializer::deserializeFromJson(thJson, restoredTh, restoredThData));
        assert(restoredTh.getBodies()[0]->isFlammable());
        assert(restoredTh.getBodies()[0]->isBurning());
        assert(std::fabs(restoredTh.getBodies()[0]->getIgnitionTemp() - 150.0f) < 1e-2f);
    }

    // Test 78: No-Code Trigger Wiring & Playable Game Mode
    {
        // 1) SensorEnter -> DetonateBlast
        PhysicsWorld trigWorld;
        trigWorld.setGravity(Vector2(0.0f, 0.0f));
        RigidBody zone(0.0f, Vector2(0.0f, 0.0f), 1.0f, 0.0f);
        zone.setSensor(true);
        RigidBody target(1.0f, Vector2(0.6f, 0.0f), 0.3f, 0.2f);
        target.setVelocity(Vector2(-2.0f, 0.0f));
        trigWorld.addBody(&zone);
        trigWorld.addBody(&target);

        PhysicsWorld::TriggerRule sensorRule;
        sensorRule.eventType = PhysicsWorld::TriggerEventType::SensorEnter;
        sensorRule.actionType = PhysicsWorld::TriggerActionType::DetonateBlast;
        sensorRule.sourceBody = &zone;
        sensorRule.targetBody = &target;
        sensorRule.actionValue = 20.0f;
        sensorRule.oneShot = true;
        trigWorld.addTriggerRule(&sensorRule);

        int blastCount = 0;
        for (int i = 0; i < 15; ++i)
        {
            trigWorld.update(1.0f / 60.0f);
            blastCount += static_cast<int>(trigWorld.drainThermalBlastEvents().size());
        }
        assert(sensorRule.fired);
        assert(blastCount == 1);

        // 2) KeyPressed (Space = 4) -> SpawnImpulse (jump upward in screen-down -Y)
        PhysicsWorld keyWorld;
        keyWorld.setGravity(Vector2(0.0f, 9.81f));
        RigidBody player(1.0f, Vector2(0.0f, 0.0f), 0.35f, 0.2f);
        keyWorld.addBody(&player);
        PhysicsWorld::TriggerRule jumpRule;
        jumpRule.eventType = PhysicsWorld::TriggerEventType::KeyPressed;
        jumpRule.actionType = PhysicsWorld::TriggerActionType::SpawnImpulse;
        jumpRule.targetBody = &player;
        jumpRule.keyCode = 4;
        jumpRule.actionValue = 8.0f;
        keyWorld.addTriggerRule(&jumpRule);

        keyWorld.setTriggerKeyState(4, true);
        keyWorld.update(1.0f / 60.0f);
        assert(player.getVelocity().y < -5.0f);
        keyWorld.setTriggerKeyState(4, false);

        // 3) TimerInterval -> SetMotorSpeed on a connected RevoluteJoint
        PhysicsWorld motorWorld;
        motorWorld.setGravity(Vector2(0.0f, 0.0f));
        RigidBody pin(0.0f, Vector2(0.0f, 0.0f), 0.1f, 0.1f);
        RigidBody arm(1.0f, Vector2(1.0f, 0.0f), OBBCollider(0.5f, 0.2f), 0.0f, 0.1f);
        RevoluteJoint hinge(&pin, &arm, Vector2(0.0f, 0.0f), false);
        motorWorld.addBody(&pin);
        motorWorld.addBody(&arm);
        motorWorld.addRevoluteJoint(&hinge);

        PhysicsWorld::TriggerRule timerRule;
        timerRule.eventType = PhysicsWorld::TriggerEventType::TimerInterval;
        timerRule.actionType = PhysicsWorld::TriggerActionType::SetMotorSpeed;
        timerRule.targetBody = &arm;
        timerRule.threshold = 0.25f;
        timerRule.actionValue = 6.0f;
        timerRule.oneShot = true;
        motorWorld.addTriggerRule(&timerRule);

        for (int i = 0; i < 25; ++i)
        {
            motorWorld.update(1.0f / 60.0f);
        }
        assert(timerRule.fired);
        assert(hinge.isMotorEnabled());
        assert(std::fabs(hinge.getMotorSpeed() - 6.0f) < 1e-3f);

        // 4) JSON round-trip persistence for triggerRules
        const std::string trJson = SceneSerializer::serializeToJson(trigWorld);
        PhysicsWorld restoredTr;
        SerializedSceneData restoredTrData;
        restoredTrData.clearAndReserve();
        assert(SceneSerializer::deserializeFromJson(trJson, restoredTr, restoredTrData));
        assert(restoredTr.getTriggerRules().size() == 1);
        assert(restoredTr.getTriggerRules()[0]->eventType == PhysicsWorld::TriggerEventType::SensorEnter);
        assert(restoredTr.getTriggerRules()[0]->actionType == PhysicsWorld::TriggerActionType::DetonateBlast);
        assert(restoredTr.getTriggerRules()[0]->oneShot);
    }

    // Test 79: PhysicsAssembler Templates (Ragdoll, Rover, 2-Stage Rocket) & 2-Bone IK Robotic Arm
    {
        // 1) Ragdoll: 11 bodies, 10 angle-limited revolute joints, simulates cleanly
        PhysicsWorld rdWorld;
        rdWorld.setGravity(Vector2(0.0f, 9.81f));
        PlaneCollider rdFloor(Vector2(0.0f, -1.0f), -6.0f);
        rdWorld.addPlane(&rdFloor);
        std::vector<RigidBody> rdBodies; rdBodies.reserve(32);
        std::vector<RevoluteJoint> rdJoints; rdJoints.reserve(32);
        const RagdollHandle rd = PhysicsAssembler::spawnRagdoll(rdWorld, rdBodies, rdJoints, Vector2(0.0f, 2.0f));
        assert(rd.bodies.size() == 11);
        assert(rd.joints.size() == 10);
        for (int i = 0; i < 60; ++i) rdWorld.update(1.0f / 60.0f);
        for (const RigidBody* b : rd.bodies)
        {
            assert(std::isfinite(b->getPosition().x) && std::isfinite(b->getPosition().y));
        }

        // 2) Suspension Rover: motorized wheels propel chassis forward
        PhysicsWorld rvWorld;
        rvWorld.setGravity(Vector2(0.0f, 9.81f));
        PlaneCollider rvFloor(Vector2(0.0f, -1.0f), -4.0f, 0.1f, 1.2f, 1.0f);
        rvWorld.addPlane(&rvFloor);
        std::vector<RigidBody> rvBodies; rvBodies.reserve(16);
        std::vector<WheelJoint> rvWheels; rvWheels.reserve(8);
        const RoverHandle rv = PhysicsAssembler::spawnSuspensionRover(rvWorld, rvBodies, rvWheels, Vector2(0.0f, 2.8f), 7.0f);
        assert(rv.chassis != nullptr && rv.rearJoint != nullptr && rv.frontJoint != nullptr);
        for (int i = 0; i < 90; ++i) rvWorld.update(1.0f / 60.0f);
        assert(rv.chassis->getPosition().x > 1.0f);

        // 3) 2-Bone IK Robotic Arm converges physically onto target
        PhysicsWorld armWorld;
        armWorld.setGravity(Vector2(0.0f, 0.0f));
        std::vector<RigidBody> armBodies; armBodies.reserve(16);
        std::vector<RevoluteJoint> armJoints; armJoints.reserve(8);
        RoboticArmHandle arm = PhysicsAssembler::spawnRoboticArm(armWorld, armBodies, armJoints, Vector2(0.0f, 0.0f), 1.4f, 1.25f);
        arm.target = Vector2(1.4f, -1.3f);
        arm.ikEnabled = true;
        for (int i = 0; i < 150; ++i)
        {
            PhysicsAssembler::updateRoboticArmIK(arm);
            armWorld.update(1.0f / 60.0f);
        }
        const Vector2 tipWorld = arm.foreArm->getWorldPoint(Vector2(arm.length2 * 0.5f, 0.0f));
        assert((tipWorld - arm.target).magnitude() < 0.35f);

        // 4) 2-Stage Rocket Assembly decouples cleanly on Stage 2 trigger
        PhysicsWorld rkWorld;
        rkWorld.setGravity(Vector2(0.0f, 0.0f));
        std::vector<RigidBody> rkBodies; rkBodies.reserve(16);
        std::vector<WeldJoint> rkWelds; rkWelds.reserve(8);
        std::vector<PhysicsWorld::BodyThruster> rkThrusters; rkThrusters.reserve(8);
        std::vector<PhysicsWorld::StageDecoupler> rkDecouplers; rkDecouplers.reserve(8);
        const RocketAssemblyHandle rk = PhysicsAssembler::spawnRocketAssembly(rkWorld, rkBodies, rkWelds, rkThrusters, rkDecouplers, Vector2(0.0f, 0.0f));
        assert(rk.stage1 != nullptr && rk.stage2 != nullptr && rk.decouplerWeld != nullptr);
        assert(!rk.decouplerWeld->isBroken());
        rkWorld.triggerRocketStage(2);
        assert(rk.decouplerWeld->isBroken());
        assert(rk.thruster2->enabled);
    }

    // Test 80: Multi-Layer VFX Particles, Motion Trails & CSV Telemetry Export
    {
        VFXSystem vfxSys;
        vfxSys.emitExhaustPlume(Vector2(0.0f, 0.0f), Vector2(0.0f, 1.0f), 1.2f, true);
        vfxSys.emitSparks(Vector2(1.0f, 0.0f), Vector2(0.0f, -1.0f), 10, 6.0f);
        vfxSys.emitDust(Vector2(-1.0f, 0.0f), 0.8f, 8);
        vfxSys.emitSplash(Vector2(2.0f, 0.0f), 6);
        assert(vfxSys.getParticleCount() > 20);

        for (int i = 0; i < 10; ++i)
        {
            vfxSys.update(1.0f / 60.0f, Vector2(0.0f, 9.81f));
        }
        assert(vfxSys.getParticleCount() > 0);
        // Step past all particle lifetimes
        for (int i = 0; i < 120; ++i)
        {
            vfxSys.update(1.0f / 60.0f, Vector2(0.0f, 9.81f));
        }
        assert(vfxSys.getParticleCount() == 0);

        // Motion trail skips jitter, caps length at kMaxTrailPoints, and removes body cleanly
        RigidBody rocket(2.0f, Vector2(0.0f, 0.0f), 0.3f, 0.2f);
        vfxSys.recordTrailPoint(&rocket, Vector2(0.0f, 0.0f), 0.0f);
        vfxSys.recordTrailPoint(&rocket, Vector2(0.01f, 0.01f), 0.1f); // skipped jitter
        assert(vfxSys.getTrails().at(&rocket).points.size() == 1);
        for (int i = 1; i <= 120; ++i)
        {
            vfxSys.recordTrailPoint(&rocket, Vector2(static_cast<float>(i) * 0.2f, 0.0f), 4.0f);
        }
        assert(vfxSys.getTrails().at(&rocket).points.size() == VFXSystem::kMaxTrailPoints);
        vfxSys.removeTrailForBody(&rocket);
        assert(vfxSys.getTrailCount() == 0);

        // CSV export writes valid header & body state row
        const std::string csvPath = "test_vfx_export_tmp.csv";
        rocket.setTemperature(125.0f);
        rocket.setElectricCharge(-2.5f);
        std::vector<RigidBody*> csvBodies = { &rocket };
        assert(VFXSystem::exportBodyStateCSV(csvPath, 1.5f, csvBodies));
        {
            std::ifstream check(csvPath);
            std::string header, row;
            assert(std::getline(check, header));
            assert(std::getline(check, row));
            assert(header.find("temperature_c") != std::string::npos);
            assert(row.find("125.0000") != std::string::npos);
            assert(row.find("-2.5000") != std::string::npos);
        }
        std::remove(csvPath.c_str());
    }

    // Test 81: Fluid Phase Reactions (Water+Lava Steam, Oil+Lava Fire, Quantity-Based Extinguishing)
    {
        // 1) Water poured onto Lava boils into white steam vapor reactions
        PhysicsWorld steamWorld;
        steamWorld.setGravity(Vector2(0.0f, 0.0f));
        steamWorld.getSPHFluid().emitBlock(Vector2(0.0f, 0.0f), 4, 2, 0.10f, SPHMaterial::Lava);
        steamWorld.getSPHFluid().emitBlock(Vector2(0.0f, -0.14f), 3, 2, 0.10f, SPHMaterial::Water);
        int steamEvents = 0;
        for (int i = 0; i < 40; ++i)
        {
            steamWorld.update(1.0f / 60.0f);
            for (const SPHReactionEvent& rx : steamWorld.getSPHFluid().drainReactionEvents())
            {
                if (rx.type == SPHReactionType::Steam) ++steamEvents;
            }
        }
        assert(steamEvents > 0);
        assert(steamWorld.getSPHFluid().size() < 14); // water evaporated!

        // 2) Oil touching Lava catches fire
        PhysicsWorld oilFireWorld;
        oilFireWorld.setGravity(Vector2(0.0f, 0.0f));
        oilFireWorld.getSPHFluid().emitBlock(Vector2(0.0f, 0.0f), 4, 2, 0.10f, SPHMaterial::Lava);
        oilFireWorld.getSPHFluid().emitBlock(Vector2(0.0f, -0.14f), 3, 2, 0.10f, SPHMaterial::Oil);
        for (int i = 0; i < 40; ++i)
        {
            oilFireWorld.update(1.0f / 60.0f);
        }
        bool anyOilBurning = false;
        for (const SPHParticle& p : oilFireWorld.getSPHFluid().getParticles())
        {
            if (p.material == SPHMaterial::Oil && p.burning) anyOilBurning = true;
        }
        assert(anyOilBurning);

        // 3) Small amount of water on a big fire evaporates while fire KEEPS burning
        PhysicsWorld smallWaterWorld;
        smallWaterWorld.setGravity(Vector2(0.0f, 0.0f));
        RigidBody bigFire(2.0f, Vector2(0.0f, 0.0f), OBBCollider(0.6f, 0.6f), 0.0f, 0.1f);
        bigFire.setFlammable(true);
        bigFire.setIgnitionTemp(200.0f);
        bigFire.setTemperature(450.0f);
        bigFire.setBurning(true);
        bigFire.setBurnTimer(8.0f);
        smallWaterWorld.addBody(&bigFire);
        smallWaterWorld.getSPHFluid().addParticle(Vector2(0.0f, -0.7f), SPHMaterial::Water);
        for (int i = 0; i < 40; ++i)
        {
            smallWaterWorld.update(1.0f / 60.0f);
        }
        assert(bigFire.isBurning()); // 1 drop couldn't put it out!
        assert(smallWaterWorld.getSPHFluid().empty()); // drop boiled into steam!

        // 4) Large amount of water extinguishes the fire & leaves excess water pooled
        PhysicsWorld bigWaterWorld;
        bigWaterWorld.setGravity(Vector2(0.0f, 0.0f));
        RigidBody campFire(2.0f, Vector2(0.0f, 0.0f), OBBCollider(0.55f, 0.55f), 0.0f, 0.1f);
        campFire.setFlammable(true);
        campFire.setIgnitionTemp(200.0f);
        campFire.setTemperature(380.0f);
        campFire.setBurning(true);
        campFire.setBurnTimer(4.0f);
        bigWaterWorld.addBody(&campFire);
        bigWaterWorld.getSPHFluid().emitBlock(Vector2(0.0f, -0.68f), 10, 4, 0.09f, SPHMaterial::Water);
        for (int i = 0; i < 60; ++i)
        {
            bigWaterWorld.update(1.0f / 60.0f);
        }
        assert(!campFire.isBurning()); // extinguished!
        assert(!bigWaterWorld.getSPHFluid().empty()); // excess water remains!
    }

    std::cout << "All extended PhysicsWorld tests passed!\n";

    return 0;
}
