#include <cassert>
#include <cmath>
#include <iostream>
#include <stdexcept>

#include "Physics/DistanceJoint.h"
#include "Physics/PhysicsWorld.h"
#include "Physics/RevoluteJoint.h"

namespace
{
    bool nearlyEqual(float a, float b, float eps = 0.001f)
    {
        return std::fabs(a - b) < eps;
    }
}

int main()
{
    // Test 1: DistanceJoint input validation and rotated local-world anchor mapping
    {
        RigidBody a(1.0f, Vector2(0.0f, 0.0f), OBBCollider(1.0f, 0.5f), 0.0f);
        RigidBody b(1.0f, Vector2(3.0f, 0.0f), OBBCollider(1.0f, 0.5f), 0.0f);

        bool threwSameBody = false;
        try
        {
            DistanceJoint bad(&a, &a, Vector2(0.0f, 0.0f), Vector2(1.0f, 0.0f));
            (void)bad;
        }
        catch (const std::invalid_argument&)
        {
            threwSameBody = true;
        }
        assert(threwSameBody);

        DistanceJoint rod(&a, &b, Vector2(0.5f, 0.0f), Vector2(2.5f, 0.0f));
        assert(nearlyEqual(rod.getRestLength(), 2.0f));
        assert(nearlyEqual(rod.getWorldAnchorA().x, 0.5f));
        assert(nearlyEqual(rod.getWorldAnchorB().x, 2.5f));

        a.setRotation(3.14159265f * 0.5f);
        assert(nearlyEqual(rod.getWorldAnchorA().x, 0.0f));
        assert(nearlyEqual(rod.getWorldAnchorA().y, 0.5f));
    }

    // Test 2: Rigid DistanceJoint pendulum preserves rod length under gravity swing
    {
        PhysicsWorld world;
        world.setGravity(Vector2(0.0f, 9.8f));

        RigidBody pivot(0.0f, Vector2(0.0f, 0.0f), 0.2f);
        RigidBody bob(2.0f, Vector2(2.0f, 0.0f), 0.3f, 0.0f);
        world.addBody(&pivot);
        world.addBody(&bob);

        DistanceJoint rod(&pivot, &bob, pivot.getPosition(), bob.getPosition());
        world.addDistanceJoint(&rod);

        float maxLengthError = 0.0f;
        for (int step = 0; step < 180; ++step)
        {
            world.update(1.0f / 60.0f);
            const float currentLength =
                (rod.getWorldAnchorB() - rod.getWorldAnchorA()).magnitude();
            maxLengthError = std::max(
                maxLengthError,
                std::fabs(currentLength - 2.0f)
            );
        }

        assert(maxLengthError < 0.015f);
        assert(bob.getPosition().y > 0.5f);
    }

    // Test 3: Soft damped spring DistanceJoint settles to rest and sleeps
    {
        PhysicsWorld world;
        world.setGravity(Vector2(0.0f, 9.8f));

        RigidBody ceiling(0.0f, Vector2(0.0f, 0.0f), 0.2f);
        RigidBody mass(1.0f, Vector2(0.0f, 2.0f), 0.3f, 0.0f);
        mass.setLinearDamping(0.2f);
        world.addBody(&ceiling);
        world.addBody(&mass);

        DistanceJoint spring(
            &ceiling,
            &mass,
            ceiling.getPosition(),
            mass.getPosition(),
            2.5f,
            0.7f
        );
        spring.setRestLength(1.2f);
        world.addDistanceJoint(&spring);

        for (int step = 0; step < 240; ++step)
        {
            world.update(1.0f / 60.0f);
        }

        // Static equilibrium stretch delta = g / (2*pi*f)^2 ~= 9.8 / 246.74 ~= 0.0397 m
        const float settledLength =
            (spring.getWorldAnchorB() - spring.getWorldAnchorA()).magnitude();
        assert(settledLength > 1.22f && settledLength < 1.26f);
        assert(!mass.isAwake());
    }

    // Test 4: RevoluteJoint locks two overlapping bodies together without colliding
    {
        PhysicsWorld world;
        world.setGravity(Vector2(0.0f, 9.8f));

        RigidBody ceiling(0.0f, Vector2(0.0f, 0.0f), 0.2f);
        RigidBody link1(1.5f, Vector2(1.0f, 0.0f), OBBCollider(1.0f, 0.2f), 0.0f);
        RigidBody link2(1.5f, Vector2(3.0f, 0.0f), OBBCollider(1.0f, 0.2f), 0.0f);
        world.addBody(&ceiling);
        world.addBody(&link1);
        world.addBody(&link2);

        RevoluteJoint hinge1(&ceiling, &link1, Vector2(0.0f, 0.0f), false);
        RevoluteJoint hinge2(&link1, &link2, Vector2(2.0f, 0.0f), false);
        world.addRevoluteJoint(&hinge1);
        world.addRevoluteJoint(&hinge2);

        float maxAnchorError = 0.0f;
        float maxLink2Y = 0.0f;
        float minLink2X = link2.getPosition().x;
        for (int step = 0; step < 120; ++step)
        {
            world.update(1.0f / 60.0f);
            maxLink2Y = std::max(maxLink2Y, link2.getPosition().y);
            minLink2X = std::min(minLink2X, link2.getPosition().x);
            maxAnchorError = std::max(
                maxAnchorError,
                (hinge1.getWorldAnchorB() - hinge1.getWorldAnchorA()).magnitude()
            );
            maxAnchorError = std::max(
                maxAnchorError,
                (hinge2.getWorldAnchorB() - hinge2.getWorldAnchorA()).magnitude()
            );
        }

        assert(maxAnchorError < 0.015f);
        assert(maxLink2Y > 2.5f);
        assert(minLink2X < -2.0f);
    }

    // Test 5: RevoluteJoint motor drives hinged body toward target angular speed
    {
        PhysicsWorld world;
        world.setGravity(Vector2(0.0f, 0.0f));

        RigidBody hub(0.0f, Vector2(0.0f, 0.0f), 0.2f);
        RigidBody rotor(2.0f, Vector2(0.0f, 0.0f), OBBCollider(1.2f, 0.25f), 0.0f);
        world.addBody(&hub);
        world.addBody(&rotor);

        RevoluteJoint motor(&hub, &rotor, Vector2(0.0f, 0.0f), false);
        motor.enableMotor(true);
        motor.setMotorSpeed(3.0f);
        motor.setMaxMotorTorque(40.0f);
        world.addRevoluteJoint(&motor);

        for (int step = 0; step < 90; ++step)
        {
            world.update(1.0f / 60.0f);
        }

        assert(rotor.isAwake());
        assert(nearlyEqual(rotor.getAngularVelocity(), 3.0f, 0.05f));
    }

    // Test 6: Joint islands sleep together and propagate wakefulness on impulse
    {
        PhysicsWorld world;
        world.setGravity(Vector2(0.0f, 9.8f));

        PlaneCollider floor(Vector2(0.0f, -1.0f), -5.0f, 0.0f, 0.8f, 0.6f);
        world.addPlane(&floor);

        RigidBody bodyA(1.0f, Vector2(-1.0f, 4.5f), OBBCollider(0.5f, 0.5f), 0.0f);
        RigidBody bodyB(1.0f, Vector2(1.0f, 4.5f), OBBCollider(0.5f, 0.5f), 0.0f);
        world.addBody(&bodyA);
        world.addBody(&bodyB);

        DistanceJoint link(
            &bodyA,
            &bodyB,
            bodyA.getPosition(),
            bodyB.getPosition(),
            0.0f,
            0.0f,
            true
        );
        world.addDistanceJoint(&link);

        for (int step = 0; step < 90; ++step)
        {
            world.update(1.0f / 60.0f);
        }

        assert(!bodyA.isAwake());
        assert(!bodyB.isAwake());

        // Waking bodyA must wake bodyB across the joint on the next step
        bodyA.applyForce(Vector2(0.0f, -50.0f));
        world.update(1.0f / 60.0f);

        assert(bodyA.isAwake());
        assert(bodyB.isAwake());
    }

    std::cout << "All Joint tests passed!" << std::endl;
    return 0;
}
