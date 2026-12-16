#include <cassert>
#include <cmath>
#include <iostream>
#include <stdexcept>

#include "Physics/DistanceJoint.h"
#include "Physics/GearJoint.h"
#include "Physics/PhysicsWorld.h"
#include "Physics/PrismaticJoint.h"
#include "Physics/PulleyJoint.h"
#include "Physics/RevoluteJoint.h"
#include "Physics/WeldJoint.h"
#include "Physics/WheelJoint.h"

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

    // Test 7: RevoluteJoint angular limits stop rotation cleanly within [lower, upper]
    {
        PhysicsWorld world;
        world.setGravity(Vector2(0.0f, 9.8f));

        RigidBody hinge(0.0f, Vector2(0.0f, 0.0f), 0.2f);
        RigidBody door(1.5f, Vector2(1.0f, 0.0f), OBBCollider(1.0f, 0.2f), 0.0f);
        door.setAngularDamping(0.5f);
        world.addBody(&hinge);
        world.addBody(&door);

        RevoluteJoint limited(&hinge, &door, Vector2(0.0f, 0.0f), false);
        limited.setLimits(-0.3f, 0.4f);
        limited.enableLimit(true);
        world.addRevoluteJoint(&limited);

        float maxAngle = 0.0f;
        for (int step = 0; step < 180; ++step)
        {
            world.update(1.0f / 60.0f);
            maxAngle = std::max(maxAngle, limited.getJointAngle());
        }

        // Swings clockwise (+angle in SDL coords) and stops near +0.4 rad, then sleeps
        assert(maxAngle <= 0.43f);
        assert(limited.getJointAngle() >= 0.38f && limited.getJointAngle() <= 0.42f);
        assert(!door.isAwake());
    }

    // Test 8: Rigid WeldJoint locks both anchor position and relative orientation
    {
        PhysicsWorld world;
        world.setGravity(Vector2(0.0f, 9.8f));

        RigidBody wall(0.0f, Vector2(0.0f, 0.0f), OBBCollider(0.2f, 1.0f), 0.0f);
        RigidBody beam(2.0f, Vector2(1.2f, 0.0f), OBBCollider(1.0f, 0.2f), 0.0f);
        world.addBody(&wall);
        world.addBody(&beam);

        WeldJoint weld(&wall, &beam, Vector2(0.2f, 0.0f), 0.0f, 0.0f, false);
        world.addWeldJoint(&weld);

        for (int step = 0; step < 120; ++step)
        {
            world.update(1.0f / 60.0f);
        }

        const float anchorGap =
            (weld.getWorldAnchorB() - weld.getWorldAnchorA()).magnitude();
        const float angleDiff =
            std::fabs(beam.getRotation() - wall.getRotation() - weld.getReferenceAngle());

        assert(anchorGap < 0.01f);
        assert(angleDiff < 0.01f);
    }

    // Test 9: Flexible damped WeldJoint bends under gravity and settles into sleep
    {
        PhysicsWorld world;
        world.setGravity(Vector2(0.0f, 9.8f));

        RigidBody wall(0.0f, Vector2(0.0f, 0.0f), OBBCollider(0.2f, 1.0f), 0.0f);
        RigidBody plank(1.5f, Vector2(1.2f, 0.0f), OBBCollider(1.0f, 0.18f), 0.0f);
        plank.setLinearDamping(0.2f);
        plank.setAngularDamping(0.3f);
        world.addBody(&wall);
        world.addBody(&plank);

        WeldJoint softWeld(&wall, &plank, Vector2(0.2f, 0.0f), 2.5f, 0.6f, false);
        world.addWeldJoint(&softWeld);

        for (int step = 0; step < 240; ++step)
        {
            world.update(1.0f / 60.0f);
        }

        const float anchorGap =
            (softWeld.getWorldAnchorB() - softWeld.getWorldAnchorA()).magnitude();
        assert(anchorGap < 0.01f);
        assert(plank.getRotation() > 0.02f); // Noticeably bent downward
        assert(!plank.isAwake());
    }

    // Test 10: PrismaticJoint enforces 1-DOF rail sliding, limits, and linear motor
    {
        PhysicsWorld world;
        world.setGravity(Vector2(0.0f, 9.8f));

        RigidBody rail(0.0f, Vector2(0.0f, 0.0f), 0.2f);
        RigidBody carriage(1.5f, Vector2(0.0f, 0.0f), OBBCollider(0.4f, 0.25f), 0.5f);
        carriage.setLinearDamping(0.3f);
        world.addBody(&rail);
        world.addBody(&carriage);

        const float cosA = std::cos(0.5f);
        const float sinA = std::sin(0.5f);
        PrismaticJoint slider(
            &rail,
            &carriage,
            Vector2(0.0f, 0.0f),
            Vector2(cosA, sinA),
            false
        );
        slider.setLimits(0.0f, 1.2f);
        slider.enableLimit(true);
        world.addPrismaticJoint(&slider);

        for (int step = 0; step < 180; ++step)
        {
            world.update(1.0f / 60.0f);
        }

        // Slides smoothly down inclined rail and stops cleanly at upper limit 1.2 m
        const Vector2 d = carriage.getPosition() - rail.getPosition();
        const Vector2 perp(-sinA, cosA);
        assert(std::fabs(d.dot(perp)) < 0.01f);
        assert(nearlyEqual(carriage.getRotation(), 0.5f, 0.01f));
        assert(slider.getJointTranslation() >= 1.18f && slider.getJointTranslation() <= 1.22f);
        assert(!carriage.isAwake());

        // Enable linear motor to push carriage back up to lower limit 0.0 m
        slider.enableMotor(true);
        slider.setMotorSpeed(-2.0f);
        slider.setMaxMotorForce(50.0f);

        for (int step = 0; step < 90; ++step)
        {
            world.update(1.0f / 60.0f);
        }

        assert(carriage.isAwake());
        assert(slider.getJointTranslation() <= 0.02f && slider.getJointTranslation() >= -0.02f);
    }

    // Test 11: Combined WeldJoint + PrismaticJoint dynamic island sleeps cleanly
    {
        PhysicsWorld world;
        world.setGravity(Vector2(0.0f, 9.8f));

        PlaneCollider floor(Vector2(0.0f, -1.0f), -5.0f, 0.0f, 0.8f, 0.6f);
        world.addPlane(&floor);

        RigidBody base(2.0f, Vector2(0.0f, 4.5f), OBBCollider(0.6f, 0.5f), 0.0f);
        RigidBody welded(1.0f, Vector2(1.0f, 4.5f), OBBCollider(0.4f, 0.4f), 0.0f);
        RigidBody slider(1.0f, Vector2(0.0f, 3.8f), OBBCollider(0.3f, 0.3f), 0.0f);
        world.addBody(&base);
        world.addBody(&welded);
        world.addBody(&slider);

        WeldJoint weld(&base, &welded, Vector2(0.5f, 4.5f), 0.0f, 0.0f, false);
        PrismaticJoint piston(&base, &slider, Vector2(0.0f, 4.5f), Vector2(0.0f, -1.0f), false);
        piston.setLimits(0.0f, 0.7f);
        piston.enableLimit(true);

        world.addWeldJoint(&weld);
        world.addPrismaticJoint(&piston);

        for (int step = 0; step < 120; ++step)
        {
            world.update(1.0f / 60.0f);
        }

        assert(!base.isAwake() && !welded.isAwake() && !slider.isAwake());
    }

    // Test 12: PulleyJoint Atwood machine matches analytical acceleration a = (mA - mB)/(mA + mB) * g
    {
        PhysicsWorld world;
        world.setGravity(Vector2(0.0f, 10.0f));
        world.setSleepingEnabled(false);

        RigidBody blockA(3.0f, Vector2(-1.0f, 3.0f), 0.3f);
        RigidBody blockB(1.0f, Vector2(1.0f, 3.0f), 0.3f);
        world.addBody(&blockA);
        world.addBody(&blockB);

        PulleyJoint pulley(
            &blockA,
            &blockB,
            Vector2(-1.0f, 0.0f),
            Vector2(1.0f, 0.0f),
            Vector2(-1.0f, 3.0f),
            Vector2(1.0f, 3.0f),
            1.0f,
            true
        );
        world.addPulleyJoint(&pulley);

        // 30 steps = 0.5 s; a = (3 - 1)/(3 + 1) * 10 = 5.0 m/s^2 -> v = 2.5 m/s
        for (int step = 0; step < 30; ++step)
        {
            world.update(1.0f / 60.0f);
        }

        assert(nearlyEqual(blockA.getVelocity().y, 2.5f, 0.12f));
        assert(nearlyEqual(blockB.getVelocity().y, -2.5f, 0.12f));
        const float currentSum =
            pulley.getCurrentLengthA() + pulley.getRatio() * pulley.getCurrentLengthB();
        assert(nearlyEqual(currentSum, pulley.getConstantLength(), 0.02f));
    }

    // Test 13: PulleyJoint 2:1 mechanical advantage holds mA=1 kg vs mB=2 kg in equilibrium
    {
        PhysicsWorld world;
        world.setGravity(Vector2(0.0f, 9.8f));
        world.setSleepingEnabled(false);

        RigidBody lightBody(1.0f, Vector2(-1.0f, 3.0f), 0.25f);
        RigidBody heavyBody(2.0f, Vector2(1.0f, 3.0f), 0.25f);
        world.addBody(&lightBody);
        world.addBody(&heavyBody);

        PulleyJoint tackle(
            &lightBody,
            &heavyBody,
            Vector2(-1.0f, 0.0f),
            Vector2(1.0f, 0.0f),
            Vector2(-1.0f, 3.0f),
            Vector2(1.0f, 3.0f),
            2.0f,
            true
        );
        world.addPulleyJoint(&tackle);

        for (int step = 0; step < 60; ++step)
        {
            world.update(1.0f / 60.0f);
        }

        assert(std::fabs(lightBody.getVelocity().y) < 0.05f);
        assert(std::fabs(heavyBody.getVelocity().y) < 0.05f);
    }

    // Test 14: GearJoint couples two RevoluteJoints with inverse speed ratio -1/R
    {
        PhysicsWorld world;
        world.setGravity(Vector2(0.0f, 0.0f));

        RigidBody ground(0.0f, Vector2(0.0f, 0.0f), 0.2f);
        RigidBody gear1(1.0f, Vector2(-1.5f, 0.0f), 0.6f);
        RigidBody gear2(1.0f, Vector2(1.5f, 0.0f), 0.9f);
        world.addBody(&ground);
        world.addBody(&gear1);
        world.addBody(&gear2);

        RevoluteJoint rev1(&ground, &gear1, Vector2(-1.5f, 0.0f), false);
        rev1.enableMotor(true);
        rev1.setMotorSpeed(4.0f);
        rev1.setMaxMotorTorque(40.0f);

        RevoluteJoint rev2(&ground, &gear2, Vector2(1.5f, 0.0f), false);
        GearJoint gear(&rev1, &rev2, 2.0f, false);

        world.addRevoluteJoint(&rev1);
        world.addRevoluteJoint(&rev2);
        world.addGearJoint(&gear);

        for (int step = 0; step < 60; ++step)
        {
            world.update(1.0f / 60.0f);
        }

        assert(nearlyEqual(gear1.getAngularVelocity(), 4.0f, 0.05f));
        assert(nearlyEqual(gear2.getAngularVelocity(), -2.0f, 0.05f));
        assert(std::fabs(gear.getCurrentError()) < 0.02f);
    }

    // Test 15: GearJoint rack-and-pinion couples RevoluteJoint rotation to PrismaticJoint linear motion
    {
        PhysicsWorld world;
        world.setGravity(Vector2(0.0f, 0.0f));

        RigidBody frame(0.0f, Vector2(0.0f, 0.0f), 0.2f);
        RigidBody pinion(1.0f, Vector2(0.0f, 0.0f), 0.5f);
        RigidBody rack(1.0f, Vector2(0.0f, 2.0f), OBBCollider(0.5f, 0.2f), 0.0f);
        world.addBody(&frame);
        world.addBody(&pinion);
        world.addBody(&rack);

        RevoluteJoint rev(&frame, &pinion, Vector2(0.0f, 0.0f), false);
        rev.enableMotor(true);
        rev.setMotorSpeed(3.0f);
        rev.setMaxMotorTorque(50.0f);

        PrismaticJoint pris(&frame, &rack, Vector2(0.0f, 2.0f), Vector2(1.0f, 0.0f), false);
        GearJoint rackPinion(&rev, &pris, 1.0f, false);

        world.addRevoluteJoint(&rev);
        world.addPrismaticJoint(&pris);
        world.addGearJoint(&rackPinion);

        for (int step = 0; step < 30; ++step)
        {
            world.update(1.0f / 60.0f);
        }

        assert(nearlyEqual(rack.getVelocity().x, -pinion.getAngularVelocity(), 0.08f));
        assert(rack.getPosition().x < -0.5f);
    }

    // Test 16 & 17: WheelJoint spring suspension, motorized rolling, and idle island sleeping
    {
        PhysicsWorld world;
        world.setGravity(Vector2(0.0f, 9.8f));

        PlaneCollider floor(Vector2(0.0f, -1.0f), -5.0f, 0.0f, 0.9f, 0.8f);
        world.addPlane(&floor);

        RigidBody chassis(2.5f, Vector2(0.0f, 4.0f), OBBCollider(1.0f, 0.25f), 0.0f, 0.0f);
        RigidBody wheel(0.8f, Vector2(0.0f, 4.6f), 0.4f, 0.0f);
        wheel.getMaterial().setStaticFriction(0.95f);
        wheel.getMaterial().setDynamicFriction(0.85f);
        world.addBody(&chassis);
        world.addBody(&wheel);

        WheelJoint suspension(
            &chassis,
            &wheel,
            Vector2(0.0f, 4.6f),
            Vector2(0.0f, 1.0f),
            4.5f,
            0.7f,
            false
        );
        suspension.setLimits(-0.3f, 0.3f);
        suspension.enableLimit(true);
        suspension.enableMotor(true);
        suspension.setMotorSpeed(5.0f);
        suspension.setMaxMotorTorque(20.0f);
        world.addWheelJoint(&suspension);

        for (int step = 0; step < 60; ++step)
        {
            world.update(1.0f / 60.0f);
        }

        // Suspension stays aligned and within limits, while motor propels chassis + wheel forward.
        assert(chassis.isAwake() && wheel.isAwake());
        assert(chassis.getVelocity().x > 0.8f);
        assert(chassis.getPosition().x > 0.3f);
        assert(suspension.getJointTranslation() >= -0.32f &&
               suspension.getJointTranslation() <= 0.32f);

        // Turn off motor and brake velocities to verify coupled island sleeps together.
        suspension.enableMotor(false);
        chassis.setLinearDamping(4.0f);
        wheel.setLinearDamping(4.0f);
        wheel.setAngularDamping(4.0f);
        for (int step = 0; step < 120; ++step)
        {
            world.update(1.0f / 60.0f);
        }

        assert(!chassis.isAwake() && !wheel.isAwake());
    }

    // Test 18: Breakable DistanceJoint snaps under excessive weight and releases sleeping body
    {
        PhysicsWorld breakWorld;
        breakWorld.setGravity(Vector2(0.0f, 9.8f));

        RigidBody ceiling(0.0f, Vector2(0.0f, 0.0f), 0.2f);
        RigidBody weight(10.0f, Vector2(0.0f, 2.0f), 0.4f); // Weight = 98 N

        DistanceJoint cable(
            &ceiling,
            &weight,
            Vector2(0.0f, 0.0f),
            Vector2(0.0f, 2.0f)
        );
        cable.setMaxForce(50.0f); // Should snap cleanly under 98 N load

        breakWorld.addBody(&ceiling);
        breakWorld.addBody(&weight);
        breakWorld.addDistanceJoint(&cable);

        for (int step = 0; step < 15; ++step)
        {
            breakWorld.update(1.0f / 60.0f);
        }

        assert(cable.isBroken());
        assert(weight.isAwake());
        assert(weight.getPosition().y > 2.05f);
        assert(weight.getVelocity().y > 0.5f);
    }

    // Test 19: Breakable RevoluteJoint and WeldJoint stay intact below threshold, snap above it
    {
        PhysicsWorld jointBreakWorld;
        jointBreakWorld.setGravity(Vector2(0.0f, 9.8f));

        RigidBody anchor(0.0f, Vector2(0.0f, 0.0f), 0.2f);
        RigidBody beamA(5.0f, Vector2(2.0f, 0.0f), OBBCollider(1.0f, 0.2f), 0.0f, 0.2f);
        RigidBody beamB(5.0f, Vector2(4.0f, 0.0f), OBBCollider(1.0f, 0.2f), 0.0f, 0.2f);

        RevoluteJoint strongHinge(&anchor, &beamA, Vector2(0.0f, 0.0f));
        strongHinge.setMaxForce(500.0f);

        WeldJoint weakWeld(&beamA, &beamB, Vector2(3.0f, 0.0f));
        weakWeld.setMaxTorque(1.0f); // Too weak to hold cantilevered 5kg beam at 1m arm

        jointBreakWorld.addBody(&anchor);
        jointBreakWorld.addBody(&beamA);
        jointBreakWorld.addBody(&beamB);
        jointBreakWorld.addRevoluteJoint(&strongHinge);
        jointBreakWorld.addWeldJoint(&weakWeld);

        for (int step = 0; step < 30; ++step)
        {
            jointBreakWorld.update(1.0f / 60.0f);
        }

        assert(!strongHinge.isBroken());
        assert(weakWeld.isBroken());
        assert(beamB.getPosition().y > 0.1f);
    }

    // Test 20: Bodies collide with and bounce off unbreakable DistanceJoint springs (even at 19+ m/s)
    {
        PhysicsWorld springBounceWorld;
        springBounceWorld.setGravity(Vector2(0.0f, 9.8f));
        springBounceWorld.setContinuousCollisionEnabled(true);

        RigidBody pinLeft(0.0f, Vector2(-2.5f, 0.0f), 0.3f);
        RigidBody pinRight(0.0f, Vector2(2.5f, 0.0f), 0.3f);
        DistanceJoint spring(&pinLeft, &pinRight, Vector2(-2.5f, 0.0f), Vector2(2.5f, 0.0f), 3.5f, 0.65f, false);

        RigidBody droppedBall(1.0f, Vector2(0.0f, -1.5f), 0.4f, 0.3f);
        RigidBody fastBall(1.0f, Vector2(0.6f, -3.0f), 0.4f, 0.3f);
        fastBall.setVelocity(Vector2(0.0f, 19.2f));

        springBounceWorld.addBody(&pinLeft);
        springBounceWorld.addBody(&pinRight);
        springBounceWorld.addBody(&droppedBall);
        springBounceWorld.addBody(&fastBall);
        springBounceWorld.addDistanceJoint(&spring);

        bool fastBallBouncedUp = false;
        for (int step = 0; step < 90; ++step)
        {
            springBounceWorld.update(1.0f / 60.0f);
            assert(droppedBall.getPosition().y < 0.0f);
            assert(fastBall.getPosition().y < 0.0f);
            if (fastBall.getVelocity().y < -1.0f)
            {
                fastBallBouncedUp = true;
            }
        }
        assert(!spring.isBroken());
        assert(fastBallBouncedUp);
    }

    // Test 21: High-speed impact snaps a breakable DistanceJoint spring and passes through
    {
        PhysicsWorld springSnapWorld;
        springSnapWorld.setGravity(Vector2(0.0f, 9.8f));
        springSnapWorld.setContinuousCollisionEnabled(true);

        RigidBody pinLeft(0.0f, Vector2(-2.5f, 0.0f), 0.3f);
        RigidBody pinRight(0.0f, Vector2(2.5f, 0.0f), 0.3f);
        DistanceJoint weakSpring(&pinLeft, &pinRight, Vector2(-2.5f, 0.0f), Vector2(2.5f, 0.0f), 3.5f, 0.65f, false);
        weakSpring.setMaxForce(40.0f);

        RigidBody projectile(1.5f, Vector2(0.0f, -1.5f), 0.4f, 0.3f);
        projectile.setVelocity(Vector2(0.0f, 19.2f));

        springSnapWorld.addBody(&pinLeft);
        springSnapWorld.addBody(&pinRight);
        springSnapWorld.addBody(&projectile);
        springSnapWorld.addDistanceJoint(&weakSpring);

        for (int step = 0; step < 45; ++step)
        {
            springSnapWorld.update(1.0f / 60.0f);
        }
        assert(weakSpring.isBroken());
        assert(projectile.getPosition().y > 1.0f);
    }

    // Test 22: Bodies collide with WeldJoint beam and RevoluteJoint link arms
    {
        PhysicsWorld linkWorld;
        linkWorld.setGravity(Vector2(0.0f, 9.8f));

        RigidBody leftA(0.0f, Vector2(-2.5f, 0.0f), 0.3f);
        RigidBody rightB(0.0f, Vector2(2.5f, 0.0f), 0.3f);
        WeldJoint weldBeam(&leftA, &rightB, Vector2(0.0f, 0.0f), 0.0f, 0.7f, false);

        RigidBody revA(0.0f, Vector2(6.0f, 0.0f), 0.3f);
        RigidBody revB(0.0f, Vector2(11.0f, 0.0f), 0.3f);
        RevoluteJoint hinge(&revA, &revB, Vector2(8.5f, 0.0f), false);

        RigidBody ballOnWeld(1.0f, Vector2(0.0f, -1.5f), 0.4f, 0.2f);
        RigidBody ballOnHinge(1.0f, Vector2(7.2f, -1.5f), 0.4f, 0.2f);

        linkWorld.addBody(&leftA);
        linkWorld.addBody(&rightB);
        linkWorld.addBody(&revA);
        linkWorld.addBody(&revB);
        linkWorld.addBody(&ballOnWeld);
        linkWorld.addBody(&ballOnHinge);
        linkWorld.addWeldJoint(&weldBeam);
        linkWorld.addRevoluteJoint(&hinge);

        for (int step = 0; step < 90; ++step)
        {
            linkWorld.update(1.0f / 60.0f);
            assert(ballOnWeld.getPosition().y < 0.0f);
            assert(ballOnHinge.getPosition().y < 0.0f);
        }
    }

    // Test 23: Breaking a spring delivers realistic snap recoil & bowstring tug to dynamic endpoints
    {
        PhysicsWorld snapRecoilWorld;
        snapRecoilWorld.setGravity(Vector2(0.0f, 0.0f));
        snapRecoilWorld.setContinuousCollisionEnabled(true);

        RigidBody blockA(1.0f, Vector2(-2.5f, 0.0f), OBBCollider(0.4f, 0.4f), 0.0f, 0.2f);
        RigidBody blockB(1.0f, Vector2(2.5f, 0.0f), OBBCollider(0.4f, 0.4f), 0.0f, 0.2f);
        DistanceJoint spring(
            &blockA,
            &blockB,
            Vector2(-2.5f, 0.0f),
            Vector2(2.5f, 0.0f),
            3.5f,
            0.65f,
            false
        );
        spring.setMaxForce(40.0f);

        RigidBody projectile(1.5f, Vector2(0.0f, -1.5f), 0.4f, 0.3f);
        projectile.setVelocity(Vector2(0.0f, 19.2f));

        snapRecoilWorld.addBody(&blockA);
        snapRecoilWorld.addBody(&blockB);
        snapRecoilWorld.addBody(&projectile);
        snapRecoilWorld.addDistanceJoint(&spring);

        for (int step = 0; step < 30; ++step)
        {
            snapRecoilWorld.update(1.0f / 60.0f);
        }

        assert(spring.isBroken());
        assert(projectile.getPosition().y > 0.5f);
        assert(blockA.getVelocity().x > 0.5f && blockB.getVelocity().x < -0.5f);
        assert(blockA.getVelocity().y > 0.5f && blockB.getVelocity().y > 0.5f);

        // Stretch-induced break also imparts elastic snap recoil to dynamic endpoints
        PhysicsWorld stretchWorld;
        stretchWorld.setGravity(Vector2(0.0f, 0.0f));
        RigidBody endA(1.0f, Vector2(-2.0f, 0.0f), 0.3f);
        RigidBody endB(1.0f, Vector2(2.0f, 0.0f), 0.3f);
        DistanceJoint stretchedSpring(
            &endA,
            &endB,
            Vector2(-2.0f, 0.0f),
            Vector2(2.0f, 0.0f),
            5.0f,
            0.3f,
            false
        );
        stretchedSpring.setRestLength(1.0f); // Stretched by 3m at t=0
        stretchedSpring.setMaxForce(25.0f);
        stretchWorld.addBody(&endA);
        stretchWorld.addBody(&endB);
        stretchWorld.addDistanceJoint(&stretchedSpring);

        for (int step = 0; step < 15; ++step)
        {
            stretchWorld.update(1.0f / 60.0f);
        }
        assert(stretchedSpring.isBroken());
        assert(endA.getVelocity().x > 0.2f && endB.getVelocity().x < -0.2f);
    }

    std::cout << "All Joint tests passed!" << std::endl;
    return 0;
}
