
#include <cassert>
#include <cmath>
#include <iostream>
#include <stdexcept>

#include "Physics/RigidBody.h"
#include "Collision/PlaneCollider.h"
#include "Collision/CollisionDetector.h"
#include "Collision/CollisionResolver.h"

bool nearlyEqual(float a, float b)
{
    return std::fabs(a - b) < 0.001f;
}

int main()
{
    // Test 1: Moment of inertia of a solid disk.
    RigidBody body(2.0f, Vector2(0.0f, 0.0f), 0.5f);

    assert(nearlyEqual(body.getMomentOfInertia(), 0.25f));

    // Test 2: Inverse moment of inertia.
    assert(nearlyEqual(body.getInverseMomentOfInertia(), 4.0f));

    // Test 3: Apply torque.
    body.applyTorque(2.0f);
    body.update(1.0f);

    assert(nearlyEqual(body.getAngularAcceleration(), 8.0f));
    assert(nearlyEqual(body.getAngularVelocity(), 8.0f));
    assert(nearlyEqual(body.getRotation(), 8.0f));

    // Test 4: Torque resets after update.
    assert(nearlyEqual(body.getTorque(), 0.0f));

    // Test 5: Angular velocity persists without torque.
    body.update(1.0f);

    assert(nearlyEqual(body.getAngularVelocity(), 8.0f));
    assert(nearlyEqual(body.getRotation(), 16.0f));

    // Test 6: Static bodies cannot rotate.
    RigidBody staticBody(0.0f, Vector2(0.0f, 0.0f), 0.5f);

    staticBody.applyTorque(10.0f);
    staticBody.update(1.0f);

    assert(nearlyEqual(staticBody.getAngularAcceleration(), 0.0f));
    assert(nearlyEqual(staticBody.getAngularVelocity(), 0.0f));
    assert(nearlyEqual(staticBody.getRotation(), 0.0f));

    // Test 7: Set angular velocity directly.
    RigidBody anotherBody(1.0f, Vector2(0.0f, 0.0f), 1.0f);

    anotherBody.setAngularVelocity(5.0f);
    anotherBody.update(0.5f);

    assert(nearlyEqual(anotherBody.getAngularVelocity(), 5.0f));
    assert(nearlyEqual(anotherBody.getRotation(), 2.5f));

    // Test 8: Force applied through the centre produces no torque.
    RigidBody centerForceBody(2.0f, Vector2(0.0f, 0.0f), 0.5f);

    centerForceBody.applyForceAtPoint(
        Vector2(0.0f, 10.0f),
        Vector2(0.0f, 0.0f)
    );

    centerForceBody.update(1.0f);

    assert(nearlyEqual(centerForceBody.getAcceleration().y, 5.0f));
    assert(nearlyEqual(centerForceBody.getAngularAcceleration(), 0.0f));

    // Test 9: Force applied away from the centre produces torque.
    RigidBody offsetForceBody(2.0f, Vector2(0.0f, 0.0f), 0.5f);

    offsetForceBody.applyForceAtPoint(
        Vector2(0.0f, 10.0f),
        Vector2(0.5f, 0.0f)
    );

    offsetForceBody.update(1.0f);

    assert(nearlyEqual(offsetForceBody.getAngularAcceleration(), 20.0f));
    assert(nearlyEqual(offsetForceBody.getAngularVelocity(), 20.0f));

    // Test 10: Opposite application point produces opposite rotation.
    RigidBody oppositeForceBody(2.0f, Vector2(0.0f, 0.0f), 0.5f);

    oppositeForceBody.applyForceAtPoint(
        Vector2(0.0f, 10.0f),
        Vector2(-0.5f, 0.0f)
    );

    oppositeForceBody.update(1.0f);

    assert(nearlyEqual(oppositeForceBody.getAngularAcceleration(), -20.0f));

    // Test 11: Circle-plane friction generates angular velocity.
    RigidBody spinningBall(1.0f, Vector2(0.0f, 4.5f), 0.5f, 0.0f);

    PlaneCollider frictionFloor(
        Vector2(0.0f, -1.0f),
        -5.0f,
        0.0f,
        1.0f,
        0.8f
    );

    spinningBall.setVelocity(Vector2(3.0f, 4.0f));

    CollisionInfo planeCollision =
        CollisionDetector::getCirclePlaneCollisionInfo(
            spinningBall,
            frictionFloor
        );

    CollisionResolver::resolveCirclePlaneCollision(
        spinningBall,
        frictionFloor,
        planeCollision
    );

    assert(std::fabs(spinningBall.getAngularVelocity()) > 0.001f);

    // Test 12: Circle-plane normal impulse alone generates no spin.
    RigidBody normalImpactBall(1.0f, Vector2(0.0f, 4.5f), 0.5f, 0.0f);

    PlaneCollider frictionlessFloor(
        Vector2(0.0f, -1.0f),
        -5.0f,
        0.0f,
        0.0f,
        0.0f
    );

    normalImpactBall.setVelocity(Vector2(0.0f, 4.0f));

    CollisionInfo normalCollision =
        CollisionDetector::getCirclePlaneCollisionInfo(
            normalImpactBall,
            frictionlessFloor
        );

    CollisionResolver::resolveCirclePlaneCollision(
        normalImpactBall,
        frictionlessFloor,
        normalCollision
    );

    assert(nearlyEqual(normalImpactBall.getAngularVelocity(), 0.0f));

    // Test 13: Circle-circle friction generates angular velocity.
    RigidBody spinningA(1.0f, Vector2(0.0f, 0.0f), 0.5f, 0.0f);
    RigidBody spinningB(1.0f, Vector2(0.8f, 0.0f), 0.5f, 0.0f);

    spinningA.setVelocity(Vector2(2.0f, 2.0f));
    spinningB.setVelocity(Vector2(-2.0f, 0.0f));

    CollisionInfo circleCollision =
        CollisionDetector::getCircleCollisionInfo(
            spinningA,
            spinningB
        );

    CollisionResolver::resolveCollision(
        spinningA,
        spinningB,
        circleCollision
    );

    // Test 14: Default angular damping is zero.
    RigidBody defaultDampingBody(1.0f, Vector2(0.0f, 0.0f));

    assert(nearlyEqual(defaultDampingBody.getAngularDamping(), 0.0f));

    // Test 15: Zero angular damping preserves angular velocity.
    defaultDampingBody.setAngularVelocity(10.0f);
    defaultDampingBody.update(1.0f);

    assert(nearlyEqual(defaultDampingBody.getAngularVelocity(), 10.0f));

    // Test 16: Positive angular damping reduces angular velocity.
    RigidBody dampedBody(1.0f, Vector2(0.0f, 0.0f));

    dampedBody.setAngularVelocity(10.0f);
    dampedBody.setAngularDamping(1.0f);
    dampedBody.update(1.0f);

    assert(nearlyEqual(
        dampedBody.getAngularVelocity(),
        10.0f * std::exp(-1.0f)
    ));

    // Test 17: Higher angular damping reduces angular velocity more.
    RigidBody lowDampingBody(1.0f, Vector2(0.0f, 0.0f));
    RigidBody highDampingBody(1.0f, Vector2(0.0f, 0.0f));

    lowDampingBody.setAngularVelocity(10.0f);
    highDampingBody.setAngularVelocity(10.0f);

    lowDampingBody.setAngularDamping(0.5f);
    highDampingBody.setAngularDamping(2.0f);

    lowDampingBody.update(1.0f);
    highDampingBody.update(1.0f);

    assert(
        highDampingBody.getAngularVelocity()
        <
        lowDampingBody.getAngularVelocity()
    );

    // Test 18: Angular damping is consistent across timestep sizes.
    RigidBody largeStepBody(1.0f, Vector2(0.0f, 0.0f));
    RigidBody smallStepBody(1.0f, Vector2(0.0f, 0.0f));

    largeStepBody.setAngularVelocity(10.0f);
    smallStepBody.setAngularVelocity(10.0f);

    largeStepBody.setAngularDamping(1.0f);
    smallStepBody.setAngularDamping(1.0f);

    largeStepBody.update(1.0f);

    for (int i = 0; i < 10; i++)
    {
        smallStepBody.update(0.1f);
    }

    assert(nearlyEqual(
        largeStepBody.getAngularVelocity(),
        smallStepBody.getAngularVelocity()
    ));

    // Test 19: Angular damping does not affect linear velocity.
    RigidBody independentBody(1.0f, Vector2(0.0f, 0.0f));

    independentBody.setVelocity(Vector2(5.0f, 3.0f));
    independentBody.setAngularVelocity(10.0f);
    independentBody.setAngularDamping(1.0f);
    independentBody.update(1.0f);

    assert(nearlyEqual(independentBody.getVelocity().x, 5.0f));
    assert(nearlyEqual(independentBody.getVelocity().y, 3.0f));

    // Test 20: Static bodies remain unaffected.
    staticBody.setAngularDamping(5.0f);
    staticBody.update(1.0f);

    assert(nearlyEqual(staticBody.getAngularVelocity(), 0.0f));
    assert(nearlyEqual(staticBody.getRotation(), 0.0f));

    // Test 21: Negative angular damping is rejected.
    bool negativeDampingRejected = false;

    try
    {
        dampedBody.setAngularDamping(-1.0f);
    }
    catch (const std::invalid_argument&)
    {
        negativeDampingRejected = true;
    }

    assert(negativeDampingRejected);

    std::cout << "All rotational physics tests passed!" << std::endl;

    return 0;
}
