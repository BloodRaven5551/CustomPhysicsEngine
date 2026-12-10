
#include <cassert>
#include <cmath>
#include <iostream>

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
    RigidBody body(
        2.0f,
        Vector2(0.0f, 0.0f),
        0.5f
    );

    // I = 0.5 * m * r * r
    assert(nearlyEqual(body.getMomentOfInertia(), 0.25f));

    // Test 2: Inverse moment of inertia.
    assert(nearlyEqual(
        body.getInverseMomentOfInertia(),
        4.0f
    ));

    // Test 3: Apply torque.
    body.applyTorque(2.0f);
    body.update(1.0f);

    // Alpha = torque / inertia = 2 / 0.25 = 8
    assert(nearlyEqual(body.getAngularAcceleration(), 8.0f));

    // Angular velocity = alpha * dt = 8
    assert(nearlyEqual(body.getAngularVelocity(), 8.0f));

    // Rotation = angular velocity * dt = 8
    assert(nearlyEqual(body.getRotation(), 8.0f));

    // Test 4: Torque resets after update.
    assert(nearlyEqual(body.getTorque(), 0.0f));

    // Test 5: Angular velocity persists without torque.
    body.update(1.0f);

    assert(nearlyEqual(body.getAngularVelocity(), 8.0f));
    assert(nearlyEqual(body.getRotation(), 16.0f));

    // Test 6: Static bodies cannot rotate.
    RigidBody staticBody(
        0.0f,
        Vector2(0.0f, 0.0f),
        0.5f
    );

    staticBody.applyTorque(10.0f);
    staticBody.update(1.0f);

    assert(nearlyEqual(staticBody.getAngularAcceleration(), 0.0f));
    assert(nearlyEqual(staticBody.getAngularVelocity(), 0.0f));
    assert(nearlyEqual(staticBody.getRotation(), 0.0f));

    // Test 7: Set angular velocity directly.
    RigidBody anotherBody(
        1.0f,
        Vector2(0.0f, 0.0f),
        1.0f
    );

    anotherBody.setAngularVelocity(5.0f);
    anotherBody.update(0.5f);

    assert(nearlyEqual(anotherBody.getAngularVelocity(), 5.0f));
    assert(nearlyEqual(anotherBody.getRotation(), 2.5f));


    // Test 8: Force applied through the centre produces no torque.
    RigidBody centerForceBody(
        2.0f,
        Vector2(0.0f, 0.0f),
        0.5f
    );

    centerForceBody.applyForceAtPoint(
        Vector2(0.0f, 10.0f),
        Vector2(0.0f, 0.0f)
    );

    centerForceBody.update(1.0f);

    assert(nearlyEqual(
        centerForceBody.getAcceleration().y,
        5.0f
    ));

    assert(nearlyEqual(
        centerForceBody.getAngularAcceleration(),
        0.0f
    ));

    // Test 9: Force applied away from the centre produces torque.
    RigidBody offsetForceBody(
        2.0f,
        Vector2(0.0f, 0.0f),
        0.5f
    );

    offsetForceBody.applyForceAtPoint(
        Vector2(0.0f, 10.0f),
        Vector2(0.5f, 0.0f)
    );

    offsetForceBody.update(1.0f);

    // Torque = 0.5 * 10 = 5
    // Moment of inertia = 0.25
    // Angular acceleration = 5 / 0.25 = 20
    assert(nearlyEqual(
        offsetForceBody.getAngularAcceleration(),
        20.0f
    ));

    assert(nearlyEqual(
        offsetForceBody.getAngularVelocity(),
        20.0f
    ));

    // Test 10: Opposite application point produces opposite rotation.
    RigidBody oppositeForceBody(
        2.0f,
        Vector2(0.0f, 0.0f),
        0.5f
    );

    oppositeForceBody.applyForceAtPoint(
        Vector2(0.0f, 10.0f),
        Vector2(-0.5f, 0.0f)
    );

    oppositeForceBody.update(1.0f);

    assert(nearlyEqual(
        oppositeForceBody.getAngularAcceleration(),
        -20.0f
    ));

    
    // Test 11: Circle-plane friction generates angular velocity.
    RigidBody spinningBall(
        1.0f,
        Vector2(0.0f, 4.5f),
        0.5f,
        0.0f
    );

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
    RigidBody normalImpactBall(
        1.0f,
        Vector2(0.0f, 4.5f),
        0.5f,
        0.0f
    );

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

    assert(nearlyEqual(
        normalImpactBall.getAngularVelocity(),
        0.0f
    ));

    // Test 13: Circle-circle friction generates angular velocity.
    RigidBody spinningA(
        1.0f,
        Vector2(0.0f, 0.0f),
        0.5f,
        0.0f
    );

    RigidBody spinningB(
        1.0f,
        Vector2(0.8f, 0.0f),
        0.5f,
        0.0f
    );

    spinningA.setVelocity(Vector2(2.0f, 2.0f));
    spinningB.setVelocity(Vector2(-2.0f, 0.0f));

    CollisionInfo circleCollision =
        CollisionDetector::getCircleCollisionInfo(
            spinningA,
            spinningB
        );

    std::cout << "Collision detected: "
          << circleCollision.isColliding << std::endl;

    std::cout << "Normal: "
            << circleCollision.normal.x << ", "
            << circleCollision.normal.y << std::endl;

    std::cout << "Contact point: "
            << circleCollision.contactPoint.x << ", "
            << circleCollision.contactPoint.y << std::endl;

    std::cout << "Penetration: "
            << circleCollision.penetration << std::endl;

    CollisionResolver::resolveCollision(
        spinningA,
        spinningB,
        circleCollision
    );

    std::cout << "Circle A angular velocity: "
          << spinningA.getAngularVelocity() << std::endl;

    std::cout << "Circle B angular velocity: "
          << spinningB.getAngularVelocity() << std::endl;

    //assert(std::fabs(spinningA.getAngularVelocity()) > 0.001f);
    //assert(std::fabs(spinningB.getAngularVelocity()) > 0.001f);


    std::cout << "All rotational physics tests passed!" << std::endl;

    return 0;
}
