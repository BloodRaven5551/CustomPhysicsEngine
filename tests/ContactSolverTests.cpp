
#include <cassert>
#include <cmath>
#include <iostream>

#include "Collision/ContactSolver.h"

bool nearlyEqual(float a, float b, float tolerance = 0.001f)
{
    return std::fabs(a - b) < tolerance;
}

void testCircleCircleNormalImpulse()
{
    RigidBody bodyA(1.0f, Vector2(0.0f, 0.0f), 1.0f, 0.0f);
    RigidBody bodyB(1.0f, Vector2(1.5f, 0.0f), 1.0f, 0.0f);

    bodyA.setVelocity(Vector2(2.0f, 0.0f));
    bodyB.setVelocity(Vector2(-2.0f, 0.0f));

    Contact contact;
    contact.bodyA = &bodyA;
    contact.bodyB = &bodyB;
    contact.collision = {
        true,
        Vector2(1.0f, 0.0f),
        0.5f,
        Vector2(0.75f, 0.0f)
    };

    ContactSolver::prepareContact(contact, Vector2(0.0f, 0.0f), 1.0f);
    ContactSolver::solveNormalImpulse(contact);

    assert(bodyA.getVelocity().x < 2.0f);
    assert(bodyB.getVelocity().x > -2.0f);
    assert(contact.accumulatedNormalImpulse > 0.0f);
}

void testCirclePlaneNormalImpulse()
{
    RigidBody body(1.0f, Vector2(0.0f, 0.5f), 1.0f, 0.0f);
    body.setVelocity(Vector2(0.0f, 3.0f));

    PlaneCollider floor(Vector2(0.0f, -1.0f), 0.0f, 0.0f, 0.5f, 0.3f);

    Contact contact;
    contact.bodyA = &body;
    contact.plane = &floor;
    contact.collision = {
        true,
        Vector2(0.0f, -1.0f),
        0.5f,
        Vector2(0.0f, 0.0f)
    };

    ContactSolver::prepareContact(contact, Vector2(0.0f, 0.0f), 1.0f);
    ContactSolver::solveNormalImpulse(contact);

    assert(body.getVelocity().y < 3.0f);
    assert(contact.accumulatedNormalImpulse > 0.0f);
}

void testCirclePlaneFriction()
{
    RigidBody body(1.0f, Vector2(0.0f, 0.5f), 1.0f, 0.0f);
    body.setVelocity(Vector2(5.0f, 0.0f));

    body.getMaterial().setStaticFriction(0.8f);
    body.getMaterial().setDynamicFriction(0.6f);

    PlaneCollider floor(Vector2(0.0f, -1.0f), 0.0f, 0.0f, 0.8f, 0.6f);

    Contact contact;
    contact.bodyA = &body;
    contact.plane = &floor;
    contact.collision = {
        true,
        Vector2(0.0f, -1.0f),
        0.5f,
        Vector2(0.0f, 0.0f)
    };

    ContactSolver::prepareContact(contact, Vector2(0.0f, 9.8f), 1.0f);
    ContactSolver::solveFrictionImpulse(contact);

    assert(body.getVelocity().x < 5.0f);
    assert(contact.accumulatedTangentImpulse != 0.0f);
}

void testCircleCirclePositionCorrection()
{
    RigidBody bodyA(1.0f, Vector2(0.0f, 0.0f), 1.0f);
    RigidBody bodyB(1.0f, Vector2(1.5f, 0.0f), 1.0f);

    Contact contact;
    contact.bodyA = &bodyA;
    contact.bodyB = &bodyB;
    contact.collision = {
        true,
        Vector2(1.0f, 0.0f),
        0.5f,
        Vector2(0.75f, 0.0f)
    };

    ContactSolver::correctPosition(contact);

    assert(bodyA.getPosition().x < 0.0f);
    assert(bodyB.getPosition().x > 1.5f);
}

void testCirclePlanePositionCorrection()
{
    RigidBody body(1.0f, Vector2(0.0f, 0.5f), 1.0f);

    Contact contact;
    contact.bodyA = &body;
    contact.collision = {
        true,
        Vector2(0.0f, -1.0f),
        0.5f,
        Vector2(0.0f, 0.0f)
    };

    PlaneCollider floor(Vector2(0.0f, -1.0f), 0.0f);
    contact.plane = &floor;

    ContactSolver::correctPosition(contact);

    assert(body.getPosition().y < 0.5f);
}

int main()
{
    testCircleCircleNormalImpulse();
    testCirclePlaneNormalImpulse();
    testCirclePlaneFriction();
    testCircleCirclePositionCorrection();
    testCirclePlanePositionCorrection();

    std::cout << "All ContactSolver tests passed!\n";

    return 0;
}
