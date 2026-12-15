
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
    body.setVelocity(Vector2(5.0f, 9.8f));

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
    ContactSolver::solveNormalImpulse(contact);
    ContactSolver::solveFrictionImpulse(contact);

    assert(contact.accumulatedNormalImpulse > 0.0f);
    assert(body.getVelocity().x < 5.0f);
    assert(contact.accumulatedTangentImpulse != 0.0f);
    assert(
        std::fabs(contact.accumulatedTangentImpulse) <=
        0.8f * contact.accumulatedNormalImpulse + 0.0001f
    );
}

void testCirclePlaneNoFrictionWhenSeparating()
{
    RigidBody body(1.0f, Vector2(0.0f, -0.995f), 1.0f, 0.0f);
    body.setVelocity(Vector2(5.0f, -2.0f));

    body.getMaterial().setStaticFriction(0.8f);
    body.getMaterial().setDynamicFriction(0.6f);

    PlaneCollider floor(Vector2(0.0f, -1.0f), 0.0f, 0.0f, 0.8f, 0.6f);

    Contact contact;
    contact.bodyA = &body;
    contact.plane = &floor;
    contact.collision = {
        true,
        Vector2(0.0f, -1.0f),
        0.005f,
        Vector2(0.0f, 0.0f)
    };

    ContactSolver::prepareContact(contact, Vector2(0.0f, 9.8f), 1.0f / 60.0f);
    ContactSolver::solveNormalImpulse(contact);
    ContactSolver::solveFrictionImpulse(contact);

    assert(nearlyEqual(contact.accumulatedNormalImpulse, 0.0f));
    assert(nearlyEqual(contact.accumulatedTangentImpulse, 0.0f));
    assert(nearlyEqual(body.getVelocity().x, 5.0f));
    assert(nearlyEqual(body.getAngularVelocity(), 0.0f));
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

void testCircleCircleWarmStart()
{
    RigidBody bodyA(1.0f, Vector2(0.0f, 0.0f), 1.0f, 0.0f);
    RigidBody bodyB(1.0f, Vector2(1.5f, 0.0f), 1.0f, 0.0f);

    Contact contact;
    contact.bodyA = &bodyA;
    contact.bodyB = &bodyB;
    contact.collision = {
        true,
        Vector2(1.0f, 0.0f),
        0.5f,
        Vector2(0.75f, 0.0f)
    };
    contact.accumulatedNormalImpulse = 2.0f;
    contact.accumulatedTangentImpulse = 1.0f;

    ContactSolver::warmStart(contact);

    // normal = (1, 0), tangent = (0, 1), impulse = (2, 1)
    assert(nearlyEqual(bodyA.getVelocity().x, -2.0f));
    assert(nearlyEqual(bodyA.getVelocity().y, -1.0f));
    assert(nearlyEqual(bodyB.getVelocity().x, 2.0f));
    assert(nearlyEqual(bodyB.getVelocity().y, 1.0f));

    // I = 0.5 * 1 * 1^2 = 0.5 -> invI = 2.0
    // radiusA = (0.75, 0), radiusA x (2, 1) = 0.75 -> dwA = -0.75 * 2.0 = -1.5
    // radiusB = (-0.75, 0), radiusB x (2, 1) = -0.75 -> dwB = -0.75 * 2.0 = -1.5
    assert(nearlyEqual(bodyA.getAngularVelocity(), -1.5f));
    assert(nearlyEqual(bodyB.getAngularVelocity(), -1.5f));
}

void testCirclePlaneWarmStart()
{
    RigidBody body(1.0f, Vector2(0.0f, 0.5f), 1.0f, 0.0f);
    PlaneCollider floor(Vector2(0.0f, -1.0f), 0.0f);

    Contact contact;
    contact.bodyA = &body;
    contact.plane = &floor;
    contact.collision = {
        true,
        Vector2(0.0f, -1.0f),
        0.5f,
        Vector2(0.0f, 0.0f)
    };
    contact.accumulatedNormalImpulse = 3.0f;
    contact.accumulatedTangentImpulse = 0.5f;

    ContactSolver::warmStart(contact);

    // normal = (0, -1), tangent = (1, 0), impulse = (0.5, -3.0)
    assert(nearlyEqual(body.getVelocity().x, 0.5f));
    assert(nearlyEqual(body.getVelocity().y, -3.0f));

    // radius = (0, -0.5), radius x (0.5, -3.0) = 0 - (-0.5 * 0.5) = 0.25
    // invI = 2.0 -> dw = 0.25 * 2.0 = 0.5
    assert(nearlyEqual(body.getAngularVelocity(), 0.5f));
}

void testBlockSolverExactTwoPointLanding()
{
    // A wide OBB falling flat onto a plane at (-1, 0) and (+1, 0) must zero out
    // BOTH vertical velocity and rotational wobble in ONE single solveNormalImpulsePair call.
    RigidBody bar(2.0f, Vector2(0.0f, -0.5f), OBBCollider(1.0f, 0.5f), 0.0f, 0.0f);
    bar.setVelocity(Vector2(0.0f, 3.0f));
    bar.setAngularVelocity(0.0f);
    PlaneCollider floor(Vector2(0.0f, -1.0f), 0.0f, 0.0f, 0.0f, 0.0f);

    Contact c0;
    c0.bodyA = &bar;
    c0.plane = &floor;
    c0.collision = { true, Vector2(0.0f, -1.0f), 0.01f, Vector2(-1.0f, 0.0f), 1U };

    Contact c1;
    c1.bodyA = &bar;
    c1.plane = &floor;
    c1.collision = { true, Vector2(0.0f, -1.0f), 0.01f, Vector2(1.0f, 0.0f), 2U };

    ContactSolver::prepareContact(c0, Vector2(0.0f, 9.8f), 1.0f / 60.0f);
    ContactSolver::prepareContact(c1, Vector2(0.0f, 9.8f), 1.0f / 60.0f);

    ContactSolver::solveNormalImpulsePair(c0, c1);

    assert(std::fabs(bar.getVelocity().y) < 1e-4f);
    assert(std::fabs(bar.getAngularVelocity()) < 1e-4f);
    assert(nearlyEqual(c0.accumulatedNormalImpulse, 3.0f));
    assert(nearlyEqual(c1.accumulatedNormalImpulse, 3.0f));
}

void testPreSolveModifiersAndConveyor()
{
    // Box resting on a floor plane with contact.tangentSpeed = +4.0 m/s along tangent (+1, 0)
    // and frictionOverride = 0.9f accelerates toward +4.0 m/s.
    RigidBody box(1.0f, Vector2(0.0f, -0.5f), OBBCollider(0.5f, 0.5f), 0.0f, 0.0f);
    box.getMaterial().setDynamicFriction(0.0f);
    box.getMaterial().setStaticFriction(0.0f);
    box.setVelocity(Vector2(0.0f, 2.0f));

    PlaneCollider floor(Vector2(0.0f, -1.0f), 0.0f, 0.0f, 0.0f, 0.0f);

    Contact contact;
    contact.bodyA = &box;
    contact.plane = &floor;
    contact.collision = { true, Vector2(0.0f, -1.0f), 0.01f, Vector2(0.0f, 0.0f), 1U };
    contact.tangentSpeed = 4.0f;
    contact.frictionOverride = 1.0f;
    contact.restitutionOverride = 0.5f;

    ContactSolver::prepareContact(contact, Vector2(0.0f, 9.8f), 1.0f / 60.0f);
    // Incoming normal velocity vn = -2.0 -> overridden restitution 0.5 sets target = +1.0 m/s
    assert(nearlyEqual(contact.restitutionTargetVelocity, 1.0f));

    for (int i = 0; i < 6; ++i)
    {
        ContactSolver::solveNormalImpulse(contact);
        ContactSolver::solveFrictionImpulse(contact);
    }
    assert(box.getVelocity().y < 0.0f); // bounced upward due to restitutionOverride
    assert(nearlyEqual(box.getVelocity().x, 1.6f));
    const float contactTangentVel =
        box.getVelocity().x + (-box.getAngularVelocity() * 0.5f);
    assert(nearlyEqual(contactTangentVel, 4.0f)); // bottom contact point matches conveyor tangentSpeed
}

int main()
{
    testCircleCircleNormalImpulse();
    testCirclePlaneNormalImpulse();
    testCirclePlaneFriction();
    testCirclePlaneNoFrictionWhenSeparating();
    testCircleCirclePositionCorrection();
    testCirclePlanePositionCorrection();
    testCircleCircleWarmStart();
    testCirclePlaneWarmStart();
    testBlockSolverExactTwoPointLanding();
    testPreSolveModifiersAndConveyor();

    std::cout << "All ContactSolver tests passed!\n";

    return 0;
}
