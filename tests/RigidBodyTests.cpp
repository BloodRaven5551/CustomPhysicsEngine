
#include <iostream>
#include <cassert>
#include <cmath>
#include <stdexcept>

#include "Physics/RigidBody.h"

bool nearlyEqual(float a, float b)
{
    return std::fabs(a - b) < 0.0001f;
}

int main()
{
    // Test 1: Basic force, acceleration and movement.
    RigidBody body(2.0f, Vector2(0.0f, 0.0f));

    body.applyForce(Vector2(10.0f, 0.0f));
    body.update(1.0f);

    assert(nearlyEqual(body.getAcceleration().x, 5.0f));
    assert(nearlyEqual(body.getVelocity().x, 5.0f));
    assert(nearlyEqual(body.getPosition().x, 5.0f));

    // Test 2: Force should be cleared after update.
    body.update(1.0f);

    assert(nearlyEqual(body.getAcceleration().x, 0.0f));
    assert(nearlyEqual(body.getVelocity().x, 5.0f));
    assert(nearlyEqual(body.getPosition().x, 10.0f));

    // Test 3: Static body should not move.
    RigidBody staticBody(0.0f, Vector2(10.0f, 10.0f));

    staticBody.applyForce(Vector2(100.0f, 100.0f));
    staticBody.update(1.0f);

    assert(nearlyEqual(staticBody.getPosition().x, 10.0f));
    assert(nearlyEqual(staticBody.getPosition().y, 10.0f));

    // Test 4: Default linear damping should be zero.
    RigidBody defaultDampingBody(
        1.0f,
        Vector2(0.0f, 0.0f)
    );

    assert(nearlyEqual(
        defaultDampingBody.getLinearDamping(),
        0.0f
    ));

    // Test 5: Zero damping should preserve velocity.
    defaultDampingBody.setVelocity(Vector2(10.0f, 0.0f));
    defaultDampingBody.update(1.0f);

    assert(nearlyEqual(
        defaultDampingBody.getVelocity().x,
        10.0f
    ));

    // Test 6: Positive damping should reduce velocity.
    RigidBody dampedBody(1.0f, Vector2(0.0f, 0.0f));

    dampedBody.setVelocity(Vector2(10.0f, 0.0f));
    dampedBody.setLinearDamping(1.0f);
    dampedBody.update(1.0f);

    assert(nearlyEqual(
        dampedBody.getVelocity().x,
        10.0f * std::exp(-1.0f)
    ));

    // Test 7: Higher damping should reduce velocity more.
    RigidBody lowDampingBody(1.0f, Vector2(0.0f, 0.0f));
    RigidBody highDampingBody(1.0f, Vector2(0.0f, 0.0f));

    lowDampingBody.setVelocity(Vector2(10.0f, 0.0f));
    highDampingBody.setVelocity(Vector2(10.0f, 0.0f));

    lowDampingBody.setLinearDamping(0.5f);
    highDampingBody.setLinearDamping(2.0f);

    lowDampingBody.update(1.0f);
    highDampingBody.update(1.0f);

    assert(
        highDampingBody.getVelocity().x
        <
        lowDampingBody.getVelocity().x
    );

    // Test 8: Damping should be consistent across time steps.
    RigidBody largeStepBody(1.0f, Vector2(0.0f, 0.0f));
    RigidBody smallStepBody(1.0f, Vector2(0.0f, 0.0f));

    largeStepBody.setVelocity(Vector2(10.0f, 0.0f));
    smallStepBody.setVelocity(Vector2(10.0f, 0.0f));

    largeStepBody.setLinearDamping(1.0f);
    smallStepBody.setLinearDamping(1.0f);

    largeStepBody.update(1.0f);

    for (int i = 0; i < 10; i++)
    {
        smallStepBody.update(0.1f);
    }

    assert(nearlyEqual(
        largeStepBody.getVelocity().x,
        smallStepBody.getVelocity().x
    ));

    // Test 9: Static bodies should remain unaffected by damping.
    staticBody.setLinearDamping(5.0f);
    staticBody.update(1.0f);

    assert(nearlyEqual(staticBody.getVelocity().x, 0.0f));
    assert(nearlyEqual(staticBody.getVelocity().y, 0.0f));

    // Test 10: Negative damping should throw an exception.
    bool negativeDampingRejected = false;

    try
    {
        dampedBody.setLinearDamping(-1.0f);
    }
    catch (const std::invalid_argument&)
    {
        negativeDampingRejected = true;
    }

    assert(negativeDampingRejected);

    // Test 11: AABB collider dimensions and bounds.
    AABBCollider box(1.5f, 0.75f);
    assert(nearlyEqual(box.getHalfWidth(), 1.5f));
    assert(nearlyEqual(box.getHalfHeight(), 0.75f));
    assert(nearlyEqual(box.getWidth(), 3.0f));
    assert(nearlyEqual(box.getHeight(), 1.5f));

    const Vector2 boxMin = box.getMin(Vector2(2.0f, 4.0f));
    const Vector2 boxMax = box.getMax(Vector2(2.0f, 4.0f));
    assert(nearlyEqual(boxMin.x, 0.5f));
    assert(nearlyEqual(boxMin.y, 3.25f));
    assert(nearlyEqual(boxMax.x, 3.5f));
    assert(nearlyEqual(boxMax.y, 4.75f));

    // Test 12: Non-positive AABB half-extents throw std::invalid_argument.
    bool invalidAABBRejected = false;
    try
    {
        AABBCollider invalidBox(0.0f, 1.0f);
    }
    catch (const std::invalid_argument&)
    {
        invalidAABBRejected = true;
    }
    assert(invalidAABBRejected);

    // Test 13: RigidBody with AABB collider defaults to locked rotation.
    RigidBody circleBody(1.0f, Vector2(0.0f, 0.0f), 0.5f);
    assert(circleBody.getColliderType() == ColliderType::Circle);

    RigidBody aabbBody(2.0f, Vector2(1.0f, 2.0f), box, 0.3f);
    assert(aabbBody.getColliderType() == ColliderType::AABB);
    assert(nearlyEqual(aabbBody.getAABBCollider().getHalfWidth(), 1.5f));
    assert(nearlyEqual(aabbBody.getAABBCollider().getHalfHeight(), 0.75f));
    assert(nearlyEqual(aabbBody.getInverseMass(), 0.5f));
    assert(nearlyEqual(aabbBody.getInverseMomentOfInertia(), 0.0f));
    assert(nearlyEqual(aabbBody.getRestitution(), 0.3f));

    aabbBody.applyForceAtPoint(Vector2(0.0f, 10.0f), Vector2(2.5f, 2.0f));
    aabbBody.update(1.0f);
    assert(nearlyEqual(aabbBody.getVelocity().y, 5.0f));
    assert(nearlyEqual(aabbBody.getAngularVelocity(), 0.0f));
    assert(nearlyEqual(aabbBody.getRotation(), 0.0f));

    std::cout << "All RigidBody tests passed!" << std::endl;

    return 0;
}
