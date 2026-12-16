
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

    // Test 14: OBBCollider dimensions, validation, and rotated vertices.
    OBBCollider obb(2.0f, 1.0f);
    assert(nearlyEqual(obb.getWidth(), 4.0f));
    assert(nearlyEqual(obb.getHeight(), 2.0f));

    bool invalidOBBRejected = false;
    try
    {
        OBBCollider invalidOBB(1.0f, -0.5f);
    }
    catch (const std::invalid_argument&)
    {
        invalidOBBRejected = true;
    }
    assert(invalidOBBRejected);

    const float halfPi = std::acos(-1.0f) * 0.5f;
    const auto rotVerts = obb.getVertices(Vector2(0.0f, 0.0f), halfPi);
    // At +90 deg, local +X (halfWidth=2) points along +Y, local +Y (halfHeight=1) points along -X
    assert(nearlyEqual(rotVerts[0].x, 1.0f));
    assert(nearlyEqual(rotVerts[0].y, -2.0f));

    // Test 15: OBB RigidBody uses rectangle inertia I = (1/12)*m*(w^2 + h^2) and rotates.
    // m = 6, w = 4 (hx = 2), h = 2 (hy = 1) -> I = (1/12)*6*(16 + 4) = 10
    RigidBody obbBody(6.0f, Vector2(0.0f, 0.0f), obb, 0.0f, 0.4f);
    assert(obbBody.getColliderType() == ColliderType::OBB);
    assert(nearlyEqual(obbBody.getMomentOfInertia(), 10.0f));
    assert(nearlyEqual(obbBody.getInverseMomentOfInertia(), 0.1f));

    obbBody.applyForceAtPoint(Vector2(0.0f, 5.0f), Vector2(2.0f, 0.0f));
    obbBody.update(1.0f);
    // torque = 2 * 5 = 10 -> alpha = 1.0 rad/s^2 -> omega = 1.0 rad/s
    assert(nearlyEqual(obbBody.getAngularVelocity(), 1.0f));
    assert(nearlyEqual(obbBody.getRotation(), 1.0f));

    RigidBody staticOBB(0.0f, Vector2(0.0f, 0.0f), obb, 0.25f);
    assert(nearlyEqual(staticOBB.getMomentOfInertia(), 0.0f));
    assert(nearlyEqual(staticOBB.getInverseMomentOfInertia(), 0.0f));
    assert(nearlyEqual(staticOBB.getRotation(), 0.25f));
    assert(!staticOBB.isAwake());

    // Test 16: Sleep state and automatic wake-up on force/velocity/position changes.
    RigidBody sleepBody(1.0f, Vector2(0.0f, 0.0f), 0.5f);
    assert(sleepBody.isAwake());
    assert(sleepBody.canSleep());

    sleepBody.setVelocity(Vector2(2.0f, -1.0f));
    sleepBody.setAngularVelocity(1.5f);
    sleepBody.setAwake(false);

    assert(!sleepBody.isAwake());
    assert(nearlyEqual(sleepBody.getVelocity().x, 0.0f));
    assert(nearlyEqual(sleepBody.getVelocity().y, 0.0f));
    assert(nearlyEqual(sleepBody.getAngularVelocity(), 0.0f));

    sleepBody.applyForce(Vector2(3.0f, 0.0f));
    assert(sleepBody.isAwake());

    sleepBody.setAwake(false);
    sleepBody.setCanSleep(false);
    assert(!sleepBody.canSleep());
    assert(sleepBody.isAwake());

    // Test 17: PolygonCollider winding, centroid recentering, convexity, and inertia.
    {
        // Reversed (CW in math coordinates) rectangle corners match OBB inertia.
        const PolygonCollider polyBox({
            Vector2(-2.0f, -1.0f),
            Vector2(-2.0f, 1.0f),
            Vector2(2.0f, 1.0f),
            Vector2(2.0f, -1.0f)
        });
        assert(polyBox.getVertexCount() == 4);
        assert(nearlyEqual(polyBox.getUnitMomentOfInertia(), 5.0f / 3.0f));

        RigidBody polyBoxBody(6.0f, Vector2(0.0f, 0.0f), polyBox, 0.0f, 0.3f);
        assert(polyBoxBody.getColliderType() == ColliderType::Polygon);
        assert(nearlyEqual(polyBoxBody.getMomentOfInertia(), 10.0f));

        // Asymmetric triangle gets recentered around its centroid (2, 1).
        const PolygonCollider shiftedTri({
            Vector2(0.0f, 0.0f),
            Vector2(6.0f, 0.0f),
            Vector2(0.0f, 3.0f)
        });
        Vector2 vertexSum(0.0f, 0.0f);
        for (const Vector2& v : shiftedTri.getVertices())
        {
            vertexSum += v;
        }
        assert(nearlyEqual(vertexSum.x, 0.0f));
        assert(nearlyEqual(vertexSum.y, 0.0f));

        // Concave polygon must throw std::invalid_argument.
        bool threwOnConcave = false;
        try
        {
            const PolygonCollider concave({
                Vector2(-1.0f, -1.0f),
                Vector2(1.0f, -1.0f),
                Vector2(0.0f, 0.0f),
                Vector2(1.0f, 1.0f),
                Vector2(-1.0f, 1.0f)
            });
            (void)concave;
        }
        catch (const std::invalid_argument&)
        {
            threwOnConcave = true;
        }
        assert(threwOnConcave);
    }

    // Test 18: CapsuleCollider validation, endpoints, and composite moment of inertia.
    {
        bool threwOnInvalid = false;
        try
        {
            const CapsuleCollider badRadius(0.0f, 0.5f);
            (void)badRadius;
        }
        catch (const std::invalid_argument&)
        {
            threwOnInvalid = true;
        }
        assert(threwOnInvalid);

        // Degenerate zero half-length capsule matches circle moment of inertia (0.5 * m * r^2)
        const CapsuleCollider diskCapsule(0.6f, 0.0f);
        RigidBody diskCapBody(4.0f, Vector2(0.0f, 0.0f), diskCapsule, 0.0f, 0.2f);
        assert(diskCapBody.getColliderType() == ColliderType::Capsule);
        assert(nearlyEqual(diskCapBody.getMomentOfInertia(), 0.5f * 4.0f * 0.36f));

        // Standard capsule inertia exceeds same-radius disk inertia
        const CapsuleCollider pill(0.3f, 0.7f);
        RigidBody pillBody(3.0f, Vector2(1.0f, 2.0f), pill, 0.5f, 0.3f);
        assert(pillBody.getMomentOfInertia() > 0.5f * 3.0f * 0.09f);

        Vector2 a;
        Vector2 b;
        pill.getWorldEndpoints(Vector2(1.0f, 2.0f), 0.0f, a, b);
        assert(nearlyEqual(a.x, 1.0f) && nearlyEqual(a.y, 1.3f));
        assert(nearlyEqual(b.x, 1.0f) && nearlyEqual(b.y, 2.7f));
    }

    // Test 19: CompoundCollider CoM recentering and parallel-axis composite inertia
    {
        bool threwOnEmpty = false;
        try
        {
            const CompoundCollider emptyComp(std::vector<CompoundChildShape>{});
            (void)emptyComp;
        }
        catch (const std::invalid_argument&)
        {
            threwOnEmpty = true;
        }
        assert(threwOnEmpty);

        // Two equal disks at (-2, 0) and (+2, 0) of radius 1 -> I_unit = 0.5*1^2 + 2^2 = 4.5
        const CompoundCollider dumbbell({
            CompoundCollider::makeCircle(1.0f, Vector2(-2.0f, 0.0f)),
            CompoundCollider::makeCircle(1.0f, Vector2(2.0f, 0.0f))
        });
        assert(dumbbell.getChildCount() == 2);
        assert(nearlyEqual(dumbbell.getCentroidShift().x, 0.0f));
        assert(nearlyEqual(dumbbell.getUnitMomentOfInertia(), 4.5f));
        assert(nearlyEqual(dumbbell.getBoundingRadius(), 3.0f));
        assert(nearlyEqual(dumbbell.getMinimumExtent(), 1.0f));

        RigidBody dumbBody(4.0f, Vector2(0.0f, 0.0f), dumbbell, 0.0f, 0.3f);
        assert(dumbBody.getColliderType() == ColliderType::Compound);
        assert(nearlyEqual(dumbBody.getMomentOfInertia(), 18.0f));

        // Unequal boxes recenter around weighted CoM: 1x1 box (area 1) at (0,0) + 1x1 box (area 1) at (4,0) -> shift (2,0)
        const CompoundCollider shifted({
            CompoundCollider::makeBox(0.5f, 0.5f, Vector2(0.0f, 0.0f)),
            CompoundCollider::makeBox(0.5f, 0.5f, Vector2(4.0f, 0.0f))
        });
        assert(nearlyEqual(shifted.getCentroidShift().x, 2.0f));
        assert(nearlyEqual(shifted.getChildren()[0].localPosition.x, -2.0f));
        assert(nearlyEqual(shifted.getChildren()[1].localPosition.x, 2.0f));
    }

    // Test 20: BodyType switching (Static / Kinematic / Dynamic) and local/point impulses
    {
        RigidBody rocket(2.0f, Vector2(0.0f, 0.0f), OBBCollider(0.5f, 1.0f), 1.57079632679f, 0.2f);
        assert(rocket.isDynamic());

        // Local up vector (0, -1) rotated by +90 deg becomes (+1, 0) in world space
        const Vector2 worldDir = rocket.getWorldVector(Vector2(0.0f, -1.0f));
        assert(nearlyEqual(worldDir.x, 1.0f));
        assert(nearlyEqual(worldDir.y, 0.0f));

        // Impulse at off-center point produces both linear and angular velocity deltas
        rocket.applyImpulseAtPoint(Vector2(0.0f, -4.0f), rocket.getPosition() + Vector2(0.5f, 0.0f));
        assert(nearlyEqual(rocket.getVelocity().y, -2.0f));
        assert(rocket.getAngularVelocity() < 0.0f);

        // Local thruster force at local offset builds force & torque cleanly
        rocket.applyLocalForceAtLocalPoint(Vector2(10.0f, 0.0f), Vector2(0.0f, 0.5f));
        rocket.integrateVelocities(1.0f);
        assert(rocket.getVelocity().magnitude() > 2.0f);

        // Switching to Kinematic zeroes inverse mass/inertia while keeping velocity control
        rocket.setBodyType(BodyType::Kinematic);
        assert(rocket.isKinematic());
        assert(nearlyEqual(rocket.getInverseMass(), 0.0f));
        assert(nearlyEqual(rocket.getInverseMomentOfInertia(), 0.0f));
        assert(rocket.isAwake());

        // Switching back to Dynamic restores original mass & box inertia cleanly
        rocket.setBodyType(BodyType::Dynamic);
        assert(rocket.isDynamic());
        assert(nearlyEqual(rocket.getMass(), 2.0f));
        assert(nearlyEqual(rocket.getInverseMass(), 0.5f));
        assert(rocket.getInverseMomentOfInertia() > 0.0f);

        // Switching to Static zeroes velocities and sleeps
        rocket.setBodyType(BodyType::Static);
        assert(rocket.isStatic());
        assert(!rocket.isAwake());
        assert(nearlyEqual(rocket.getVelocity().magnitude(), 0.0f));
    }

    // Test 21: Post-spawn mass & collider editing wakes sleeping bodies and updates inertia
    {
        RigidBody morph(2.0f, Vector2(0.0f, 0.0f), 0.5f, 0.1f);
        assert(nearlyEqual(morph.getMass(), 2.0f));
        assert(nearlyEqual(morph.getMomentOfInertia(), 0.5f * 2.0f * 0.25f));

        morph.setAwake(false);
        assert(!morph.isAwake());

        morph.setMass(6.0f);
        assert(morph.isAwake());
        assert(nearlyEqual(morph.getMass(), 6.0f));
        assert(nearlyEqual(morph.getInverseMass(), 1.0f / 6.0f));
        assert(nearlyEqual(morph.getMomentOfInertia(), 0.5f * 6.0f * 0.25f));

        morph.setAwake(false);
        morph.setOBBCollider(OBBCollider(0.6f, 0.4f));
        assert(morph.isAwake());
        assert(morph.getColliderType() == ColliderType::OBB);
        assert(morph.getMomentOfInertia() > 0.0f);

        morph.setPolygonCollider(PolygonCollider::makeRegular(6, 0.5f));
        assert(morph.getColliderType() == ColliderType::Polygon);
        assert(morph.getPolygonCollider().getVertexCount() == 6);
        assert(morph.getMomentOfInertia() > 0.0f);

        morph.setCapsuleCollider(CapsuleCollider(0.3f, 0.7f));
        assert(morph.getColliderType() == ColliderType::Capsule);
        assert(morph.getMomentOfInertia() > 0.5f * 6.0f * 0.09f);

        morph.setCircleCollider(CircleCollider(0.5f));
        assert(morph.getColliderType() == ColliderType::Circle);
        assert(nearlyEqual(morph.getMomentOfInertia(), 0.5f * 6.0f * 0.25f));
    }

    // Test 22: Post-spawn Compound/Chain collider setters and uniform shape scaling
    {
        const PolygonCollider hex = PolygonCollider::makeRegular(6, 0.5f);
        const PolygonCollider bigHex = hex.scaled(2.0f);
        assert(nearlyEqual(bigHex.getBoundingRadius(), hex.getBoundingRadius() * 2.0f));

        const CompoundCollider comp({
            CompoundCollider::makeBox(0.5f, 0.2f, Vector2(-0.5f, 0.0f)),
            CompoundCollider::makeBox(0.5f, 0.2f, Vector2(0.5f, 0.0f))
        });
        const CompoundCollider bigComp = comp.scaled(2.0f);
        assert(nearlyEqual(bigComp.getBoundingRadius(), comp.getBoundingRadius() * 2.0f));

        RigidBody body(4.0f, Vector2(2.0f, 3.0f), 0.5f, 0.1f);
        body.setCompoundCollider(comp);
        const float iBefore = body.getMomentOfInertia();
        body.setCompoundCollider(bigComp);
        assert(body.getColliderType() == ColliderType::Compound);
        assert(nearlyEqual(body.getMomentOfInertia(), iBefore * 4.0f));

        const ChainCollider arc = ChainCollider::makeArc(Vector2(0.0f, 0.0f), 2.0f, 3.14159265f, 0.0f, 8);
        const ChainCollider bigArc = arc.scaled(1.5f);
        body.setBodyType(BodyType::Static);
        body.setChainCollider(bigArc);
        assert(body.getColliderType() == ColliderType::Chain);
        assert(nearlyEqual(body.getChainCollider().getBoundingRadius(), 3.0f + bigArc.getEdgeRadius()));
    }

    std::cout << "All RigidBody tests passed!" << std::endl;

    return 0;
}
