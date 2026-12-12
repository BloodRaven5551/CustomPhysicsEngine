
#include <cassert>
#include <cmath>

#include "Collision/BroadPhase.h"
#include "Collision/CollisionDetector.h"
#include "Collision/CollisionResolver.h"

bool nearlyEqual(float a, float b)
{
    return std::fabs(a - b) < 0.001f;
}

int main()
{
    // Test overlapping circles

    RigidBody bodyA(1.0f, Vector2(0.0f, 0.0f), 2.0f);
    RigidBody bodyB(1.0f, Vector2(3.0f, 0.0f), 2.0f);

    CollisionInfo info =
        CollisionDetector::getCircleCollisionInfo(bodyA, bodyB);

    assert(info.isColliding);
    assert(nearlyEqual(info.normal.x, 1.0f));
    assert(nearlyEqual(info.penetration, 1.0f));

    // Test circles touching exactly

    RigidBody bodyC(1.0f, Vector2(0.0f, 0.0f), 1.0f);
    RigidBody bodyD(1.0f, Vector2(2.0f, 0.0f), 1.0f);

    info = CollisionDetector::getCircleCollisionInfo(bodyC, bodyD);

    assert(info.isColliding);
    assert(nearlyEqual(info.penetration, 0.0f));

    // Test separated circles

    RigidBody bodyE(1.0f, Vector2(0.0f, 0.0f), 1.0f);
    RigidBody bodyF(1.0f, Vector2(3.0f, 0.0f), 1.0f);

    info = CollisionDetector::getCircleCollisionInfo(bodyE, bodyF);

    assert(!info.isColliding);

    // Test circles with identical centres

    RigidBody bodyG(1.0f, Vector2(0.0f, 0.0f), 2.0f);
    RigidBody bodyH(1.0f, Vector2(0.0f, 0.0f), 1.0f);

    info = CollisionDetector::getCircleCollisionInfo(bodyG, bodyH);

    assert(info.isColliding);
    assert(nearlyEqual(info.penetration, 3.0f));

    // Test impulse collision resolution

    RigidBody bodyI(1.0f, Vector2(0.0f, 0.0f), 1.0f);
    RigidBody bodyJ(1.0f, Vector2(1.5f, 0.0f), 1.0f);

    bodyI.setVelocity(Vector2(1.0f, 0.0f));
    bodyJ.setVelocity(Vector2(-1.0f, 0.0f));

    info = CollisionDetector::getCircleCollisionInfo(bodyI, bodyJ);

    CollisionResolver::resolveCollision(bodyI, bodyJ, info);

    assert(nearlyEqual(bodyI.getVelocity().x, -0.2f));
    assert(nearlyEqual(bodyJ.getVelocity().x, 0.2f));

    // Test positional correction

    assert(bodyI.getPosition().x < 0.0f);
    assert(bodyJ.getPosition().x > 1.5f);

    // Test collision with a static body

    RigidBody staticBody(0.0f, Vector2(0.0f, 0.0f), 1.0f);
    RigidBody dynamicBody(1.0f, Vector2(1.5f, 0.0f), 1.0f);

    dynamicBody.setVelocity(Vector2(-1.0f, 0.0f));

    info = CollisionDetector::getCircleCollisionInfo(
        staticBody,
        dynamicBody
    );

    CollisionResolver::resolveCollision(
        staticBody,
        dynamicBody,
        info
    );

    assert(nearlyEqual(staticBody.getVelocity().x, 0.0f));
    assert(nearlyEqual(dynamicBody.getVelocity().x, 0.2f));

    // Test positional correction even when bodies are separating

    RigidBody bodyK(1.0f, Vector2(0.0f, 0.0f), 1.0f);
    RigidBody bodyL(1.0f, Vector2(1.5f, 0.0f), 1.0f);

    bodyK.setVelocity(Vector2(-1.0f, 0.0f));
    bodyL.setVelocity(Vector2(1.0f, 0.0f));

    info = CollisionDetector::getCircleCollisionInfo(bodyK, bodyL);

    CollisionResolver::resolveCollision(bodyK, bodyL, info);

    assert(bodyK.getPosition().x < 0.0f);
    assert(bodyL.getPosition().x > 1.5f);

    // Test circle-plane collision detection

    PlaneCollider floor(
        Vector2(0.0f, -1.0f),
        -5.0f
    );

    RigidBody bodyAbove(
        1.0f,
        Vector2(0.0f, 3.0f),
        1.0f
    );

    CollisionInfo noCollision =
        CollisionDetector::getCirclePlaneCollisionInfo(
            bodyAbove,
            floor
        );

    assert(!noCollision.isColliding);

    // Circle exactly touching the floor

    RigidBody bodyTouching(
        1.0f,
        Vector2(0.0f, 4.0f),
        1.0f
    );

    CollisionInfo touchingCollision =
        CollisionDetector::getCirclePlaneCollisionInfo(
            bodyTouching,
            floor
        );

    assert(touchingCollision.isColliding);
    assert(nearlyEqual(touchingCollision.penetration, 0.0f));

    // Circle penetrating the floor

    RigidBody bodyPenetrating(
        1.0f,
        Vector2(0.0f, 4.5f),
        1.0f
    );

    CollisionInfo penetratingCollision =
        CollisionDetector::getCirclePlaneCollisionInfo(
            bodyPenetrating,
            floor
        );

    assert(penetratingCollision.isColliding);
    assert(nearlyEqual(penetratingCollision.penetration, 0.5f));

    assert(nearlyEqual(penetratingCollision.normal.x, 0.0f));
    assert(nearlyEqual(penetratingCollision.normal.y, -1.0f));

    // Test circle-plane collision resolution

    PlaneCollider testFloor(
        Vector2(0.0f, -1.0f),
        -5.0f
    );

    RigidBody fallingBall(
        1.0f,
        Vector2(0.0f, 4.5f),
        1.0f
    );

    fallingBall.setVelocity(Vector2(0.0f, 4.0f));

    CollisionInfo floorCollision =
        CollisionDetector::getCirclePlaneCollisionInfo(
            fallingBall,
            testFloor
        );

    CollisionResolver::resolveCirclePlaneCollision(
        fallingBall,
        testFloor,
        floorCollision
    );

    assert(nearlyEqual(fallingBall.getVelocity().y, -0.8f));
    assert(fallingBall.getPosition().y < 4.5f);

    // Ball already moving away from the floor

    RigidBody risingBall(
        1.0f,
        Vector2(0.0f, 4.5f),
        1.0f
    );

    risingBall.setVelocity(Vector2(0.0f, -3.0f));

    CollisionInfo risingCollision =
        CollisionDetector::getCirclePlaneCollisionInfo(
            risingBall,
            testFloor
        );

    CollisionResolver::resolveCirclePlaneCollision(
        risingBall,
        testFloor,
        risingCollision
    );

    assert(nearlyEqual(risingBall.getVelocity().y, -3.0f));
    assert(risingBall.getPosition().y < 4.5f);

    // Test different restitution values

    RigidBody lowRestitutionBody(
        1.0f,
        Vector2(0.0f, 0.0f),
        1.0f,
        0.2f
    );

    RigidBody highRestitutionBody(
        1.0f,
        Vector2(1.5f, 0.0f),
        1.0f,
        0.9f
    );

    lowRestitutionBody.setVelocity(Vector2(5.0f, 0.0f));
    highRestitutionBody.setVelocity(Vector2(-5.0f, 0.0f));

    CollisionInfo restitutionCollision =
        CollisionDetector::getCircleCollisionInfo(
            lowRestitutionBody,
            highRestitutionBody
        );

    CollisionResolver::resolveCollision(
        lowRestitutionBody,
        highRestitutionBody,
        restitutionCollision
    );

    assert(nearlyEqual(
        lowRestitutionBody.getVelocity().x,
        -1.0f
    ));

    assert(nearlyEqual(
        highRestitutionBody.getVelocity().x,
        1.0f
    ));

    // Test perfectly elastic collision

    RigidBody elasticBodyA(
        1.0f,
        Vector2(0.0f, 0.0f),
        1.0f,
        1.0f
    );

    RigidBody elasticBodyB(
        1.0f,
        Vector2(1.5f, 0.0f),
        1.0f,
        1.0f
    );

    elasticBodyA.setVelocity(Vector2(5.0f, 0.0f));
    elasticBodyB.setVelocity(Vector2(-5.0f, 0.0f));

    CollisionInfo elasticCollision =
        CollisionDetector::getCircleCollisionInfo(
            elasticBodyA,
            elasticBodyB
        );

    CollisionResolver::resolveCollision(
        elasticBodyA,
        elasticBodyB,
        elasticCollision
    );

    assert(nearlyEqual(elasticBodyA.getVelocity().x, -5.0f));
    assert(nearlyEqual(elasticBodyB.getVelocity().x, 5.0f));

    // Surface restitution test

    {
        RigidBody ball(
            1.0f,
            Vector2(0.0f, 4.5f),
            0.5f,
            0.9f
        );

        PlaneCollider floor(
            Vector2(0.0f, -1.0f),
            -5.0f,
            0.2f
        );

        ball.setVelocity(Vector2(0.0f, 4.0f));

        CollisionInfo collision =
            CollisionDetector::getCirclePlaneCollisionInfo(
                ball,
                floor
            );

        assert(collision.isColliding);

        CollisionResolver::resolveCirclePlaneCollision(
            ball,
            floor,
            collision
        );

        assert(nearlyEqual(ball.getVelocity().y, -0.8f));
    }

    // High-restitution surface test

    {
        RigidBody ball(
            1.0f,
            Vector2(0.0f, 4.5f),
            0.5f,
            0.2f
        );

        PlaneCollider floor(
            Vector2(0.0f, -1.0f),
            -5.0f,
            0.9f
        );

        ball.setVelocity(Vector2(0.0f, 4.0f));

        CollisionInfo collision =
            CollisionDetector::getCirclePlaneCollisionInfo(
                ball,
                floor
            );

        assert(collision.isColliding);

        CollisionResolver::resolveCirclePlaneCollision(
            ball,
            floor,
            collision
        );

        assert(nearlyEqual(ball.getVelocity().y, -0.8f));
    }

    // Test friction between two bodies

    {
        RigidBody bodyA(
            1.0f,
            Vector2(0.0f, 0.0f),
            1.0f,
            0.0f
        );

        RigidBody bodyB(
            1.0f,
            Vector2(1.5f, 0.0f),
            1.0f,
            0.0f
        );

        bodyA.getMaterial().setStaticFriction(1.0f);
        bodyA.getMaterial().setDynamicFriction(0.8f);

        bodyB.getMaterial().setStaticFriction(1.0f);
        bodyB.getMaterial().setDynamicFriction(0.8f);

        bodyA.setVelocity(Vector2(2.0f, 1.0f));
        bodyB.setVelocity(Vector2(-2.0f, 0.0f));

        CollisionInfo collision =
            CollisionDetector::getCircleCollisionInfo(
                bodyA,
                bodyB
            );

        CollisionResolver::resolveCollision(
            bodyA,
            bodyB,
            collision
        );

        assert(std::fabs(bodyA.getVelocity().y) < 1.0f);
    }

    // Test frictionless body collision

    {
        RigidBody bodyA(
            1.0f,
            Vector2(0.0f, 0.0f),
            1.0f,
            0.0f
        );

        RigidBody bodyB(
            1.0f,
            Vector2(1.5f, 0.0f),
            1.0f,
            0.0f
        );

        bodyA.getMaterial().setDynamicFriction(0.0f);
        bodyA.getMaterial().setStaticFriction(0.0f);

        bodyB.getMaterial().setDynamicFriction(0.0f);
        bodyB.getMaterial().setStaticFriction(0.0f);

        bodyA.setVelocity(Vector2(2.0f, 1.0f));
        bodyB.setVelocity(Vector2(-2.0f, 0.0f));

        CollisionInfo collision =
            CollisionDetector::getCircleCollisionInfo(
                bodyA,
                bodyB
            );

        CollisionResolver::resolveCollision(
            bodyA,
            bodyB,
            collision
        );

        assert(nearlyEqual(bodyA.getVelocity().y, 1.0f));
        assert(nearlyEqual(bodyB.getVelocity().y, 0.0f));
    }

    // Test friction during a plane impact

    {
        RigidBody ball(
            1.0f,
            Vector2(0.0f, 4.5f),
            0.5f,
            0.0f
        );

        PlaneCollider floor(
            Vector2(0.0f, -1.0f),
            -5.0f,
            0.0f,
            1.0f,
            0.8f
        );

        ball.setVelocity(Vector2(3.0f, 4.0f));

        CollisionInfo collision =
            CollisionDetector::getCirclePlaneCollisionInfo(
                ball,
                floor
            );

        CollisionResolver::resolveCirclePlaneCollision(
            ball,
            floor,
            collision
        );

        assert(std::fabs(ball.getVelocity().x) < 3.0f);
    }

    // Test friction at resting contact

    {
        RigidBody ball(
            1.0f,
            Vector2(0.0f, 4.5f),
            0.5f,
            0.0f
        );

        PlaneCollider floor(
            Vector2(0.0f, -1.0f),
            -5.0f,
            0.0f,
            1.0f,
            0.8f
        );

        ball.setVelocity(Vector2(3.0f, 0.0f));
        ball.setAngularVelocity(0.0f);

        CollisionInfo collision =
            CollisionDetector::getCirclePlaneCollisionInfo(
                ball,
                floor
            );

        CollisionResolver::resolveCirclePlaneCollision(
            ball,
            floor,
            collision,
            Vector2(0.0f, 9.8f),
            1.0f / 60.0f
        );

        assert(std::fabs(ball.getVelocity().x) < 3.0f);
        assert(std::fabs(ball.getAngularVelocity()) > 0.001f);
    }

    // Test AABB-AABB collision detection (overlap on X, overlap on Y, separated)
    {
        RigidBody boxA(1.0f, Vector2(0.0f, 0.0f), AABBCollider(1.0f, 1.0f));
        RigidBody boxB(1.0f, Vector2(1.5f, 0.2f), AABBCollider(1.0f, 1.0f));

        CollisionInfo hitX = CollisionDetector::getCollisionInfo(boxA, boxB);
        assert(hitX.isColliding);
        assert(nearlyEqual(hitX.normal.x, 1.0f));
        assert(nearlyEqual(hitX.normal.y, 0.0f));
        assert(nearlyEqual(hitX.penetration, 0.5f));
        assert(nearlyEqual(hitX.contactPoint.x, 0.75f));

        RigidBody boxC(1.0f, Vector2(0.2f, -1.6f), AABBCollider(1.0f, 1.0f));
        CollisionInfo hitY = CollisionDetector::getCollisionInfo(boxA, boxC);
        assert(hitY.isColliding);
        assert(nearlyEqual(hitY.normal.x, 0.0f));
        assert(nearlyEqual(hitY.normal.y, -1.0f));
        assert(nearlyEqual(hitY.penetration, 0.4f));

        RigidBody boxFar(1.0f, Vector2(3.0f, 0.0f), AABBCollider(1.0f, 1.0f));
        CollisionInfo miss = CollisionDetector::getCollisionInfo(boxA, boxFar);
        assert(!miss.isColliding);
    }

    // Test Circle-AABB and AABB-Circle symmetry, corner hit, and deep center overlap
    {
        RigidBody circle(1.0f, Vector2(0.0f, 0.0f), 1.0f);
        RigidBody box(1.0f, Vector2(1.5f, 0.0f), AABBCollider(1.0f, 1.0f));

        CollisionInfo circleFirst = CollisionDetector::getCollisionInfo(circle, box);
        assert(circleFirst.isColliding);
        assert(nearlyEqual(circleFirst.normal.x, 1.0f));
        assert(nearlyEqual(circleFirst.normal.y, 0.0f));
        assert(nearlyEqual(circleFirst.penetration, 0.5f));
        assert(nearlyEqual(circleFirst.contactPoint.x, 0.5f));

        CollisionInfo boxFirst = CollisionDetector::getCollisionInfo(box, circle);
        assert(boxFirst.isColliding);
        assert(nearlyEqual(boxFirst.normal.x, -1.0f));
        assert(nearlyEqual(boxFirst.normal.y, 0.0f));
        assert(nearlyEqual(boxFirst.penetration, 0.5f));

        // Circle center inside AABB
        RigidBody insideCircle(1.0f, Vector2(1.8f, 0.0f), 1.0f);
        CollisionInfo insideHit = CollisionDetector::getCollisionInfo(insideCircle, box);
        assert(insideHit.isColliding);
        assert(nearlyEqual(insideHit.normal.x, -1.0f));
        assert(nearlyEqual(insideHit.normal.y, 0.0f));
        assert(nearlyEqual(insideHit.penetration, 1.7f));
    }

    // Test AABB-Plane collision detection (flat floor and 45-degree slope)
    {
        RigidBody box(1.0f, Vector2(0.0f, 4.2f), AABBCollider(1.0f, 1.0f));
        PlaneCollider floor(Vector2(0.0f, -1.0f), -5.0f);

        CollisionInfo floorHit = CollisionDetector::getPlaneCollisionInfo(box, floor);
        assert(floorHit.isColliding);
        assert(nearlyEqual(floorHit.normal.x, 0.0f));
        assert(nearlyEqual(floorHit.normal.y, -1.0f));
        assert(nearlyEqual(floorHit.penetration, 0.2f));
        assert(nearlyEqual(floorHit.contactPoint.x, 0.0f));
        assert(nearlyEqual(floorHit.contactPoint.y, 5.0f));

        const float invSqrt2 = 1.0f / std::sqrt(2.0f);
        PlaneCollider slope(Vector2(invSqrt2, -invSqrt2), 0.0f);
        RigidBody slopeBox(1.0f, Vector2(0.5f, -0.5f), AABBCollider(1.0f, 1.0f));
        // signedDistance = (0.5 - (-0.5))/sqrt(2) = 1/sqrt(2); r_eff = 2/sqrt(2)
        CollisionInfo slopeHit = CollisionDetector::getPlaneCollisionInfo(slopeBox, slope);
        assert(slopeHit.isColliding);
        assert(nearlyEqual(slopeHit.penetration, invSqrt2));
    }

    // Test BroadPhase Sweep-and-Prune pruning, touching pairs, and brute-force equivalence
    {
        RigidBody b0(1.0f, Vector2(0.0f, 0.0f), 0.5f);
        RigidBody b1(1.0f, Vector2(0.8f, 0.0f), 0.5f);
        RigidBody b2(1.0f, Vector2(5.0f, 0.0f), AABBCollider(0.5f, 0.5f));
        RigidBody b3(1.0f, Vector2(5.4f, 0.6f), 0.5f);
        RigidBody b4(1.0f, Vector2(0.2f, 4.0f), 0.5f); // Shares X with b0/b1, separated in Y
        RigidBody s0(0.0f, Vector2(20.0f, 0.0f), AABBCollider(1.0f, 1.0f));
        RigidBody s1(0.0f, Vector2(20.5f, 0.0f), AABBCollider(1.0f, 1.0f)); // Static-static skipped

        std::vector<RigidBody*> bodies{ &b4, &s1, &b2, &b0, &b3, &b1, &s0 };

        const std::vector<BroadPhasePair> pairs =
            BroadPhase::findCandidatePairs(bodies);

        // Out of 21 unordered pairs, only (b0, b1) and (b2, b3) overlap in both X and Y.
        assert(pairs.size() == 2);

        // Brute-force equivalence check on all dynamic/mixed pairs:
        std::size_t bruteForceColliding = 0;
        for (size_t i = 0; i < bodies.size(); ++i)
        {
            for (size_t j = i + 1; j < bodies.size(); ++j)
            {
                if (bodies[i]->getInverseMass() == 0.0f &&
                    bodies[j]->getInverseMass() == 0.0f)
                {
                    continue;
                }
                if (CollisionDetector::getCollisionInfo(*bodies[i], *bodies[j]).isColliding)
                {
                    bruteForceColliding++;
                }
            }
        }

        std::size_t broadPhaseColliding = 0;
        for (const BroadPhasePair& pair : pairs)
        {
            if (CollisionDetector::getCollisionInfo(*pair.bodyA, *pair.bodyB).isColliding)
            {
                broadPhaseColliding++;
            }
        }

        assert(broadPhaseColliding == bruteForceColliding);
    }

    // Test BroadPhase rotated OBB world bounds
    {
        const float pi = std::acos(-1.0f);
        RigidBody rotatedSquare(
            1.0f,
            Vector2(2.0f, 3.0f),
            OBBCollider(1.0f, 1.0f),
            pi * 0.25f
        );
        const WorldAABB squareBounds =
            BroadPhase::computeBodyAABB(rotatedSquare);
        const float diag = std::sqrt(2.0f);
        assert(nearlyEqual(squareBounds.min.x, 2.0f - diag));
        assert(nearlyEqual(squareBounds.max.x, 2.0f + diag));
        assert(nearlyEqual(squareBounds.min.y, 3.0f - diag));
        assert(nearlyEqual(squareBounds.max.y, 3.0f + diag));

        RigidBody rotatedRect(
            1.0f,
            Vector2(0.0f, 0.0f),
            OBBCollider(2.0f, 0.5f),
            pi * 0.5f
        );
        const WorldAABB rectBounds =
            BroadPhase::computeBodyAABB(rotatedRect);
        assert(nearlyEqual(rectBounds.max.x, 0.5f));
        assert(nearlyEqual(rectBounds.max.y, 2.0f));
    }

    return 0;
}
