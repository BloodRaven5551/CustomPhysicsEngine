
#include <cassert>
#include <cmath>

#include "Collision/BroadPhase.h"
#include "Collision/CollisionDetector.h"
#include "Collision/CollisionResolver.h"
#include "Collision/DynamicAABBTree.h"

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

    // Test Circle-OBB and OBB-Circle detection (45-deg rotated box)
    {
        const float pi = std::acos(-1.0f);
        const float invSqrt2 = 1.0f / std::sqrt(2.0f);
        RigidBody diamond(
            1.0f,
            Vector2(0.0f, 0.0f),
            OBBCollider(1.0f, 1.0f),
            pi * 0.25f
        );
        // Flat face at 45 deg is distance 1.0 from origin along (invSqrt2, invSqrt2)
        RigidBody ball(1.0f, Vector2(1.4f * invSqrt2, 1.4f * invSqrt2), 0.5f);

        CollisionInfo hit = CollisionDetector::getCollisionInfo(ball, diamond);
        assert(hit.isColliding);
        assert(nearlyEqual(hit.normal.x, -invSqrt2));
        assert(nearlyEqual(hit.normal.y, -invSqrt2));
        assert(nearlyEqual(hit.penetration, 0.1f));

        CollisionInfo revHit = CollisionDetector::getCollisionInfo(diamond, ball);
        assert(revHit.isColliding);
        assert(nearlyEqual(revHit.normal.x, invSqrt2));
        assert(nearlyEqual(revHit.normal.y, invSqrt2));
    }

    // Test OBB-Plane detection (45-deg tilted square on horizontal floor)
    {
        const float pi = std::acos(-1.0f);
        const float sqrt2 = std::sqrt(2.0f);
        PlaneCollider floor(Vector2(0.0f, -1.0f), -5.0f);
        // Deepest corner reaches y = center.y + sqrt2 -> at y = 3.7, deepest = 5.1142 -> pen ~ 0.1142
        RigidBody tiltedBox(
            1.0f,
            Vector2(2.0f, 3.7f),
            OBBCollider(1.0f, 1.0f),
            pi * 0.25f
        );

        CollisionInfo hit = CollisionDetector::getPlaneCollisionInfo(tiltedBox, floor);
        assert(hit.isColliding);
        assert(nearlyEqual(hit.normal.x, 0.0f));
        assert(nearlyEqual(hit.normal.y, -1.0f));
        assert(nearlyEqual(hit.penetration, sqrt2 - 1.3f));
        assert(nearlyEqual(hit.contactPoint.x, 2.0f));
        assert(nearlyEqual(hit.contactPoint.y, 5.0f));
    }

    // Test OBB-OBB SAT (separated, rotated diamond vs AABB, and tilted corner hit)
    {
        const float pi = std::acos(-1.0f);
        const float invSqrt2 = 1.0f / std::sqrt(2.0f);
        RigidBody diamond(
            1.0f,
            Vector2(0.0f, 0.0f),
            OBBCollider(1.0f, 1.0f),
            pi * 0.25f
        );

        // Two 45-deg squares aligned along 45 deg diagonal: center dist = 1.8 -> pen = 2.0 - 1.8 = 0.2
        RigidBody diamond2(
            1.0f,
            Vector2(1.8f * invSqrt2, 1.8f * invSqrt2),
            OBBCollider(1.0f, 1.0f),
            pi * 0.25f
        );
        CollisionInfo obbHit = CollisionDetector::getCollisionInfo(diamond, diamond2);
        assert(obbHit.isColliding);
        assert(nearlyEqual(obbHit.normal.x, invSqrt2));
        assert(nearlyEqual(obbHit.normal.y, invSqrt2));
        assert(nearlyEqual(obbHit.penetration, 0.2f));

        // Separated only on rotated axis: at (1.5, 1.5), AABB would overlap (1.5 < 1.414+1),
        // but diamond face distance is 1.0 along (invSqrt2, invSqrt2) and (1.5,1.5) projects to 2.121
        RigidBody cornerBox(1.0f, Vector2(1.8f, 1.8f), AABBCollider(0.5f, 0.5f));
        // On 45-deg axis: proj(center) = 3.6*invSqrt2 = 2.5456; rA = 1.0, rB = 1.0*invSqrt2 = 0.7071 -> separated!
        CollisionInfo satSeparated = CollisionDetector::getCollisionInfo(diamond, cornerBox);
        assert(!satSeparated.isColliding);

        // AABB-OBB touching corner hit
        RigidBody hitBox(1.0f, Vector2(2.0f, 0.0f), AABBCollider(0.8f, 0.8f));
        // Along X: diamond extent is sqrt(2) ~ 1.4142, hitBox extent is 0.8 -> sum 2.2142 > 2.0
        CollisionInfo aabbObbHit = CollisionDetector::getCollisionInfo(diamond, hitBox);
        assert(aabbObbHit.isColliding);
        assert(nearlyEqual(aabbObbHit.normal.x, 1.0f));
        assert(nearlyEqual(aabbObbHit.normal.y, 0.0f));
        assert(nearlyEqual(aabbObbHit.penetration, std::sqrt(2.0f) + 0.8f - 2.0f));
    }

    // Test 2-point ContactManifold for flat OBB-Plane and OBB-AABB contacts
    {
        PlaneCollider floor(Vector2(0.0f, -1.0f), -5.0f);
        RigidBody flatOBB(1.0f, Vector2(0.0f, 4.61f), OBBCollider(0.65f, 0.4f), 0.0f);
        const ContactManifold planeManifold =
            CollisionDetector::getPlaneCollisionManifold(flatOBB, floor);

        assert(planeManifold.count == 2);
        assert(nearlyEqual(planeManifold.points[0].contactPoint.x, -0.65f));
        assert(nearlyEqual(planeManifold.points[1].contactPoint.x, 0.65f));

        RigidBody crate(1.0f, Vector2(0.0f, 5.5f), AABBCollider(0.6f, 0.5f));
        const ContactManifold boxManifold =
            CollisionDetector::getCollisionManifold(flatOBB, crate);

        assert(boxManifold.count == 2);
        // normal = (0, 1) -> tangent = (-1, 0), so points are ordered +0.6 then -0.6
        assert(nearlyEqual(boxManifold.points[0].contactPoint.x, 0.6f));
        assert(nearlyEqual(boxManifold.points[1].contactPoint.x, -0.6f));
    }

    // Test PolygonCollider collisions: Plane, Circle, SAT Polygon-Polygon, Polygon-OBB, and BroadPhase
    {
        // 1. Flat-bottom pentagon/trapezoid vs floor plane (2-point manifold)
        const PolygonCollider trapezoid({
            Vector2(-0.5f, -0.5f),
            Vector2(0.5f, -0.5f),
            Vector2(1.0f, 0.5f),
            Vector2(-1.0f, 0.5f)
        });
        RigidBody trapBody(2.0f, Vector2(0.0f, 4.5f), trapezoid, 0.0f);
        // Compute lowest local Y vertex after centroid centering
        float maxLocalY = -10.0f;
        for (const Vector2& v : trapezoid.getVertices())
        {
            maxLocalY = std::max(maxLocalY, v.y);
        }

        PlaneCollider polyFloor(Vector2(0.0f, -1.0f), -(4.5f + maxLocalY - 0.05f));
        const ContactManifold polyPlaneManifold =
            CollisionDetector::getPlaneCollisionManifold(trapBody, polyFloor);
        assert(polyPlaneManifold.count == 2);
        assert(nearlyEqual(polyPlaneManifold.points[0].normal.y, -1.0f));
        assert(nearlyEqual(polyPlaneManifold.points[0].penetration, 0.05f));
        assert(nearlyEqual(polyPlaneManifold.points[1].penetration, 0.05f));

        // 2. Circle vs Polygon (vertex corner and flat edge)
        const PolygonCollider boxPoly({
            Vector2(-1.0f, -1.0f),
            Vector2(1.0f, -1.0f),
            Vector2(1.0f, 1.0f),
            Vector2(-1.0f, 1.0f)
        });
        RigidBody polySquare(1.0f, Vector2(0.0f, 0.0f), boxPoly, 0.0f);

        // Edge hit on top face (y = -1)
        RigidBody topBall(1.0f, Vector2(0.2f, -1.4f), 0.5f);
        CollisionInfo circlePolyEdge =
            CollisionDetector::getCollisionInfo(topBall, polySquare);
        assert(circlePolyEdge.isColliding);
        assert(nearlyEqual(circlePolyEdge.normal.x, 0.0f));
        assert(nearlyEqual(circlePolyEdge.normal.y, 1.0f));
        assert(nearlyEqual(circlePolyEdge.penetration, 0.1f));

        // Corner hit near (1, 1)
        const float invSqrt2 = 1.0f / std::sqrt(2.0f);
        RigidBody cornerBall(
            1.0f,
            Vector2(1.0f + 0.3f * invSqrt2, 1.0f + 0.3f * invSqrt2),
            0.5f
        );
        CollisionInfo circlePolyCorner =
            CollisionDetector::getCollisionInfo(cornerBall, polySquare);
        assert(circlePolyCorner.isColliding);
        assert(nearlyEqual(circlePolyCorner.normal.x, -invSqrt2));
        assert(nearlyEqual(circlePolyCorner.normal.y, -invSqrt2));
        assert(nearlyEqual(circlePolyCorner.penetration, 0.2f));

        // Symmetry check: Polygon as bodyA reverses normal
        CollisionInfo polyCircleCorner =
            CollisionDetector::getCollisionInfo(polySquare, cornerBall);
        assert(polyCircleCorner.isColliding);
        assert(nearlyEqual(polyCircleCorner.normal.x, invSqrt2));
        assert(nearlyEqual(polyCircleCorner.normal.y, invSqrt2));
        assert(nearlyEqual(polyCircleCorner.penetration, 0.2f));

        // 3. Polygon vs OBB SAT + 2-point clipping manifold
        RigidBody obbNeighbor(1.0f, Vector2(0.0f, 1.55f), OBBCollider(0.8f, 0.6f), 0.0f);
        const ContactManifold polyObbManifold =
            CollisionDetector::getCollisionManifold(polySquare, obbNeighbor);
        assert(polyObbManifold.count == 2);
        assert(nearlyEqual(polyObbManifold.points[0].normal.y, 1.0f));
        assert(nearlyEqual(polyObbManifold.points[0].penetration, 0.05f));

        // 4. Separated regular hexagons vs intersecting hexagons
        const PolygonCollider hex = PolygonCollider::makeRegular(6, 1.0f);
        RigidBody hexA(1.0f, Vector2(0.0f, 0.0f), hex, 0.0f);
        RigidBody hexB(1.0f, Vector2(2.1f, 0.0f), hex, 0.0f);
        assert(!CollisionDetector::getCollisionInfo(hexA, hexB).isColliding);

        RigidBody hexC(1.0f, Vector2(1.6f, 0.0f), hex, 0.0f);
        const CollisionInfo hexHit = CollisionDetector::getCollisionInfo(hexA, hexC);
        assert(hexHit.isColliding);
        assert(nearlyEqual(hexHit.normal.x, 1.0f));

        // 5. BroadPhase tight bounds for rotated polygon
        RigidBody rotDiamond(1.0f, Vector2(5.0f, 5.0f), boxPoly, 3.14159265f * 0.25f);
        const WorldAABB polyBounds = BroadPhase::computeBodyAABB(rotDiamond);
        assert(nearlyEqual(polyBounds.max.x - 5.0f, std::sqrt(2.0f)));
        assert(nearlyEqual(5.0f - polyBounds.min.y, std::sqrt(2.0f)));
    }

    // Test CapsuleCollider collisions: Plane (1-pt & 2-pt), Circle, Capsule-Capsule, Capsule-Box/Poly, BroadPhase
    {
        const float halfPi = 3.14159265f * 0.5f;
        const CapsuleCollider pill(0.4f, 0.8f);

        // 1. Horizontal capsule on floor -> 2-point plane manifold
        PlaneCollider capFloor(Vector2(0.0f, -1.0f), -6.0f);
        RigidBody flatCapsule(1.0f, Vector2(0.0f, 5.65f), pill, halfPi);
        const ContactManifold capPlaneManifold =
            CollisionDetector::getPlaneCollisionManifold(flatCapsule, capFloor);
        assert(capPlaneManifold.count == 2);
        assert(nearlyEqual(capPlaneManifold.points[0].normal.y, -1.0f));
        assert(nearlyEqual(capPlaneManifold.points[0].penetration, 0.05f));
        assert(nearlyEqual(capPlaneManifold.points[1].penetration, 0.05f));

        // Vertical capsule on floor -> 1-point endcap manifold
        RigidBody uprightCapsule(1.0f, Vector2(0.0f, 4.9f), pill, 0.0f);
        const ContactManifold uprightManifold =
            CollisionDetector::getPlaneCollisionManifold(uprightCapsule, capFloor);
        assert(uprightManifold.count == 1);
        assert(nearlyEqual(uprightManifold.points[0].penetration, 0.1f));

        // 2. Circle vs Capsule (barrel hit + symmetry flip)
        RigidBody centerCap(1.0f, Vector2(0.0f, 0.0f), pill, 0.0f);
        RigidBody sideBall(1.0f, Vector2(0.8f, 0.2f), 0.5f);
        const CollisionInfo circleCapHit =
            CollisionDetector::getCollisionInfo(sideBall, centerCap);
        assert(circleCapHit.isColliding);
        assert(nearlyEqual(circleCapHit.normal.x, -1.0f));
        assert(nearlyEqual(circleCapHit.normal.y, 0.0f));
        assert(nearlyEqual(circleCapHit.penetration, 0.1f));

        const CollisionInfo capCircleHit =
            CollisionDetector::getCollisionInfo(centerCap, sideBall);
        assert(capCircleHit.isColliding);
        assert(nearlyEqual(capCircleHit.normal.x, 1.0f));
        assert(nearlyEqual(capCircleHit.penetration, 0.1f));

        // 3. Capsule vs Capsule (crossing 1-pt & parallel stacked 2-pt)
        RigidBody crossCap(1.0f, Vector2(0.6f, 0.0f), pill, halfPi);
        // Closest point on centerCap (x=0, y in [-0.8, 0.8]) to crossCap (x in [-0.2, 1.4], y=0) is dist 0 -> wait: put crossCap at x=1.5 -> closest dist 1.5 - 0.8 = 0.7 -> pen 0.8 - 0.7 = 0.1
        RigidBody nearCrossCap(1.0f, Vector2(1.5f, 0.0f), pill, halfPi);
        const ContactManifold crossManifold =
            CollisionDetector::getCollisionManifold(centerCap, nearCrossCap);
        assert(crossManifold.count == 1);
        assert(nearlyEqual(crossManifold.points[0].normal.x, 1.0f));
        assert(nearlyEqual(crossManifold.points[0].penetration, 0.1f));

        RigidBody stackedBottom(1.0f, Vector2(0.0f, 0.0f), pill, halfPi);
        RigidBody stackedTop(1.0f, Vector2(0.0f, -0.7f), pill, halfPi);
        const ContactManifold stackedCapManifold =
            CollisionDetector::getCollisionManifold(stackedBottom, stackedTop);
        assert(stackedCapManifold.count == 2);
        assert(nearlyEqual(stackedCapManifold.points[0].normal.y, -1.0f));
        assert(nearlyEqual(stackedCapManifold.points[0].penetration, 0.1f));

        // 4. Capsule vs OBB/Polygon (flat horizontal capsule atop OBB -> 2-pt manifold)
        RigidBody baseBox(1.0f, Vector2(0.0f, 1.0f), OBBCollider(1.2f, 0.4f), 0.0f);
        RigidBody topCap(1.0f, Vector2(0.0f, 0.25f), pill, halfPi);
        // Box top at y = 0.6; capsule bottom at 0.25 + 0.4 = 0.65 -> pen = 0.05
        const ContactManifold capBoxManifold =
            CollisionDetector::getCollisionManifold(topCap, baseBox);
        assert(capBoxManifold.count == 2);
        assert(nearlyEqual(capBoxManifold.points[0].normal.y, 1.0f));
        assert(nearlyEqual(capBoxManifold.points[0].penetration, 0.05f));

        // 5. BroadPhase capsule bounds
        const WorldAABB capBounds = BroadPhase::computeBodyAABB(flatCapsule);
        assert(nearlyEqual(capBounds.max.x - capBounds.min.x, pill.getTotalLength()));
        assert(nearlyEqual(capBounds.max.y - capBounds.min.y, 2.0f * pill.getRadius()));
    }

    // Test isPointInsideBody across all collider types (Circle, AABB, OBB, Polygon, Capsule)
    {
        RigidBody circle(1.0f, Vector2(2.0f, 3.0f), 0.5f);
        assert(CollisionDetector::isPointInsideBody(circle, Vector2(2.3f, 3.2f)));
        assert(!CollisionDetector::isPointInsideBody(circle, Vector2(2.6f, 3.0f)));

        RigidBody aabb(1.0f, Vector2(0.0f, 0.0f), AABBCollider(1.0f, 0.5f));
        assert(CollisionDetector::isPointInsideBody(aabb, Vector2(-0.9f, 0.4f)));
        assert(!CollisionDetector::isPointInsideBody(aabb, Vector2(1.1f, 0.0f)));

        const float quarterPi = 3.14159265f * 0.25f;
        RigidBody obb(1.0f, Vector2(0.0f, 0.0f), OBBCollider(2.0f, 0.5f), quarterPi);
        const Vector2 diagPoint(1.2f * std::cos(quarterPi), 1.2f * std::sin(quarterPi));
        assert(CollisionDetector::isPointInsideBody(obb, diagPoint));
        assert(!CollisionDetector::isPointInsideBody(obb, Vector2(1.2f, -1.2f)));

        RigidBody hex(1.0f, Vector2(-3.0f, 1.0f), PolygonCollider::makeRegular(6, 1.0f), 0.2f);
        assert(CollisionDetector::isPointInsideBody(hex, Vector2(-2.6f, 1.3f)));
        assert(!CollisionDetector::isPointInsideBody(hex, Vector2(-1.8f, 1.0f)));

        RigidBody cap(1.0f, Vector2(4.0f, 0.0f), CapsuleCollider(0.4f, 1.0f), 0.0f);
        assert(CollisionDetector::isPointInsideBody(cap, Vector2(4.0f, 1.25f)));
        assert(!CollisionDetector::isPointInsideBody(cap, Vector2(4.45f, 0.0f)));
    }

    // Test geometric Feature IDs stay invariant when a 2-point manifold collapses to 1 point
    {
        RigidBody bottomBox(0.0f, Vector2(0.0f, 1.0f), OBBCollider(1.0f, 0.5f), 0.0f);
        RigidBody topBox(1.0f, Vector2(0.0f, 0.02f), OBBCollider(0.8f, 0.5f), 0.0f);

        const ContactManifold twoPt =
            CollisionDetector::getCollisionManifold(bottomBox, topBox);
        assert(twoPt.count == 2);
        assert(twoPt.points[0].featureId != 0U);
        assert(twoPt.points[1].featureId != 0U);
        assert(twoPt.points[0].featureId != twoPt.points[1].featureId);

        const std::uint32_t rightFeatureId =
            (twoPt.points[1].contactPoint.x > twoPt.points[0].contactPoint.x)
                ? twoPt.points[1].featureId
                : twoPt.points[0].featureId;

        // Tilt clockwise slightly (right side dips deeper, left side lifts off)
        topBox.setRotation(0.08f);
        const ContactManifold onePt =
            CollisionDetector::getCollisionManifold(bottomBox, topBox);
        assert(onePt.count == 1);
        assert(onePt.points[0].featureId == rightFeatureId);

        // Capsule-plane endpoint feature ID stability (endpoint 0 lifts, endpoint 1 stays)
        PlaneCollider floor(Vector2(0.0f, -1.0f), -5.0f);
        const float halfPi = 3.14159265f * 0.5f;
        RigidBody flatCap(1.0f, Vector2(0.0f, 4.72f), CapsuleCollider(0.3f, 0.6f), halfPi);
        const ContactManifold capTwo =
            CollisionDetector::getPlaneCollisionManifold(flatCap, floor);
        assert(capTwo.count == 2);
        assert(capTwo.points[0].featureId != capTwo.points[1].featureId);
        const std::uint32_t rightCapId =
            (capTwo.points[1].contactPoint.x > capTwo.points[0].contactPoint.x)
                ? capTwo.points[1].featureId
                : capTwo.points[0].featureId;

        flatCap.setRotation(halfPi + 0.15f);
        const ContactManifold capOne =
            CollisionDetector::getPlaneCollisionManifold(flatCap, floor);
        assert(capOne.count == 1);
        assert(capOne.points[0].contactPoint.x > 0.0f);
        assert(capOne.points[0].featureId == rightCapId);
    }

    // Test exact closest distances and swept Conservative-Advancement Time-of-Impact
    {
        RigidBody bullet(1.0f, Vector2(-2.0f, 0.0f), 0.2f);
        RigidBody thinWall(0.0f, Vector2(1.0f, 0.0f), AABBCollider(0.05f, 2.0f));

        const DistanceResult dist =
            CollisionDetector::computeDistance(bullet, thinWall);
        assert(!dist.isOverlapping);
        // Right edge of circle = -1.8, left face of wall = 0.95 -> distance = 2.75
        assert(std::fabs(dist.distance - 2.75f) < 1e-3f);
        assert(nearlyEqual(dist.normal.x, 1.0f));

        const TimeOfImpactResult toi = CollisionDetector::computeTimeOfImpact(
            bullet,
            Vector2(10.0f, 0.0f),
            0.0f,
            thinWall,
            Vector2(0.0f, 0.0f),
            0.0f
        );
        assert(toi.state == TimeOfImpactResult::State::Touching);
        assert(std::fabs(toi.t - 0.275f) < 0.01f);

        RigidBody probe = bullet;
        probe.setPosition(bullet.getPosition() + Vector2(10.0f, 0.0f) * toi.t);
        const ContactManifold impact =
            CollisionDetector::getCollisionManifold(probe, thinWall);
        assert(impact.count >= 1);

        // Rotating OBB vs polygon TOI check
        RigidBody spinBox(1.0f, Vector2(-2.0f, 0.0f), OBBCollider(0.4f, 0.2f), 0.2f);
        RigidBody targetPoly(
            0.0f,
            Vector2(1.5f, 0.0f),
            PolygonCollider::makeRegular(5, 0.6f),
            0.0f
        );
        const TimeOfImpactResult polyToi = CollisionDetector::computeTimeOfImpact(
            spinBox,
            Vector2(8.0f, 0.0f),
            0.4f,
            targetPoly,
            Vector2(0.0f, 0.0f),
            0.0f
        );
        assert(polyToi.state == TimeOfImpactResult::State::Touching);
        assert(polyToi.t > 0.1f && polyToi.t < 0.9f);

        // Swept Plane TOI
        PlaneCollider rightWall(Vector2(-1.0f, 0.0f), -5.0f);
        RigidBody fastBall(1.0f, Vector2(0.0f, 0.0f), 0.5f);
        const DistanceResult planeDist =
            CollisionDetector::computePlaneDistance(fastBall, rightWall);
        assert(!planeDist.isOverlapping);
        assert(std::fabs(planeDist.distance - 4.5f) < 1e-3f);

        const TimeOfImpactResult planeToi =
            CollisionDetector::computePlaneTimeOfImpact(
                fastBall,
                Vector2(9.0f, 0.0f),
                0.0f,
                rightWall
            );
        assert(planeToi.state == TimeOfImpactResult::State::Touching);
        assert(std::fabs(planeToi.t - 0.5f) < 0.01f);
    }

    // Test raycasting (Circle, AABB, OBB, Polygon, Capsule, Plane) & exact AABB/Shape overlap
    {
        // 1. Circle raycast: outside hit, miss, and start-inside exclusion
        RigidBody circle(1.0f, Vector2(0.0f, 0.0f), 1.0f);
        const RaycastHit cHit = CollisionDetector::raycastBody(
            circle,
            Vector2(-4.0f, 0.0f),
            Vector2(4.0f, 0.0f)
        );
        assert(cHit.hit);
        assert(cHit.body == &circle);
        assert(std::fabs(cHit.fraction - 0.375f) < 1e-4f);
        assert(nearlyEqual(cHit.point.x, -1.0f) && nearlyEqual(cHit.point.y, 0.0f));
        assert(nearlyEqual(cHit.normal.x, -1.0f) && nearlyEqual(cHit.normal.y, 0.0f));

        assert(!CollisionDetector::raycastBody(circle, Vector2(-4.0f, 2.0f), Vector2(4.0f, 2.0f)).hit);
        assert(!CollisionDetector::raycastBody(circle, Vector2(0.2f, 0.0f), Vector2(4.0f, 0.0f)).hit);

        // 2. Rotated OBB raycast
        const float quarterPi = 3.14159265f * 0.25f;
        RigidBody rotObb(1.0f, Vector2(0.0f, 0.0f), OBBCollider(1.0f, 0.5f), quarterPi);
        const RaycastHit obbHit = CollisionDetector::raycastBody(
            rotObb,
            Vector2(-4.0f, 0.0f),
            Vector2(4.0f, 0.0f)
        );
        assert(obbHit.hit);
        assert(obbHit.point.x < 0.0f);
        assert(obbHit.normal.x < 0.0f);
        assert(nearlyEqual(obbHit.normal.magnitude(), 1.0f));

        // 3. Polygon raycast
        RigidBody pentagon(1.0f, Vector2(5.0f, 0.0f), PolygonCollider::makeRegular(5, 1.0f), 0.0f);
        const RaycastHit polyHit = CollisionDetector::raycastBody(
            pentagon,
            Vector2(0.0f, 0.0f),
            Vector2(10.0f, 0.0f)
        );
        assert(polyHit.hit);
        assert(polyHit.point.x > 3.9f && polyHit.point.x < 5.0f);
        assert(polyHit.normal.x < 0.0f);

        // 4. Capsule raycast: barrel side hit + endcap hit
        const float halfPi = 3.14159265f * 0.5f;
        RigidBody horizCap(1.0f, Vector2(0.0f, 0.0f), CapsuleCollider(0.4f, 1.0f), halfPi);
        const RaycastHit barrelHit = CollisionDetector::raycastBody(
            horizCap,
            Vector2(0.0f, -3.0f),
            Vector2(0.0f, 3.0f)
        );
        assert(barrelHit.hit);
        assert(nearlyEqual(barrelHit.point.x, 0.0f));
        assert(nearlyEqual(barrelHit.point.y, -0.4f));
        assert(nearlyEqual(barrelHit.normal.y, -1.0f));

        const RaycastHit capEndHit = CollisionDetector::raycastBody(
            horizCap,
            Vector2(-4.0f, 0.0f),
            Vector2(4.0f, 0.0f)
        );
        assert(capEndHit.hit);
        assert(nearlyEqual(capEndHit.point.x, -1.4f));
        assert(nearlyEqual(capEndHit.normal.x, -1.0f));

        // 5. Plane raycast
        PlaneCollider floor(Vector2(0.0f, -1.0f), -6.0f);
        const RaycastHit pHit = CollisionDetector::raycastPlane(
            floor,
            Vector2(2.0f, 2.0f),
            Vector2(6.0f, 10.0f)
        );
        assert(pHit.hit);
        assert(pHit.plane == &floor);
        assert(std::fabs(pHit.fraction - 0.5f) < 1e-4f);
        assert(nearlyEqual(pHit.point.x, 4.0f) && nearlyEqual(pHit.point.y, 6.0f));
        assert(nearlyEqual(pHit.normal.y, -1.0f));

        // 6. Exact AABB overlap distinguishes tight WorldAABB corners on diagonal OBB
        RigidBody thinDiag(1.0f, Vector2(0.0f, 0.0f), OBBCollider(2.0f, 0.1f), quarterPi);
        const WorldAABB cornerBox{ Vector2(-1.45f, 0.9f), Vector2(-0.9f, 1.45f) };
        assert(BroadPhase::computeBodyAABB(thinDiag).overlaps(cornerBox));
        assert(!CollisionDetector::checkAABBOverlap(thinDiag, cornerBox));
    }

    // Test CollisionFilter bitmask and groupIndex rules
    {
        CollisionFilter a;
        CollisionFilter b;
        assert(shouldFiltersCollide(a, b));

        a.categoryBits = 0x0002U;
        a.maskBits = 0x0001U;
        b.categoryBits = 0x0001U;
        b.maskBits = 0x0004U;
        assert(!shouldFiltersCollide(a, b)); // B rejects A

        b.maskBits = 0x0002U;
        assert(shouldFiltersCollide(a, b)); // Mutual match

        // Negative group index disables collision even when bitmasks match
        a.groupIndex = -3;
        b.groupIndex = -3;
        assert(!shouldFiltersCollide(a, b));

        // Positive group index forces collision even when bitmasks disagree
        a.maskBits = 0x0000U;
        b.maskBits = 0x0000U;
        a.groupIndex = 2;
        b.groupIndex = 2;
        assert(shouldFiltersCollide(a, b));
    }

    // Test CompoundCollider BroadPhase, Point-in-Shape, Raycast, Multi-Child Manifold & TOI
    {
        // Concave U-like 2-foot compound table: two circles at (-2, 0) & (+2, 0), radius 0.5
        const CompoundCollider twoFeet({
            CompoundCollider::makeCircle(0.5f, Vector2(-2.0f, 0.0f)),
            CompoundCollider::makeCircle(0.5f, Vector2(2.0f, 0.0f))
        });
        RigidBody table(2.0f, Vector2(0.0f, 4.6f), twoFeet, 0.0f);

        // BroadPhase spans [-2.5, +2.5] x [4.1, 5.1]
        const WorldAABB bounds = BroadPhase::computeBodyAABB(table);
        assert(nearlyEqual(bounds.min.x, -2.5f) && nearlyEqual(bounds.max.x, 2.5f));

        // Center (0, 4.6) is empty gap between feet; (-2, 4.6) and (+2, 4.6) are inside!
        assert(!CollisionDetector::isPointInsideBody(table, Vector2(0.0f, 4.6f)));
        assert(CollisionDetector::isPointInsideBody(table, Vector2(-2.1f, 4.6f)));
        assert(CollisionDetector::isPointInsideBody(table, Vector2(2.2f, 4.6f)));

        // Vertical ray down the middle gap (x = 0) misses; ray at x = 2 hits right foot
        assert(!CollisionDetector::raycastBody(table, Vector2(0.0f, 0.0f), Vector2(0.0f, 8.0f)).hit);
        const RaycastHit footHit =
            CollisionDetector::raycastBody(table, Vector2(2.0f, 0.0f), Vector2(2.0f, 8.0f));
        assert(footHit.hit && footHit.body == &table);
        assert(nearlyEqual(footHit.point.y, 4.1f));

        // Both feet touching floor y = 5.0 produce 2 distinct contacts with distinct featureIds
        PlaneCollider floor(Vector2(0.0f, -1.0f), -5.0f);
        const ContactManifold footManifold =
            CollisionDetector::getPlaneCollisionManifold(table, floor);
        assert(footManifold.count == 2);
        assert(footManifold.points[0].featureId != footManifold.points[1].featureId);

        // Swept TOI against floor works cleanly for Compound shapes
        RigidBody highCompound(2.0f, Vector2(0.0f, 0.0f), twoFeet, 0.0f);
        const TimeOfImpactResult compToi = CollisionDetector::computePlaneTimeOfImpact(
            highCompound,
            Vector2(0.0f, 8.0f),
            0.0f,
            floor
        );
        assert(compToi.state == TimeOfImpactResult::State::Touching);
        assert(std::fabs(compToi.t - (4.5f / 8.0f)) < 0.02f);
    }

    // Test ChainCollider Ghost-Vertex smoothing, Box 2-point seam manifold, raycast & TOI
    {
        const ChainCollider flatTrack({
            Vector2(-4.0f, 0.0f),
            Vector2(0.0f, 0.0f),
            Vector2(4.0f, 0.0f)
        });
        const RigidBody trackBody(0.0f, Vector2(0.0f, 0.0f), flatTrack);

        // Circle off-center across the internal vertex (0,0) must receive pure (0,-1) normal
        // with zero horizontal ghost impulse thanks to ghost-vertex clamping!
        RigidBody wheel(1.0f, Vector2(0.04f, -0.95f), 1.0f);
        const CollisionInfo seamHit =
            CollisionDetector::getCollisionInfo(trackBody, wheel);
        assert(seamHit.isColliding);
        assert(std::fabs(seamHit.normal.x) < 1e-4f);
        assert(nearlyEqual(seamHit.normal.y, -1.0f));

        // OBB spanning across the seam (0,0) gets cleanly reduced 2-point endpoints
        RigidBody box(1.0f, Vector2(0.0f, -0.45f), OBBCollider(1.2f, 0.5f), 0.0f);
        const ContactManifold boxManifold =
            CollisionDetector::getCollisionManifold(trackBody, box);
        assert(boxManifold.count == 2);
        assert(std::fabs(boxManifold.points[0].normal.x) < 1e-4f);
        assert(std::fabs(boxManifold.points[1].normal.x) < 1e-4f);

        // Raycast hits chain front face cleanly
        const RaycastHit chainRay = CollisionDetector::raycastBody(
            trackBody,
            Vector2(1.5f, -3.0f),
            Vector2(1.5f, 3.0f)
        );
        assert(chainRay.hit && chainRay.body == &trackBody);
        assert(nearlyEqual(chainRay.point.x, 1.5f));
        assert(nearlyEqual(chainRay.point.y, 0.0f));
        assert(nearlyEqual(chainRay.normal.y, -1.0f));
    }

    // Test DynamicAABBTree BVH: AVL balance, fat AABB hysteresis, AABB queries, raycast & removal
    {
        DynamicAABBTree tree;
        std::vector<WorldAABB> boxes;
        std::vector<int> proxies;
        boxes.reserve(500);
        proxies.reserve(500);

        for (int i = 0; i < 500; ++i)
        {
            const float x = static_cast<float>((i % 25) * 4);
            const float y = static_cast<float>((i / 25) * 4);
            const WorldAABB box{ Vector2(x, y), Vector2(x + 1.0f, y + 1.0f) };
            boxes.push_back(box);
            proxies.push_back(tree.createProxy(box, &boxes[static_cast<std::size_t>(i)]));
        }

        assert(tree.getProxyCount() == 500);
        assert(tree.getMaxBalance() <= 1);
        assert(tree.getHeight() <= 12);

        // Micro motion well within fat margin (0.1m) must not trigger tree reinsertion.
        const WorldAABB nudged{
            Vector2(boxes[0].min.x + 0.02f, boxes[0].min.y + 0.02f),
            Vector2(boxes[0].max.x + 0.02f, boxes[0].max.y + 0.02f)
        };
        assert(!tree.moveProxy(proxies[0], nudged, Vector2(0.02f, 0.02f)));

        // Large displacement leaves fat AABB, triggers reinsertion & velocity lead expansion.
        const WorldAABB jumped{ Vector2(5.0f, 5.0f), Vector2(6.0f, 6.0f) };
        assert(tree.moveProxy(proxies[0], jumped, Vector2(2.0f, 0.0f)));
        assert(tree.getFatAABB(proxies[0]).max.x > jumped.max.x + 4.0f);
        assert(tree.getMaxBalance() <= 1);

        // Move proxy 0 back cleanly so grid coordinates match boxes[] for brute-force parity.
        assert(tree.moveProxy(proxies[0], boxes[0], Vector2(-5.0f, -5.0f)));

        // Verify exact AABB query parity vs brute force
        const WorldAABB queryWindow{ Vector2(15.0f, 11.0f), Vector2(33.0f, 29.0f) };
        std::size_t expectedHits = 0;
        for (const WorldAABB& box : boxes)
        {
            if (box.overlaps(queryWindow))
            {
                ++expectedHits;
            }
        }
        std::size_t treeHits = 0;
        tree.query(
            queryWindow,
            [&](int proxyId)
            {
                const auto* box =
                    static_cast<const WorldAABB*>(tree.getUserData(proxyId));
                if (box->overlaps(queryWindow))
                {
                    ++treeHits;
                }
                return true;
            }
        );
        assert(treeHits == expectedHits && expectedHits > 10);

        // Raycast along row y = 8.5 hits the 25 boxes in row 2 (y in [8, 9])
        std::size_t rayLeaves = 0;
        tree.raycast(
            Vector2(-2.0f, 8.5f),
            Vector2(102.0f, 8.5f),
            [&](int /*proxyId*/, float currentMaxFraction)
            {
                ++rayLeaves;
                return currentMaxFraction;
            }
        );
        assert(rayLeaves == 25);

        // Destroy half the leaves and confirm AVL balance holds
        for (int i = 0; i < 250; ++i)
        {
            tree.destroyProxy(proxies[static_cast<std::size_t>(i * 2)]);
        }
        assert(tree.getProxyCount() == 250);
        assert(tree.getMaxBalance() <= 1);
    }

    // Test two-sided ChainCollider outside collisions & one-sided back-side vertex culling
    {
        // Two-sided bowl arc: outside hits at vertices and segments must push outward
        const ChainCollider twoSidedBowl = ChainCollider::makeArc(
            Vector2(0.0f, 0.0f),
            4.0f,
            3.14159265f,
            0.0f,
            18,
            false,
            0.03f
        );
        const RigidBody bowlBody(0.0f, Vector2(10.0f, 5.0f), twoSidedBowl);

        // Circle touching outside bottom-left vertex (angle ~ 3*pi/4 -> (-2.828, +2.828) local)
        const Vector2 localOuterPt = Vector2(std::cos(2.35619449f), std::sin(2.35619449f)) * 4.40f;
        const RigidBody outerBall(1.0f, bowlBody.getPosition() + localOuterPt, 0.45f);
        const CollisionInfo outerHit = CollisionDetector::getCollisionInfo(bowlBody, outerBall);
        assert(outerHit.isColliding);
        assert(outerHit.normal.x < -0.5f && outerHit.normal.y > 0.5f);

        // Two-sided flat track hit from below across seam (0,0) pushes strictly downward (0, +1)
        const ChainCollider twoSidedFlat(
            { Vector2(-4.0f, 0.0f), Vector2(0.0f, 0.0f), Vector2(4.0f, 0.0f) },
            false,
            false,
            0.02f
        );
        const RigidBody flatBody(0.0f, Vector2(0.0f, 0.0f), twoSidedFlat);
        const RigidBody underBall(1.0f, Vector2(0.03f, 0.45f), 0.5f);
        const CollisionInfo underBallHit = CollisionDetector::getCollisionInfo(flatBody, underBall);
        assert(underBallHit.isColliding);
        assert(std::fabs(underBallHit.normal.x) < 1e-4f && underBallHit.normal.y > 0.99f);

        const RigidBody underBox(1.0f, Vector2(0.0f, 0.45f), OBBCollider(1.2f, 0.5f), 0.0f);
        const ContactManifold underBoxManifold =
            CollisionDetector::getCollisionManifold(flatBody, underBox);
        assert(underBoxManifold.count >= 1);
        for (int i = 0; i < underBoxManifold.count; ++i)
        {
            assert(underBoxManifold.points[i].normal.y > 0.99f);
        }

        // One-sided chain approached from behind near vertex joint must NOT clamp forward
        const ChainCollider oneSidedFlat(
            { Vector2(-4.0f, 0.0f), Vector2(0.0f, 0.0f), Vector2(4.0f, 0.0f) },
            false,
            true,
            0.02f
        );
        const RigidBody oneSidedBody(0.0f, Vector2(0.0f, 0.0f), oneSidedFlat);
        const RigidBody behindVertexBall(1.0f, Vector2(0.0f, 0.25f), 0.45f);
        assert(!CollisionDetector::getCollisionInfo(oneSidedBody, behindVertexBall).isColliding);
    }

    return 0;
}
