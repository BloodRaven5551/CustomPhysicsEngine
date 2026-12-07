
#include <cassert>
#include <cmath>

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

    return 0;
}
