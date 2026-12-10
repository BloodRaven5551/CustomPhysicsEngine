
#include "Collision/CollisionDetector.h"

CollisionInfo CollisionDetector::getCircleCollisionInfo(
    const RigidBody& bodyA,
    const RigidBody& bodyB
)
{
    Vector2 positionA = bodyA.getPosition();
    Vector2 positionB = bodyB.getPosition();

    float radiusA = bodyA.getCollider().getRadius();
    float radiusB = bodyB.getCollider().getRadius();

    Vector2 difference = positionB - positionA;

    float distanceSquared = difference.squaredMagnitude();

    float combinedRadius = radiusA + radiusB;

    if (distanceSquared > combinedRadius * combinedRadius)
    {
        return {
            false,
            Vector2(0.0f, 0.0f),
            0.0f,
            Vector2(0.0f, 0.0f)
        };
    }

    float distance = difference.magnitude();

    Vector2 normal;

    if (distance > 0.0001f)
    {
        normal = difference / distance;
    }
    else
    {
        normal = Vector2(1.0f, 0.0f);
    }

    float penetration = combinedRadius - distance;

    Vector2 contactPointA =
        positionA + normal * radiusA;

    Vector2 contactPointB =
        positionB - normal * radiusB;

    Vector2 contactPoint =
        (contactPointA + contactPointB) * 0.5f;

    return {
        true,
        normal,
        penetration,
        contactPoint
    };
}

bool CollisionDetector::checkCircleCollision(
    const RigidBody& bodyA,
    const RigidBody& bodyB
)
{
    return getCircleCollisionInfo(bodyA, bodyB).isColliding;
}

CollisionInfo CollisionDetector::getCirclePlaneCollisionInfo(
    const RigidBody& body,
    const PlaneCollider& plane
)
{
    Vector2 position = body.getPosition();

    float radius = body.getCollider().getRadius();

    Vector2 normal = plane.getNormal();

    float signedDistance =
        position.dot(normal) - plane.getDistance();

    if (signedDistance > radius)
    {
        return {
            false,
            Vector2(0.0f, 0.0f),
            0.0f,
            Vector2(0.0f, 0.0f)
        };
    }

    float penetration = radius - signedDistance;

    // Project the body centre onto the plane.
    Vector2 contactPoint =
        position - normal * signedDistance;

    return {
        true,
        normal,
        penetration,
        contactPoint
    };
}
