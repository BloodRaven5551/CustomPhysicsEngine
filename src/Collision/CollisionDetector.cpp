
#include "Collision/CollisionDetector.h"

#include <algorithm>
#include <cmath>

namespace
{
    CollisionInfo noCollision()
    {
        return {
            false,
            Vector2(0.0f, 0.0f),
            0.0f,
            Vector2(0.0f, 0.0f)
        };
    }
}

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

CollisionInfo CollisionDetector::getAABBCollisionInfo(
    const RigidBody& bodyA,
    const RigidBody& bodyB
)
{
    const Vector2 posA = bodyA.getPosition();
    const Vector2 posB = bodyB.getPosition();

    const AABBCollider& boxA = bodyA.getAABBCollider();
    const AABBCollider& boxB = bodyB.getAABBCollider();

    const Vector2 difference = posB - posA;

    const float overlapX =
        boxA.getHalfWidth() + boxB.getHalfWidth() - std::fabs(difference.x);
    if (overlapX < 0.0f)
    {
        return noCollision();
    }

    const float overlapY =
        boxA.getHalfHeight() + boxB.getHalfHeight() - std::fabs(difference.y);
    if (overlapY < 0.0f)
    {
        return noCollision();
    }

    const Vector2 minA = boxA.getMin(posA);
    const Vector2 maxA = boxA.getMax(posA);
    const Vector2 minB = boxB.getMin(posB);
    const Vector2 maxB = boxB.getMax(posB);

    const Vector2 overlapMin(
        std::max(minA.x, minB.x),
        std::max(minA.y, minB.y)
    );
    const Vector2 overlapMax(
        std::min(maxA.x, maxB.x),
        std::min(maxA.y, maxB.y)
    );
    const Vector2 contactPoint = (overlapMin + overlapMax) * 0.5f;

    Vector2 normal;
    float penetration = 0.0f;

    if (overlapX < overlapY)
    {
        penetration = overlapX;
        normal = difference.x >= 0.0f
            ? Vector2(1.0f, 0.0f)
            : Vector2(-1.0f, 0.0f);
    }
    else
    {
        penetration = overlapY;
        normal = difference.y >= 0.0f
            ? Vector2(0.0f, 1.0f)
            : Vector2(0.0f, -1.0f);
    }

    return {
        true,
        normal,
        penetration,
        contactPoint
    };
}

CollisionInfo CollisionDetector::getCircleAABBCollisionInfo(
    const RigidBody& circleBody,
    const RigidBody& aabbBody
)
{
    const Vector2 circlePos = circleBody.getPosition();
    const Vector2 boxPos = aabbBody.getPosition();

    const float radius = circleBody.getCollider().getRadius();
    const Vector2 halfExtents = aabbBody.getAABBCollider().getHalfExtents();

    const Vector2 difference = circlePos - boxPos;

    const Vector2 clamped(
        std::clamp(difference.x, -halfExtents.x, halfExtents.x),
        std::clamp(difference.y, -halfExtents.y, halfExtents.y)
    );

    const Vector2 closestPoint = boxPos + clamped;
    const Vector2 delta = circlePos - closestPoint;
    const float distanceSquared = delta.squaredMagnitude();

    if (distanceSquared > radius * radius)
    {
        return noCollision();
    }

    if (distanceSquared > 1e-8f)
    {
        const float distance = std::sqrt(distanceSquared);
        const Vector2 normal = (closestPoint - circlePos) / distance;
        const float penetration = radius - distance;

        return {
            true,
            normal,
            penetration,
            closestPoint
        };
    }

    // Circle center lies inside (or on the boundary of) the AABB.
    const float penX = halfExtents.x - std::fabs(difference.x);
    const float penY = halfExtents.y - std::fabs(difference.y);

    Vector2 normal;
    float penetration = 0.0f;
    Vector2 contactPoint = boxPos;

    if (penX < penY)
    {
        penetration = radius + penX;
        const float signX = difference.x >= 0.0f ? 1.0f : -1.0f;
        normal = Vector2(-signX, 0.0f);
        contactPoint = boxPos + Vector2(signX * halfExtents.x, difference.y);
    }
    else
    {
        penetration = radius + penY;
        const float signY = difference.y >= 0.0f ? 1.0f : -1.0f;
        normal = Vector2(0.0f, -signY);
        contactPoint = boxPos + Vector2(difference.x, signY * halfExtents.y);
    }

    return {
        true,
        normal,
        penetration,
        contactPoint
    };
}

CollisionInfo CollisionDetector::getCollisionInfo(
    const RigidBody& bodyA,
    const RigidBody& bodyB
)
{
    const ColliderType typeA = bodyA.getColliderType();
    const ColliderType typeB = bodyB.getColliderType();

    if (typeA == ColliderType::Circle && typeB == ColliderType::Circle)
    {
        return getCircleCollisionInfo(bodyA, bodyB);
    }

    if (typeA == ColliderType::AABB && typeB == ColliderType::AABB)
    {
        return getAABBCollisionInfo(bodyA, bodyB);
    }

    if (typeA == ColliderType::Circle && typeB == ColliderType::AABB)
    {
        return getCircleAABBCollisionInfo(bodyA, bodyB);
    }

    CollisionInfo info = getCircleAABBCollisionInfo(bodyB, bodyA);
    if (info.isColliding)
    {
        info.normal = info.normal * -1.0f;
    }
    return info;
}

CollisionInfo CollisionDetector::getAABBPlaneCollisionInfo(
    const RigidBody& body,
    const PlaneCollider& plane
)
{
    const Vector2 pos = body.getPosition();
    const Vector2 halfExtents = body.getAABBCollider().getHalfExtents();
    const Vector2 normal = plane.getNormal();

    const float effectiveRadius =
        halfExtents.x * std::fabs(normal.x) +
        halfExtents.y * std::fabs(normal.y);

    const float signedDistance =
        pos.dot(normal) - plane.getDistance();

    if (signedDistance > effectiveRadius)
    {
        return noCollision();
    }

    const float penetration = effectiveRadius - signedDistance;

    float offsetX = 0.0f;
    if (normal.x > 1e-5f)
    {
        offsetX = -halfExtents.x;
    }
    else if (normal.x < -1e-5f)
    {
        offsetX = halfExtents.x;
    }

    float offsetY = 0.0f;
    if (normal.y > 1e-5f)
    {
        offsetY = -halfExtents.y;
    }
    else if (normal.y < -1e-5f)
    {
        offsetY = halfExtents.y;
    }

    const Vector2 deepestPoint = pos + Vector2(offsetX, offsetY);
    const float deepestSignedDistance =
        deepestPoint.dot(normal) - plane.getDistance();
    const Vector2 contactPoint =
        deepestPoint - normal * deepestSignedDistance;

    return {
        true,
        normal,
        penetration,
        contactPoint
    };
}

CollisionInfo CollisionDetector::getPlaneCollisionInfo(
    const RigidBody& body,
    const PlaneCollider& plane
)
{
    if (body.getColliderType() == ColliderType::AABB)
    {
        return getAABBPlaneCollisionInfo(body, plane);
    }

    return getCirclePlaneCollisionInfo(body, plane);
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
