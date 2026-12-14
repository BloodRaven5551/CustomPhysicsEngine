
#pragma once

#include <array>

#include "Physics/RigidBody.h"
#include "Collision/PlaneCollider.h"

struct CollisionInfo
{
    bool isColliding;
    Vector2 normal;
    float penetration;
    Vector2 contactPoint;
};

struct ContactManifold
{
    std::array<CollisionInfo, 2> points{};
    int count = 0;
};

class CollisionDetector
{
public:
    static bool checkCircleCollision(
        const RigidBody& bodyA,
        const RigidBody& bodyB
    );

    static CollisionInfo getCircleCollisionInfo(
        const RigidBody& bodyA,
        const RigidBody& bodyB
    );

    static CollisionInfo getAABBCollisionInfo(
        const RigidBody& bodyA,
        const RigidBody& bodyB
    );

    static CollisionInfo getOBBCollisionInfo(
        const RigidBody& bodyA,
        const RigidBody& bodyB
    );

    static CollisionInfo getPolygonCollisionInfo(
        const RigidBody& bodyA,
        const RigidBody& bodyB
    );

    static CollisionInfo getCapsuleCollisionInfo(
        const RigidBody& bodyA,
        const RigidBody& bodyB
    );

    static CollisionInfo getCircleAABBCollisionInfo(
        const RigidBody& circleBody,
        const RigidBody& aabbBody
    );

    static CollisionInfo getCircleOBBCollisionInfo(
        const RigidBody& circleBody,
        const RigidBody& obbBody
    );

    static CollisionInfo getCirclePolygonCollisionInfo(
        const RigidBody& circleBody,
        const RigidBody& polygonBody
    );

    static CollisionInfo getCircleCapsuleCollisionInfo(
        const RigidBody& circleBody,
        const RigidBody& capsuleBody
    );

    static CollisionInfo getCollisionInfo(
        const RigidBody& bodyA,
        const RigidBody& bodyB
    );

    static ContactManifold getCollisionManifold(
        const RigidBody& bodyA,
        const RigidBody& bodyB
    );

    static CollisionInfo getCirclePlaneCollisionInfo(
        const RigidBody& body,
        const PlaneCollider& plane
    );

    static CollisionInfo getAABBPlaneCollisionInfo(
        const RigidBody& body,
        const PlaneCollider& plane
    );

    static CollisionInfo getOBBPlaneCollisionInfo(
        const RigidBody& body,
        const PlaneCollider& plane
    );

    static CollisionInfo getPolygonPlaneCollisionInfo(
        const RigidBody& body,
        const PlaneCollider& plane
    );

    static CollisionInfo getCapsulePlaneCollisionInfo(
        const RigidBody& body,
        const PlaneCollider& plane
    );

    static CollisionInfo getPlaneCollisionInfo(
        const RigidBody& body,
        const PlaneCollider& plane
    );

    static ContactManifold getPlaneCollisionManifold(
        const RigidBody& body,
        const PlaneCollider& plane
    );

    static bool isPointInsideBody(
        const RigidBody& body,
        const Vector2& worldPoint
    );
};
