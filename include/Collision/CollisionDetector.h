
#pragma once

#include "Physics/RigidBody.h"
#include "Collision/PlaneCollider.h"

struct CollisionInfo
{
    bool isColliding;
    Vector2 normal;
    float penetration;
    Vector2 contactPoint;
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

    static CollisionInfo getCirclePlaneCollisionInfo(
        const RigidBody& body,
        const PlaneCollider& plane
    );
};
