
#pragma once

#include "Physics/RigidBody.h"

struct CollisionInfo
{
    bool isColliding;
    Vector2 normal;
    float penetration;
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
};
