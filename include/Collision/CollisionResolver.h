#pragma once

#include "Collision/CollisionDetector.h"

class CollisionResolver
{
public:
    static void resolveCollision(
        RigidBody& bodyA,
        RigidBody& bodyB,
        const CollisionInfo& collision
    );
};