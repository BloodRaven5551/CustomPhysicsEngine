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

    static void resolveCirclePlaneCollision(
        RigidBody& body,
        const CollisionInfo& collision
    );
};