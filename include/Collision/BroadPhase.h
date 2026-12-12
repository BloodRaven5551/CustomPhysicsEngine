#pragma once

#include <vector>

#include "Math/Vector2.h"
#include "Physics/RigidBody.h"

struct WorldAABB
{
    Vector2 min;
    Vector2 max;

    bool overlaps(const WorldAABB& other) const
    {
        return min.x <= other.max.x &&
               max.x >= other.min.x &&
               min.y <= other.max.y &&
               max.y >= other.min.y;
    }
};

struct BroadPhasePair
{
    RigidBody* bodyA = nullptr;
    RigidBody* bodyB = nullptr;
};

class BroadPhase
{
public:
    static WorldAABB computeBodyAABB(const RigidBody& body);

    static std::vector<BroadPhasePair> findCandidatePairs(
        const std::vector<RigidBody*>& bodies
    );
};
