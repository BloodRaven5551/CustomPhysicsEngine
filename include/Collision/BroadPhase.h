#pragma once

#include <algorithm>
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

    bool contains(const WorldAABB& inner) const
    {
        return min.x <= inner.min.x &&
               min.y <= inner.min.y &&
               max.x >= inner.max.x &&
               max.y >= inner.max.y;
    }

    float getPerimeter() const
    {
        const float wx = max.x - min.x;
        const float wy = max.y - min.y;
        return 2.0f * (wx + wy);
    }

    static WorldAABB combine(const WorldAABB& a, const WorldAABB& b)
    {
        return WorldAABB{
            Vector2(std::min(a.min.x, b.min.x), std::min(a.min.y, b.min.y)),
            Vector2(std::max(a.max.x, b.max.x), std::max(a.max.y, b.max.y))
        };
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
