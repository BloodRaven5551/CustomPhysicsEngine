#pragma once

#include <stdexcept>

#include "Math/Vector2.h"

class AABBCollider
{
private:
    Vector2 halfExtents;

public:
    AABBCollider(float halfWidth, float halfHeight)
        : halfExtents(halfWidth, halfHeight)
    {
        if (halfWidth <= 0.0f || halfHeight <= 0.0f)
        {
            throw std::invalid_argument(
                "AABB half-extents must be positive"
            );
        }
    }

    explicit AABBCollider(const Vector2& halfExtents)
        : AABBCollider(halfExtents.x, halfExtents.y)
    {
    }

    float getHalfWidth() const
    {
        return halfExtents.x;
    }

    float getHalfHeight() const
    {
        return halfExtents.y;
    }

    Vector2 getHalfExtents() const
    {
        return halfExtents;
    }

    float getWidth() const
    {
        return 2.0f * halfExtents.x;
    }

    float getHeight() const
    {
        return 2.0f * halfExtents.y;
    }

    Vector2 getMin(const Vector2& center) const
    {
        return center - halfExtents;
    }

    Vector2 getMax(const Vector2& center) const
    {
        return center + halfExtents;
    }
};
