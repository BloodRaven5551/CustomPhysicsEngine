#pragma once

#include <array>
#include <cmath>
#include <stdexcept>

#include "Math/Vector2.h"

class OBBCollider
{
private:
    Vector2 halfExtents;

public:
    OBBCollider(float halfWidth, float halfHeight)
        : halfExtents(halfWidth, halfHeight)
    {
        if (halfWidth <= 0.0f || halfHeight <= 0.0f)
        {
            throw std::invalid_argument(
                "OBB half-extents must be positive"
            );
        }
    }

    explicit OBBCollider(const Vector2& halfExtents)
        : OBBCollider(halfExtents.x, halfExtents.y)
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

    static Vector2 getAxisX(float rotation)
    {
        return Vector2(std::cos(rotation), std::sin(rotation));
    }

    static Vector2 getAxisY(float rotation)
    {
        return Vector2(-std::sin(rotation), std::cos(rotation));
    }

    std::array<Vector2, 4> getVertices(
        const Vector2& center,
        float rotation
    ) const
    {
        const Vector2 axisX = getAxisX(rotation) * halfExtents.x;
        const Vector2 axisY = getAxisY(rotation) * halfExtents.y;

        return {
            center - axisX - axisY,
            center + axisX - axisY,
            center + axisX + axisY,
            center - axisX + axisY
        };
    }
};
