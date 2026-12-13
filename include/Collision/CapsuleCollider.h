#pragma once

#include "Math/Vector2.h"

class CapsuleCollider
{
private:
    float radius;
    float halfLength;
    float unitMomentOfInertia;

public:
    CapsuleCollider(float radius, float halfLength);

    float getRadius() const;
    float getHalfLength() const;
    float getTotalLength() const;
    float getBoundingRadius() const;
    float getUnitMomentOfInertia() const;

    static Vector2 getAxis(float rotation);

    void getWorldEndpoints(
        const Vector2& center,
        float rotation,
        Vector2& outEndpointA,
        Vector2& outEndpointB
    ) const;
};
