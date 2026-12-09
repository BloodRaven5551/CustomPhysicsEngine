#pragma once

#include "Math/Vector2.h"

class PlaneCollider
{
private:
    Vector2 normal;
    float distance;

public:
    PlaneCollider(const Vector2& normal, float distance);

    Vector2 getNormal() const;
    float getDistance() const;
};