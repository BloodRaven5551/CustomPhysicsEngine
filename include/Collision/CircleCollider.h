
#pragma once

#include <stdexcept>

class CircleCollider
{
private:
    float radius;

public:
    explicit CircleCollider(float radius)
        : radius(radius)
    {
        if (radius <= 0.0f)
        {
            throw std::invalid_argument(
                "Circle radius must be positive"
            );
        }
    }

    float getRadius() const
    {
        return radius;
    }
};
