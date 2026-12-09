#include "Collision/PlaneCollider.h"

#include <stdexcept>

PlaneCollider::PlaneCollider(
    const Vector2& normal,
    float distance
)
{
    float magnitude = normal.magnitude();

    if (magnitude <= 0.0001f)
    {
        throw std::invalid_argument(
            "Plane normal cannot be zero"
        );
    }

    this->normal = normal / magnitude;
    this->distance = distance / magnitude;
}

Vector2 PlaneCollider::getNormal() const
{
    return normal;
}

float PlaneCollider::getDistance() const
{
    return distance;
}