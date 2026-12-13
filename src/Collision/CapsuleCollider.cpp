#include "Collision/CapsuleCollider.h"

#include <cmath>
#include <stdexcept>

namespace
{
    constexpr float kPi = 3.14159265358979323846f;
}

CapsuleCollider::CapsuleCollider(float radius, float halfLength)
    : radius(radius),
      halfLength(halfLength),
      unitMomentOfInertia(0.0f)
{
    if (radius <= 0.0f)
    {
        throw std::invalid_argument(
            "Capsule radius must be positive"
        );
    }

    if (halfLength < 0.0f)
    {
        throw std::invalid_argument(
            "Capsule half-length cannot be negative"
        );
    }

    // Uniform 2D composite area: middle rectangle (2r x 2h) + two semicircles (disk of radius r).
    const float rectArea = 4.0f * radius * halfLength;
    const float capsArea = kPi * radius * radius;
    const float totalArea = rectArea + capsArea;

    const float rectInertiaTerm =
        rectArea * ((radius * radius + halfLength * halfLength) / 3.0f);
    const float capsInertiaTerm =
        capsArea * (0.5f * radius * radius + halfLength * halfLength +
                    (8.0f * radius * halfLength) / (3.0f * kPi));

    unitMomentOfInertia = (rectInertiaTerm + capsInertiaTerm) / totalArea;
}

float CapsuleCollider::getRadius() const
{
    return radius;
}

float CapsuleCollider::getHalfLength() const
{
    return halfLength;
}

float CapsuleCollider::getTotalLength() const
{
    return 2.0f * (radius + halfLength);
}

float CapsuleCollider::getBoundingRadius() const
{
    return radius + halfLength;
}

float CapsuleCollider::getUnitMomentOfInertia() const
{
    return unitMomentOfInertia;
}

Vector2 CapsuleCollider::getAxis(float rotation)
{
    return Vector2(-std::sin(rotation), std::cos(rotation));
}

void CapsuleCollider::getWorldEndpoints(
    const Vector2& center,
    float rotation,
    Vector2& outEndpointA,
    Vector2& outEndpointB
) const
{
    const Vector2 offset = getAxis(rotation) * halfLength;
    outEndpointA = center - offset;
    outEndpointB = center + offset;
}
