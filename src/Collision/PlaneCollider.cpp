
#include "Collision/PlaneCollider.h"

#include <stdexcept>

PlaneCollider::PlaneCollider(
    const Vector2& normal,
    float distance,
    float restitution,
    float staticFriction,
    float dynamicFriction
)
    : material(
        restitution,
        staticFriction,
        dynamicFriction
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

float PlaneCollider::getRestitution() const
{
    return material.getRestitution();
}

float PlaneCollider::getStaticFriction() const
{
    return material.getStaticFriction();
}

float PlaneCollider::getDynamicFriction() const
{
    return material.getDynamicFriction();
}

Material& PlaneCollider::getMaterial()
{
    return material;
}

const Material& PlaneCollider::getMaterial() const
{
    return material;
}

const CollisionFilter& PlaneCollider::getCollisionFilter() const
{
    return filter;
}

void PlaneCollider::setCollisionFilter(const CollisionFilter& newFilter)
{
    filter = newFilter;
}

void PlaneCollider::setCategoryBits(std::uint16_t bits)
{
    filter.categoryBits = bits;
}

void PlaneCollider::setMaskBits(std::uint16_t bits)
{
    filter.maskBits = bits;
}

void PlaneCollider::setGroupIndex(std::int16_t group)
{
    filter.groupIndex = group;
}

void PlaneCollider::setRestitution(float restitution)
{
    material.setRestitution(restitution);
}
