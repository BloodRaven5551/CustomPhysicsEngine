#include "Physics/Material.h"

#include <stdexcept>

Material::Material(
    float restitution,
    float staticFriction,
    float dynamicFriction
)
{
    if (restitution < 0.0f || restitution > 1.0f)
    {
        throw std::invalid_argument(
            "Restitution must be between 0 and 1"
        );
    }

    if (staticFriction < 0.0f || dynamicFriction < 0.0f)
    {
        throw std::invalid_argument(
            "Friction cannot be negative"
        );
    }

    if (dynamicFriction > staticFriction)
    {
        throw std::invalid_argument(
            "Dynamic friction cannot exceed static friction"
        );
    }

    this->restitution = restitution;
    this->staticFriction = staticFriction;
    this->dynamicFriction = dynamicFriction;
}

float Material::getRestitution() const
{
    return restitution;
}

float Material::getStaticFriction() const
{
    return staticFriction;
}

float Material::getDynamicFriction() const
{
    return dynamicFriction;
}

void Material::setRestitution(float newRestitution)
{
    if (newRestitution < 0.0f || newRestitution > 1.0f)
        throw std::invalid_argument("Invalid restitution");

    restitution = newRestitution;
}

void Material::setStaticFriction(float friction)
{
    if (friction < 0.0f || friction < dynamicFriction)
        throw std::invalid_argument("Invalid static friction");

    staticFriction = friction;
}

void Material::setDynamicFriction(float friction)
{
    if (friction < 0.0f || friction > staticFriction)
        throw std::invalid_argument("Invalid dynamic friction");

    dynamicFriction = friction;
}