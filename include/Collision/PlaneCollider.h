
#pragma once

#include "Collision/CollisionFilter.h"
#include "Math/Vector2.h"
#include "Physics/Material.h"

class PlaneCollider
{
private:
    Vector2 normal;
    float distance;

    Material material;
    CollisionFilter filter;

public:
    PlaneCollider(
        const Vector2& normal,
        float distance,
        float restitution = 0.2f,
        float staticFriction = 0.5f,
        float dynamicFriction = 0.3f
    );

    Vector2 getNormal() const;
    float getDistance() const;

    float getRestitution() const;
    float getStaticFriction() const;
    float getDynamicFriction() const;

    Material& getMaterial();
    const Material& getMaterial() const;

    const CollisionFilter& getCollisionFilter() const;
    void setCollisionFilter(const CollisionFilter& newFilter);
    void setCategoryBits(std::uint16_t bits);
    void setMaskBits(std::uint16_t bits);
    void setGroupIndex(std::int16_t group);

    void setRestitution(float restitution);
};
