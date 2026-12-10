
#pragma once

#include "Math/Vector2.h"
#include "Physics/Material.h"

class PlaneCollider
{
private:
    Vector2 normal;
    float distance;

    Material material;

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

    void setRestitution(float restitution);
};
