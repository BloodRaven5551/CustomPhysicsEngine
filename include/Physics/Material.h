#pragma once

class Material
{
private:
    float restitution;
    float staticFriction;
    float dynamicFriction;

public:
    Material(
        float restitution = 0.2f,
        float staticFriction = 0.5f,
        float dynamicFriction = 0.3f
    );

    float getRestitution() const;
    float getStaticFriction() const;
    float getDynamicFriction() const;

    void setRestitution(float restitution);
    void setStaticFriction(float friction);
    void setDynamicFriction(float friction);
};