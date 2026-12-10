#pragma once

class Material
{
private:
    float restitution;
    float staticFriction;
    float dynamicFriction;
    float rollingResistance;

public:
    Material(
        float restitution = 0.2f,
        float staticFriction = 0.5f,
        float dynamicFriction = 0.3f,
        float rollingResistance = 0.0f
    );

    float getRestitution() const;
    float getStaticFriction() const;
    float getDynamicFriction() const;
    float getRollingResistance() const;

    void setRestitution(float restitution);
    void setStaticFriction(float friction);
    void setDynamicFriction(float friction);
    void setRollingResistance(float resistance);
};