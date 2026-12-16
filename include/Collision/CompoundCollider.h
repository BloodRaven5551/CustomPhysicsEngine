#pragma once

#include <vector>

#include "Collision/CapsuleCollider.h"
#include "Collision/CircleCollider.h"
#include "Collision/OBBCollider.h"
#include "Collision/PolygonCollider.h"
#include "Math/Vector2.h"

struct CompoundChildShape
{
    enum class Type
    {
        Circle,
        OBB,
        Polygon,
        Capsule
    };

    Type type = Type::Circle;
    Vector2 localPosition;
    float localRotation = 0.0f;
    float density = 1.0f;

    CircleCollider circle{ 0.5f };
    OBBCollider obb{ 0.5f, 0.5f };
    PolygonCollider polygon = PolygonCollider::makeRegular(3, 0.5f);
    CapsuleCollider capsule{ 0.25f, 0.5f };

    float computeArea() const;
    float computeLocalUnitInertia() const;
    float computeBoundingRadius() const;
    float computeMinimumExtent() const;
};

class CompoundCollider
{
private:
    std::vector<CompoundChildShape> children;
    Vector2 centroidShift;
    float unitMomentOfInertia = 0.0f;
    float boundingRadius = 0.0f;
    float minimumExtent = 0.0f;

    void finalizeMassProperties(bool recenterToCentroid);

public:
    CompoundCollider() = default;
    explicit CompoundCollider(
        const std::vector<CompoundChildShape>& children,
        bool recenterToCentroid = true
    );

    static CompoundChildShape makeCircle(
        float radius,
        const Vector2& localPosition = Vector2(0.0f, 0.0f),
        float density = 1.0f
    );

    static CompoundChildShape makeBox(
        float halfWidth,
        float halfHeight,
        const Vector2& localPosition = Vector2(0.0f, 0.0f),
        float localRotation = 0.0f,
        float density = 1.0f
    );

    static CompoundChildShape makePolygon(
        const PolygonCollider& polygon,
        const Vector2& localPosition = Vector2(0.0f, 0.0f),
        float localRotation = 0.0f,
        float density = 1.0f
    );

    static CompoundChildShape makeCapsule(
        float radius,
        float halfLength,
        const Vector2& localPosition = Vector2(0.0f, 0.0f),
        float localRotation = 0.0f,
        float density = 1.0f
    );

    std::size_t getChildCount() const;
    const std::vector<CompoundChildShape>& getChildren() const;

    Vector2 getCentroidShift() const;
    float getUnitMomentOfInertia() const;
    float getBoundingRadius() const;
    float getMinimumExtent() const;

    CompoundCollider scaled(float factor) const;

    void getChildWorldPose(
        std::size_t index,
        const Vector2& bodyPosition,
        float bodyRotation,
        Vector2& outPosition,
        float& outRotation
    ) const;
};
