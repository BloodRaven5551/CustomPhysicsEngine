#include "Collision/CompoundCollider.h"

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>

namespace
{
    constexpr float kPi = 3.14159265358979323846f;

    Vector2 rotateVec(const Vector2& v, float angle)
    {
        const float c = std::cos(angle);
        const float s = std::sin(angle);
        return Vector2(v.x * c - v.y * s, v.x * s + v.y * c);
    }

    float computePolygonArea(const PolygonCollider& poly)
    {
        const auto& verts = poly.getVertices();
        float twiceArea = 0.0f;
        for (std::size_t i = 0; i < verts.size(); ++i)
        {
            const Vector2& a = verts[i];
            const Vector2& b = verts[(i + 1) % verts.size()];
            twiceArea += a.cross(b);
        }
        return std::fabs(twiceArea) * 0.5f;
    }
}

float CompoundChildShape::computeArea() const
{
    switch (type)
    {
    case Type::Circle:
        return kPi * circle.getRadius() * circle.getRadius();
    case Type::OBB:
        return obb.getWidth() * obb.getHeight();
    case Type::Polygon:
        return computePolygonArea(polygon);
    case Type::Capsule:
        return 4.0f * capsule.getRadius() * capsule.getHalfLength() +
            kPi * capsule.getRadius() * capsule.getRadius();
    default:
        return 0.0f;
    }
}

float CompoundChildShape::computeLocalUnitInertia() const
{
    switch (type)
    {
    case Type::Circle:
        return 0.5f * circle.getRadius() * circle.getRadius();
    case Type::OBB:
        return (obb.getHalfWidth() * obb.getHalfWidth() +
                obb.getHalfHeight() * obb.getHalfHeight()) /
            3.0f;
    case Type::Polygon:
        return polygon.getUnitMomentOfInertia();
    case Type::Capsule:
        return capsule.getUnitMomentOfInertia();
    default:
        return 0.0f;
    }
}

float CompoundChildShape::computeBoundingRadius() const
{
    switch (type)
    {
    case Type::Circle:
        return circle.getRadius();
    case Type::OBB:
        return obb.getHalfExtents().magnitude();
    case Type::Polygon:
        return polygon.getBoundingRadius();
    case Type::Capsule:
        return capsule.getBoundingRadius();
    default:
        return 0.0f;
    }
}

float CompoundChildShape::computeMinimumExtent() const
{
    switch (type)
    {
    case Type::Circle:
        return circle.getRadius();
    case Type::OBB:
        return std::min(obb.getHalfWidth(), obb.getHalfHeight());
    case Type::Polygon:
    {
        const auto& verts = polygon.getVertices();
        const auto& norms = polygon.getNormals();
        float minDist = std::numeric_limits<float>::max();
        for (std::size_t i = 0; i < verts.size(); ++i)
        {
            minDist = std::min(minDist, std::fabs(verts[i].dot(norms[i])));
        }
        return minDist < std::numeric_limits<float>::max()
            ? minDist
            : polygon.getBoundingRadius();
    }
    case Type::Capsule:
        return capsule.getRadius();
    default:
        return 0.0f;
    }
}

CompoundCollider::CompoundCollider(
    const std::vector<CompoundChildShape>& inputChildren,
    bool recenterToCentroid
)
    : children(inputChildren),
      centroidShift(0.0f, 0.0f),
      unitMomentOfInertia(0.0f),
      boundingRadius(0.0f),
      minimumExtent(0.0f)
{
    if (children.empty())
    {
        throw std::invalid_argument(
            "CompoundCollider requires at least one child shape"
        );
    }

    for (const CompoundChildShape& child : children)
    {
        if (child.density <= 0.0f)
        {
            throw std::invalid_argument(
                "CompoundChildShape density must be positive"
            );
        }
    }

    finalizeMassProperties(recenterToCentroid);
}

void CompoundCollider::finalizeMassProperties(bool recenterToCentroid)
{
    float totalWeight = 0.0f;
    Vector2 weightedSum(0.0f, 0.0f);

    for (const CompoundChildShape& child : children)
    {
        const float weight = child.computeArea() * child.density;
        totalWeight += weight;
        weightedSum += child.localPosition * weight;
    }

    if (totalWeight <= 0.0f)
    {
        throw std::invalid_argument(
            "CompoundCollider total weighted area must be positive"
        );
    }

    if (recenterToCentroid)
    {
        centroidShift = weightedSum / totalWeight;
        for (CompoundChildShape& child : children)
        {
            child.localPosition -= centroidShift;
        }
    }

    float totalInertia = 0.0f;
    float maxRadius = 0.0f;
    float minExt = std::numeric_limits<float>::max();

    for (const CompoundChildShape& child : children)
    {
        const float weight = child.computeArea() * child.density;
        const float localI = child.computeLocalUnitInertia();
        const float distSq = child.localPosition.squaredMagnitude();

        // Parallel-axis theorem: I_total = sum(m_i * (I_unit_i + d_i^2))
        totalInertia += weight * (localI + distSq);

        maxRadius = std::max(
            maxRadius,
            child.localPosition.magnitude() + child.computeBoundingRadius()
        );
        minExt = std::min(minExt, child.computeMinimumExtent());
    }

    unitMomentOfInertia = totalInertia / totalWeight;
    boundingRadius = maxRadius;
    minimumExtent = minExt < std::numeric_limits<float>::max() ? minExt : maxRadius;
}

CompoundChildShape CompoundCollider::makeCircle(
    float radius,
    const Vector2& localPosition,
    float density
)
{
    CompoundChildShape shape;
    shape.type = CompoundChildShape::Type::Circle;
    shape.localPosition = localPosition;
    shape.localRotation = 0.0f;
    shape.density = density;
    shape.circle = CircleCollider(radius);
    return shape;
}

CompoundChildShape CompoundCollider::makeBox(
    float halfWidth,
    float halfHeight,
    const Vector2& localPosition,
    float localRotation,
    float density
)
{
    CompoundChildShape shape;
    shape.type = CompoundChildShape::Type::OBB;
    shape.localPosition = localPosition;
    shape.localRotation = localRotation;
    shape.density = density;
    shape.obb = OBBCollider(halfWidth, halfHeight);
    return shape;
}

CompoundChildShape CompoundCollider::makePolygon(
    const PolygonCollider& polygon,
    const Vector2& localPosition,
    float localRotation,
    float density
)
{
    CompoundChildShape shape;
    shape.type = CompoundChildShape::Type::Polygon;
    shape.localPosition = localPosition;
    shape.localRotation = localRotation;
    shape.density = density;
    shape.polygon = polygon;
    return shape;
}

CompoundChildShape CompoundCollider::makeCapsule(
    float radius,
    float halfLength,
    const Vector2& localPosition,
    float localRotation,
    float density
)
{
    CompoundChildShape shape;
    shape.type = CompoundChildShape::Type::Capsule;
    shape.localPosition = localPosition;
    shape.localRotation = localRotation;
    shape.density = density;
    shape.capsule = CapsuleCollider(radius, halfLength);
    return shape;
}

std::size_t CompoundCollider::getChildCount() const
{
    return children.size();
}

const std::vector<CompoundChildShape>& CompoundCollider::getChildren() const
{
    return children;
}

Vector2 CompoundCollider::getCentroidShift() const
{
    return centroidShift;
}

float CompoundCollider::getUnitMomentOfInertia() const
{
    return unitMomentOfInertia;
}

float CompoundCollider::getBoundingRadius() const
{
    return boundingRadius;
}

float CompoundCollider::getMinimumExtent() const
{
    return minimumExtent;
}

void CompoundCollider::getChildWorldPose(
    std::size_t index,
    const Vector2& bodyPosition,
    float bodyRotation,
    Vector2& outPosition,
    float& outRotation
) const
{
    const CompoundChildShape& child = children.at(index);
    outPosition = bodyPosition + rotateVec(child.localPosition, bodyRotation);
    outRotation = bodyRotation + child.localRotation;
}

CompoundCollider CompoundCollider::scaled(float factor) const
{
    if (factor <= 0.0f)
    {
        throw std::invalid_argument("CompoundCollider::scaled requires a positive scale factor");
    }

    std::vector<CompoundChildShape> scaledChildren;
    scaledChildren.reserve(children.size());
    for (const CompoundChildShape& src : children)
    {
        CompoundChildShape copy = src;
        copy.localPosition = src.localPosition * factor;
        switch (src.type)
        {
        case CompoundChildShape::Type::Circle:
            copy.circle = CircleCollider(std::max(0.05f, src.circle.getRadius() * factor));
            break;
        case CompoundChildShape::Type::OBB:
            copy.obb = OBBCollider(
                std::max(0.05f, src.obb.getHalfWidth() * factor),
                std::max(0.05f, src.obb.getHalfHeight() * factor)
            );
            break;
        case CompoundChildShape::Type::Polygon:
            copy.polygon = src.polygon.scaled(factor);
            break;
        case CompoundChildShape::Type::Capsule:
            copy.capsule = CapsuleCollider(
                std::max(0.04f, src.capsule.getRadius() * factor),
                std::max(0.02f, src.capsule.getHalfLength() * factor)
            );
            break;
        }
        scaledChildren.push_back(copy);
    }

    return CompoundCollider(scaledChildren, true);
}
