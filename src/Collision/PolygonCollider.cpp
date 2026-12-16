#include "Collision/PolygonCollider.h"

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace
{
    constexpr float kTwoPi = 6.28318530717958647692f;
    constexpr float kHalfPi = 1.57079632679489661923f;

    Vector2 rotateVector(const Vector2& v, float cosTheta, float sinTheta)
    {
        return Vector2(
            v.x * cosTheta - v.y * sinTheta,
            v.x * sinTheta + v.y * cosTheta
        );
    }
}

PolygonCollider::PolygonCollider(const std::vector<Vector2>& localVertices)
    : unitMomentOfInertia(0.0f),
      boundingRadius(0.0f)
{
    if (localVertices.size() < 3)
    {
        throw std::invalid_argument(
            "PolygonCollider requires at least 3 vertices"
        );
    }

    std::vector<Vector2> ordered = localVertices;
    const Vector2 origin = ordered[0];

    float twiceArea = 0.0f;
    Vector2 centroidAccumulator(0.0f, 0.0f);

    for (std::size_t i = 1; i + 1 < ordered.size(); ++i)
    {
        const Vector2 a = ordered[i] - origin;
        const Vector2 b = ordered[i + 1] - origin;
        const float triTwiceArea = a.cross(b);

        twiceArea += triTwiceArea;
        centroidAccumulator += (a + b) * triTwiceArea;
    }

    if (std::fabs(twiceArea) <= 1e-6f)
    {
        throw std::invalid_argument(
            "PolygonCollider area must be positive"
        );
    }

    const Vector2 centroid = origin + centroidAccumulator / (3.0f * twiceArea);

    if (twiceArea < 0.0f)
    {
        std::reverse(ordered.begin(), ordered.end());
    }

    const std::size_t count = ordered.size();
    vertices.resize(count);

    for (std::size_t i = 0; i < count; ++i)
    {
        vertices[i] = ordered[i] - centroid;
        boundingRadius = std::max(boundingRadius, vertices[i].magnitude());
    }

    normals.resize(count);
    for (std::size_t i = 0; i < count; ++i)
    {
        const Vector2& current = vertices[i];
        const Vector2& next = vertices[(i + 1) % count];
        const Vector2& afterNext = vertices[(i + 2) % count];

        const Vector2 edge = next - current;
        if (edge.squaredMagnitude() <= 1e-8f)
        {
            throw std::invalid_argument(
                "PolygonCollider edges must have positive length"
            );
        }

        const Vector2 nextEdge = afterNext - next;
        if (edge.cross(nextEdge) <= 1e-6f)
        {
            throw std::invalid_argument(
                "PolygonCollider vertices must form a strictly convex polygon"
            );
        }

        normals[i] = Vector2(edge.y, -edge.x).normalized();
    }

    float inertiaNumerator = 0.0f;
    float inertiaDenominator = 0.0f;

    for (std::size_t i = 0; i < count; ++i)
    {
        const Vector2& a = vertices[i];
        const Vector2& b = vertices[(i + 1) % count];
        const float cross = std::fabs(a.cross(b));
        const float quadTerm = a.dot(a) + a.dot(b) + b.dot(b);

        inertiaNumerator += cross * quadTerm;
        inertiaDenominator += cross;
    }

    unitMomentOfInertia = inertiaNumerator / (6.0f * inertiaDenominator);
}

PolygonCollider PolygonCollider::makeRegular(int sides, float radius)
{
    if (sides < 3)
    {
        throw std::invalid_argument(
            "Regular polygon must have at least 3 sides"
        );
    }

    if (radius <= 0.0f)
    {
        throw std::invalid_argument(
            "Regular polygon radius must be positive"
        );
    }

    std::vector<Vector2> verts;
    verts.reserve(static_cast<std::size_t>(sides));

    const float stepAngle = kTwoPi / static_cast<float>(sides);
    for (int i = 0; i < sides; ++i)
    {
        const float angle = -kHalfPi + stepAngle * static_cast<float>(i);
        verts.emplace_back(
            radius * std::cos(angle),
            radius * std::sin(angle)
        );
    }

    return PolygonCollider(verts);
}

std::size_t PolygonCollider::getVertexCount() const
{
    return vertices.size();
}

const std::vector<Vector2>& PolygonCollider::getVertices() const
{
    return vertices;
}

const std::vector<Vector2>& PolygonCollider::getNormals() const
{
    return normals;
}

float PolygonCollider::getUnitMomentOfInertia() const
{
    return unitMomentOfInertia;
}

float PolygonCollider::getBoundingRadius() const
{
    return boundingRadius;
}

std::vector<Vector2> PolygonCollider::getWorldVertices(
    const Vector2& position,
    float rotation
) const
{
    const float cosTheta = std::cos(rotation);
    const float sinTheta = std::sin(rotation);

    std::vector<Vector2> worldVerts;
    worldVerts.reserve(vertices.size());

    for (const Vector2& local : vertices)
    {
        worldVerts.push_back(
            position + rotateVector(local, cosTheta, sinTheta)
        );
    }

    return worldVerts;
}

std::vector<Vector2> PolygonCollider::getWorldNormals(float rotation) const
{
    const float cosTheta = std::cos(rotation);
    const float sinTheta = std::sin(rotation);

    std::vector<Vector2> worldNormals;
    worldNormals.reserve(normals.size());

    for (const Vector2& localNormal : normals)
    {
        worldNormals.push_back(
            rotateVector(localNormal, cosTheta, sinTheta)
        );
    }

    return worldNormals;
}

PolygonCollider PolygonCollider::scaled(float factor) const
{
    if (factor <= 0.0f)
    {
        throw std::invalid_argument("PolygonCollider::scaled requires a positive scale factor");
    }

    std::vector<Vector2> scaledVerts;
    scaledVerts.reserve(vertices.size());
    for (const Vector2& v : vertices)
    {
        scaledVerts.push_back(v * factor);
    }
    return PolygonCollider(scaledVerts);
}
