#include "Collision/ChainCollider.h"

#include <algorithm>
#include <cmath>
#include <stdexcept>

ChainCollider::ChainCollider()
    : vertices{ Vector2(-1.0f, 0.0f), Vector2(1.0f, 0.0f) },
      loop(false),
      oneSided(true),
      edgeRadius(0.02f),
      boundingRadius(1.02f)
{
}

ChainCollider::ChainCollider(
    const std::vector<Vector2>& vertices,
    bool loop,
    bool oneSided,
    float edgeRadius
)
    : vertices(vertices),
      loop(loop),
      oneSided(oneSided),
      edgeRadius(edgeRadius),
      boundingRadius(0.0f)
{
    if (vertices.size() < 2)
    {
        throw std::invalid_argument(
            "ChainCollider requires at least 2 vertices"
        );
    }

    if (loop && vertices.size() < 3)
    {
        throw std::invalid_argument(
            "Closed ChainCollider loop requires at least 3 vertices"
        );
    }

    if (edgeRadius < 0.0f)
    {
        throw std::invalid_argument(
            "ChainCollider edgeRadius cannot be negative"
        );
    }

    for (std::size_t i = 0; i < getSegmentCount(); ++i)
    {
        const Vector2& a = vertices[i];
        const Vector2& b = vertices[(i + 1) % vertices.size()];
        if ((b - a).squaredMagnitude() <= 1e-10f)
        {
            throw std::invalid_argument(
                "ChainCollider segments must have non-zero length"
            );
        }
    }

    float maxDistSq = 0.0f;
    for (const Vector2& v : vertices)
    {
        maxDistSq = std::max(maxDistSq, v.squaredMagnitude());
    }
    boundingRadius = std::sqrt(maxDistSq) + edgeRadius;
}

ChainCollider ChainCollider::makeArc(
    const Vector2& center,
    float radius,
    float startAngleRadians,
    float endAngleRadians,
    int segments,
    bool oneSided,
    float edgeRadius
)
{
    if (radius <= 0.0f || segments < 1)
    {
        throw std::invalid_argument(
            "ChainCollider::makeArc requires positive radius and >= 1 segment"
        );
    }

    std::vector<Vector2> pts;
    pts.reserve(static_cast<std::size_t>(segments) + 1);
    for (int i = 0; i <= segments; ++i)
    {
        const float t = static_cast<float>(i) / static_cast<float>(segments);
        const float angle = startAngleRadians + t * (endAngleRadians - startAngleRadians);
        pts.push_back(center + Vector2(std::cos(angle), std::sin(angle)) * radius);
    }
    return ChainCollider(pts, false, oneSided, edgeRadius);
}

const std::vector<Vector2>& ChainCollider::getVertices() const
{
    return vertices;
}

std::size_t ChainCollider::getVertexCount() const
{
    return vertices.size();
}

std::size_t ChainCollider::getSegmentCount() const
{
    return loop ? vertices.size() : (vertices.size() - 1);
}

bool ChainCollider::isLoop() const
{
    return loop;
}

bool ChainCollider::isOneSided() const
{
    return oneSided;
}

float ChainCollider::getEdgeRadius() const
{
    return edgeRadius;
}

float ChainCollider::getBoundingRadius() const
{
    return boundingRadius;
}

float ChainCollider::getUnitMomentOfInertia() const
{
    const float r = std::max(0.1f, boundingRadius);
    return 0.5f * r * r;
}

void ChainCollider::setOneSided(bool enabled)
{
    oneSided = enabled;
}

void ChainCollider::getSegment(
    std::size_t index,
    Vector2& outA,
    Vector2& outB,
    bool& outHasPrev,
    Vector2& outPrev,
    bool& outHasNext,
    Vector2& outNext
) const
{
    const std::size_t n = vertices.size();
    outA = vertices[index];
    outB = vertices[(index + 1) % n];

    if (loop)
    {
        outHasPrev = true;
        outPrev = vertices[(index + n - 1) % n];
        outHasNext = true;
        outNext = vertices[(index + 2) % n];
    }
    else
    {
        outHasPrev = (index > 0);
        outPrev = outHasPrev ? vertices[index - 1] : Vector2(0.0f, 0.0f);
        outHasNext = (index + 2 < n);
        outNext = outHasNext ? vertices[index + 2] : Vector2(0.0f, 0.0f);
    }
}

ChainCollider ChainCollider::scaled(float factor) const
{
    if (factor <= 0.0f)
    {
        throw std::invalid_argument("ChainCollider::scaled requires a positive scale factor");
    }

    std::vector<Vector2> scaledVerts;
    scaledVerts.reserve(vertices.size());
    for (const Vector2& v : vertices)
    {
        scaledVerts.push_back(v * factor);
    }
    const float scaledEdgeRadius = std::clamp(edgeRadius * factor, 0.005f, 0.25f);
    return ChainCollider(scaledVerts, loop, oneSided, scaledEdgeRadius);
}
