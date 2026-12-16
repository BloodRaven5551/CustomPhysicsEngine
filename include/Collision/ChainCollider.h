#pragma once

#include <cstddef>
#include <vector>

#include "Math/Vector2.h"

class ChainCollider
{
private:
    std::vector<Vector2> vertices;
    bool loop;
    bool oneSided;
    float edgeRadius;
    float boundingRadius;

public:
    ChainCollider();
    ChainCollider(
        const std::vector<Vector2>& vertices,
        bool loop = false,
        bool oneSided = true,
        float edgeRadius = 0.02f
    );

    static ChainCollider makeArc(
        const Vector2& center,
        float radius,
        float startAngleRadians,
        float endAngleRadians,
        int segments = 12,
        bool oneSided = true,
        float edgeRadius = 0.02f
    );

    const std::vector<Vector2>& getVertices() const;
    std::size_t getVertexCount() const;
    std::size_t getSegmentCount() const;

    bool isLoop() const;
    bool isOneSided() const;
    float getEdgeRadius() const;
    float getBoundingRadius() const;
    float getUnitMomentOfInertia() const;

    void setOneSided(bool enabled);
    ChainCollider scaled(float factor) const;

    void getSegment(
        std::size_t index,
        Vector2& outA,
        Vector2& outB,
        bool& outHasPrev,
        Vector2& outPrev,
        bool& outHasNext,
        Vector2& outNext
    ) const;
};
