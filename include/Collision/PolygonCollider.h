#pragma once

#include <vector>

#include "Math/Vector2.h"

class PolygonCollider
{
private:
    std::vector<Vector2> vertices;
    std::vector<Vector2> normals;
    float unitMomentOfInertia;
    float boundingRadius;

public:
    explicit PolygonCollider(const std::vector<Vector2>& localVertices);

    static PolygonCollider makeRegular(int sides, float radius);

    std::size_t getVertexCount() const;
    const std::vector<Vector2>& getVertices() const;
    const std::vector<Vector2>& getNormals() const;

    float getUnitMomentOfInertia() const;
    float getBoundingRadius() const;

    PolygonCollider scaled(float factor) const;

    std::vector<Vector2> getWorldVertices(
        const Vector2& position,
        float rotation
    ) const;

    std::vector<Vector2> getWorldNormals(float rotation) const;
};
