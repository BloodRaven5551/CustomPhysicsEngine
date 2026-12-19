#pragma once

#include <cstddef>
#include <cstdint>
#include <vector>

#include "Collision/CollisionFilter.h"
#include "Math/Vector2.h"

struct SoftBodyParticle
{
    Vector2 position;
    Vector2 previousPosition;
    Vector2 stepImpulseVelocity;
    float mass = 1.0f;
    float inverseMass = 1.0f;
    float radius = 0.06f;
    float loadMass = 0.0f;
};

struct SoftBodyDistanceConstraint
{
    std::size_t indexA = 0;
    std::size_t indexB = 0;
    float restLength = 0.0f;
    float stiffness = 0.9f;
    bool collideEdge = true;
};

class SoftBody
{
private:
    std::vector<SoftBodyParticle> particles;
    std::vector<SoftBodyDistanceConstraint> distanceConstraints;
    std::vector<std::size_t> boundaryIndices;

    bool closedShape = false;
    float restArea = 0.0f;
    float pressure = 1.0f;
    float areaStiffness = 0.0f;

    float damping = 0.995f;
    float friction = 0.35f;
    float restitution = 0.1f;

    bool tearable = false;
    float maxStretchRatio = 2.15f;
    float tearForce = 0.0f;

    CollisionFilter filter;

public:
    SoftBody() = default;

    std::size_t addParticle(
        const Vector2& position,
        float mass = 1.0f,
        float radius = 0.06f
    );

    void addDistanceConstraint(
        std::size_t indexA,
        std::size_t indexB,
        float stiffness = 0.9f,
        bool collideEdge = true
    );

    void enableAreaPreservation(
        const std::vector<std::size_t>& orderedBoundaryIndices,
        float pressureRatio = 1.0f,
        float stiffness = 0.8f
    );

    void integrateVerlet(const Vector2& gravity, float deltaTime);
    void solveConstraints(int iterations = 1);

    void pinParticle(std::size_t index, bool pinned = true);
    void setParticlePosition(std::size_t index, const Vector2& position);

    std::vector<SoftBodyParticle>& getParticles();
    const std::vector<SoftBodyParticle>& getParticles() const;
    const std::vector<SoftBodyDistanceConstraint>& getDistanceConstraints() const;
    const std::vector<std::size_t>& getBoundaryIndices() const;

    bool isClosedShape() const;
    float computeSignedArea() const;
    float getRestArea() const;
    Vector2 getCenterOfMass() const;
    float getBoundingRadius() const;

    void translate(const Vector2& delta);
    void rotateAround(const Vector2& pivot, float deltaAngleRadians);
    void scaleAround(const Vector2& pivot, float factor);
    bool containsPoint(const Vector2& point, float tolerance = 0.25f) const;

    void setPressure(float newPressure);
    float getPressure() const;
    float getAreaStiffness() const;

    void setDamping(float newDamping);
    float getDamping() const;

    void setFriction(float newFriction);
    float getFriction() const;

    void setRestitution(float newRestitution);
    float getRestitution() const;

    const CollisionFilter& getCollisionFilter() const;
    void setCollisionFilter(const CollisionFilter& newFilter);

    bool isTearable() const;
    void setTearable(bool enabled);
    float getMaxStretchRatio() const;
    void setMaxStretchRatio(float ratio);
    float getTearForce() const;
    void setTearForce(float force);

    std::size_t sliceWithSegment(const Vector2& segA, const Vector2& segB);

    static SoftBody makeRope(
        const Vector2& start,
        const Vector2& end,
        int segments,
        float totalMass,
        bool pinStart = true,
        bool pinEnd = false,
        float particleRadius = 0.05f,
        float stiffness = 0.95f
    );

    static SoftBody makeClothGrid(
        const Vector2& topLeft,
        int rows,
        int cols,
        float spacingX,
        float spacingY,
        float totalMass,
        bool pinTopCorners = true,
        float particleRadius = 0.05f,
        float stiffness = 0.9f
    );

    static SoftBody makeSquishyRing(
        const Vector2& center,
        float radius,
        int segments,
        float totalMass,
        float pressureRatio = 1.0f,
        float perimeterStiffness = 0.85f,
        float areaStiffness = 0.8f,
        float particleRadius = 0.06f
    );
};
