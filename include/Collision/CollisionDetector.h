
#pragma once

#include <array>
#include <cstdint>

#include "Collision/BroadPhase.h"
#include "Collision/PlaneCollider.h"
#include "Physics/RigidBody.h"

struct CollisionInfo
{
    bool isColliding;
    Vector2 normal;
    float penetration;
    Vector2 contactPoint;
    std::uint32_t featureId = 0;
};

struct ContactManifold
{
    static constexpr int kMaxPoints = 8;
    std::array<CollisionInfo, kMaxPoints> points{};
    int count = 0;
};

struct DistanceResult
{
    bool isOverlapping = false;
    float distance = 0.0f;
    Vector2 pointA;
    Vector2 pointB;
    Vector2 normal;
};

struct TimeOfImpactResult
{
    enum class State
    {
        Separated,
        Overlapping,
        Touching
    };

    State state = State::Separated;
    float t = 1.0f;
};

struct RaycastHit
{
    bool hit = false;
    float fraction = 1.0f;
    Vector2 point;
    Vector2 normal;
    RigidBody* body = nullptr;
    const PlaneCollider* plane = nullptr;
};

class CollisionDetector
{
public:
    static bool checkCircleCollision(
        const RigidBody& bodyA,
        const RigidBody& bodyB
    );

    static CollisionInfo getCircleCollisionInfo(
        const RigidBody& bodyA,
        const RigidBody& bodyB
    );

    static CollisionInfo getAABBCollisionInfo(
        const RigidBody& bodyA,
        const RigidBody& bodyB
    );

    static CollisionInfo getOBBCollisionInfo(
        const RigidBody& bodyA,
        const RigidBody& bodyB
    );

    static CollisionInfo getPolygonCollisionInfo(
        const RigidBody& bodyA,
        const RigidBody& bodyB
    );

    static CollisionInfo getCapsuleCollisionInfo(
        const RigidBody& bodyA,
        const RigidBody& bodyB
    );

    static CollisionInfo getCircleAABBCollisionInfo(
        const RigidBody& circleBody,
        const RigidBody& aabbBody
    );

    static CollisionInfo getCircleOBBCollisionInfo(
        const RigidBody& circleBody,
        const RigidBody& obbBody
    );

    static CollisionInfo getCirclePolygonCollisionInfo(
        const RigidBody& circleBody,
        const RigidBody& polygonBody
    );

    static CollisionInfo getCircleCapsuleCollisionInfo(
        const RigidBody& circleBody,
        const RigidBody& capsuleBody
    );

    static CollisionInfo getCollisionInfo(
        const RigidBody& bodyA,
        const RigidBody& bodyB
    );

    static ContactManifold getCollisionManifold(
        const RigidBody& bodyA,
        const RigidBody& bodyB
    );

    static CollisionInfo getCirclePlaneCollisionInfo(
        const RigidBody& body,
        const PlaneCollider& plane
    );

    static CollisionInfo getAABBPlaneCollisionInfo(
        const RigidBody& body,
        const PlaneCollider& plane
    );

    static CollisionInfo getOBBPlaneCollisionInfo(
        const RigidBody& body,
        const PlaneCollider& plane
    );

    static CollisionInfo getPolygonPlaneCollisionInfo(
        const RigidBody& body,
        const PlaneCollider& plane
    );

    static CollisionInfo getCapsulePlaneCollisionInfo(
        const RigidBody& body,
        const PlaneCollider& plane
    );

    static CollisionInfo getPlaneCollisionInfo(
        const RigidBody& body,
        const PlaneCollider& plane
    );

    static ContactManifold getPlaneCollisionManifold(
        const RigidBody& body,
        const PlaneCollider& plane
    );

    static bool isPointInsideBody(
        const RigidBody& body,
        const Vector2& worldPoint
    );

    static DistanceResult computeDistance(
        const RigidBody& bodyA,
        const RigidBody& bodyB
    );

    static DistanceResult computePlaneDistance(
        const RigidBody& body,
        const PlaneCollider& plane
    );

    static TimeOfImpactResult computeTimeOfImpact(
        const RigidBody& bodyA,
        const Vector2& displacementA,
        float angularDisplacementA,
        const RigidBody& bodyB,
        const Vector2& displacementB,
        float angularDisplacementB,
        float targetDistance = 5e-4f
    );

    static TimeOfImpactResult computePlaneTimeOfImpact(
        const RigidBody& body,
        const Vector2& displacement,
        float angularDisplacement,
        const PlaneCollider& plane,
        float targetDistance = 5e-4f
    );

    static RaycastHit raycastBody(
        const RigidBody& body,
        const Vector2& start,
        const Vector2& end
    );

    static RaycastHit raycastPlane(
        const PlaneCollider& plane,
        const Vector2& start,
        const Vector2& end
    );

    static bool checkAABBOverlap(
        const RigidBody& body,
        const WorldAABB& aabb
    );

    static bool checkShapeOverlap(
        const RigidBody& bodyA,
        const RigidBody& bodyB
    );
};
