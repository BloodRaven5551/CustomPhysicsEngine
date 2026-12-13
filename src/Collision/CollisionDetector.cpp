
#include "Collision/CollisionDetector.h"

#include <algorithm>
#include <array>
#include <cmath>

namespace
{
    CollisionInfo noCollision()
    {
        return {
            false,
            Vector2(0.0f, 0.0f),
            0.0f,
            Vector2(0.0f, 0.0f)
        };
    }

    struct BoxProxy
    {
        Vector2 center;
        Vector2 halfExtents;
        Vector2 axisX;
        Vector2 axisY;
    };

    BoxProxy makeBoxProxy(const RigidBody& body)
    {
        if (body.getColliderType() == ColliderType::OBB)
        {
            const float rot = body.getRotation();
            return BoxProxy{
                body.getPosition(),
                body.getOBBCollider().getHalfExtents(),
                OBBCollider::getAxisX(rot),
                OBBCollider::getAxisY(rot)
            };
        }

        return BoxProxy{
            body.getPosition(),
            body.getAABBCollider().getHalfExtents(),
            Vector2(1.0f, 0.0f),
            Vector2(0.0f, 1.0f)
        };
    }

    CollisionInfo detectCircleVsBox(
        const RigidBody& circleBody,
        const BoxProxy& box
    )
    {
        const Vector2 circlePos = circleBody.getPosition();
        const float radius = circleBody.getCollider().getRadius();

        const Vector2 difference = circlePos - box.center;
        const float localX = difference.dot(box.axisX);
        const float localY = difference.dot(box.axisY);

        const float clampedX = std::clamp(
            localX,
            -box.halfExtents.x,
            box.halfExtents.x
        );
        const float clampedY = std::clamp(
            localY,
            -box.halfExtents.y,
            box.halfExtents.y
        );

        const Vector2 closestPoint =
            box.center + box.axisX * clampedX + box.axisY * clampedY;
        const Vector2 delta = circlePos - closestPoint;
        const float distanceSquared = delta.squaredMagnitude();

        if (distanceSquared > radius * radius)
        {
            return noCollision();
        }

        if (distanceSquared > 1e-8f)
        {
            const float distance = std::sqrt(distanceSquared);
            const Vector2 normal = (closestPoint - circlePos) / distance;

            return {
                true,
                normal,
                radius - distance,
                closestPoint
            };
        }

        const float penX = box.halfExtents.x - std::fabs(localX);
        const float penY = box.halfExtents.y - std::fabs(localY);

        if (penX < penY)
        {
            const float signX = localX >= 0.0f ? 1.0f : -1.0f;
            return {
                true,
                box.axisX * (-signX),
                radius + penX,
                box.center + box.axisX * (signX * box.halfExtents.x) +
                    box.axisY * localY
            };
        }

        const float signY = localY >= 0.0f ? 1.0f : -1.0f;
        return {
            true,
            box.axisY * (-signY),
            radius + penY,
            box.center + box.axisX * localX +
                box.axisY * (signY * box.halfExtents.y)
        };
    }

    CollisionInfo detectBoxVsPlane(
        const BoxProxy& box,
        const PlaneCollider& plane
    )
    {
        const Vector2 normal = plane.getNormal();

        const float projX = box.axisX.dot(normal);
        const float projY = box.axisY.dot(normal);

        const float effectiveRadius =
            box.halfExtents.x * std::fabs(projX) +
            box.halfExtents.y * std::fabs(projY);

        const float signedDistance =
            box.center.dot(normal) - plane.getDistance();

        if (signedDistance > effectiveRadius)
        {
            return noCollision();
        }

        const float penetration = effectiveRadius - signedDistance;

        float offsetX = 0.0f;
        if (projX > 1e-5f)
        {
            offsetX = -box.halfExtents.x;
        }
        else if (projX < -1e-5f)
        {
            offsetX = box.halfExtents.x;
        }

        float offsetY = 0.0f;
        if (projY > 1e-5f)
        {
            offsetY = -box.halfExtents.y;
        }
        else if (projY < -1e-5f)
        {
            offsetY = box.halfExtents.y;
        }

        const Vector2 deepestPoint =
            box.center + box.axisX * offsetX + box.axisY * offsetY;
        const float deepestSignedDistance =
            deepestPoint.dot(normal) - plane.getDistance();
        const Vector2 contactPoint =
            deepestPoint - normal * deepestSignedDistance;

        return {
            true,
            normal,
            penetration,
            contactPoint
        };
    }

    void sortManifoldByTangent(ContactManifold& manifold)
    {
        if (manifold.count != 2)
        {
            return;
        }

        const Vector2 n = manifold.points[0].normal;
        const Vector2 tangent(-n.y, n.x);

        if (manifold.points[1].contactPoint.dot(tangent) <
            manifold.points[0].contactPoint.dot(tangent))
        {
            std::swap(manifold.points[0], manifold.points[1]);
        }
    }

    ContactManifold makeSingleManifold(const CollisionInfo& info)
    {
        ContactManifold manifold;
        if (info.isColliding)
        {
            manifold.points[0] = info;
            manifold.count = 1;
        }
        return manifold;
    }

    void buildFaceEdge(
        const BoxProxy& box,
        const Vector2& outwardNormal,
        Vector2& outA,
        Vector2& outB
    )
    {
        if (std::fabs(outwardNormal.dot(box.axisX)) >
            std::fabs(outwardNormal.dot(box.axisY)))
        {
            const float sign = outwardNormal.dot(box.axisX) >= 0.0f ? 1.0f : -1.0f;
            const Vector2 faceCenter =
                box.center + box.axisX * (sign * box.halfExtents.x);
            const Vector2 halfEdge = box.axisY * box.halfExtents.y;
            outA = faceCenter - halfEdge;
            outB = faceCenter + halfEdge;
        }
        else
        {
            const float sign = outwardNormal.dot(box.axisY) >= 0.0f ? 1.0f : -1.0f;
            const Vector2 faceCenter =
                box.center + box.axisY * (sign * box.halfExtents.y);
            const Vector2 halfEdge = box.axisX * box.halfExtents.x;
            outA = faceCenter - halfEdge;
            outB = faceCenter + halfEdge;
        }
    }

    ContactManifold detectBoxVsPlaneManifold(
        const BoxProxy& box,
        const PlaneCollider& plane
    )
    {
        const Vector2 normal = plane.getNormal();
        const float projX = box.axisX.dot(normal);
        const float projY = box.axisY.dot(normal);

        const float effectiveRadius =
            box.halfExtents.x * std::fabs(projX) +
            box.halfExtents.y * std::fabs(projY);

        const float signedDistance =
            box.center.dot(normal) - plane.getDistance();

        if (signedDistance > effectiveRadius)
        {
            return {};
        }

        // Choose the box face most facing into the plane.
        Vector2 incidentNormal;
        if (std::fabs(projX) > std::fabs(projY))
        {
            incidentNormal = projX > 0.0f ? box.axisX * -1.0f : box.axisX;
        }
        else
        {
            incidentNormal = projY > 0.0f ? box.axisY * -1.0f : box.axisY;
        }

        Vector2 v0;
        Vector2 v1;
        buildFaceEdge(box, incidentNormal, v0, v1);

        ContactManifold manifold;
        const std::array<Vector2, 2> endpoints{ v0, v1 };

        for (const Vector2& vertex : endpoints)
        {
            const float sd = vertex.dot(normal) - plane.getDistance();
            if (sd <= 1e-5f)
            {
                manifold.points[manifold.count++] = {
                    true,
                    normal,
                    std::max(-sd, 0.0f),
                    vertex - normal * sd
                };
            }
        }

        if (manifold.count == 0)
        {
            manifold.points[0] = detectBoxVsPlane(box, plane);
            manifold.count = manifold.points[0].isColliding ? 1 : 0;
        }

        sortManifoldByTangent(manifold);
        return manifold;
    }

    std::array<Vector2, 2> clipSegmentToHalfSpace(
        const Vector2& p0,
        const Vector2& p1,
        const Vector2& planeNormal,
        float planeOffset,
        int& outCount
    )
    {
        std::array<Vector2, 2> clipped{};
        outCount = 0;

        const float d0 = p0.dot(planeNormal) - planeOffset;
        const float d1 = p1.dot(planeNormal) - planeOffset;

        if (d0 >= 0.0f)
        {
            clipped[outCount++] = p0;
        }
        if (d1 >= 0.0f)
        {
            clipped[outCount++] = p1;
        }

        if ((d0 > 0.0f && d1 < 0.0f) || (d0 < 0.0f && d1 > 0.0f))
        {
            const float t = d0 / (d0 - d1);
            clipped[outCount++] = p0 + (p1 - p0) * t;
        }

        return clipped;
    }

    ContactManifold detectBoxVsBoxSATManifold(
        const BoxProxy& boxA,
        const BoxProxy& boxB
    )
    {
        const Vector2 difference = boxB.center - boxA.center;

        const std::array<Vector2, 4> axes{
            boxA.axisX,
            boxA.axisY,
            boxB.axisX,
            boxB.axisY
        };

        float minOverlap = 0.0f;
        int bestAxisIndex = -1;
        Vector2 bestNormal(1.0f, 0.0f);

        for (int i = 0; i < 4; ++i)
        {
            const Vector2& axis = axes[i];

            const float extentA =
                boxA.halfExtents.x * std::fabs(boxA.axisX.dot(axis)) +
                boxA.halfExtents.y * std::fabs(boxA.axisY.dot(axis));

            const float extentB =
                boxB.halfExtents.x * std::fabs(boxB.axisX.dot(axis)) +
                boxB.halfExtents.y * std::fabs(boxB.axisY.dot(axis));

            const float centerDist = std::fabs(difference.dot(axis));
            const float overlap = extentA + extentB - centerDist;

            if (overlap < 0.0f)
            {
                return {};
            }

            // Small bias prevents rapid switching between near-parallel box faces.
            if (bestAxisIndex < 0 || overlap < minOverlap * 0.999f - 1e-5f)
            {
                minOverlap = overlap;
                bestAxisIndex = i;
                bestNormal = difference.dot(axis) >= 0.0f
                    ? axis
                    : axis * -1.0f;
            }
        }

        const bool aIsReference = (bestAxisIndex < 2);
        const BoxProxy& refBox = aIsReference ? boxA : boxB;
        const BoxProxy& incBox = aIsReference ? boxB : boxA;
        const Vector2 refNormal = aIsReference ? bestNormal : bestNormal * -1.0f;

        Vector2 refV0;
        Vector2 refV1;
        buildFaceEdge(refBox, refNormal, refV0, refV1);

        const Vector2 refEdgeDir = (refV1 - refV0).normalized();
        const Vector2 refCenter = (refV0 + refV1) * 0.5f;
        const float refHalfLen = (refV1 - refV0).magnitude() * 0.5f;

        Vector2 incV0;
        Vector2 incV1;
        buildFaceEdge(incBox, refNormal * -1.0f, incV0, incV1);

        int count = 0;
        auto clipped = clipSegmentToHalfSpace(
            incV0,
            incV1,
            refEdgeDir,
            refCenter.dot(refEdgeDir) - refHalfLen,
            count
        );

        ContactManifold manifold;

        if (count < 2)
        {
            manifold.points[0] = {
                true,
                bestNormal,
                minOverlap,
                count == 1 ? clipped[0] : refCenter
            };
            manifold.count = 1;
            return manifold;
        }

        clipped = clipSegmentToHalfSpace(
            clipped[0],
            clipped[1],
            refEdgeDir * -1.0f,
            -(refCenter.dot(refEdgeDir) + refHalfLen),
            count
        );

        const float refFaceOffset = refCenter.dot(refNormal);

        for (int i = 0; i < count; ++i)
        {
            const float separation = clipped[i].dot(refNormal) - refFaceOffset;
            if (separation <= 1e-4f)
            {
                manifold.points[manifold.count++] = {
                    true,
                    bestNormal,
                    std::max(-separation, 0.0f),
                    clipped[i] - refNormal * (0.5f * separation)
                };
            }
        }

        if (manifold.count == 0)
        {
            manifold.points[0] = {
                true,
                bestNormal,
                minOverlap,
                refCenter
            };
            manifold.count = 1;
        }

        sortManifoldByTangent(manifold);
        return manifold;
    }

    CollisionInfo detectBoxVsBoxSAT(
        const BoxProxy& boxA,
        const BoxProxy& boxB
    )
    {
        const ContactManifold manifold = detectBoxVsBoxSATManifold(boxA, boxB);
        if (manifold.count == 0)
        {
            return noCollision();
        }
        if (manifold.count == 1)
        {
            return manifold.points[0];
        }

        CollisionInfo combined = manifold.points[0];
        combined.penetration = std::max(
            manifold.points[0].penetration,
            manifold.points[1].penetration
        );
        combined.contactPoint =
            (manifold.points[0].contactPoint + manifold.points[1].contactPoint) * 0.5f;
        return combined;
    }
}

CollisionInfo CollisionDetector::getCircleCollisionInfo(
    const RigidBody& bodyA,
    const RigidBody& bodyB
)
{
    Vector2 positionA = bodyA.getPosition();
    Vector2 positionB = bodyB.getPosition();

    float radiusA = bodyA.getCollider().getRadius();
    float radiusB = bodyB.getCollider().getRadius();

    Vector2 difference = positionB - positionA;

    float distanceSquared = difference.squaredMagnitude();

    float combinedRadius = radiusA + radiusB;

    if (distanceSquared > combinedRadius * combinedRadius)
    {
        return {
            false,
            Vector2(0.0f, 0.0f),
            0.0f,
            Vector2(0.0f, 0.0f)
        };
    }

    float distance = difference.magnitude();

    Vector2 normal;

    if (distance > 0.0001f)
    {
        normal = difference / distance;
    }
    else
    {
        normal = Vector2(1.0f, 0.0f);
    }

    float penetration = combinedRadius - distance;

    Vector2 contactPointA =
        positionA + normal * radiusA;

    Vector2 contactPointB =
        positionB - normal * radiusB;

    Vector2 contactPoint =
        (contactPointA + contactPointB) * 0.5f;

    return {
        true,
        normal,
        penetration,
        contactPoint
    };
}

CollisionInfo CollisionDetector::getAABBCollisionInfo(
    const RigidBody& bodyA,
    const RigidBody& bodyB
)
{
    const Vector2 posA = bodyA.getPosition();
    const Vector2 posB = bodyB.getPosition();

    const AABBCollider& boxA = bodyA.getAABBCollider();
    const AABBCollider& boxB = bodyB.getAABBCollider();

    const Vector2 difference = posB - posA;

    const float overlapX =
        boxA.getHalfWidth() + boxB.getHalfWidth() - std::fabs(difference.x);
    if (overlapX < 0.0f)
    {
        return noCollision();
    }

    const float overlapY =
        boxA.getHalfHeight() + boxB.getHalfHeight() - std::fabs(difference.y);
    if (overlapY < 0.0f)
    {
        return noCollision();
    }

    const Vector2 minA = boxA.getMin(posA);
    const Vector2 maxA = boxA.getMax(posA);
    const Vector2 minB = boxB.getMin(posB);
    const Vector2 maxB = boxB.getMax(posB);

    const Vector2 overlapMin(
        std::max(minA.x, minB.x),
        std::max(minA.y, minB.y)
    );
    const Vector2 overlapMax(
        std::min(maxA.x, maxB.x),
        std::min(maxA.y, maxB.y)
    );
    const Vector2 contactPoint = (overlapMin + overlapMax) * 0.5f;

    Vector2 normal;
    float penetration = 0.0f;

    if (overlapX < overlapY)
    {
        penetration = overlapX;
        normal = difference.x >= 0.0f
            ? Vector2(1.0f, 0.0f)
            : Vector2(-1.0f, 0.0f);
    }
    else
    {
        penetration = overlapY;
        normal = difference.y >= 0.0f
            ? Vector2(0.0f, 1.0f)
            : Vector2(0.0f, -1.0f);
    }

    return {
        true,
        normal,
        penetration,
        contactPoint
    };
}

CollisionInfo CollisionDetector::getOBBCollisionInfo(
    const RigidBody& bodyA,
    const RigidBody& bodyB
)
{
    return detectBoxVsBoxSAT(makeBoxProxy(bodyA), makeBoxProxy(bodyB));
}

CollisionInfo CollisionDetector::getCircleAABBCollisionInfo(
    const RigidBody& circleBody,
    const RigidBody& aabbBody
)
{
    return detectCircleVsBox(circleBody, makeBoxProxy(aabbBody));
}

CollisionInfo CollisionDetector::getCircleOBBCollisionInfo(
    const RigidBody& circleBody,
    const RigidBody& obbBody
)
{
    return detectCircleVsBox(circleBody, makeBoxProxy(obbBody));
}

CollisionInfo CollisionDetector::getCollisionInfo(
    const RigidBody& bodyA,
    const RigidBody& bodyB
)
{
    const ColliderType typeA = bodyA.getColliderType();
    const ColliderType typeB = bodyB.getColliderType();

    if (typeA == ColliderType::Circle && typeB == ColliderType::Circle)
    {
        return getCircleCollisionInfo(bodyA, bodyB);
    }

    if (typeA == ColliderType::AABB && typeB == ColliderType::AABB)
    {
        return getAABBCollisionInfo(bodyA, bodyB);
    }

    if (typeA == ColliderType::Circle)
    {
        return detectCircleVsBox(bodyA, makeBoxProxy(bodyB));
    }

    if (typeB == ColliderType::Circle)
    {
        CollisionInfo info = detectCircleVsBox(bodyB, makeBoxProxy(bodyA));
        if (info.isColliding)
        {
            info.normal = info.normal * -1.0f;
        }
        return info;
    }

    // Remaining pairs: OBB-OBB, AABB-OBB, OBB-AABB
    return detectBoxVsBoxSAT(makeBoxProxy(bodyA), makeBoxProxy(bodyB));
}

ContactManifold CollisionDetector::getCollisionManifold(
    const RigidBody& bodyA,
    const RigidBody& bodyB
)
{
    const ColliderType typeA = bodyA.getColliderType();
    const ColliderType typeB = bodyB.getColliderType();

    if (typeA == ColliderType::Circle || typeB == ColliderType::Circle)
    {
        return makeSingleManifold(getCollisionInfo(bodyA, bodyB));
    }

    // Use 2-point SAT manifolds when either body is a rotating OBB;
    // keep fast 1-point center contact for pure non-rotating AABB-AABB.
    if (typeA == ColliderType::AABB && typeB == ColliderType::AABB)
    {
        return makeSingleManifold(getAABBCollisionInfo(bodyA, bodyB));
    }

    return detectBoxVsBoxSATManifold(makeBoxProxy(bodyA), makeBoxProxy(bodyB));
}

CollisionInfo CollisionDetector::getAABBPlaneCollisionInfo(
    const RigidBody& body,
    const PlaneCollider& plane
)
{
    return detectBoxVsPlane(makeBoxProxy(body), plane);
}

CollisionInfo CollisionDetector::getOBBPlaneCollisionInfo(
    const RigidBody& body,
    const PlaneCollider& plane
)
{
    return detectBoxVsPlane(makeBoxProxy(body), plane);
}

CollisionInfo CollisionDetector::getPlaneCollisionInfo(
    const RigidBody& body,
    const PlaneCollider& plane
)
{
    if (body.getColliderType() == ColliderType::Circle)
    {
        return getCirclePlaneCollisionInfo(body, plane);
    }

    return detectBoxVsPlane(makeBoxProxy(body), plane);
}

ContactManifold CollisionDetector::getPlaneCollisionManifold(
    const RigidBody& body,
    const PlaneCollider& plane
)
{
    if (body.getColliderType() == ColliderType::OBB)
    {
        return detectBoxVsPlaneManifold(makeBoxProxy(body), plane);
    }

    return makeSingleManifold(getPlaneCollisionInfo(body, plane));
}

bool CollisionDetector::checkCircleCollision(
    const RigidBody& bodyA,
    const RigidBody& bodyB
)
{
    return getCircleCollisionInfo(bodyA, bodyB).isColliding;
}

CollisionInfo CollisionDetector::getCirclePlaneCollisionInfo(
    const RigidBody& body,
    const PlaneCollider& plane
)
{
    Vector2 position = body.getPosition();

    float radius = body.getCollider().getRadius();

    Vector2 normal = plane.getNormal();

    float signedDistance =
        position.dot(normal) - plane.getDistance();

    if (signedDistance > radius)
    {
        return {
            false,
            Vector2(0.0f, 0.0f),
            0.0f,
            Vector2(0.0f, 0.0f)
        };
    }

    float penetration = radius - signedDistance;

    // Project the body centre onto the plane.
    Vector2 contactPoint =
        position - normal * signedDistance;

    return {
        true,
        normal,
        penetration,
        contactPoint
    };
}
