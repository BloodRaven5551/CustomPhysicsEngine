
#include "Collision/CollisionDetector.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <limits>
#include <vector>

namespace
{
    constexpr std::uint32_t makeFeatureId(
        std::uint8_t kind,
        std::uint8_t refIndex,
        std::uint8_t incIndex,
        std::uint8_t extra = 0
    )
    {
        return (static_cast<std::uint32_t>(kind) << 24U) |
               (static_cast<std::uint32_t>(refIndex) << 16U) |
               (static_cast<std::uint32_t>(incIndex) << 8U) |
               static_cast<std::uint32_t>(extra);
    }

    struct ClippedPoint
    {
        Vector2 position;
        std::uint8_t featureCode = 0;
    };

    CollisionInfo noCollision()
    {
        return {
            false,
            Vector2(0.0f, 0.0f),
            0.0f,
            Vector2(0.0f, 0.0f),
            0U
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
                closestPoint,
                makeFeatureId(1U, 0U, 0U)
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
                    box.axisY * localY,
                makeFeatureId(1U, signX > 0.0f ? 1U : 2U, 0U)
            };
        }

        const float signY = localY >= 0.0f ? 1.0f : -1.0f;
        return {
            true,
            box.axisY * (-signY),
            radius + penY,
            box.center + box.axisX * localX +
                box.axisY * (signY * box.halfExtents.y),
            makeFeatureId(1U, signY > 0.0f ? 3U : 4U, 0U)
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
            contactPoint,
            makeFeatureId(2U, 255U, 0U)
        };
    }

    void ensureDistinctManifoldFeatureIds(ContactManifold& manifold)
    {
        for (int i = 1; i < manifold.count; ++i)
        {
            bool duplicate = true;
            while (duplicate)
            {
                duplicate = false;
                for (int j = 0; j < i; ++j)
                {
                    if (manifold.points[i].featureId == manifold.points[j].featureId)
                    {
                        manifold.points[i].featureId ^= 0x9e3779b1U;
                        duplicate = true;
                        break;
                    }
                }
            }
        }
    }

    void sortManifoldByTangent(ContactManifold& manifold)
    {
        ensureDistinctManifoldFeatureIds(manifold);

        if (manifold.count <= 1)
        {
            return;
        }

        const Vector2 n = manifold.points[0].normal;
        const Vector2 tangent(-n.y, n.x);

        std::sort(
            manifold.points.begin(),
            manifold.points.begin() + manifold.count,
            [&tangent](const CollisionInfo& a, const CollisionInfo& b)
            {
                return a.contactPoint.dot(tangent) < b.contactPoint.dot(tangent);
            }
        );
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

    struct FaceEdge
    {
        Vector2 v0;
        Vector2 v1;
        std::uint8_t faceIndex = 0;
        std::uint8_t vId0 = 0;
        std::uint8_t vId1 = 1;
    };

    FaceEdge buildFaceEdge(
        const BoxProxy& box,
        const Vector2& outwardNormal
    )
    {
        if (std::fabs(outwardNormal.dot(box.axisX)) >
            std::fabs(outwardNormal.dot(box.axisY)))
        {
            const bool positive = outwardNormal.dot(box.axisX) >= 0.0f;
            const float sign = positive ? 1.0f : -1.0f;
            const Vector2 faceCenter =
                box.center + box.axisX * (sign * box.halfExtents.x);
            const Vector2 halfEdge = box.axisY * box.halfExtents.y;
            return {
                faceCenter - halfEdge,
                faceCenter + halfEdge,
                positive ? std::uint8_t{ 0 } : std::uint8_t{ 1 },
                positive ? std::uint8_t{ 1 } : std::uint8_t{ 0 },
                positive ? std::uint8_t{ 2 } : std::uint8_t{ 3 }
            };
        }

        const bool positive = outwardNormal.dot(box.axisY) >= 0.0f;
        const float sign = positive ? 1.0f : -1.0f;
        const Vector2 faceCenter =
            box.center + box.axisY * (sign * box.halfExtents.y);
        const Vector2 halfEdge = box.axisX * box.halfExtents.x;
        return {
            faceCenter - halfEdge,
            faceCenter + halfEdge,
            positive ? std::uint8_t{ 2 } : std::uint8_t{ 3 },
            positive ? std::uint8_t{ 3 } : std::uint8_t{ 0 },
            positive ? std::uint8_t{ 2 } : std::uint8_t{ 1 }
        };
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

        const FaceEdge incEdge = buildFaceEdge(box, incidentNormal);

        ContactManifold manifold;
        const std::array<std::pair<Vector2, std::uint8_t>, 2> endpoints{
            std::make_pair(incEdge.v0, incEdge.vId0),
            std::make_pair(incEdge.v1, incEdge.vId1)
        };

        for (const auto& [vertex, vertexId] : endpoints)
        {
            const float sd = vertex.dot(normal) - plane.getDistance();
            if (sd <= 1e-5f)
            {
                manifold.points[manifold.count++] = {
                    true,
                    normal,
                    std::max(-sd, 0.0f),
                    vertex - normal * sd,
                    makeFeatureId(2U, incEdge.faceIndex, vertexId)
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

    std::array<ClippedPoint, 2> clipSegmentToHalfSpace(
        const ClippedPoint& p0,
        const ClippedPoint& p1,
        const Vector2& planeNormal,
        float planeOffset,
        std::uint8_t clipFeatureCode,
        int& outCount
    )
    {
        std::array<ClippedPoint, 2> clipped{};
        outCount = 0;

        const float d0 = p0.position.dot(planeNormal) - planeOffset;
        const float d1 = p1.position.dot(planeNormal) - planeOffset;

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
            clipped[outCount++] = {
                p0.position + (p1.position - p0.position) * t,
                clipFeatureCode
            };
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

        const FaceEdge refEdge = buildFaceEdge(refBox, refNormal);

        const Vector2 refEdgeDir = (refEdge.v1 - refEdge.v0).normalized();
        const Vector2 refCenter = (refEdge.v0 + refEdge.v1) * 0.5f;
        const float refHalfLen = (refEdge.v1 - refEdge.v0).magnitude() * 0.5f;

        const FaceEdge incEdge = buildFaceEdge(incBox, refNormal * -1.0f);

        int count = 0;
        auto clipped = clipSegmentToHalfSpace(
            ClippedPoint{ incEdge.v0, incEdge.vId0 },
            ClippedPoint{ incEdge.v1, incEdge.vId1 },
            refEdgeDir,
            refCenter.dot(refEdgeDir) - refHalfLen,
            0x80U,
            count
        );

        ContactManifold manifold;
        const std::uint8_t axisOwnerKey = static_cast<std::uint8_t>(
            (bestAxisIndex << 1) | (aIsReference ? 1 : 0)
        );

        if (count < 2)
        {
            manifold.points[0] = {
                true,
                bestNormal,
                minOverlap,
                count == 1 ? clipped[0].position : refCenter,
                makeFeatureId(
                    4U,
                    axisOwnerKey,
                    refEdge.faceIndex,
                    count == 1 ? clipped[0].featureCode : 0xFFU
                )
            };
            manifold.count = 1;
            return manifold;
        }

        clipped = clipSegmentToHalfSpace(
            clipped[0],
            clipped[1],
            refEdgeDir * -1.0f,
            -(refCenter.dot(refEdgeDir) + refHalfLen),
            0x81U,
            count
        );

        const float refFaceOffset = refCenter.dot(refNormal);

        for (int i = 0; i < count; ++i)
        {
            const float separation =
                clipped[i].position.dot(refNormal) - refFaceOffset;
            if (separation <= 1e-4f)
            {
                manifold.points[manifold.count++] = {
                    true,
                    bestNormal,
                    std::max(-separation, 0.0f),
                    clipped[i].position - refNormal * (0.5f * separation),
                    makeFeatureId(
                        4U,
                        axisOwnerKey,
                        refEdge.faceIndex,
                        clipped[i].featureCode
                    )
                };
            }
        }

        if (manifold.count == 0)
        {
            manifold.points[0] = {
                true,
                bestNormal,
                minOverlap,
                refCenter,
                makeFeatureId(4U, axisOwnerKey, refEdge.faceIndex, 0xFFU)
            };
            manifold.count = 1;
        }

        sortManifoldByTangent(manifold);
        return manifold;
    }

    CollisionInfo combineManifoldToSingle(const ContactManifold& manifold)
    {
        if (manifold.count == 0)
        {
            return noCollision();
        }
        if (manifold.count == 1)
        {
            return manifold.points[0];
        }

        CollisionInfo combined = manifold.points[0];
        Vector2 sumPoint = manifold.points[0].contactPoint;
        for (int i = 1; i < manifold.count; ++i)
        {
            combined.penetration = std::max(
                combined.penetration,
                manifold.points[i].penetration
            );
            sumPoint += manifold.points[i].contactPoint;
        }
        combined.contactPoint =
            sumPoint / static_cast<float>(manifold.count);
        return combined;
    }

    RigidBody makeCompoundChildProxy(
        const CompoundCollider& compound,
        std::size_t index,
        const Vector2& parentPos,
        float parentRot
    )
    {
        const CompoundChildShape& child = compound.getChildren()[index];
        Vector2 cPos;
        float cRot = 0.0f;
        compound.getChildWorldPose(index, parentPos, parentRot, cPos, cRot);

        switch (child.type)
        {
        case CompoundChildShape::Type::OBB:
            return RigidBody(0.0f, cPos, child.obb, cRot);
        case CompoundChildShape::Type::Polygon:
            return RigidBody(0.0f, cPos, child.polygon, cRot);
        case CompoundChildShape::Type::Capsule:
            return RigidBody(0.0f, cPos, child.capsule, cRot);
        case CompoundChildShape::Type::Circle:
        default:
        {
            RigidBody b(0.0f, cPos, child.circle.getRadius());
            b.setRotation(cRot);
            return b;
        }
        }
    }

    void appendCompoundPoint(
        ContactManifold& manifold,
        CollisionInfo point,
        std::size_t childIdxA,
        std::size_t childIdxB
    )
    {
        point.featureId ^=
            static_cast<std::uint32_t>((childIdxA + 1U) * 0x9e3779b1U) ^
            static_cast<std::uint32_t>((childIdxB + 1U) * 0x85ebca77U);

        if (manifold.count < ContactManifold::kMaxPoints)
        {
            manifold.points[manifold.count++] = point;
            return;
        }

        int shallowest = 0;
        for (int i = 1; i < manifold.count; ++i)
        {
            if (manifold.points[i].penetration < manifold.points[shallowest].penetration)
            {
                shallowest = i;
            }
        }
        if (point.penetration > manifold.points[shallowest].penetration)
        {
            manifold.points[shallowest] = point;
        }
    }

    CollisionInfo detectBoxVsBoxSAT(
        const BoxProxy& boxA,
        const BoxProxy& boxB
    )
    {
        return combineManifoldToSingle(detectBoxVsBoxSATManifold(boxA, boxB));
    }

    struct PolyProxy
    {
        std::vector<Vector2> vertices;
        std::vector<Vector2> normals;
    };

    PolyProxy makePolyProxy(const RigidBody& body)
    {
        if (body.getColliderType() == ColliderType::Polygon)
        {
            const PolygonCollider& polygon = body.getPolygonCollider();
            return PolyProxy{
                polygon.getWorldVertices(body.getPosition(), body.getRotation()),
                polygon.getWorldNormals(body.getRotation())
            };
        }

        const BoxProxy box = makeBoxProxy(body);
        const Vector2 ex = box.axisX * box.halfExtents.x;
        const Vector2 ey = box.axisY * box.halfExtents.y;

        return PolyProxy{
            {
                box.center - ex - ey,
                box.center + ex - ey,
                box.center + ex + ey,
                box.center - ex + ey
            },
            {
                box.axisY * -1.0f,
                box.axisX,
                box.axisY,
                box.axisX * -1.0f
            }
        };
    }

    CollisionInfo detectCircleVsPoly(
        const RigidBody& circleBody,
        const PolyProxy& poly
    )
    {
        const Vector2 circlePos = circleBody.getPosition();
        const float radius = circleBody.getCollider().getRadius();
        const std::size_t count = poly.vertices.size();

        float maxSeparation = -std::numeric_limits<float>::max();
        std::size_t bestEdge = 0;

        for (std::size_t i = 0; i < count; ++i)
        {
            const float separation =
                (circlePos - poly.vertices[i]).dot(poly.normals[i]);

            if (separation > radius)
            {
                return noCollision();
            }

            if (separation > maxSeparation)
            {
                maxSeparation = separation;
                bestEdge = i;
            }
        }

        // Circle center is inside the polygon; push out along shallowest edge.
        if (maxSeparation <= 0.0f)
        {
            const Vector2 outwardNormal = poly.normals[bestEdge];
            const Vector2 contactPoint =
                circlePos - outwardNormal * maxSeparation;

            return {
                true,
                outwardNormal * -1.0f,
                radius - maxSeparation,
                contactPoint,
                makeFeatureId(1U, static_cast<std::uint8_t>(bestEdge), 0U)
            };
        }

        // Circle center is outside; find exact closest point across all edges.
        Vector2 closestPoint = poly.vertices[0];
        std::size_t closestEdge = 0;
        float minDistSq = std::numeric_limits<float>::max();

        for (std::size_t i = 0; i < count; ++i)
        {
            const Vector2& edgeStart = poly.vertices[i];
            const Vector2& edgeEnd = poly.vertices[(i + 1) % count];
            const Vector2 edge = edgeEnd - edgeStart;
            const float edgeLenSq = edge.squaredMagnitude();

            float t = 0.0f;
            if (edgeLenSq > 1e-8f)
            {
                t = std::clamp(
                    (circlePos - edgeStart).dot(edge) / edgeLenSq,
                    0.0f,
                    1.0f
                );
            }

            const Vector2 candidate = edgeStart + edge * t;
            const float distSq = (circlePos - candidate).squaredMagnitude();
            if (distSq < minDistSq)
            {
                minDistSq = distSq;
                closestPoint = candidate;
                closestEdge = i;
            }
        }

        if (minDistSq > radius * radius)
        {
            return noCollision();
        }

        if (minDistSq > 1e-8f)
        {
            const float distance = std::sqrt(minDistSq);
            return {
                true,
                (closestPoint - circlePos) / distance,
                radius - distance,
                closestPoint,
                makeFeatureId(1U, static_cast<std::uint8_t>(closestEdge), 1U)
            };
        }

        return {
            true,
            poly.normals[bestEdge] * -1.0f,
            radius,
            closestPoint,
            makeFeatureId(1U, static_cast<std::uint8_t>(bestEdge), 2U)
        };
    }

    CollisionInfo detectPolyVsPlane(
        const PolyProxy& poly,
        const PlaneCollider& plane
    )
    {
        const Vector2 normal = plane.getNormal();
        float minSignedDistance = std::numeric_limits<float>::max();
        std::size_t deepestIdx = 0;

        for (std::size_t i = 0; i < poly.vertices.size(); ++i)
        {
            const float sd = poly.vertices[i].dot(normal) - plane.getDistance();
            if (sd < minSignedDistance)
            {
                minSignedDistance = sd;
                deepestIdx = i;
            }
        }

        if (minSignedDistance > 0.0f)
        {
            return noCollision();
        }

        return {
            true,
            normal,
            -minSignedDistance,
            poly.vertices[deepestIdx] - normal * minSignedDistance,
            makeFeatureId(3U, static_cast<std::uint8_t>(deepestIdx), 0U)
        };
    }

    ContactManifold detectPolyVsPlaneManifold(
        const PolyProxy& poly,
        const PlaneCollider& plane
    )
    {
        const Vector2 normal = plane.getNormal();
        const Vector2 tangent(-normal.y, normal.x);

        float minSignedDistance = std::numeric_limits<float>::max();
        for (const Vector2& vertex : poly.vertices)
        {
            minSignedDistance = std::min(
                minSignedDistance,
                vertex.dot(normal) - plane.getDistance()
            );
        }

        if (minSignedDistance > 0.0f)
        {
            return {};
        }

        std::vector<CollisionInfo> candidates;
        for (std::size_t i = 0; i < poly.vertices.size(); ++i)
        {
            const Vector2& vertex = poly.vertices[i];
            const float sd = vertex.dot(normal) - plane.getDistance();
            if (sd <= 1e-5f)
            {
                candidates.push_back({
                    true,
                    normal,
                    std::max(-sd, 0.0f),
                    vertex - normal * sd,
                    makeFeatureId(3U, static_cast<std::uint8_t>(i), 0U)
                });
            }
        }

        if (candidates.empty())
        {
            return makeSingleManifold(detectPolyVsPlane(poly, plane));
        }

        ContactManifold manifold;
        if (candidates.size() <= 2)
        {
            for (const CollisionInfo& point : candidates)
            {
                manifold.points[manifold.count++] = point;
            }
        }
        else
        {
            auto minIt = candidates.begin();
            auto maxIt = candidates.begin();
            float minProj = candidates[0].contactPoint.dot(tangent);
            float maxProj = minProj;

            for (auto it = candidates.begin() + 1; it != candidates.end(); ++it)
            {
                const float proj = it->contactPoint.dot(tangent);
                if (proj < minProj)
                {
                    minProj = proj;
                    minIt = it;
                }
                if (proj > maxProj)
                {
                    maxProj = proj;
                    maxIt = it;
                }
            }

            manifold.points[manifold.count++] = *minIt;
            if (maxIt != minIt)
            {
                manifold.points[manifold.count++] = *maxIt;
            }
        }

        sortManifoldByTangent(manifold);
        return manifold;
    }

    bool findMaxFaceSeparation(
        const PolyProxy& refPoly,
        const PolyProxy& incPoly,
        std::size_t& outBestEdge,
        float& outMaxSeparation
    )
    {
        float bestSep = -std::numeric_limits<float>::max();
        std::size_t bestIndex = 0;

        for (std::size_t i = 0; i < refPoly.vertices.size(); ++i)
        {
            const Vector2& edgeStart = refPoly.vertices[i];
            const Vector2& edgeNormal = refPoly.normals[i];

            float minVertexSep = std::numeric_limits<float>::max();
            for (const Vector2& incVertex : incPoly.vertices)
            {
                minVertexSep = std::min(
                    minVertexSep,
                    (incVertex - edgeStart).dot(edgeNormal)
                );
            }

            if (minVertexSep > 0.0f)
            {
                return false;
            }

            if (minVertexSep > bestSep)
            {
                bestSep = minVertexSep;
                bestIndex = i;
            }
        }

        outBestEdge = bestIndex;
        outMaxSeparation = bestSep;
        return true;
    }

    ContactManifold detectPolyVsPolySATManifold(
        const PolyProxy& polyA,
        const PolyProxy& polyB
    )
    {
        std::size_t edgeA = 0;
        float maxSepA = 0.0f;
        if (!findMaxFaceSeparation(polyA, polyB, edgeA, maxSepA))
        {
            return {};
        }

        std::size_t edgeB = 0;
        float maxSepB = 0.0f;
        if (!findMaxFaceSeparation(polyB, polyA, edgeB, maxSepB))
        {
            return {};
        }

        const float penA = -maxSepA;
        const float penB = -maxSepB;

        // Slight relative bias stabilizes the reference edge between near-ties.
        const bool aIsReference = !(penB < penA * 0.999f - 1e-5f);

        const PolyProxy& refPoly = aIsReference ? polyA : polyB;
        const PolyProxy& incPoly = aIsReference ? polyB : polyA;
        const std::size_t refEdge = aIsReference ? edgeA : edgeB;

        const Vector2 refNormal = refPoly.normals[refEdge];
        const Vector2 bestNormal = aIsReference ? refNormal : refNormal * -1.0f;

        const Vector2& refV0 = refPoly.vertices[refEdge];
        const Vector2& refV1 =
            refPoly.vertices[(refEdge + 1) % refPoly.vertices.size()];
        const Vector2 refEdgeDir = (refV1 - refV0).normalized();

        // Find the incident face whose outward normal opposes refNormal most.
        std::size_t incEdge = 0;
        float minDot = std::numeric_limits<float>::max();
        for (std::size_t i = 0; i < incPoly.normals.size(); ++i)
        {
            const float alignment = incPoly.normals[i].dot(refNormal);
            if (alignment < minDot)
            {
                minDot = alignment;
                incEdge = i;
            }
        }

        const std::size_t incVertCount = incPoly.vertices.size();
        const std::size_t incV1Idx = (incEdge + 1) % incVertCount;
        const Vector2& incV0 = incPoly.vertices[incEdge];
        const Vector2& incV1 = incPoly.vertices[incV1Idx];

        int count = 0;
        auto clipped = clipSegmentToHalfSpace(
            ClippedPoint{ incV0, static_cast<std::uint8_t>(incEdge) },
            ClippedPoint{ incV1, static_cast<std::uint8_t>(incV1Idx) },
            refEdgeDir,
            refV0.dot(refEdgeDir),
            0x80U,
            count
        );

        ContactManifold manifold;
        const Vector2 refCenter = (refV0 + refV1) * 0.5f;
        const float minOverlap = aIsReference ? penA : penB;
        const std::uint8_t ownerFlag = aIsReference ? std::uint8_t{ 1 } : std::uint8_t{ 0 };

        if (count < 2)
        {
            manifold.points[0] = {
                true,
                bestNormal,
                minOverlap,
                count == 1 ? clipped[0].position : refCenter,
                makeFeatureId(
                    5U,
                    ownerFlag,
                    static_cast<std::uint8_t>(refEdge),
                    count == 1 ? clipped[0].featureCode : 0xFFU
                )
            };
            manifold.count = 1;
            return manifold;
        }

        clipped = clipSegmentToHalfSpace(
            clipped[0],
            clipped[1],
            refEdgeDir * -1.0f,
            -refV1.dot(refEdgeDir),
            0x81U,
            count
        );

        const float refFaceOffset = refV0.dot(refNormal);

        for (int i = 0; i < count; ++i)
        {
            const float separation =
                clipped[i].position.dot(refNormal) - refFaceOffset;
            if (separation <= 1e-4f)
            {
                manifold.points[manifold.count++] = {
                    true,
                    bestNormal,
                    std::max(-separation, 0.0f),
                    clipped[i].position - refNormal * (0.5f * separation),
                    makeFeatureId(
                        5U,
                        ownerFlag,
                        static_cast<std::uint8_t>(refEdge),
                        clipped[i].featureCode
                    )
                };
            }
        }

        if (manifold.count == 0)
        {
            manifold.points[0] = {
                true,
                bestNormal,
                minOverlap,
                refCenter,
                makeFeatureId(5U, ownerFlag, static_cast<std::uint8_t>(refEdge), 0xFFU)
            };
            manifold.count = 1;
        }

        sortManifoldByTangent(manifold);
        return manifold;
    }

    CollisionInfo detectPolyVsPolySAT(
        const PolyProxy& polyA,
        const PolyProxy& polyB
    )
    {
        return combineManifoldToSingle(detectPolyVsPolySATManifold(polyA, polyB));
    }

    Vector2 closestPointOnSegment(
        const Vector2& point,
        const Vector2& segA,
        const Vector2& segB
    )
    {
        const Vector2 edge = segB - segA;
        const float edgeLenSq = edge.squaredMagnitude();
        if (edgeLenSq <= 1e-8f)
        {
            return segA;
        }

        const float t = std::clamp((point - segA).dot(edge) / edgeLenSq, 0.0f, 1.0f);
        return segA + edge * t;
    }

    void closestPointsBetweenSegments(
        const Vector2& p1,
        const Vector2& q1,
        const Vector2& p2,
        const Vector2& q2,
        Vector2& outC1,
        Vector2& outC2
    )
    {
        const Vector2 d1 = q1 - p1;
        const Vector2 d2 = q2 - p2;
        const Vector2 r = p1 - p2;
        const float a = d1.dot(d1);
        const float e = d2.dot(d2);
        const float f = d2.dot(r);

        float s = 0.0f;
        float t = 0.0f;

        if (a <= 1e-8f && e <= 1e-8f)
        {
            outC1 = p1;
            outC2 = p2;
            return;
        }

        if (a <= 1e-8f)
        {
            t = std::clamp(f / e, 0.0f, 1.0f);
        }
        else
        {
            const float c = d1.dot(r);
            if (e <= 1e-8f)
            {
                s = std::clamp(-c / a, 0.0f, 1.0f);
            }
            else
            {
                const float b = d1.dot(d2);
                const float denom = a * e - b * b;
                if (denom > 1e-8f * a * e)
                {
                    s = std::clamp((b * f - c * e) / denom, 0.0f, 1.0f);
                }
                else
                {
                    s = 0.0f;
                }

                t = (b * s + f) / e;
                if (t < 0.0f)
                {
                    t = 0.0f;
                    s = std::clamp(-c / a, 0.0f, 1.0f);
                }
                else if (t > 1.0f)
                {
                    t = 1.0f;
                    s = std::clamp((b - c) / a, 0.0f, 1.0f);
                }
            }
        }

        outC1 = p1 + d1 * s;
        outC2 = p2 + d2 * t;
    }

    bool isPointInsidePoly(const Vector2& point, const PolyProxy& poly)
    {
        for (std::size_t i = 0; i < poly.vertices.size(); ++i)
        {
            if ((point - poly.vertices[i]).dot(poly.normals[i]) > 0.0f)
            {
                return false;
            }
        }
        return true;
    }

    ContactManifold invertManifoldNormals(ContactManifold manifold)
    {
        for (int i = 0; i < manifold.count; ++i)
        {
            manifold.points[i].normal = manifold.points[i].normal * -1.0f;
        }
        return manifold;
    }

    ContactManifold detectCapsuleVsPlaneManifold(
        const RigidBody& body,
        const PlaneCollider& plane
    )
    {
        const CapsuleCollider& capsule = body.getCapsuleCollider();
        Vector2 p0;
        Vector2 p1;
        capsule.getWorldEndpoints(body.getPosition(), body.getRotation(), p0, p1);

        const float radius = capsule.getRadius();
        const Vector2 normal = plane.getNormal();
        const float sd0 = p0.dot(normal) - plane.getDistance();
        const float sd1 = p1.dot(normal) - plane.getDistance();

        if (std::min(sd0, sd1) > radius)
        {
            return {};
        }

        ContactManifold manifold;
        if (sd0 <= radius + 1e-5f)
        {
            manifold.points[manifold.count++] = {
                true,
                normal,
                std::max(radius - sd0, 0.0f),
                p0 - normal * sd0,
                makeFeatureId(6U, 0U, 0U)
            };
        }
        if (sd1 <= radius + 1e-5f && (p1 - p0).squaredMagnitude() > 1e-8f)
        {
            manifold.points[manifold.count++] = {
                true,
                normal,
                std::max(radius - sd1, 0.0f),
                p1 - normal * sd1,
                makeFeatureId(6U, 1U, 0U)
            };
        }

        sortManifoldByTangent(manifold);
        return manifold;
    }

    ContactManifold detectCapsuleVsCapsuleManifold(
        const RigidBody& bodyA,
        const RigidBody& bodyB
    )
    {
        const CapsuleCollider& capA = bodyA.getCapsuleCollider();
        const CapsuleCollider& capB = bodyB.getCapsuleCollider();

        Vector2 a0;
        Vector2 a1;
        capA.getWorldEndpoints(bodyA.getPosition(), bodyA.getRotation(), a0, a1);

        Vector2 b0;
        Vector2 b1;
        capB.getWorldEndpoints(bodyB.getPosition(), bodyB.getRotation(), b0, b1);

        Vector2 qA;
        Vector2 qB;
        closestPointsBetweenSegments(a0, a1, b0, b1, qA, qB);

        const float rA = capA.getRadius();
        const float rB = capB.getRadius();
        const float combinedRadius = rA + rB;

        const Vector2 diff = qB - qA;
        const float distSq = diff.squaredMagnitude();
        if (distSq > combinedRadius * combinedRadius)
        {
            return {};
        }

        Vector2 normal(0.0f, 1.0f);
        if (distSq > 1e-8f)
        {
            normal = diff / std::sqrt(distSq);
        }
        else
        {
            const Vector2 axisA = CapsuleCollider::getAxis(bodyA.getRotation());
            normal = Vector2(-axisA.y, axisA.x);
            const Vector2 centerDiff = bodyB.getPosition() - bodyA.getPosition();
            if (centerDiff.dot(normal) < 0.0f)
            {
                normal = normal * -1.0f;
            }
        }

        const Vector2 dirA = a1 - a0;
        const Vector2 dirB = b1 - b0;
        const float lenA = dirA.magnitude();
        const float lenB = dirB.magnitude();

        if (lenA > 1e-4f && lenB > 1e-4f && distSq > 1e-8f)
        {
            const Vector2 uA = dirA / lenA;
            const Vector2 uB = dirB / lenB;
            if (std::fabs(uA.dot(uB)) > 0.995f)
            {
                const Vector2 tangent(-normal.y, normal.x);
                const float projA0 = a0.dot(tangent);
                const float projA1 = a1.dot(tangent);
                const float projB0 = b0.dot(tangent);
                const float projB1 = b1.dot(tangent);

                const float minA = std::min(projA0, projA1);
                const float maxA = std::max(projA0, projA1);
                const float minB = std::min(projB0, projB1);
                const float maxB = std::max(projB0, projB1);

                const float overlapMin = std::max(minA, minB);
                const float overlapMax = std::min(maxA, maxB);

                if (overlapMax - overlapMin > 1e-3f)
                {
                    ContactManifold manifold;
                    const std::array<float, 2> targets{ overlapMin, overlapMax };

                    for (std::size_t idx = 0; idx < targets.size(); ++idx)
                    {
                        const float targetProj = targets[idx];
                        const float denomA = projA1 - projA0;
                        const float denomB = projB1 - projB0;
                        const float tA = std::fabs(denomA) > 1e-6f
                            ? std::clamp((targetProj - projA0) / denomA, 0.0f, 1.0f)
                            : 0.5f;
                        const float tB = std::fabs(denomB) > 1e-6f
                            ? std::clamp((targetProj - projB0) / denomB, 0.0f, 1.0f)
                            : 0.5f;

                        const Vector2 ptA = a0 + dirA * tA;
                        const Vector2 ptB = b0 + dirB * tB;
                        const float sep = (ptB - ptA).dot(normal);
                        if (sep <= combinedRadius + 1e-4f)
                        {
                            manifold.points[manifold.count++] = {
                                true,
                                normal,
                                std::max(combinedRadius - sep, 0.0f),
                                (ptA + normal * rA + ptB - normal * rB) * 0.5f,
                                makeFeatureId(7U, 1U, static_cast<std::uint8_t>(idx))
                            };
                        }
                    }

                    if (manifold.count > 0)
                    {
                        sortManifoldByTangent(manifold);
                        return manifold;
                    }
                }
            }
        }

        const float dist = std::sqrt(distSq);
        return makeSingleManifold({
            true,
            normal,
            combinedRadius - dist,
            (qA + normal * rA + qB - normal * rB) * 0.5f,
            makeFeatureId(7U, 0U, 0U)
        });
    }

    ContactManifold detectCapsuleVsPolyManifold(
        const RigidBody& capsuleBody,
        const PolyProxy& poly
    )
    {
        const CapsuleCollider& capsule = capsuleBody.getCapsuleCollider();
        Vector2 p0;
        Vector2 p1;
        capsule.getWorldEndpoints(
            capsuleBody.getPosition(),
            capsuleBody.getRotation(),
            p0,
            p1
        );

        const float radius = capsule.getRadius();
        const std::size_t edgeCount = poly.vertices.size();

        Vector2 bestSegPt = p0;
        Vector2 bestPolyPt = poly.vertices[0];
        float minDistSq = std::numeric_limits<float>::max();

        for (std::size_t i = 0; i < edgeCount; ++i)
        {
            const Vector2& v0 = poly.vertices[i];
            const Vector2& v1 = poly.vertices[(i + 1) % edgeCount];
            Vector2 cSeg;
            Vector2 cEdge;
            closestPointsBetweenSegments(p0, p1, v0, v1, cSeg, cEdge);

            const float distSq = (cEdge - cSeg).squaredMagnitude();
            if (distSq < minDistSq)
            {
                minDistSq = distSq;
                bestSegPt = cSeg;
                bestPolyPt = cEdge;
            }
        }

        const bool coreInsideOrCrossing =
            minDistSq <= 1e-8f ||
            isPointInsidePoly(p0, poly) ||
            isPointInsidePoly(p1, poly);

        if (!coreInsideOrCrossing)
        {
            if (minDistSq > radius * radius)
            {
                return {};
            }

            const float dist = std::sqrt(minDistSq);
            const Vector2 normal = (bestPolyPt - bestSegPt) / dist;

            // If the capsule lies parallel to a polygon edge, clip to build a 2-point manifold.
            std::size_t alignedEdge = 0;
            float maxOppose = -std::numeric_limits<float>::max();
            for (std::size_t i = 0; i < edgeCount; ++i)
            {
                const float oppose = poly.normals[i].dot(normal * -1.0f);
                if (oppose > maxOppose)
                {
                    maxOppose = oppose;
                    alignedEdge = i;
                }
            }

            if (capsule.getHalfLength() > 1e-4f && maxOppose > 0.995f)
            {
                const Vector2& refV0 = poly.vertices[alignedEdge];
                const Vector2& refV1 = poly.vertices[(alignedEdge + 1) % edgeCount];
                const Vector2& refNormal = poly.normals[alignedEdge];
                const Vector2 refEdgeDir = (refV1 - refV0).normalized();

                int count = 0;
                auto clipped = clipSegmentToHalfSpace(
                    ClippedPoint{ p0, 0U },
                    ClippedPoint{ p1, 1U },
                    refEdgeDir,
                    refV0.dot(refEdgeDir),
                    0x80U,
                    count
                );

                if (count == 2)
                {
                    clipped = clipSegmentToHalfSpace(
                        clipped[0],
                        clipped[1],
                        refEdgeDir * -1.0f,
                        -refV1.dot(refEdgeDir),
                        0x81U,
                        count
                    );

                    ContactManifold manifold;
                    for (int i = 0; i < count; ++i)
                    {
                        const float d = (clipped[i].position - refV0).dot(refNormal);
                        if (d <= radius + 1e-4f)
                        {
                            const Vector2 facePt = clipped[i].position - refNormal * d;
                            const Vector2 capPt = clipped[i].position - refNormal * radius;
                            manifold.points[manifold.count++] = {
                                true,
                                normal,
                                std::max(radius - d, 0.0f),
                                (facePt + capPt) * 0.5f,
                                makeFeatureId(
                                    8U,
                                    1U,
                                    static_cast<std::uint8_t>(alignedEdge),
                                    clipped[i].featureCode
                                )
                            };
                        }
                    }

                    if (manifold.count > 0)
                    {
                        sortManifoldByTangent(manifold);
                        return manifold;
                    }
                }
            }

            return makeSingleManifold({
                true,
                normal,
                radius - dist,
                (bestSegPt + normal * radius + bestPolyPt) * 0.5f,
                makeFeatureId(8U, 0U, 0U)
            });
        }

        // Deep overlap fallback: SAT between polygon faces and capsule spine normal.
        float bestSep = -std::numeric_limits<float>::max();
        Vector2 bestNormal(0.0f, 1.0f);

        for (std::size_t i = 0; i < edgeCount; ++i)
        {
            const Vector2& edgeStart = poly.vertices[i];
            const Vector2& edgeNormal = poly.normals[i];
            const float minEndpointDist = std::min(
                (p0 - edgeStart).dot(edgeNormal),
                (p1 - edgeStart).dot(edgeNormal)
            );
            const float sep = minEndpointDist - radius;
            if (sep > 0.0f)
            {
                return {};
            }

            if (sep > bestSep)
            {
                bestSep = sep;
                bestNormal = edgeNormal * -1.0f;
            }
        }

        const Vector2 capAxis = CapsuleCollider::getAxis(capsuleBody.getRotation());
        const Vector2 capPerp(-capAxis.y, capAxis.x);

        for (float sign : { 1.0f, -1.0f })
        {
            const Vector2 testNormal = capPerp * sign;
            float minVertexProj = std::numeric_limits<float>::max();
            for (const Vector2& v : poly.vertices)
            {
                minVertexProj = std::min(minVertexProj, (v - p0).dot(testNormal));
            }

            const float sep = minVertexProj - radius;
            if (sep > 0.0f)
            {
                return {};
            }

            if (sep > bestSep)
            {
                bestSep = sep;
                bestNormal = testNormal;
            }
        }

        const Vector2 deepPt =
            p0.dot(bestNormal) >= p1.dot(bestNormal) ? p0 : p1;
        const float pen = -bestSep;

        return makeSingleManifold({
            true,
            bestNormal,
            pen,
            deepPt + bestNormal * (radius - 0.5f * pen),
            makeFeatureId(8U, 2U, 0U)
        });
    }

    CollisionInfo detectCapsuleVsPoly(
        const RigidBody& capsuleBody,
        const PolyProxy& poly
    )
    {
        return combineManifoldToSingle(detectCapsuleVsPolyManifold(capsuleBody, poly));
    }

    Vector2 transformChainPoint(
        const Vector2& localPt,
        const Vector2& pos,
        float rot
    )
    {
        if (std::fabs(rot) <= 1e-7f)
        {
            return pos + localPt;
        }
        const float c = std::cos(rot);
        const float s = std::sin(rot);
        return Vector2(
            pos.x + localPt.x * c - localPt.y * s,
            pos.y + localPt.x * s + localPt.y * c
        );
    }

    Vector2 chainEdgeFrontNormal(const Vector2& a, const Vector2& b)
    {
        const Vector2 edge = b - a;
        const float len = edge.magnitude();
        if (len <= 1e-8f)
        {
            return Vector2(0.0f, -1.0f);
        }
        return Vector2(edge.y / len, -edge.x / len);
    }

    Vector2 clampToNormalArc(
        const Vector2& n0,
        const Vector2& n1,
        const Vector2& dir
    )
    {
        // Order n0 -> n1 along counter-clockwise shortest arc (nLow.cross(nHigh) >= 0)
        Vector2 nLow = n0;
        Vector2 nHigh = n1;
        if (nLow.cross(nHigh) < 0.0f)
        {
            std::swap(nLow, nHigh);
        }

        if (nLow.cross(dir) >= -1e-4f && dir.cross(nHigh) >= -1e-4f)
        {
            return dir;
        }

        return (dir.dot(nLow) >= dir.dot(nHigh)) ? nLow : nHigh;
    }

    Vector2 clampChainVertexNormal(
        const Vector2& nFirst,
        const Vector2& nSecond,
        const Vector2& dir,
        bool oneSided
    )
    {
        Vector2 bisector = nFirst + nSecond;
        if (bisector.squaredMagnitude() <= 1e-8f)
        {
            bisector = nSecond;
        }
        if (!oneSided && dir.dot(bisector) < 0.0f)
        {
            return clampToNormalArc(nFirst * -1.0f, nSecond * -1.0f, dir);
        }
        return clampToNormalArc(nFirst, nSecond, dir);
    }

    CollisionInfo detectChainSegVsSphere(
        std::size_t segIndex,
        std::uint8_t subIdx,
        const Vector2& a,
        const Vector2& b,
        bool hasPrev,
        const Vector2& prev,
        bool hasNext,
        const Vector2& next,
        bool oneSided,
        float edgeRadius,
        const Vector2& center,
        float shapeRadius
    )
    {
        const Vector2 edge = b - a;
        const float lenSq = edge.squaredMagnitude();
        if (lenSq <= 1e-10f)
        {
            return noCollision();
        }

        const Vector2 nEdge = chainEdgeFrontNormal(a, b);
        const float tParam = std::clamp((center - a).dot(edge) / lenSq, 0.0f, 1.0f);
        const Vector2 closest = a + edge * tParam;

        const Vector2 diff = center - closest;
        const float distSq = diff.squaredMagnitude();
        const float combinedRadius = shapeRadius + edgeRadius;
        if (distSq > combinedRadius * combinedRadius)
        {
            return noCollision();
        }

        const Vector2 rawNormal = (distSq > 1e-10f) ? (diff / std::sqrt(distSq)) : nEdge;

        // Check one-sided culling BEFORE vertex normal clamping so back-side contacts
        // near a vertex never get clamped forward and pull bodies through the chain.
        if (oneSided)
        {
            const float frontSignedDist = (center - a).dot(nEdge);
            if (frontSignedDist < -(edgeRadius + 0.04f) || rawNormal.dot(nEdge) < -0.1f)
            {
                return noCollision();
            }
        }

        Vector2 normal = rawNormal;
        if (tParam <= 1e-4f && hasPrev)
        {
            const Vector2 nPrev = chainEdgeFrontNormal(prev, a);
            normal = clampChainVertexNormal(nPrev, nEdge, normal, oneSided);
        }
        else if (tParam >= 1.0f - 1e-4f && hasNext)
        {
            const Vector2 nNext = chainEdgeFrontNormal(b, next);
            normal = clampChainVertexNormal(nEdge, nNext, normal, oneSided);
        }

        const float signedAlongNormal = (center - closest).dot(normal);
        const float penetration = combinedRadius - signedAlongNormal;
        if (penetration <= 0.0f)
        {
            return noCollision();
        }

        const Vector2 contactPt = closest + normal * edgeRadius;
        return CollisionInfo{
            true,
            normal,
            penetration,
            contactPt,
            makeFeatureId(11U, static_cast<std::uint8_t>(segIndex & 0xFFU), subIdx)
        };
    }

    void appendChainPolyContact(
        ContactManifold& manifold,
        const CollisionInfo& info
    )
    {
        if (!info.isColliding)
        {
            return;
        }
        for (int i = 0; i < manifold.count; ++i)
        {
            if ((manifold.points[i].contactPoint - info.contactPoint).squaredMagnitude() <= 1e-4f)
            {
                if (info.penetration > manifold.points[i].penetration)
                {
                    manifold.points[i] = info;
                }
                return;
            }
        }
        if (manifold.count < ContactManifold::kMaxPoints)
        {
            manifold.points[manifold.count++] = info;
        }
    }

    void detectChainSegVsPolyManifold(
        std::size_t segIndex,
        const Vector2& a,
        const Vector2& b,
        bool hasPrev,
        const Vector2& prev,
        bool hasNext,
        const Vector2& next,
        bool oneSided,
        float edgeRadius,
        const PolyProxy& poly,
        ContactManifold& outManifold
    )
    {
        const Vector2 edge = b - a;
        const float len = edge.magnitude();
        if (len <= 1e-6f || poly.vertices.empty())
        {
            return;
        }
        const Vector2 tangent = edge / len;
        const Vector2 nEdge = Vector2(tangent.y, -tangent.x);

        // Quick AABB rejection
        const float minSegX = std::min(a.x, b.x) - edgeRadius - 0.05f;
        const float maxSegX = std::max(a.x, b.x) + edgeRadius + 0.05f;
        const float minSegY = std::min(a.y, b.y) - edgeRadius - 0.05f;
        const float maxSegY = std::max(a.y, b.y) + edgeRadius + 0.05f;

        Vector2 polyMin = poly.vertices[0];
        Vector2 polyMax = poly.vertices[0];
        Vector2 polyCenter(0.0f, 0.0f);
        for (const Vector2& v : poly.vertices)
        {
            polyMin.x = std::min(polyMin.x, v.x);
            polyMin.y = std::min(polyMin.y, v.y);
            polyMax.x = std::max(polyMax.x, v.x);
            polyMax.y = std::max(polyMax.y, v.y);
            polyCenter += v;
        }
        polyCenter = polyCenter / static_cast<float>(poly.vertices.size());

        if (maxSegX < polyMin.x || minSegX > polyMax.x ||
            maxSegY < polyMin.y || minSegY > polyMax.y)
        {
            return;
        }

        if (oneSided && (polyCenter - a).dot(nEdge) < -0.45f)
        {
            return;
        }

        // 1. Edge normal axis
        const Vector2 frontOrigin = a + nEdge * edgeRadius;
        float minFrontProj = std::numeric_limits<float>::max();
        for (const Vector2& v : poly.vertices)
        {
            minFrontProj = std::min(minFrontProj, (v - frontOrigin).dot(nEdge));
        }
        const float penFront = -minFrontProj;
        if (penFront <= 0.0f)
        {
            return;
        }

        Vector2 bestNormal = nEdge;
        float minPen = penFront;

        if (!oneSided)
        {
            const Vector2 backOrigin = a - nEdge * edgeRadius;
            float maxBackProj = -std::numeric_limits<float>::max();
            for (const Vector2& v : poly.vertices)
            {
                maxBackProj = std::max(maxBackProj, (v - backOrigin).dot(nEdge));
            }
            const float penBack = maxBackProj;
            if (penBack <= 0.0f)
            {
                return;
            }
            if (penBack < minPen)
            {
                minPen = penBack;
                bestNormal = nEdge * -1.0f;
            }
        }

        // 2. Polygon face normals vs segment endpoints [a, b]
        bool usePolyFace = false;
        for (std::size_t k = 0; k < poly.normals.size(); ++k)
        {
            const Vector2& nk = poly.normals[k];
            const float projA = a.dot(nk);
            const float projB = b.dot(nk);
            const float minSeg = std::min(projA, projB) - edgeRadius;
            const float faceProj = poly.vertices[k].dot(nk);
            const float penFace = faceProj - minSeg;
            if (penFace <= 0.0f)
            {
                return;
            }

            if (penFace + 1e-4f < minPen)
            {
                const Vector2 rawPushDir = nk * -1.0f;
                Vector2 pushPolyDir = rawPushDir;
                const bool atA = (projA <= projB);
                if (atA && hasPrev)
                {
                    const Vector2 nPrev = chainEdgeFrontNormal(prev, a);
                    pushPolyDir = clampChainVertexNormal(nPrev, nEdge, pushPolyDir, oneSided);
                }
                else if (!atA && hasNext)
                {
                    const Vector2 nNext = chainEdgeFrontNormal(b, next);
                    pushPolyDir = clampChainVertexNormal(nEdge, nNext, pushPolyDir, oneSided);
                }

                // Only pick vertex-corner push if not collapsed to the edge face normal
                if (pushPolyDir.dot(bestNormal) < 0.98f)
                {
                    if (!oneSided || (rawPushDir.dot(nEdge) >= -0.1f && pushPolyDir.dot(nEdge) >= -0.1f))
                    {
                        minPen = penFace;
                        bestNormal = pushPolyDir;
                        usePolyFace = true;
                    }
                }
            }
        }

        if (usePolyFace)
        {
            const Vector2 pt = ((a.dot(bestNormal) >= b.dot(bestNormal)) ? a : b) +
                               bestNormal * edgeRadius;
            appendChainPolyContact(
                outManifold,
                CollisionInfo{
                    true,
                    bestNormal,
                    minPen,
                    pt,
                    makeFeatureId(11U, static_cast<std::uint8_t>(segIndex & 0xFFU), 99U)
                }
            );
            return;
        }

        // 3. Clip polygon vertices/incident face against edge span [a, b]
        const Vector2 planeOrigin = (bestNormal.dot(nEdge) >= 0.0f)
            ? (a + nEdge * edgeRadius)
            : (a - nEdge * edgeRadius);

        // Find polygon incident edge most anti-parallel to bestNormal
        std::size_t incFace = 0;
        float minDot = std::numeric_limits<float>::max();
        for (std::size_t k = 0; k < poly.normals.size(); ++k)
        {
            const float d = poly.normals[k].dot(bestNormal);
            if (d < minDot)
            {
                minDot = d;
                incFace = k;
            }
        }

        std::array<ClippedPoint, 2> incSeg{
            ClippedPoint{ poly.vertices[incFace], static_cast<std::uint8_t>(incFace) },
            ClippedPoint{ poly.vertices[(incFace + 1) % poly.vertices.size()],
                          static_cast<std::uint8_t>((incFace + 1) % poly.vertices.size()) }
        };

        int c1 = 0;
        const std::array<ClippedPoint, 2> clipped1 = clipSegmentToHalfSpace(
            incSeg[0],
            incSeg[1],
            tangent,
            a.dot(tangent),
            100U,
            c1
        );
        if (c1 < 2)
        {
            return;
        }

        int c2 = 0;
        const std::array<ClippedPoint, 2> clipped2 = clipSegmentToHalfSpace(
            clipped1[0],
            clipped1[1],
            tangent * -1.0f,
            -b.dot(tangent),
            101U,
            c2
        );
        if (c2 < 1)
        {
            return;
        }

        for (int idx = 0; idx < c2; ++idx)
        {
            const float sep = (clipped2[idx].position - planeOrigin).dot(bestNormal);
            if (sep <= 0.0f)
            {
                appendChainPolyContact(
                    outManifold,
                    CollisionInfo{
                        true,
                        bestNormal,
                        -sep,
                        clipped2[idx].position,
                        makeFeatureId(
                            11U,
                            static_cast<std::uint8_t>(segIndex & 0xFFU),
                            clipped2[idx].featureCode
                        )
                    }
                );
            }
        }
    }

    void reduceChainManifold(ContactManifold& manifold)
    {
        if (manifold.count <= 2)
        {
            return;
        }

        const Vector2 n0 = manifold.points[0].normal;
        for (int i = 1; i < manifold.count; ++i)
        {
            if (manifold.points[i].normal.dot(n0) < 0.985f)
            {
                return;
            }
        }

        // All points share the same flat/ramp normal: keep outermost two along tangent
        // so sliding boxes span cleanly across multiple chain seams with 2-point support.
        const Vector2 tangent(-n0.y, n0.x);
        int minIdx = 0;
        int maxIdx = 0;
        float minT = manifold.points[0].contactPoint.dot(tangent);
        float maxT = minT;
        for (int i = 1; i < manifold.count; ++i)
        {
            const float t = manifold.points[i].contactPoint.dot(tangent);
            if (t < minT)
            {
                minT = t;
                minIdx = i;
            }
            if (t > maxT)
            {
                maxT = t;
                maxIdx = i;
            }
        }

        if (minIdx == maxIdx)
        {
            manifold.count = 1;
            return;
        }

        const CollisionInfo pMin = manifold.points[minIdx];
        const CollisionInfo pMax = manifold.points[maxIdx];
        manifold.points[0] = pMin;
        manifold.points[1] = pMax;
        manifold.count = 2;
    }

    ContactManifold detectChainVsBodyManifold(
        const RigidBody& chainBody,
        const RigidBody& otherBody
    )
    {
        const ColliderType otherType = otherBody.getColliderType();
        if (otherType == ColliderType::Chain)
        {
            return {};
        }

        const ChainCollider& chain = chainBody.getChainCollider();
        const Vector2 cPos = chainBody.getPosition();
        const float cRot = chainBody.getRotation();
        const std::size_t segCount = chain.getSegmentCount();
        const float edgeRadius = chain.getEdgeRadius();
        const bool oneSided = chain.isOneSided();

        ContactManifold merged;

        if (otherType == ColliderType::Circle)
        {
            CollisionInfo best = noCollision();
            const Vector2 circlePos = otherBody.getPosition();
            const float radius = otherBody.getCollider().getRadius();

            for (std::size_t i = 0; i < segCount; ++i)
            {
                Vector2 la, lb, lp, ln;
                bool hasPrev = false;
                bool hasNext = false;
                chain.getSegment(i, la, lb, hasPrev, lp, hasNext, ln);

                const CollisionInfo hit = detectChainSegVsSphere(
                    i,
                    0U,
                    transformChainPoint(la, cPos, cRot),
                    transformChainPoint(lb, cPos, cRot),
                    hasPrev,
                    transformChainPoint(lp, cPos, cRot),
                    hasNext,
                    transformChainPoint(ln, cPos, cRot),
                    oneSided,
                    edgeRadius,
                    circlePos,
                    radius
                );
                if (hit.isColliding && (!best.isColliding || hit.penetration > best.penetration))
                {
                    best = hit;
                }
            }
            return makeSingleManifold(best);
        }

        if (otherType == ColliderType::Capsule)
        {
            const CapsuleCollider& cap = otherBody.getCapsuleCollider();
            Vector2 p0, p1;
            cap.getWorldEndpoints(otherBody.getPosition(), otherBody.getRotation(), p0, p1);
            const float capR = cap.getRadius();

            for (std::size_t i = 0; i < segCount; ++i)
            {
                Vector2 la, lb, lp, ln;
                bool hasPrev = false;
                bool hasNext = false;
                chain.getSegment(i, la, lb, hasPrev, lp, hasNext, ln);

                const Vector2 wa = transformChainPoint(la, cPos, cRot);
                const Vector2 wb = transformChainPoint(lb, cPos, cRot);
                const Vector2 wp = transformChainPoint(lp, cPos, cRot);
                const Vector2 wn = transformChainPoint(ln, cPos, cRot);

                appendChainPolyContact(
                    merged,
                    detectChainSegVsSphere(i, 0U, wa, wb, hasPrev, wp, hasNext, wn, oneSided, edgeRadius, p0, capR)
                );
                appendChainPolyContact(
                    merged,
                    detectChainSegVsSphere(i, 1U, wa, wb, hasPrev, wp, hasNext, wn, oneSided, edgeRadius, p1, capR)
                );

                // Also test segment endpoints against capsule interior (cross configuration)
                const Vector2 closestOnCapA = closestPointOnSegment(wa, p0, p1);
                const CollisionInfo endHitA = detectChainSegVsSphere(
                    i, 2U, wa, wb, hasPrev, wp, hasNext, wn, oneSided, edgeRadius, closestOnCapA, capR
                );
                appendChainPolyContact(merged, endHitA);

                const Vector2 closestOnCapB = closestPointOnSegment(wb, p0, p1);
                const CollisionInfo endHitB = detectChainSegVsSphere(
                    i, 3U, wa, wb, hasPrev, wp, hasNext, wn, oneSided, edgeRadius, closestOnCapB, capR
                );
                appendChainPolyContact(merged, endHitB);
            }
            reduceChainManifold(merged);
            return merged;
        }

        const PolyProxy poly = makePolyProxy(otherBody);
        for (std::size_t i = 0; i < segCount; ++i)
        {
            Vector2 la, lb, lp, ln;
            bool hasPrev = false;
            bool hasNext = false;
            chain.getSegment(i, la, lb, hasPrev, lp, hasNext, ln);

            detectChainSegVsPolyManifold(
                i,
                transformChainPoint(la, cPos, cRot),
                transformChainPoint(lb, cPos, cRot),
                hasPrev,
                transformChainPoint(lp, cPos, cRot),
                hasNext,
                transformChainPoint(ln, cPos, cRot),
                oneSided,
                edgeRadius,
                poly,
                merged
            );
        }
        reduceChainManifold(merged);
        return merged;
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
        contactPoint,
        makeFeatureId(1U, 10U, 0U)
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
    std::uint8_t axisId = 0;

    if (overlapX < overlapY)
    {
        penetration = overlapX;
        normal = difference.x >= 0.0f
            ? Vector2(1.0f, 0.0f)
            : Vector2(-1.0f, 0.0f);
        axisId = difference.x >= 0.0f ? 0U : 1U;
    }
    else
    {
        penetration = overlapY;
        normal = difference.y >= 0.0f
            ? Vector2(0.0f, 1.0f)
            : Vector2(0.0f, -1.0f);
        axisId = difference.y >= 0.0f ? 2U : 3U;
    }

    return {
        true,
        normal,
        penetration,
        contactPoint,
        makeFeatureId(9U, axisId, 0U)
    };
}

CollisionInfo CollisionDetector::getOBBCollisionInfo(
    const RigidBody& bodyA,
    const RigidBody& bodyB
)
{
    return detectBoxVsBoxSAT(makeBoxProxy(bodyA), makeBoxProxy(bodyB));
}

CollisionInfo CollisionDetector::getPolygonCollisionInfo(
    const RigidBody& bodyA,
    const RigidBody& bodyB
)
{
    return detectPolyVsPolySAT(makePolyProxy(bodyA), makePolyProxy(bodyB));
}

CollisionInfo CollisionDetector::getCapsuleCollisionInfo(
    const RigidBody& bodyA,
    const RigidBody& bodyB
)
{
    return combineManifoldToSingle(detectCapsuleVsCapsuleManifold(bodyA, bodyB));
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

CollisionInfo CollisionDetector::getCirclePolygonCollisionInfo(
    const RigidBody& circleBody,
    const RigidBody& polygonBody
)
{
    return detectCircleVsPoly(circleBody, makePolyProxy(polygonBody));
}

CollisionInfo CollisionDetector::getCircleCapsuleCollisionInfo(
    const RigidBody& circleBody,
    const RigidBody& capsuleBody
)
{
    const Vector2 circlePos = circleBody.getPosition();
    const float rCircle = circleBody.getCollider().getRadius();

    const CapsuleCollider& capsule = capsuleBody.getCapsuleCollider();
    const float rCap = capsule.getRadius();
    const float combinedRadius = rCircle + rCap;

    Vector2 p0;
    Vector2 p1;
    capsule.getWorldEndpoints(
        capsuleBody.getPosition(),
        capsuleBody.getRotation(),
        p0,
        p1
    );

    const Vector2 closest = closestPointOnSegment(circlePos, p0, p1);
    const Vector2 diff = closest - circlePos;
    const float distSq = diff.squaredMagnitude();

    if (distSq > combinedRadius * combinedRadius)
    {
        return noCollision();
    }

    if (distSq > 1e-8f)
    {
        const float dist = std::sqrt(distSq);
        const Vector2 normal = diff / dist;
        return {
            true,
            normal,
            combinedRadius - dist,
            (circlePos + normal * rCircle + closest - normal * rCap) * 0.5f,
            makeFeatureId(1U, 20U, 0U)
        };
    }

    const Vector2 axis = CapsuleCollider::getAxis(capsuleBody.getRotation());
    const Vector2 fallbackNormal(-axis.y, axis.x);
    return {
        true,
        fallbackNormal,
        combinedRadius,
        circlePos,
        makeFeatureId(1U, 20U, 1U)
    };
}

CollisionInfo CollisionDetector::getCollisionInfo(
    const RigidBody& bodyA,
    const RigidBody& bodyB
)
{
    const ColliderType typeA = bodyA.getColliderType();
    const ColliderType typeB = bodyB.getColliderType();

    if (typeA == ColliderType::Compound || typeB == ColliderType::Compound ||
        typeA == ColliderType::Chain || typeB == ColliderType::Chain)
    {
        return combineManifoldToSingle(getCollisionManifold(bodyA, bodyB));
    }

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
        if (typeB == ColliderType::Capsule)
        {
            return getCircleCapsuleCollisionInfo(bodyA, bodyB);
        }
        if (typeB == ColliderType::Polygon)
        {
            return detectCircleVsPoly(bodyA, makePolyProxy(bodyB));
        }
        return detectCircleVsBox(bodyA, makeBoxProxy(bodyB));
    }

    if (typeB == ColliderType::Circle)
    {
        CollisionInfo info = noCollision();
        if (typeA == ColliderType::Capsule)
        {
            info = getCircleCapsuleCollisionInfo(bodyB, bodyA);
        }
        else if (typeA == ColliderType::Polygon)
        {
            info = detectCircleVsPoly(bodyB, makePolyProxy(bodyA));
        }
        else
        {
            info = detectCircleVsBox(bodyB, makeBoxProxy(bodyA));
        }

        if (info.isColliding)
        {
            info.normal = info.normal * -1.0f;
        }
        return info;
    }

    if (typeA == ColliderType::Capsule && typeB == ColliderType::Capsule)
    {
        return getCapsuleCollisionInfo(bodyA, bodyB);
    }

    if (typeA == ColliderType::Capsule)
    {
        return detectCapsuleVsPoly(bodyA, makePolyProxy(bodyB));
    }

    if (typeB == ColliderType::Capsule)
    {
        CollisionInfo info = detectCapsuleVsPoly(bodyB, makePolyProxy(bodyA));
        if (info.isColliding)
        {
            info.normal = info.normal * -1.0f;
        }
        return info;
    }

    if (typeA == ColliderType::Polygon || typeB == ColliderType::Polygon)
    {
        return detectPolyVsPolySAT(makePolyProxy(bodyA), makePolyProxy(bodyB));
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

    if (typeA == ColliderType::Compound && typeB == ColliderType::Compound)
    {
        const CompoundCollider& compA = bodyA.getCompoundCollider();
        const CompoundCollider& compB = bodyB.getCompoundCollider();
        ContactManifold merged;
        for (std::size_t i = 0; i < compA.getChildCount(); ++i)
        {
            const RigidBody childA = makeCompoundChildProxy(
                compA,
                i,
                bodyA.getPosition(),
                bodyA.getRotation()
            );
            for (std::size_t j = 0; j < compB.getChildCount(); ++j)
            {
                const RigidBody childB = makeCompoundChildProxy(
                    compB,
                    j,
                    bodyB.getPosition(),
                    bodyB.getRotation()
                );
                const ContactManifold sub = getCollisionManifold(childA, childB);
                for (int k = 0; k < sub.count; ++k)
                {
                    appendCompoundPoint(merged, sub.points[k], i, j);
                }
            }
        }
        ensureDistinctManifoldFeatureIds(merged);
        return merged;
    }

    if (typeA == ColliderType::Compound)
    {
        const CompoundCollider& compA = bodyA.getCompoundCollider();
        ContactManifold merged;
        for (std::size_t i = 0; i < compA.getChildCount(); ++i)
        {
            const RigidBody childA = makeCompoundChildProxy(
                compA,
                i,
                bodyA.getPosition(),
                bodyA.getRotation()
            );
            const ContactManifold sub = getCollisionManifold(childA, bodyB);
            for (int k = 0; k < sub.count; ++k)
            {
                appendCompoundPoint(merged, sub.points[k], i, 0U);
            }
        }
        ensureDistinctManifoldFeatureIds(merged);
        return merged;
    }

    if (typeB == ColliderType::Compound)
    {
        const CompoundCollider& compB = bodyB.getCompoundCollider();
        ContactManifold merged;
        for (std::size_t j = 0; j < compB.getChildCount(); ++j)
        {
            const RigidBody childB = makeCompoundChildProxy(
                compB,
                j,
                bodyB.getPosition(),
                bodyB.getRotation()
            );
            const ContactManifold sub = getCollisionManifold(bodyA, childB);
            for (int k = 0; k < sub.count; ++k)
            {
                appendCompoundPoint(merged, sub.points[k], 0U, j);
            }
        }
        ensureDistinctManifoldFeatureIds(merged);
        return merged;
    }

    if (typeA == ColliderType::Chain)
    {
        return detectChainVsBodyManifold(bodyA, bodyB);
    }

    if (typeB == ColliderType::Chain)
    {
        return invertManifoldNormals(detectChainVsBodyManifold(bodyB, bodyA));
    }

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

    if (typeA == ColliderType::Capsule && typeB == ColliderType::Capsule)
    {
        return detectCapsuleVsCapsuleManifold(bodyA, bodyB);
    }

    if (typeA == ColliderType::Capsule)
    {
        return detectCapsuleVsPolyManifold(bodyA, makePolyProxy(bodyB));
    }

    if (typeB == ColliderType::Capsule)
    {
        return invertManifoldNormals(
            detectCapsuleVsPolyManifold(bodyB, makePolyProxy(bodyA))
        );
    }

    if (typeA == ColliderType::Polygon || typeB == ColliderType::Polygon)
    {
        return detectPolyVsPolySATManifold(
            makePolyProxy(bodyA),
            makePolyProxy(bodyB)
        );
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

CollisionInfo CollisionDetector::getPolygonPlaneCollisionInfo(
    const RigidBody& body,
    const PlaneCollider& plane
)
{
    return detectPolyVsPlane(makePolyProxy(body), plane);
}

CollisionInfo CollisionDetector::getCapsulePlaneCollisionInfo(
    const RigidBody& body,
    const PlaneCollider& plane
)
{
    return combineManifoldToSingle(detectCapsuleVsPlaneManifold(body, plane));
}

CollisionInfo CollisionDetector::getPlaneCollisionInfo(
    const RigidBody& body,
    const PlaneCollider& plane
)
{
    if (body.getColliderType() == ColliderType::Compound)
    {
        return combineManifoldToSingle(getPlaneCollisionManifold(body, plane));
    }

    if (body.getColliderType() == ColliderType::Circle)
    {
        return getCirclePlaneCollisionInfo(body, plane);
    }

    if (body.getColliderType() == ColliderType::Polygon)
    {
        return detectPolyVsPlane(makePolyProxy(body), plane);
    }

    if (body.getColliderType() == ColliderType::Capsule)
    {
        return getCapsulePlaneCollisionInfo(body, plane);
    }

    return detectBoxVsPlane(makeBoxProxy(body), plane);
}

ContactManifold CollisionDetector::getPlaneCollisionManifold(
    const RigidBody& body,
    const PlaneCollider& plane
)
{
    if (body.getColliderType() == ColliderType::Compound)
    {
        const CompoundCollider& comp = body.getCompoundCollider();
        ContactManifold merged;
        for (std::size_t i = 0; i < comp.getChildCount(); ++i)
        {
            const RigidBody child = makeCompoundChildProxy(
                comp,
                i,
                body.getPosition(),
                body.getRotation()
            );
            const ContactManifold sub = getPlaneCollisionManifold(child, plane);
            for (int k = 0; k < sub.count; ++k)
            {
                appendCompoundPoint(merged, sub.points[k], i, 255U);
            }
        }
        ensureDistinctManifoldFeatureIds(merged);
        return merged;
    }

    if (body.getColliderType() == ColliderType::OBB)
    {
        return detectBoxVsPlaneManifold(makeBoxProxy(body), plane);
    }

    if (body.getColliderType() == ColliderType::Polygon)
    {
        return detectPolyVsPlaneManifold(makePolyProxy(body), plane);
    }

    if (body.getColliderType() == ColliderType::Capsule)
    {
        return detectCapsuleVsPlaneManifold(body, plane);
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
        contactPoint,
        makeFeatureId(1U, 30U, 0U)
    };
}

bool CollisionDetector::isPointInsideBody(
    const RigidBody& body,
    const Vector2& worldPoint
)
{
    const Vector2 pos = body.getPosition();

    switch (body.getColliderType())
    {
    case ColliderType::Circle:
    {
        const float r = body.getCollider().getRadius();
        return (worldPoint - pos).squaredMagnitude() <= r * r;
    }
    case ColliderType::AABB:
    {
        const AABBCollider& box = body.getAABBCollider();
        const Vector2 diff = worldPoint - pos;
        return std::fabs(diff.x) <= box.getHalfWidth() &&
            std::fabs(diff.y) <= box.getHalfHeight();
    }
    case ColliderType::OBB:
    {
        const OBBCollider& box = body.getOBBCollider();
        const float rot = body.getRotation();
        const Vector2 diff = worldPoint - pos;
        const float lx = diff.dot(OBBCollider::getAxisX(rot));
        const float ly = diff.dot(OBBCollider::getAxisY(rot));
        return std::fabs(lx) <= box.getHalfWidth() &&
            std::fabs(ly) <= box.getHalfHeight();
    }
    case ColliderType::Polygon:
    {
        const PolygonCollider& poly = body.getPolygonCollider();
        const float c = std::cos(-body.getRotation());
        const float s = std::sin(-body.getRotation());
        const Vector2 diff = worldPoint - pos;
        const Vector2 localPt(
            diff.x * c - diff.y * s,
            diff.x * s + diff.y * c
        );

        const auto& verts = poly.getVertices();
        const auto& norms = poly.getNormals();
        for (std::size_t i = 0; i < verts.size(); ++i)
        {
            if ((localPt - verts[i]).dot(norms[i]) > 0.0f)
            {
                return false;
            }
        }
        return true;
    }
    case ColliderType::Capsule:
    {
        const CapsuleCollider& capsule = body.getCapsuleCollider();
        Vector2 endA;
        Vector2 endB;
        capsule.getWorldEndpoints(pos, body.getRotation(), endA, endB);
        const Vector2 closest = closestPointOnSegment(worldPoint, endA, endB);
        const float r = capsule.getRadius();
        return (worldPoint - closest).squaredMagnitude() <= r * r;
    }
    case ColliderType::Compound:
    {
        const CompoundCollider& comp = body.getCompoundCollider();
        for (std::size_t i = 0; i < comp.getChildCount(); ++i)
        {
            const RigidBody child = makeCompoundChildProxy(
                comp,
                i,
                pos,
                body.getRotation()
            );
            if (isPointInsideBody(child, worldPoint))
            {
                return true;
            }
        }
        return false;
    }
    case ColliderType::Chain:
    {
        const ChainCollider& chain = body.getChainCollider();
        const float pickRadius = std::max(chain.getEdgeRadius(), 0.08f);
        const float pickSq = pickRadius * pickRadius;
        const float rot = body.getRotation();
        for (std::size_t i = 0; i < chain.getSegmentCount(); ++i)
        {
            Vector2 la, lb, lp, ln;
            bool hasPrev = false;
            bool hasNext = false;
            chain.getSegment(i, la, lb, hasPrev, lp, hasNext, ln);
            const Vector2 wa = transformChainPoint(la, pos, rot);
            const Vector2 wb = transformChainPoint(lb, pos, rot);
            if ((worldPoint - closestPointOnSegment(worldPoint, wa, wb)).squaredMagnitude() <= pickSq)
            {
                return true;
            }
        }
        return false;
    }
    default:
        return false;
    }
}

namespace
{
    BoxProxy makeBoxProxyAt(
        const RigidBody& body,
        const Vector2& position,
        float rotation
    )
    {
        if (body.getColliderType() == ColliderType::OBB)
        {
            return BoxProxy{
                position,
                body.getOBBCollider().getHalfExtents(),
                OBBCollider::getAxisX(rotation),
                OBBCollider::getAxisY(rotation)
            };
        }

        return BoxProxy{
            position,
            body.getAABBCollider().getHalfExtents(),
            Vector2(1.0f, 0.0f),
            Vector2(0.0f, 1.0f)
        };
    }

    PolyProxy makePolyProxyAt(
        const RigidBody& body,
        const Vector2& position,
        float rotation
    )
    {
        if (body.getColliderType() == ColliderType::Polygon)
        {
            const PolygonCollider& polygon = body.getPolygonCollider();
            return PolyProxy{
                polygon.getWorldVertices(position, rotation),
                polygon.getWorldNormals(rotation)
            };
        }

        const BoxProxy box = makeBoxProxyAt(body, position, rotation);
        const Vector2 ex = box.axisX * box.halfExtents.x;
        const Vector2 ey = box.axisY * box.halfExtents.y;

        return PolyProxy{
            {
                box.center - ex - ey,
                box.center + ex - ey,
                box.center + ex + ey,
                box.center - ex + ey
            },
            {
                box.axisY * -1.0f,
                box.axisX,
                box.axisY,
                box.axisX * -1.0f
            }
        };
    }

    DistanceResult makeOverlappingDistance(
        const Vector2& posA,
        const Vector2& posB
    )
    {
        Vector2 normal = posB - posA;
        if (normal.squaredMagnitude() > 1e-8f)
        {
            normal = normal.normalized();
        }
        else
        {
            normal = Vector2(1.0f, 0.0f);
        }

        return DistanceResult{
            true,
            0.0f,
            posA,
            posB,
            normal
        };
    }

    DistanceResult computeCircleVsPolyDistance(
        const Vector2& circlePos,
        float radius,
        const PolyProxy& poly
    )
    {
        if (isPointInsidePoly(circlePos, poly))
        {
            return makeOverlappingDistance(circlePos, poly.vertices[0]);
        }

        Vector2 closest = poly.vertices[0];
        float minDistSq = std::numeric_limits<float>::max();
        const std::size_t count = poly.vertices.size();

        for (std::size_t i = 0; i < count; ++i)
        {
            const Vector2 candidate = closestPointOnSegment(
                circlePos,
                poly.vertices[i],
                poly.vertices[(i + 1) % count]
            );
            const float distSq = (candidate - circlePos).squaredMagnitude();
            if (distSq < minDistSq)
            {
                minDistSq = distSq;
                closest = candidate;
            }
        }

        if (minDistSq <= radius * radius)
        {
            return makeOverlappingDistance(circlePos, closest);
        }

        const float dist = std::sqrt(minDistSq);
        const Vector2 normal = (closest - circlePos) / dist;
        return DistanceResult{
            false,
            dist - radius,
            circlePos + normal * radius,
            closest,
            normal
        };
    }

    DistanceResult computeCapsuleVsPolyDistance(
        const RigidBody& capsuleBody,
        const Vector2& capPos,
        float capRot,
        const PolyProxy& poly
    )
    {
        const CapsuleCollider& capsule = capsuleBody.getCapsuleCollider();
        Vector2 p0;
        Vector2 p1;
        capsule.getWorldEndpoints(capPos, capRot, p0, p1);
        const float radius = capsule.getRadius();

        if (isPointInsidePoly(p0, poly) || isPointInsidePoly(p1, poly))
        {
            return makeOverlappingDistance(capPos, poly.vertices[0]);
        }

        Vector2 bestSeg = p0;
        Vector2 bestPoly = poly.vertices[0];
        float minDistSq = std::numeric_limits<float>::max();
        const std::size_t count = poly.vertices.size();

        for (std::size_t i = 0; i < count; ++i)
        {
            Vector2 cSeg;
            Vector2 cEdge;
            closestPointsBetweenSegments(
                p0,
                p1,
                poly.vertices[i],
                poly.vertices[(i + 1) % count],
                cSeg,
                cEdge
            );

            const float distSq = (cEdge - cSeg).squaredMagnitude();
            if (distSq < minDistSq)
            {
                minDistSq = distSq;
                bestSeg = cSeg;
                bestPoly = cEdge;
            }
        }

        if (minDistSq <= radius * radius)
        {
            return makeOverlappingDistance(bestSeg, bestPoly);
        }

        const float dist = std::sqrt(minDistSq);
        const Vector2 normal = (bestPoly - bestSeg) / dist;
        return DistanceResult{
            false,
            dist - radius,
            bestSeg + normal * radius,
            bestPoly,
            normal
        };
    }

    DistanceResult computePolyVsPolyDistance(
        const PolyProxy& polyA,
        const PolyProxy& polyB,
        const Vector2& centerA,
        const Vector2& centerB
    )
    {
        if (detectPolyVsPolySATManifold(polyA, polyB).count > 0)
        {
            return makeOverlappingDistance(centerA, centerB);
        }

        Vector2 bestA = polyA.vertices[0];
        Vector2 bestB = polyB.vertices[0];
        float minDistSq = std::numeric_limits<float>::max();

        const std::size_t countA = polyA.vertices.size();
        const std::size_t countB = polyB.vertices.size();

        for (const Vector2& vA : polyA.vertices)
        {
            for (std::size_t j = 0; j < countB; ++j)
            {
                const Vector2 candidateB = closestPointOnSegment(
                    vA,
                    polyB.vertices[j],
                    polyB.vertices[(j + 1) % countB]
                );
                const float distSq = (candidateB - vA).squaredMagnitude();
                if (distSq < minDistSq)
                {
                    minDistSq = distSq;
                    bestA = vA;
                    bestB = candidateB;
                }
            }
        }

        for (const Vector2& vB : polyB.vertices)
        {
            for (std::size_t i = 0; i < countA; ++i)
            {
                const Vector2 candidateA = closestPointOnSegment(
                    vB,
                    polyA.vertices[i],
                    polyA.vertices[(i + 1) % countA]
                );
                const float distSq = (vB - candidateA).squaredMagnitude();
                if (distSq < minDistSq)
                {
                    minDistSq = distSq;
                    bestA = candidateA;
                    bestB = vB;
                }
            }
        }

        if (minDistSq <= 1e-10f)
        {
            return makeOverlappingDistance(bestA, bestB);
        }

        const float dist = std::sqrt(minDistSq);
        return DistanceResult{
            false,
            dist,
            bestA,
            bestB,
            (bestB - bestA) / dist
        };
    }

    DistanceResult flipDistanceResult(DistanceResult res)
    {
        std::swap(res.pointA, res.pointB);
        res.normal = res.normal * -1.0f;
        return res;
    }

    DistanceResult computeDistanceAtPose(
        const RigidBody& bodyA,
        const Vector2& posA,
        float rotA,
        const RigidBody& bodyB,
        const Vector2& posB,
        float rotB
    )
    {
        const ColliderType typeA = bodyA.getColliderType();
        const ColliderType typeB = bodyB.getColliderType();

        if (typeA == ColliderType::Compound)
        {
            const CompoundCollider& compA = bodyA.getCompoundCollider();
            DistanceResult best;
            bool hasBest = false;
            for (std::size_t i = 0; i < compA.getChildCount(); ++i)
            {
                const RigidBody childA = makeCompoundChildProxy(compA, i, posA, rotA);
                const DistanceResult d = computeDistanceAtPose(
                    childA,
                    childA.getPosition(),
                    childA.getRotation(),
                    bodyB,
                    posB,
                    rotB
                );
                if (d.isOverlapping)
                {
                    return d;
                }
                if (!hasBest || d.distance < best.distance)
                {
                    best = d;
                    hasBest = true;
                }
            }
            return hasBest ? best : makeOverlappingDistance(posA, posB);
        }

        if (typeB == ColliderType::Compound)
        {
            const CompoundCollider& compB = bodyB.getCompoundCollider();
            DistanceResult best;
            bool hasBest = false;
            for (std::size_t j = 0; j < compB.getChildCount(); ++j)
            {
                const RigidBody childB = makeCompoundChildProxy(compB, j, posB, rotB);
                const DistanceResult d = computeDistanceAtPose(
                    bodyA,
                    posA,
                    rotA,
                    childB,
                    childB.getPosition(),
                    childB.getRotation()
                );
                if (d.isOverlapping)
                {
                    return d;
                }
                if (!hasBest || d.distance < best.distance)
                {
                    best = d;
                    hasBest = true;
                }
            }
            return hasBest ? best : makeOverlappingDistance(posA, posB);
        }

        if (typeA == ColliderType::Chain || typeB == ColliderType::Chain)
        {
            const RigidBody& chainBody = (typeA == ColliderType::Chain) ? bodyA : bodyB;
            const Vector2 cPos = (typeA == ColliderType::Chain) ? posA : posB;
            const float cRot = (typeA == ColliderType::Chain) ? rotA : rotB;
            const RigidBody& other = (typeA == ColliderType::Chain) ? bodyB : bodyA;
            const Vector2 oPos = (typeA == ColliderType::Chain) ? posB : posA;
            const float oRot = (typeA == ColliderType::Chain) ? rotB : rotA;

            const ChainCollider& chain = chainBody.getChainCollider();
            const float edgeR = chain.getEdgeRadius();
            DistanceResult best;
            bool hasBest = false;

            for (std::size_t i = 0; i < chain.getSegmentCount(); ++i)
            {
                Vector2 la, lb, lp, ln;
                bool hp = false, hn = false;
                chain.getSegment(i, la, lb, hp, lp, hn, ln);
                const Vector2 wa = transformChainPoint(la, cPos, cRot);
                const Vector2 wb = transformChainPoint(lb, cPos, cRot);
                const Vector2 segMid = (wa + wb) * 0.5f;
                const Vector2 segVec = wb - wa;
                const float segHalfLen = 0.5f * segVec.magnitude();
                const float segAngle = std::atan2(-segVec.x, segVec.y);

                const CapsuleCollider segProxyCap(std::max(edgeR, 0.005f), segHalfLen);
                const RigidBody segBody(0.0f, segMid, segProxyCap, segAngle);
                const DistanceResult segDist = computeDistanceAtPose(
                    segBody,
                    segMid,
                    segAngle,
                    other,
                    oPos,
                    oRot
                );
                if (segDist.isOverlapping)
                {
                    return (typeA == ColliderType::Chain)
                        ? segDist
                        : flipDistanceResult(segDist);
                }
                if (!hasBest || segDist.distance < best.distance)
                {
                    best = segDist;
                    hasBest = true;
                }
            }
            if (!hasBest)
            {
                return makeOverlappingDistance(posA, posB);
            }
            return (typeA == ColliderType::Chain) ? best : flipDistanceResult(best);
        }

        if (typeA == ColliderType::Circle && typeB == ColliderType::Circle)
        {
            const float rA = bodyA.getCollider().getRadius();
            const float rB = bodyB.getCollider().getRadius();
            const float combined = rA + rB;
            const Vector2 diff = posB - posA;
            const float distSq = diff.squaredMagnitude();

            if (distSq <= combined * combined)
            {
                return makeOverlappingDistance(posA, posB);
            }

            const float dist = std::sqrt(distSq);
            const Vector2 normal = diff / dist;
            return DistanceResult{
                false,
                dist - combined,
                posA + normal * rA,
                posB - normal * rB,
                normal
            };
        }

        if (typeA == ColliderType::Circle && typeB == ColliderType::Capsule)
        {
            const CapsuleCollider& cap = bodyB.getCapsuleCollider();
            Vector2 b0;
            Vector2 b1;
            cap.getWorldEndpoints(posB, rotB, b0, b1);
            const Vector2 closest = closestPointOnSegment(posA, b0, b1);
            const float rA = bodyA.getCollider().getRadius();
            const float rB = cap.getRadius();
            const float combined = rA + rB;
            const Vector2 diff = closest - posA;
            const float distSq = diff.squaredMagnitude();

            if (distSq <= combined * combined)
            {
                return makeOverlappingDistance(posA, closest);
            }

            const float dist = std::sqrt(distSq);
            const Vector2 normal = diff / dist;
            return DistanceResult{
                false,
                dist - combined,
                posA + normal * rA,
                closest - normal * rB,
                normal
            };
        }

        if (typeA == ColliderType::Capsule && typeB == ColliderType::Circle)
        {
            return flipDistanceResult(
                computeDistanceAtPose(bodyB, posB, rotB, bodyA, posA, rotA)
            );
        }

        if (typeA == ColliderType::Circle)
        {
            return computeCircleVsPolyDistance(
                posA,
                bodyA.getCollider().getRadius(),
                makePolyProxyAt(bodyB, posB, rotB)
            );
        }

        if (typeB == ColliderType::Circle)
        {
            return flipDistanceResult(
                computeCircleVsPolyDistance(
                    posB,
                    bodyB.getCollider().getRadius(),
                    makePolyProxyAt(bodyA, posA, rotA)
                )
            );
        }

        if (typeA == ColliderType::Capsule && typeB == ColliderType::Capsule)
        {
            const CapsuleCollider& capA = bodyA.getCapsuleCollider();
            const CapsuleCollider& capB = bodyB.getCapsuleCollider();
            Vector2 a0;
            Vector2 a1;
            Vector2 b0;
            Vector2 b1;
            capA.getWorldEndpoints(posA, rotA, a0, a1);
            capB.getWorldEndpoints(posB, rotB, b0, b1);

            Vector2 qA;
            Vector2 qB;
            closestPointsBetweenSegments(a0, a1, b0, b1, qA, qB);

            const float rA = capA.getRadius();
            const float rB = capB.getRadius();
            const float combined = rA + rB;
            const Vector2 diff = qB - qA;
            const float distSq = diff.squaredMagnitude();

            if (distSq <= combined * combined)
            {
                return makeOverlappingDistance(qA, qB);
            }

            const float dist = std::sqrt(distSq);
            const Vector2 normal = diff / dist;
            return DistanceResult{
                false,
                dist - combined,
                qA + normal * rA,
                qB - normal * rB,
                normal
            };
        }

        if (typeA == ColliderType::Capsule)
        {
            return computeCapsuleVsPolyDistance(
                bodyA,
                posA,
                rotA,
                makePolyProxyAt(bodyB, posB, rotB)
            );
        }

        if (typeB == ColliderType::Capsule)
        {
            return flipDistanceResult(
                computeCapsuleVsPolyDistance(
                    bodyB,
                    posB,
                    rotB,
                    makePolyProxyAt(bodyA, posA, rotA)
                )
            );
        }

        return computePolyVsPolyDistance(
            makePolyProxyAt(bodyA, posA, rotA),
            makePolyProxyAt(bodyB, posB, rotB),
            posA,
            posB
        );
    }

    DistanceResult computePlaneDistanceAtPose(
        const RigidBody& body,
        const Vector2& pos,
        float rot,
        const PlaneCollider& plane
    )
    {
        const Vector2 normal = plane.getNormal();

        switch (body.getColliderType())
        {
        case ColliderType::Compound:
        {
            const CompoundCollider& comp = body.getCompoundCollider();
            DistanceResult best;
            bool hasBest = false;
            for (std::size_t i = 0; i < comp.getChildCount(); ++i)
            {
                const RigidBody child = makeCompoundChildProxy(comp, i, pos, rot);
                const DistanceResult d = computePlaneDistanceAtPose(
                    child,
                    child.getPosition(),
                    child.getRotation(),
                    plane
                );
                if (d.isOverlapping)
                {
                    return d;
                }
                if (!hasBest || d.distance < best.distance)
                {
                    best = d;
                    hasBest = true;
                }
            }
            return hasBest ? best : DistanceResult{ true, 0.0f, pos, pos, normal };
        }
        case ColliderType::Circle:
        {
            const float r = body.getCollider().getRadius();
            const float sd = pos.dot(normal) - plane.getDistance() - r;
            const Vector2 ptBody = pos - normal * r;
            const Vector2 ptPlane = ptBody - normal * sd;
            if (sd <= 0.0f)
            {
                return DistanceResult{ true, 0.0f, ptBody, ptPlane, normal };
            }
            return DistanceResult{ false, sd, ptBody, ptPlane, normal };
        }
        case ColliderType::Capsule:
        {
            const CapsuleCollider& cap = body.getCapsuleCollider();
            Vector2 p0;
            Vector2 p1;
            cap.getWorldEndpoints(pos, rot, p0, p1);
            const float r = cap.getRadius();
            const float sd0 = p0.dot(normal) - plane.getDistance() - r;
            const float sd1 = p1.dot(normal) - plane.getDistance() - r;
            const Vector2 deepCenter = sd0 <= sd1 ? p0 : p1;
            const float minSd = std::min(sd0, sd1);
            const Vector2 ptBody = deepCenter - normal * r;
            const Vector2 ptPlane = ptBody - normal * minSd;
            if (minSd <= 0.0f)
            {
                return DistanceResult{ true, 0.0f, ptBody, ptPlane, normal };
            }
            return DistanceResult{ false, minSd, ptBody, ptPlane, normal };
        }
        default:
        {
            const PolyProxy poly = makePolyProxyAt(body, pos, rot);
            float minSd = std::numeric_limits<float>::max();
            Vector2 deepVert = poly.vertices[0];
            for (const Vector2& v : poly.vertices)
            {
                const float sd = v.dot(normal) - plane.getDistance();
                if (sd < minSd)
                {
                    minSd = sd;
                    deepVert = v;
                }
            }
            const Vector2 ptPlane = deepVert - normal * minSd;
            if (minSd <= 0.0f)
            {
                return DistanceResult{ true, 0.0f, deepVert, ptPlane, normal };
            }
            return DistanceResult{ false, minSd, deepVert, ptPlane, normal };
        }
        }
    }
}

DistanceResult CollisionDetector::computeDistance(
    const RigidBody& bodyA,
    const RigidBody& bodyB
)
{
    return computeDistanceAtPose(
        bodyA,
        bodyA.getPosition(),
        bodyA.getRotation(),
        bodyB,
        bodyB.getPosition(),
        bodyB.getRotation()
    );
}

DistanceResult CollisionDetector::computePlaneDistance(
    const RigidBody& body,
    const PlaneCollider& plane
)
{
    return computePlaneDistanceAtPose(
        body,
        body.getPosition(),
        body.getRotation(),
        plane
    );
}

TimeOfImpactResult CollisionDetector::computeTimeOfImpact(
    const RigidBody& bodyA,
    const Vector2& displacementA,
    float angularDisplacementA,
    const RigidBody& bodyB,
    const Vector2& displacementB,
    float angularDisplacementB,
    float targetDistance
)
{
    const Vector2 startPosA = bodyA.getPosition();
    const float startRotA = bodyA.getRotation();
    const Vector2 startPosB = bodyB.getPosition();
    const float startRotB = bodyB.getRotation();

    const float angularBound =
        std::fabs(angularDisplacementA) * bodyA.getBoundingRadius() +
        std::fabs(angularDisplacementB) * bodyB.getBoundingRadius();

    constexpr int kMaxIterations = 32;
    constexpr float kPenetrationNudge = 5e-4f;

    float t = 0.0f;
    for (int iter = 0; iter < kMaxIterations; ++iter)
    {
        const DistanceResult d = computeDistanceAtPose(
            bodyA,
            startPosA + displacementA * t,
            startRotA + angularDisplacementA * t,
            bodyB,
            startPosB + displacementB * t,
            startRotB + angularDisplacementB * t
        );

        if (d.isOverlapping)
        {
            return TimeOfImpactResult{
                iter == 0
                    ? TimeOfImpactResult::State::Overlapping
                    : TimeOfImpactResult::State::Touching,
                t
            };
        }

        const float closingVelocity =
            (displacementA - displacementB).dot(d.normal) + angularBound;

        if (closingVelocity <= 1e-6f)
        {
            return TimeOfImpactResult{
                TimeOfImpactResult::State::Separated,
                1.0f
            };
        }

        if (d.distance <= targetDistance)
        {
            const float nudge =
                std::min(1.0f - t, (d.distance + kPenetrationNudge) / closingVelocity);
            return TimeOfImpactResult{
                TimeOfImpactResult::State::Touching,
                t + std::max(nudge, 0.0f)
            };
        }

        const float stepT = d.distance / closingVelocity;
        if (t + stepT > 1.0f)
        {
            return TimeOfImpactResult{
                TimeOfImpactResult::State::Separated,
                1.0f
            };
        }

        t += std::max(stepT, 1e-6f);
    }

    return TimeOfImpactResult{
        TimeOfImpactResult::State::Separated,
        1.0f
    };
}

TimeOfImpactResult CollisionDetector::computePlaneTimeOfImpact(
    const RigidBody& body,
    const Vector2& displacement,
    float angularDisplacement,
    const PlaneCollider& plane,
    float targetDistance
)
{
    const Vector2 startPos = body.getPosition();
    const float startRot = body.getRotation();
    const Vector2 planeNormal = plane.getNormal();
    const float closingVelocity =
        -displacement.dot(planeNormal) +
        std::fabs(angularDisplacement) * body.getBoundingRadius();

    constexpr int kMaxIterations = 24;
    constexpr float kPenetrationNudge = 5e-4f;

    float t = 0.0f;
    for (int iter = 0; iter < kMaxIterations; ++iter)
    {
        const DistanceResult d = computePlaneDistanceAtPose(
            body,
            startPos + displacement * t,
            startRot + angularDisplacement * t,
            plane
        );

        if (d.isOverlapping)
        {
            return TimeOfImpactResult{
                iter == 0
                    ? TimeOfImpactResult::State::Overlapping
                    : TimeOfImpactResult::State::Touching,
                t
            };
        }

        if (closingVelocity <= 1e-6f)
        {
            return TimeOfImpactResult{
                TimeOfImpactResult::State::Separated,
                1.0f
            };
        }

        if (d.distance <= targetDistance)
        {
            const float nudge =
                std::min(1.0f - t, (d.distance + kPenetrationNudge) / closingVelocity);
            return TimeOfImpactResult{
                TimeOfImpactResult::State::Touching,
                t + std::max(nudge, 0.0f)
            };
        }

        const float stepT = d.distance / closingVelocity;
        if (t + stepT > 1.0f)
        {
            return TimeOfImpactResult{
                TimeOfImpactResult::State::Separated,
                1.0f
            };
        }

        t += std::max(stepT, 1e-6f);
    }

    return TimeOfImpactResult{
        TimeOfImpactResult::State::Separated,
        1.0f
    };
}

namespace
{
    RaycastHit raycastCircleGeometry(
        const Vector2& center,
        float radius,
        const Vector2& start,
        const Vector2& delta
    )
    {
        const Vector2 m = start - center;
        const float c = m.dot(m) - radius * radius;
        if (c <= 0.0f)
        {
            return {};
        }

        const float a = delta.dot(delta);
        const float b = m.dot(delta);
        if (a <= 1e-10f || b >= 0.0f)
        {
            return {};
        }

        const float disc = b * b - a * c;
        if (disc < 0.0f)
        {
            return {};
        }

        const float t = (-b - std::sqrt(disc)) / a;
        if (t < 0.0f || t > 1.0f)
        {
            return {};
        }

        const Vector2 pt = start + delta * t;
        const Vector2 normal = (pt - center) / radius;
        return RaycastHit{
            true,
            t,
            pt,
            normal,
            nullptr,
            nullptr
        };
    }

    RaycastHit raycastPolyGeometry(
        const PolyProxy& poly,
        const Vector2& start,
        const Vector2& delta
    )
    {
        float lower = 0.0f;
        float upper = 1.0f;
        bool allInside = true;
        Vector2 hitNormal(0.0f, 0.0f);

        for (std::size_t i = 0; i < poly.vertices.size(); ++i)
        {
            const float num = (start - poly.vertices[i]).dot(poly.normals[i]);
            if (num > 0.0f)
            {
                allInside = false;
            }

            const float den = delta.dot(poly.normals[i]);
            if (std::fabs(den) < 1e-8f)
            {
                if (num > 0.0f)
                {
                    return {};
                }
            }
            else
            {
                const float tEdge = -num / den;
                if (den < 0.0f)
                {
                    if (tEdge > lower)
                    {
                        lower = tEdge;
                        hitNormal = poly.normals[i];
                    }
                }
                else if (tEdge < upper)
                {
                    upper = tEdge;
                }

                if (upper < lower)
                {
                    return {};
                }
            }
        }

        if (allInside || lower < 0.0f || lower > 1.0f)
        {
            return {};
        }

        return RaycastHit{
            true,
            lower,
            start + delta * lower,
            hitNormal,
            nullptr,
            nullptr
        };
    }

    RaycastHit raycastCapsuleGeometry(
        const RigidBody& body,
        const Vector2& start,
        const Vector2& delta
    )
    {
        const CapsuleCollider& capsule = body.getCapsuleCollider();
        Vector2 pA;
        Vector2 pB;
        capsule.getWorldEndpoints(body.getPosition(), body.getRotation(), pA, pB);
        const float r = capsule.getRadius();

        if ((start - closestPointOnSegment(start, pA, pB)).squaredMagnitude() <= r * r)
        {
            return {};
        }

        RaycastHit best;
        auto consider = [&best](const RaycastHit& candidate)
        {
            if (candidate.hit && (!best.hit || candidate.fraction < best.fraction))
            {
                best = candidate;
            }
        };

        consider(raycastCircleGeometry(pA, r, start, delta));
        consider(raycastCircleGeometry(pB, r, start, delta));

        const Vector2 spine = pB - pA;
        const float len = spine.magnitude();
        if (len > 1e-6f)
        {
            const Vector2 u = spine / len;
            const Vector2 perp(-u.y, u.x);
            const float denom = delta.dot(perp);

            auto checkSide = [&](const Vector2& sideNormal, float expectedSign)
            {
                if (denom * expectedSign >= -1e-8f)
                {
                    return;
                }

                const float startDist = (start - pA).dot(sideNormal) - r;
                if (startDist <= 0.0f)
                {
                    return;
                }

                const float rate = delta.dot(sideNormal);
                const float t = -startDist / rate;
                if (t < 0.0f || t > 1.0f)
                {
                    return;
                }

                const Vector2 pt = start + delta * t;
                const float s = (pt - pA).dot(u);
                if (s >= 0.0f && s <= len)
                {
                    consider(RaycastHit{ true, t, pt, sideNormal, nullptr, nullptr });
                }
            };

            checkSide(perp, 1.0f);
            checkSide(perp * -1.0f, -1.0f);
        }

        return best;
    }
}

RaycastHit CollisionDetector::raycastBody(
    const RigidBody& body,
    const Vector2& start,
    const Vector2& end
)
{
    const Vector2 delta = end - start;
    if (delta.squaredMagnitude() <= 1e-10f)
    {
        return {};
    }

    RaycastHit hit;
    switch (body.getColliderType())
    {
    case ColliderType::Circle:
        hit = raycastCircleGeometry(
            body.getPosition(),
            body.getCollider().getRadius(),
            start,
            delta
        );
        break;
    case ColliderType::Capsule:
        hit = raycastCapsuleGeometry(body, start, delta);
        break;
    case ColliderType::Compound:
    {
        const CompoundCollider& comp = body.getCompoundCollider();
        for (std::size_t i = 0; i < comp.getChildCount(); ++i)
        {
            const RigidBody child = makeCompoundChildProxy(
                comp,
                i,
                body.getPosition(),
                body.getRotation()
            );
            const RaycastHit sub = raycastBody(child, start, end);
            if (sub.hit && (!hit.hit || sub.fraction < hit.fraction))
            {
                hit = sub;
            }
        }
        break;
    }
    case ColliderType::Chain:
    {
        const ChainCollider& chain = body.getChainCollider();
        const Vector2 cPos = body.getPosition();
        const float cRot = body.getRotation();
        for (std::size_t i = 0; i < chain.getSegmentCount(); ++i)
        {
            Vector2 la, lb, lp, ln;
            bool hp = false, hn = false;
            chain.getSegment(i, la, lb, hp, lp, hn, ln);
            const Vector2 wa = transformChainPoint(la, cPos, cRot);
            const Vector2 wb = transformChainPoint(lb, cPos, cRot);
            const Vector2 seg = wb - wa;
            const float denom = delta.cross(seg);
            if (std::fabs(denom) <= 1e-8f)
            {
                continue;
            }
            const Vector2 diff = wa - start;
            const float t = diff.cross(seg) / denom;
            const float u = diff.cross(delta) / denom;
            if (t >= 0.0f && t <= 1.0f && u >= 0.0f && u <= 1.0f)
            {
                Vector2 n = chainEdgeFrontNormal(wa, wb);
                if (delta.dot(n) > 0.0f)
                {
                    if (chain.isOneSided())
                    {
                        continue;
                    }
                    n = n * -1.0f;
                }
                if (!hit.hit || t < hit.fraction)
                {
                    hit = RaycastHit{
                        true,
                        t,
                        start + delta * t,
                        n,
                        nullptr,
                        nullptr
                    };
                }
            }
        }
        break;
    }
    case ColliderType::AABB:
    case ColliderType::OBB:
    case ColliderType::Polygon:
    default:
        hit = raycastPolyGeometry(
            makePolyProxyAt(body, body.getPosition(), body.getRotation()),
            start,
            delta
        );
        break;
    }

    if (hit.hit)
    {
        hit.body = const_cast<RigidBody*>(&body);
    }
    return hit;
}

RaycastHit CollisionDetector::raycastPlane(
    const PlaneCollider& plane,
    const Vector2& start,
    const Vector2& end
)
{
    const Vector2 delta = end - start;
    if (delta.squaredMagnitude() <= 1e-10f)
    {
        return {};
    }

    const Vector2 normal = plane.getNormal();
    const float sd = start.dot(normal) - plane.getDistance();
    const float denom = delta.dot(normal);

    if (sd <= 0.0f || denom >= -1e-8f)
    {
        return {};
    }

    const float t = -sd / denom;
    if (t < 0.0f || t > 1.0f)
    {
        return {};
    }

    return RaycastHit{
        true,
        t,
        start + delta * t,
        normal,
        nullptr,
        &plane
    };
}

bool CollisionDetector::checkAABBOverlap(
    const RigidBody& body,
    const WorldAABB& aabb
)
{
    const Vector2 halfExtents(
        std::max((aabb.max.x - aabb.min.x) * 0.5f, 1e-5f),
        std::max((aabb.max.y - aabb.min.y) * 0.5f, 1e-5f)
    );
    const Vector2 center(
        (aabb.min.x + aabb.max.x) * 0.5f,
        (aabb.min.y + aabb.max.y) * 0.5f
    );
    const RigidBody queryBox(0.0f, center, AABBCollider(halfExtents));
    return getCollisionInfo(body, queryBox).isColliding;
}

bool CollisionDetector::checkShapeOverlap(
    const RigidBody& bodyA,
    const RigidBody& bodyB
)
{
    return getCollisionInfo(bodyA, bodyB).isColliding;
}
