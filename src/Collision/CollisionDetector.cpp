
#include "Collision/CollisionDetector.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <vector>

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
        combined.penetration = std::max(
            manifold.points[0].penetration,
            manifold.points[1].penetration
        );
        combined.contactPoint =
            (manifold.points[0].contactPoint + manifold.points[1].contactPoint) * 0.5f;
        return combined;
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
                contactPoint
            };
        }

        // Circle center is outside; find exact closest point across all edges.
        Vector2 closestPoint = poly.vertices[0];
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
                closestPoint
            };
        }

        return {
            true,
            poly.normals[bestEdge] * -1.0f,
            radius,
            closestPoint
        };
    }

    CollisionInfo detectPolyVsPlane(
        const PolyProxy& poly,
        const PlaneCollider& plane
    )
    {
        const Vector2 normal = plane.getNormal();
        float minSignedDistance = std::numeric_limits<float>::max();
        Vector2 deepestVertex = poly.vertices[0];

        for (const Vector2& vertex : poly.vertices)
        {
            const float sd = vertex.dot(normal) - plane.getDistance();
            if (sd < minSignedDistance)
            {
                minSignedDistance = sd;
                deepestVertex = vertex;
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
            deepestVertex - normal * minSignedDistance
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
        for (const Vector2& vertex : poly.vertices)
        {
            const float sd = vertex.dot(normal) - plane.getDistance();
            if (sd <= 1e-5f)
            {
                candidates.push_back({
                    true,
                    normal,
                    std::max(-sd, 0.0f),
                    vertex - normal * sd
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

        const Vector2& incV0 = incPoly.vertices[incEdge];
        const Vector2& incV1 =
            incPoly.vertices[(incEdge + 1) % incPoly.vertices.size()];

        int count = 0;
        auto clipped = clipSegmentToHalfSpace(
            incV0,
            incV1,
            refEdgeDir,
            refV0.dot(refEdgeDir),
            count
        );

        ContactManifold manifold;
        const Vector2 refCenter = (refV0 + refV1) * 0.5f;
        const float minOverlap = aIsReference ? penA : penB;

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
            -refV1.dot(refEdgeDir),
            count
        );

        const float refFaceOffset = refV0.dot(refNormal);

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
                p0 - normal * sd0
            };
        }
        if (sd1 <= radius + 1e-5f && (p1 - p0).squaredMagnitude() > 1e-8f)
        {
            manifold.points[manifold.count++] = {
                true,
                normal,
                std::max(radius - sd1, 0.0f),
                p1 - normal * sd1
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

                    for (float targetProj : targets)
                    {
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
                                (ptA + normal * rA + ptB - normal * rB) * 0.5f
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
            (qA + normal * rA + qB - normal * rB) * 0.5f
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
                    p0,
                    p1,
                    refEdgeDir,
                    refV0.dot(refEdgeDir),
                    count
                );

                if (count == 2)
                {
                    clipped = clipSegmentToHalfSpace(
                        clipped[0],
                        clipped[1],
                        refEdgeDir * -1.0f,
                        -refV1.dot(refEdgeDir),
                        count
                    );

                    ContactManifold manifold;
                    for (int i = 0; i < count; ++i)
                    {
                        const float d = (clipped[i] - refV0).dot(refNormal);
                        if (d <= radius + 1e-4f)
                        {
                            const Vector2 facePt = clipped[i] - refNormal * d;
                            const Vector2 capPt = clipped[i] - refNormal * radius;
                            manifold.points[manifold.count++] = {
                                true,
                                normal,
                                std::max(radius - d, 0.0f),
                                (facePt + capPt) * 0.5f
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
                (bestSegPt + normal * radius + bestPolyPt) * 0.5f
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
            deepPt + bestNormal * (radius - 0.5f * pen)
        });
    }

    CollisionInfo detectCapsuleVsPoly(
        const RigidBody& capsuleBody,
        const PolyProxy& poly
    )
    {
        return combineManifoldToSingle(detectCapsuleVsPolyManifold(capsuleBody, poly));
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
            (circlePos + normal * rCircle + closest - normal * rCap) * 0.5f
        };
    }

    const Vector2 axis = CapsuleCollider::getAxis(capsuleBody.getRotation());
    const Vector2 fallbackNormal(-axis.y, axis.x);
    return {
        true,
        fallbackNormal,
        combinedRadius,
        circlePos
    };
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
        contactPoint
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
    default:
        return false;
    }
}
