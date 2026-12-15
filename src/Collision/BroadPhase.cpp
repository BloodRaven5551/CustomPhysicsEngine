#include "Collision/BroadPhase.h"

#include <algorithm>
#include <cmath>
#include <functional>
#include <utility>

namespace
{
    struct SweepEntry
    {
        RigidBody* body = nullptr;
        WorldAABB aabb{};
    };
}

WorldAABB BroadPhase::computeBodyAABB(const RigidBody& body)
{
    const Vector2 pos = body.getPosition();

    if (body.getColliderType() == ColliderType::AABB)
    {
        const AABBCollider& box = body.getAABBCollider();
        return WorldAABB{
            box.getMin(pos),
            box.getMax(pos)
        };
    }

    if (body.getColliderType() == ColliderType::OBB)
    {
        const OBBCollider& box = body.getOBBCollider();
        const float cosTheta = std::fabs(std::cos(body.getRotation()));
        const float sinTheta = std::fabs(std::sin(body.getRotation()));

        const Vector2 extent(
            box.getHalfWidth() * cosTheta + box.getHalfHeight() * sinTheta,
            box.getHalfWidth() * sinTheta + box.getHalfHeight() * cosTheta
        );

        return WorldAABB{
            pos - extent,
            pos + extent
        };
    }

    if (body.getColliderType() == ColliderType::Polygon)
    {
        const auto& localVerts = body.getPolygonCollider().getVertices();
        const float cosTheta = std::cos(body.getRotation());
        const float sinTheta = std::sin(body.getRotation());

        Vector2 minPoint = pos;
        Vector2 maxPoint = pos;

        for (std::size_t i = 0; i < localVerts.size(); ++i)
        {
            const Vector2& v = localVerts[i];
            const Vector2 worldPoint(
                pos.x + v.x * cosTheta - v.y * sinTheta,
                pos.y + v.x * sinTheta + v.y * cosTheta
            );

            if (i == 0)
            {
                minPoint = worldPoint;
                maxPoint = worldPoint;
            }
            else
            {
                minPoint.x = std::min(minPoint.x, worldPoint.x);
                minPoint.y = std::min(minPoint.y, worldPoint.y);
                maxPoint.x = std::max(maxPoint.x, worldPoint.x);
                maxPoint.y = std::max(maxPoint.y, worldPoint.y);
            }
        }

        return WorldAABB{
            minPoint,
            maxPoint
        };
    }

    if (body.getColliderType() == ColliderType::Capsule)
    {
        const CapsuleCollider& capsule = body.getCapsuleCollider();
        Vector2 endpointA;
        Vector2 endpointB;
        capsule.getWorldEndpoints(pos, body.getRotation(), endpointA, endpointB);

        const float r = capsule.getRadius();
        return WorldAABB{
            Vector2(
                std::min(endpointA.x, endpointB.x) - r,
                std::min(endpointA.y, endpointB.y) - r
            ),
            Vector2(
                std::max(endpointA.x, endpointB.x) + r,
                std::max(endpointA.y, endpointB.y) + r
            )
        };
    }

    if (body.getColliderType() == ColliderType::Chain)
    {
        const ChainCollider& chain = body.getChainCollider();
        const auto& verts = chain.getVertices();
        const float c = std::cos(body.getRotation());
        const float s = std::sin(body.getRotation());
        const float pad = chain.getEdgeRadius();

        Vector2 minPt = pos;
        Vector2 maxPt = pos;
        for (std::size_t i = 0; i < verts.size(); ++i)
        {
            const Vector2& v = verts[i];
            const Vector2 wp(
                pos.x + v.x * c - v.y * s,
                pos.y + v.x * s + v.y * c
            );
            if (i == 0)
            {
                minPt = wp;
                maxPt = wp;
            }
            else
            {
                minPt.x = std::min(minPt.x, wp.x);
                minPt.y = std::min(minPt.y, wp.y);
                maxPt.x = std::max(maxPt.x, wp.x);
                maxPt.y = std::max(maxPt.y, wp.y);
            }
        }
        return WorldAABB{
            minPt - Vector2(pad, pad),
            maxPt + Vector2(pad, pad)
        };
    }

    if (body.getColliderType() == ColliderType::Compound)
    {
        const CompoundCollider& compound = body.getCompoundCollider();
        const std::size_t count = compound.getChildCount();
        if (count == 0)
        {
            return WorldAABB{ pos, pos };
        }

        WorldAABB merged{};
        for (std::size_t i = 0; i < count; ++i)
        {
            const CompoundChildShape& child = compound.getChildren()[i];
            Vector2 cPos;
            float cRot = 0.0f;
            compound.getChildWorldPose(i, pos, body.getRotation(), cPos, cRot);

            WorldAABB childBox{};
            switch (child.type)
            {
            case CompoundChildShape::Type::OBB:
                childBox = computeBodyAABB(RigidBody(0.0f, cPos, child.obb, cRot));
                break;
            case CompoundChildShape::Type::Polygon:
                childBox = computeBodyAABB(RigidBody(0.0f, cPos, child.polygon, cRot));
                break;
            case CompoundChildShape::Type::Capsule:
                childBox = computeBodyAABB(RigidBody(0.0f, cPos, child.capsule, cRot));
                break;
            case CompoundChildShape::Type::Circle:
            default:
                childBox = computeBodyAABB(RigidBody(0.0f, cPos, child.circle.getRadius()));
                break;
            }

            if (i == 0)
            {
                merged = childBox;
            }
            else
            {
                merged.min.x = std::min(merged.min.x, childBox.min.x);
                merged.min.y = std::min(merged.min.y, childBox.min.y);
                merged.max.x = std::max(merged.max.x, childBox.max.x);
                merged.max.y = std::max(merged.max.y, childBox.max.y);
            }
        }
        return merged;
    }

    const float radius = body.getCollider().getRadius();
    const Vector2 extent(radius, radius);

    return WorldAABB{
        pos - extent,
        pos + extent
    };
}

std::vector<BroadPhasePair> BroadPhase::findCandidatePairs(
    const std::vector<RigidBody*>& bodies
)
{
    std::vector<SweepEntry> entries;
    entries.reserve(bodies.size());

    for (RigidBody* body : bodies)
    {
        if (body != nullptr)
        {
            entries.push_back(SweepEntry{
                body,
                computeBodyAABB(*body)
            });
        }
    }

    std::sort(
        entries.begin(),
        entries.end(),
        [](const SweepEntry& a, const SweepEntry& b)
        {
            if (a.aabb.min.x != b.aabb.min.x)
            {
                return a.aabb.min.x < b.aabb.min.x;
            }
            return std::less<const RigidBody*>{}(a.body, b.body);
        }
    );

    std::vector<BroadPhasePair> pairs;

    for (size_t i = 0; i < entries.size(); ++i)
    {
        const SweepEntry& entryA = entries[i];

        for (size_t j = i + 1; j < entries.size(); ++j)
        {
            const SweepEntry& entryB = entries[j];

            // Sorted by min.x: no remaining body can overlap entryA on X.
            if (entryB.aabb.min.x > entryA.aabb.max.x)
            {
                break;
            }

            if (entryA.body->getInverseMass() == 0.0f &&
                entryB.body->getInverseMass() == 0.0f)
            {
                continue;
            }

            if (entryA.aabb.max.y < entryB.aabb.min.y ||
                entryB.aabb.max.y < entryA.aabb.min.y)
            {
                continue;
            }

            RigidBody* bodyA = entryA.body;
            RigidBody* bodyB = entryB.body;

            if (std::less<RigidBody*>{}(bodyB, bodyA))
            {
                std::swap(bodyA, bodyB);
            }

            pairs.push_back(BroadPhasePair{ bodyA, bodyB });
        }
    }

    return pairs;
}
