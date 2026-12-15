#pragma once

#include <algorithm>
#include <cmath>
#include <vector>

#include "Collision/BroadPhase.h"
#include "Math/Vector2.h"

/**
 * @brief Dynamic Bounding Volume Hierarchy (BVH) using fattened AABBs,
 *        Surface Area Heuristic (SAH) insertion, and AVL tree balancing.
 *
 * Uses index-based storage in a contiguous vector (no internal raw pointers),
 * preserving value copy/move semantics for PhysicsWorld.
 */
class DynamicAABBTree
{
public:
    static constexpr int kNullNode = -1;
    static constexpr float kFatMargin = 0.1f;
    static constexpr float kDisplacementMultiplier = 4.0f;

    struct Node
    {
        WorldAABB aabb;
        void* userData = nullptr;
        int parent = kNullNode;
        int left = kNullNode;
        int right = kNullNode;
        int height = -1;
        bool moved = false;

        bool isLeaf() const
        {
            return left == kNullNode;
        }
    };

private:
    std::vector<Node> nodes;
    int root = kNullNode;
    int freeList = kNullNode;
    int proxyCount = 0;

    int allocateNode();
    void freeNode(int nodeId);
    void insertLeaf(int leaf);
    void removeLeaf(int leaf);
    int balance(int index);
    void refitAncestors(int index);

    static bool rayIntersectsAABB(
        const Vector2& start,
        const Vector2& delta,
        float maxFraction,
        const WorldAABB& aabb
    );

public:
    DynamicAABBTree();

    void clear();

    int createProxy(const WorldAABB& tightAABB, void* userData);
    void destroyProxy(int proxyId);

    /**
     * @brief Updates a proxy's tight AABB. Only reinserts into the tree when
     *        tightAABB escapes the stored fat AABB; returns true if reinserted.
     */
    bool moveProxy(
        int proxyId,
        const WorldAABB& tightAABB,
        const Vector2& displacement
    );

    const WorldAABB& getFatAABB(int proxyId) const;
    void* getUserData(int proxyId) const;
    bool wasMoved(int proxyId) const;
    void clearMoved(int proxyId);

    int getHeight() const;
    int getNodeCount() const;
    int getProxyCount() const;
    int getMaxBalance() const;

    template <typename Callback>
    void query(const WorldAABB& searchAABB, Callback&& callback) const
    {
        if (root == kNullNode)
        {
            return;
        }

        std::vector<int> stack;
        stack.reserve(64);
        stack.push_back(root);

        while (!stack.empty())
        {
            const int nodeId = stack.back();
            stack.pop_back();
            if (nodeId == kNullNode)
            {
                continue;
            }

            const Node& node = nodes[nodeId];
            if (!node.aabb.overlaps(searchAABB))
            {
                continue;
            }

            if (node.isLeaf())
            {
                if (!callback(nodeId))
                {
                    return;
                }
            }
            else
            {
                stack.push_back(node.left);
                stack.push_back(node.right);
            }
        }
    }

    /**
     * @brief Iterative raycast against the BVH.
     *
     * Callback signature: float callback(int proxyId, float currentMaxFraction)
     * Return a smaller fraction in [0, currentMaxFraction] to shrink the ray
     * in-flight (return 0.0f to stop immediately; return currentMaxFraction
     * to keep searching for all hits along the full segment).
     */
    template <typename Callback>
    void raycast(
        const Vector2& start,
        const Vector2& end,
        Callback&& callback
    ) const
    {
        if (root == kNullNode)
        {
            return;
        }

        const Vector2 delta = end - start;
        float maxFraction = 1.0f;

        auto makeSegmentAABB = [&start, &delta](float fraction)
        {
            const Vector2 clippedEnd = start + delta * fraction;
            return WorldAABB{
                Vector2(
                    std::min(start.x, clippedEnd.x),
                    std::min(start.y, clippedEnd.y)
                ),
                Vector2(
                    std::max(start.x, clippedEnd.x),
                    std::max(start.y, clippedEnd.y)
                )
            };
        };

        WorldAABB segmentAABB = makeSegmentAABB(maxFraction);

        std::vector<int> stack;
        stack.reserve(64);
        stack.push_back(root);

        while (!stack.empty())
        {
            const int nodeId = stack.back();
            stack.pop_back();
            if (nodeId == kNullNode)
            {
                continue;
            }

            const Node& node = nodes[nodeId];
            if (!node.aabb.overlaps(segmentAABB))
            {
                continue;
            }
            if (!rayIntersectsAABB(start, delta, maxFraction, node.aabb))
            {
                continue;
            }

            if (node.isLeaf())
            {
                const float updatedFraction = callback(nodeId, maxFraction);
                if (updatedFraction <= 0.0f)
                {
                    return;
                }
                if (updatedFraction < maxFraction)
                {
                    maxFraction = updatedFraction;
                    segmentAABB = makeSegmentAABB(maxFraction);
                }
            }
            else
            {
                stack.push_back(node.left);
                stack.push_back(node.right);
            }
        }
    }
};
