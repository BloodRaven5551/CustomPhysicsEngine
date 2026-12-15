#include "Collision/DynamicAABBTree.h"

#include <algorithm>
#include <cassert>
#include <cmath>
#include <limits>
#include <utility>

namespace
{
    WorldAABB expandFatAABB(
        const WorldAABB& tightAABB,
        const Vector2& displacement
    )
    {
        WorldAABB fat{
            Vector2(
                tightAABB.min.x - DynamicAABBTree::kFatMargin,
                tightAABB.min.y - DynamicAABBTree::kFatMargin
            ),
            Vector2(
                tightAABB.max.x + DynamicAABBTree::kFatMargin,
                tightAABB.max.y + DynamicAABBTree::kFatMargin
            )
        };

        const Vector2 d =
            displacement * DynamicAABBTree::kDisplacementMultiplier;

        if (d.x < 0.0f)
        {
            fat.min.x += d.x;
        }
        else
        {
            fat.max.x += d.x;
        }

        if (d.y < 0.0f)
        {
            fat.min.y += d.y;
        }
        else
        {
            fat.max.y += d.y;
        }

        return fat;
    }
}

DynamicAABBTree::DynamicAABBTree()
{
    nodes.reserve(64);
}

void DynamicAABBTree::clear()
{
    nodes.clear();
    root = kNullNode;
    freeList = kNullNode;
    proxyCount = 0;
}

int DynamicAABBTree::allocateNode()
{
    if (freeList != kNullNode)
    {
        const int nodeId = freeList;
        freeList = nodes[nodeId].parent;
        nodes[nodeId] = Node{};
        nodes[nodeId].height = 0;
        return nodeId;
    }

    const int nodeId = static_cast<int>(nodes.size());
    Node node;
    node.height = 0;
    nodes.push_back(node);
    return nodeId;
}

void DynamicAABBTree::freeNode(int nodeId)
{
    assert(nodeId >= 0 && nodeId < static_cast<int>(nodes.size()));
    nodes[nodeId].parent = freeList;
    nodes[nodeId].left = kNullNode;
    nodes[nodeId].right = kNullNode;
    nodes[nodeId].userData = nullptr;
    nodes[nodeId].height = -1;
    nodes[nodeId].moved = false;
    freeList = nodeId;
}

int DynamicAABBTree::createProxy(const WorldAABB& tightAABB, void* userData)
{
    const int proxyId = allocateNode();
    nodes[proxyId].aabb = expandFatAABB(tightAABB, Vector2(0.0f, 0.0f));
    nodes[proxyId].userData = userData;
    nodes[proxyId].height = 0;
    nodes[proxyId].moved = true;

    insertLeaf(proxyId);
    ++proxyCount;
    return proxyId;
}

void DynamicAABBTree::destroyProxy(int proxyId)
{
    if (proxyId < 0 || proxyId >= static_cast<int>(nodes.size()))
    {
        return;
    }
    if (!nodes[proxyId].isLeaf() || nodes[proxyId].height < 0)
    {
        return;
    }

    removeLeaf(proxyId);
    freeNode(proxyId);
    --proxyCount;
}

bool DynamicAABBTree::moveProxy(
    int proxyId,
    const WorldAABB& tightAABB,
    const Vector2& displacement
)
{
    assert(proxyId >= 0 && proxyId < static_cast<int>(nodes.size()));
    assert(nodes[proxyId].isLeaf());

    if (nodes[proxyId].aabb.contains(tightAABB))
    {
        return false;
    }

    removeLeaf(proxyId);
    nodes[proxyId].aabb = expandFatAABB(tightAABB, displacement);
    nodes[proxyId].moved = true;
    insertLeaf(proxyId);
    return true;
}

const WorldAABB& DynamicAABBTree::getFatAABB(int proxyId) const
{
    return nodes[proxyId].aabb;
}

void* DynamicAABBTree::getUserData(int proxyId) const
{
    return nodes[proxyId].userData;
}

bool DynamicAABBTree::wasMoved(int proxyId) const
{
    return nodes[proxyId].moved;
}

void DynamicAABBTree::clearMoved(int proxyId)
{
    nodes[proxyId].moved = false;
}

int DynamicAABBTree::getHeight() const
{
    if (root == kNullNode)
    {
        return 0;
    }
    return nodes[root].height;
}

int DynamicAABBTree::getNodeCount() const
{
    return static_cast<int>(nodes.size());
}

int DynamicAABBTree::getProxyCount() const
{
    return proxyCount;
}

int DynamicAABBTree::getMaxBalance() const
{
    int maxBalance = 0;
    for (const Node& node : nodes)
    {
        if (node.height <= 1 || node.isLeaf())
        {
            continue;
        }
        const int balanceDiff =
            std::abs(nodes[node.right].height - nodes[node.left].height);
        maxBalance = std::max(maxBalance, balanceDiff);
    }
    return maxBalance;
}

void DynamicAABBTree::insertLeaf(int leaf)
{
    if (root == kNullNode)
    {
        root = leaf;
        nodes[root].parent = kNullNode;
        return;
    }

    const WorldAABB leafAABB = nodes[leaf].aabb;
    int index = root;

    while (!nodes[index].isLeaf())
    {
        const int left = nodes[index].left;
        const int right = nodes[index].right;

        const float area = nodes[index].aabb.getPerimeter();
        const WorldAABB combinedAABB =
            WorldAABB::combine(nodes[index].aabb, leafAABB);
        const float combinedArea = combinedAABB.getPerimeter();

        const float cost = 2.0f * combinedArea;
        const float inheritanceCost = 2.0f * (combinedArea - area);

        auto childCost = [&leafAABB, inheritanceCost, this](int child)
        {
            const WorldAABB aabb = WorldAABB::combine(leafAABB, nodes[child].aabb);
            if (nodes[child].isLeaf())
            {
                return aabb.getPerimeter() + inheritanceCost;
            }
            const float oldArea = nodes[child].aabb.getPerimeter();
            const float newArea = aabb.getPerimeter();
            return (newArea - oldArea) + inheritanceCost;
        };

        const float costLeft = childCost(left);
        const float costRight = childCost(right);

        if (cost < costLeft && cost < costRight)
        {
            break;
        }

        index = (costLeft < costRight) ? left : right;
    }

    const int sibling = index;
    const int oldParent = nodes[sibling].parent;
    const int newParent = allocateNode();
    nodes[newParent].parent = oldParent;
    nodes[newParent].userData = nullptr;
    nodes[newParent].aabb = WorldAABB::combine(leafAABB, nodes[sibling].aabb);
    nodes[newParent].height = nodes[sibling].height + 1;

    if (oldParent != kNullNode)
    {
        if (nodes[oldParent].left == sibling)
        {
            nodes[oldParent].left = newParent;
        }
        else
        {
            nodes[oldParent].right = newParent;
        }
    }
    else
    {
        root = newParent;
    }

    nodes[newParent].left = sibling;
    nodes[newParent].right = leaf;
    nodes[sibling].parent = newParent;
    nodes[leaf].parent = newParent;

    refitAncestors(nodes[leaf].parent);
}

void DynamicAABBTree::removeLeaf(int leaf)
{
    if (leaf == root)
    {
        root = kNullNode;
        return;
    }

    const int parent = nodes[leaf].parent;
    const int grandParent = nodes[parent].parent;
    const int sibling =
        (nodes[parent].left == leaf) ? nodes[parent].right : nodes[parent].left;

    if (grandParent != kNullNode)
    {
        if (nodes[grandParent].left == parent)
        {
            nodes[grandParent].left = sibling;
        }
        else
        {
            nodes[grandParent].right = sibling;
        }
        nodes[sibling].parent = grandParent;
        freeNode(parent);

        refitAncestors(grandParent);
    }
    else
    {
        root = sibling;
        nodes[sibling].parent = kNullNode;
        freeNode(parent);
    }
}

void DynamicAABBTree::refitAncestors(int index)
{
    while (index != kNullNode)
    {
        index = balance(index);

        const int left = nodes[index].left;
        const int right = nodes[index].right;
        assert(left != kNullNode && right != kNullNode);

        nodes[index].height =
            1 + std::max(nodes[left].height, nodes[right].height);
        nodes[index].aabb =
            WorldAABB::combine(nodes[left].aabb, nodes[right].aabb);

        index = nodes[index].parent;
    }
}

int DynamicAABBTree::balance(int iA)
{
    assert(iA != kNullNode);
    if (nodes[iA].isLeaf() || nodes[iA].height < 2)
    {
        return iA;
    }

    const int iB = nodes[iA].left;
    const int iC = nodes[iA].right;
    const int balanceFactor = nodes[iC].height - nodes[iB].height;

    auto rotateChildUp = [this, iA](int tallChild, int otherChild, bool tallIsRight)
    {
        const int gLeft = nodes[tallChild].left;
        const int gRight = nodes[tallChild].right;

        // Swap tallChild and iA in parent link.
        nodes[tallChild].parent = nodes[iA].parent;
        if (nodes[tallChild].parent != kNullNode)
        {
            if (nodes[nodes[tallChild].parent].left == iA)
            {
                nodes[nodes[tallChild].parent].left = tallChild;
            }
            else
            {
                nodes[nodes[tallChild].parent].right = tallChild;
            }
        }
        else
        {
            root = tallChild;
        }

        // Keep the taller grandchild attached to tallChild and move the shorter
        // grandchild under iA alongside otherChild.
        if (nodes[gLeft].height > nodes[gRight].height)
        {
            if (tallIsRight)
            {
                nodes[tallChild].right = gLeft;
                nodes[iA].right = gRight;
            }
            else
            {
                nodes[tallChild].left = gLeft;
                nodes[iA].left = gRight;
            }
            nodes[gRight].parent = iA;
        }
        else
        {
            if (tallIsRight)
            {
                nodes[tallChild].right = gRight;
                nodes[iA].right = gLeft;
            }
            else
            {
                nodes[tallChild].left = gRight;
                nodes[iA].left = gLeft;
            }
            nodes[gLeft].parent = iA;
        }

        if (tallIsRight)
        {
            nodes[tallChild].left = iA;
        }
        else
        {
            nodes[tallChild].right = iA;
        }
        nodes[iA].parent = tallChild;

        const int aLeft = nodes[iA].left;
        const int aRight = nodes[iA].right;
        nodes[iA].aabb = WorldAABB::combine(nodes[aLeft].aabb, nodes[aRight].aabb);
        nodes[iA].height = 1 + std::max(nodes[aLeft].height, nodes[aRight].height);

        const int cLeft = nodes[tallChild].left;
        const int cRight = nodes[tallChild].right;
        nodes[tallChild].aabb =
            WorldAABB::combine(nodes[cLeft].aabb, nodes[cRight].aabb);
        nodes[tallChild].height =
            1 + std::max(nodes[cLeft].height, nodes[cRight].height);

        (void)otherChild;
        return tallChild;
    };

    if (balanceFactor > 1)
    {
        return rotateChildUp(iC, iB, true);
    }
    if (balanceFactor < -1)
    {
        return rotateChildUp(iB, iC, false);
    }
    return iA;
}

bool DynamicAABBTree::rayIntersectsAABB(
    const Vector2& start,
    const Vector2& delta,
    float maxFraction,
    const WorldAABB& aabb
)
{
    float tMin = 0.0f;
    float tMax = maxFraction;

    auto clipAxis = [&tMin, &tMax](
        float origin,
        float dir,
        float boxMin,
        float boxMax
    )
    {
        if (std::fabs(dir) < 1e-8f)
        {
            return origin >= boxMin && origin <= boxMax;
        }
        const float invDir = 1.0f / dir;
        float t1 = (boxMin - origin) * invDir;
        float t2 = (boxMax - origin) * invDir;
        if (t1 > t2)
        {
            std::swap(t1, t2);
        }
        tMin = std::max(tMin, t1);
        tMax = std::min(tMax, t2);
        return tMin <= tMax;
    };

    if (!clipAxis(start.x, delta.x, aabb.min.x, aabb.max.x))
    {
        return false;
    }
    if (!clipAxis(start.y, delta.y, aabb.min.y, aabb.max.y))
    {
        return false;
    }

    return tMax >= 0.0f && tMin <= maxFraction;
}
