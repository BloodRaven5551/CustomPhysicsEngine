#pragma once

#include <cstdint>

struct CollisionFilter
{
    std::uint16_t categoryBits = 0x0001U;
    std::uint16_t maskBits = 0xFFFFU;
    std::int16_t groupIndex = 0;

    bool operator==(const CollisionFilter& other) const = default;
};

inline bool shouldFiltersCollide(
    const CollisionFilter& a,
    const CollisionFilter& b
)
{
    if (a.groupIndex != 0 && a.groupIndex == b.groupIndex)
    {
        return a.groupIndex > 0;
    }

    return (a.maskBits & b.categoryBits) != 0U &&
           (b.maskBits & a.categoryBits) != 0U;
}
