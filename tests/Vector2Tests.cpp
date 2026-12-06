
#include <iostream>
#include <cassert>
#include <cmath>
#include <stdexcept>

#include "Math/Vector2.h"

bool nearlyEqual(float a, float b)
{
    return std::fabs(a - b) < 0.0001f;
}

int main()
{
    Vector2 a(3.0f, 4.0f);
    Vector2 b(1.0f, 2.0f);

    // Addition
    Vector2 sum = a + b;
    assert(nearlyEqual(sum.x, 4.0f));
    assert(nearlyEqual(sum.y, 6.0f));

    // Subtraction
    Vector2 difference = a - b;
    assert(nearlyEqual(difference.x, 2.0f));
    assert(nearlyEqual(difference.y, 2.0f));

    // Scalar multiplication
    Vector2 scaled = a * 2.0f;
    assert(nearlyEqual(scaled.x, 6.0f));
    assert(nearlyEqual(scaled.y, 8.0f));

    // Magnitude
    assert(nearlyEqual(a.magnitude(), 5.0f));

    // Normalization
    Vector2 unit = a.normalized();
    assert(nearlyEqual(unit.x, 0.6f));
    assert(nearlyEqual(unit.y, 0.8f));
    assert(nearlyEqual(unit.magnitude(), 1.0f));

    // Dot product
    assert(nearlyEqual(a.dot(b), 11.0f));

    // Distance
    assert(nearlyEqual(a.distance(b), std::sqrt(8.0f)));

    // Zero vector normalization
    Vector2 zero;
    Vector2 normalizedZero = zero.normalized();
    assert(nearlyEqual(normalizedZero.x, 0.0f));
    assert(nearlyEqual(normalizedZero.y, 0.0f));

    // Scalar division
    Vector2 divided = a / 2.0f;
    assert(nearlyEqual(divided.x, 1.5f));
    assert(nearlyEqual(divided.y, 2.0f));

    // Compound addition
    Vector2 compound(2.0f, 3.0f);
    compound += Vector2(1.0f, 2.0f);
    assert(nearlyEqual(compound.x, 3.0f));
    assert(nearlyEqual(compound.y, 5.0f));

    // Compound subtraction
    compound -= Vector2(1.0f, 1.0f);
    assert(nearlyEqual(compound.x, 2.0f));
    assert(nearlyEqual(compound.y, 4.0f));

    // Compound multiplication
    compound *= 2.0f;
    assert(nearlyEqual(compound.x, 4.0f));
    assert(nearlyEqual(compound.y, 8.0f));

    // Squared magnitude
    assert(nearlyEqual(a.squaredMagnitude(), 25.0f));

    // Cross product
    assert(nearlyEqual(a.cross(b), 2.0f));

    bool divisionErrorCaught = false;

    try
    {
        Vector2 result = a / 0.0f;
    }
    catch (const std::invalid_argument&)
    {
        divisionErrorCaught = true;
    }

    assert(divisionErrorCaught);

    std::cout << "All Vector2 tests passed!" << std::endl;

    return 0;
}
