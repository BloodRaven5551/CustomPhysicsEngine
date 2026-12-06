
#include "Math/Vector2.h"
#include <cmath>
#include <stdexcept>

Vector2::Vector2() : x(0.0f), y(0.0f)
{
}

Vector2::Vector2(float x, float y) : x(x), y(y)
{
}

Vector2 Vector2::operator+(const Vector2& other) const
{
    return Vector2(x + other.x, y + other.y);
}

Vector2 Vector2::operator-(const Vector2& other) const
{
    return Vector2(x - other.x, y - other.y);
}

Vector2 Vector2::operator*(float scalar) const
{
    return Vector2(x * scalar, y * scalar);
}

float Vector2::magnitude() const
{
    return std::sqrt(x * x + y * y);
}

Vector2 Vector2::normalized() const
{
    float length = magnitude();

    if (length == 0.0f)
        return Vector2(0.0f, 0.0f);

    return Vector2(x / length, y / length);
}

float Vector2::dot(const Vector2& other) const
{
    return x * other.x + y * other.y;
}

float Vector2::distance(const Vector2& other) const
{
    return (*this - other).magnitude();
}

Vector2 Vector2::operator/(float scalar) const
{
    if (scalar == 0.0f)
        throw std::invalid_argument("Division by zero");

    return Vector2(x / scalar, y / scalar);
}

Vector2& Vector2::operator+=(const Vector2& other)
{
    x += other.x;
    y += other.y;
    return *this;
}

Vector2& Vector2::operator-=(const Vector2& other)
{
    x -= other.x;
    y -= other.y;
    return *this;
}

Vector2& Vector2::operator*=(float scalar)
{
    x *= scalar;
    y *= scalar;
    return *this;
}

float Vector2::squaredMagnitude() const
{
    return x * x + y * y;
}

float Vector2::cross(const Vector2& other) const
{
    return x * other.y - y * other.x;
}
