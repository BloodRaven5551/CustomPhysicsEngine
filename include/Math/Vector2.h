
#pragma once

class Vector2
{
public:
    float x;
    float y;

    Vector2();
    Vector2(float x, float y);

    // Arithmetic operators
    Vector2 operator+(const Vector2& other) const;
    Vector2 operator-(const Vector2& other) const;
    Vector2 operator*(float scalar) const;
    Vector2 operator/(float scalar) const;

    // Compound assignment operators
    Vector2& operator+=(const Vector2& other);
    Vector2& operator-=(const Vector2& other);
    Vector2& operator*=(float scalar);

    // Vector operations
    float magnitude() const;
    float squaredMagnitude() const;
    Vector2 normalized() const;

    float dot(const Vector2& other) const;
    float cross(const Vector2& other) const;
    float distance(const Vector2& other) const;
};
