#pragma once

#include <vector>

#include "Physics/RigidBody.h"
#include "Collision/PlaneCollider.h"

class PhysicsWorld
{
private:
    std::vector<RigidBody*> bodies;
    std::vector<PlaneCollider*> planes;

    Vector2 gravity;

    float accumulator;
    float fixedTimeStep;

public:
    PhysicsWorld();

    void addBody(RigidBody* body);
    void addPlane(PlaneCollider* plane);

    void update(float deltaTime);

    void setGravity(const Vector2& gravity);

    void step(float frameTime);
};