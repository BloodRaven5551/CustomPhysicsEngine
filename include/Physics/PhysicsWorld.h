
#pragma once

#include <vector>
#include "Physics/RigidBody.h"

class PhysicsWorld
{
private:
    std::vector<RigidBody*> bodies;

    Vector2 gravity;

    float accumulator;
    float fixedTimeStep;

public:
    PhysicsWorld();

    void addBody(RigidBody* body);

    void update(float deltaTime);

    void setGravity(const Vector2& gravity);

    void step(float frameTime);
};
