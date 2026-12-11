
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

    int solverIterations;

    void applyRollingResistance(
        RigidBody& body,
        const PlaneCollider& plane,
        float deltaTime
    );

public:
    PhysicsWorld();

    void addBody(RigidBody* body);
    void addPlane(PlaneCollider* plane);

    void update(float deltaTime);

    void setGravity(const Vector2& gravity);
    void setSolverIterations(int iterations);

    void step(float frameTime);
};
