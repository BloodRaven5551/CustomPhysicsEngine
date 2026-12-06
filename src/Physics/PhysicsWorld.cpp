
#include "Physics/PhysicsWorld.h"

PhysicsWorld::PhysicsWorld()
    : gravity(0.0f, 9.8f),
      accumulator(0.0f),
      fixedTimeStep(1.0f / 60.0f)
{
}

void PhysicsWorld::addBody(RigidBody* body)
{
    if (body != nullptr)
    {
        bodies.push_back(body);
    }
}

void PhysicsWorld::update(float deltaTime)
{
    for (RigidBody* body : bodies)
    {
        body->applyForce(gravity * body->getMass());
        body->update(deltaTime);
    }
}

void PhysicsWorld::setGravity(const Vector2& newGravity)
{
    gravity = newGravity;
}

void PhysicsWorld::step(float frameTime)
{
    accumulator += frameTime;

    while (accumulator >= fixedTimeStep)
    {
        update(fixedTimeStep);
        accumulator -= fixedTimeStep;
    }
}
