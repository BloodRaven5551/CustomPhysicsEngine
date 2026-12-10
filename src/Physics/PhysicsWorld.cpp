
#include "Physics/PhysicsWorld.h"

#include "Collision/CollisionDetector.h"
#include "Collision/CollisionResolver.h"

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

void PhysicsWorld::addPlane(PlaneCollider* plane)
{
    if (plane != nullptr)
    {
        planes.push_back(plane);
    }
}

void PhysicsWorld::update(float deltaTime)
{
    // Step 1: Apply gravity and update all bodies
    for (RigidBody* body : bodies)
    {
        body->applyForce(gravity * body->getMass());
        body->update(deltaTime);
    }

    // Step 2: Check collisions between every pair of bodies
    for (size_t i = 0; i < bodies.size(); i++)
    {
        for (size_t j = i + 1; j < bodies.size(); j++)
        {
            RigidBody* bodyA = bodies[i];
            RigidBody* bodyB = bodies[j];

            CollisionInfo collision =
                CollisionDetector::getCircleCollisionInfo(
                    *bodyA,
                    *bodyB
                );

            // Step 3: Resolve collision
            if (collision.isColliding)
            {
                CollisionResolver::resolveCollision(
                    *bodyA,
                    *bodyB,
                    collision
                );
            }
        }
    }
    // Check collisions between bodies and static planes
    for (RigidBody* body : bodies)
    {
        for (PlaneCollider* plane : planes)
        {
            CollisionInfo collision =
                CollisionDetector::getCirclePlaneCollisionInfo(
                    *body,
                    *plane
                );

            if (collision.isColliding)
            {
                CollisionResolver::resolveCirclePlaneCollision(
                    *body,
                    *plane,
                    collision
                );
            }
        }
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
