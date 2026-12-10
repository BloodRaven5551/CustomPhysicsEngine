#include "Physics/PhysicsWorld.h"

#include <cmath>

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

void PhysicsWorld::applyRollingResistance(
    RigidBody& body,
    const PlaneCollider& plane,
    float deltaTime
)
{
    const Vector2 normal = plane.getNormal();

    // Only apply rolling resistance on approximately horizontal surfaces.
    if (std::fabs(normal.y) < 0.9f)
    {
        return;
    }

    const CollisionInfo collision =
        CollisionDetector::getCirclePlaneCollisionInfo(
            body,
            plane
        );

    if (!collision.isColliding)
    {
        return;
    }

    const float normalForce =
        body.getMass() * std::fabs(gravity.dot(normal));

    const float rollingResistance =
        body.getMaterial().getRollingResistance();

    const float resistanceForce =
        rollingResistance * normalForce;

    if (resistanceForce <= 0.0f)
    {
        return;
    }

    const Vector2 velocity = body.getVelocity();

    const Vector2 tangent(
        1.0f,
        0.0f
    );

    const float tangentialSpeed = velocity.dot(tangent);

    if (std::fabs(tangentialSpeed) < 0.001f)
    {
        return;
    }

    const Vector2 resistance(
        -std::copysign(resistanceForce, tangentialSpeed),
        0.0f
    );

    body.applyForce(resistance);
}

void PhysicsWorld::update(float deltaTime)
{
    // Apply gravity and rolling resistance before integration.
    for (RigidBody* body : bodies)
    {
        body->applyForce(gravity * body->getMass());

        for (PlaneCollider* plane : planes)
        {
            applyRollingResistance(
                *body,
                *plane,
                deltaTime
            );
        }

        body->update(deltaTime);
    }

    // Check collisions between every pair of bodies.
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

    // Check collisions between bodies and static planes.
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