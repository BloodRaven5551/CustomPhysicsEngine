
#include "Physics/PhysicsWorld.h"

#include <cmath>
#include <algorithm>

#include "Collision/CollisionDetector.h"
#include "Collision/ContactSolver.h"

PhysicsWorld::PhysicsWorld()
    : gravity(0.0f, 9.8f),
      accumulator(0.0f),
      fixedTimeStep(1.0f / 60.0f),
      solverIterations(10)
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

    if (deltaTime <= 0.0f || body.getInverseMass() <= 0.0f)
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

    const float horizontalVelocity =
        body.getVelocity().x;

    if (std::fabs(horizontalVelocity) < 0.001f)
    {
        return;
    }

    // Limit resistance so it cannot reverse horizontal velocity
    // during this physics step.
    const float maximumForce =
        body.getMass() * std::fabs(horizontalVelocity) / deltaTime;

    const float appliedForce =
        std::min(resistanceForce, maximumForce);

    const Vector2 resistance(
        -std::copysign(appliedForce, horizontalVelocity),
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

    // Collect all contacts for this physics step.
    std::vector<Contact> contacts;

    // Circle-circle contacts.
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
                Contact contact;
                contact.bodyA = bodyA;
                contact.bodyB = bodyB;
                contact.collision = collision;

                contacts.push_back(contact);
            }
        }
    }

    // Circle-plane contacts.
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
                Contact contact;
                contact.bodyA = body;
                contact.plane = plane;
                contact.collision = collision;

                contacts.push_back(contact);
            }
        }
    }

    // Prepare contacts before starting the solver iterations.
    for (Contact& contact : contacts)
    {
        ContactSolver::prepareContact(
            contact,
            gravity,
            deltaTime
        );
    }

    // Iteratively solve normal and friction impulses.
    for (int iteration = 0; iteration < solverIterations; iteration++)
    {
        for (Contact& contact : contacts)
        {
            ContactSolver::solveNormalImpulse(contact);
            ContactSolver::solveFrictionImpulse(contact);
        }
    }

    // Correct positions once after velocity resolution.
    for (Contact& contact : contacts)
    {
        ContactSolver::correctPosition(contact);
    }
}

void PhysicsWorld::setGravity(const Vector2& newGravity)
{
    gravity = newGravity;
}

void PhysicsWorld::setSolverIterations(int iterations)
{
    solverIterations = std::max(iterations, 1);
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
