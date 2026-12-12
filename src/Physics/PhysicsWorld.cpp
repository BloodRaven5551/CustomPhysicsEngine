
#include "Physics/PhysicsWorld.h"

#include <algorithm>
#include <cmath>
#include <functional>
#include <utility>

#include "Collision/CollisionDetector.h"
#include "Collision/ContactSolver.h"

std::size_t PhysicsWorld::ContactKeyHash::operator()(
    const ContactKey& key
) const noexcept
{
    std::size_t seed = std::hash<const RigidBody*>{}(key.bodyA);
    seed ^= std::hash<const RigidBody*>{}(key.bodyB) +
        0x9e3779b9U + (seed << 6U) + (seed >> 2U);
    seed ^= std::hash<const PlaneCollider*>{}(key.plane) +
        0x9e3779b9U + (seed << 6U) + (seed >> 2U);
    return seed;
}

PhysicsWorld::PhysicsWorld()
    : gravity(0.0f, 9.8f),
      accumulator(0.0f),
      fixedTimeStep(1.0f / 60.0f),
      previousDeltaTime(0.0f),
      solverIterations(10),
      positionIterations(4),
      warmStartingEnabled(true)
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
    if (body.getColliderType() != ColliderType::Circle)
    {
        return;
    }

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
        CollisionDetector::getPlaneCollisionInfo(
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

    // Body-body contacts.
    for (size_t i = 0; i < bodies.size(); i++)
    {
        for (size_t j = i + 1; j < bodies.size(); j++)
        {
            RigidBody* bodyA = bodies[i];
            RigidBody* bodyB = bodies[j];

            if (bodyA->getInverseMass() == 0.0f &&
                bodyB->getInverseMass() == 0.0f)
            {
                continue;
            }

            if (std::less<RigidBody*>{}(bodyB, bodyA))
            {
                std::swap(bodyA, bodyB);
            }

            CollisionInfo collision =
                CollisionDetector::getCollisionInfo(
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

    // Body-plane contacts.
    for (RigidBody* body : bodies)
    {
        if (body->getInverseMass() == 0.0f)
        {
            continue;
        }

        for (PlaneCollider* plane : planes)
        {
            CollisionInfo collision =
                CollisionDetector::getPlaneCollisionInfo(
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

    const float dtScale =
        (previousDeltaTime > 0.0f &&
         deltaTime > 0.0f &&
         deltaTime != previousDeltaTime)
            ? (deltaTime / previousDeltaTime)
            : 1.0f;

    // Prepare contacts and restore cached impulses for warm starting.
    StepStats stepStats;
    stepStats.activeContactCount = contacts.size();
    stepStats.lastTimeStep = deltaTime;
    stepStats.solverIterationsUsed = solverIterations;

    float totalPenetration = 0.0f;

    for (Contact& contact : contacts)
    {
        stepStats.maxPenetration = std::max(
            stepStats.maxPenetration,
            contact.collision.penetration
        );
        totalPenetration += contact.collision.penetration;

        ContactSolver::prepareContact(
            contact,
            gravity,
            deltaTime
        );

        if (warmStartingEnabled)
        {
            const ContactKey key{
                contact.bodyA,
                contact.bodyB,
                contact.plane
            };

            const auto cached = contactCache.find(key);
            if (cached != contactCache.end())
            {
                contact.accumulatedNormalImpulse =
                    cached->second.normalImpulse * dtScale;
                contact.accumulatedTangentImpulse =
                    cached->second.tangentImpulse * dtScale;

                ContactSolver::warmStart(contact);
                stepStats.warmStartedContactCount++;
            }
        }
    }

    if (stepStats.activeContactCount > 0)
    {
        stepStats.averagePenetration =
            totalPenetration /
            static_cast<float>(stepStats.activeContactCount);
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

    // Iteratively correct positions while recomputing current overlaps.
    for (int posIteration = 0; posIteration < positionIterations; posIteration++)
    {
        for (Contact& contact : contacts)
        {
            if (contact.bodyB != nullptr)
            {
                contact.collision = CollisionDetector::getCollisionInfo(
                    *contact.bodyA,
                    *contact.bodyB
                );
            }
            else if (contact.plane != nullptr)
            {
                contact.collision = CollisionDetector::getPlaneCollisionInfo(
                    *contact.bodyA,
                    *contact.plane
                );
            }

            if (contact.collision.isColliding)
            {
                ContactSolver::correctPosition(contact);
            }
        }
    }

    // Store active contact impulses and prune separated contacts.
    if (warmStartingEnabled)
    {
        std::unordered_map<ContactKey, CachedContactImpulse, ContactKeyHash>
            nextCache;
        nextCache.reserve(contacts.size());

        for (const Contact& contact : contacts)
        {
            const ContactKey key{
                contact.bodyA,
                contact.bodyB,
                contact.plane
            };

            nextCache[key] = CachedContactImpulse{
                contact.accumulatedNormalImpulse,
                contact.accumulatedTangentImpulse
            };
        }

        contactCache = std::move(nextCache);
    }
    else
    {
        contactCache.clear();
    }

    lastStepStats = stepStats;
    previousDeltaTime = deltaTime;
}

void PhysicsWorld::setGravity(const Vector2& newGravity)
{
    gravity = newGravity;
}

void PhysicsWorld::setSolverIterations(int iterations)
{
    solverIterations = std::max(iterations, 1);
}

void PhysicsWorld::setPositionIterations(int iterations)
{
    positionIterations = std::max(iterations, 1);
}

int PhysicsWorld::getPositionIterations() const
{
    return positionIterations;
}

void PhysicsWorld::setWarmStarting(bool enabled)
{
    warmStartingEnabled = enabled;

    if (!warmStartingEnabled)
    {
        contactCache.clear();
    }
}

bool PhysicsWorld::isWarmStartingEnabled() const
{
    return warmStartingEnabled;
}

const PhysicsWorld::StepStats& PhysicsWorld::getLastStepStats() const
{
    return lastStepStats;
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
