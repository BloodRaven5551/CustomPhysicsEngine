
#include "Physics/PhysicsWorld.h"

#include <algorithm>
#include <cmath>
#include <functional>
#include <utility>

#include "Collision/BroadPhase.h"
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
    seed ^= std::hash<int>{}(key.manifoldIndex) +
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
      warmStartingEnabled(true),
      sleepingEnabled(true),
      linearSleepThreshold(0.02f),
      angularSleepThreshold(0.04f),
      timeToSleep(0.5f)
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
    // Propagate wakefulness through cached contacts so bodies supported by
    // a newly woken body also wake up before integration.
    if (sleepingEnabled)
    {
        bool wokeAny = true;
        while (wokeAny)
        {
            wokeAny = false;
            for (const auto& entry : contactCache)
            {
                RigidBody* bodyA = const_cast<RigidBody*>(entry.first.bodyA);
                RigidBody* bodyB = const_cast<RigidBody*>(entry.first.bodyB);

                if (bodyA != nullptr && bodyB != nullptr &&
                    bodyA->getInverseMass() > 0.0f &&
                    bodyB->getInverseMass() > 0.0f)
                {
                    if (bodyA->isAwake() && !bodyB->isAwake())
                    {
                        bodyB->setAwake(true);
                        wokeAny = true;
                    }
                    else if (bodyB->isAwake() && !bodyA->isAwake())
                    {
                        bodyA->setAwake(true);
                        wokeAny = true;
                    }
                }
            }
        }
    }

    // Apply gravity and rolling resistance to awake dynamic bodies.
    for (RigidBody* body : bodies)
    {
        if (body->getInverseMass() == 0.0f ||
            (sleepingEnabled && !body->isAwake()))
        {
            continue;
        }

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

    // Broad-phase sweep-and-prune followed by narrow-phase body-body checks,
    // propagating wake-ups across colliding chains on the same step.
    const std::vector<BroadPhasePair> candidatePairs =
        BroadPhase::findCandidatePairs(bodies);

    std::vector<bool> pairProcessed(candidatePairs.size(), false);
    bool wokeFromCollision = true;

    while (wokeFromCollision)
    {
        wokeFromCollision = false;

        for (size_t i = 0; i < candidatePairs.size(); ++i)
        {
            if (pairProcessed[i])
            {
                continue;
            }

            const BroadPhasePair& pair = candidatePairs[i];
            const bool aAwake = pair.bodyA->isAwake();
            const bool bAwake = pair.bodyB->isAwake();

            if (sleepingEnabled && !aAwake && !bAwake)
            {
                continue;
            }

            pairProcessed[i] = true;

            const ContactManifold manifold =
                CollisionDetector::getCollisionManifold(
                    *pair.bodyA,
                    *pair.bodyB
                );

            if (manifold.count > 0)
            {
                if (sleepingEnabled)
                {
                    if (!aAwake && pair.bodyA->getInverseMass() > 0.0f)
                    {
                        pair.bodyA->setAwake(true);
                        wokeFromCollision = true;
                    }
                    if (!bAwake && pair.bodyB->getInverseMass() > 0.0f)
                    {
                        pair.bodyB->setAwake(true);
                        wokeFromCollision = true;
                    }
                }

                for (int index = 0; index < manifold.count; ++index)
                {
                    Contact contact;
                    contact.bodyA = pair.bodyA;
                    contact.bodyB = pair.bodyB;
                    contact.manifoldIndex = index;
                    contact.collision = manifold.points[index];

                    contacts.push_back(contact);
                }
            }
        }
    }

    // Body-plane contacts (only for awake dynamic bodies).
    for (RigidBody* body : bodies)
    {
        if (body->getInverseMass() == 0.0f ||
            (sleepingEnabled && !body->isAwake()))
        {
            continue;
        }

        for (PlaneCollider* plane : planes)
        {
            const ContactManifold manifold =
                CollisionDetector::getPlaneCollisionManifold(
                    *body,
                    *plane
                );

            for (int index = 0; index < manifold.count; ++index)
            {
                Contact contact;
                contact.bodyA = body;
                contact.plane = plane;
                contact.manifoldIndex = index;
                contact.collision = manifold.points[index];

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

    // Prepare all contacts before warm-starting so cached impulses applied to
    // earlier contacts do not trigger spurious restitution on later contacts.
    StepStats stepStats;
    stepStats.broadPhasePairCount = candidatePairs.size();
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
    }

    if (warmStartingEnabled)
    {
        for (Contact& contact : contacts)
        {
            const ContactKey key{
                contact.bodyA,
                contact.bodyB,
                contact.plane,
                contact.manifoldIndex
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
            ContactManifold manifold;
            if (contact.bodyB != nullptr)
            {
                manifold = CollisionDetector::getCollisionManifold(
                    *contact.bodyA,
                    *contact.bodyB
                );
            }
            else if (contact.plane != nullptr)
            {
                manifold = CollisionDetector::getPlaneCollisionManifold(
                    *contact.bodyA,
                    *contact.plane
                );
            }

            if (contact.manifoldIndex < manifold.count)
            {
                contact.collision = manifold.points[contact.manifoldIndex];
                if (contact.collision.isColliding)
                {
                    ContactSolver::correctPosition(contact);
                }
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
                contact.plane,
                contact.manifoldIndex
            };

            nextCache[key] = CachedContactImpulse{
                contact.accumulatedNormalImpulse,
                contact.accumulatedTangentImpulse
            };
        }

        // Preserve cached impulses for contacts where both bodies remain asleep.
        if (sleepingEnabled)
        {
            for (const auto& entry : contactCache)
            {
                const bool aSleeping =
                    entry.first.bodyA == nullptr ||
                    entry.first.bodyA->getInverseMass() == 0.0f ||
                    !entry.first.bodyA->isAwake();
                const bool bSleeping =
                    entry.first.bodyB == nullptr ||
                    entry.first.bodyB->getInverseMass() == 0.0f ||
                    !entry.first.bodyB->isAwake();

                if (aSleeping && bSleeping)
                {
                    nextCache.try_emplace(entry.first, entry.second);
                }
            }
        }

        contactCache = std::move(nextCache);
    }
    else
    {
        contactCache.clear();
    }

    // Update sleep timers and sleep connected contact islands together so
    // resting stacks cannot wake themselves up in an alternating cycle.
    if (sleepingEnabled && deltaTime > 0.0f && !bodies.empty())
    {
        const float linearThresholdSq =
            linearSleepThreshold * linearSleepThreshold;

        const size_t bodyCount = bodies.size();
        std::vector<size_t> parent(bodyCount);
        std::vector<bool> bodyCanSleep(bodyCount, false);
        std::unordered_map<const RigidBody*, size_t> bodyIndices;
        bodyIndices.reserve(bodyCount);

        for (size_t i = 0; i < bodyCount; ++i)
        {
            parent[i] = i;
            RigidBody* body = bodies[i];
            bodyIndices.emplace(body, i);

            if (body->getInverseMass() == 0.0f || !body->isAwake())
            {
                continue;
            }

            if (body->canSleep() &&
                body->getVelocity().squaredMagnitude() <= linearThresholdSq &&
                std::fabs(body->getAngularVelocity()) <= angularSleepThreshold)
            {
                body->advanceSleepTimer(deltaTime);
                bodyCanSleep[i] = (body->getSleepTimer() >= timeToSleep);
            }
            else
            {
                body->resetSleepTimer();
            }
        }

        auto findRoot = [&parent](size_t index) -> size_t
        {
            while (parent[index] != index)
            {
                parent[index] = parent[parent[index]];
                index = parent[index];
            }
            return index;
        };

        for (const Contact& contact : contacts)
        {
            if (contact.bodyA == nullptr || contact.bodyB == nullptr ||
                contact.bodyA->getInverseMass() == 0.0f ||
                contact.bodyB->getInverseMass() == 0.0f)
            {
                continue;
            }

            const auto itA = bodyIndices.find(contact.bodyA);
            const auto itB = bodyIndices.find(contact.bodyB);
            if (itA != bodyIndices.end() && itB != bodyIndices.end())
            {
                const size_t rootA = findRoot(itA->second);
                const size_t rootB = findRoot(itB->second);
                if (rootA != rootB)
                {
                    parent[rootB] = rootA;
                }
            }
        }

        std::vector<bool> islandCanSleep(bodyCount, true);
        for (size_t i = 0; i < bodyCount; ++i)
        {
            const RigidBody* body = bodies[i];
            if (body->getInverseMass() == 0.0f || !body->isAwake())
            {
                continue;
            }

            if (!bodyCanSleep[i])
            {
                islandCanSleep[findRoot(i)] = false;
            }
        }

        for (size_t i = 0; i < bodyCount; ++i)
        {
            RigidBody* body = bodies[i];
            if (body->getInverseMass() == 0.0f || !body->isAwake())
            {
                continue;
            }

            if (islandCanSleep[findRoot(i)])
            {
                body->setAwake(false);
            }
        }
    }

    for (const RigidBody* body : bodies)
    {
        if (body->getInverseMass() > 0.0f && !body->isAwake())
        {
            stepStats.sleepingBodyCount++;
        }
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

void PhysicsWorld::setSleepingEnabled(bool enabled)
{
    sleepingEnabled = enabled;

    if (!sleepingEnabled)
    {
        for (RigidBody* body : bodies)
        {
            if (body->getInverseMass() > 0.0f)
            {
                body->setAwake(true);
            }
        }
    }
}

bool PhysicsWorld::isSleepingEnabled() const
{
    return sleepingEnabled;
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
