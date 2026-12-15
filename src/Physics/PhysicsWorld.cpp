
#include "Physics/PhysicsWorld.h"

#include <algorithm>
#include <cmath>
#include <functional>
#include <utility>

#include "Collision/BroadPhase.h"
#include "Collision/CollisionDetector.h"
#include "Collision/ContactSolver.h"

namespace
{
    template <typename JointT>
    std::vector<JointT*> prepareActiveJoints(
        const std::vector<JointT*>& joints,
        bool sleepingEnabled,
        float deltaTime
    )
    {
        std::vector<JointT*> active;
        active.reserve(joints.size());

        for (JointT* joint : joints)
        {
            if (!sleepingEnabled ||
                joint->getBodyA()->isAwake() ||
                joint->getBodyB()->isAwake())
            {
                joint->prepare(deltaTime);
                active.push_back(joint);
            }
        }
        return active;
    }

    template <typename JointT>
    void wakeMotorizedBodies(
        const std::vector<JointT*>& joints,
        float speedThreshold
    )
    {
        for (const JointT* joint : joints)
        {
            if (joint->isMotorEnabled() &&
                std::fabs(joint->getMotorSpeed()) > speedThreshold)
            {
                if (joint->getBodyA()->getInverseMass() > 0.0f &&
                    !joint->getBodyA()->isAwake())
                {
                    joint->getBodyA()->setAwake(true);
                }
                if (joint->getBodyB()->getInverseMass() > 0.0f &&
                    !joint->getBodyB()->isAwake())
                {
                    joint->getBodyB()->setAwake(true);
                }
            }
        }
    }

    template <typename JointT, typename Fn>
    void collectIgnoredJointPairs(
        const std::vector<JointT*>& joints,
        Fn&& appendPair
    )
    {
        for (const JointT* joint : joints)
        {
            if (!joint->shouldCollideConnected())
            {
                appendPair(joint->getBodyA(), joint->getBodyB());
            }
        }
    }

    bool needsContinuousCheck(const RigidBody& body, float remainingDt)
    {
        if (body.getInverseMass() <= 0.0f ||
            !body.isAwake() ||
            body.isSensor() ||
            remainingDt <= 0.0f)
        {
            return false;
        }

        const float linearTravel = body.getVelocity().magnitude() * remainingDt;
        const float angularTravel =
            std::fabs(body.getAngularVelocity()) *
            body.getBoundingRadius() *
            remainingDt;
        const float totalSweep = linearTravel + angularTravel;

        if (totalSweep <= 1e-4f)
        {
            return false;
        }

        if (body.isBullet())
        {
            return true;
        }

        const float minExtent = std::max(body.getMinimumExtent(), 1e-3f);
        return totalSweep > 0.5f * minExtent;
    }

    WorldAABB computeSweptBodyAABB(const RigidBody& body, float remainingDt)
    {
        WorldAABB box = BroadPhase::computeBodyAABB(body);

        if (body.getInverseMass() > 0.0f && body.isAwake() && remainingDt > 0.0f)
        {
            const Vector2 disp = body.getVelocity() * remainingDt;
            if (disp.x < 0.0f)
            {
                box.min.x += disp.x;
            }
            else
            {
                box.max.x += disp.x;
            }
            if (disp.y < 0.0f)
            {
                box.min.y += disp.y;
            }
            else
            {
                box.max.y += disp.y;
            }

            const float rotPad = std::min(
                std::fabs(body.getAngularVelocity()) *
                    remainingDt *
                    body.getBoundingRadius(),
                2.0f * body.getBoundingRadius()
            ) + 1e-3f;
            box.min.x -= rotPad;
            box.min.y -= rotPad;
            box.max.x += rotPad;
            box.max.y += rotPad;
        }

        return box;
    }
}

std::size_t PhysicsWorld::ContactKeyHash::operator()(
    const ContactKey& key
) const noexcept
{
    std::size_t seed = std::hash<const RigidBody*>{}(key.bodyA);
    seed ^= std::hash<const RigidBody*>{}(key.bodyB) +
        0x9e3779b9U + (seed << 6U) + (seed >> 2U);
    seed ^= std::hash<const PlaneCollider*>{}(key.plane) +
        0x9e3779b9U + (seed << 6U) + (seed >> 2U);
    seed ^= std::hash<std::uint32_t>{}(key.featureId) +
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
      softBodyIterations(8),
      warmStartingEnabled(true),
      sleepingEnabled(true),
      continuousCollisionEnabled(true),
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
        if (bodyProxies.find(body) == bodyProxies.end())
        {
            bodyProxies[body] = broadPhaseTree.createProxy(
                BroadPhase::computeBodyAABB(*body),
                body
            );
        }
    }
}

void PhysicsWorld::removeBody(RigidBody* body)
{
    if (body == nullptr)
    {
        return;
    }

    auto touchesBody = [body](const auto* joint)
    {
        return joint == nullptr ||
               joint->getBodyA() == body ||
               joint->getBodyB() == body;
    };

    // Wake neighboring bodies attached via joints or active contacts before detaching.
    auto wakeOther = [body](RigidBody* candidate)
    {
        if (candidate != nullptr &&
            candidate != body &&
            candidate->getInverseMass() > 0.0f)
        {
            candidate->setAwake(true);
        }
    };

    for (const auto& entry : contactCache)
    {
        if (entry.first.bodyA == body)
        {
            wakeOther(const_cast<RigidBody*>(entry.first.bodyB));
        }
        else if (entry.first.bodyB == body)
        {
            wakeOther(const_cast<RigidBody*>(entry.first.bodyA));
        }
    }

    for (auto it = contactCache.begin(); it != contactCache.end();)
    {
        if (it->first.bodyA == body || it->first.bodyB == body)
        {
            it = contactCache.erase(it);
        }
        else
        {
            ++it;
        }
    }

    auto eraseJointList = [&](auto& jointList)
    {
        std::erase_if(
            jointList,
            [&](auto* joint)
            {
                if (touchesBody(joint))
                {
                    if (joint != nullptr)
                    {
                        wakeOther(joint->getBodyA());
                        wakeOther(joint->getBodyB());
                    }
                    return true;
                }
                return false;
            }
        );
    };

    eraseJointList(distanceJoints);
    eraseJointList(revoluteJoints);
    eraseJointList(weldJoints);
    eraseJointList(prismaticJoints);
    eraseJointList(pulleyJoints);
    eraseJointList(wheelJoints);

    std::erase_if(
        gearJoints,
        [&](GearJoint* gear)
        {
            if (gear == nullptr)
            {
                return true;
            }
            const auto connected = gear->getConnectedBodies();
            for (RigidBody* candidate : connected)
            {
                if (candidate == body)
                {
                    for (RigidBody* neighbor : connected)
                    {
                        wakeOther(neighbor);
                    }
                    return true;
                }
            }
            return false;
        }
    );

    auto removeOverlap = [body](std::vector<SensorOverlapEvent>& events)
    {
        std::erase_if(
            events,
            [body](const SensorOverlapEvent& ev)
            {
                return ev.sensor == body || ev.other == body;
            }
        );
    };
    removeOverlap(activeSensorOverlaps);
    removeOverlap(sensorBeginEvents);
    removeOverlap(sensorEndEvents);

    auto removeCollision = [body](std::vector<CollisionEvent>& events)
    {
        std::erase_if(
            events,
            [body](const CollisionEvent& ev)
            {
                return ev.bodyA == body || ev.bodyB == body;
            }
        );
    };
    removeCollision(activeCollisionEvents);
    removeCollision(collisionBeginEvents);
    removeCollision(collisionEndEvents);

    const auto proxyIt = bodyProxies.find(body);
    if (proxyIt != bodyProxies.end())
    {
        broadPhaseTree.destroyProxy(proxyIt->second);
        bodyProxies.erase(proxyIt);
    }

    std::erase(bodies, body);
}

void PhysicsWorld::syncSpatialProxies(float velocityLeadTime) const
{
    for (RigidBody* body : bodies)
    {
        if (body == nullptr)
        {
            continue;
        }

        const WorldAABB tightAABB = BroadPhase::computeBodyAABB(*body);
        Vector2 displacement(0.0f, 0.0f);
        if (velocityLeadTime > 0.0f && !body->isStatic())
        {
            displacement = body->getVelocity() * velocityLeadTime;
        }

        auto proxyIt = bodyProxies.find(body);
        if (proxyIt == bodyProxies.end())
        {
            bodyProxies[body] = broadPhaseTree.createProxy(tightAABB, body);
        }
        else
        {
            broadPhaseTree.moveProxy(proxyIt->second, tightAABB, displacement);
        }
    }
}

void PhysicsWorld::wakeAllBodies()
{
    for (RigidBody* body : bodies)
    {
        if (body != nullptr && body->getInverseMass() > 0.0f)
        {
            body->setAwake(true);
        }
    }
}

void PhysicsWorld::addPlane(PlaneCollider* plane)
{
    if (plane != nullptr)
    {
        planes.push_back(plane);
    }
}

void PhysicsWorld::removePlane(PlaneCollider* plane)
{
    if (plane != nullptr)
    {
        std::erase(planes, plane);
    }
}

void PhysicsWorld::addDistanceJoint(DistanceJoint* joint)
{
    if (joint != nullptr)
    {
        distanceJoints.push_back(joint);
    }
}

void PhysicsWorld::removeDistanceJoint(DistanceJoint* joint)
{
    if (joint != nullptr)
    {
        std::erase(distanceJoints, joint);
    }
}

void PhysicsWorld::addRevoluteJoint(RevoluteJoint* joint)
{
    if (joint != nullptr)
    {
        revoluteJoints.push_back(joint);
    }
}

void PhysicsWorld::addWeldJoint(WeldJoint* joint)
{
    if (joint != nullptr)
    {
        weldJoints.push_back(joint);
    }
}

void PhysicsWorld::addPrismaticJoint(PrismaticJoint* joint)
{
    if (joint != nullptr)
    {
        prismaticJoints.push_back(joint);
    }
}

void PhysicsWorld::addPulleyJoint(PulleyJoint* joint)
{
    if (joint != nullptr)
    {
        pulleyJoints.push_back(joint);
    }
}

void PhysicsWorld::addGearJoint(GearJoint* joint)
{
    if (joint != nullptr)
    {
        gearJoints.push_back(joint);
    }
}

void PhysicsWorld::addWheelJoint(WheelJoint* joint)
{
    if (joint != nullptr)
    {
        wheelJoints.push_back(joint);
    }
}

void PhysicsWorld::addSoftBody(SoftBody* softBody)
{
    if (softBody != nullptr)
    {
        softBodies.push_back(softBody);
    }
}

void PhysicsWorld::removeSoftBody(SoftBody* softBody)
{
    if (softBody != nullptr)
    {
        std::erase(softBodies, softBody);
    }
}

const std::vector<DistanceJoint*>& PhysicsWorld::getDistanceJoints() const
{
    return distanceJoints;
}

const std::vector<RevoluteJoint*>& PhysicsWorld::getRevoluteJoints() const
{
    return revoluteJoints;
}

const std::vector<WeldJoint*>& PhysicsWorld::getWeldJoints() const
{
    return weldJoints;
}

const std::vector<PrismaticJoint*>& PhysicsWorld::getPrismaticJoints() const
{
    return prismaticJoints;
}

const std::vector<PulleyJoint*>& PhysicsWorld::getPulleyJoints() const
{
    return pulleyJoints;
}

const std::vector<GearJoint*>& PhysicsWorld::getGearJoints() const
{
    return gearJoints;
}

const std::vector<WheelJoint*>& PhysicsWorld::getWheelJoints() const
{
    return wheelJoints;
}

const std::vector<SoftBody*>& PhysicsWorld::getSoftBodies() const
{
    return softBodies;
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
    // Propagate wakefulness through cached contacts and active joints so bodies
    // connected to a newly woken body also wake up before integration.
    if (sleepingEnabled)
    {
        wakeMotorizedBodies(revoluteJoints, angularSleepThreshold);
        wakeMotorizedBodies(prismaticJoints, linearSleepThreshold);
        wakeMotorizedBodies(wheelJoints, angularSleepThreshold);

        auto wakePair = [](RigidBody* bodyA, RigidBody* bodyB) -> bool
        {
            if (bodyA == nullptr || bodyB == nullptr ||
                bodyA->getInverseMass() <= 0.0f ||
                bodyB->getInverseMass() <= 0.0f)
            {
                return false;
            }

            if (bodyA->isAwake() && !bodyB->isAwake())
            {
                bodyB->setAwake(true);
                return true;
            }
            if (bodyB->isAwake() && !bodyA->isAwake())
            {
                bodyA->setAwake(true);
                return true;
            }
            return false;
        };

        auto wakeJoints = [&wakePair](const auto& joints) -> bool
        {
            bool woke = false;
            for (const auto* joint : joints)
            {
                if (wakePair(joint->getBodyA(), joint->getBodyB()))
                {
                    woke = true;
                }
            }
            return woke;
        };

        bool wokeAny = true;
        while (wokeAny)
        {
            wokeAny = false;
            for (const auto& entry : contactCache)
            {
                if (wakePair(
                        const_cast<RigidBody*>(entry.first.bodyA),
                        const_cast<RigidBody*>(entry.first.bodyB)
                    ))
                {
                    wokeAny = true;
                }
            }

            wokeAny |= wakeJoints(distanceJoints);
            wokeAny |= wakeJoints(revoluteJoints);
            wokeAny |= wakeJoints(weldJoints);
            wokeAny |= wakeJoints(prismaticJoints);
            wokeAny |= wakeJoints(pulleyJoints);
            wokeAny |= wakeJoints(wheelJoints);

            for (const GearJoint* gear : gearJoints)
            {
                const auto connected = gear->getConnectedBodies();
                for (std::size_t idx = 1; idx < connected.size(); ++idx)
                {
                    if (wakePair(connected[0], connected[idx]))
                    {
                        wokeAny = true;
                    }
                }
            }
        }
    }

    // Apply gravity and rolling resistance, then integrate velocities.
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

        body->integrateVelocities(deltaTime);
    }

    // Build collision exclusion lookup for joints with collideConnected == false.
    auto makeOrderedPair = [](const RigidBody* a, const RigidBody* b)
    {
        return std::less<const RigidBody*>{}(b, a)
            ? std::pair<const RigidBody*, const RigidBody*>{ b, a }
            : std::pair<const RigidBody*, const RigidBody*>{ a, b };
    };

    std::vector<std::pair<const RigidBody*, const RigidBody*>> ignoredPairs;
    auto appendIgnored = [&ignoredPairs, &makeOrderedPair](
        const RigidBody* a,
        const RigidBody* b
    )
    {
        ignoredPairs.push_back(makeOrderedPair(a, b));
    };

    collectIgnoredJointPairs(distanceJoints, appendIgnored);
    collectIgnoredJointPairs(revoluteJoints, appendIgnored);
    collectIgnoredJointPairs(weldJoints, appendIgnored);
    collectIgnoredJointPairs(prismaticJoints, appendIgnored);
    collectIgnoredJointPairs(pulleyJoints, appendIgnored);
    collectIgnoredJointPairs(gearJoints, appendIgnored);
    collectIgnoredJointPairs(wheelJoints, appendIgnored);

    auto shouldIgnorePair = [&ignoredPairs, &makeOrderedPair](
        const RigidBody* a,
        const RigidBody* b
    )
    {
        if (ignoredPairs.empty())
        {
            return false;
        }
        const auto key = makeOrderedPair(a, b);
        return std::find(ignoredPairs.begin(), ignoredPairs.end(), key) !=
            ignoredPairs.end();
    };

    // Collect all contacts, collision events, and sensor overlaps for this physics step.
    std::vector<Contact> contacts;
    std::vector<SensorOverlapEvent> currentSensorOverlaps;
    std::vector<CollisionEvent> currentCollisionEvents;

    auto sameCollisionPair = [](
        const CollisionEvent& a,
        const CollisionEvent& b
    )
    {
        if (a.plane != b.plane)
        {
            return false;
        }
        if (a.plane != nullptr)
        {
            return a.bodyA == b.bodyA;
        }
        return (a.bodyA == b.bodyA && a.bodyB == b.bodyB) ||
               (a.bodyA == b.bodyB && a.bodyB == b.bodyA);
    };

    auto recordCollisionContact = [&](const Contact& contact)
    {
        if (!contact.collision.isColliding || contact.bodyA == nullptr)
        {
            return;
        }

        CollisionEvent candidate{
            contact.bodyA,
            contact.bodyB,
            contact.plane,
            contact.collision.contactPoint,
            contact.collision.normal,
            contact.accumulatedNormalImpulse,
            contact.accumulatedTangentImpulse
        };

        for (CollisionEvent& existing : currentCollisionEvents)
        {
            if (sameCollisionPair(existing, candidate))
            {
                if (std::fabs(candidate.normalImpulse) >=
                    std::fabs(existing.normalImpulse))
                {
                    existing = candidate;
                }
                return;
            }
        }
        currentCollisionEvents.push_back(candidate);
    };

    // Broad-phase dynamic BVH (fat AABBs + SAH + AVL balance) followed by narrow-phase
    // checks, propagating wake-ups across colliding chains on the same step.
    syncSpatialProxies(deltaTime);

    std::vector<WorldAABB> tightAABBs;
    tightAABBs.reserve(bodies.size());
    std::vector<int> proxyToBodyIndex(
        static_cast<std::size_t>(std::max(broadPhaseTree.getNodeCount(), 0)),
        -1
    );

    for (std::size_t i = 0; i < bodies.size(); ++i)
    {
        RigidBody* body = bodies[i];
        tightAABBs.push_back(BroadPhase::computeBodyAABB(*body));

        const auto proxyIt = bodyProxies.find(body);
        if (proxyIt != bodyProxies.end() &&
            proxyIt->second >= 0 &&
            static_cast<std::size_t>(proxyIt->second) < proxyToBodyIndex.size())
        {
            proxyToBodyIndex[static_cast<std::size_t>(proxyIt->second)] =
                static_cast<int>(i);
        }
    }

    std::vector<BroadPhasePair> candidatePairs;
    candidatePairs.reserve(bodies.size() * 2);

    for (std::size_t i = 0; i < bodies.size(); ++i)
    {
        RigidBody* bodyA = bodies[i];
        const WorldAABB& aabbA = tightAABBs[i];

        broadPhaseTree.query(
            aabbA,
            [&](int proxyId)
            {
                if (proxyId < 0 ||
                    static_cast<std::size_t>(proxyId) >= proxyToBodyIndex.size())
                {
                    return true;
                }
                const int j = proxyToBodyIndex[static_cast<std::size_t>(proxyId)];
                if (j <= static_cast<int>(i))
                {
                    return true;
                }
                if (aabbA.overlaps(tightAABBs[static_cast<std::size_t>(j)]))
                {
                    candidatePairs.push_back(BroadPhasePair{ bodyA, bodies[j] });
                }
                return true;
            }
        );
    }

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
            if (shouldIgnorePair(pair.bodyA, pair.bodyB) ||
                !shouldFiltersCollide(
                    pair.bodyA->getCollisionFilter(),
                    pair.bodyB->getCollisionFilter()
                ))
            {
                pairProcessed[i] = true;
                continue;
            }

            const bool involvesSensor =
                pair.bodyA->isSensor() || pair.bodyB->isSensor();
            if (!involvesSensor &&
                !pair.bodyA->isDynamic() &&
                !pair.bodyB->isDynamic())
            {
                pairProcessed[i] = true;
                continue;
            }

            const bool aAwake = pair.bodyA->isAwake();
            const bool bAwake = pair.bodyB->isAwake();

            if (sleepingEnabled && !aAwake && !bAwake && !involvesSensor)
            {
                continue;
            }

            pairProcessed[i] = true;

            if (involvesSensor)
            {
                if (CollisionDetector::getCollisionInfo(*pair.bodyA, *pair.bodyB)
                        .isColliding)
                {
                    if (pair.bodyA->isSensor())
                    {
                        currentSensorOverlaps.push_back(
                            SensorOverlapEvent{ pair.bodyA, pair.bodyB }
                        );
                    }
                    if (pair.bodyB->isSensor())
                    {
                        currentSensorOverlaps.push_back(
                            SensorOverlapEvent{ pair.bodyB, pair.bodyA }
                        );
                    }
                }
                continue;
            }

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

    // Body-plane contacts (only for awake non-sensor dynamic bodies passing filter).
    for (RigidBody* body : bodies)
    {
        if (body->getInverseMass() == 0.0f ||
            body->isSensor() ||
            (sleepingEnabled && !body->isAwake()))
        {
            continue;
        }

        for (PlaneCollider* plane : planes)
        {
            if (!shouldFiltersCollide(
                    body->getCollisionFilter(),
                    plane->getCollisionFilter()
                ))
            {
                continue;
            }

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

    // Apply PreSolve user hooks (contact filtering / conveyor tangent speed / overrides)
    // before preparing restitution targets and warm-start impulses.
    if (preSolveCallback)
    {
        std::erase_if(
            contacts,
            [this](Contact& contact)
            {
                ContactModification mod;
                preSolveCallback(contact, mod);
                if (!mod.enabled)
                {
                    return true;
                }
                contact.tangentSpeed = mod.tangentSpeed;
                contact.frictionOverride = mod.frictionOverride;
                contact.restitutionOverride = mod.restitutionOverride;
                return false;
            }
        );
    }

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

    // Prepare active joints and warm start both contacts and joints.
    std::vector<DistanceJoint*> activeDistanceJoints =
        prepareActiveJoints(distanceJoints, sleepingEnabled, deltaTime);
    std::vector<RevoluteJoint*> activeRevoluteJoints =
        prepareActiveJoints(revoluteJoints, sleepingEnabled, deltaTime);
    std::vector<WeldJoint*> activeWeldJoints =
        prepareActiveJoints(weldJoints, sleepingEnabled, deltaTime);
    std::vector<PrismaticJoint*> activePrismaticJoints =
        prepareActiveJoints(prismaticJoints, sleepingEnabled, deltaTime);
    std::vector<PulleyJoint*> activePulleyJoints =
        prepareActiveJoints(pulleyJoints, sleepingEnabled, deltaTime);
    std::vector<WheelJoint*> activeWheelJoints =
        prepareActiveJoints(wheelJoints, sleepingEnabled, deltaTime);
    std::vector<GearJoint*> activeGearJoints;
    activeGearJoints.reserve(gearJoints.size());
    for (GearJoint* gear : gearJoints)
    {
        const auto connected = gear->getConnectedBodies();
        bool anyAwake = !sleepingEnabled;
        if (!anyAwake)
        {
            for (const RigidBody* body : connected)
            {
                if (body != nullptr && body->isAwake())
                {
                    anyAwake = true;
                    break;
                }
            }
        }
        if (anyAwake)
        {
            gear->prepare(deltaTime);
            activeGearJoints.push_back(gear);
        }
    }

    if (warmStartingEnabled)
    {
        for (Contact& contact : contacts)
        {
            const ContactKey key{
                contact.bodyA,
                contact.bodyB,
                contact.plane,
                contact.collision.featureId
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

        for (DistanceJoint* joint : activeDistanceJoints) { joint->warmStart(dtScale); }
        for (RevoluteJoint* joint : activeRevoluteJoints) { joint->warmStart(dtScale); }
        for (WeldJoint* joint : activeWeldJoints) { joint->warmStart(dtScale); }
        for (PrismaticJoint* joint : activePrismaticJoints) { joint->warmStart(dtScale); }
        for (PulleyJoint* joint : activePulleyJoints) { joint->warmStart(dtScale); }
        for (WheelJoint* joint : activeWheelJoints) { joint->warmStart(dtScale); }
        for (GearJoint* joint : activeGearJoints) { joint->warmStart(dtScale); }
    }

    if (stepStats.activeContactCount > 0)
    {
        stepStats.averagePenetration =
            totalPenetration /
            static_cast<float>(stepStats.activeContactCount);
    }

    // Iteratively solve normal/friction contact impulses and bilateral joints.
    for (int iteration = 0; iteration < solverIterations; iteration++)
    {
        for (std::size_t idx = 0; idx < contacts.size();)
        {
            if (idx + 1 < contacts.size() &&
                contacts[idx].bodyA == contacts[idx + 1].bodyA &&
                contacts[idx].bodyB == contacts[idx + 1].bodyB &&
                contacts[idx].plane == contacts[idx + 1].plane &&
                contacts[idx].collision.normal.dot(contacts[idx + 1].collision.normal) > 0.99f)
            {
                ContactSolver::solveNormalImpulsePair(contacts[idx], contacts[idx + 1]);
                ContactSolver::solveFrictionImpulse(contacts[idx]);
                ContactSolver::solveFrictionImpulse(contacts[idx + 1]);
                idx += 2;
            }
            else
            {
                ContactSolver::solveNormalImpulse(contacts[idx]);
                ContactSolver::solveFrictionImpulse(contacts[idx]);
                idx += 1;
            }
        }

            for (DistanceJoint* joint : activeDistanceJoints) { joint->solveVelocity(); }
        for (RevoluteJoint* joint : activeRevoluteJoints) { joint->solveVelocity(); }
        for (WeldJoint* joint : activeWeldJoints) { joint->solveVelocity(); }
        for (PrismaticJoint* joint : activePrismaticJoints) { joint->solveVelocity(); }
        for (PulleyJoint* joint : activePulleyJoints) { joint->solveVelocity(); }
        for (WheelJoint* joint : activeWheelJoints) { joint->solveVelocity(); }
        for (GearJoint* joint : activeGearJoints) { joint->solveVelocity(); }
    }

    auto wakeJointPair = [](RigidBody* bodyA, RigidBody* bodyB)
    {
        if (bodyA != nullptr && bodyA->isDynamic())
        {
            bodyA->setAwake(true);
        }
        if (bodyB != nullptr && bodyB->isDynamic())
        {
            bodyB->setAwake(true);
        }
    };

    for (DistanceJoint* joint : activeDistanceJoints)
    {
        if (joint->evaluateBreakage(deltaTime))
        {
            wakeJointPair(joint->getBodyA(), joint->getBodyB());
        }
    }
    for (RevoluteJoint* joint : activeRevoluteJoints)
    {
        if (joint->evaluateBreakage(deltaTime))
        {
            wakeJointPair(joint->getBodyA(), joint->getBodyB());
        }
    }
    for (WeldJoint* joint : activeWeldJoints)
    {
        if (joint->evaluateBreakage(deltaTime))
        {
            wakeJointPair(joint->getBodyA(), joint->getBodyB());
        }
    }

    lastContactDebugInfo.clear();
    lastContactDebugInfo.reserve(contacts.size());
    for (const Contact& contact : contacts)
    {
        if (contact.collision.isColliding)
        {
            lastContactDebugInfo.push_back(ContactDebugInfo{
                contact.collision.contactPoint,
                contact.collision.normal,
                contact.collision.penetration,
                contact.accumulatedNormalImpulse
            });
            recordCollisionContact(contact);
        }
    }

    // Continuous collision detection (swept Time-of-Impact substepping)
    // catches fast projectiles and thin-wall impacts before full integration.
    std::vector<float> bodyTime(bodies.size(), 0.0f);

    if (continuousCollisionEnabled && deltaTime > 0.0f && !bodies.empty())
    {
        constexpr int kMaxToiEvents = 16;
        constexpr std::size_t kInvalidIndex = static_cast<std::size_t>(-1);

        for (int toiEvent = 0; toiEvent < kMaxToiEvents; ++toiEvent)
        {
            std::vector<bool> bodyNeedsCcd(bodies.size(), false);
            bool anyNeedsCcd = false;

            for (std::size_t i = 0; i < bodies.size(); ++i)
            {
                const float remDt = (1.0f - bodyTime[i]) * deltaTime;
                if (needsContinuousCheck(*bodies[i], remDt))
                {
                    bodyNeedsCcd[i] = true;
                    anyNeedsCcd = true;
                }
            }

            if (!anyNeedsCcd)
            {
                break;
            }

            std::vector<WorldAABB> sweptBoxes(bodies.size());
            for (std::size_t i = 0; i < bodies.size(); ++i)
            {
                const float remDt = (1.0f - bodyTime[i]) * deltaTime;
                sweptBoxes[i] = computeSweptBodyAABB(*bodies[i], remDt);
            }

            float bestT = 1.0001f;
            std::size_t bestIdxA = kInvalidIndex;
            std::size_t bestIdxB = kInvalidIndex;
            PlaneCollider* bestPlane = nullptr;

            for (std::size_t i = 0; i < bodies.size(); ++i)
            {
                if (!bodyNeedsCcd[i])
                {
                    continue;
                }

                RigidBody* bodyA = bodies[i];
                const float tA = bodyTime[i];

                for (std::size_t j = 0; j < bodies.size(); ++j)
                {
                    if (j == i || (j < i && bodyNeedsCcd[j]))
                    {
                        continue;
                    }

                    RigidBody* bodyB = bodies[j];
                    if (bodyB->isSensor() ||
                        shouldIgnorePair(bodyA, bodyB) ||
                        !shouldFiltersCollide(
                            bodyA->getCollisionFilter(),
                            bodyB->getCollisionFilter()
                        ))
                    {
                        continue;
                    }

                    if (!sweptBoxes[i].overlaps(sweptBoxes[j]))
                    {
                        continue;
                    }

                    const float tB =
                        (bodyB->getInverseMass() > 0.0f && bodyB->isAwake())
                            ? bodyTime[j]
                            : tA;
                    const float tStart = std::max(tA, tB);
                    if (tStart >= 1.0f - 1e-5f)
                    {
                        continue;
                    }

                    RigidBody probeA = *bodyA;
                    if (tStart > tA)
                    {
                        probeA.integratePositions((tStart - tA) * deltaTime);
                    }

                    RigidBody probeB = *bodyB;
                    const bool bDynamicAwake =
                        bodyB->getInverseMass() > 0.0f && bodyB->isAwake();
                    if (bDynamicAwake && tStart > bodyTime[j])
                    {
                        probeB.integratePositions((tStart - bodyTime[j]) * deltaTime);
                    }

                    const float remDt = (1.0f - tStart) * deltaTime;
                    const Vector2 dispA = bodyA->getVelocity() * remDt;
                    const float angA = bodyA->getAngularVelocity() * remDt;
                    const Vector2 dispB =
                        bDynamicAwake ? bodyB->getVelocity() * remDt : Vector2(0.0f, 0.0f);
                    const float angB =
                        bDynamicAwake ? bodyB->getAngularVelocity() * remDt : 0.0f;

                    const TimeOfImpactResult toi =
                        CollisionDetector::computeTimeOfImpact(
                            probeA,
                            dispA,
                            angA,
                            probeB,
                            dispB,
                            angB
                        );

                    if (toi.state == TimeOfImpactResult::State::Touching)
                    {
                        const float globalT = tStart + toi.t * (1.0f - tStart);
                        if (globalT < bestT && globalT <= 1.0f)
                        {
                            bestT = globalT;
                            bestIdxA = i;
                            bestIdxB = j;
                            bestPlane = nullptr;
                        }
                    }
                }

                for (PlaneCollider* plane : planes)
                {
                    if (!shouldFiltersCollide(
                            bodyA->getCollisionFilter(),
                            plane->getCollisionFilter()
                        ))
                    {
                        continue;
                    }

                    const float remDt = (1.0f - tA) * deltaTime;
                    const TimeOfImpactResult toi =
                        CollisionDetector::computePlaneTimeOfImpact(
                            *bodyA,
                            bodyA->getVelocity() * remDt,
                            bodyA->getAngularVelocity() * remDt,
                            *plane
                        );

                    if (toi.state == TimeOfImpactResult::State::Touching)
                    {
                        const float globalT = tA + toi.t * (1.0f - tA);
                        if (globalT < bestT && globalT <= 1.0f)
                        {
                            bestT = globalT;
                            bestIdxA = i;
                            bestIdxB = kInvalidIndex;
                            bestPlane = plane;
                        }
                    }
                }
            }

            if (bestIdxA == kInvalidIndex)
            {
                break;
            }

            RigidBody* hitA = bodies[bestIdxA];
            hitA->integratePositions((bestT - bodyTime[bestIdxA]) * deltaTime);
            bodyTime[bestIdxA] = bestT;

            ContactManifold manifold;
            RigidBody* hitB = nullptr;
            if (bestIdxB != kInvalidIndex)
            {
                hitB = bodies[bestIdxB];
                if (!hitB->isStatic())
                {
                    if (hitB->isDynamic() && sleepingEnabled && !hitB->isAwake())
                    {
                        hitB->setAwake(true);
                    }
                    else
                    {
                        hitB->integratePositions((bestT - bodyTime[bestIdxB]) * deltaTime);
                    }
                    bodyTime[bestIdxB] = bestT;
                }

                manifold = CollisionDetector::getCollisionManifold(*hitA, *hitB);
            }
            else if (bestPlane != nullptr)
            {
                manifold = CollisionDetector::getPlaneCollisionManifold(*hitA, *bestPlane);
            }

            if (manifold.count == 0)
            {
                continue;
            }

            std::vector<Contact> toiContacts;
            toiContacts.reserve(manifold.count);
            for (int index = 0; index < manifold.count; ++index)
            {
                Contact contact;
                contact.bodyA = hitA;
                contact.bodyB = hitB;
                contact.plane = bestPlane;
                contact.manifoldIndex = index;
                contact.collision = manifold.points[index];

                if (preSolveCallback)
                {
                    ContactModification mod;
                    preSolveCallback(contact, mod);
                    if (!mod.enabled)
                    {
                        continue;
                    }
                    contact.tangentSpeed = mod.tangentSpeed;
                    contact.frictionOverride = mod.frictionOverride;
                    contact.restitutionOverride = mod.restitutionOverride;
                }

                ContactSolver::prepareContact(contact, gravity, deltaTime);
                toiContacts.push_back(contact);
            }

            if (toiContacts.empty())
            {
                continue;
            }

            for (int iteration = 0; iteration < solverIterations; ++iteration)
            {
                for (Contact& contact : toiContacts)
                {
                    ContactSolver::solveNormalImpulse(contact);
                    ContactSolver::solveFrictionImpulse(contact);
                }
            }

            for (const Contact& contact : toiContacts)
            {
                lastContactDebugInfo.push_back(ContactDebugInfo{
                    contact.collision.contactPoint,
                    contact.collision.normal,
                    contact.collision.penetration,
                    contact.accumulatedNormalImpulse
                });
                recordCollisionContact(contact);
            }

            stepStats.continuousCollisionCount++;
            stepStats.activeContactCount += toiContacts.size();
        }
    }

    // Integrate positions using constraint-resolved velocities for remaining dt.
    for (std::size_t i = 0; i < bodies.size(); ++i)
    {
        RigidBody* body = bodies[i];
        if (body->isStatic() ||
            (body->isDynamic() && sleepingEnabled && !body->isAwake()))
        {
            continue;
        }

        const float remainingDt = (1.0f - bodyTime[i]) * deltaTime;
        if (remainingDt > 0.0f)
        {
            body->integratePositions(remainingDt);
        }
    }

    // Iteratively correct contact overlaps and joint positional drift.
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

            const CollisionInfo* matchedPoint = nullptr;
            for (int index = 0; index < manifold.count; ++index)
            {
                if (manifold.points[index].featureId == contact.collision.featureId)
                {
                    matchedPoint = &manifold.points[index];
                    break;
                }
            }
            if (matchedPoint == nullptr && contact.manifoldIndex < manifold.count)
            {
                matchedPoint = &manifold.points[contact.manifoldIndex];
            }

            if (matchedPoint != nullptr)
            {
                contact.collision = *matchedPoint;
                if (contact.collision.isColliding)
                {
                    ContactSolver::correctPosition(contact);
                }
            }
        }

        for (DistanceJoint* joint : activeDistanceJoints) { joint->solvePosition(); }
        for (RevoluteJoint* joint : activeRevoluteJoints) { joint->solvePosition(); }
        for (WeldJoint* joint : activeWeldJoints) { joint->solvePosition(); }
        for (PrismaticJoint* joint : activePrismaticJoints) { joint->solvePosition(); }
        for (PulleyJoint* joint : activePulleyJoints) { joint->solvePosition(); }
        for (WheelJoint* joint : activeWheelJoints) { joint->solvePosition(); }
        for (GearJoint* joint : activeGearJoints) { joint->solvePosition(); }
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
                contact.collision.featureId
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

    // Update Verlet / Position-Based soft bodies and two-way rigid coupling.
    if (!softBodies.empty() && deltaTime > 0.0f)
    {
        for (SoftBody* sb : softBodies)
        {
            if (sb != nullptr)
            {
                sb->integrateVerlet(gravity, deltaTime);
            }
        }

        std::vector<WorldAABB> rigidBounds;
        rigidBounds.reserve(bodies.size());
        for (const RigidBody* body : bodies)
        {
            rigidBounds.push_back(
                body != nullptr ? BroadPhase::computeBodyAABB(*body) : WorldAABB{}
            );
        }

        const int sbPasses = std::max(softBodyIterations, 1);
        for (int sbIter = 0; sbIter < sbPasses; ++sbIter)
        {
            for (SoftBody* sb : softBodies)
            {
                if (sb == nullptr)
                {
                    continue;
                }

                sb->solveConstraints(1);

                auto& particles = sb->getParticles();
                const CollisionFilter& sbFilter = sb->getCollisionFilter();
                const float sbFriction = sb->getFriction();
                const float sbRestitution = sb->getRestitution();

                for (SoftBodyParticle& p : particles)
                {
                    if (p.inverseMass <= 0.0f)
                    {
                        continue;
                    }

                    // Collide soft particle against filtered static planes.
                    for (const PlaneCollider* plane : planes)
                    {
                        if (plane == nullptr ||
                            !shouldFiltersCollide(sbFilter, plane->getCollisionFilter()))
                        {
                            continue;
                        }

                        const Vector2 n = plane->getNormal();
                        const float sd = p.position.dot(n) - plane->getDistance();
                        if (sd < p.radius)
                        {
                            const float pen = p.radius - sd;
                            p.position += n * pen;

                            if (sbIter == 0 && sbFriction > 0.0f)
                            {
                                const Vector2 disp = p.position - p.previousPosition;
                                const Vector2 tangent(-n.y, n.x);
                                const float tDisp = disp.dot(tangent);
                                p.previousPosition += tangent * (tDisp * sbFriction);
                            }
                        }
                    }

                    // Two-way coupling against rigid bodies (skipping sensors/filtered pairs).
                    for (std::size_t bIdx = 0; bIdx < bodies.size(); ++bIdx)
                    {
                        RigidBody* rigidBody = bodies[bIdx];
                        if (rigidBody == nullptr ||
                            rigidBody->isSensor() ||
                            !shouldFiltersCollide(sbFilter, rigidBody->getCollisionFilter()))
                        {
                            continue;
                        }

                        const WorldAABB& box = rigidBounds[bIdx];
                        if (p.position.x + p.radius < box.min.x ||
                            p.position.x - p.radius > box.max.x ||
                            p.position.y + p.radius < box.min.y ||
                            p.position.y - p.radius > box.max.y)
                        {
                            continue;
                        }

                        const RigidBody probeSphere(p.mass, p.position, p.radius);
                        const CollisionInfo info =
                            CollisionDetector::getCollisionInfo(probeSphere, *rigidBody);
                        if (!info.isColliding || info.penetration <= 0.0f)
                        {
                            continue;
                        }

                        const Vector2 armB = info.contactPoint - rigidBody->getPosition();
                        const float crB = armB.cross(info.normal);
                        const float effInvMassB =
                            rigidBody->getInverseMass() +
                            crB * crB * rigidBody->getInverseMomentOfInertia();
                        const float totalInv = p.inverseMass + effInvMassB;
                        if (totalInv <= 0.0f)
                        {
                            continue;
                        }

                        if (sleepingEnabled &&
                            rigidBody->getInverseMass() > 0.0f &&
                            !rigidBody->isAwake())
                        {
                            rigidBody->setAwake(true);
                        }

                        if (sbIter == 0 && rigidBody->getInverseMass() > 0.0f)
                        {
                            const Vector2 vP = (p.position - p.previousPosition) / deltaTime;
                            const Vector2 vB = rigidBody->getVelocity() +
                                Vector2(-armB.y, armB.x) * rigidBody->getAngularVelocity();
                            const float vRel = (vP - vB).dot(info.normal);

                            if (vRel > 0.0f)
                            {
                                const float e = std::min(sbRestitution, rigidBody->getRestitution());
                                const float impulseMag = (1.0f + e) * vRel / totalInv;
                                const Vector2 impulse = info.normal * impulseMag;

                                rigidBody->setVelocity(
                                    rigidBody->getVelocity() +
                                    impulse * rigidBody->getInverseMass()
                                );
                                rigidBody->setAngularVelocity(
                                    rigidBody->getAngularVelocity() +
                                    armB.cross(impulse) *
                                        rigidBody->getInverseMomentOfInertia()
                                );
                            }
                        }

                        p.position -= info.normal *
                            (info.penetration * (p.inverseMass / totalInv));

                        if (rigidBody->getInverseMass() > 0.0f)
                        {
                            const float pushB =
                                info.penetration * (rigidBody->getInverseMass() / totalInv) * 0.25f;
                            rigidBody->setPosition(
                                rigidBody->getPosition() + info.normal * pushB
                            );
                            rigidBounds[bIdx].min += info.normal * pushB;
                            rigidBounds[bIdx].max += info.normal * pushB;
                        }

                        if (sbIter == 0 && sbFriction > 0.0f)
                        {
                            const Vector2 disp = p.position - p.previousPosition;
                            const Vector2 tangent(-info.normal.y, info.normal.x);
                            const float tDisp = disp.dot(tangent);
                            p.previousPosition += tangent * (tDisp * sbFriction);
                        }
                    }
                }
            }
        }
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

        auto unionDynamicPair = [&bodyIndices, &findRoot, &parent](
            const RigidBody* bodyA,
            const RigidBody* bodyB
        )
        {
            if (bodyA == nullptr || bodyB == nullptr ||
                bodyA->getInverseMass() == 0.0f ||
                bodyB->getInverseMass() == 0.0f)
            {
                return;
            }

            const auto itA = bodyIndices.find(bodyA);
            const auto itB = bodyIndices.find(bodyB);
            if (itA != bodyIndices.end() && itB != bodyIndices.end())
            {
                const size_t rootA = findRoot(itA->second);
                const size_t rootB = findRoot(itB->second);
                if (rootA != rootB)
                {
                    parent[rootB] = rootA;
                }
            }
        };

        for (const Contact& contact : contacts)
        {
            unionDynamicPair(contact.bodyA, contact.bodyB);
        }

        auto linkJoints = [&unionDynamicPair](const auto& joints)
        {
            for (const auto* joint : joints)
            {
                unionDynamicPair(joint->getBodyA(), joint->getBodyB());
            }
        };

        auto preventSleepOnMotors = [&bodyIndices, &bodyCanSleep](
            const auto& joints,
            float threshold
        )
        {
            for (const auto* joint : joints)
            {
                if (joint->isMotorEnabled() &&
                    std::fabs(joint->getMotorSpeed()) > threshold)
                {
                    const auto itA = bodyIndices.find(joint->getBodyA());
                    const auto itB = bodyIndices.find(joint->getBodyB());
                    if (itA != bodyIndices.end())
                    {
                        bodyCanSleep[itA->second] = false;
                    }
                    if (itB != bodyIndices.end())
                    {
                        bodyCanSleep[itB->second] = false;
                    }
                }
            }
        };

        linkJoints(distanceJoints);
        linkJoints(revoluteJoints);
        linkJoints(weldJoints);
        linkJoints(prismaticJoints);
        linkJoints(pulleyJoints);
        linkJoints(wheelJoints);
        for (const GearJoint* gear : gearJoints)
        {
            const auto connected = gear->getConnectedBodies();
            for (std::size_t idx = 1; idx < connected.size(); ++idx)
            {
                unionDynamicPair(connected[0], connected[idx]);
            }
        }

        preventSleepOnMotors(revoluteJoints, angularSleepThreshold);
        preventSleepOnMotors(prismaticJoints, linearSleepThreshold);
        preventSleepOnMotors(wheelJoints, angularSleepThreshold);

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

    // Diff current vs previous sensor overlaps to emit Begin and End trigger events.
    sensorBeginEvents.clear();
    sensorEndEvents.clear();

    auto containsEvent = [](
        const std::vector<SensorOverlapEvent>& list,
        const SensorOverlapEvent& target
    )
    {
        return std::find(list.begin(), list.end(), target) != list.end();
    };

    for (const SensorOverlapEvent& event : currentSensorOverlaps)
    {
        if (!containsEvent(activeSensorOverlaps, event))
        {
            sensorBeginEvents.push_back(event);
        }
    }
    for (const SensorOverlapEvent& event : activeSensorOverlaps)
    {
        if (!containsEvent(currentSensorOverlaps, event))
        {
            sensorEndEvents.push_back(event);
        }
    }

    activeSensorOverlaps = std::move(currentSensorOverlaps);
    stepStats.activeSensorOverlapCount = activeSensorOverlaps.size();

    // Diff current vs previous physical collisions to emit Begin and End impact events.
    collisionBeginEvents.clear();
    collisionEndEvents.clear();

    auto containsCollisionPair = [&sameCollisionPair](
        const std::vector<CollisionEvent>& list,
        const CollisionEvent& target
    )
    {
        return std::any_of(
            list.begin(),
            list.end(),
            [&](const CollisionEvent& entry)
            {
                return sameCollisionPair(entry, target);
            }
        );
    };

    auto shouldPersistWhileAsleep = [&](const CollisionEvent& ev)
    {
        if (!sleepingEnabled || ev.bodyA == nullptr)
        {
            return false;
        }
        if (ev.plane != nullptr &&
            std::find(planes.begin(), planes.end(), ev.plane) == planes.end())
        {
            return false;
        }
        const bool aResting = ev.bodyA->isDynamic() && !ev.bodyA->isAwake();
        const bool bRestingOrStatic =
            (ev.bodyB == nullptr) ||
            ev.bodyB->isStatic() ||
            (ev.bodyB->isDynamic() && !ev.bodyB->isAwake());
        const bool bAsleepDynamic =
            (ev.bodyB != nullptr && ev.bodyB->isDynamic() && !ev.bodyB->isAwake());
        const bool aStatic = ev.bodyA->isStatic();
        return (aResting && bRestingOrStatic) || (bAsleepDynamic && aStatic);
    };

    // Preserve active contacts for resting sleeping pairs skipped by awake-only narrow phase.
    for (const CollisionEvent& ev : activeCollisionEvents)
    {
        if (!containsCollisionPair(currentCollisionEvents, ev) &&
            shouldPersistWhileAsleep(ev))
        {
            CollisionEvent persisted = ev;
            persisted.normalImpulse = 0.0f;
            persisted.tangentImpulse = 0.0f;
            currentCollisionEvents.push_back(persisted);
        }
    }

    for (const CollisionEvent& ev : currentCollisionEvents)
    {
        if (!containsCollisionPair(activeCollisionEvents, ev))
        {
            collisionBeginEvents.push_back(ev);
            if (collisionCallback)
            {
                collisionCallback(ev, true);
            }
        }
    }
    for (const CollisionEvent& ev : activeCollisionEvents)
    {
        if (!containsCollisionPair(currentCollisionEvents, ev))
        {
            collisionEndEvents.push_back(ev);
            if (collisionCallback)
            {
                collisionCallback(ev, false);
            }
        }
    }
    activeCollisionEvents = std::move(currentCollisionEvents);

    // Keep BVH synchronized with final post-step positions for external spatial queries.
    syncSpatialProxies(0.0f);

    lastStepStats = stepStats;
    previousDeltaTime = deltaTime;
}

void PhysicsWorld::setGravity(const Vector2& newGravity)
{
    gravity = newGravity;
}

const Vector2& PhysicsWorld::getGravity() const
{
    return gravity;
}

void PhysicsWorld::setSolverIterations(int iterations)
{
    solverIterations = std::max(iterations, 1);
}

int PhysicsWorld::getSolverIterations() const
{
    return solverIterations;
}

void PhysicsWorld::setPositionIterations(int iterations)
{
    positionIterations = std::max(iterations, 1);
}

int PhysicsWorld::getPositionIterations() const
{
    return positionIterations;
}

void PhysicsWorld::setSoftBodyIterations(int iterations)
{
    softBodyIterations = std::max(iterations, 1);
}

int PhysicsWorld::getSoftBodyIterations() const
{
    return softBodyIterations;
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

void PhysicsWorld::setContinuousCollisionEnabled(bool enabled)
{
    continuousCollisionEnabled = enabled;
}

bool PhysicsWorld::isContinuousCollisionEnabled() const
{
    return continuousCollisionEnabled;
}

const PhysicsWorld::StepStats& PhysicsWorld::getLastStepStats() const
{
    return lastStepStats;
}

const std::vector<PhysicsWorld::ContactDebugInfo>&
PhysicsWorld::getLastContactDebugInfo() const
{
    return lastContactDebugInfo;
}

const std::vector<PhysicsWorld::SensorOverlapEvent>&
PhysicsWorld::getActiveSensorOverlaps() const
{
    return activeSensorOverlaps;
}

const std::vector<PhysicsWorld::SensorOverlapEvent>&
PhysicsWorld::getSensorBeginEvents() const
{
    return sensorBeginEvents;
}

const std::vector<PhysicsWorld::SensorOverlapEvent>&
PhysicsWorld::getSensorEndEvents() const
{
    return sensorEndEvents;
}

const std::vector<PhysicsWorld::CollisionEvent>&
PhysicsWorld::getCollisionBeginEvents() const
{
    return collisionBeginEvents;
}

const std::vector<PhysicsWorld::CollisionEvent>&
PhysicsWorld::getCollisionStayEvents() const
{
    return activeCollisionEvents;
}

const std::vector<PhysicsWorld::CollisionEvent>&
PhysicsWorld::getCollisionEndEvents() const
{
    return collisionEndEvents;
}

void PhysicsWorld::setCollisionCallback(CollisionCallback callback)
{
    collisionCallback = std::move(callback);
}

void PhysicsWorld::setPreSolveCallback(PreSolveCallback callback)
{
    preSolveCallback = std::move(callback);
}

const DynamicAABBTree& PhysicsWorld::getBroadPhaseTree() const
{
    syncSpatialProxies(0.0f);
    return broadPhaseTree;
}

RigidBody* PhysicsWorld::findBodyAtPoint(
    const Vector2& worldPoint,
    bool includeStatic
) const
{
    syncSpatialProxies(0.0f);

    const WorldAABB pointAABB{ worldPoint, worldPoint };
    std::vector<RigidBody*> candidates;
    broadPhaseTree.query(
        pointAABB,
        [this, &candidates](int proxyId)
        {
            RigidBody* body =
                static_cast<RigidBody*>(broadPhaseTree.getUserData(proxyId));
            if (body != nullptr)
            {
                candidates.push_back(body);
            }
            return true;
        }
    );

    if (candidates.empty())
    {
        return nullptr;
    }

    // Preserve topmost/last-added pick ordering when multiple bodies overlap.
    for (auto it = bodies.rbegin(); it != bodies.rend(); ++it)
    {
        RigidBody* body = *it;
        if (body == nullptr)
        {
            continue;
        }
        if (!includeStatic && body->getInverseMass() == 0.0f)
        {
            continue;
        }
        if (std::find(candidates.begin(), candidates.end(), body) ==
            candidates.end())
        {
            continue;
        }
        if (CollisionDetector::isPointInsideBody(*body, worldPoint))
        {
            return body;
        }
    }
    return nullptr;
}

namespace
{
    bool passesSpatialFilter(
        const CollisionFilter& filter,
        bool isSensor,
        std::uint16_t collisionMask,
        bool includeSensors
    )
    {
        if (!includeSensors && isSensor)
        {
            return false;
        }
        return (filter.categoryBits & collisionMask) != 0U;
    }

    template <typename Visitor>
    void visitRaycastHits(
        const DynamicAABBTree& broadPhaseTree,
        const std::vector<PlaneCollider*>& planes,
        const Vector2& start,
        const Vector2& end,
        bool includePlanes,
        bool includeStatic,
        std::uint16_t collisionMask,
        bool includeSensors,
        bool clipRayToHits,
        Visitor&& onHit
    )
    {
        const Vector2 rayDelta = end - start;
        broadPhaseTree.raycast(
            start,
            end,
            [&](int proxyId, float currentMaxFraction) -> float
            {
                RigidBody* body = static_cast<RigidBody*>(
                    broadPhaseTree.getUserData(proxyId)
                );
                if (body == nullptr)
                {
                    return currentMaxFraction;
                }
                if (!includeStatic && body->getInverseMass() == 0.0f)
                {
                    return currentMaxFraction;
                }
                if (!passesSpatialFilter(
                        body->getCollisionFilter(),
                        body->isSensor(),
                        collisionMask,
                        includeSensors
                    ))
                {
                    return currentMaxFraction;
                }

                const Vector2 clippedEnd = start + rayDelta * currentMaxFraction;
                const WorldAABB clippedRayBounds{
                    Vector2(
                        std::min(start.x, clippedEnd.x),
                        std::min(start.y, clippedEnd.y)
                    ),
                    Vector2(
                        std::max(start.x, clippedEnd.x),
                        std::max(start.y, clippedEnd.y)
                    )
                };
                if (!BroadPhase::computeBodyAABB(*body).overlaps(clippedRayBounds))
                {
                    return currentMaxFraction;
                }

                const RaycastHit candidate =
                    CollisionDetector::raycastBody(*body, start, end);
                if (candidate.hit && candidate.fraction <= currentMaxFraction)
                {
                    onHit(candidate);
                    if (clipRayToHits)
                    {
                        return candidate.fraction;
                    }
                }
                return currentMaxFraction;
            }
        );

        if (includePlanes)
        {
            for (const PlaneCollider* plane : planes)
            {
                if (plane == nullptr)
                {
                    continue;
                }
                if ((plane->getCollisionFilter().categoryBits & collisionMask) == 0U)
                {
                    continue;
                }
                const RaycastHit candidate =
                    CollisionDetector::raycastPlane(*plane, start, end);
                if (candidate.hit)
                {
                    onHit(candidate);
                }
            }
        }
    }
}

RaycastHit PhysicsWorld::raycast(
    const Vector2& start,
    const Vector2& end,
    bool includePlanes,
    bool includeStatic,
    std::uint16_t collisionMask,
    bool includeSensors
) const
{
    syncSpatialProxies(0.0f);

    RaycastHit closest;
    visitRaycastHits(
        broadPhaseTree,
        planes,
        start,
        end,
        includePlanes,
        includeStatic,
        collisionMask,
        includeSensors,
        true,
        [&closest](const RaycastHit& candidate)
        {
            if (!closest.hit || candidate.fraction < closest.fraction)
            {
                closest = candidate;
            }
        }
    );
    return closest;
}

std::vector<RaycastHit> PhysicsWorld::raycastAll(
    const Vector2& start,
    const Vector2& end,
    bool includePlanes,
    bool includeStatic,
    std::uint16_t collisionMask,
    bool includeSensors
) const
{
    syncSpatialProxies(0.0f);

    std::vector<RaycastHit> hits;
    visitRaycastHits(
        broadPhaseTree,
        planes,
        start,
        end,
        includePlanes,
        includeStatic,
        collisionMask,
        includeSensors,
        false,
        [&hits](const RaycastHit& candidate)
        {
            hits.push_back(candidate);
        }
    );

    std::sort(
        hits.begin(),
        hits.end(),
        [](const RaycastHit& a, const RaycastHit& b)
        {
            return a.fraction < b.fraction;
        }
    );
    return hits;
}

std::vector<RigidBody*> PhysicsWorld::queryAABB(
    const WorldAABB& aabb,
    bool includeStatic,
    bool exactShapeTest,
    std::uint16_t collisionMask,
    bool includeSensors
) const
{
    syncSpatialProxies(0.0f);

    std::vector<RigidBody*> results;
    broadPhaseTree.query(
        aabb,
        [&](int proxyId)
        {
            RigidBody* body =
                static_cast<RigidBody*>(broadPhaseTree.getUserData(proxyId));
            if (body == nullptr)
            {
                return true;
            }
            if (!includeStatic && body->getInverseMass() == 0.0f)
            {
                return true;
            }
            if (!passesSpatialFilter(
                    body->getCollisionFilter(),
                    body->isSensor(),
                    collisionMask,
                    includeSensors
                ))
            {
                return true;
            }
            if (!BroadPhase::computeBodyAABB(*body).overlaps(aabb))
            {
                return true;
            }
            if (!exactShapeTest || CollisionDetector::checkAABBOverlap(*body, aabb))
            {
                results.push_back(body);
            }
            return true;
        }
    );
    return results;
}

std::vector<RigidBody*> PhysicsWorld::queryPoint(
    const Vector2& worldPoint,
    bool includeStatic,
    std::uint16_t collisionMask,
    bool includeSensors
) const
{
    syncSpatialProxies(0.0f);

    const WorldAABB pointAABB{ worldPoint, worldPoint };
    std::vector<RigidBody*> results;
    broadPhaseTree.query(
        pointAABB,
        [&](int proxyId)
        {
            RigidBody* body =
                static_cast<RigidBody*>(broadPhaseTree.getUserData(proxyId));
            if (body == nullptr)
            {
                return true;
            }
            if (!includeStatic && body->getInverseMass() == 0.0f)
            {
                return true;
            }
            if (!passesSpatialFilter(
                    body->getCollisionFilter(),
                    body->isSensor(),
                    collisionMask,
                    includeSensors
                ))
                {
                    return true;
                }
            const WorldAABB bounds = BroadPhase::computeBodyAABB(*body);
            if (worldPoint.x < bounds.min.x || worldPoint.x > bounds.max.x ||
                worldPoint.y < bounds.min.y || worldPoint.y > bounds.max.y)
            {
                return true;
            }
            if (CollisionDetector::isPointInsideBody(*body, worldPoint))
            {
                results.push_back(body);
            }
            return true;
        }
    );
    return results;
}

std::vector<RigidBody*> PhysicsWorld::queryShape(
    const RigidBody& probeShape,
    bool includeStatic,
    std::uint16_t collisionMask,
    bool includeSensors
) const
{
    syncSpatialProxies(0.0f);

    std::vector<RigidBody*> results;
    const WorldAABB probeBounds = BroadPhase::computeBodyAABB(probeShape);

    broadPhaseTree.query(
        probeBounds,
        [&](int proxyId)
        {
            RigidBody* body =
                static_cast<RigidBody*>(broadPhaseTree.getUserData(proxyId));
            if (body == nullptr || body == &probeShape)
            {
                return true;
            }
            if (!includeStatic && body->getInverseMass() == 0.0f)
            {
                return true;
            }
            if (!passesSpatialFilter(
                    body->getCollisionFilter(),
                    body->isSensor(),
                    collisionMask,
                    includeSensors
                ))
            {
                return true;
            }
            if (!BroadPhase::computeBodyAABB(*body).overlaps(probeBounds))
            {
                return true;
            }
            if (CollisionDetector::checkShapeOverlap(*body, probeShape))
            {
                results.push_back(body);
            }
            return true;
        }
    );
    return results;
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
