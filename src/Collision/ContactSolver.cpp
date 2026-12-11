
#include "Collision/ContactSolver.h"

#include <algorithm>
#include <cmath>

namespace
{
    Vector2 getPerpendicular(const Vector2& value)
    {
        return Vector2(-value.y, value.x);
    }

    Vector2 getContactVelocity(
        const RigidBody& body,
        const Vector2& contactPoint
    )
    {
        Vector2 radius = contactPoint - body.getPosition();

        return body.getVelocity() +
            getPerpendicular(radius) * body.getAngularVelocity();
    }

    void applyImpulse(
        Contact& contact,
        const Vector2& impulse
    )
    {
        RigidBody& bodyA = *contact.bodyA;

        Vector2 radiusA =
            contact.collision.contactPoint - bodyA.getPosition();

        if (contact.bodyB != nullptr)
        {
            RigidBody& bodyB = *contact.bodyB;

            Vector2 radiusB =
                contact.collision.contactPoint - bodyB.getPosition();

            bodyA.setVelocity(
                bodyA.getVelocity() -
                impulse * bodyA.getInverseMass()
            );

            bodyA.setAngularVelocity(
                bodyA.getAngularVelocity() -
                radiusA.cross(impulse) *
                bodyA.getInverseMomentOfInertia()
            );

            bodyB.setVelocity(
                bodyB.getVelocity() +
                impulse * bodyB.getInverseMass()
            );

            bodyB.setAngularVelocity(
                bodyB.getAngularVelocity() +
                radiusB.cross(impulse) *
                bodyB.getInverseMomentOfInertia()
            );
        }
        else
        {
            bodyA.setVelocity(
                bodyA.getVelocity() +
                impulse * bodyA.getInverseMass()
            );

            bodyA.setAngularVelocity(
                bodyA.getAngularVelocity() +
                radiusA.cross(impulse) *
                bodyA.getInverseMomentOfInertia()
            );
        }
    }
}

void ContactSolver::prepareContact(
    Contact& contact,
    const Vector2& gravity,
    float deltaTime
)
{
    contact.accumulatedNormalImpulse = 0.0f;
    contact.accumulatedTangentImpulse = 0.0f;
    contact.restitutionTargetVelocity = 0.0f;
    contact.supportImpulse = 0.0f;

    if (!contact.collision.isColliding || contact.bodyA == nullptr)
    {
        return;
    }

    RigidBody& bodyA = *contact.bodyA;

    Vector2 velocityA =
        getContactVelocity(bodyA, contact.collision.contactPoint);

    Vector2 relativeVelocity = velocityA;
    float restitution = 0.0f;

    if (contact.bodyB != nullptr)
    {
        RigidBody& bodyB = *contact.bodyB;

        Vector2 velocityB =
            getContactVelocity(bodyB, contact.collision.contactPoint);

        relativeVelocity = velocityB - velocityA;

        restitution = std::min(
            bodyA.getRestitution(),
            bodyB.getRestitution()
        );
    }
    else if (contact.plane != nullptr)
    {
        restitution = std::min(
            bodyA.getRestitution(),
            contact.plane->getRestitution()
        );

        if (deltaTime > 0.0f)
        {
            float gravityIntoSurface =
                -gravity.dot(contact.collision.normal);

            if (gravityIntoSurface > 0.0f)
            {
                contact.supportImpulse =
                    bodyA.getMass() *
                    gravityIntoSurface *
                    deltaTime;
            }
        }
    }
    else
    {
        return;
    }

    float velocityAlongNormal =
        relativeVelocity.dot(contact.collision.normal);

    if (velocityAlongNormal < -0.5f)
    {
        contact.restitutionTargetVelocity =
            -restitution * velocityAlongNormal;
    }
}

void ContactSolver::warmStart(Contact& contact)
{
    if (!contact.collision.isColliding || contact.bodyA == nullptr)
    {
        return;
    }

    if (contact.bodyB == nullptr && contact.plane == nullptr)
    {
        return;
    }

    contact.accumulatedNormalImpulse = std::max(
        contact.accumulatedNormalImpulse,
        0.0f
    );

    if (contact.accumulatedNormalImpulse == 0.0f &&
        contact.accumulatedTangentImpulse == 0.0f)
    {
        return;
    }

    const Vector2 normal = contact.collision.normal;
    const Vector2 tangent = getPerpendicular(normal);

    const Vector2 impulse =
        normal * contact.accumulatedNormalImpulse +
        tangent * contact.accumulatedTangentImpulse;

    applyImpulse(contact, impulse);
}

void ContactSolver::solveNormalImpulse(Contact& contact)
{
    if (!contact.collision.isColliding || contact.bodyA == nullptr)
    {
        return;
    }

    RigidBody& bodyA = *contact.bodyA;

    const Vector2 normal = contact.collision.normal;
    const Vector2 contactPoint = contact.collision.contactPoint;

    const Vector2 radiusA = contactPoint - bodyA.getPosition();

    const float inverseMassA = bodyA.getInverseMass();
    const float inverseInertiaA = bodyA.getInverseMomentOfInertia();

    float inverseMassB = 0.0f;
    float inverseInertiaB = 0.0f;

    Vector2 relativeVelocity;

    Vector2 velocityA = getContactVelocity(bodyA, contactPoint);

    if (contact.bodyB != nullptr)
    {
        RigidBody& bodyB = *contact.bodyB;

        const Vector2 radiusB = contactPoint - bodyB.getPosition();

        inverseMassB = bodyB.getInverseMass();
        inverseInertiaB = bodyB.getInverseMomentOfInertia();

        relativeVelocity =
            getContactVelocity(bodyB, contactPoint) - velocityA;

        const float crossA = radiusA.cross(normal);
        const float crossB = radiusB.cross(normal);

        const float effectiveMass =
            inverseMassA + inverseMassB +
            crossA * crossA * inverseInertiaA +
            crossB * crossB * inverseInertiaB;

        if (effectiveMass <= 0.0f)
        {
            return;
        }

        const float velocityAlongNormal =
            relativeVelocity.dot(normal);

        const float impulseChange =
            (contact.restitutionTargetVelocity - velocityAlongNormal) /
            effectiveMass;

        const float oldImpulse = contact.accumulatedNormalImpulse;

        contact.accumulatedNormalImpulse = std::max(
            oldImpulse + impulseChange,
            0.0f
        );

        const float appliedImpulse =
            contact.accumulatedNormalImpulse - oldImpulse;

        applyImpulse(contact, normal * appliedImpulse);
    }
    else if (contact.plane != nullptr)
    {
        relativeVelocity = velocityA;

        const float crossA = radiusA.cross(normal);

        const float effectiveMass =
            inverseMassA +
            crossA * crossA * inverseInertiaA;

        if (effectiveMass <= 0.0f)
        {
            return;
        }

        const float velocityAlongNormal =
            relativeVelocity.dot(normal);

        const float impulseChange =
            (contact.restitutionTargetVelocity - velocityAlongNormal) /
            effectiveMass;

        const float oldImpulse = contact.accumulatedNormalImpulse;

        contact.accumulatedNormalImpulse = std::max(
            oldImpulse + impulseChange,
            0.0f
        );

        const float appliedImpulse =
            contact.accumulatedNormalImpulse - oldImpulse;

        applyImpulse(contact, normal * appliedImpulse);
    }
}

void ContactSolver::solveFrictionImpulse(Contact& contact)
{
    if (!contact.collision.isColliding || contact.bodyA == nullptr)
    {
        return;
    }

    RigidBody& bodyA = *contact.bodyA;

    const Vector2 normal = contact.collision.normal;
    const Vector2 contactPoint = contact.collision.contactPoint;

    const Vector2 radiusA = contactPoint - bodyA.getPosition();

    Vector2 relativeVelocity =
        getContactVelocity(bodyA, contactPoint);

    float inverseMassB = 0.0f;
    float inverseInertiaB = 0.0f;

    float staticFriction;
    float dynamicFriction;

    if (contact.bodyB != nullptr)
    {
        RigidBody& bodyB = *contact.bodyB;

        const Vector2 radiusB = contactPoint - bodyB.getPosition();

        relativeVelocity =
            getContactVelocity(bodyB, contactPoint) - relativeVelocity;

        inverseMassB = bodyB.getInverseMass();
        inverseInertiaB = bodyB.getInverseMomentOfInertia();

        staticFriction = std::sqrt(
            bodyA.getStaticFriction() *
            bodyB.getStaticFriction()
        );

        dynamicFriction = std::sqrt(
            bodyA.getDynamicFriction() *
            bodyB.getDynamicFriction()
        );

        const Vector2 direction = getPerpendicular(normal);

        const float crossA = radiusA.cross(direction);
        const float crossB = radiusB.cross(direction);

        const float effectiveMass =
            bodyA.getInverseMass() + inverseMassB +
            crossA * crossA * bodyA.getInverseMomentOfInertia() +
            crossB * crossB * inverseInertiaB;

        if (effectiveMass <= 0.0f)
        {
            return;
        }

        const float impulseChange =
            -relativeVelocity.dot(direction) / effectiveMass;

        const float oldImpulse = contact.accumulatedTangentImpulse;

        const float normalImpulse = contact.accumulatedNormalImpulse;

        const float candidateImpulse = oldImpulse + impulseChange;

        const float staticLimit = staticFriction * normalImpulse;
        const float dynamicLimit = dynamicFriction * normalImpulse;

        if (std::fabs(candidateImpulse) <= staticLimit)
        {
            contact.accumulatedTangentImpulse = candidateImpulse;
        }
        else
        {
            contact.accumulatedTangentImpulse =
                std::clamp(candidateImpulse, -dynamicLimit, dynamicLimit);
        }

        const float appliedImpulse =
            contact.accumulatedTangentImpulse - oldImpulse;

        applyImpulse(contact, direction * appliedImpulse);
    }
    else if (contact.plane != nullptr)
    {
        staticFriction = std::sqrt(
            bodyA.getStaticFriction() *
            contact.plane->getStaticFriction()
        );

        dynamicFriction = std::sqrt(
            bodyA.getDynamicFriction() *
            contact.plane->getDynamicFriction()
        );

        const Vector2 direction = getPerpendicular(normal);

        const float crossA = radiusA.cross(direction);

        const float effectiveMass =
            bodyA.getInverseMass() +
            crossA * crossA * bodyA.getInverseMomentOfInertia();

        if (effectiveMass <= 0.0f)
        {
            return;
        }

        const float impulseChange =
            -relativeVelocity.dot(direction) / effectiveMass;

        const float oldImpulse = contact.accumulatedTangentImpulse;

        const float normalImpulse = std::max(
            contact.accumulatedNormalImpulse,
            contact.supportImpulse
        );

        const float candidateImpulse = oldImpulse + impulseChange;

        const float staticLimit = staticFriction * normalImpulse;
        const float dynamicLimit = dynamicFriction * normalImpulse;

        if (std::fabs(candidateImpulse) <= staticLimit)
        {
            contact.accumulatedTangentImpulse = candidateImpulse;
        }
        else
        {
            contact.accumulatedTangentImpulse =
                std::clamp(candidateImpulse, -dynamicLimit, dynamicLimit);
        }

        const float appliedImpulse =
            contact.accumulatedTangentImpulse - oldImpulse;

        applyImpulse(contact, direction * appliedImpulse);
    }
}

void ContactSolver::correctPosition(Contact& contact)
{
    if (!contact.collision.isColliding || contact.bodyA == nullptr)
    {
        return;
    }

    constexpr float percent = 0.8f;
    constexpr float slop = 0.01f;

    const float penetration = std::max(
        contact.collision.penetration - slop,
        0.0f
    );

    if (penetration <= 0.0f)
    {
        return;
    }

    RigidBody& bodyA = *contact.bodyA;

    if (contact.bodyB != nullptr)
    {
        RigidBody& bodyB = *contact.bodyB;

        const float totalInverseMass =
            bodyA.getInverseMass() + bodyB.getInverseMass();

        if (totalInverseMass <= 0.0f)
        {
            return;
        }

        const Vector2 correction =
            contact.collision.normal *
            (percent * penetration / totalInverseMass);

        bodyA.setPosition(
            bodyA.getPosition() -
            correction * bodyA.getInverseMass()
        );

        bodyB.setPosition(
            bodyB.getPosition() +
            correction * bodyB.getInverseMass()
        );
    }
    else if (contact.plane != nullptr)
    {
        bodyA.setPosition(
            bodyA.getPosition() +
            contact.collision.normal * (percent * penetration)
        );
    }
}
