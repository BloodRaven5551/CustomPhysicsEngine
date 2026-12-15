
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
    const Vector2& /*gravity*/,
    float /*deltaTime*/
)
{
    contact.accumulatedNormalImpulse = 0.0f;
    contact.accumulatedTangentImpulse = 0.0f;
    contact.restitutionTargetVelocity = 0.0f;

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
    }
    else
    {
        return;
    }

    if (contact.restitutionOverride >= 0.0f)
    {
        restitution = contact.restitutionOverride;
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
    const Vector2 velocityA = getContactVelocity(bodyA, contactPoint);

    float inverseMassB = 0.0f;
    float inverseInertiaB = 0.0f;
    float crossB = 0.0f;

    Vector2 relativeVelocity = velocityA;

    if (contact.bodyB != nullptr)
    {
        RigidBody& bodyB = *contact.bodyB;
        const Vector2 radiusB = contactPoint - bodyB.getPosition();

        inverseMassB = bodyB.getInverseMass();
        inverseInertiaB = bodyB.getInverseMomentOfInertia();
        crossB = radiusB.cross(normal);

        relativeVelocity =
            getContactVelocity(bodyB, contactPoint) - velocityA;
    }
    else if (contact.plane == nullptr)
    {
        return;
    }

    const float crossA = radiusA.cross(normal);

    const float effectiveMass =
        bodyA.getInverseMass() + inverseMassB +
        crossA * crossA * bodyA.getInverseMomentOfInertia() +
        crossB * crossB * inverseInertiaB;

    if (effectiveMass <= 0.0f)
    {
        return;
    }

    const float velocityAlongNormal = relativeVelocity.dot(normal);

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

void ContactSolver::solveNormalImpulsePair(
    Contact& contactA,
    Contact& contactB
)
{
    if (!contactA.collision.isColliding ||
        !contactB.collision.isColliding ||
        contactA.bodyA == nullptr ||
        contactA.bodyA != contactB.bodyA ||
        contactA.bodyB != contactB.bodyB ||
        contactA.plane != contactB.plane ||
        (contactA.bodyB == nullptr && contactA.plane == nullptr))
    {
        solveNormalImpulse(contactA);
        solveNormalImpulse(contactB);
        return;
    }

    const Vector2 n = contactA.collision.normal;
    if (n.dot(contactB.collision.normal) < 0.99f)
    {
        solveNormalImpulse(contactA);
        solveNormalImpulse(contactB);
        return;
    }

    RigidBody& bodyA = *contactA.bodyA;
    const RigidBody* bodyB = contactA.bodyB;

    const float invMassA = bodyA.getInverseMass();
    const float invInertiaA = bodyA.getInverseMomentOfInertia();
    const float invMassB = bodyB != nullptr ? bodyB->getInverseMass() : 0.0f;
    const float invInertiaB = bodyB != nullptr ? bodyB->getInverseMomentOfInertia() : 0.0f;

    const Vector2 p0 = contactA.collision.contactPoint;
    const Vector2 p1 = contactB.collision.contactPoint;
    const Vector2 rA0 = p0 - bodyA.getPosition();
    const Vector2 rA1 = p1 - bodyA.getPosition();
    const float crA0 = rA0.cross(n);
    const float crA1 = rA1.cross(n);

    float crB0 = 0.0f;
    float crB1 = 0.0f;
    Vector2 vRel0 = getContactVelocity(bodyA, p0);
    Vector2 vRel1 = getContactVelocity(bodyA, p1);
    if (bodyB != nullptr)
    {
        const Vector2 rB0 = p0 - bodyB->getPosition();
        const Vector2 rB1 = p1 - bodyB->getPosition();
        crB0 = rB0.cross(n);
        crB1 = rB1.cross(n);
        vRel0 = getContactVelocity(*bodyB, p0) - vRel0;
        vRel1 = getContactVelocity(*bodyB, p1) - vRel1;
    }

    const float k00 =
        invMassA + invMassB +
        crA0 * crA0 * invInertiaA +
        crB0 * crB0 * invInertiaB;
    const float k11 =
        invMassA + invMassB +
        crA1 * crA1 * invInertiaA +
        crB1 * crB1 * invInertiaB;
    const float k01 =
        invMassA + invMassB +
        crA0 * crA1 * invInertiaA +
        crB0 * crB1 * invInertiaB;

    const float det = k00 * k11 - k01 * k01;
    constexpr float kMaxConditionNumber = 1000.0f;
    if (k00 <= 0.0f ||
        k11 <= 0.0f ||
        det <= 1e-10f ||
        (k00 * k00 >= kMaxConditionNumber * det))
    {
        solveNormalImpulse(contactA);
        solveNormalImpulse(contactB);
        return;
    }

    const float vn0 = vRel0.dot(n);
    const float vn1 = vRel1.dot(n);
    const float a0 = contactA.accumulatedNormalImpulse;
    const float a1 = contactB.accumulatedNormalImpulse;

    const float b0 = (vn0 - contactA.restitutionTargetVelocity) - (k00 * a0 + k01 * a1);
    const float b1 = (vn1 - contactB.restitutionTargetVelocity) - (k01 * a0 + k11 * a1);

    const float invDet = 1.0f / det;

    float x0 = 0.0f;
    float x1 = 0.0f;
    bool solved = false;

    // Case 1: Both points active (x0 >= 0, x1 >= 0)
    const float candX0 = -invDet * (k11 * b0 - k01 * b1);
    const float candX1 = -invDet * (-k01 * b0 + k00 * b1);
    if (candX0 >= 0.0f && candX1 >= 0.0f)
    {
        x0 = candX0;
        x1 = candX1;
        solved = true;
    }

    // Case 2: Point 0 active, Point 1 inactive (x0 >= 0, x1 = 0)
    if (!solved)
    {
        const float loneX0 = -b0 / k00;
        if (loneX0 >= 0.0f && (k01 * loneX0 + b1) >= -1e-6f)
        {
            x0 = loneX0;
            x1 = 0.0f;
            solved = true;
        }
    }

    // Case 3: Point 0 inactive, Point 1 active (x0 = 0, x1 >= 0)
    if (!solved)
    {
        const float loneX1 = -b1 / k11;
        if (loneX1 >= 0.0f && (k01 * loneX1 + b0) >= -1e-6f)
        {
            x0 = 0.0f;
            x1 = loneX1;
            solved = true;
        }
    }

    // Case 4: Both points separating (x0 = 0, x1 = 0)
    if (!solved && b0 >= -1e-6f && b1 >= -1e-6f)
    {
        x0 = 0.0f;
        x1 = 0.0f;
        solved = true;
    }

    if (!solved)
    {
        solveNormalImpulse(contactA);
        solveNormalImpulse(contactB);
        return;
    }

    const float d0 = x0 - a0;
    const float d1 = x1 - a1;
    contactA.accumulatedNormalImpulse = x0;
    contactB.accumulatedNormalImpulse = x1;

    applyImpulse(contactA, n * d0);
    applyImpulse(contactB, n * d1);
}

void ContactSolver::solveFrictionImpulse(Contact& contact)
{
    if (!contact.collision.isColliding || contact.bodyA == nullptr)
    {
        return;
    }

    RigidBody& bodyA = *contact.bodyA;

    const Vector2 normal = contact.collision.normal;
    const Vector2 direction = getPerpendicular(normal);
    const Vector2 contactPoint = contact.collision.contactPoint;

    const Vector2 radiusA = contactPoint - bodyA.getPosition();

    Vector2 relativeVelocity =
        getContactVelocity(bodyA, contactPoint);

    float inverseMassB = 0.0f;
    float inverseInertiaB = 0.0f;
    float crossB = 0.0f;

    float staticFriction = 0.0f;
    float dynamicFriction = 0.0f;

    if (contact.bodyB != nullptr)
    {
        RigidBody& bodyB = *contact.bodyB;
        const Vector2 radiusB = contactPoint - bodyB.getPosition();

        relativeVelocity =
            getContactVelocity(bodyB, contactPoint) - relativeVelocity;

        inverseMassB = bodyB.getInverseMass();
        inverseInertiaB = bodyB.getInverseMomentOfInertia();
        crossB = radiusB.cross(direction);

        staticFriction = std::sqrt(
            bodyA.getStaticFriction() *
            bodyB.getStaticFriction()
        );

        dynamicFriction = std::sqrt(
            bodyA.getDynamicFriction() *
            bodyB.getDynamicFriction()
        );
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
    }
    else
    {
        return;
    }

    if (contact.frictionOverride >= 0.0f)
    {
        staticFriction = contact.frictionOverride;
        dynamicFriction = contact.frictionOverride;
    }

    const float crossA = radiusA.cross(direction);

    const float effectiveMass =
        bodyA.getInverseMass() + inverseMassB +
        crossA * crossA * bodyA.getInverseMomentOfInertia() +
        crossB * crossB * inverseInertiaB;

    if (effectiveMass <= 0.0f)
    {
        return;
    }

    const float relativeTangentVelocity =
        relativeVelocity.dot(direction) - contact.tangentSpeed;
    const float impulseChange =
        -relativeTangentVelocity / effectiveMass;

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
