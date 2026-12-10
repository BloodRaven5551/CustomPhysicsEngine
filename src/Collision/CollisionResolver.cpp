
#include "Collision/CollisionResolver.h"

#include <algorithm>
#include <cmath>

namespace
{
    Vector2 getPerpendicular(const Vector2& value)
    {
        return Vector2(-value.y, value.x);
    }

    Vector2 getContactVelocity(const RigidBody& body, const Vector2& contactPoint)
    {
        Vector2 radius = contactPoint - body.getPosition();

        Vector2 angularVelocityAtPoint =
            getPerpendicular(radius) * body.getAngularVelocity();

        return body.getVelocity() + angularVelocityAtPoint;
    }

    void applyImpulse(
        RigidBody& bodyA,
        RigidBody& bodyB,
        const Vector2& impulse,
        const Vector2& contactPoint
    )
    {
        Vector2 radiusA = contactPoint - bodyA.getPosition();
        Vector2 radiusB = contactPoint - bodyB.getPosition();

        bodyA.setVelocity(
            bodyA.getVelocity() -
            impulse * bodyA.getInverseMass()
        );

        bodyB.setVelocity(
            bodyB.getVelocity() +
            impulse * bodyB.getInverseMass()
        );

        bodyA.setAngularVelocity(
            bodyA.getAngularVelocity() -
            radiusA.cross(impulse) *
            bodyA.getInverseMomentOfInertia()
        );

        bodyB.setAngularVelocity(
            bodyB.getAngularVelocity() +
            radiusB.cross(impulse) *
            bodyB.getInverseMomentOfInertia()
        );
    }

    void applyImpulse(
        RigidBody& body,
        const Vector2& impulse,
        const Vector2& contactPoint
    )
    {
        Vector2 radius = contactPoint - body.getPosition();

        body.setVelocity(
            body.getVelocity() + impulse * body.getInverseMass()
        );

        body.setAngularVelocity(
            body.getAngularVelocity() +
            radius.cross(impulse) *
            body.getInverseMomentOfInertia()
        );
    }
}


void CollisionResolver::resolveCollision(
    RigidBody& bodyA,
    RigidBody& bodyB,
    const CollisionInfo& collision
)
{
    if (!collision.isColliding)
        return;

    float inverseMassA = bodyA.getInverseMass();
    float inverseMassB = bodyB.getInverseMass();

    float inverseInertiaA = bodyA.getInverseMomentOfInertia();
    float inverseInertiaB = bodyB.getInverseMomentOfInertia();

    Vector2 normal = collision.normal;

    Vector2 radiusA = collision.contactPoint - bodyA.getPosition();
    Vector2 radiusB = collision.contactPoint - bodyB.getPosition();

    Vector2 relativeVelocity =
        getContactVelocity(bodyB, collision.contactPoint) -
        getContactVelocity(bodyA, collision.contactPoint);

    float velocityAlongNormal = relativeVelocity.dot(normal);

    float crossA = radiusA.cross(normal);
    float crossB = radiusB.cross(normal);

    float normalEffectiveMass =
        inverseMassA +
        inverseMassB +
        crossA * crossA * inverseInertiaA +
        crossB * crossB * inverseInertiaB;

    float normalImpulseMagnitude = 0.0f;

    if (normalEffectiveMass > 0.0f && velocityAlongNormal < 0.0f)
    {
        float restitution = std::min(
            bodyA.getRestitution(),
            bodyB.getRestitution()
        );

        normalImpulseMagnitude =
            -(1.0f + restitution) * velocityAlongNormal /
            normalEffectiveMass;

        applyImpulse(
            bodyA,
            bodyB,
            normal * normalImpulseMagnitude,
            collision.contactPoint
        );
    }

    // Calculate friction independently of the normal impulse block.

    relativeVelocity =
        getContactVelocity(bodyB, collision.contactPoint) -
        getContactVelocity(bodyA, collision.contactPoint);

    Vector2 tangent =
        relativeVelocity - normal * relativeVelocity.dot(normal);

    if (tangent.squaredMagnitude() > 0.000001f)
    {
        tangent = tangent.normalized();

        float crossTangentA = radiusA.cross(tangent);
        float crossTangentB = radiusB.cross(tangent);

        float tangentEffectiveMass =
            inverseMassA +
            inverseMassB +
            crossTangentA * crossTangentA * inverseInertiaA +
            crossTangentB * crossTangentB * inverseInertiaB;

        if (tangentEffectiveMass > 0.0f && normalImpulseMagnitude > 0.0f)
        {
            float tangentImpulseMagnitude =
                -relativeVelocity.dot(tangent) / tangentEffectiveMass;

            float staticFriction = std::sqrt(
                bodyA.getStaticFriction() *
                bodyB.getStaticFriction()
            );

            float dynamicFriction = std::sqrt(
                bodyA.getDynamicFriction() *
                bodyB.getDynamicFriction()
            );

            Vector2 frictionImpulse;

            if (std::fabs(tangentImpulseMagnitude) <=
                normalImpulseMagnitude * staticFriction)
            {
                frictionImpulse = tangent * tangentImpulseMagnitude;
            }
            else
            {
                float dynamicMagnitude =
                    normalImpulseMagnitude * dynamicFriction;

                float direction =
                    tangentImpulseMagnitude < 0.0f ? -1.0f : 1.0f;

                frictionImpulse =
                    tangent * (direction * dynamicMagnitude);
            }

            applyImpulse(
                bodyA,
                bodyB,
                frictionImpulse,
                collision.contactPoint
            );
        }
    }

    // Positional correction.

    const float percent = 0.8f;
    const float slop = 0.01f;

    float inverseMassSum = inverseMassA + inverseMassB;

    if (inverseMassSum > 0.0f)
    {
        float correctionMagnitude =
            std::max(collision.penetration - slop, 0.0f);

        correctionMagnitude =
            correctionMagnitude * percent / inverseMassSum;

        Vector2 correction = normal * correctionMagnitude;

        bodyA.setPosition(
            bodyA.getPosition() - correction * inverseMassA
        );

        bodyB.setPosition(
            bodyB.getPosition() + correction * inverseMassB
        );
    }
}


void CollisionResolver::resolveCirclePlaneCollision(
    RigidBody& body,
    const PlaneCollider& plane,
    const CollisionInfo& collision
)
{
    if (!collision.isColliding)
        return;

    Vector2 normal = collision.normal;

    Vector2 radius =
        collision.contactPoint - body.getPosition();

    Vector2 contactVelocity =
        getContactVelocity(body, collision.contactPoint);

    float velocityAlongNormal =
        contactVelocity.dot(normal);

    float inverseMass = body.getInverseMass();
    float inverseInertia = body.getInverseMomentOfInertia();

    float crossNormal = radius.cross(normal);

    float effectiveMass =
        inverseMass +
        crossNormal * crossNormal * inverseInertia;

    float normalImpulseMagnitude = 0.0f;

    if (effectiveMass > 0.0f && velocityAlongNormal < 0.0f)
    {
        float restitution = std::min(
            body.getRestitution(),
            plane.getRestitution()
        );

        normalImpulseMagnitude =
            -(1.0f + restitution) * velocityAlongNormal;

        normalImpulseMagnitude /= effectiveMass;

        Vector2 normalImpulse =
            normal * normalImpulseMagnitude;

        applyImpulse(
            body,
            normalImpulse,
            collision.contactPoint
        );

        // Recalculate contact velocity.

        contactVelocity =
            getContactVelocity(body, collision.contactPoint);

        Vector2 tangent =
            contactVelocity -
            normal * contactVelocity.dot(normal);

        if (tangent.squaredMagnitude() > 0.000001f)
        {
            tangent = tangent.normalized();

            float crossTangent = radius.cross(tangent);

            float tangentEffectiveMass =
                inverseMass +
                crossTangent * crossTangent * inverseInertia;

            float tangentImpulseMagnitude =
                -contactVelocity.dot(tangent) /
                tangentEffectiveMass;

            float staticFriction = std::sqrt(
                body.getStaticFriction() *
                plane.getStaticFriction()
            );

            float dynamicFriction = std::sqrt(
                body.getDynamicFriction() *
                plane.getDynamicFriction()
            );

            Vector2 frictionImpulse;

            if (std::fabs(tangentImpulseMagnitude) <=
                normalImpulseMagnitude * staticFriction)
            {
                frictionImpulse =
                    tangent * tangentImpulseMagnitude;
            }
            else
            {
                float dynamicMagnitude =
                    normalImpulseMagnitude * dynamicFriction;

                float direction =
                    tangentImpulseMagnitude < 0.0f ? -1.0f : 1.0f;

                frictionImpulse =
                    tangent * (direction * dynamicMagnitude);
            }

            applyImpulse(
                body,
                frictionImpulse,
                collision.contactPoint
            );
        }
    }

    // Positional correction.

    const float percent = 0.8f;
    const float slop = 0.01f;

    float correctionMagnitude =
        std::max(collision.penetration - slop, 0.0f);

    correctionMagnitude *= percent;

    Vector2 correction = normal * correctionMagnitude;

    body.setPosition(
        body.getPosition() + correction
    );
}
