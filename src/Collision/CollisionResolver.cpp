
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
    resolveCirclePlaneCollision(
        body,
        plane,
        collision,
        Vector2(0.0f, 0.0f),
        0.0f
    );
}


void CollisionResolver::resolveCirclePlaneCollision(
    RigidBody& body,
    const PlaneCollider& plane,
    const CollisionInfo& collision,
    const Vector2& gravity,
    float deltaTime
)
{
    if (!collision.isColliding)
        return;

    const Vector2 normal = collision.normal;

    const Vector2 radius =
        collision.contactPoint - body.getPosition();

    const float inverseMass = body.getInverseMass();
    const float inverseInertia = body.getInverseMomentOfInertia();

    if (inverseMass <= 0.0f)
        return;

    const float crossNormal = radius.cross(normal);

    const float normalEffectiveMass =
        inverseMass +
        crossNormal * crossNormal * inverseInertia;

    if (normalEffectiveMass <= 0.0f)
        return;

    Vector2 contactVelocity =
        getContactVelocity(body, collision.contactPoint);

    const float velocityAlongNormal =
        contactVelocity.dot(normal);

    float normalImpulseMagnitude = 0.0f;

    // Resolve an incoming collision.
    if (velocityAlongNormal < 0.0f)
    {
        const float restitution = std::min(
            body.getRestitution(),
            plane.getRestitution()
        );

        normalImpulseMagnitude =
            -(1.0f + restitution) *
            velocityAlongNormal /
            normalEffectiveMass;

        applyImpulse(
            body,
            normal * normalImpulseMagnitude,
            collision.contactPoint
        );
    }

    // Estimate the normal support impulse from gravity.
    float supportImpulseMagnitude = 0.0f;

    if (deltaTime > 0.0f && velocityAlongNormal <= 0.001f)
    {
        const float gravityIntoSurface =
            -gravity.dot(normal);

        if (gravityIntoSurface > 0.0f)
        {
            supportImpulseMagnitude =
                body.getMass() *
                gravityIntoSurface *
                deltaTime;
        }
    }

    // Use the larger impulse to avoid double-counting support.
    const float frictionNormalImpulse = std::max(
        normalImpulseMagnitude,
        supportImpulseMagnitude
    );

    // Recalculate contact velocity after the normal impulse.
    contactVelocity =
        getContactVelocity(body, collision.contactPoint);

    Vector2 tangent =
        contactVelocity -
        normal * contactVelocity.dot(normal);

    if (tangent.squaredMagnitude() > 0.000001f)
    {
        tangent = tangent.normalized();

        const float crossTangent = radius.cross(tangent);

        const float tangentEffectiveMass =
            inverseMass +
            crossTangent * crossTangent * inverseInertia;

        if (tangentEffectiveMass > 0.0f &&
            frictionNormalImpulse > 0.0f)
        {
            const float tangentImpulseMagnitude =
                -contactVelocity.dot(tangent) /
                tangentEffectiveMass;

            const float staticFriction = std::sqrt(
                body.getStaticFriction() *
                plane.getStaticFriction()
            );

            const float dynamicFriction = std::sqrt(
                body.getDynamicFriction() *
                plane.getDynamicFriction()
            );

            Vector2 frictionImpulse;

            if (std::fabs(tangentImpulseMagnitude) <=
                frictionNormalImpulse * staticFriction)
            {
                frictionImpulse =
                    tangent * tangentImpulseMagnitude;
            }
            else
            {
                const float dynamicMagnitude =
                    frictionNormalImpulse * dynamicFriction;

                const float direction =
                    tangentImpulseMagnitude < 0.0f
                    ? -1.0f
                    : 1.0f;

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

    body.setPosition(
        body.getPosition() + normal * correctionMagnitude
    );
}