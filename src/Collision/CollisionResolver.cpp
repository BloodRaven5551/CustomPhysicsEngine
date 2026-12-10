
#include "Collision/CollisionResolver.h"

#include <algorithm>
#include <cmath>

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
    float inverseMassSum = inverseMassA + inverseMassB;

    if (inverseMassSum == 0.0f)
        return;

    Vector2 relativeVelocity =
        bodyB.getVelocity() - bodyA.getVelocity();

    float velocityAlongNormal =
        relativeVelocity.dot(collision.normal);

    float restitution = std::min(
        bodyA.getRestitution(),
        bodyB.getRestitution()
    );

    if (velocityAlongNormal < 0.0f)
    {
        float impulseMagnitude =
            -(1.0f + restitution) * velocityAlongNormal;

        impulseMagnitude /= inverseMassSum;

        Vector2 impulse =
            collision.normal * impulseMagnitude;

        bodyA.setVelocity(
            bodyA.getVelocity() - impulse * inverseMassA
        );

        bodyB.setVelocity(
            bodyB.getVelocity() + impulse * inverseMassB
        );

        // Recalculate relative velocity after normal impulse

        relativeVelocity =
            bodyB.getVelocity() - bodyA.getVelocity();

        // Calculate tangent direction

        Vector2 tangent =
            relativeVelocity -
            collision.normal *
            relativeVelocity.dot(collision.normal);

        if (tangent.squaredMagnitude() > 0.000001f)
        {
            tangent = tangent.normalized();

            float tangentImpulseMagnitude =
                -relativeVelocity.dot(tangent);

            tangentImpulseMagnitude /= inverseMassSum;

            // Combine material friction coefficients

            float staticFriction = std::sqrt(
                bodyA.getStaticFriction() *
                bodyB.getStaticFriction()
            );

            float dynamicFriction = std::sqrt(
                bodyA.getDynamicFriction() *
                bodyB.getDynamicFriction()
            );

            float maxStaticFriction =
                impulseMagnitude * staticFriction;

            Vector2 frictionImpulse;

            if (std::fabs(tangentImpulseMagnitude) <=
                maxStaticFriction)
            {
                frictionImpulse =
                    tangent * tangentImpulseMagnitude;
            }
            else
            {
                float dynamicMagnitude =
                    impulseMagnitude * dynamicFriction;

                float direction =
                    tangentImpulseMagnitude < 0.0f ? -1.0f : 1.0f;

                frictionImpulse =
                    tangent * (direction * dynamicMagnitude);
            }

            bodyA.setVelocity(
                bodyA.getVelocity() -
                frictionImpulse * inverseMassA
            );

            bodyB.setVelocity(
                bodyB.getVelocity() +
                frictionImpulse * inverseMassB
            );
        }
    }

    // Positional correction

    const float percent = 0.8f;
    const float slop = 0.01f;

    float correctionMagnitude =
        std::max(collision.penetration - slop, 0.0f);

    correctionMagnitude =
        correctionMagnitude * percent / inverseMassSum;

    Vector2 correction =
        collision.normal * correctionMagnitude;

    bodyA.setPosition(
        bodyA.getPosition() - correction * inverseMassA
    );

    bodyB.setPosition(
        bodyB.getPosition() + correction * inverseMassB
    );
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
    Vector2 velocity = body.getVelocity();

    float velocityAlongNormal = velocity.dot(normal);

    float normalImpulseMagnitude = 0.0f;

    if (velocityAlongNormal < 0.0f)
    {
        const float restitution = std::min(
            body.getRestitution(),
            plane.getRestitution()
        );

        normalImpulseMagnitude =
            -(1.0f + restitution) * velocityAlongNormal;

        Vector2 impulse =
            normal * normalImpulseMagnitude;

        body.setVelocity(
            body.getVelocity() + impulse
        );

        // Calculate friction using updated velocity

        Vector2 relativeVelocity = body.getVelocity();

        Vector2 tangent =
            relativeVelocity -
            normal * relativeVelocity.dot(normal);

        if (tangent.squaredMagnitude() > 0.000001f)
        {
            tangent = tangent.normalized();

            float tangentImpulseMagnitude =
                -relativeVelocity.dot(tangent);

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

            body.setVelocity(
                body.getVelocity() + frictionImpulse
            );
        }
    }

    // Positional correction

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
