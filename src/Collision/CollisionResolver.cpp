
#include "Collision/CollisionResolver.h"

#include <algorithm>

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

    // Resolve velocity only when bodies are approaching
    if (velocityAlongNormal < 0.0f)
    {
        const float restitution = std::min(
            bodyA.getRestitution(),
            bodyB.getRestitution()
        );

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
    }

    // Correct overlapping positions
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
    const CollisionInfo& collision
)
{
    if (!collision.isColliding)
        return;

    Vector2 normal = collision.normal;

    Vector2 velocity = body.getVelocity();

    float velocityAlongNormal = velocity.dot(normal);

    // Apply impulse only if the body is moving into the plane
    if (velocityAlongNormal < 0.0f)
    {
        const float restitution = body.getRestitution();

        float impulseMagnitude =
            -(1.0f + restitution) * velocityAlongNormal;

        Vector2 impulse = normal * impulseMagnitude;

        body.setVelocity(
            body.getVelocity() + impulse
        );
    }

    // Correct positional overlap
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
