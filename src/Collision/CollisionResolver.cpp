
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
        const float restitution = 0.2f;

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
