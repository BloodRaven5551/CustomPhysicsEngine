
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

    bool isRealJointEndpoint(const RigidBody* body)
    {
        return body != nullptr &&
               !(body->getInverseMass() == 0.0f &&
                 body->getColliderType() == ColliderType::Circle &&
                 body->getCollider().getRadius() <= 0.06f &&
                 body->getPosition().squaredMagnitude() <= 1e-6f);
    }

    struct JointPhysicalLink
    {
        RigidBody* bodyA = nullptr; // weighted by (1 - t)
        RigidBody* bodyB = nullptr; // weighted by t
        RigidBody* filterBodyA = nullptr;
        RigidBody* filterBodyB = nullptr;
        DistanceJoint* distanceJoint = nullptr;
        RevoluteJoint* revoluteJoint = nullptr;
        WeldJoint* weldJoint = nullptr;
        Vector2 segA;
        Vector2 segB;
        float radius = 0.06f;
        float restitution = 0.35f;
        float friction = 0.45f;
        float maxBreakForce = 0.0f;
        bool broken = false;
        std::uint8_t kindId = 0;
        std::size_t sourceIndex = 0;
        std::uint8_t armIndex = 0;
    };

    struct JointLinkContact
    {
        RigidBody* bodyC = nullptr;
        std::size_t linkIndex = 0;
        Vector2 normal;       // points from link toward bodyC
        Vector2 contactPoint;
        float penetration = 0.0f;
        float t = 0.5f;
        float restitution = 0.35f;
        float friction = 0.45f;
        float restitutionTargetVelocity = 0.0f;
        float accumNormal = 0.0f;
        float accumTangent = 0.0f;
        bool exceededBreakLimit = false;
    };

    Vector2 computePointVelocity(const RigidBody* body, const Vector2& worldPt)
    {
        if (body == nullptr || body->isStatic())
        {
            return Vector2(0.0f, 0.0f);
        }
        const Vector2 r = worldPt - body->getPosition();
        return body->getVelocity() + Vector2(-r.y, r.x) * body->getAngularVelocity();
    }

    void applyImpulseAtWorldPoint(
        RigidBody* body,
        const Vector2& worldPt,
        const Vector2& impulse
    )
    {
        if (body == nullptr || !body->isDynamic())
        {
            return;
        }
        const Vector2 r = worldPt - body->getPosition();
        body->setVelocity(body->getVelocity() + impulse * body->getInverseMass());
        body->setAngularVelocity(
            body->getAngularVelocity() +
            r.cross(impulse) * body->getInverseMomentOfInertia()
        );
    }

    float computePointDirectionalInvMass(
        const RigidBody* body,
        const Vector2& worldPt,
        const Vector2& dir
    )
    {
        if (body == nullptr || !body->isDynamic())
        {
            return 0.0f;
        }
        const float rCrossD = (worldPt - body->getPosition()).cross(dir);
        return body->getInverseMass() +
               rCrossD * rCrossD * body->getInverseMomentOfInertia();
    }

    RigidBody makeJointLinkProxy(const JointPhysicalLink& link)
    {
        const Vector2 vec = link.segB - link.segA;
        const float halfLen = std::max(0.02f, 0.5f * vec.magnitude());
        const Vector2 mid = (link.segA + link.segB) * 0.5f;
        const float angle = std::atan2(-vec.x, vec.y);
        return RigidBody(0.0f, mid, CapsuleCollider(link.radius, halfLen), angle, link.restitution);
    }

    WorldAABB computeJointLinkSweptAABB(
        const JointPhysicalLink& link,
        float remainingDt
    )
    {
        WorldAABB box{
            Vector2(
                std::min(link.segA.x, link.segB.x) - link.radius - 0.04f,
                std::min(link.segA.y, link.segB.y) - link.radius - 0.04f
            ),
            Vector2(
                std::max(link.segA.x, link.segB.x) + link.radius + 0.04f,
                std::max(link.segA.y, link.segB.y) + link.radius + 0.04f
            )
        };
        if (remainingDt > 0.0f)
        {
            const Vector2 vA = computePointVelocity(link.bodyA, link.segA) * remainingDt;
            const Vector2 vB = computePointVelocity(link.bodyB, link.segB) * remainingDt;
            box.min.x += std::min({ 0.0f, vA.x, vB.x });
            box.min.y += std::min({ 0.0f, vA.y, vB.y });
            box.max.x += std::max({ 0.0f, vA.x, vB.x });
            box.max.y += std::max({ 0.0f, vA.y, vB.y });
        }
        return box;
    }

    void refreshJointLinkEndpoints(
        JointPhysicalLink& link,
        const std::vector<PrismaticJoint*>& prismaticJoints,
        const std::vector<WheelJoint*>& wheelJoints,
        const std::vector<PulleyJoint*>& pulleyJoints
    )
    {
        if (link.distanceJoint != nullptr)
        {
            link.segA = link.distanceJoint->getWorldAnchorA();
            link.segB = link.distanceJoint->getWorldAnchorB();
        }
        else if (link.weldJoint != nullptr)
        {
            link.segA = isRealJointEndpoint(link.weldJoint->getBodyA())
                ? link.weldJoint->getBodyA()->getPosition()
                : link.weldJoint->getWorldAnchorA();
            link.segB = isRealJointEndpoint(link.weldJoint->getBodyB())
                ? link.weldJoint->getBodyB()->getPosition()
                : link.weldJoint->getWorldAnchorB();
        }
        else if (link.revoluteJoint != nullptr)
        {
            if (link.armIndex == 0U)
            {
                link.segA = link.revoluteJoint->getBodyA()->getPosition();
                link.segB = link.revoluteJoint->getWorldAnchorA();
            }
            else
            {
                link.segA = link.revoluteJoint->getBodyB()->getPosition();
                link.segB = link.revoluteJoint->getWorldAnchorB();
            }
        }
        else if (link.kindId == 3U && link.sourceIndex < prismaticJoints.size())
        {
            const PrismaticJoint* pj = prismaticJoints[link.sourceIndex];
            link.segA = isRealJointEndpoint(pj->getBodyA()) ? pj->getBodyA()->getPosition() : pj->getWorldAnchorA();
            link.segB = isRealJointEndpoint(pj->getBodyB()) ? pj->getBodyB()->getPosition() : pj->getWorldAnchorB();
        }
        else if (link.kindId == 4U && link.sourceIndex < wheelJoints.size())
        {
            const WheelJoint* wj = wheelJoints[link.sourceIndex];
            link.segA = isRealJointEndpoint(wj->getBodyA()) ? wj->getBodyA()->getPosition() : wj->getWorldAnchorA();
            link.segB = wj->getWorldAnchorB();
        }
        else if (link.kindId == 5U && link.sourceIndex < pulleyJoints.size())
        {
            const PulleyJoint* plj = pulleyJoints[link.sourceIndex];
            if (link.armIndex == 0U)
            {
                link.segA = plj->getWorldAnchorA();
                link.segB = plj->getGroundAnchorA();
            }
            else
            {
                link.segA = plj->getWorldAnchorB();
                link.segB = plj->getGroundAnchorB();
            }
        }
    }

    void prepareJointLinkContact(
        JointLinkContact& jc,
        const JointPhysicalLink& link
    )
    {
        const Vector2 segVec = link.segB - link.segA;
        const float segLenSq = segVec.squaredMagnitude();
        jc.t = segLenSq > 1e-8f
            ? std::clamp((jc.contactPoint - link.segA).dot(segVec) / segLenSq, 0.0f, 1.0f)
            : 0.5f;

        const Vector2 vC = computePointVelocity(jc.bodyC, jc.contactPoint);
        const Vector2 vLink =
            computePointVelocity(link.bodyA, link.segA) * (1.0f - jc.t) +
            computePointVelocity(link.bodyB, link.segB) * jc.t;
        const float relVn = (vC - vLink).dot(jc.normal);
        jc.restitutionTargetVelocity =
            (relVn < -0.5f) ? (-jc.restitution * relVn) : 0.0f;
        jc.accumNormal = 0.0f;
        jc.accumTangent = 0.0f;
        jc.exceededBreakLimit = false;
    }

    void solveJointLinkContactImpulse(
        JointLinkContact& jc,
        const JointPhysicalLink& link,
        float deltaTime
    )
    {
        if (link.broken || jc.bodyC == nullptr)
        {
            return;
        }

        const float wA = 1.0f - jc.t;
        const float wB = jc.t;
        const Vector2 vC = computePointVelocity(jc.bodyC, jc.contactPoint);
        const Vector2 vLink =
            computePointVelocity(link.bodyA, link.segA) * wA +
            computePointVelocity(link.bodyB, link.segB) * wB;
        const Vector2 relV = vC - vLink;

        const float invMassN =
            computePointDirectionalInvMass(jc.bodyC, jc.contactPoint, jc.normal) +
            wA * wA * computePointDirectionalInvMass(link.bodyA, link.segA, jc.normal) +
            wB * wB * computePointDirectionalInvMass(link.bodyB, link.segB, jc.normal);
        if (invMassN > 1e-8f)
        {
            const float jDelta = (jc.restitutionTargetVelocity - relV.dot(jc.normal)) / invMassN;
            const float oldAccum = jc.accumNormal;
            float nextAccum = std::max(0.0f, oldAccum + jDelta);
            if (link.maxBreakForce > 0.0f && deltaTime > 0.0f)
            {
                const float maxImp = link.maxBreakForce * deltaTime;
                if (nextAccum > maxImp)
                {
                    nextAccum = maxImp;
                    jc.exceededBreakLimit = true;
                }
            }
            const float dJn = nextAccum - oldAccum;
            jc.accumNormal = nextAccum;

            const Vector2 impulseN = jc.normal * dJn;
            applyImpulseAtWorldPoint(jc.bodyC, jc.contactPoint, impulseN);
            applyImpulseAtWorldPoint(link.bodyA, link.segA, impulseN * (-wA));
            applyImpulseAtWorldPoint(link.bodyB, link.segB, impulseN * (-wB));
        }

        const Vector2 tangent(-jc.normal.y, jc.normal.x);
        const Vector2 vCAfter = computePointVelocity(jc.bodyC, jc.contactPoint);
        const Vector2 vLinkAfter =
            computePointVelocity(link.bodyA, link.segA) * wA +
            computePointVelocity(link.bodyB, link.segB) * wB;
        const float invMassT =
            computePointDirectionalInvMass(jc.bodyC, jc.contactPoint, tangent) +
            wA * wA * computePointDirectionalInvMass(link.bodyA, link.segA, tangent) +
            wB * wB * computePointDirectionalInvMass(link.bodyB, link.segB, tangent);
        if (invMassT > 1e-8f && jc.accumNormal > 0.0f)
        {
            const float jtDelta = -(vCAfter - vLinkAfter).dot(tangent) / invMassT;
            const float maxFriction = jc.friction * jc.accumNormal;
            const float oldT = jc.accumTangent;
            const float nextT = std::clamp(oldT + jtDelta, -maxFriction, maxFriction);
            const float dJt = nextT - oldT;
            jc.accumTangent = nextT;

            const Vector2 impulseT = tangent * dJt;
            applyImpulseAtWorldPoint(jc.bodyC, jc.contactPoint, impulseT);
            applyImpulseAtWorldPoint(link.bodyA, link.segA, impulseT * (-wA));
            applyImpulseAtWorldPoint(link.bodyB, link.segB, impulseT * (-wB));
        }
    }

    void recordJointLinkImpactBreakage(
        JointPhysicalLink& link,
        const JointLinkContact& jc
    )
    {
        const float impact = jc.exceededBreakLimit
            ? (jc.accumNormal * 1.05f + 1e-2f)
            : jc.accumNormal;
        if (impact <= 0.0f)
        {
            return;
        }
        if (link.distanceJoint != nullptr)
        {
            link.distanceJoint->addExternalImpactImpulse(impact);
        }
        else if (link.weldJoint != nullptr)
        {
            link.weldJoint->addExternalImpactImpulse(impact);
        }
        else if (link.revoluteJoint != nullptr)
        {
            link.revoluteJoint->addExternalImpactImpulse(impact);
        }
    }

    void applyJointBreakSnapImpulse(
        const JointPhysicalLink& link,
        const JointLinkContact& jc,
        float deltaTime
    )
    {
        if (jc.bodyC == nullptr || link.maxBreakForce <= 0.0f)
        {
            return;
        }

        const float extraYield = std::min(
            link.maxBreakForce * 0.045f,
            std::max(jc.accumNormal * 2.5f, link.maxBreakForce * deltaTime * 2.5f)
        );
        if (extraYield <= 1e-5f)
        {
            return;
        }

        const float wA = 1.0f - jc.t;
        const float wB = jc.t;
        const Vector2 impactPush = jc.normal * (-extraYield);
        applyImpulseAtWorldPoint(link.bodyA, link.segA, impactPush * wA);
        applyImpulseAtWorldPoint(link.bodyB, link.segB, impactPush * wB);

        const float closingSpeed = std::max(0.0f, -jc.normal.dot(jc.bodyC->getVelocity()));
        const float bodyCKick = std::min(extraYield * 0.35f, 0.30f * jc.bodyC->getMass() * closingSpeed);
        if (bodyCKick > 1e-5f)
        {
            applyImpulseAtWorldPoint(jc.bodyC, jc.contactPoint, jc.normal * bodyCKick);
        }

        // Bowstring inward tug along the link when two distinct dynamic endpoints snap
        if (link.bodyA != nullptr && link.bodyB != nullptr && link.bodyA != link.bodyB)
        {
            const Vector2 span = link.segB - link.segA;
            const float spanLen = span.magnitude();
            if (spanLen > 1e-4f)
            {
                const Vector2 dir = span / spanLen;
                const float tugMag = extraYield * 0.85f;
                applyImpulseAtWorldPoint(link.bodyA, link.segA, dir * tugMag);
                applyImpulseAtWorldPoint(link.bodyB, link.segB, dir * (-tugMag));
            }
        }
    }

    WorldAABB computeSoftBodyAABB(const SoftBody& sb)
    {
        const auto& pts = sb.getParticles();
        if (pts.empty())
        {
            return WorldAABB{};
        }

        WorldAABB box{ pts[0].position, pts[0].position };
        for (const SoftBodyParticle& p : pts)
        {
            box.min.x = std::min(box.min.x, p.position.x - p.radius);
            box.min.y = std::min(box.min.y, p.position.y - p.radius);
            box.max.x = std::max(box.max.x, p.position.x + p.radius);
            box.max.y = std::max(box.max.y, p.position.y + p.radius);
        }
        return box;
    }

    Vector2 clampSoftNodeVelocity(const SoftBodyParticle& node, float deltaTime)
    {
        Vector2 v = (node.position - node.previousPosition) / deltaTime;
        constexpr float kMaxSpeed = 25.0f;
        const float vSq = v.squaredMagnitude();
        if (vSq > kMaxSpeed * kMaxSpeed)
        {
            v *= (kMaxSpeed / std::sqrt(vSq));
        }
        return v;
    }

    bool findClosedSoftBodyOutwardPush(
        const SoftBody& ring,
        float areaSign,
        const Vector2& point,
        float extraClearance,
        Vector2& outNormal,
        float& outPushDistance,
        std::size_t* outEdgeA = nullptr,
        std::size_t* outEdgeB = nullptr,
        float* outEdgeT = nullptr
    )
    {
        const auto& pts = ring.getParticles();
        const auto& boundary = ring.getBoundaryIndices();
        const std::size_t bCount = boundary.size();
        if (bCount < 3 || pts.empty())
        {
            return false;
        }

        bool inside = false;
        for (std::size_t i = 0, j = bCount - 1; i < bCount; j = i++)
        {
            const Vector2& vi = pts[boundary[i]].position;
            const Vector2& vj = pts[boundary[j]].position;
            const bool crossesY = (vi.y > point.y) != (vj.y > point.y);
            if (crossesY)
            {
                const float xHit = vj.x + (point.y - vj.y) * (vi.x - vj.x) / (vi.y - vj.y);
                if (point.x < xHit)
                {
                    inside = !inside;
                }
            }
        }
        if (!inside)
        {
            return false;
        }

        float bestDistSq = 1e30f;
        outNormal = Vector2(0.0f, -1.0f);
        float bestEdgeR = 0.06f;
        for (std::size_t i = 0; i < bCount; ++i)
        {
            const std::size_t idxA = boundary[i];
            const std::size_t idxB = boundary[(i + 1) % bCount];
            const SoftBodyParticle& pA = pts[idxA];
            const SoftBodyParticle& pB = pts[idxB];
            const Vector2 seg = pB.position - pA.position;
            const float lenSq = seg.squaredMagnitude();
            const float tSeg = (lenSq > 1e-8f)
                ? std::clamp((point - pA.position).dot(seg) / lenSq, 0.0f, 1.0f)
                : 0.0f;
            const Vector2 closest = pA.position + seg * tSeg;
            const float dSq = (closest - point).squaredMagnitude();
            if (dSq < bestDistSq)
            {
                bestDistSq = dSq;
                bestEdgeR = std::max(pA.radius, pB.radius);
                if (outEdgeA != nullptr) *outEdgeA = idxA;
                if (outEdgeB != nullptr) *outEdgeB = idxB;
                if (outEdgeT != nullptr) *outEdgeT = tSeg;
                const Vector2 dir = closest - point;
                const float dLen = dir.magnitude();
                if (dLen > 1e-4f)
                {
                    outNormal = dir / dLen;
                }
                else if (lenSq > 1e-8f)
                {
                    outNormal = Vector2(seg.y, -seg.x).normalized() * areaSign;
                }
            }
        }

        outPushDistance = std::sqrt(bestDistSq) + bestEdgeR + extraClearance;
        return true;
    }

    void resolveSoftParticlesAgainstSoftEdges(
        SoftBody& particleBody,
        SoftBody& edgeBody,
        float deltaTime,
        bool applyVelocityImpulse
    )
    {
        auto& ptsP = particleBody.getParticles();
        auto& ptsE = edgeBody.getParticles();
        if (ptsP.empty() || ptsE.empty())
        {
            return;
        }

        const bool edgeIsClosed =
            edgeBody.isClosedShape() && edgeBody.getBoundaryIndices().size() >= 3;
        const Vector2 edgeCenter = edgeIsClosed ? edgeBody.getCenterOfMass() : Vector2(0.0f, 0.0f);
        const float edgeAreaSign = edgeIsClosed
            ? (edgeBody.computeSignedArea() >= 0.0f ? 1.0f : -1.0f)
            : 1.0f;

        const float restitution = std::min(particleBody.getRestitution(), edgeBody.getRestitution());
        const float mu = std::sqrt(
            std::max(0.0f, particleBody.getFriction()) *
            std::max(0.0f, edgeBody.getFriction())
        );

        // If edgeBody is a closed ring and a particle from particleBody penetrated inside it,
        // push the particle back out and recoil the nearest boundary edge smoothly.
        if (edgeIsClosed)
        {
            for (SoftBodyParticle& p : ptsP)
            {
                Vector2 outNormal;
                float pushDist = 0.0f;
                std::size_t eA = 0;
                std::size_t eB = 0;
                float eT = 0.0f;
                if (findClosedSoftBodyOutwardPush(
                        edgeBody, edgeAreaSign, p.position, p.radius,
                        outNormal, pushDist, &eA, &eB, &eT))
                {
                    SoftBodyParticle& q0 = ptsE[eA];
                    SoftBodyParticle& q1 = ptsE[eB];
                    const float wP = p.inverseMass;
                    const float w0 = (1.0f - eT) * q0.inverseMass;
                    const float w1 = eT * q1.inverseMass;
                    const float totalInv = wP + (1.0f - eT) * w0 + eT * w1;
                    if (totalInv > 0.0f)
                    {
                        const float safePush = std::min(pushDist, 0.18f);
                        if (wP > 0.0f) p.position += outNormal * (safePush * (wP / totalInv));
                        if (w0 > 0.0f) q0.position -= outNormal * (safePush * (w0 / totalInv));
                        if (w1 > 0.0f) q1.position -= outNormal * (safePush * (w1 / totalInv));
                    }
                }
            }
        }

        const auto& constraints = edgeBody.getDistanceConstraints();
        for (const SoftBodyDistanceConstraint& dc : constraints)
        {
            if (!dc.collideEdge || dc.indexA >= ptsE.size() || dc.indexB >= ptsE.size())
            {
                continue;
            }

            SoftBodyParticle& q0 = ptsE[dc.indexA];
            SoftBodyParticle& q1 = ptsE[dc.indexB];
            const Vector2 segVec = q1.position - q0.position;
            const float segLenSq = segVec.squaredMagnitude();
            if (segLenSq <= 1e-6f)
            {
                continue;
            }

            const float edgeRadius = std::max(q0.radius, q1.radius);
            const float eMinX = std::min(q0.position.x, q1.position.x) - edgeRadius;
            const float eMaxX = std::max(q0.position.x, q1.position.x) + edgeRadius;
            const float eMinY = std::min(q0.position.y, q1.position.y) - edgeRadius;
            const float eMaxY = std::max(q0.position.y, q1.position.y) + edgeRadius;

            for (SoftBodyParticle& p : ptsP)
            {
                if (p.position.x + p.radius < eMinX || p.position.x - p.radius > eMaxX ||
                    p.position.y + p.radius < eMinY || p.position.y - p.radius > eMaxY)
                {
                    continue;
                }

                const float t = std::clamp(
                    (p.position - q0.position).dot(segVec) / segLenSq,
                    0.0f,
                    1.0f
                );
                const Vector2 closest = q0.position + segVec * t;
                const Vector2 diff = p.position - closest;
                const float minDist = p.radius + edgeRadius;
                const float distSq = diff.squaredMagnitude();
                if (distSq >= minDist * minDist)
                {
                    continue;
                }

                const float dist = std::sqrt(distSq);
                Vector2 normal = (dist > 1e-5f)
                    ? (diff / dist)
                    : Vector2(segVec.y, -segVec.x).normalized();
                if (edgeIsClosed)
                {
                    const Vector2 outDir = p.position - edgeCenter;
                    if (outDir.squaredMagnitude() > 1e-6f && normal.dot(outDir) < 0.0f)
                    {
                        normal = outDir.normalized();
                    }
                }

                const float wP = p.inverseMass;
                const float w0 = (1.0f - t) * q0.inverseMass;
                const float w1 = t * q1.inverseMass;
                const float wSeg = (1.0f - t) * w0 + t * w1;
                const float totalInv = wP + wSeg;
                if (totalInv <= 0.0f)
                {
                    continue;
                }

                if (applyVelocityImpulse)
                {
                    const Vector2 vP = clampSoftNodeVelocity(p, deltaTime);
                    const Vector2 vSeg =
                        clampSoftNodeVelocity(q0, deltaTime) * (1.0f - t) +
                        clampSoftNodeVelocity(q1, deltaTime) * t;
                    const float vRel = std::min((vSeg - vP).dot(normal), 25.0f);
                    if (vRel > 0.0f)
                    {
                        const float jN = (1.0f + restitution) * vRel / totalInv;
                        if (wP > 0.0f) p.previousPosition -= normal * (jN * wP * deltaTime);
                        if (w0 > 0.0f) q0.previousPosition += normal * (jN * w0 * deltaTime);
                        if (w1 > 0.0f) q1.previousPosition += normal * (jN * w1 * deltaTime);

                        if (mu > 0.0f)
                        {
                            const Vector2 tangent(-normal.y, normal.x);
                            const float vRelT = (vSeg - vP).dot(tangent);
                            const float jT = std::clamp(vRelT / totalInv, -mu * jN, mu * jN);
                            if (wP > 0.0f) p.previousPosition -= tangent * (jT * wP * deltaTime);
                            if (w0 > 0.0f) q0.previousPosition += tangent * (jT * w0 * deltaTime);
                            if (w1 > 0.0f) q1.previousPosition += tangent * (jT * w1 * deltaTime);
                        }
                    }
                }

                const float pen = std::min(minDist - dist, 0.16f);
                if (wP > 0.0f) p.position += normal * (pen * (wP / totalInv));
                if (w0 > 0.0f) q0.position -= normal * (pen * (w0 / totalInv));
                if (w1 > 0.0f) q1.position -= normal * (pen * (w1 / totalInv));
            }
        }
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

    std::erase_if(
        stageDecouplers,
        [body](const StageDecoupler* decoupler)
        {
            return decoupler == nullptr ||
                decoupler->weldJoint == nullptr ||
                decoupler->weldJoint->getBodyA() == body ||
                decoupler->weldJoint->getBodyB() == body;
        }
    );

    eraseJointList(distanceJoints);
    eraseJointList(revoluteJoints);
    eraseJointList(weldJoints);
    eraseJointList(prismaticJoints);
    eraseJointList(pulleyJoints);
    eraseJointList(wheelJoints);

    // Clean owned sticky welds, unused plane anchors, and cooldowns referencing removed body.
    std::vector<const RigidBody*> deadAnchors;
    std::erase_if(
        ownedStickyWelds,
        [&](const std::unique_ptr<WeldJoint>& wj)
        {
            if (wj == nullptr || wj->getBodyA() == body || wj->getBodyB() == body)
            {
                if (wj != nullptr)
                {
                    if (stickyWeldPlanes.contains(wj.get()))
                    {
                        deadAnchors.push_back(wj->getBodyB());
                        stickyWeldPlanes.erase(wj.get());
                    }
                }
                return true;
            }
            return false;
        }
    );
    if (!deadAnchors.empty())
    {
        std::erase_if(
            ownedStickyPlaneAnchors,
            [&](const std::unique_ptr<RigidBody>& anchor)
            {
                return std::find(deadAnchors.begin(), deadAnchors.end(), anchor.get()) != deadAnchors.end();
            }
        );
    }
    std::erase_if(
        stickyCooldowns,
        [body](const StickyCooldown& cd)
        {
            return cd.bodyA == body || cd.bodyB == body;
        }
    );
    std::erase_if(
        portalCooldowns,
        [body](const PortalCooldown& cd)
        {
            return cd.body == body;
        }
    );
    for (TriggerRule* rule : triggerRules)
    {
        if (rule == nullptr) continue;
        if (rule->sourceBody == body) rule->sourceBody = nullptr;
        if (rule->targetBody == body) rule->targetBody = nullptr;
    }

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

    std::erase_if(
        thrusters,
        [body](const BodyThruster* thruster)
        {
            return thruster == nullptr || thruster->body == body;
        }
    );

    std::erase_if(
        kinematicDrivers,
        [body](const KinematicDriver* driver)
        {
            return driver == nullptr || driver->body == body;
        }
    );

    std::erase_if(
        gravityWells,
        [body](const GravityWell* well)
        {
            return well == nullptr || well->body == body;
        }
    );

    std::erase_if(
        pendingFractures,
        [body](const PendingFracture& pf)
        {
            return pf.body == nullptr || pf.body == body;
        }
    );

    for (CutJointRemnant& r : cutJointRemnants)
    {
        if (r.bodyA == body)
        {
            r.bodyA = nullptr;
            r.stageA = 0;
        }
        if (r.bodyB == body)
        {
            r.bodyB = nullptr;
            r.stageB = 0;
        }
    }
    std::erase_if(
        cutJointRemnants,
        [](const CutJointRemnant& r)
        {
            return r.bodyA == nullptr && r.bodyB == nullptr;
        }
    );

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
    if (plane == nullptr)
    {
        return;
    }

    std::vector<const RigidBody*> deadAnchors;
    std::vector<const WeldJoint*> deadWelds;
    for (auto it = stickyWeldPlanes.begin(); it != stickyWeldPlanes.end();)
    {
        if (it->second == plane)
        {
            deadWelds.push_back(it->first);
            if (it->first != nullptr)
            {
                deadAnchors.push_back(it->first->getBodyB());
            }
            it = stickyWeldPlanes.erase(it);
        }
        else
        {
            ++it;
        }
    }
    if (!deadWelds.empty())
    {
        std::erase_if(
            weldJoints,
            [&](const WeldJoint* wj)
            {
                return std::find(deadWelds.begin(), deadWelds.end(), wj) != deadWelds.end();
            }
        );
        std::erase_if(
            ownedStickyWelds,
            [&](const std::unique_ptr<WeldJoint>& wj)
            {
                return std::find(deadWelds.begin(), deadWelds.end(), wj.get()) != deadWelds.end();
            }
        );
        std::erase_if(
            ownedStickyPlaneAnchors,
            [&](const std::unique_ptr<RigidBody>& anchor)
            {
                return std::find(deadAnchors.begin(), deadAnchors.end(), anchor.get()) != deadAnchors.end();
            }
        );
    }
    std::erase_if(
        stickyCooldowns,
        [plane](const StickyCooldown& cd)
        {
            return cd.plane == plane;
        }
    );
    std::erase(planes, plane);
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

void PhysicsWorld::addFluidVolume(FluidVolume* volume)
{
    if (volume != nullptr)
    {
        fluidVolumes.push_back(volume);
    }
}

void PhysicsWorld::removeFluidVolume(FluidVolume* volume)
{
    if (volume != nullptr)
    {
        std::erase(fluidVolumes, volume);
    }
}

void PhysicsWorld::clearFluidVolumes()
{
    fluidVolumes.clear();
}

const std::vector<PhysicsWorld::FluidVolume*>& PhysicsWorld::getFluidVolumes() const
{
    return fluidVolumes;
}

void PhysicsWorld::addMagneticField(MagneticField* field)
{
    if (field != nullptr &&
        std::find(magneticFields.begin(), magneticFields.end(), field) == magneticFields.end())
    {
        magneticFields.push_back(field);
    }
}

void PhysicsWorld::removeMagneticField(MagneticField* field)
{
    if (field != nullptr)
    {
        std::erase(magneticFields, field);
    }
}

void PhysicsWorld::clearMagneticFields()
{
    magneticFields.clear();
}

const std::vector<PhysicsWorld::MagneticField*>& PhysicsWorld::getMagneticFields() const
{
    return magneticFields;
}

void PhysicsWorld::setCoulombConstant(float k)
{
    coulombConstant = std::max(0.0f, k);
}

float PhysicsWorld::getCoulombConstant() const
{
    return coulombConstant;
}

void PhysicsWorld::addPortalPair(PortalPair* portal)
{
    if (portal != nullptr &&
        std::find(portalPairs.begin(), portalPairs.end(), portal) == portalPairs.end())
    {
        portalPairs.push_back(portal);
    }
}

void PhysicsWorld::removePortalPair(PortalPair* portal)
{
    if (portal != nullptr)
    {
        std::erase_if(
            portalCooldowns,
            [portal](const PortalCooldown& cd) { return cd.portal == portal; }
        );
        std::erase(portalPairs, portal);
    }
}

void PhysicsWorld::clearPortalPairs()
{
    portalPairs.clear();
    portalCooldowns.clear();
}

const std::vector<PhysicsWorld::PortalPair*>& PhysicsWorld::getPortalPairs() const
{
    return portalPairs;
}

void PhysicsWorld::addTimeZone(TimeZone* zone)
{
    if (zone != nullptr &&
        std::find(timeZones.begin(), timeZones.end(), zone) == timeZones.end())
    {
        timeZones.push_back(zone);
    }
}

void PhysicsWorld::removeTimeZone(TimeZone* zone)
{
    if (zone != nullptr)
    {
        std::erase(timeZones, zone);
    }
}

void PhysicsWorld::clearTimeZones()
{
    timeZones.clear();
}

const std::vector<PhysicsWorld::TimeZone*>& PhysicsWorld::getTimeZones() const
{
    return timeZones;
}

std::vector<PhysicsWorld::ThermalBlastEvent> PhysicsWorld::drainThermalBlastEvents()
{
    std::vector<ThermalBlastEvent> out;
    out.swap(thermalBlastEvents);
    return out;
}

void PhysicsWorld::detonateBody(RigidBody* body)
{
    if (body == nullptr)
    {
        return;
    }

    const Vector2 center = body->getPosition();
    const float radius = body->getExplosiveRadius();
    const float strength = body->getExplosiveStrength();

    // Disarm before blasting so chain reactions never double-detonate the same body.
    body->setExplosive(false);
    body->setBurning(false);
    body->setBurnTimer(0.0f);
    body->setTemperature(std::max(body->getTemperature(), 550.0f));
    body->setAwake(true);

    thermalBlastEvents.push_back(ThermalBlastEvent{ center, radius, strength });
    applyExplosion(center, radius, strength, 0.28f);

    // Extra radiant heat wave out to 1.35x blast radius so adjacent barrels ignite reliably.
    const float heatRadius = radius * 1.35f;
    const float heatRadiusSq = heatRadius * heatRadius;
    for (RigidBody* other : bodies)
    {
        if (other == nullptr || other == body || other->isSensor()) continue;
        const float distSq = (other->getPosition() - center).squaredMagnitude();
        if (distSq <= heatRadiusSq)
        {
            const float falloff = 1.0f - std::sqrt(distSq) / heatRadius;
            other->addHeat(360.0f * falloff);
            if (other->isDynamic()) other->setAwake(true);
        }
    }

    if (body->isFracturable())
    {
        queueFracture(body, center, Vector2(0.0f, -1.0f), strength);
    }
}

void PhysicsWorld::updateThermodynamics(float deltaTime)
{
    if (deltaTime <= 0.0f || bodies.empty())
    {
        return;
    }

    constexpr float kAmbientTemp = 20.0f;

    // 1) Passive cooling & high-speed aerodynamic / re-entry heating
    for (RigidBody* body : bodies)
    {
        if (body == nullptr) continue;
        const float curTemp = body->getTemperature();
        if (std::fabs(curTemp - kAmbientTemp) > 0.01f)
        {
            const float coolFactor = std::min(1.0f, body->getCoolingRate() * 0.02f * deltaTime);
            body->setTemperature(curTemp + (kAmbientTemp - curTemp) * coolFactor);
        }
        if (body->isDynamic())
        {
            const float speed = body->getVelocity().magnitude();
            if (speed > 14.0f)
            {
                const float excess = speed - 14.0f;
                const float coeff = body->isAerodynamicsEnabled() ? 0.85f : 0.35f;
                body->addHeat(excess * excess * coeff * deltaTime);
            }
        }
    }

    // 2) Frictional sliding & high-energy impact heating (ignore gentle/resting contacts)
    for (const CollisionEvent& ev : collisionBeginEvents)
    {
        const float normalImp = std::fabs(ev.normalImpulse);
        if (normalImp > 6.5f)
        {
            const float impactHeat = (normalImp - 6.5f) * 3.0f;
            if (ev.bodyA != nullptr && ev.bodyA->isDynamic()) ev.bodyA->addHeat(impactHeat);
            if (ev.bodyB != nullptr && ev.bodyB->isDynamic()) ev.bodyB->addHeat(impactHeat);
        }
    }
    for (const CollisionEvent& ev : activeCollisionEvents)
    {
        const float tangImp = std::fabs(ev.tangentImpulse);
        if (tangImp <= 1.2f)
        {
            continue;
        }
        const Vector2 velA = (ev.bodyA != nullptr) ? ev.bodyA->getVelocity() : Vector2(0.0f, 0.0f);
        const Vector2 velB = (ev.bodyB != nullptr) ? ev.bodyB->getVelocity() : Vector2(0.0f, 0.0f);
        const Vector2 relVel = velA - velB;
        const Vector2 tangDir(-ev.normal.y, ev.normal.x);
        const float slideSpeed = std::fabs(relVel.dot(tangDir));
        if (slideSpeed > 2.5f)
        {
            const float fricHeat = (slideSpeed - 2.5f) * tangImp * 4.5f * deltaTime;
            if (ev.bodyA != nullptr && ev.bodyA->isDynamic()) ev.bodyA->addHeat(fricHeat);
            if (ev.bodyB != nullptr && ev.bodyB->isDynamic()) ev.bodyB->addHeat(fricHeat);
        }
    }

    // 3) Active thruster exhaust plume heating
    for (const BodyThruster* thruster : thrusters)
    {
        if (thruster == nullptr || !thruster->enabled || thruster->body == nullptr) continue;
        if (thruster->fuelCapacity > 0.0f && thruster->fuelRemaining <= 0.0f) continue;

        const Vector2 origin = thruster->body->getWorldPoint(thruster->localPoint);
        const Vector2 plumeDir = thruster->body->getWorldVector(thruster->localDirection * -1.0f);
        if (plumeDir.squaredMagnitude() <= 1e-6f) continue;
        const Vector2 dir = plumeDir.normalized();
        constexpr float kPlumeLen = 4.0f;

        for (RigidBody* body : bodies)
        {
            if (body == nullptr || body == thruster->body || body->isSensor()) continue;
            const Vector2 toB = body->getPosition() - origin;
            const float dist = toB.magnitude();
            if (dist <= 0.05f || dist > kPlumeLen + body->getBoundingRadius()) continue;
            const float align = (toB / dist).dot(dir);
            if (align > 0.72f)
            {
                const float falloff = 1.0f - std::clamp(dist / (kPlumeLen + body->getBoundingRadius()), 0.0f, 1.0f);
                body->addHeat(240.0f * falloff * deltaTime);
            }
        }
    }

    // 4) SPH Lava / Burning Oil heating & quantity-based Water fire-extinguishing
    std::vector<RigidBody*> dousedBodies;
    if (!sphFluid.empty())
    {
        auto& particles = sphFluid.getParticles();
        std::vector<std::uint8_t> boiledWater(particles.size(), 0);
        for (RigidBody* body : bodies)
        {
            if (body == nullptr || body->isSensor()) continue;
            const float r = body->getBoundingRadius() + 0.42f;
            const float rSq = r * r;
            const Vector2 pos = body->getPosition();
            int lavaHits = 0;
            int burningOilHits = 0;
            int waterHits = 0;

            for (std::size_t pi = 0; pi < particles.size(); ++pi)
            {
                if (boiledWater[pi]) continue;
                SPHParticle& p = particles[pi];
                if ((p.position - pos).squaredMagnitude() > rSq) continue;

                if (p.material == SPHMaterial::Lava)
                {
                    if (lavaHits < 4) ++lavaHits;
                }
                else if (p.material == SPHMaterial::Oil && p.burning)
                {
                    if (burningOilHits < 4) ++burningOilHits;
                }
                else if (p.material == SPHMaterial::Water)
                {
                    ++waterHits;
                    if (body->isBurning() || body->getTemperature() > 110.0f)
                    {
                        // Small amounts of water boil into white steam while large quantities put out the fire!
                        p.temperature += 340.0f * deltaTime;
                        if (p.temperature >= 100.0f)
                        {
                            boiledWater[pi] = 1;
                            sphFluid.pushReactionEvent(p.position, SPHReactionType::Steam, 1.1f);
                        }
                    }
                }
            }

            if (lavaHits > 0)
            {
                body->addHeat(180.0f * static_cast<float>(lavaHits) * deltaTime);
            }
            if (burningOilHits > 0)
            {
                body->addHeat(155.0f * static_cast<float>(burningOilHits) * deltaTime);
            }
            if (waterHits > 0 && (body->isBurning() || body->getTemperature() > 25.0f))
            {
                if (body->isBurning()) dousedBodies.push_back(body);
                const float coolAmt = static_cast<float>(std::min(waterHits, 24)) * 75.0f * deltaTime;
                body->setTemperature(std::max(20.0f, body->getTemperature() - coolAmt));
                if (body->isBurning())
                {
                    body->setBurnTimer(std::max(0.0f, body->getBurnTimer() - static_cast<float>(waterHits) * 0.65f * deltaTime));
                    // Large enough water volume extinguishes the fire with a burst of white steam!
                    if (body->getTemperature() < body->getIgnitionTemp() * 0.85f || body->getBurnTimer() <= 0.0f)
                    {
                        body->setBurning(false);
                        body->setBurnTimer(0.0f);
                        sphFluid.pushReactionEvent(pos, SPHReactionType::FireDouse, 1.8f);
                    }
                }
            }
        }

        // Compact out water droplets that evaporated on hot/burning bodies
        std::size_t writeIdx = 0;
        for (std::size_t readIdx = 0; readIdx < particles.size(); ++readIdx)
        {
            if (!boiledWater[readIdx])
            {
                if (writeIdx != readIdx)
                {
                    particles[writeIdx] = particles[readIdx];
                }
                ++writeIdx;
            }
        }
        particles.resize(writeIdx);
    }

    // 5) Radiative / contact fire spread between nearby bodies
    const std::size_t n = bodies.size();
    for (std::size_t i = 0; i < n; ++i)
    {
        RigidBody* src = bodies[i];
        if (src == nullptr || (!src->isBurning() && src->getTemperature() < 180.0f)) continue;
        const float srcRadius = src->getBoundingRadius();
        const float srcPower = src->isBurning() ? 185.0f : 65.0f;
        for (std::size_t j = 0; j < n; ++j)
        {
            if (i == j) continue;
            RigidBody* dst = bodies[j];
            if (dst == nullptr || dst->isSensor()) continue;
            const float maxRange = srcRadius + dst->getBoundingRadius() + 1.45f;
            const float distSq = (dst->getPosition() - src->getPosition()).squaredMagnitude();
            if (distSq <= maxRange * maxRange)
            {
                const float falloff = 1.0f - std::sqrt(distSq) / maxRange;
                dst->addHeat(srcPower * falloff * deltaTime);
            }
        }
    }

    // 6) Ignition, burn timers & cascading detonations
    std::vector<RigidBody*> toDetonate;
    for (RigidBody* body : bodies)
    {
        if (body == nullptr) continue;

        if (!body->isBurning() &&
            (body->isFlammable() || body->isExplosive()) &&
            body->getTemperature() >= body->getIgnitionTemp())
        {
            body->setBurning(true);
            body->setBurnTimer(body->isExplosive() ? body->getExplosiveFuse() : 6.0f);
            if (body->isDynamic()) body->setAwake(true);
        }

        if (body->isBurning())
        {
            const bool beingDoused =
                std::find(dousedBodies.begin(), dousedBodies.end(), body) != dousedBodies.end();
            if (!beingDoused)
            {
                body->setTemperature(std::max(body->getTemperature(), body->getIgnitionTemp() + 180.0f));
            }
            body->setBurnTimer(body->getBurnTimer() - deltaTime);
            if (body->getBurnTimer() <= 0.0f)
            {
                if (body->isExplosive())
                {
                    toDetonate.push_back(body);
                }
                else
                {
                    body->setBurning(false);
                    body->setBurnTimer(0.0f);
                }
            }
        }
    }

    for (RigidBody* bomb : toDetonate)
    {
        detonateBody(bomb);
    }
}

void PhysicsWorld::addTriggerRule(TriggerRule* rule)
{
    if (rule != nullptr &&
        std::find(triggerRules.begin(), triggerRules.end(), rule) == triggerRules.end())
    {
        triggerRules.push_back(rule);
    }
}

void PhysicsWorld::removeTriggerRule(TriggerRule* rule)
{
    if (rule != nullptr)
    {
        std::erase(triggerRules, rule);
    }
}

void PhysicsWorld::clearTriggerRules()
{
    triggerRules.clear();
}

const std::vector<PhysicsWorld::TriggerRule*>& PhysicsWorld::getTriggerRules() const
{
    return triggerRules;
}

void PhysicsWorld::setTriggerKeyState(int keyIndex, bool pressed)
{
    if (keyIndex >= 0 && keyIndex < static_cast<int>(triggerKeyStates.size()))
    {
        triggerKeyStates[static_cast<std::size_t>(keyIndex)] = pressed;
    }
}

void PhysicsWorld::clearTriggerKeys()
{
    triggerKeyStates.fill(false);
    prevTriggerKeyStates.fill(false);
}

void PhysicsWorld::evaluateTriggerRules(float deltaTime)
{
    if (triggerRules.empty())
    {
        prevTriggerKeyStates = triggerKeyStates;
        return;
    }

    auto executeAction = [&](TriggerRule& rule)
    {
        rule.fired = true;
        rule.flashTimer = 0.45f;

        switch (rule.actionType)
        {
            case TriggerActionType::FireThruster:
            {
                if (rule.targetBody != nullptr)
                {
                    for (BodyThruster* t : thrusters)
                    {
                        if (t != nullptr && t->body == rule.targetBody)
                        {
                            t->enabled = true;
                        }
                    }
                    if (rule.targetBody->isDynamic()) rule.targetBody->setAwake(true);
                }
                else
                {
                    triggerRocketStage(std::clamp(static_cast<int>(std::round(rule.actionValue)), 1, 4));
                }
                break;
            }
            case TriggerActionType::TriggerDecoupler:
            {
                const int stageNum = std::clamp(static_cast<int>(std::round(rule.actionValue)), 1, 4);
                triggerRocketStage(stageNum);
                break;
            }
            case TriggerActionType::SetMotorSpeed:
            {
                for (RevoluteJoint* rj : revoluteJoints)
                {
                    if (rj != nullptr &&
                        (rule.targetBody == nullptr || rj->getBodyA() == rule.targetBody || rj->getBodyB() == rule.targetBody))
                    {
                        rj->enableMotor(true);
                        rj->setMotorSpeed(rule.actionValue);
                        if (rj->getBodyA() != nullptr && rj->getBodyA()->isDynamic()) rj->getBodyA()->setAwake(true);
                        if (rj->getBodyB() != nullptr && rj->getBodyB()->isDynamic()) rj->getBodyB()->setAwake(true);
                    }
                }
                for (PrismaticJoint* pj : prismaticJoints)
                {
                    if (pj != nullptr &&
                        (rule.targetBody == nullptr || pj->getBodyA() == rule.targetBody || pj->getBodyB() == rule.targetBody))
                    {
                        pj->enableMotor(true);
                        pj->setMotorSpeed(rule.actionValue);
                        if (pj->getBodyA() != nullptr && pj->getBodyA()->isDynamic()) pj->getBodyA()->setAwake(true);
                        if (pj->getBodyB() != nullptr && pj->getBodyB()->isDynamic()) pj->getBodyB()->setAwake(true);
                    }
                }
                for (WheelJoint* wj : wheelJoints)
                {
                    if (wj != nullptr &&
                        (rule.targetBody == nullptr || wj->getBodyA() == rule.targetBody || wj->getBodyB() == rule.targetBody))
                    {
                        wj->enableMotor(true);
                        wj->setMotorSpeed(rule.actionValue);
                        if (wj->getBodyA() != nullptr && wj->getBodyA()->isDynamic()) wj->getBodyA()->setAwake(true);
                        if (wj->getBodyB() != nullptr && wj->getBodyB()->isDynamic()) wj->getBodyB()->setAwake(true);
                    }
                }
                break;
            }
            case TriggerActionType::TogglePortal:
            {
                const int idx = std::max(0, static_cast<int>(std::round(rule.actionValue)));
                if (static_cast<std::size_t>(idx) < portalPairs.size() && portalPairs[idx] != nullptr)
                {
                    portalPairs[idx]->enabled = !portalPairs[idx]->enabled;
                    portalPairs[idx]->flashTimer = 0.3f;
                }
                break;
            }
            case TriggerActionType::SpawnImpulse:
            {
                RigidBody* target = (rule.targetBody != nullptr) ? rule.targetBody : rule.sourceBody;
                if (target != nullptr && target->isDynamic())
                {
                    target->setAwake(true);
                    target->applyImpulse(Vector2(0.0f, -rule.actionValue * target->getMass()));
                }
                break;
            }
            case TriggerActionType::DetonateBlast:
            {
                RigidBody* target = (rule.targetBody != nullptr) ? rule.targetBody : rule.sourceBody;
                if (target != nullptr)
                {
                    if (target->isExplosive())
                    {
                        detonateBody(target);
                    }
                    else
                    {
                        const Vector2 pos = target->getPosition();
                        const float radius = 4.5f;
                        const float strength = std::max(4.0f, rule.actionValue);
                        thermalBlastEvents.push_back(ThermalBlastEvent{ pos, radius, strength });
                        applyExplosion(pos, radius, strength, 0.25f);
                    }
                }
                break;
            }
        }
    };

    for (TriggerRule* rule : triggerRules)
    {
        if (rule == nullptr) continue;
        if (rule->flashTimer > 0.0f)
        {
            rule->flashTimer = std::max(0.0f, rule->flashTimer - deltaTime);
        }
        if (!rule->enabled || (rule->oneShot && rule->fired)) continue;

        bool triggered = false;
        switch (rule->eventType)
        {
            case TriggerEventType::SensorEnter:
                for (const SensorOverlapEvent& ev : sensorBeginEvents)
                {
                    if (rule->sourceBody == nullptr || ev.sensor == rule->sourceBody)
                    {
                        triggered = true;
                        break;
                    }
                }
                break;
            case TriggerEventType::ImpactThreshold:
                for (const CollisionEvent& ev : activeCollisionEvents)
                {
                    const bool match = (rule->sourceBody == nullptr) ||
                                       (ev.bodyA == rule->sourceBody) ||
                                       (ev.bodyB == rule->sourceBody);
                    if (match && std::fabs(ev.normalImpulse) >= rule->threshold)
                    {
                        triggered = true;
                        break;
                    }
                }
                break;
            case TriggerEventType::TimerInterval:
            {
                rule->timerAccum += deltaTime;
                const float interval = std::max(0.1f, rule->threshold);
                if (rule->timerAccum >= interval)
                {
                    rule->timerAccum -= interval;
                    triggered = true;
                }
                break;
            }
            case TriggerEventType::KeyPressed:
            {
                const int idx = std::clamp(rule->keyCode, 0, static_cast<int>(triggerKeyStates.size()) - 1);
                const bool now = triggerKeyStates[static_cast<std::size_t>(idx)];
                const bool prev = prevTriggerKeyStates[static_cast<std::size_t>(idx)];
                if (rule->actionType == TriggerActionType::SpawnImpulse ||
                    rule->actionType == TriggerActionType::DetonateBlast ||
                    rule->actionType == TriggerActionType::TriggerDecoupler ||
                    rule->actionType == TriggerActionType::TogglePortal)
                {
                    triggered = now && !prev; // clean rising edge
                }
                else
                {
                    triggered = now;
                }
                break;
            }
        }

        if (triggered)
        {
            executeAction(*rule);
        }
    }

    prevTriggerKeyStates = triggerKeyStates;
}

float PhysicsWorld::getBodyTimeScale(const RigidBody* body) const
{
    if (body == nullptr || timeZones.empty())
    {
        return 1.0f;
    }

    const Vector2 pos = body->getPosition();
    float scale = 1.0f;
    bool hitAny = false;
    for (const TimeZone* zone : timeZones)
    {
        if (zone == nullptr || !zone->enabled) continue;
        const float minX = std::min(zone->bounds.min.x, zone->bounds.max.x);
        const float maxX = std::max(zone->bounds.min.x, zone->bounds.max.x);
        const float minY = std::min(zone->bounds.min.y, zone->bounds.max.y);
        const float maxY = std::max(zone->bounds.min.y, zone->bounds.max.y);
        if (pos.x >= minX && pos.x <= maxX && pos.y >= minY && pos.y <= maxY)
        {
            scale *= std::clamp(zone->timeScale, 0.05f, 4.0f);
            hitAny = true;
        }
    }
    return hitAny ? std::clamp(scale, 0.05f, 4.0f) : 1.0f;
}

void PhysicsWorld::updatePortals(float deltaTime)
{
    if (deltaTime > 0.0f)
    {
        for (PortalCooldown& cd : portalCooldowns)
        {
            cd.timer -= deltaTime;
        }
        std::erase_if(
            portalCooldowns,
            [](const PortalCooldown& cd) { return cd.timer <= 0.0f; }
        );
        for (PortalPair* portal : portalPairs)
        {
            if (portal != nullptr && portal->flashTimer > 0.0f)
            {
                portal->flashTimer = std::max(0.0f, portal->flashTimer - deltaTime);
            }
        }
    }

    if (portalPairs.empty())
    {
        return;
    }

    auto onCooldown = [&](const RigidBody* body, const PortalPair* portal) -> bool
    {
        for (const PortalCooldown& cd : portalCooldowns)
        {
            if (cd.body == body && cd.portal == portal)
            {
                return true;
            }
        }
        return false;
    };

    auto tryTeleport = [&](
        RigidBody* body,
        PortalPair* portal,
        const Vector2& inCenter,
        const Vector2& inNormalRaw,
        float inHalfLen,
        const Vector2& outCenter,
        const Vector2& outNormalRaw,
        float outHalfLen
    ) -> bool
    {
        const Vector2 nIn = (inNormalRaw.squaredMagnitude() > 1e-6f) ? inNormalRaw.normalized() : Vector2(1.0f, 0.0f);
        const Vector2 nOut = (outNormalRaw.squaredMagnitude() > 1e-6f) ? outNormalRaw.normalized() : Vector2(-1.0f, 0.0f);
        const Vector2 tIn(-nIn.y, nIn.x);
        const Vector2 tOut(-nOut.y, nOut.x);

        const Vector2 vel = body->getVelocity();
        const float vNorm = vel.dot(nIn);
        if (vNorm >= -0.05f)
        {
            return false; // moving away from or parallel to portal face
        }

        const float r = std::max(0.15f, body->getMinimumExtent());
        const Vector2 rel = body->getPosition() - inCenter;
        const float dNorm = rel.dot(nIn);
        const float slab = std::max(0.28f, r * 0.78f);
        if (std::fabs(dNorm) > slab)
        {
            return false;
        }
        const float u = rel.dot(tIn);
        if (std::fabs(u) > inHalfLen + r * 0.35f)
        {
            return false;
        }

        const float clampedU = std::clamp(u, -outHalfLen * 0.85f, outHalfLen * 0.85f);
        const float boost = std::clamp(portal->exitSpeedBoost, 0.1f, 5.0f);
        const float vTang = vel.dot(tIn);
        const Vector2 exitPos = outCenter + tOut * (-clampedU) + nOut * (r + 0.16f);
        const Vector2 exitVel = (nOut * (-vNorm) + tOut * (-vTang)) * boost;
        const float rotDelta = std::atan2(nOut.y, nOut.x) - std::atan2(-nIn.y, -nIn.x);

        body->setPosition(exitPos);
        body->setVelocity(exitVel);
        body->setRotation(body->getRotation() + rotDelta);
        body->setAwake(true);

        portal->flashTimer = 0.35f;
        portalCooldowns.push_back(PortalCooldown{ body, portal, 0.22f });
        return true;
    };

    for (PortalPair* portal : portalPairs)
    {
        if (portal == nullptr || !portal->enabled) continue;
        for (RigidBody* body : bodies)
        {
            if (body == nullptr || !body->isDynamic() || body->isSensor()) continue;
            if (onCooldown(body, portal)) continue;

            if (tryTeleport(
                    body, portal,
                    portal->centerA, portal->normalA, portal->halfLengthA,
                    portal->centerB, portal->normalB, portal->halfLengthB))
            {
                continue;
            }
            if (portal->bidirectional)
            {
                tryTeleport(
                    body, portal,
                    portal->centerB, portal->normalB, portal->halfLengthB,
                    portal->centerA, portal->normalA, portal->halfLengthA
                );
            }
        }
    }
}

void PhysicsWorld::applyElectromagnetism()
{
    // 1) Pairwise Coulomb electrostatic forces (F = k_e * q1 * q2 / (r^2 + eps^2))
    if (coulombConstant > 0.0f && bodies.size() >= 2)
    {
        constexpr float kSoftSq = 0.35f * 0.35f;
        constexpr float kMaxPairForce = 250.0f;
        const std::size_t n = bodies.size();
        for (std::size_t i = 0; i < n; ++i)
        {
            RigidBody* a = bodies[i];
            if (a == nullptr || a->isSensor()) continue;
            const float qA = a->getElectricCharge();
            if (std::fabs(qA) <= 1e-5f) continue;

            for (std::size_t j = i + 1; j < n; ++j)
            {
                RigidBody* b = bodies[j];
                if (b == nullptr || b->isSensor()) continue;
                const float qB = b->getElectricCharge();
                if (std::fabs(qB) <= 1e-5f) continue;
                if (!a->isDynamic() && !b->isDynamic()) continue;

                const Vector2 diff = b->getPosition() - a->getPosition();
                const float rSq = diff.squaredMagnitude();
                if (rSq <= 1e-8f) continue;
                const float r = std::sqrt(rSq);
                const Vector2 dir = diff / r;
                float forceMag = coulombConstant * (qA * qB) / (rSq + kSoftSq);
                forceMag = std::clamp(forceMag, -kMaxPairForce, kMaxPairForce);
                // Positive forceMag (like charges) repels: pushes b along +dir, a along -dir
                const Vector2 fOnB = dir * forceMag;
                const Vector2 fOnA = fOnB * -1.0f;
                const float absF = std::fabs(forceMag);

                if (a->isDynamic())
                {
                    if (absF > 0.25f * a->getMass()) a->setAwake(true);
                    a->applyForce(fOnA);
                }
                if (b->isDynamic())
                {
                    if (absF > 0.25f * b->getMass()) b->setAwake(true);
                    b->applyForce(fOnB);
                }
            }
        }
    }

    // 2) Lorentz magnetic field deflection: F = q (v x B) with B = (0, 0, strengthB)
    if (!magneticFields.empty())
    {
        constexpr float kMaxLorentzForce = 250.0f;
        for (const MagneticField* field : magneticFields)
        {
            if (field == nullptr || !field->enabled || std::fabs(field->strengthB) <= 1e-6f)
            {
                continue;
            }
            const float minX = std::min(field->bounds.min.x, field->bounds.max.x);
            const float maxX = std::max(field->bounds.min.x, field->bounds.max.x);
            const float minY = std::min(field->bounds.min.y, field->bounds.max.y);
            const float maxY = std::max(field->bounds.min.y, field->bounds.max.y);

            for (RigidBody* body : bodies)
            {
                if (body == nullptr || !body->isDynamic() || body->isSensor()) continue;
                const float q = body->getElectricCharge();
                if (std::fabs(q) <= 1e-5f) continue;

                const Vector2 pos = body->getPosition();
                if (pos.x < minX || pos.x > maxX || pos.y < minY || pos.y > maxY) continue;

                const Vector2 v = body->getVelocity();
                Vector2 fLorentz(v.y * field->strengthB * q, -v.x * field->strengthB * q);
                const float fSq = fLorentz.squaredMagnitude();
                if (fSq > kMaxLorentzForce * kMaxLorentzForce)
                {
                    fLorentz = fLorentz * (kMaxLorentzForce / std::sqrt(fSq));
                }
                if (fSq > 1e-6f)
                {
                    body->setAwake(true);
                    body->applyForce(fLorentz);
                }
            }
        }
    }
}

void PhysicsWorld::addThruster(BodyThruster* thruster)
{
    if (thruster != nullptr)
    {
        thrusters.push_back(thruster);
    }
}

void PhysicsWorld::removeThruster(BodyThruster* thruster)
{
    if (thruster != nullptr)
    {
        std::erase(thrusters, thruster);
    }
}

void PhysicsWorld::clearThrusters()
{
    thrusters.clear();
}

const std::vector<PhysicsWorld::BodyThruster*>& PhysicsWorld::getThrusters() const
{
    return thrusters;
}

void PhysicsWorld::addGravityWell(GravityWell* well)
{
    if (well != nullptr)
    {
        gravityWells.push_back(well);
    }
}

void PhysicsWorld::removeGravityWell(GravityWell* well)
{
    if (well != nullptr)
    {
        std::erase(gravityWells, well);
    }
}

void PhysicsWorld::clearGravityWells()
{
    gravityWells.clear();
}

const std::vector<PhysicsWorld::GravityWell*>& PhysicsWorld::getGravityWells() const
{
    return gravityWells;
}

void PhysicsWorld::addStageDecoupler(StageDecoupler* decoupler)
{
    if (decoupler != nullptr)
    {
        stageDecouplers.push_back(decoupler);
    }
}

void PhysicsWorld::removeStageDecoupler(StageDecoupler* decoupler)
{
    if (decoupler != nullptr)
    {
        std::erase(stageDecouplers, decoupler);
    }
}

void PhysicsWorld::clearStageDecouplers()
{
    stageDecouplers.clear();
}

const std::vector<PhysicsWorld::StageDecoupler*>& PhysicsWorld::getStageDecouplers() const
{
    return stageDecouplers;
}

std::size_t PhysicsWorld::triggerRocketStage(int stageNumber)
{
    std::size_t activated = 0;

    for (StageDecoupler* decoupler : stageDecouplers)
    {
        if (decoupler == nullptr ||
            decoupler->triggered ||
            decoupler->stage != stageNumber ||
            decoupler->weldJoint == nullptr ||
            decoupler->weldJoint->isBroken())
        {
            continue;
        }

        RigidBody* a = decoupler->weldJoint->getBodyA();
        RigidBody* b = decoupler->weldJoint->getBodyB();
        decoupler->weldJoint->breakJoint();
        decoupler->triggered = true;
        activated++;

        if (a != nullptr && b != nullptr)
        {
            Vector2 axis = b->getPosition() - a->getPosition();
            if (axis.squaredMagnitude() <= 1e-6f)
            {
                axis = Vector2(0.0f, -1.0f);
            }
            else
            {
                axis = axis.normalized();
            }

            if (a->getInverseMass() > 0.0f)
            {
                a->setAwake(true);
                a->applyImpulse(axis * (-decoupler->separationImpulse));
            }
            if (b->getInverseMass() > 0.0f)
            {
                b->setAwake(true);
                b->applyImpulse(axis * decoupler->separationImpulse);
            }
        }
    }

    for (BodyThruster* thruster : thrusters)
    {
        if (thruster == nullptr ||
            thruster->body == nullptr ||
            thruster->isRCS ||
            thruster->stage != stageNumber)
        {
            continue;
        }
        if (thruster->fuelCapacity > 0.0f && thruster->fuelRemaining <= 0.0f)
        {
            continue;
        }
        thruster->ignitionTimer = 0.0f;
        thruster->enabled = true;
        if (thruster->body->getInverseMass() > 0.0f)
        {
            thruster->body->setAwake(true);
        }
        activated++;
    }

    return activated;
}

PhysicsWorld::OrbitPrediction PhysicsWorld::computeOrbitPrediction(
    const RigidBody& body,
    std::size_t sampleCount
) const
{
    OrbitPrediction pred;
    if (gravityWells.empty() || body.isStatic() || sampleCount < 8)
    {
        return pred;
    }

    const GravityWell* bestWell = nullptr;
    float bestPull = 0.0f;
    const Vector2 bodyPos = body.getPosition();

    for (const GravityWell* well : gravityWells)
    {
        if (well == nullptr || !well->enabled || well->strengthMu <= 0.0f)
        {
            continue;
        }
        const Vector2 center = well->effectiveCenter();
        const float distSq = (bodyPos - center).squaredMagnitude();
        if (well->maxRadius > 0.0f && distSq > well->maxRadius * well->maxRadius)
        {
            continue;
        }
        const float effDistSq = std::max(distSq, well->minRadius * well->minRadius);
        const float pull = well->strengthMu / effDistSq;
        if (pull > bestPull)
        {
            bestPull = pull;
            bestWell = well;
        }
    }

    if (bestWell == nullptr)
    {
        return pred;
    }

    const Vector2 center = bestWell->effectiveCenter();
    const Vector2 rVec = bodyPos - center;
    const float r = rVec.magnitude();
    if (r <= 1e-4f)
    {
        return pred;
    }

    const Vector2 v = body.getVelocity();
    const float vSq = v.squaredMagnitude();
    const float mu = bestWell->strengthMu;
    const float h = rVec.x * v.y - rVec.y * v.x;
    const float p = (h * h) / mu;

    pred.valid = true;
    pred.primaryWell = bestWell;
    pred.center = center;

    if (p < 1e-4f)
    {
        // Degenerate radial drop/ascent line.
        pred.boundEllipse = false;
        pred.suborbitalImpact = true;
        pred.eccentricity = 1.0f;
        pred.periapsisRadius = 0.0f;
        pred.apoapsisRadius = r;
        const Vector2 unitR = rVec / r;
        pred.periapsisPoint = center + unitR * bestWell->minRadius;
        pred.apoapsisPoint = bodyPos;
        pred.points.push_back(bodyPos);
        pred.points.push_back(pred.periapsisPoint);
        return pred;
    }

    const Vector2 eVec = (rVec * (vSq - mu / r) - v * rVec.dot(v)) / mu;
    const float e = eVec.magnitude();
    pred.eccentricity = e;

    const float omegaP = (e > 1e-5f)
        ? std::atan2(eVec.y, eVec.x)
        : std::atan2(rVec.y, rVec.x);
    const Vector2 pDir(std::cos(omegaP), std::sin(omegaP));

    pred.periapsisRadius = p / (1.0f + e);
    pred.periapsisPoint = center + pDir * pred.periapsisRadius;
    pred.suborbitalImpact = (pred.periapsisRadius < bestWell->minRadius);

    constexpr float kPiFloat = 3.14159265358979323846f;
    constexpr float kTwoPiFloat = 6.28318530717958647692f;
    if (e < 0.995f)
    {
        pred.boundEllipse = true;
        pred.apoapsisRadius = p / (1.0f - e);
        pred.apoapsisPoint = center - pDir * pred.apoapsisRadius;
        pred.points.reserve(sampleCount + 1);
        for (std::size_t i = 0; i <= sampleCount; ++i)
        {
            const float nu = (kTwoPiFloat * static_cast<float>(i)) / static_cast<float>(sampleCount);
            const float rad = p / (1.0f + e * std::cos(nu));
            const float th = omegaP + nu;
            pred.points.emplace_back(
                center.x + std::cos(th) * rad,
                center.y + std::sin(th) * rad
            );
        }
    }
    else
    {
        pred.boundEllipse = false;
        pred.apoapsisRadius = 0.0f;
        pred.apoapsisPoint = pred.periapsisPoint;

        const float thetaCur = std::atan2(rVec.y, rVec.x);
        float nuCur = std::fmod(thetaCur - omegaP + kPiFloat, kTwoPiFloat);
        if (nuCur < 0.0f) nuCur += kTwoPiFloat;
        nuCur -= kPiFloat;

        const float nuAsym = (e > 1.0001f) ? std::acos(-1.0f / e) * 0.94f : 2.65f;
        const float dirSign = (h >= 0.0f) ? 1.0f : -1.0f;
        const float nuEnd = dirSign * nuAsym;
        const float maxPlotR = (bestWell->maxRadius > 0.0f)
            ? bestWell->maxRadius
            : 60.0f;

        pred.points.reserve(sampleCount + 1);
        for (std::size_t i = 0; i <= sampleCount; ++i)
        {
            const float t = static_cast<float>(i) / static_cast<float>(sampleCount);
            const float nu = nuCur + (nuEnd - nuCur) * t;
            const float denom = 1.0f + e * std::cos(nu);
            if (denom <= 1e-3f)
            {
                break;
            }
            const float rad = p / denom;
            if (rad > maxPlotR)
            {
                const float th = omegaP + nu;
                pred.points.emplace_back(
                    center.x + std::cos(th) * maxPlotR,
                    center.y + std::sin(th) * maxPlotR
                );
                break;
            }
            const float th = omegaP + nu;
            pred.points.emplace_back(
                center.x + std::cos(th) * rad,
                center.y + std::sin(th) * rad
            );
        }
    }

    return pred;
}

namespace
{
    Vector2 rotateLocalVec(const Vector2& v, float cosTheta, float sinTheta)
    {
        return Vector2(
            v.x * cosTheta - v.y * sinTheta,
            v.x * sinTheta + v.y * cosTheta
        );
    }

    std::vector<Vector2> extractLocalConvexVertices(const RigidBody& body)
    {
        switch (body.getColliderType())
        {
        case ColliderType::Polygon:
            return body.getPolygonCollider().getVertices();
        case ColliderType::OBB:
        {
            const float hw = body.getOBBCollider().getHalfWidth();
            const float hh = body.getOBBCollider().getHalfHeight();
            return {
                Vector2(-hw, -hh),
                Vector2(hw, -hh),
                Vector2(hw, hh),
                Vector2(-hw, hh)
            };
        }
        case ColliderType::AABB:
        {
            const float hw = body.getAABBCollider().getHalfWidth();
            const float hh = body.getAABBCollider().getHalfHeight();
            return {
                Vector2(-hw, -hh),
                Vector2(hw, -hh),
                Vector2(hw, hh),
                Vector2(-hw, hh)
            };
        }
        case ColliderType::Circle:
        {
            const float r = body.getCollider().getRadius();
            if (r >= 0.20f)
            {
                return PolygonCollider::makeRegular(10, r).getVertices();
            }
            return {};
        }
        default:
            return {};
        }
    }

    bool computePolyAreaAndCentroid(
        const std::vector<Vector2>& pts,
        float& outArea,
        Vector2& outCentroid
    )
    {
        outArea = 0.0f;
        outCentroid = Vector2(0.0f, 0.0f);
        if (pts.size() < 3)
        {
            return false;
        }

        const Vector2 origin = pts[0];
        float twiceArea = 0.0f;
        Vector2 centAccum(0.0f, 0.0f);
        for (std::size_t i = 1; i + 1 < pts.size(); ++i)
        {
            const Vector2 a = pts[i] - origin;
            const Vector2 b = pts[i + 1] - origin;
            const float triTwice = a.cross(b);
            twiceArea += triTwice;
            centAccum += (a + b) * triTwice;
        }

        if (std::fabs(twiceArea) <= 1e-6f)
        {
            return false;
        }

        outArea = 0.5f * std::fabs(twiceArea);
        outCentroid = origin + centAccum / (3.0f * twiceArea);
        return true;
    }

    std::vector<Vector2> clipPolygonHalfPlane(
        const std::vector<Vector2>& poly,
        const Vector2& planePoint,
        const Vector2& outwardNormal
    )
    {
        std::vector<Vector2> out;
        if (poly.size() < 3)
        {
            return out;
        }
        out.reserve(poly.size() + 1);

        const std::size_t n = poly.size();
        for (std::size_t i = 0; i < n; ++i)
        {
            const Vector2& a = poly[i];
            const Vector2& b = poly[(i + 1) % n];
            const float dA = (a - planePoint).dot(outwardNormal);
            const float dB = (b - planePoint).dot(outwardNormal);
            const bool inA = (dA <= 0.0f);
            const bool inB = (dB <= 0.0f);

            if (inA)
            {
                if (inB)
                {
                    out.push_back(b);
                }
                else if (std::fabs(dA - dB) > 1e-7f)
                {
                    const float t = std::clamp(dA / (dA - dB), 0.0f, 1.0f);
                    out.push_back(a + (b - a) * t);
                }
            }
            else if (inB && std::fabs(dA - dB) > 1e-7f)
            {
                const float t = std::clamp(dA / (dA - dB), 0.0f, 1.0f);
                out.push_back(a + (b - a) * t);
                out.push_back(b);
            }
        }
        return out;
    }

    bool sanitizeConvexCell(
        std::vector<Vector2>& pts,
        float& outArea,
        Vector2& outCentroid
    )
    {
        if (pts.size() < 3)
        {
            return false;
        }

        // Remove near-duplicate vertices cleanly.
        constexpr float kMinEdgeSq = 3.0e-3f * 3.0e-3f;
        std::vector<Vector2> dedup;
        dedup.reserve(pts.size());
        for (const Vector2& p : pts)
        {
            if (dedup.empty() || (p - dedup.back()).squaredMagnitude() > kMinEdgeSq)
            {
                dedup.push_back(p);
            }
        }
        if (dedup.size() >= 2 && (dedup.front() - dedup.back()).squaredMagnitude() <= kMinEdgeSq)
        {
            dedup.pop_back();
        }
        pts = std::move(dedup);
        if (pts.size() < 3)
        {
            return false;
        }

        // Ensure CCW winding before convexity check.
        float areaTmp = 0.0f;
        Vector2 centTmp;
        if (!computePolyAreaAndCentroid(pts, areaTmp, centTmp))
        {
            return false;
        }
        {
            const Vector2 origin = pts[0];
            float signedTwice = 0.0f;
            for (std::size_t i = 1; i + 1 < pts.size(); ++i)
            {
                signedTwice += (pts[i] - origin).cross(pts[i + 1] - origin);
            }
            if (signedTwice < 0.0f)
            {
                std::reverse(pts.begin(), pts.end());
            }
        }

        // Prune collinear or nearly-degenerate chamfer vertices so PolygonCollider never throws.
        bool changed = true;
        while (changed && pts.size() >= 3)
        {
            changed = false;
            const std::size_t n = pts.size();
            for (std::size_t i = 0; i < n; ++i)
            {
                const Vector2& prev = pts[(i + n - 1) % n];
                const Vector2& cur = pts[i];
                const Vector2& next = pts[(i + 1) % n];
                const Vector2 e1 = cur - prev;
                const Vector2 e2 = next - cur;
                const float l1 = e1.magnitude();
                const float l2 = e2.magnitude();
                if (l1 < 3.0e-3f || l2 < 3.0e-3f || e1.cross(e2) <= 2.5e-4f)
                {
                    pts.erase(pts.begin() + static_cast<std::ptrdiff_t>(i));
                    changed = true;
                    break;
                }
            }
        }
        if (pts.size() < 3)
        {
            return false;
        }

        if (!computePolyAreaAndCentroid(pts, outArea, outCentroid) || outArea < 0.015f)
        {
            return false;
        }

        // Exact PolygonCollider precondition verification.
        const std::size_t n = pts.size();
        for (std::size_t i = 0; i < n; ++i)
        {
            const Vector2 edge = pts[(i + 1) % n] - pts[i];
            const Vector2 nextEdge = pts[(i + 2) % n] - pts[(i + 1) % n];
            if (edge.squaredMagnitude() <= 1e-6f || edge.cross(nextEdge) <= 1e-5f)
            {
                return false;
            }
        }
        return true;
    }
}

void PhysicsWorld::queueFracture(
    RigidBody* body,
    const Vector2& impactPoint,
    const Vector2& impactNormal,
    float impulse
)
{
    if (body == nullptr ||
        !body->isFracturable() ||
        body->getFractureGeneration() >= body->getMaxFractureDepth() ||
        body->isSensor())
    {
        return;
    }
    if (std::find(bodies.begin(), bodies.end(), body) == bodies.end())
    {
        return;
    }

    for (PendingFracture& existing : pendingFractures)
    {
        if (existing.body == body)
        {
            if (impulse > existing.impactImpulse)
            {
                existing.impactPoint = impactPoint;
                existing.impactNormal = impactNormal;
                existing.impactImpulse = impulse;
            }
            return;
        }
    }

    pendingFractures.push_back(PendingFracture{
        body,
        impactPoint,
        impactNormal,
        impulse
    });
}

const std::vector<PhysicsWorld::PendingFracture>& PhysicsWorld::getPendingFractures() const
{
    return pendingFractures;
}

std::size_t PhysicsWorld::processPendingFractures(
    std::vector<RigidBody>& shardStorage,
    std::vector<FractureResult>* outResults
)
{
    if (pendingFractures.empty())
    {
        return 0;
    }

    std::vector<PendingFracture> work = std::move(pendingFractures);
    pendingFractures.clear();

    std::size_t fracturedParents = 0;
    for (const PendingFracture& pf : work)
    {
        RigidBody* parent = pf.body;
        if (parent == nullptr ||
            !parent->isFracturable() ||
            parent->getFractureGeneration() >= parent->getMaxFractureDepth() ||
            std::find(bodies.begin(), bodies.end(), parent) == bodies.end())
        {
            continue;
        }

        const std::vector<Vector2> polyVerts = extractLocalConvexVertices(*parent);
        float parentArea = 0.0f;
        Vector2 parentCentroid(0.0f, 0.0f);
        if (polyVerts.size() < 3 || !computePolyAreaAndCentroid(polyVerts, parentArea, parentCentroid) || parentArea < 0.06f)
        {
            continue;
        }

        Vector2 bbMin = polyVerts[0];
        Vector2 bbMax = polyVerts[0];
        for (const Vector2& v : polyVerts)
        {
            bbMin.x = std::min(bbMin.x, v.x);
            bbMin.y = std::min(bbMin.y, v.y);
            bbMax.x = std::max(bbMax.x, v.x);
            bbMax.y = std::max(bbMax.y, v.y);
        }
        const float halfW = std::max(0.15f, 0.5f * (bbMax.x - bbMin.x));
        const float halfH = std::max(0.15f, 0.5f * (bbMax.y - bbMin.y));

        const float rot = parent->getRotation();
        const float cosR = std::cos(rot);
        const float sinR = std::sin(rot);
        const Vector2 parentPos = parent->getPosition();
        const Vector2 parentVel = parent->getVelocity();
        const float parentOmega = parent->getAngularVelocity();

        Vector2 localImpact = rotateLocalVec(pf.impactPoint - parentPos, cosR, -sinR);
        localImpact.x = std::clamp(localImpact.x, bbMin.x * 0.85f, bbMax.x * 0.85f);
        localImpact.y = std::clamp(localImpact.y, bbMin.y * 0.85f, bbMax.y * 0.85f);

        const int targetShards = std::clamp(parent->getFractureShardCount(), 2, 14);
        std::vector<Vector2> sites;
        sites.reserve(static_cast<std::size_t>(targetShards));
        constexpr float kGoldenAngle = 2.39996323f;
        const float phase = std::fmod(std::fabs(pf.impactPoint.x * 1.7f + pf.impactPoint.y * 2.3f), 6.283185f);

        for (int i = 0; i < targetShards; ++i)
        {
            const float rFrac = std::sqrt((static_cast<float>(i) + 0.35f) / static_cast<float>(targetShards));
            const float theta = phase + static_cast<float>(i) * kGoldenAngle;
            Vector2 site = (i == 0)
                ? (localImpact * 0.65f + Vector2(std::cos(theta) * 0.08f, std::sin(theta) * 0.08f))
                : Vector2(
                    localImpact.x * (1.0f - rFrac * 0.7f) + std::cos(theta) * halfW * rFrac * 0.92f,
                    localImpact.y * (1.0f - rFrac * 0.7f) + std::sin(theta) * halfH * rFrac * 0.92f
                );
            site.x = std::clamp(site.x, bbMin.x * 0.94f, bbMax.x * 0.94f);
            site.y = std::clamp(site.y, bbMin.y * 0.94f, bbMax.y * 0.94f);

            bool tooClose = false;
            for (const Vector2& existingSite : sites)
            {
                if ((site - existingSite).squaredMagnitude() < 0.015f)
                {
                    tooClose = true;
                    break;
                }
            }
            if (!tooClose)
            {
                sites.push_back(site);
            }
        }

        struct ShardCandidate
        {
            std::vector<Vector2> localVerts;
            float area = 0.0f;
            Vector2 centroid;
        };
        std::vector<ShardCandidate> validShards;
        validShards.reserve(sites.size());

        for (std::size_t i = 0; i < sites.size(); ++i)
        {
            std::vector<Vector2> cell = polyVerts;
            for (std::size_t j = 0; j < sites.size() && cell.size() >= 3; ++j)
            {
                if (i == j)
                {
                    continue;
                }
                const Vector2 diff = sites[j] - sites[i];
                if (diff.squaredMagnitude() <= 1e-8f)
                {
                    continue;
                }
                const Vector2 mid = (sites[i] + sites[j]) * 0.5f;
                cell = clipPolygonHalfPlane(cell, mid, diff);
            }

            float cellArea = 0.0f;
            Vector2 cellCent;
            if (sanitizeConvexCell(cell, cellArea, cellCent))
            {
                validShards.push_back(ShardCandidate{ std::move(cell), cellArea, cellCent });
            }
        }

        // Guaranteed binary split fallback for ultra-thin beams if radial Voronoi collapsed.
        if (validShards.size() < 2)
        {
            validShards.clear();
            Vector2 splitDir = rotateLocalVec(pf.impactNormal, cosR, -sinR);
            if (splitDir.squaredMagnitude() <= 1e-6f)
            {
                splitDir = Vector2(1.0f, 0.2f);
            }
            splitDir = splitDir.normalized();
            std::vector<Vector2> sideA = clipPolygonHalfPlane(polyVerts, parentCentroid, splitDir);
            std::vector<Vector2> sideB = clipPolygonHalfPlane(polyVerts, parentCentroid, splitDir * -1.0f);
            float a1 = 0.0f, a2 = 0.0f;
            Vector2 c1, c2;
            if (sanitizeConvexCell(sideA, a1, c1) && sanitizeConvexCell(sideB, a2, c2))
            {
                validShards.push_back(ShardCandidate{ std::move(sideA), a1, c1 });
                validShards.push_back(ShardCandidate{ std::move(sideB), a2, c2 });
            }
        }

        if (validShards.size() < 2)
        {
            continue;
        }
        if (shardStorage.size() + validShards.size() > shardStorage.capacity())
        {
            continue;
        }

        float totalShardArea = 0.0f;
        for (const ShardCandidate& sc : validShards)
        {
            totalShardArea += sc.area;
        }
        if (totalShardArea <= 1e-5f)
        {
            continue;
        }

        const float parentMass = parent->isDynamic()
            ? std::max(0.05f, parent->getMass())
            : std::max(0.6f, parentArea * 2.0f);
        const int nextGen = parent->getFractureGeneration() + 1;
        const int nextMaxDepth = parent->getMaxFractureDepth();
        const float nextThreshold = std::max(2.0f, parent->getFractureImpulseThreshold() * 0.85f);
        const int nextShardCount = std::max(3, parent->getFractureShardCount() - 1);
        const float scatterMag = std::clamp(0.45f + pf.impactImpulse * 0.04f, 0.4f, 3.4f);

        // Snapshot parent attributes before removeBody().
        const Material parentMat = parent->getMaterial();
        const CollisionFilter parentFilter = parent->getCollisionFilter();
        const float parentLinDamp = parent->getLinearDamping();
        const float parentAngDamp = parent->getAngularDamping();
        const bool parentAero = parent->isAerodynamicsEnabled();
        const float parentLift = parent->getAeroLiftCoefficient();
        const float parentDrag = parent->getAeroDragCoefficient();
        const float parentMagnus = parent->getAeroMagnusCoefficient();
        const bool parentSticky = parent->isSticky();
        const float parentStickyThresh = parent->getStickyThreshold();
        const float parentStickyForce = parent->getStickyBreakForce();
        const float parentStickyTorque = parent->getStickyBreakTorque();
        const float parentCharge = parent->getElectricCharge();
        const float parentTemp = parent->getTemperature();
        const float parentIgTemp = parent->getIgnitionTemp();
        const bool parentFlammable = parent->isFlammable();
        const bool parentBurning = parent->isBurning();
        const float parentBurnTimer = parent->getBurnTimer();
        const bool parentSoundOn = parent->isSoundEnabled();
        const int parentSoundMat = parent->getSoundMaterial();
        const std::string parentCustomSound = parent->getCustomImpactSoundPath();

        removeBody(parent);
        fracturedParents++;

        FractureResult rec;
        rec.parentBody = parent;
        rec.impactPoint = pf.impactPoint;
        rec.shards.reserve(validShards.size());

        for (std::size_t k = 0; k < validShards.size(); ++k)
        {
            const ShardCandidate& sc = validShards[k];
            const float shardMass = std::max(0.02f, parentMass * (sc.area / totalShardArea));
            const Vector2 worldOffset = rotateLocalVec(sc.centroid, cosR, sinR);
            const Vector2 shardPos = parentPos + worldOffset;

            const Vector2 rotationalVel(-parentOmega * worldOffset.y, parentOmega * worldOffset.x);
            Vector2 outFromHit = shardPos - pf.impactPoint;
            if (outFromHit.squaredMagnitude() <= 1e-6f)
            {
                outFromHit = worldOffset;
            }
            const Vector2 scatterVel = (outFromHit.squaredMagnitude() > 1e-6f)
                ? (outFromHit.normalized() * scatterMag)
                : Vector2(0.0f, 0.0f);

            const float tumble = ((k % 2) == 0 ? 1.0f : -1.0f) * (0.6f + 0.35f * static_cast<float>(k % 3));

            shardStorage.emplace_back(
                shardMass,
                shardPos,
                PolygonCollider(sc.localVerts),
                rot,
                parentMat.getRestitution()
            );
            RigidBody& shard = shardStorage.back();
            shard.getMaterial().setDynamicFriction(0.0f);
            shard.getMaterial().setStaticFriction(parentMat.getStaticFriction());
            shard.getMaterial().setDynamicFriction(parentMat.getDynamicFriction());
            shard.getMaterial().setRollingResistance(parentMat.getRollingResistance());
            shard.setCollisionFilter(parentFilter);
            shard.setLinearDamping(parentLinDamp);
            shard.setAngularDamping(parentAngDamp);
            shard.setAerodynamicsEnabled(parentAero);
            shard.setAeroLiftCoefficient(parentLift);
            shard.setAeroDragCoefficient(parentDrag);
            shard.setAeroMagnusCoefficient(parentMagnus);
            shard.setVelocity(parentVel + rotationalVel + scatterVel);
            shard.setAngularVelocity(parentOmega + tumble);
            shard.setFractureGeneration(nextGen);
            shard.setMaxFractureDepth(nextMaxDepth);
            shard.setFractureImpulseThreshold(nextThreshold);
            shard.setFractureShardCount(nextShardCount);
            shard.setFracturable(nextGen < nextMaxDepth && sc.area >= 0.14f);
            shard.setSticky(parentSticky);
            shard.setStickyThreshold(parentStickyThresh);
            shard.setStickyBreakForce(parentStickyForce);
            shard.setStickyBreakTorque(parentStickyTorque);
            shard.setElectricCharge(parentCharge * (sc.area / totalShardArea));
            shard.setTemperature(parentTemp);
            shard.setIgnitionTemp(parentIgTemp);
            shard.setFlammable(parentFlammable);
            shard.setBurning(parentBurning);
            shard.setBurnTimer(parentBurnTimer);
            shard.setSoundEnabled(parentSoundOn);
            shard.setSoundMaterial(parentSoundMat);
            shard.setCustomImpactSoundPath(parentCustomSound);
            shard.setAwake(true);

            addBody(&shard);
            rec.shards.push_back(&shard);
        }

        if (outResults != nullptr)
        {
            outResults->push_back(std::move(rec));
        }
    }

    return fracturedParents;
}

std::size_t PhysicsWorld::sliceBodiesWithSegment(
    const Vector2& segA,
    const Vector2& segB,
    std::vector<RigidBody>& shardStorage,
    std::vector<FractureResult>* outResults
)
{
    if ((segB - segA).squaredMagnitude() <= 1e-6f)
    {
        return 0;
    }

    // Snapshot candidate pointers because removeBody/addBody mutate `bodies`.
    const std::vector<RigidBody*> candidates = bodies;
    std::size_t slicedCount = 0;

    for (RigidBody* parent : candidates)
    {
        if (parent == nullptr ||
            parent->isSensor() ||
            std::find(bodies.begin(), bodies.end(), parent) == bodies.end())
        {
            continue;
        }
        if (shardStorage.size() + 2 > shardStorage.capacity())
        {
            break;
        }

        const std::vector<Vector2> polyVerts = extractLocalConvexVertices(*parent);
        float parentArea = 0.0f;
        Vector2 parentCentroid(0.0f, 0.0f);
        if (polyVerts.size() < 3 ||
            !computePolyAreaAndCentroid(polyVerts, parentArea, parentCentroid) ||
            parentArea < 0.06f)
        {
            continue;
        }

        const float rot = parent->getRotation();
        const float cosR = std::cos(rot);
        const float sinR = std::sin(rot);
        const Vector2 parentPos = parent->getPosition();

        const Vector2 localA = rotateLocalVec(segA - parentPos, cosR, -sinR);
        const Vector2 localB = rotateLocalVec(segB - parentPos, cosR, -sinR);
        const Vector2 segDir = localB - localA;
        if (segDir.squaredMagnitude() <= 1e-6f)
        {
            continue;
        }

        // Cyrus-Beck check ensuring blade passes cleanly from outside edge to outside edge.
        float tEnter = 0.0f;
        float tExit = 1.0f;
        bool misses = false;
        const std::size_t nv = polyVerts.size();
        for (std::size_t i = 0; i < nv; ++i)
        {
            const Vector2& v0 = polyVerts[i];
            const Vector2& v1 = polyVerts[(i + 1) % nv];
            const Vector2 edge = v1 - v0;
            const Vector2 outward(edge.y, -edge.x);
            const float num = outward.dot(v0 - localA);
            const float den = outward.dot(segDir);
            if (std::fabs(den) <= 1e-7f)
            {
                if (outward.dot(localA - v0) > 0.0f)
                {
                    misses = true;
                    break;
                }
            }
            else
            {
                const float t = num / den;
                if (den < 0.0f)
                {
                    tEnter = std::max(tEnter, t);
                }
                else
                {
                    tExit = std::min(tExit, t);
                }
                if (tEnter > tExit)
                {
                    misses = true;
                    break;
                }
            }
        }
        if (misses || tEnter <= 1e-4f || tExit >= (1.0f - 1e-4f) || (tExit - tEnter) <= 2e-3f)
        {
            continue;
        }

        const Vector2 cutNormal = Vector2(-segDir.y, segDir.x).normalized();
        std::vector<Vector2> sideA = clipPolygonHalfPlane(polyVerts, localA, cutNormal);
        std::vector<Vector2> sideB = clipPolygonHalfPlane(polyVerts, localA, cutNormal * -1.0f);

        float areaA = 0.0f, areaB = 0.0f;
        Vector2 centA, centB;
        if (!sanitizeConvexCell(sideA, areaA, centA) ||
            !sanitizeConvexCell(sideB, areaB, centB) ||
            (areaA + areaB) <= 1e-5f)
        {
            continue;
        }

        const float totalArea = areaA + areaB;
        const bool parentFrac = parent->isFracturable();
        const bool keepStatic = (parent->isStatic() && !parentFrac);
        const float parentMass = keepStatic
            ? 0.0f
            : (parent->isDynamic() ? std::max(0.05f, parent->getMass()) : std::max(0.6f, parentArea * 2.0f));
        const Vector2 parentVel = parent->getVelocity();
        const float parentOmega = parent->getAngularVelocity();
        const Vector2 cutCenterWorld = (segA + segB) * 0.5f;
        const Vector2 worldCutNormal = rotateLocalVec(cutNormal, cosR, sinR);

        const Material parentMat = parent->getMaterial();
        const CollisionFilter parentFilter = parent->getCollisionFilter();
        const float parentLinDamp = parent->getLinearDamping();
        const float parentAngDamp = parent->getAngularDamping();
        const bool parentAero = parent->isAerodynamicsEnabled();
        const float parentLift = parent->getAeroLiftCoefficient();
        const float parentDrag = parent->getAeroDragCoefficient();
        const float parentMagnus = parent->getAeroMagnusCoefficient();
        const bool parentSticky = parent->isSticky();
        const float parentStickyThresh = parent->getStickyThreshold();
        const float parentStickyForce = parent->getStickyBreakForce();
        const float parentStickyTorque = parent->getStickyBreakTorque();
        const float parentCharge = parent->getElectricCharge();
        const float parentTemp = parent->getTemperature();
        const float parentIgTemp = parent->getIgnitionTemp();
        const bool parentFlammable = parent->isFlammable();
        const bool parentBurning = parent->isBurning();
        const float parentBurnTimer = parent->getBurnTimer();
        const bool parentSoundOn = parent->isSoundEnabled();
        const int parentSoundMat = parent->getSoundMaterial();
        const std::string parentCustomSound = parent->getCustomImpactSoundPath();
        const int parentGen = parent->getFractureGeneration();
        const int parentMaxDepth = parent->getMaxFractureDepth();
        const float parentFracThresh = parent->getFractureImpulseThreshold();
        const int parentFracShards = parent->getFractureShardCount();

        removeBody(parent);
        slicedCount++;

        FractureResult res;
        res.parentBody = parent;
        res.impactPoint = cutCenterWorld;

        const std::array<std::pair<std::vector<Vector2>*, std::pair<float, Vector2>>, 2> halves{{
            { &sideA, { areaA, centA } },
            { &sideB, { areaB, centB } }
        }};

        for (int h = 0; h < 2; ++h)
        {
            const float hArea = halves[h].second.first;
            const Vector2 hCent = halves[h].second.second;
            const float hMass = keepStatic ? 0.0f : std::max(0.02f, parentMass * (hArea / totalArea));
            const Vector2 worldOffset = rotateLocalVec(hCent, cosR, sinR);
            const Vector2 halfPos = parentPos + worldOffset;
            const Vector2 rotVel(-parentOmega * worldOffset.y, parentOmega * worldOffset.x);
            const float sepSign = (h == 0) ? -1.0f : 1.0f;

            shardStorage.emplace_back(
                hMass,
                halfPos,
                PolygonCollider(*halves[h].first),
                rot,
                parentMat.getRestitution()
            );
            RigidBody& piece = shardStorage.back();
            piece.getMaterial().setDynamicFriction(0.0f);
            piece.getMaterial().setStaticFriction(parentMat.getStaticFriction());
            piece.getMaterial().setDynamicFriction(parentMat.getDynamicFriction());
            piece.getMaterial().setRollingResistance(parentMat.getRollingResistance());
            piece.setCollisionFilter(parentFilter);
            piece.setLinearDamping(parentLinDamp);
            piece.setAngularDamping(parentAngDamp);
            piece.setAerodynamicsEnabled(parentAero);
            piece.setAeroLiftCoefficient(parentLift);
            piece.setAeroDragCoefficient(parentDrag);
            piece.setAeroMagnusCoefficient(parentMagnus);
            if (!keepStatic)
            {
                piece.setVelocity(parentVel + rotVel + worldCutNormal * (0.65f * sepSign));
                piece.setAngularVelocity(parentOmega + sepSign * 0.45f);
                piece.setAwake(true);
            }
            piece.setFracturable(parentFrac && hArea >= 0.14f);
            piece.setFractureGeneration(parentGen);
            piece.setMaxFractureDepth(parentMaxDepth);
            piece.setFractureImpulseThreshold(parentFracThresh);
            piece.setFractureShardCount(parentFracShards);
            piece.setSticky(parentSticky);
            piece.setStickyThreshold(parentStickyThresh);
            piece.setStickyBreakForce(parentStickyForce);
            piece.setStickyBreakTorque(parentStickyTorque);
            piece.setElectricCharge(parentCharge * (hArea / totalArea));
            piece.setTemperature(parentTemp);
            piece.setIgnitionTemp(parentIgTemp);
            piece.setFlammable(parentFlammable);
            piece.setBurning(parentBurning);
            piece.setBurnTimer(parentBurnTimer);
            piece.setSoundEnabled(parentSoundOn);
            piece.setSoundMaterial(parentSoundMat);
            piece.setCustomImpactSoundPath(parentCustomSound);

            addBody(&piece);
            res.shards.push_back(&piece);
        }

        if (outResults != nullptr)
        {
            outResults->push_back(std::move(res));
        }
    }

    return slicedCount;
}

std::size_t PhysicsWorld::sliceAllWithSegment(
    const Vector2& segA,
    const Vector2& segB,
    std::vector<RigidBody>& shardStorage,
    std::vector<FractureResult>* outBodySlices
)
{
    const Vector2 ab = segB - segA;
    if (ab.squaredMagnitude() <= 1e-6f)
    {
        return 0;
    }

    auto segmentsIntersectWithPoint = [](
        const Vector2& p1,
        const Vector2& p2,
        const Vector2& q1,
        const Vector2& q2,
        float& outT,
        Vector2& outPt
    ) -> bool
    {
        const Vector2 r = p2 - p1;
        const Vector2 s = q2 - q1;
        const float denom = r.cross(s);
        const Vector2 qp = q1 - p1;
        if (std::fabs(denom) <= 1e-7f)
        {
            if (std::fabs(qp.cross(r)) > 1e-5f)
            {
                return false;
            }
            const float rLenSq = r.squaredMagnitude();
            if (rLenSq <= 1e-8f) return false;
            const float t0 = qp.dot(r) / rLenSq;
            const float t1 = (q2 - p1).dot(r) / rLenSq;
            const float lo = std::max(0.0f, std::min(t0, t1));
            const float hi = std::min(1.0f, std::max(t0, t1));
            if (lo <= hi)
            {
                outT = 0.5f * (lo + hi);
                outPt = p1 + r * outT;
                return true;
            }
            return false;
        }
        const float t = qp.cross(s) / denom;
        const float u = qp.cross(r) / denom;
        if (t >= 0.0f && t <= 1.0f && u >= 0.0f && u <= 1.0f)
        {
            outT = t;
            outPt = p1 + r * t;
            return true;
        }
        return false;
    };

    auto pointNearSegment = [](const Vector2& pt, const Vector2& a, const Vector2& b, float radius) -> bool
    {
        const Vector2 dir = b - a;
        const float lenSq = dir.squaredMagnitude();
        const float t = (lenSq > 1e-8f) ? std::clamp((pt - a).dot(dir) / lenSq, 0.0f, 1.0f) : 0.0f;
        const Vector2 closest = a + dir * t;
        return (pt - closest).squaredMagnitude() <= (radius * radius);
    };

    auto toLocalAnchor = [](const RigidBody* body, const Vector2& worldPt) -> Vector2
    {
        if (body == nullptr) return worldPt;
        const Vector2 d = worldPt - body->getPosition();
        const float c = std::cos(body->getRotation());
        const float s = std::sin(body->getRotation());
        return Vector2(d.x * c + d.y * s, -d.x * s + d.y * c);
    };

    const Vector2 bladeDir = ab.normalized();
    std::size_t totalCuts = 0;

    // 1. Cut SoftBody ropes, cloth grids, and rings
    for (SoftBody* sb : softBodies)
    {
        if (sb != nullptr)
        {
            totalCuts += sb->sliceWithSegment(segA, segB);
        }
    }

    // 2. Cut Distance, Revolute, Weld, Prismatic, Pulley & Wheel joints -> spawn animated 2-piece remnants
    for (DistanceJoint* dj : distanceJoints)
    {
        if (dj != nullptr && !dj->isBroken())
        {
            const Vector2 a = dj->getWorldAnchorA();
            const Vector2 b = dj->getWorldAnchorB();
            float hitT = 0.5f;
            Vector2 hitPt = (a + b) * 0.5f;
            const bool hit = segmentsIntersectWithPoint(a, b, segA, segB, hitT, hitPt) ||
                             pointNearSegment(hitPt, segA, segB, 0.14f);
            if (hit)
            {
                const float clampedT = std::clamp(hitT, 0.15f, 0.85f);
                hitPt = a + (b - a) * clampedT;
                Vector2 axis = (b - a);
                const float fullLen = std::max(0.2f, axis.magnitude());
                axis = (axis.squaredMagnitude() > 1e-6f) ? (axis / fullLen) : Vector2(1.0f, 0.0f);

                CutJointRemnant rem;
                rem.kind = (dj->getFrequencyHz() > 0.0f) ? CutJointRemnant::Kind::Spring : CutJointRemnant::Kind::Rod;
                rem.bodyA = dj->getBodyA();
                rem.bodyB = dj->getBodyB();
                rem.localAnchorA = toLocalAnchor(rem.bodyA, a);
                rem.localAnchorB = toLocalAnchor(rem.bodyB, b);
                rem.cutPoint = hitPt;
                rem.freeEndA = hitPt;
                rem.freeEndB = hitPt;
                const float snapSpd = (rem.kind == CutJointRemnant::Kind::Spring) ? 4.8f : 2.2f;
                rem.freeVelA = axis * (-snapSpd) + bladeDir * 0.7f;
                rem.freeVelB = axis * snapSpd - bladeDir * 0.7f;
                rem.restLenA = std::max(0.18f, dj->getRestLength() * clampedT);
                rem.restLenB = std::max(0.18f, dj->getRestLength() * (1.0f - clampedT));
                rem.persistent = true;
                rem.duration = 2.6f;
                cutJointRemnants.push_back(rem);

                dj->breakJoint();
                dj->getBodyA()->setAwake(true);
                dj->getBodyB()->setAwake(true);
                ++totalCuts;
            }
        }
    }

    for (RevoluteJoint* rj : revoluteJoints)
    {
        if (rj != nullptr && !rj->isBroken())
        {
            const Vector2 anchor = rj->getWorldAnchorA();
            const Vector2 pA = rj->getBodyA()->getPosition();
            const Vector2 pB = rj->getBodyB()->getPosition();
            float hitT = 0.5f;
            Vector2 hitPt = anchor;
            if (pointNearSegment(anchor, segA, segB, 0.18f) ||
                segmentsIntersectWithPoint(pA, pB, segA, segB, hitT, hitPt))
            {
                CutJointRemnant rem;
                rem.kind = CutJointRemnant::Kind::Beam;
                rem.bodyA = rj->getBodyA();
                rem.bodyB = rj->getBodyB();
                rem.localAnchorA = toLocalAnchor(rem.bodyA, anchor);
                rem.localAnchorB = toLocalAnchor(rem.bodyB, anchor);
                rem.cutPoint = hitPt;
                rem.freeEndA = hitPt;
                rem.freeEndB = hitPt;
                rem.freeVelA = Vector2(-1.6f, -1.8f) + bladeDir * 1.1f;
                rem.freeVelB = Vector2(1.6f, -1.8f) - bladeDir * 1.1f;
                rem.restLenA = 0.35f;
                rem.restLenB = 0.35f;
                rem.duration = 1.6f;
                cutJointRemnants.push_back(rem);

                rj->breakJoint();
                rj->getBodyA()->setAwake(true);
                rj->getBodyB()->setAwake(true);
                ++totalCuts;
            }
        }
    }

    for (WeldJoint* wj : weldJoints)
    {
        if (wj != nullptr && !wj->isBroken())
        {
            const Vector2 aA = wj->getWorldAnchorA();
            const Vector2 aB = wj->getWorldAnchorB();
            const Vector2 anchor = (aA + aB) * 0.5f;
            const Vector2 pA = wj->getBodyA()->getPosition();
            const Vector2 pB = wj->getBodyB()->getPosition();
            float hitT = 0.5f;
            Vector2 hitPt = anchor;
            if (pointNearSegment(anchor, segA, segB, 0.18f) ||
                segmentsIntersectWithPoint(pA, pB, segA, segB, hitT, hitPt))
            {
                Vector2 axis = (pB - pA);
                axis = (axis.squaredMagnitude() > 1e-6f) ? axis.normalized() : Vector2(1.0f, 0.0f);
                CutJointRemnant rem;
                rem.kind = CutJointRemnant::Kind::Beam;
                rem.bodyA = wj->getBodyA();
                rem.bodyB = wj->getBodyB();
                rem.localAnchorA = toLocalAnchor(rem.bodyA, pA);
                rem.localAnchorB = toLocalAnchor(rem.bodyB, pB);
                rem.cutPoint = hitPt;
                rem.freeEndA = hitPt;
                rem.freeEndB = hitPt;
                rem.freeVelA = axis * -2.2f + bladeDir * 0.9f;
                rem.freeVelB = axis * 2.2f - bladeDir * 0.9f;
                rem.restLenA = std::max(0.25f, (hitPt - pA).magnitude());
                rem.restLenB = std::max(0.25f, (hitPt - pB).magnitude());
                rem.duration = 1.8f;
                cutJointRemnants.push_back(rem);

                wj->breakJoint();
                wj->getBodyA()->setAwake(true);
                wj->getBodyB()->setAwake(true);
                ++totalCuts;
            }
        }
    }

    std::erase_if(
        prismaticJoints,
        [&](PrismaticJoint* pj)
        {
            if (pj == nullptr) return true;
            const Vector2 pA = pj->getBodyA()->getPosition();
            const Vector2 pB = pj->getBodyB()->getPosition();
            float hitT = 0.5f;
            Vector2 hitPt = pj->getWorldAnchorA();
            if (segmentsIntersectWithPoint(pA, pB, segA, segB, hitT, hitPt) ||
                pointNearSegment(pj->getWorldAnchorA(), segA, segB, 0.16f))
            {
                CutJointRemnant rem;
                rem.kind = CutJointRemnant::Kind::Beam;
                rem.bodyA = pj->getBodyA();
                rem.bodyB = pj->getBodyB();
                rem.localAnchorA = toLocalAnchor(rem.bodyA, pj->getWorldAnchorA());
                rem.localAnchorB = toLocalAnchor(rem.bodyB, pB);
                rem.cutPoint = hitPt;
                rem.freeEndA = hitPt;
                rem.freeEndB = hitPt;
                rem.freeVelA = Vector2(-1.8f, -1.2f) + bladeDir;
                rem.freeVelB = Vector2(1.8f, -1.2f) - bladeDir;
                rem.restLenA = 0.45f;
                rem.restLenB = 0.45f;
                rem.duration = 1.8f;
                cutJointRemnants.push_back(rem);

                pj->getBodyA()->setAwake(true);
                pj->getBodyB()->setAwake(true);
                ++totalCuts;
                return true;
            }
            return false;
        }
    );

    std::erase_if(
        pulleyJoints,
        [&](PulleyJoint* pl)
        {
            if (pl == nullptr) return true;
            const Vector2 aA = pl->getWorldAnchorA();
            const Vector2 aB = pl->getWorldAnchorB();
            const Vector2 gA = pl->getGroundAnchorA();
            const Vector2 gB = pl->getGroundAnchorB();

            float hitT = 0.5f;
            Vector2 hitPt;
            int segIdx = -1;
            if (segmentsIntersectWithPoint(aA, gA, segA, segB, hitT, hitPt))
            {
                segIdx = 0;
            }
            else if (segmentsIntersectWithPoint(gA, gB, segA, segB, hitT, hitPt))
            {
                segIdx = 1;
            }
            else if (segmentsIntersectWithPoint(gB, aB, segA, segB, hitT, hitPt))
            {
                segIdx = 2;
            }

            if (segIdx >= 0)
            {
                CutJointRemnant rem;
                rem.kind = CutJointRemnant::Kind::PulleyRope;
                rem.bodyA = pl->getBodyA();
                rem.bodyB = pl->getBodyB();
                rem.localAnchorA = toLocalAnchor(rem.bodyA, aA);
                rem.localAnchorB = toLocalAnchor(rem.bodyB, aB);
                rem.groundA = gA;
                rem.groundB = gB;
                rem.cutSegment = segIdx;
                rem.cutPoint = hitPt;
                rem.freeEndA = hitPt;
                rem.freeEndB = hitPt;
                rem.freeVelA = bladeDir * -1.8f + Vector2(0.0f, 1.2f);
                rem.freeVelB = bladeDir * 1.8f + Vector2(0.0f, 1.2f);

                const float topLen = (gB - gA).magnitude();
                const float lenA0 = (aA - gA).magnitude();
                const float lenB0 = (aB - gB).magnitude();
                if (segIdx == 0)
                {
                    rem.stageA = 0;
                    rem.stageB = 2;
                    rem.restLenA = std::max(0.18f, (hitPt - aA).magnitude());
                    rem.restLenB = std::max(0.25f, lenB0 + topLen + (gA - hitPt).magnitude());
                }
                else if (segIdx == 1)
                {
                    rem.stageA = 1;
                    rem.stageB = 1;
                    rem.restLenA = std::max(0.25f, lenA0 + (hitPt - gA).magnitude());
                    rem.restLenB = std::max(0.25f, lenB0 + (gB - hitPt).magnitude());
                }
                else
                {
                    rem.stageA = 2;
                    rem.stageB = 0;
                    rem.restLenA = std::max(0.25f, lenA0 + topLen + (gB - hitPt).magnitude());
                    rem.restLenB = std::max(0.18f, (hitPt - aB).magnitude());
                }
                rem.persistent = true;
                rem.duration = 2.8f;
                cutJointRemnants.push_back(rem);

                pl->getBodyA()->setAwake(true);
                pl->getBodyB()->setAwake(true);
                ++totalCuts;
                return true;
            }
            return false;
        }
    );

    std::erase_if(
        wheelJoints,
        [&](WheelJoint* wj)
        {
            if (wj == nullptr) return true;
            const Vector2 pA = wj->getBodyA()->getPosition();
            const Vector2 pB = wj->getBodyB()->getPosition();
            float hitT = 0.5f;
            Vector2 hitPt = wj->getWorldAnchorB();
            if (segmentsIntersectWithPoint(pA, pB, segA, segB, hitT, hitPt) ||
                pointNearSegment(wj->getWorldAnchorB(), segA, segB, 0.16f))
            {
                CutJointRemnant rem;
                rem.kind = CutJointRemnant::Kind::Beam;
                rem.bodyA = wj->getBodyA();
                rem.bodyB = wj->getBodyB();
                rem.localAnchorA = toLocalAnchor(rem.bodyA, wj->getWorldAnchorA());
                rem.localAnchorB = toLocalAnchor(rem.bodyB, wj->getWorldAnchorB());
                rem.cutPoint = hitPt;
                rem.freeEndA = hitPt;
                rem.freeEndB = hitPt;
                rem.freeVelA = Vector2(-1.4f, -1.6f) + bladeDir;
                rem.freeVelB = Vector2(1.4f, -1.6f) - bladeDir;
                rem.restLenA = 0.35f;
                rem.restLenB = 0.35f;
                rem.duration = 1.6f;
                cutJointRemnants.push_back(rem);

                wj->getBodyA()->setAwake(true);
                wj->getBodyB()->setAwake(true);
                ++totalCuts;
                return true;
            }
            return false;
        }
    );

    // Clean any GearJoint referencing a broken/erased Revolute or Prismatic joint
    std::erase_if(
        gearJoints,
        [&](GearJoint* gj)
        {
            if (gj == nullptr) return true;
            const bool rev1Dead = (gj->getType1() == GearJoint::LinkedType::Revolute) &&
                (gj->getRevolute1() == nullptr || gj->getRevolute1()->isBroken());
            const bool rev2Dead = (gj->getType2() == GearJoint::LinkedType::Revolute) &&
                (gj->getRevolute2() == nullptr || gj->getRevolute2()->isBroken());
            const bool pris1Dead = (gj->getType1() == GearJoint::LinkedType::Prismatic) &&
                (std::find(prismaticJoints.begin(), prismaticJoints.end(), gj->getPrismatic1()) == prismaticJoints.end());
            const bool pris2Dead = (gj->getType2() == GearJoint::LinkedType::Prismatic) &&
                (std::find(prismaticJoints.begin(), prismaticJoints.end(), gj->getPrismatic2()) == prismaticJoints.end());
            return rev1Dead || rev2Dead || pris1Dead || pris2Dead;
        }
    );

    // 3. Bisect convex RigidBodies (Polygon / OBB / AABB / Circle)
    totalCuts += sliceBodiesWithSegment(segA, segB, shardStorage, outBodySlices);
    cleanupBrokenStickyWelds(0.0f);
    return totalCuts;
}

std::size_t PhysicsWorld::getStickyWeldCount() const
{
    return ownedStickyWelds.size();
}

std::size_t PhysicsWorld::detachStickyWelds(RigidBody* body)
{
    if (body == nullptr)
    {
        return 0;
    }

    std::vector<const WeldJoint*> deadWelds;
    std::vector<const RigidBody*> deadAnchors;
    for (const auto& wj : ownedStickyWelds)
    {
        if (wj != nullptr && (wj->getBodyA() == body || wj->getBodyB() == body))
        {
            deadWelds.push_back(wj.get());
            auto itPlane = stickyWeldPlanes.find(wj.get());
            if (itPlane != stickyWeldPlanes.end())
            {
                deadAnchors.push_back(wj->getBodyB());
                stickyCooldowns.push_back(StickyCooldown{ wj->getBodyA(), nullptr, itPlane->second, 0.45f });
                stickyWeldPlanes.erase(itPlane);
            }
            else
            {
                stickyCooldowns.push_back(StickyCooldown{ wj->getBodyA(), wj->getBodyB(), nullptr, 0.45f });
                if (wj->getBodyA() != nullptr && wj->getBodyA()->isDynamic()) wj->getBodyA()->setAwake(true);
                if (wj->getBodyB() != nullptr && wj->getBodyB()->isDynamic()) wj->getBodyB()->setAwake(true);
            }
        }
    }
    if (deadWelds.empty())
    {
        return 0;
    }
    std::erase_if(
        weldJoints,
        [&](const WeldJoint* wj)
        {
            return std::find(deadWelds.begin(), deadWelds.end(), wj) != deadWelds.end();
        }
    );
    std::erase_if(
        ownedStickyWelds,
        [&](const std::unique_ptr<WeldJoint>& wj)
        {
            return std::find(deadWelds.begin(), deadWelds.end(), wj.get()) != deadWelds.end();
        }
    );
    if (!deadAnchors.empty())
    {
        std::erase_if(
            ownedStickyPlaneAnchors,
            [&](const std::unique_ptr<RigidBody>& anchor)
            {
                return std::find(deadAnchors.begin(), deadAnchors.end(), anchor.get()) != deadAnchors.end();
            }
        );
    }
    body->setAwake(true);
    return deadWelds.size();
}

void PhysicsWorld::clearStickyWelds()
{
    if (!ownedStickyWelds.empty())
    {
        std::erase_if(
            weldJoints,
            [this](const WeldJoint* wj)
            {
                return std::any_of(
                    ownedStickyWelds.begin(),
                    ownedStickyWelds.end(),
                    [wj](const std::unique_ptr<WeldJoint>& owned) { return owned.get() == wj; }
                );
            }
        );
    }
    ownedStickyWelds.clear();
    ownedStickyPlaneAnchors.clear();
    stickyWeldPlanes.clear();
    stickyCooldowns.clear();
}

void PhysicsWorld::cleanupBrokenStickyWelds(float deltaTime, float cooldownSeconds)
{
    if (deltaTime > 0.0f)
    {
        for (StickyCooldown& cd : stickyCooldowns)
        {
            cd.timer -= deltaTime;
        }
        std::erase_if(
            stickyCooldowns,
            [](const StickyCooldown& cd) { return cd.timer <= 0.0f; }
        );
    }

    if (ownedStickyWelds.empty())
    {
        return;
    }

    std::vector<const WeldJoint*> deadWelds;
    std::vector<const RigidBody*> deadAnchors;
    for (const auto& wj : ownedStickyWelds)
    {
        if (wj == nullptr || wj->isBroken())
        {
            deadWelds.push_back(wj.get());
            if (wj != nullptr)
            {
                auto itPlane = stickyWeldPlanes.find(wj.get());
                if (itPlane != stickyWeldPlanes.end())
                {
                    deadAnchors.push_back(wj->getBodyB());
                    if (wj->getBodyA() != nullptr)
                    {
                        stickyCooldowns.push_back(
                            StickyCooldown{ wj->getBodyA(), nullptr, itPlane->second, cooldownSeconds }
                        );
                        wj->getBodyA()->setAwake(true);
                    }
                    stickyWeldPlanes.erase(itPlane);
                }
                else
                {
                    stickyCooldowns.push_back(
                        StickyCooldown{ wj->getBodyA(), wj->getBodyB(), nullptr, cooldownSeconds }
                    );
                    if (wj->getBodyA() != nullptr && wj->getBodyA()->isDynamic()) wj->getBodyA()->setAwake(true);
                    if (wj->getBodyB() != nullptr && wj->getBodyB()->isDynamic()) wj->getBodyB()->setAwake(true);
                }
            }
        }
    }
    if (deadWelds.empty())
    {
        return;
    }

    std::erase_if(
        weldJoints,
        [&](const WeldJoint* wj)
        {
            return std::find(deadWelds.begin(), deadWelds.end(), wj) != deadWelds.end();
        }
    );
    std::erase_if(
        ownedStickyWelds,
        [&](const std::unique_ptr<WeldJoint>& wj)
        {
            return std::find(deadWelds.begin(), deadWelds.end(), wj.get()) != deadWelds.end();
        }
    );
    if (!deadAnchors.empty())
    {
        std::erase_if(
            ownedStickyPlaneAnchors,
            [&](const std::unique_ptr<RigidBody>& anchor)
            {
                return std::find(deadAnchors.begin(), deadAnchors.end(), anchor.get()) != deadAnchors.end();
            }
        );
    }
}

void PhysicsWorld::processStickyContacts()
{
    auto isOnCooldown = [&](const RigidBody* a, const RigidBody* b, const PlaneCollider* plane) -> bool
    {
        for (const StickyCooldown& cd : stickyCooldowns)
        {
            if (plane != nullptr)
            {
                if (cd.plane == plane && cd.bodyA == a)
                {
                    return true;
                }
            }
            else if ((cd.bodyA == a && cd.bodyB == b) || (cd.bodyA == b && cd.bodyB == a))
            {
                return true;
            }
        }
        return false;
    };

    auto hasActiveWeldBetween = [&](const RigidBody* a, const RigidBody* b, const PlaneCollider* plane) -> bool
    {
        if (plane != nullptr)
        {
            for (const auto& entry : stickyWeldPlanes)
            {
                if (entry.second == plane && entry.first != nullptr &&
                    !entry.first->isBroken() && entry.first->getBodyA() == a)
                {
                    return true;
                }
            }
            return false;
        }
        for (const WeldJoint* wj : weldJoints)
        {
            if (wj == nullptr || wj->isBroken())
            {
                continue;
            }
            if ((wj->getBodyA() == a && wj->getBodyB() == b) ||
                (wj->getBodyA() == b && wj->getBodyB() == a))
            {
                return true;
            }
        }
        return false;
    };

    for (const CollisionEvent& ev : activeCollisionEvents)
    {
        const float imp = std::fabs(ev.normalImpulse);

        // Dynamic sticky body vs infinite PlaneCollider (floor / wall)
        if (ev.bodyA != nullptr && ev.bodyB == nullptr && ev.plane != nullptr)
        {
            RigidBody* a = ev.bodyA;
            if (!a->isSticky() || !a->isDynamic() || a->isSensor())
            {
                continue;
            }
            if (imp < a->getStickyThreshold())
            {
                continue;
            }
            if (isOnCooldown(a, nullptr, ev.plane) || hasActiveWeldBetween(a, nullptr, ev.plane))
            {
                continue;
            }

            auto anchor = std::make_unique<RigidBody>(0.0f, ev.contactPoint, 0.05f, 0.0f);
            anchor->setSensor(true);
            auto wj = std::make_unique<WeldJoint>(a, anchor.get(), ev.contactPoint, 0.0f, 0.0f, false);
            wj->setMaxForce(a->getStickyBreakForce());
            wj->setMaxTorque(a->getStickyBreakTorque());
            wj->setStickyBond(true);
            WeldJoint* wjRaw = wj.get();
            ownedStickyPlaneAnchors.push_back(std::move(anchor));
            stickyWeldPlanes[wjRaw] = ev.plane;
            weldJoints.push_back(wjRaw);
            ownedStickyWelds.push_back(std::move(wj));
            // Inelastic splat: absorb rebound impulse on latch so the fresh weld does not immediately snap.
            a->setVelocity(Vector2(0.0f, 0.0f));
            a->setAngularVelocity(0.0f);
            a->setAwake(true);
            continue;
        }

        // Body vs Body (dynamic-dynamic, dynamic-static, dynamic-kinematic)
        if (ev.bodyA == nullptr || ev.bodyB == nullptr || ev.bodyA == ev.bodyB)
        {
            continue;
        }
        RigidBody* a = ev.bodyA;
        RigidBody* b = ev.bodyB;
        if ((!a->isSticky() && !b->isSticky()) ||
            (!a->isDynamic() && !b->isDynamic()) ||
            a->isSensor() || b->isSensor())
        {
            continue;
        }

        float threshold = 0.0f;
        float breakForce = 0.0f;
        float breakTorque = 0.0f;
        if (a->isSticky() && b->isSticky())
        {
            threshold = std::min(a->getStickyThreshold(), b->getStickyThreshold());
            breakForce = (a->getStickyBreakForce() <= 0.0f || b->getStickyBreakForce() <= 0.0f)
                ? 0.0f
                : std::max(a->getStickyBreakForce(), b->getStickyBreakForce());
            breakTorque = (a->getStickyBreakTorque() <= 0.0f || b->getStickyBreakTorque() <= 0.0f)
                ? 0.0f
                : std::max(a->getStickyBreakTorque(), b->getStickyBreakTorque());
        }
        else
        {
            const RigidBody* s = a->isSticky() ? a : b;
            threshold = s->getStickyThreshold();
            breakForce = s->getStickyBreakForce();
            breakTorque = s->getStickyBreakTorque();
        }

        if (imp < threshold)
        {
            continue;
        }
        if (isOnCooldown(a, b, nullptr) || hasActiveWeldBetween(a, b, nullptr))
        {
            continue;
        }

        auto wj = std::make_unique<WeldJoint>(a, b, ev.contactPoint, 0.0f, 0.0f, false);
        wj->setMaxForce(breakForce);
        wj->setMaxTorque(breakTorque);
        wj->setStickyBond(true);
        WeldJoint* wjRaw = wj.get();
        weldJoints.push_back(wjRaw);
        ownedStickyWelds.push_back(std::move(wj));

        // Inelastic latch: match velocities smoothly so post-bounce rebound does not snap the fresh weld.
        if (!a->isDynamic() && b->isDynamic())
        {
            b->setVelocity(a->getVelocityAtWorldPoint(ev.contactPoint));
            b->setAngularVelocity(a->getAngularVelocity());
        }
        else if (!b->isDynamic() && a->isDynamic())
        {
            a->setVelocity(b->getVelocityAtWorldPoint(ev.contactPoint));
            a->setAngularVelocity(b->getAngularVelocity());
        }
        else if (a->isDynamic() && b->isDynamic())
        {
            const float mA = a->getMass();
            const float mB = b->getMass();
            const float totalM = mA + mB;
            if (totalM > 1e-6f)
            {
                const Vector2 sharedVel = (a->getVelocity() * mA + b->getVelocity() * mB) / totalM;
                a->setVelocity(sharedVel);
                b->setVelocity(sharedVel);
                a->setAngularVelocity(0.0f);
                b->setAngularVelocity(0.0f);
            }
        }
        if (a->isDynamic()) a->setAwake(true);
        if (b->isDynamic()) b->setAwake(true);
    }
}

const std::vector<PhysicsWorld::CutJointRemnant>& PhysicsWorld::getCutJointRemnants() const
{
    return cutJointRemnants;
}

void PhysicsWorld::clearCutJointRemnants()
{
    cutJointRemnants.clear();
}

SPHFluid& PhysicsWorld::getSPHFluid()
{
    return sphFluid;
}

const SPHFluid& PhysicsWorld::getSPHFluid() const
{
    return sphFluid;
}

void PhysicsWorld::clearSPHParticles()
{
    sphFluid.clear();
}

void PhysicsWorld::updateCutJointRemnants(float deltaTime)
{
    if (cutJointRemnants.empty() || deltaTime <= 0.0f)
    {
        return;
    }

    auto resolveStaticPoint = [&](Vector2& pt, Vector2& vel)
    {
        constexpr float kRopeRadius = 0.035f;
        for (const PlaneCollider* plane : planes)
        {
            if (plane == nullptr)
            {
                continue;
            }
            const Vector2 n = plane->getNormal();
            const float sd = n.dot(pt) - plane->getDistance();
            if (sd < kRopeRadius)
            {
                pt += n * (kRopeRadius - sd);
                const float vn = vel.dot(n);
                if (vn < 0.0f)
                {
                    vel -= n * vn;
                }
                vel *= 0.88f;
            }
        }

        for (const RigidBody* b : bodies)
        {
            if (b == nullptr || !b->isStatic() || b->isSensor())
            {
                continue;
            }
            const ColliderType ct = b->getColliderType();
            const Vector2 pos = b->getPosition();
            if (ct == ColliderType::Circle)
            {
                const float r = b->getCollider().getRadius() + kRopeRadius;
                const Vector2 d = pt - pos;
                const float distSq = d.squaredMagnitude();
                if (distSq < r * r)
                {
                    const float dist = std::sqrt(distSq);
                    const Vector2 n = (dist > 1e-5f) ? (d / dist) : Vector2(0.0f, -1.0f);
                    pt = pos + n * r;
                    const float vn = vel.dot(n);
                    if (vn < 0.0f)
                    {
                        vel -= n * vn;
                    }
                    vel *= 0.88f;
                }
            }
            else if (ct == ColliderType::AABB || ct == ColliderType::OBB)
            {
                const float hw = (ct == ColliderType::AABB
                    ? b->getAABBCollider().getHalfWidth()
                    : b->getOBBCollider().getHalfWidth()) + kRopeRadius;
                const float hh = (ct == ColliderType::AABB
                    ? b->getAABBCollider().getHalfHeight()
                    : b->getOBBCollider().getHalfHeight()) + kRopeRadius;
                const float rot = (ct == ColliderType::OBB) ? b->getRotation() : 0.0f;
                const float c = std::cos(rot);
                const float s = std::sin(rot);
                const Vector2 rel = pt - pos;
                const Vector2 local(rel.x * c + rel.y * s, -rel.x * s + rel.y * c);
                const float penX = hw - std::fabs(local.x);
                const float penY = hh - std::fabs(local.y);
                if (penX > 0.0f && penY > 0.0f)
                {
                    Vector2 localN(0.0f, 0.0f);
                    float pen = 0.0f;
                    if (penX < penY)
                    {
                        localN.x = (local.x >= 0.0f) ? 1.0f : -1.0f;
                        pen = penX;
                    }
                    else
                    {
                        localN.y = (local.y >= 0.0f) ? 1.0f : -1.0f;
                        pen = penY;
                    }
                    const Vector2 n(localN.x * c - localN.y * s, localN.x * s + localN.y * c);
                    pt += n * pen;
                    const float vn = vel.dot(n);
                    if (vn < 0.0f)
                    {
                        vel -= n * vn;
                    }
                    vel *= 0.88f;
                }
            }
        }
    };

    auto integrateTail = [&](
        const Vector2& pivot,
        Vector2& freeEnd,
        Vector2& freeVel,
        float restLen,
        bool springRecoil
    )
    {
        freeVel += gravity * deltaTime;
        const Vector2 toEnd = freeEnd - pivot;
        const float curDist = toEnd.magnitude();

        if (springRecoil)
        {
            const Vector2 dir = (curDist > 1e-4f) ? (toEnd / curDist) : Vector2(0.0f, 1.0f);
            const float eqLen = restLen * 0.52f;
            const float stretch = curDist - eqLen;
            freeVel += dir * (-72.0f * stretch * deltaTime);
            freeVel *= std::max(0.0f, 1.0f - 4.2f * deltaTime);
        }
        else
        {
            freeVel *= std::max(0.0f, 1.0f - 2.2f * deltaTime);
        }

        freeEnd += freeVel * deltaTime;

        const Vector2 afterVec = freeEnd - pivot;
        const float afterDist = afterVec.magnitude();
        const float maxAllowed = std::max(0.08f, restLen);
        if (afterDist > maxAllowed)
        {
            const Vector2 n = afterVec / afterDist;
            freeEnd = pivot + n * maxAllowed;
            const float radialVel = freeVel.dot(n);
            if (radialVel > 0.0f)
            {
                freeVel -= n * radialVel;
            }
        }

        resolveStaticPoint(freeEnd, freeVel);

        // Re-enforce finite tether after static surface push-out
        const Vector2 finalVec = freeEnd - pivot;
        const float finalDist = finalVec.magnitude();
        if (finalDist > maxAllowed)
        {
            const Vector2 n = finalVec / finalDist;
            freeEnd = pivot + n * maxAllowed;
        }
    };

    auto updatePulleySide = [&](
        const RigidBody* body,
        const Vector2& worldPt,
        const Vector2& wheel1,
        const Vector2& wheel2,
        float totalLen,
        int& stage,
        Vector2& freeEnd,
        Vector2& freeVel
    )
    {
        if (body == nullptr)
        {
            stage = 0;
            return;
        }

        const float topLen = (wheel2 - wheel1).magnitude();
        const float distToW1 = (worldPt - wheel1).magnitude();

        if (stage >= 2)
        {
            const float remAfterW2 = totalLen - distToW1 - topLen;
            if (remAfterW2 <= 0.03f)
            {
                stage = 1;
                const Vector2 slideDir = (wheel1 - wheel2);
                const float sdLen = slideDir.magnitude();
                if (sdLen > 1e-4f)
                {
                    freeVel += (slideDir / sdLen) * 1.6f;
                }
                freeEnd = wheel2;
            }
            else
            {
                integrateTail(wheel2, freeEnd, freeVel, remAfterW2, false);
                return;
            }
        }

        if (stage == 1)
        {
            const float remAfterW1 = totalLen - distToW1;
            if (remAfterW1 <= 0.03f)
            {
                stage = 0;
                freeEnd = wheel1;
                freeVel += Vector2(0.0f, 1.8f);
            }
            else
            {
                integrateTail(wheel1, freeEnd, freeVel, remAfterW1, false);
                return;
            }
        }

        integrateTail(worldPt, freeEnd, freeVel, totalLen, false);
    };

    for (CutJointRemnant& r : cutJointRemnants)
    {
        r.age += deltaTime;
        const Vector2 worldA = (r.bodyA != nullptr) ? r.bodyA->getWorldPoint(r.localAnchorA) : r.localAnchorA;
        const Vector2 worldB = (r.bodyB != nullptr) ? r.bodyB->getWorldPoint(r.localAnchorB) : r.localAnchorB;

        if (r.kind == CutJointRemnant::Kind::PulleyRope)
        {
            updatePulleySide(r.bodyA, worldA, r.groundA, r.groundB, r.restLenA, r.stageA, r.freeEndA, r.freeVelA);
            updatePulleySide(r.bodyB, worldB, r.groundB, r.groundA, r.restLenB, r.stageB, r.freeEndB, r.freeVelB);
        }
        else
        {
            const bool isSpring = (r.kind == CutJointRemnant::Kind::Spring);
            if (r.bodyA != nullptr)
            {
                integrateTail(worldA, r.freeEndA, r.freeVelA, r.restLenA, isSpring);
            }
            if (r.bodyB != nullptr)
            {
                integrateTail(worldB, r.freeEndB, r.freeVelB, r.restLenB, isSpring);
            }
        }
    }

    std::erase_if(
        cutJointRemnants,
        [](const CutJointRemnant& r) { return !r.persistent && r.age >= r.duration; }
    );
}

void PhysicsWorld::addKinematicDriver(KinematicDriver* driver)
{
    if (driver != nullptr)
    {
        kinematicDrivers.push_back(driver);
    }
}

void PhysicsWorld::removeKinematicDriver(KinematicDriver* driver)
{
    if (driver != nullptr)
    {
        std::erase(kinematicDrivers, driver);
    }
}

void PhysicsWorld::clearKinematicDrivers()
{
    kinematicDrivers.clear();
}

const std::vector<PhysicsWorld::KinematicDriver*>& PhysicsWorld::getKinematicDrivers() const
{
    return kinematicDrivers;
}

std::size_t PhysicsWorld::applyExplosion(
    const Vector2& center,
    float radius,
    float peakImpulse,
    float angularScatter
)
{
    if (radius <= 1e-4f || std::fabs(peakImpulse) <= 1e-6f)
    {
        return 0;
    }

    syncSpatialProxies(0.0f);

    const WorldAABB blastAABB{
        Vector2(center.x - radius, center.y - radius),
        Vector2(center.x + radius, center.y + radius)
    };
    const float radiusSq = radius * radius;
    std::size_t affected = 0;

    broadPhaseTree.query(
        blastAABB,
        [&](int proxyId)
        {
            RigidBody* body =
                static_cast<RigidBody*>(broadPhaseTree.getUserData(proxyId));
            if (body == nullptr || body->getInverseMass() == 0.0f || body->isSensor())
            {
                return true;
            }

            Vector2 delta = body->getPosition() - center;
            const float distSq = delta.squaredMagnitude();
            if (distSq > radiusSq)
            {
                return true;
            }

            const float dist = std::sqrt(distSq);
            const Vector2 dir = (dist > 1e-4f) ? (delta / dist) : Vector2(0.0f, -1.0f);
            const float falloff = 1.0f - (dist / radius);
            const Vector2 impulse = dir * (peakImpulse * falloff);

            body->setAwake(true);

            // Offset application point slightly along the blast normal's perpendicular
            // so explosions naturally induce realistic tumbling debris spin.
            const Vector2 tangent(-dir.y, dir.x);
            const Vector2 hitPoint =
                body->getPosition() +
                tangent * (angularScatter * std::min(radius, 0.35f));
            body->applyImpulseAtPoint(impulse, hitPoint);
            body->addHeat(340.0f * falloff);
            if (body->isFracturable() && impulse.magnitude() >= body->getFractureImpulseThreshold())
            {
                queueFracture(body, hitPoint, dir, impulse.magnitude());
            }
            ++affected;
            return true;
        }
    );

    return affected;
}

const std::vector<RigidBody*>& PhysicsWorld::getBodies() const
{
    return bodies;
}

const std::vector<PlaneCollider*>& PhysicsWorld::getPlanes() const
{
    return planes;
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

namespace
{
    constexpr float kPiFloat = 3.14159265358979323846f;

    struct SubmergedRegion
    {
        float submergedArea = 0.0f;
        float totalArea = 0.0f;
        Vector2 centroid;
    };

    SubmergedRegion computePolygonAreaAndCentroid(const std::vector<Vector2>& poly)
    {
        SubmergedRegion result;
        if (poly.size() < 3)
        {
            return result;
        }

        float signedTwiceArea = 0.0f;
        Vector2 centroidSum(0.0f, 0.0f);

        for (std::size_t i = 0; i < poly.size(); ++i)
        {
            const Vector2& p0 = poly[i];
            const Vector2& p1 = poly[(i + 1) % poly.size()];
            const float cross = p0.x * p1.y - p1.x * p0.y;
            signedTwiceArea += cross;
            centroidSum += (p0 + p1) * cross;
        }

        if (std::fabs(signedTwiceArea) < 1e-7f)
        {
            return result;
        }

        result.submergedArea = 0.5f * std::fabs(signedTwiceArea);
        result.centroid = centroidSum / (3.0f * signedTwiceArea);
        return result;
    }

    template <typename InsideFn, typename IntersectFn>
    std::vector<Vector2> clipPolygonEdge(
        const std::vector<Vector2>& poly,
        InsideFn&& isInside,
        IntersectFn&& intersect
    )
    {
        std::vector<Vector2> out;
        if (poly.empty())
        {
            return out;
        }

        Vector2 prev = poly.back();
        bool prevIn = isInside(prev);
        for (const Vector2& curr : poly)
        {
            const bool currIn = isInside(curr);
            if (currIn)
            {
                if (!prevIn)
                {
                    out.push_back(intersect(prev, curr));
                }
                out.push_back(curr);
            }
            else if (prevIn)
            {
                out.push_back(intersect(prev, curr));
            }
            prev = curr;
            prevIn = currIn;
        }
        return out;
    }

    SubmergedRegion clipConvexPolygonToAABB(
        const std::vector<Vector2>& poly,
        const WorldAABB& box
    )
    {
        const SubmergedRegion full = computePolygonAreaAndCentroid(poly);
        if (full.submergedArea <= 1e-7f)
        {
            return SubmergedRegion{};
        }

        std::vector<Vector2> clipped = poly;

        clipped = clipPolygonEdge(
            clipped,
            [&box](const Vector2& p) { return p.x >= box.min.x; },
            [&box](const Vector2& a, const Vector2& b)
            {
                const float dx = b.x - a.x;
                const float t = (std::fabs(dx) > 1e-8f) ? (box.min.x - a.x) / dx : 0.0f;
                return a + (b - a) * std::clamp(t, 0.0f, 1.0f);
            }
        );
        clipped = clipPolygonEdge(
            clipped,
            [&box](const Vector2& p) { return p.x <= box.max.x; },
            [&box](const Vector2& a, const Vector2& b)
            {
                const float dx = b.x - a.x;
                const float t = (std::fabs(dx) > 1e-8f) ? (box.max.x - a.x) / dx : 0.0f;
                return a + (b - a) * std::clamp(t, 0.0f, 1.0f);
            }
        );
        clipped = clipPolygonEdge(
            clipped,
            [&box](const Vector2& p) { return p.y >= box.min.y; },
            [&box](const Vector2& a, const Vector2& b)
            {
                const float dy = b.y - a.y;
                const float t = (std::fabs(dy) > 1e-8f) ? (box.min.y - a.y) / dy : 0.0f;
                return a + (b - a) * std::clamp(t, 0.0f, 1.0f);
            }
        );
        clipped = clipPolygonEdge(
            clipped,
            [&box](const Vector2& p) { return p.y <= box.max.y; },
            [&box](const Vector2& a, const Vector2& b)
            {
                const float dy = b.y - a.y;
                const float t = (std::fabs(dy) > 1e-8f) ? (box.max.y - a.y) / dy : 0.0f;
                return a + (b - a) * std::clamp(t, 0.0f, 1.0f);
            }
        );

        SubmergedRegion result = computePolygonAreaAndCentroid(clipped);
        result.totalArea = full.submergedArea;
        return result;
    }

    SubmergedRegion computeCircleSubmerged(
        const Vector2& center,
        float radius,
        const WorldAABB& box
    )
    {
        const float fullArea = kPiFloat * radius * radius;
        if (center.x - radius >= box.min.x &&
            center.x + radius <= box.max.x &&
            center.y + radius <= box.max.y)
        {
            const float h = std::clamp(center.y + radius - box.min.y, 0.0f, 2.0f * radius);
            if (h <= 1e-6f)
            {
                return SubmergedRegion{ 0.0f, fullArea, center };
            }
            if (h >= 2.0f * radius - 1e-6f)
            {
                return SubmergedRegion{ fullArea, fullArea, center };
            }

            const float cosTheta = std::clamp(1.0f - h / radius, -1.0f, 1.0f);
            const float theta = std::acos(cosTheta);
            const float sinTheta = std::sin(theta);
            const float area = radius * radius * (theta - sinTheta * cosTheta);
            const float dy =
                (area > 1e-6f)
                    ? ((2.0f * radius * radius * radius * sinTheta * sinTheta * sinTheta) / (3.0f * area))
                    : radius;
            return SubmergedRegion{ area, fullArea, Vector2(center.x, center.y + dy) };
        }

        constexpr int kSegments = 16;
        std::vector<Vector2> poly;
        poly.reserve(kSegments);
        for (int i = 0; i < kSegments; ++i)
        {
            const float a = (2.0f * kPiFloat * static_cast<float>(i)) / kSegments;
            poly.emplace_back(
                center.x + std::cos(a) * radius,
                center.y + std::sin(a) * radius
            );
        }
        SubmergedRegion approx = clipConvexPolygonToAABB(poly, box);
        approx.totalArea = fullArea;
        return approx;
    }

    SubmergedRegion computeCapsuleSubmerged(
        const Vector2& center,
        float rotation,
        float radius,
        float halfLength,
        const WorldAABB& box
    )
    {
        const Vector2 axis(std::cos(rotation), std::sin(rotation));
        const Vector2 endA = center - axis * halfLength;
        const Vector2 endB = center + axis * halfLength;
        constexpr int kHalfSteps = 8;

        std::vector<Vector2> poly;
        poly.reserve(kHalfSteps * 2 + 2);
        for (int i = 0; i <= kHalfSteps; ++i)
        {
            const float a = rotation - 0.5f * kPiFloat +
                (kPiFloat * static_cast<float>(i)) / kHalfSteps;
            poly.emplace_back(endB.x + std::cos(a) * radius, endB.y + std::sin(a) * radius);
        }
        for (int i = 0; i <= kHalfSteps; ++i)
        {
            const float a = rotation + 0.5f * kPiFloat +
                (kPiFloat * static_cast<float>(i)) / kHalfSteps;
            poly.emplace_back(endA.x + std::cos(a) * radius, endA.y + std::sin(a) * radius);
        }

        return clipConvexPolygonToAABB(poly, box);
    }

    SubmergedRegion computeBodySubmergedRegion(
        const RigidBody& body,
        const WorldAABB& fluidBounds
    )
    {
        const Vector2 pos = body.getPosition();
        const float rot = body.getRotation();

        switch (body.getColliderType())
        {
        case ColliderType::Circle:
            return computeCircleSubmerged(pos, body.getCollider().getRadius(), fluidBounds);

        case ColliderType::AABB:
        {
            const Vector2 minP = body.getAABBCollider().getMin(pos);
            const Vector2 maxP = body.getAABBCollider().getMax(pos);
            return clipConvexPolygonToAABB(
                {
                    Vector2(minP.x, minP.y),
                    Vector2(maxP.x, minP.y),
                    Vector2(maxP.x, maxP.y),
                    Vector2(minP.x, maxP.y)
                },
                fluidBounds
            );
        }

        case ColliderType::OBB:
        {
            const auto corners = body.getOBBCollider().getVertices(pos, rot);
            return clipConvexPolygonToAABB(
                { corners[0], corners[1], corners[2], corners[3] },
                fluidBounds
            );
        }

        case ColliderType::Polygon:
            return clipConvexPolygonToAABB(
                body.getPolygonCollider().getWorldVertices(pos, rot),
                fluidBounds
            );

        case ColliderType::Capsule:
            return computeCapsuleSubmerged(
                pos,
                rot,
                body.getCapsuleCollider().getRadius(),
                body.getCapsuleCollider().getHalfLength(),
                fluidBounds
            );

        case ColliderType::Compound:
        {
            float sumSubArea = 0.0f;
            float sumTotalArea = 0.0f;
            Vector2 weightedCentroid(0.0f, 0.0f);

            for (const CompoundChildShape& child : body.getCompoundCollider().getChildren())
            {
                const Vector2 childPos = body.getWorldPoint(child.localPosition);
                const float childRot = rot + child.localRotation;
                SubmergedRegion sub;

                switch (child.type)
                {
                case CompoundChildShape::Type::Circle:
                    sub = computeCircleSubmerged(childPos, child.circle.getRadius(), fluidBounds);
                    break;
                case CompoundChildShape::Type::OBB:
                {
                    const auto corners = child.obb.getVertices(childPos, childRot);
                    sub = clipConvexPolygonToAABB(
                        { corners[0], corners[1], corners[2], corners[3] },
                        fluidBounds
                    );
                    break;
                }
                case CompoundChildShape::Type::Polygon:
                    sub = clipConvexPolygonToAABB(
                        child.polygon.getWorldVertices(childPos, childRot),
                        fluidBounds
                    );
                    break;
                case CompoundChildShape::Type::Capsule:
                    sub = computeCapsuleSubmerged(
                        childPos,
                        childRot,
                        child.capsule.getRadius(),
                        child.capsule.getHalfLength(),
                        fluidBounds
                    );
                    break;
                }

                sumTotalArea += sub.totalArea;
                if (sub.submergedArea > 1e-6f)
                {
                    sumSubArea += sub.submergedArea;
                    weightedCentroid += sub.centroid * sub.submergedArea;
                }
            }

            if (sumSubArea <= 1e-6f)
            {
                return SubmergedRegion{ 0.0f, sumTotalArea, pos };
            }
            return SubmergedRegion{ sumSubArea, sumTotalArea, weightedCentroid / sumSubArea };
        }

        case ColliderType::Chain:
        default:
            return SubmergedRegion{};
        }
    }
}

void PhysicsWorld::applyKinematicDrivers(float deltaTime)
{
    if (deltaTime <= 1e-6f || kinematicDrivers.empty())
    {
        return;
    }

    const float invDt = 1.0f / deltaTime;
    constexpr float kPiFloat = 3.14159265358979323846f;
    constexpr float kTwoPiFloat = 6.28318530717958647692f;
    auto shortestAngleDelta = [](float fromRad, float toRad) -> float
    {
        float d = std::fmod(toRad - fromRad + kPiFloat, kTwoPiFloat);
        if (d < 0.0f) d += kTwoPiFloat;
        return d - kPiFloat;
    };

    for (KinematicDriver* driver : kinematicDrivers)
    {
        if (driver == nullptr ||
            driver->body == nullptr ||
            !driver->enabled ||
            !driver->body->isKinematic() ||
            driver->mode == KinematicMotionMode::ManualVelocity)
        {
            continue;
        }

        RigidBody* body = driver->body;
        if (driver->mode == KinematicMotionMode::PingPongPath ||
            driver->mode == KinematicMotionMode::LoopPath)
        {
            const std::size_t n = driver->waypoints.size();
            if (n < 2)
            {
                body->setVelocity(Vector2(0.0f, 0.0f));
                body->setAngularVelocity(driver->targetSpinRate);
                continue;
            }

            const bool isLoop = (driver->mode == KinematicMotionMode::LoopPath);
            const std::size_t segCount = isLoop ? n : (n - 1);
            std::vector<float> segLens(segCount, 0.0f);
            float totalLen = 0.0f;
            for (std::size_t s = 0; s < segCount; ++s)
            {
                const Vector2& pA = driver->waypoints[s];
                const Vector2& pB = driver->waypoints[(s + 1) % n];
                segLens[s] = (pB - pA).magnitude();
                totalLen += segLens[s];
            }
            if (totalLen <= 1e-5f)
            {
                body->setVelocity(Vector2(0.0f, 0.0f));
                body->setAngularVelocity(driver->targetSpinRate);
                continue;
            }

            if (driver->dwellTimer > 0.0f)
            {
                driver->dwellTimer = std::max(0.0f, driver->dwellTimer - deltaTime);
                body->setVelocity(Vector2(0.0f, 0.0f));
                body->setAngularVelocity(driver->orientAlongPath ? 0.0f : driver->targetSpinRate);
                continue;
            }

            float d = driver->distanceTraveled;
            const float stepDist = std::max(0.0f, driver->speed) * deltaTime;
            if (isLoop)
            {
                d = std::fmod(d + stepDist, totalLen);
                if (d < 0.0f) d += totalLen;
            }
            else
            {
                d += (driver->forward ? 1.0f : -1.0f) * stepDist;
                if (d >= totalLen)
                {
                    d = totalLen;
                    driver->forward = false;
                    driver->dwellTimer = std::max(0.0f, driver->waitTime);
                }
                else if (d <= 0.0f)
                {
                    d = 0.0f;
                    driver->forward = true;
                    driver->dwellTimer = std::max(0.0f, driver->waitTime);
                }
            }
            driver->distanceTraveled = d;

            float sampleD = d;
            if (!isLoop && driver->easing == KinematicEasing::EaseInOut)
            {
                const float u = std::clamp(d / totalLen, 0.0f, 1.0f);
                sampleD = totalLen * 0.5f * (1.0f - std::cos(kPiFloat * u));
            }

            float accum = 0.0f;
            std::size_t segIdx = 0;
            float localT = 0.0f;
            for (std::size_t s = 0; s < segCount; ++s)
            {
                if (sampleD <= accum + segLens[s] || s + 1 == segCount)
                {
                    segIdx = s;
                    localT = (segLens[s] > 1e-6f)
                        ? std::clamp((sampleD - accum) / segLens[s], 0.0f, 1.0f)
                        : 0.0f;
                    break;
                }
                accum += segLens[s];
            }

            if (isLoop && driver->easing == KinematicEasing::EaseInOut)
            {
                localT = 0.5f * (1.0f - std::cos(kPiFloat * localT));
            }

            const Vector2& pA = driver->waypoints[segIdx];
            const Vector2& pB = driver->waypoints[(segIdx + 1) % n];
            const Vector2 targetPos = pA + (pB - pA) * localT;
            body->setVelocity((targetPos - body->getPosition()) * invDt);

            if (driver->orientAlongPath)
            {
                const Vector2 dir = pB - pA;
                if (dir.squaredMagnitude() > 1e-8f)
                {
                    const float targetAngle = std::atan2(dir.y, dir.x);
                    body->setAngularVelocity(
                        shortestAngleDelta(body->getRotation(), targetAngle) * invDt
                    );
                }
            }
            else
            {
                body->setAngularVelocity(driver->targetSpinRate);
            }
        }
        else if (driver->mode == KinematicMotionMode::CircularOrbit)
        {
            float th = std::fmod(
                driver->distanceTraveled + driver->angularSpeed * deltaTime,
                kTwoPiFloat
            );
            driver->distanceTraveled = th;

            const float rad = std::max(0.05f, driver->orbitRadius);
            const Vector2 targetPos =
                driver->orbitCenter + Vector2(std::cos(th), std::sin(th)) * rad;
            body->setVelocity((targetPos - body->getPosition()) * invDt);

            if (driver->orientAlongPath)
            {
                const float tangentAngle = th + 0.5f * kPiFloat;
                body->setAngularVelocity(
                    shortestAngleDelta(body->getRotation(), tangentAngle) * invDt
                );
            }
            else
            {
                body->setAngularVelocity(driver->targetSpinRate);
            }
        }
        else if (driver->mode == KinematicMotionMode::SwingPendulum)
        {
            if (!driver->waypoints.empty())
            {
                body->setVelocity((driver->waypoints[0] - body->getPosition()) * invDt);
            }
            else
            {
                body->setVelocity(Vector2(0.0f, 0.0f));
            }
            float phase = std::fmod(
                driver->distanceTraveled + driver->angularSpeed * deltaTime,
                kTwoPiFloat
            );
            driver->distanceTraveled = phase;
            const float targetAngle =
                driver->baseAngle + driver->swingAmplitudeRad * std::sin(phase);
            body->setAngularVelocity(
                shortestAngleDelta(body->getRotation(), targetAngle) * invDt
            );
        }
    }
}

void PhysicsWorld::applyFluidsAndThrusters(float deltaTime)
{
    for (BodyThruster* thruster : thrusters)
    {
        if (thruster == nullptr ||
            thruster->body == nullptr ||
            !thruster->enabled ||
            thruster->thrustForce <= 0.0f ||
            thruster->body->getInverseMass() == 0.0f)
        {
            continue;
        }
        if (thruster->localDirection.squaredMagnitude() <= 1e-8f)
        {
            continue;
        }
        if (thruster->ignitionTimer < thruster->burnDelay)
        {
            thruster->ignitionTimer += std::max(0.0f, deltaTime);
            continue;
        }
        if (thruster->fuelCapacity > 0.0f)
        {
            if (thruster->fuelRemaining <= 0.0f)
            {
                thruster->enabled = false;
                continue;
            }
            const float consumed = std::max(0.0f, thruster->burnRate) * std::max(0.0f, deltaTime);
            thruster->fuelRemaining = std::max(0.0f, thruster->fuelRemaining - consumed);
        }

        thruster->body->setAwake(true);
        thruster->body->applyLocalForceAtLocalPoint(
            thruster->localDirection.normalized() * thruster->thrustForce,
            thruster->localPoint
        );
    }

    // Radial planet/moon GravityWells + atmospheric drag shells + aerodynamics (lift & Magnus).
    for (RigidBody* body : bodies)
    {
        if (body == nullptr ||
            body->getInverseMass() == 0.0f ||
            body->isSensor())
        {
            continue;
        }
        if (sleepingEnabled && !body->isAwake())
        {
            bool pulledByWell = false;
            for (const GravityWell* well : gravityWells)
            {
                if (well != nullptr && well->enabled && well->strengthMu > 0.0f)
                {
                    const float distSq = (well->effectiveCenter() - body->getPosition()).squaredMagnitude();
                    if (well->maxRadius <= 0.0f || distSq <= well->maxRadius * well->maxRadius)
                    {
                        pulledByWell = true;
                        break;
                    }
                }
            }
            if (!pulledByWell)
            {
                continue;
            }
        }

        const Vector2 pos = body->getPosition();
        bool insideAnyWellSOI = false;
        float wellAtmoDensity = 0.0f;

        for (const GravityWell* well : gravityWells)
        {
            if (well == nullptr || !well->enabled || well->strengthMu <= 0.0f)
            {
                continue;
            }
            const Vector2 toCenter = well->effectiveCenter() - pos;
            const float distSq = toCenter.squaredMagnitude();
            if (well->maxRadius > 0.0f && distSq > well->maxRadius * well->maxRadius)
            {
                continue;
            }
            const float dist = std::sqrt(distSq);
            if (dist <= 1e-5f)
            {
                continue;
            }

            insideAnyWellSOI = true;
            const float effR = std::max(dist, std::max(0.2f, well->minRadius));
            const float accelMag = well->strengthMu / (effR * effR);
            body->applyForce((toCenter / dist) * (accelMag * body->getMass()));

            if (well->atmosphereRadius > well->minRadius &&
                dist < well->atmosphereRadius &&
                well->atmosphereDensity > 0.0f)
            {
                const float altT = std::clamp(
                    (well->atmosphereRadius - dist) /
                        std::max(0.05f, well->atmosphereRadius - well->minRadius),
                    0.0f,
                    1.0f
                );
                const float rho = well->atmosphereDensity * altT * altT;
                wellAtmoDensity += rho;

                // Subtle baseline atmospheric braking on unstreamlined parts re-entering planets.
                const Vector2 vel = body->getVelocity();
                const float spd = vel.magnitude();
                if (spd > 1e-4f && deltaTime > 0.0f)
                {
                    const float radius = std::max(0.2f, body->getBoundingRadius());
                    const float rawFactor = 0.22f * rho * radius * (1.0f + 0.12f * spd);
                    const float maxStable = 0.85f * body->getMass() / deltaTime;
                    body->applyForce(vel * (-std::min(rawFactor, maxStable)));
                }
            }
        }

        if (body->isAerodynamicsEnabled() && body->isAwake())
        {
            Vector2 ambientWind(0.0f, 0.0f);
            bool inLiquidVolume = false;
            for (const FluidVolume* volume : fluidVolumes)
            {
                if (volume == nullptr)
                {
                    continue;
                }
                if (pos.x >= volume->bounds.min.x && pos.x <= volume->bounds.max.x &&
                    pos.y >= volume->bounds.min.y && pos.y <= volume->bounds.max.y)
                {
                    ambientWind += volume->flowVelocity;
                    if (volume->enableBuoyancy && volume->density > 0.5f)
                    {
                        inLiquidVolume = true;
                    }
                }
            }

            const float localAirDensity = insideAnyWellSOI
                ? wellAtmoDensity
                : (inLiquidVolume ? 0.0f : 1.2f);

            if (localAirDensity > 1e-4f)
            {
                const Vector2 vRel = body->getVelocity() - ambientWind;
                const float speedSq = vRel.squaredMagnitude();
                if (speedSq > 1e-5f)
                {
                    const float speed = std::sqrt(speedSq);
                    const Vector2 vHat = vRel / speed;
                    const Vector2 perp(-vHat.y, vHat.x);
                    const float rot = body->getRotation();
                    const Vector2 fwd(std::cos(rot), std::sin(rot));

                    const float cosAlpha = fwd.dot(vHat);
                    const float sinAlpha = fwd.dot(perp);
                    const float area = std::max(0.25f, body->getBoundingRadius() * 1.35f);
                    const float dynPressure = 0.5f * localAirDensity * speedSq * area;

                    // Aerodynamic lift perpendicular to relative velocity (gliders/fins)
                    if (body->getAeroLiftCoefficient() > 0.0f)
                    {
                        const float liftMag =
                            dynPressure * body->getAeroLiftCoefficient() * (2.0f * sinAlpha * cosAlpha);
                        const float maxLateralImpulse = (deltaTime > 0.0f)
                            ? (0.85f * body->getMass() * speed / deltaTime)
                            : std::fabs(liftMag);
                        const float clampedLift = std::clamp(liftMag, -maxLateralImpulse, maxLateralImpulse);
                        body->applyForce(perp * clampedLift);
                    }

                    // Magnus effect curving spinning circles/bullets
                    if (body->getAeroMagnusCoefficient() > 0.0f &&
                        std::fabs(body->getAngularVelocity()) > 1e-4f)
                    {
                        const float magnusMag =
                            body->getAngularVelocity() * body->getAeroMagnusCoefficient() *
                            localAirDensity * speed * area * 0.45f;
                        const float maxLateralImpulse = (deltaTime > 0.0f)
                            ? (0.85f * body->getMass() * speed / deltaTime)
                            : std::fabs(magnusMag);
                        const float clampedMagnus = std::clamp(magnusMag, -maxLateralImpulse, maxLateralImpulse);
                        body->applyForce(perp * clampedMagnus);
                    }

                    // Streamlined form drag proportional to sin^2(alpha)
                    if (body->getAeroDragCoefficient() > 0.0f && deltaTime > 0.0f)
                    {
                        const float rawDragFactor =
                            0.5f * localAirDensity * speed * area *
                            body->getAeroDragCoefficient() * (0.14f + sinAlpha * sinAlpha);
                        const float maxDragFactor = 0.9f * body->getMass() / deltaTime;
                        body->applyForce(vRel * (-std::min(rawDragFactor, maxDragFactor)));
                    }
                }
            }
        }
    }

    if (fluidVolumes.empty())
    {
        return;
    }

    for (FluidVolume* volume : fluidVolumes)
    {
        if (volume == nullptr)
        {
            continue;
        }

        const bool hasFlow = volume->flowVelocity.squaredMagnitude() > 1e-6f;
        broadPhaseTree.query(
            volume->bounds,
            [&](int proxyId)
            {
                RigidBody* body =
                    static_cast<RigidBody*>(broadPhaseTree.getUserData(proxyId));
                if (body == nullptr ||
                    body->getInverseMass() == 0.0f ||
                    body->isSensor())
                {
                    return true;
                }

                if (sleepingEnabled && !body->isAwake())
                {
                    if (!hasFlow)
                    {
                        return true;
                    }
                    body->setAwake(true);
                }

                const SubmergedRegion sub =
                    computeBodySubmergedRegion(*body, volume->bounds);
                if (sub.submergedArea <= 1e-6f)
                {
                    return true;
                }

                if (volume->enableBuoyancy && volume->density > 0.0f)
                {
                    const Vector2 buoyancyForce =
                        gravity * (-volume->density * sub.submergedArea);
                    body->applyForceAtPoint(buoyancyForce, sub.centroid);
                }

                const float subFraction =
                    std::clamp(sub.submergedArea / std::max(sub.totalArea, 1e-4f), 0.0f, 1.0f);

                if (volume->linearDrag > 0.0f)
                {
                    const Vector2 vSub = body->getVelocityAtWorldPoint(sub.centroid);
                    const Vector2 vRel = vSub - volume->flowVelocity;
                    const float relSpeed = vRel.magnitude();
                    const float rawFactor =
                        sub.submergedArea * volume->linearDrag * (1.0f + 0.15f * relSpeed);
                    const float maxStableFactor =
                        (deltaTime > 0.0f)
                            ? (0.9f * body->getMass() / deltaTime)
                            : rawFactor;
                    const float dragFactor = std::min(rawFactor, maxStableFactor);
                    body->applyForceAtPoint(vRel * (-dragFactor), sub.centroid);
                }

                if (volume->angularDrag > 0.0f &&
                    body->getInverseMomentOfInertia() > 0.0f)
                {
                    const float inertia = body->getMomentOfInertia();
                    const float rawAngFactor =
                        subFraction * volume->angularDrag * inertia;
                    const float maxAngFactor =
                        (deltaTime > 0.0f)
                            ? (0.9f * inertia / deltaTime)
                            : rawAngFactor;
                    body->applyTorque(
                        -body->getAngularVelocity() * std::min(rawAngFactor, maxAngFactor)
                    );
                }

                return true;
            }
        );
    }
}

void PhysicsWorld::update(float deltaTime)
{
    applyKinematicDrivers(deltaTime);
    syncSpatialProxies(0.0f);

    // Wake any body with an active thruster before propagating sleep islands.
    for (const BodyThruster* thruster : thrusters)
    {
        if (thruster != nullptr &&
            thruster->body != nullptr &&
            thruster->enabled &&
            thruster->thrustForce > 0.0f &&
            thruster->body->getInverseMass() > 0.0f)
        {
            thruster->body->setAwake(true);
        }
    }

    // Propagate wakefulness through cached contacts and active joints so bodies
    // connected to a newly woken body also wake up before integration.
    if (sleepingEnabled)
    {
        wakeMotorizedBodies(revoluteJoints, angularSleepThreshold);
        wakeMotorizedBodies(prismaticJoints, linearSleepThreshold);
        wakeMotorizedBodies(wheelJoints, angularSleepThreshold);

        auto wakePair = [](RigidBody* bodyA, RigidBody* bodyB) -> bool
        {
            if (bodyA == nullptr || bodyB == nullptr)
            {
                return false;
            }

            const bool movingKinA = bodyA->isKinematic() &&
                (bodyA->getVelocity().squaredMagnitude() > 1e-6f ||
                 std::fabs(bodyA->getAngularVelocity()) > 1e-5f);
            const bool movingKinB = bodyB->isKinematic() &&
                (bodyB->getVelocity().squaredMagnitude() > 1e-6f ||
                 std::fabs(bodyB->getAngularVelocity()) > 1e-5f);

            if (movingKinA && bodyB->getInverseMass() > 0.0f && !bodyB->isAwake())
            {
                bodyB->setAwake(true);
                return true;
            }
            if (movingKinB && bodyA->getInverseMass() > 0.0f && !bodyA->isAwake())
            {
                bodyA->setAwake(true);
                return true;
            }

            if (bodyA->getInverseMass() <= 0.0f ||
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

    // Apply thrusters and fluid medium forces (Archimedes buoyancy + drag) before integration.
    applyFluidsAndThrusters(deltaTime);
    applyElectromagnetism();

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

        body->integrateVelocities(deltaTime * getBodyTimeScale(body));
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

    // Build collidable physical segments for active joints (springs, rods, weld beams,
    // hinge arms, slider rails, suspension struts, pulley ropes) so bodies can bounce
    // off or snap joints on impact instead of passing straight through.
    std::vector<JointPhysicalLink> jointLinks;
    auto pushJointLink = [&](JointPhysicalLink link)
    {
        if ((link.segB - link.segA).squaredMagnitude() > 0.0064f)
        {
            jointLinks.push_back(link);
        }
    };

    for (std::size_t idx = 0; idx < distanceJoints.size(); ++idx)
    {
        DistanceJoint* dj = distanceJoints[idx];
        if (!dj->isBroken() && dj->isCollidable())
        {
            const bool isSpring = dj->getFrequencyHz() > 0.0f;
            JointPhysicalLink link;
            link.bodyA = dj->getBodyA();
            link.bodyB = dj->getBodyB();
            link.filterBodyA = link.bodyA;
            link.filterBodyB = link.bodyB;
            link.distanceJoint = dj;
            link.segA = dj->getWorldAnchorA();
            link.segB = dj->getWorldAnchorB();
            link.radius = isSpring ? 0.09f : 0.055f;
            link.restitution = isSpring ? 0.78f : 0.25f;
            link.friction = 0.45f;
            link.maxBreakForce = dj->getMaxForce();
            link.kindId = 0U;
            link.sourceIndex = idx;
            pushJointLink(link);
        }
    }
    for (std::size_t idx = 0; idx < weldJoints.size(); ++idx)
    {
        WeldJoint* wj = weldJoints[idx];
        if (!wj->isBroken())
        {
            JointPhysicalLink link;
            link.bodyA = wj->getBodyA();
            link.bodyB = wj->getBodyB();
            link.filterBodyA = link.bodyA;
            link.filterBodyB = link.bodyB;
            link.weldJoint = wj;
            link.segA = isRealJointEndpoint(link.bodyA) ? link.bodyA->getPosition() : wj->getWorldAnchorA();
            link.segB = isRealJointEndpoint(link.bodyB) ? link.bodyB->getPosition() : wj->getWorldAnchorB();
            link.radius = 0.06f;
            link.restitution = (wj->getFrequencyHz() > 0.0f) ? 0.55f : 0.25f;
            link.friction = 0.5f;
            link.maxBreakForce = wj->getMaxForce();
            link.kindId = 1U;
            link.sourceIndex = idx;
            pushJointLink(link);
        }
    }
    for (std::size_t idx = 0; idx < revoluteJoints.size(); ++idx)
    {
        RevoluteJoint* rj = revoluteJoints[idx];
        if (!rj->isBroken())
        {
            if (isRealJointEndpoint(rj->getBodyA()))
            {
                JointPhysicalLink armA;
                armA.bodyA = rj->getBodyA();
                armA.bodyB = nullptr;
                armA.filterBodyA = rj->getBodyA();
                armA.filterBodyB = rj->getBodyB();
                armA.revoluteJoint = rj;
                armA.segA = rj->getBodyA()->getPosition();
                armA.segB = rj->getWorldAnchorA();
                armA.radius = 0.055f;
                armA.restitution = 0.25f;
                armA.friction = 0.45f;
                armA.maxBreakForce = rj->getMaxForce();
                armA.kindId = 2U;
                armA.sourceIndex = idx;
                armA.armIndex = 0U;
                pushJointLink(armA);
            }
            if (isRealJointEndpoint(rj->getBodyB()))
            {
                JointPhysicalLink armB;
                armB.bodyA = rj->getBodyB();
                armB.bodyB = nullptr;
                armB.filterBodyA = rj->getBodyA();
                armB.filterBodyB = rj->getBodyB();
                armB.revoluteJoint = rj;
                armB.segA = rj->getBodyB()->getPosition();
                armB.segB = rj->getWorldAnchorB();
                armB.radius = 0.055f;
                armB.restitution = 0.25f;
                armB.friction = 0.45f;
                armB.maxBreakForce = rj->getMaxForce();
                armB.kindId = 2U;
                armB.sourceIndex = idx;
                armB.armIndex = 1U;
                pushJointLink(armB);
            }
        }
    }
    for (std::size_t idx = 0; idx < prismaticJoints.size(); ++idx)
    {
        PrismaticJoint* pj = prismaticJoints[idx];
        JointPhysicalLink link;
        link.bodyA = pj->getBodyA();
        link.bodyB = pj->getBodyB();
        link.filterBodyA = link.bodyA;
        link.filterBodyB = link.bodyB;
        link.segA = isRealJointEndpoint(link.bodyA) ? link.bodyA->getPosition() : pj->getWorldAnchorA();
        link.segB = isRealJointEndpoint(link.bodyB) ? link.bodyB->getPosition() : pj->getWorldAnchorB();
        link.radius = 0.055f;
        link.restitution = 0.25f;
        link.friction = 0.4f;
        link.kindId = 3U;
        link.sourceIndex = idx;
        pushJointLink(link);
    }
    for (std::size_t idx = 0; idx < wheelJoints.size(); ++idx)
    {
        WheelJoint* wj = wheelJoints[idx];
        JointPhysicalLink link;
        link.bodyA = wj->getBodyA();
        link.bodyB = wj->getBodyB();
        link.filterBodyA = link.bodyA;
        link.filterBodyB = link.bodyB;
        link.segA = isRealJointEndpoint(link.bodyA) ? link.bodyA->getPosition() : wj->getWorldAnchorA();
        link.segB = wj->getWorldAnchorB();
        link.radius = 0.06f;
        link.restitution = 0.55f;
        link.friction = 0.45f;
        link.kindId = 4U;
        link.sourceIndex = idx;
        pushJointLink(link);
    }
    for (std::size_t idx = 0; idx < pulleyJoints.size(); ++idx)
    {
        PulleyJoint* plj = pulleyJoints[idx];
        JointPhysicalLink ropeA;
        ropeA.bodyA = plj->getBodyA();
        ropeA.bodyB = nullptr;
        ropeA.filterBodyA = plj->getBodyA();
        ropeA.filterBodyB = plj->getBodyB();
        ropeA.segA = plj->getWorldAnchorA();
        ropeA.segB = plj->getGroundAnchorA();
        ropeA.radius = 0.045f;
        ropeA.restitution = 0.30f;
        ropeA.friction = 0.45f;
        ropeA.kindId = 5U;
        ropeA.sourceIndex = idx;
        ropeA.armIndex = 0U;
        pushJointLink(ropeA);

        JointPhysicalLink ropeB;
        ropeB.bodyA = plj->getBodyB();
        ropeB.bodyB = nullptr;
        ropeB.filterBodyA = plj->getBodyA();
        ropeB.filterBodyB = plj->getBodyB();
        ropeB.segA = plj->getWorldAnchorB();
        ropeB.segB = plj->getGroundAnchorB();
        ropeB.radius = 0.045f;
        ropeB.restitution = 0.30f;
        ropeB.friction = 0.45f;
        ropeB.kindId = 5U;
        ropeB.sourceIndex = idx;
        ropeB.armIndex = 1U;
        pushJointLink(ropeB);
    }

    auto canBodyCollideWithLink = [&](const RigidBody* bodyC, const JointPhysicalLink& link) -> bool
    {
        if (bodyC == nullptr ||
            link.broken ||
            bodyC->getInverseMass() <= 0.0f ||
            bodyC->isSensor() ||
            bodyC == link.filterBodyA ||
            bodyC == link.filterBodyB)
        {
            return false;
        }
        if ((link.filterBodyA != nullptr && shouldIgnorePair(bodyC, link.filterBodyA)) ||
            (link.filterBodyB != nullptr && shouldIgnorePair(bodyC, link.filterBodyB)))
        {
            return false;
        }
        if (isRealJointEndpoint(link.filterBodyA) &&
            !shouldFiltersCollide(bodyC->getCollisionFilter(), link.filterBodyA->getCollisionFilter()))
        {
            return false;
        }
        if (isRealJointEndpoint(link.filterBodyB) &&
            !shouldFiltersCollide(bodyC->getCollisionFilter(), link.filterBodyB->getCollisionFilter()))
        {
            return false;
        }
        return true;
    };

    std::vector<JointLinkContact> jointLinkContacts;
    if (!jointLinks.empty())
    {
        std::vector<WorldAABB> linkAABBs(jointLinks.size());
        std::vector<RigidBody> linkProxies;
        linkProxies.reserve(jointLinks.size());
        for (std::size_t li = 0; li < jointLinks.size(); ++li)
        {
            linkAABBs[li] = computeJointLinkSweptAABB(jointLinks[li], 0.0f);
            linkProxies.push_back(makeJointLinkProxy(jointLinks[li]));
        }

        for (RigidBody* bodyC : bodies)
        {
            if (bodyC->getInverseMass() <= 0.0f ||
                bodyC->isSensor() ||
                (sleepingEnabled && !bodyC->isAwake()))
            {
                continue;
            }
            const WorldAABB bodyBox = BroadPhase::computeBodyAABB(*bodyC);
            for (std::size_t li = 0; li < jointLinks.size(); ++li)
            {
                const JointPhysicalLink& link = jointLinks[li];
                if (!canBodyCollideWithLink(bodyC, link) || !bodyBox.overlaps(linkAABBs[li]))
                {
                    continue;
                }
                const ContactManifold manifold =
                    CollisionDetector::getCollisionManifold(linkProxies[li], *bodyC);
                if (manifold.count <= 0)
                {
                    continue;
                }
                if (sleepingEnabled)
                {
                    if (link.bodyA != nullptr && link.bodyA->isDynamic() && !link.bodyA->isAwake())
                    {
                        link.bodyA->setAwake(true);
                    }
                    if (link.bodyB != nullptr && link.bodyB->isDynamic() && !link.bodyB->isAwake())
                    {
                        link.bodyB->setAwake(true);
                    }
                }
                for (int k = 0; k < manifold.count; ++k)
                {
                    JointLinkContact jc;
                    jc.bodyC = bodyC;
                    jc.linkIndex = li;
                    jc.normal = manifold.points[k].normal;
                    jc.contactPoint = manifold.points[k].contactPoint;
                    jc.penetration = manifold.points[k].penetration;
                    jc.restitution = std::max(bodyC->getRestitution(), link.restitution);
                    jc.friction = std::sqrt(std::max(0.0f, bodyC->getDynamicFriction() * link.friction));
                    prepareJointLinkContact(jc, link);
                    jointLinkContacts.push_back(jc);
                }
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
    stepStats.activeContactCount = contacts.size() + jointLinkContacts.size();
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

    for (const JointLinkContact& jc : jointLinkContacts)
    {
        stepStats.maxPenetration = std::max(stepStats.maxPenetration, jc.penetration);
        totalPenetration += jc.penetration;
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

        for (JointLinkContact& jc : jointLinkContacts)
        {
            solveJointLinkContactImpulse(jc, jointLinks[jc.linkIndex], deltaTime);
        }
    }

    for (const JointLinkContact& jc : jointLinkContacts)
    {
        recordJointLinkImpactBreakage(jointLinks[jc.linkIndex], jc);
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
            const Vector2 a = joint->getWorldAnchorA();
            const Vector2 b = joint->getWorldAnchorB();
            const Vector2 mid = (a + b) * 0.5f;
            auto toLocal = [](const RigidBody* body, const Vector2& wp) -> Vector2
            {
                if (body == nullptr) return wp;
                const Vector2 d = wp - body->getPosition();
                const float c = std::cos(body->getRotation());
                const float s = std::sin(body->getRotation());
                return Vector2(d.x * c + d.y * s, -d.x * s + d.y * c);
            };
            Vector2 axis = b - a;
            axis = (axis.squaredMagnitude() > 1e-6f) ? axis.normalized() : Vector2(1.0f, 0.0f);
            CutJointRemnant rem;
            rem.kind = (joint->getFrequencyHz() > 0.0f) ? CutJointRemnant::Kind::Spring : CutJointRemnant::Kind::Rod;
            rem.bodyA = joint->getBodyA();
            rem.bodyB = joint->getBodyB();
            rem.localAnchorA = toLocal(rem.bodyA, a);
            rem.localAnchorB = toLocal(rem.bodyB, b);
            rem.cutPoint = mid;
            rem.freeEndA = mid;
            rem.freeEndB = mid;
            rem.freeVelA = axis * -4.2f;
            rem.freeVelB = axis * 4.2f;
            rem.restLenA = std::max(0.2f, joint->getRestLength() * 0.5f);
            rem.restLenB = std::max(0.2f, joint->getRestLength() * 0.5f);
            rem.persistent = true;
            cutJointRemnants.push_back(rem);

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

    std::vector<const JointLinkContact*> primaryBreakContact(jointLinks.size(), nullptr);
    for (const JointLinkContact& jc : jointLinkContacts)
    {
        const JointLinkContact* cur = primaryBreakContact[jc.linkIndex];
        if (cur == nullptr || jc.accumNormal > cur->accumNormal)
        {
            primaryBreakContact[jc.linkIndex] = &jc;
        }
    }

    for (std::size_t li = 0; li < jointLinks.size(); ++li)
    {
        JointPhysicalLink& link = jointLinks[li];
        if ((link.distanceJoint != nullptr && link.distanceJoint->isBroken()) ||
            (link.revoluteJoint != nullptr && link.revoluteJoint->isBroken()) ||
            (link.weldJoint != nullptr && link.weldJoint->isBroken()))
        {
            link.broken = true;
            if (primaryBreakContact[li] != nullptr)
            {
                applyJointBreakSnapImpulse(link, *primaryBreakContact[li], deltaTime);
            }
        }
    }

    lastContactDebugInfo.clear();
    lastContactDebugInfo.reserve(contacts.size() + jointLinkContacts.size());
    for (const JointLinkContact& jc : jointLinkContacts)
    {
        if (!jointLinks[jc.linkIndex].broken)
        {
            lastContactDebugInfo.push_back(ContactDebugInfo{
                jc.contactPoint,
                jc.normal,
                jc.penetration,
                jc.accumNormal
            });
        }
    }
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
            std::size_t bestLinkIdx = kInvalidIndex;

            std::vector<WorldAABB> linkSweptBoxes(jointLinks.size());
            std::vector<RigidBody> linkCcdProxies;
            linkCcdProxies.reserve(jointLinks.size());
            for (std::size_t li = 0; li < jointLinks.size(); ++li)
            {
                refreshJointLinkEndpoints(
                    jointLinks[li],
                    prismaticJoints,
                    wheelJoints,
                    pulleyJoints
                );
                linkSweptBoxes[li] = computeJointLinkSweptAABB(jointLinks[li], deltaTime);
                linkCcdProxies.push_back(makeJointLinkProxy(jointLinks[li]));
            }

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
                        (bodyB->getInverseMass() > 0.0f && bodyB->isAwake()) ||
                        bodyB->isKinematic();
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
                            bestLinkIdx = kInvalidIndex;
                        }
                    }
                }

                for (std::size_t li = 0; li < jointLinks.size(); ++li)
                {
                    const JointPhysicalLink& link = jointLinks[li];
                    if (!canBodyCollideWithLink(bodyA, link) ||
                        !sweptBoxes[i].overlaps(linkSweptBoxes[li]))
                    {
                        continue;
                    }

                    const float remDt = (1.0f - tA) * deltaTime;
                    const Vector2 dispLink =
                        (computePointVelocity(link.bodyA, link.segA) +
                         computePointVelocity(link.bodyB, link.segB)) *
                        (0.5f * remDt);

                    const TimeOfImpactResult toi =
                        CollisionDetector::computeTimeOfImpact(
                            *bodyA,
                            bodyA->getVelocity() * remDt,
                            bodyA->getAngularVelocity() * remDt,
                            linkCcdProxies[li],
                            dispLink,
                            0.0f
                        );

                    if (toi.state == TimeOfImpactResult::State::Touching)
                    {
                        const float globalT = tA + toi.t * (1.0f - tA);
                        if (globalT < bestT && globalT <= 1.0f)
                        {
                            bestT = globalT;
                            bestIdxA = i;
                            bestIdxB = kInvalidIndex;
                            bestPlane = nullptr;
                            bestLinkIdx = li;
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

            if (bestLinkIdx != kInvalidIndex)
            {
                JointPhysicalLink& hitLink = jointLinks[bestLinkIdx];
                auto advanceLinkBody = [&](RigidBody* endBody)
                {
                    if (endBody == nullptr || endBody->isStatic())
                    {
                        return;
                    }
                    for (std::size_t bi = 0; bi < bodies.size(); ++bi)
                    {
                        if (bodies[bi] == endBody)
                        {
                            if (endBody->isDynamic() && sleepingEnabled && !endBody->isAwake())
                            {
                                endBody->setAwake(true);
                            }
                            else if (bestT > bodyTime[bi])
                            {
                                endBody->integratePositions((bestT - bodyTime[bi]) * deltaTime);
                                bodyTime[bi] = bestT;
                            }
                            break;
                        }
                    }
                };
                advanceLinkBody(hitLink.bodyA);
                advanceLinkBody(hitLink.bodyB);
                refreshJointLinkEndpoints(hitLink, prismaticJoints, wheelJoints, pulleyJoints);
                const RigidBody hitProxy = makeJointLinkProxy(hitLink);
                const ContactManifold linkManifold =
                    CollisionDetector::getCollisionManifold(hitProxy, *hitA);
                if (linkManifold.count > 0)
                {
                    std::vector<JointLinkContact> toiLinkContacts;
                    toiLinkContacts.reserve(linkManifold.count);
                    for (int k = 0; k < linkManifold.count; ++k)
                    {
                        JointLinkContact jc;
                        jc.bodyC = hitA;
                        jc.linkIndex = bestLinkIdx;
                        jc.normal = linkManifold.points[k].normal;
                        jc.contactPoint = linkManifold.points[k].contactPoint;
                        jc.penetration = linkManifold.points[k].penetration;
                        jc.restitution = std::max(hitA->getRestitution(), hitLink.restitution);
                        jc.friction = std::sqrt(std::max(0.0f, hitA->getDynamicFriction() * hitLink.friction));
                        prepareJointLinkContact(jc, hitLink);
                        toiLinkContacts.push_back(jc);
                    }
                    for (int iter = 0; iter < solverIterations; ++iter)
                    {
                        for (JointLinkContact& jc : toiLinkContacts)
                        {
                            solveJointLinkContactImpulse(jc, hitLink, deltaTime);
                        }
                    }
                    const JointLinkContact* strongestToiJc = nullptr;
                    for (const JointLinkContact& jc : toiLinkContacts)
                    {
                        recordJointLinkImpactBreakage(hitLink, jc);
                        if (strongestToiJc == nullptr || jc.accumNormal > strongestToiJc->accumNormal)
                        {
                            strongestToiJc = &jc;
                        }
                        lastContactDebugInfo.push_back(ContactDebugInfo{
                            jc.contactPoint,
                            jc.normal,
                            jc.penetration,
                            jc.accumNormal
                        });
                    }
                    auto checkBroken = [&](auto* jPtr)
                    {
                        if (jPtr != nullptr && jPtr->evaluateBreakage(deltaTime))
                        {
                            if (!hitLink.broken && strongestToiJc != nullptr)
                            {
                                applyJointBreakSnapImpulse(hitLink, *strongestToiJc, deltaTime);
                            }
                            hitLink.broken = true;
                            wakeJointPair(jPtr->getBodyA(), jPtr->getBodyB());
                        }
                    };
                    checkBroken(hitLink.distanceJoint);
                    checkBroken(hitLink.revoluteJoint);
                    checkBroken(hitLink.weldJoint);

                    stepStats.continuousCollisionCount++;
                    stepStats.activeContactCount += toiLinkContacts.size();
                }
                continue;
            }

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
            body->integratePositions(remainingDt * getBodyTimeScale(body));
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

        for (JointLinkContact& jc : jointLinkContacts)
        {
            JointPhysicalLink& link = jointLinks[jc.linkIndex];
            if (link.broken || jc.bodyC == nullptr)
            {
                continue;
            }
            refreshJointLinkEndpoints(link, prismaticJoints, wheelJoints, pulleyJoints);
            const RigidBody linkProxy = makeJointLinkProxy(link);
            const ContactManifold manifold =
                CollisionDetector::getCollisionManifold(linkProxy, *jc.bodyC);
            if (manifold.count <= 0)
            {
                continue;
            }
            const CollisionInfo& info = manifold.points[0];
            constexpr float kLinkSlop = 0.005f;
            if (info.penetration <= kLinkSlop)
            {
                continue;
            }
            const Vector2 segVec = link.segB - link.segA;
            const float segLenSq = segVec.squaredMagnitude();
            const float t = segLenSq > 1e-8f
                ? std::clamp((info.contactPoint - link.segA).dot(segVec) / segLenSq, 0.0f, 1.0f)
                : 0.5f;
            const float wA = 1.0f - t;
            const float wB = t;
            const float invMC = jc.bodyC->getInverseMass();
            const float invMA = (link.bodyA != nullptr && link.bodyA->isDynamic()) ? link.bodyA->getInverseMass() : 0.0f;
            const float invMB = (link.bodyB != nullptr && link.bodyB->isDynamic()) ? link.bodyB->getInverseMass() : 0.0f;
            const float totalInvM = invMC + wA * wA * invMA + wB * wB * invMB;
            if (totalInvM <= 1e-8f)
            {
                continue;
            }
            const float corrMag = 0.25f * std::min(info.penetration - kLinkSlop, 0.2f) / totalInvM;
            const Vector2 corr = info.normal * corrMag;
            jc.bodyC->setPosition(jc.bodyC->getPosition() + corr * invMC);
            if (invMA > 0.0f)
            {
                link.bodyA->setPosition(link.bodyA->getPosition() - corr * (wA * invMA));
            }
            if (invMB > 0.0f)
            {
                link.bodyB->setPosition(link.bodyB->getPosition() - corr * (wB * invMB));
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
    std::vector<bool> touchedSoftBody(bodies.size(), false);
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

        struct SoftRigidWeightContact
        {
            std::size_t softBodyIndex;
            std::size_t indexA;
            std::size_t indexB;
            float t;
            std::size_t bodyIndex;
            float pressCos;
        };

        std::vector<float> softBodyMasses(softBodies.size(), 1.0f);
        for (std::size_t sbIdx = 0; sbIdx < softBodies.size(); ++sbIdx)
        {
            if (const SoftBody* sb = softBodies[sbIdx]; sb != nullptr)
            {
                float dynamicMass = 0.0f;
                for (const SoftBodyParticle& p : sb->getParticles())
                {
                    if (p.inverseMass > 0.0f)
                    {
                        dynamicMass += p.mass;
                    }
                }
                softBodyMasses[sbIdx] = std::max(dynamicMass, 0.3f);
            }
        }

        const float gravitySq = gravity.squaredMagnitude();
        const Vector2 gravityDir = (gravitySq > 1e-6f)
            ? (gravity / std::sqrt(gravitySq))
            : Vector2(0.0f, 0.0f);
        constexpr std::size_t kSingleParticleIndex = static_cast<std::size_t>(-1);

        std::vector<SoftRigidWeightContact> weightContacts;
        std::vector<int> weightContactCounts(bodies.size(), 0);
        std::vector<std::vector<int>> softRigidHitCounts(softBodies.size());
        std::vector<std::vector<Vector2>> softRigidNormalSums(softBodies.size());
        for (std::size_t sbIdx = 0; sbIdx < softBodies.size(); ++sbIdx)
        {
            if (const SoftBody* sbPtr = softBodies[sbIdx]; sbPtr != nullptr)
            {
                const std::size_t nPts = sbPtr->getParticles().size();
                softRigidHitCounts[sbIdx].assign(nPts, 0);
                softRigidNormalSums[sbIdx].assign(nPts, Vector2(0.0f, 0.0f));
            }
        }

        const int sbPasses = std::max(softBodyIterations, 1);
        for (int sbIter = 0; sbIter < sbPasses; ++sbIter)
        {
            for (std::size_t sbIdx = 0; sbIdx < softBodies.size(); ++sbIdx)
            {
                SoftBody* sb = softBodies[sbIdx];
                if (sb == nullptr)
                {
                    continue;
                }

                sb->solveConstraints(1);

                auto& particles = sb->getParticles();
                const CollisionFilter& sbFilter = sb->getCollisionFilter();
                const float sbFriction = sb->getFriction();
                const float sbRestitution = sb->getRestitution();
                const float sbTotalMass = softBodyMasses[sbIdx];
                const bool isClosedSoft =
                    sb->isClosedShape() && sb->getBoundaryIndices().size() >= 3;
                const Vector2 ringCenter = isClosedSoft ? sb->getCenterOfMass() : Vector2(0.0f, 0.0f);

                // Keep external dynamic rigid bodies strictly outside closed SoftRings:
                // if a ball spawns overlapping the interior or crosses a squished perimeter chord,
                // push it cleanly outward past the nearest boundary edge so it cannot get trapped.
                if (isClosedSoft && !particles.empty())
                {
                    const float areaSign = (sb->computeSignedArea() >= 0.0f) ? 1.0f : -1.0f;
                    const WorldAABB ringAABB = computeSoftBodyAABB(*sb);

                    for (std::size_t bIdx = 0; bIdx < bodies.size(); ++bIdx)
                    {
                        RigidBody* rigidBody = bodies[bIdx];
                        if (rigidBody == nullptr ||
                            rigidBody->getInverseMass() <= 0.0f ||
                            rigidBody->isSensor() ||
                            !shouldFiltersCollide(sbFilter, rigidBody->getCollisionFilter()) ||
                            !ringAABB.overlaps(rigidBounds[bIdx]))
                        {
                            continue;
                        }

                        const Vector2 rPos = rigidBody->getPosition();
                        Vector2 bestOutNormal;
                        float targetPush = 0.0f;
                        const float extra = std::min(rigidBody->getMinimumExtent() * 0.45f, 0.35f);
                        if (!findClosedSoftBodyOutwardPush(
                                *sb, areaSign, rPos, extra, bestOutNormal, targetPush))
                        {
                            continue;
                        }

                        const float stepPush = std::min(targetPush, 0.38f);
                        rigidBody->setPosition(rPos + bestOutNormal * stepPush);
                        rigidBounds[bIdx].min += bestOutNormal * stepPush;
                        rigidBounds[bIdx].max += bestOutNormal * stepPush;

                        const float vIn = rigidBody->getVelocity().dot(bestOutNormal);
                        if (vIn < 0.0f)
                        {
                            rigidBody->setVelocity(
                                rigidBody->getVelocity() - bestOutNormal * (vIn * 1.15f)
                            );
                        }
                        touchedSoftBody[bIdx] = true;
                        if (sleepingEnabled && !rigidBody->isAwake())
                        {
                            rigidBody->setAwake(true);
                        }
                    }
                }

                auto resolveSoftRigidContact = [&](
                    SoftBodyParticle& pA,
                    SoftBodyParticle* pB,
                    std::size_t idxA,
                    std::size_t idxB,
                    float t,
                    std::size_t bIdx,
                    CollisionInfo info
                )
                {
                    RigidBody* rigidBody = bodies[bIdx];
                    if (isClosedSoft)
                    {
                        const Vector2 outFromCenter = rigidBody->getPosition() - ringCenter;
                        if (outFromCenter.squaredMagnitude() > 1e-6f &&
                            info.normal.dot(outFromCenter) < 0.0f)
                        {
                            info.normal = outFromCenter.normalized();
                        }
                    }
                    const float wA = (1.0f - t) * pA.inverseMass;
                    const float wB = (pB != nullptr) ? (t * pB->inverseMass) : 0.0f;
                    const float segInvMass = (pB != nullptr)
                        ? ((1.0f - t) * wA + t * wB)
                        : pA.inverseMass;

                    const Vector2 armB = info.contactPoint - rigidBody->getPosition();
                    const float crB = armB.cross(info.normal);
                    const float effInvMassB =
                        rigidBody->getInverseMass() +
                        crB * crB * rigidBody->getInverseMomentOfInertia();
                    const float totalInv = segInvMass + effInvMassB;
                    if (totalInv <= 0.0f)
                    {
                        return;
                    }

                    if (rigidBody->getInverseMass() > 0.0f)
                    {
                        touchedSoftBody[bIdx] = true;
                        if (sleepingEnabled && !rigidBody->isAwake())
                        {
                            rigidBody->setAwake(true);
                        }
                    }

                    if (idxA < softRigidHitCounts[sbIdx].size())
                    {
                        ++softRigidHitCounts[sbIdx][idxA];
                        softRigidNormalSums[sbIdx][idxA] += info.normal;
                    }
                    if (pB != nullptr && idxB < softRigidHitCounts[sbIdx].size())
                    {
                        ++softRigidHitCounts[sbIdx][idxB];
                        softRigidNormalSums[sbIdx][idxB] += info.normal;
                    }

                    if (sbIter == 0 && rigidBody->getInverseMass() > 0.0f)
                    {
                        const Vector2 vSeg = (pB != nullptr)
                            ? (clampSoftNodeVelocity(pA, deltaTime) * (1.0f - t) +
                               clampSoftNodeVelocity(*pB, deltaTime) * t)
                            : clampSoftNodeVelocity(pA, deltaTime);
                        const Vector2 vRigid = rigidBody->getVelocity() +
                            Vector2(-armB.y, armB.x) * rigidBody->getAngularVelocity();
                        const float vRel = std::min((vSeg - vRigid).dot(info.normal), 25.0f);

                        // Give rigid bodies an effective supporting sheet inertia so heavy bodies
                        // decelerate against stitched cloth instead of accelerating through nodes.
                        const float effSheetInv = std::min(
                            segInvMass,
                            std::max(
                                rigidBody->getInverseMass() * 2.0f,
                                1.0f / std::max(sbTotalMass * 0.85f, 0.35f)
                            )
                        );
                        const float totalInvBody = effSheetInv + effInvMassB;

                        if (vRel > 0.0f && totalInvBody > 0.0f)
                        {
                            const float e = std::min(sbRestitution, rigidBody->getRestitution());
                            const float impulseMagP = (1.0f + e) * vRel / totalInv;
                            const float impulseMagB = (1.0f + e) * vRel / totalInvBody;
                            const Vector2 impulseB = info.normal * impulseMagB;

                            rigidBody->setVelocity(
                                rigidBody->getVelocity() +
                                impulseB * rigidBody->getInverseMass()
                            );
                            rigidBody->setAngularVelocity(
                                rigidBody->getAngularVelocity() +
                                armB.cross(impulseB) * rigidBody->getInverseMomentOfInertia()
                            );

                            if (pA.inverseMass > 0.0f &&
                                idxA < softRigidHitCounts[sbIdx].size() &&
                                softRigidHitCounts[sbIdx][idxA] <= 1)
                            {
                                pA.previousPosition += info.normal * (impulseMagP * wA * deltaTime);
                            }
                            if (pB != nullptr &&
                                pB->inverseMass > 0.0f &&
                                idxB < softRigidHitCounts[sbIdx].size() &&
                                softRigidHitCounts[sbIdx][idxB] <= 1)
                            {
                                pB->previousPosition += info.normal * (impulseMagP * wB * deltaTime);
                            }

                            const float mu = std::sqrt(
                                std::max(0.0f, sbFriction) *
                                std::max(0.0f, rigidBody->getDynamicFriction())
                            );
                            if (mu > 0.0f)
                            {
                                const Vector2 tangent(-info.normal.y, info.normal.x);
                                const Vector2 vRigidAfter = rigidBody->getVelocity() +
                                    Vector2(-armB.y, armB.x) * rigidBody->getAngularVelocity();
                                const float vRelT = (vSeg - vRigidAfter).dot(tangent);
                                const float crBT = armB.cross(tangent);
                                const float tInv = effSheetInv +
                                    rigidBody->getInverseMass() +
                                    crBT * crBT * rigidBody->getInverseMomentOfInertia();
                                if (tInv > 0.0f)
                                {
                                    const float maxJt = mu * std::max(
                                        impulseMagB,
                                        rigidBody->getMass() * gravity.magnitude() * deltaTime * 0.2f
                                    );
                                    const float jt = std::clamp(vRelT / tInv, -maxJt, maxJt);
                                    const Vector2 fImp = tangent * jt;
                                    rigidBody->setVelocity(
                                        rigidBody->getVelocity() +
                                        fImp * rigidBody->getInverseMass()
                                    );
                                    rigidBody->setAngularVelocity(
                                        rigidBody->getAngularVelocity() +
                                        armB.cross(fImp) * rigidBody->getInverseMomentOfInertia()
                                    );
                                }
                            }
                        }

                        if (!isClosedSoft && gravitySq > 1e-6f)
                        {
                            const float pressCos = std::max(0.0f, -gravityDir.dot(info.normal));
                            if (pressCos > 0.05f)
                            {
                                ++weightContactCounts[bIdx];
                                weightContacts.push_back(
                                    {sbIdx, idxA, idxB, t, bIdx, pressCos}
                                );
                            }
                        }
                    }

                    const float safePen = std::min(info.penetration, 0.25f);
                    const float rigidSepFrac = (rigidBody->getInverseMass() > 0.0f)
                        ? std::clamp(rigidBody->getInverseMass() / totalInv, 0.28f, 0.85f)
                        : 0.0f;
                    const float softSepFrac = 1.0f - rigidSepFrac;
                    const float wSum = wA + wB;
                    if (wSum > 0.0f)
                    {
                        if (pA.inverseMass > 0.0f)
                        {
                            pA.position -= info.normal * (safePen * softSepFrac * (wA / wSum));
                        }
                        if (pB != nullptr && pB->inverseMass > 0.0f)
                        {
                            pB->position -= info.normal * (safePen * softSepFrac * (wB / wSum));
                        }
                    }
                    if (rigidSepFrac > 0.0f)
                    {
                        // Keep a balanced non-tunneling floor so small or 25+ kg bodies stay on top of cloth edges.
                        const float pushB = safePen * rigidSepFrac;
                        rigidBody->setPosition(
                            rigidBody->getPosition() + info.normal * pushB
                        );
                        rigidBounds[bIdx].min += info.normal * pushB;
                        rigidBounds[bIdx].max += info.normal * pushB;
                    }

                    if (sbIter == 0 && pB == nullptr && sbFriction > 0.0f)
                    {
                        const Vector2 disp = pA.position - pA.previousPosition;
                        const Vector2 tangent(-info.normal.y, info.normal.x);
                        const float tDisp = disp.dot(tangent);
                        const float clampedFriction = std::clamp(sbFriction, 0.0f, 0.9f);
                        pA.previousPosition += tangent * (tDisp * clampedFriction);
                    }
                };

                for (std::size_t pIdx = 0; pIdx < particles.size(); ++pIdx)
                {
                    SoftBodyParticle& p = particles[pIdx];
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

                        resolveSoftRigidContact(
                            p,
                            nullptr,
                            pIdx,
                            kSingleParticleIndex,
                            0.0f,
                            bIdx,
                            info
                        );
                    }
                }

                // Continuous edge-segment collision for structural cloth/rope/perimeter links
                // prevents small or gently placed bodies from slipping through gaps between nodes.
                const auto& constraints = sb->getDistanceConstraints();
                for (const SoftBodyDistanceConstraint& dc : constraints)
                {
                    if (!dc.collideEdge ||
                        dc.indexA >= particles.size() ||
                        dc.indexB >= particles.size())
                    {
                        continue;
                    }

                    SoftBodyParticle& pA = particles[dc.indexA];
                    SoftBodyParticle& pB = particles[dc.indexB];
                    if (pA.inverseMass <= 0.0f && pB.inverseMass <= 0.0f)
                    {
                        continue;
                    }

                    const Vector2 segVec = pB.position - pA.position;
                    const float segLenSq = segVec.squaredMagnitude();
                    if (segLenSq <= 1e-6f)
                    {
                        continue;
                    }

                    const float edgeRadius = std::max(pA.radius, pB.radius);
                    const WorldAABB edgeAABB{
                        Vector2(
                            std::min(pA.position.x, pB.position.x) - edgeRadius,
                            std::min(pA.position.y, pB.position.y) - edgeRadius
                        ),
                        Vector2(
                            std::max(pA.position.x, pB.position.x) + edgeRadius,
                            std::max(pA.position.y, pB.position.y) + edgeRadius
                        )
                    };

                    const float segLen = std::sqrt(segLenSq);
                    const Vector2 segMid = (pA.position + pB.position) * 0.5f;
                    // CapsuleCollider::getAxis(rot) is (-sin(rot), cos(rot)), so aligning along segVec
                    // requires atan2(-segVec.x, segVec.y) rather than atan2(segVec.y, segVec.x).
                    const float segAngle = std::atan2(-segVec.x, segVec.y);
                    const float segMass =
                        (pA.inverseMass > 0.0f && pB.inverseMass > 0.0f)
                            ? (pA.mass + pB.mass)
                            : (pA.inverseMass > 0.0f ? pA.mass : pB.mass);
                    const RigidBody probeSeg(
                        segMass,
                        segMid,
                        CapsuleCollider(edgeRadius, 0.5f * segLen),
                        segAngle
                    );

                    for (std::size_t bIdx = 0; bIdx < bodies.size(); ++bIdx)
                    {
                        RigidBody* rigidBody = bodies[bIdx];
                        if (rigidBody == nullptr ||
                            rigidBody->isSensor() ||
                            !shouldFiltersCollide(sbFilter, rigidBody->getCollisionFilter()) ||
                            !edgeAABB.overlaps(rigidBounds[bIdx]))
                        {
                            continue;
                        }

                        const CollisionInfo info =
                            CollisionDetector::getCollisionInfo(probeSeg, *rigidBody);
                        if (!info.isColliding || info.penetration <= 0.0f)
                        {
                            continue;
                        }

                        const float t = std::clamp(
                            (info.contactPoint - pA.position).dot(segVec) / segLenSq,
                            0.0f,
                            1.0f
                        );
                        resolveSoftRigidContact(
                            pA,
                            &pB,
                            dc.indexA,
                            dc.indexB,
                            t,
                            bIdx,
                            info
                        );
                    }
                }
            }

            // Two-way SoftBody <-> SoftBody collision (e.g., stacked SoftRings, SoftRing on Cloth/Rope)
            if (softBodies.size() > 1)
            {
                std::vector<WorldAABB> sbBounds(softBodies.size());
                for (std::size_t i = 0; i < softBodies.size(); ++i)
                {
                    if (softBodies[i] != nullptr)
                    {
                        sbBounds[i] = computeSoftBodyAABB(*softBodies[i]);
                    }
                }

                for (std::size_t i = 0; i + 1 < softBodies.size(); ++i)
                {
                    SoftBody* sbA = softBodies[i];
                    if (sbA == nullptr) continue;

                    for (std::size_t j = i + 1; j < softBodies.size(); ++j)
                    {
                        SoftBody* sbB = softBodies[j];
                        if (sbB == nullptr ||
                            !shouldFiltersCollide(sbA->getCollisionFilter(), sbB->getCollisionFilter()) ||
                            !sbBounds[i].overlaps(sbBounds[j]))
                        {
                            continue;
                        }

                        resolveSoftParticlesAgainstSoftEdges(*sbA, *sbB, deltaTime, sbIter == 0);
                        resolveSoftParticlesAgainstSoftEdges(*sbB, *sbA, deltaTime, sbIter == 0);
                    }
                }
            }

            if (sbIter == 0 && !weightContacts.empty())
            {
                std::vector<std::vector<float>> stepLoads(softBodies.size());
                for (std::size_t sbIdx = 0; sbIdx < softBodies.size(); ++sbIdx)
                {
                    if (const SoftBody* sbTarget = softBodies[sbIdx]; sbTarget != nullptr)
                    {
                        stepLoads[sbIdx].assign(sbTarget->getParticles().size(), 0.0f);
                    }
                }

                for (const SoftRigidWeightContact& wc : weightContacts)
                {
                    const RigidBody* rb = bodies[wc.bodyIndex];
                    SoftBody* sbTarget = softBodies[wc.softBodyIndex];
                    if (rb == nullptr || sbTarget == nullptr)
                    {
                        continue;
                    }

                    const auto& pts = sbTarget->getParticles();
                    auto& loads = stepLoads[wc.softBodyIndex];
                    const float count =
                        static_cast<float>(std::max(1, weightContactCounts[wc.bodyIndex]));
                    const float share = wc.pressCos / count;
                    const float carriedLoad = std::min(rb->getMass() * share, 40.0f);

                    if (wc.indexB == kSingleParticleIndex)
                    {
                        if (pts[wc.indexA].inverseMass > 0.0f)
                        {
                            loads[wc.indexA] =
                                std::min(loads[wc.indexA] + carriedLoad, 40.0f);
                        }
                    }
                    else
                    {
                        if (pts[wc.indexA].inverseMass > 0.0f)
                        {
                            loads[wc.indexA] = std::min(
                                loads[wc.indexA] + carriedLoad * (1.0f - wc.t),
                                40.0f
                            );
                        }
                        if (pts[wc.indexB].inverseMass > 0.0f)
                        {
                            loads[wc.indexB] = std::min(
                                loads[wc.indexB] + carriedLoad * wc.t,
                                40.0f
                            );
                        }
                    }
                }

                // Propagate tensile load across 3 structural hops so the sheet forms a smooth pouch.
                for (std::size_t sbIdx = 0; sbIdx < softBodies.size(); ++sbIdx)
                {
                    SoftBody* sbTarget = softBodies[sbIdx];
                    if (sbTarget == nullptr)
                    {
                        continue;
                    }
                    auto& pts = sbTarget->getParticles();
                    auto& loads = stepLoads[sbIdx];
                    const auto& dcs = sbTarget->getDistanceConstraints();
                    for (int hop = 0; hop < 3; ++hop)
                    {
                        for (const SoftBodyDistanceConstraint& dc : dcs)
                        {
                            if (dc.indexA < pts.size() && dc.indexB < pts.size())
                            {
                                const float propagated = 0.65f * std::max(
                                    loads[dc.indexA],
                                    loads[dc.indexB]
                                );
                                if (pts[dc.indexA].inverseMass > 0.0f)
                                {
                                    loads[dc.indexA] = std::max(loads[dc.indexA], propagated);
                                }
                                if (pts[dc.indexB].inverseMass > 0.0f)
                                {
                                    loads[dc.indexB] = std::max(loads[dc.indexB], propagated);
                                }
                            }
                        }
                    }

                    for (std::size_t pIdx = 0; pIdx < pts.size(); ++pIdx)
                    {
                        if (pts[pIdx].inverseMass > 0.0f)
                        {
                            pts[pIdx].loadMass = std::max(pts[pIdx].loadMass, loads[pIdx]);
                        }
                    }
                }
            }

            if (!weightContacts.empty())
            {
                const float dtSq = deltaTime * deltaTime;
                const float passScale = 1.0f / static_cast<float>(sbPasses);
                for (const SoftRigidWeightContact& wc : weightContacts)
                {
                    const RigidBody* rb = bodies[wc.bodyIndex];
                    SoftBody* sbTarget = softBodies[wc.softBodyIndex];
                    if (rb == nullptr || sbTarget == nullptr)
                    {
                        continue;
                    }

                    auto& pts = sbTarget->getParticles();
                    const float count =
                        static_cast<float>(std::max(1, weightContactCounts[wc.bodyIndex]));
                    const float share = wc.pressCos / count;
                    const float refNodeMass = std::max(pts[wc.indexA].mass, 0.08f);
                    const float massFactor = std::min(rb->getMass() / refNodeMass, 90.0f);
                    const Vector2 weightDisp =
                        gravity * (dtSq * share * massFactor * 2.0f * passScale);

                    if (wc.indexB == kSingleParticleIndex)
                    {
                        if (pts[wc.indexA].inverseMass > 0.0f)
                        {
                            pts[wc.indexA].position += weightDisp;
                        }
                    }
                    else
                    {
                        if (pts[wc.indexA].inverseMass > 0.0f)
                        {
                            pts[wc.indexA].position += weightDisp * (1.0f - wc.t);
                        }
                        if (pts[wc.indexB].inverseMass > 0.0f)
                        {
                            pts[wc.indexB].position += weightDisp * wc.t;
                        }
                    }
                }
            }
        }

        // Final distance/area stabilization pass + plane floor safety clamp +
        // pinched-node & post-step Verlet velocity clamping so crushed ropes/cloths stay calm.
        const float maxPostStepDisp = 20.0f * deltaTime;
        const float maxPinchedDisp = 7.5f * deltaTime;
        for (std::size_t sbIdx = 0; sbIdx < softBodies.size(); ++sbIdx)
        {
            SoftBody* sb = softBodies[sbIdx];
            if (sb == nullptr)
            {
                continue;
            }
            sb->solveConstraints(3);

            const CollisionFilter& sbFilter = sb->getCollisionFilter();
            auto& particles = sb->getParticles();
            const auto& hitCounts = softRigidHitCounts[sbIdx];
            const auto& normalSums = softRigidNormalSums[sbIdx];

            for (std::size_t pIdx = 0; pIdx < particles.size(); ++pIdx)
            {
                SoftBodyParticle& p = particles[pIdx];
                if (p.inverseMass <= 0.0f)
                {
                    continue;
                }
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
                        p.position += n * (p.radius - sd);
                    }
                }

                const int hits = (pIdx < hitCounts.size()) ? hitCounts[pIdx] : 0;
                const bool pinched = (hits >= 2) &&
                    (hits >= 3 ||
                     normalSums[pIdx].magnitude() < 0.78f * static_cast<float>(hits));

                if (pinched)
                {
                    const Vector2 disp = p.position - p.previousPosition;
                    p.previousPosition = p.position - disp * 0.40f;
                }

                const Vector2 stepDisp = p.position - p.previousPosition;
                const float dispSq = stepDisp.squaredMagnitude();
                const float limit = pinched ? maxPinchedDisp : maxPostStepDisp;
                if (dispSq > limit * limit)
                {
                    p.previousPosition =
                        p.position - stepDisp * (limit / std::sqrt(dispSq));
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
            if (i < touchedSoftBody.size() && touchedSoftBody[i])
            {
                body->resetSleepTimer();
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
            if (i < touchedSoftBody.size() && touchedSoftBody[i])
            {
                islandCanSleep[findRoot(i)] = false;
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
            if (i < touchedSoftBody.size() && touchedSoftBody[i])
            {
                body->resetSleepTimer();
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

    // Queue Voronoi fracture on destructible bodies experiencing severe impacts.
    for (const CollisionEvent& ev : activeCollisionEvents)
    {
        const float imp = std::fabs(ev.normalImpulse);
        if (imp <= 0.0f)
        {
            continue;
        }
        if (ev.bodyA != nullptr &&
            ev.bodyA->isFracturable() &&
            imp >= ev.bodyA->getFractureImpulseThreshold())
        {
            queueFracture(ev.bodyA, ev.contactPoint, ev.normal * -1.0f, imp);
        }
        if (ev.bodyB != nullptr &&
            ev.bodyB->isFracturable() &&
            imp >= ev.bodyB->getFractureImpulseThreshold())
        {
            queueFracture(ev.bodyB, ev.contactPoint, ev.normal, imp);
        }
    }

    updateCutJointRemnants(deltaTime);
    cleanupBrokenStickyWelds(deltaTime);
    processStickyContacts();
    sphFluid.step(deltaTime, gravity, bodies, planes);
    updatePortals(deltaTime);
    updateThermodynamics(deltaTime);
    evaluateTriggerRules(deltaTime);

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
