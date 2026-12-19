#include "Physics/SoftBody.h"

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace
{
    constexpr float kTwoPi = 6.28318530717958647692f;
}

std::size_t SoftBody::addParticle(
    const Vector2& position,
    float mass,
    float radius
)
{
    if (mass < 0.0f)
    {
        throw std::invalid_argument("SoftBody particle mass cannot be negative");
    }
    if (radius <= 0.0f)
    {
        throw std::invalid_argument("SoftBody particle radius must be positive");
    }

    SoftBodyParticle particle;
    particle.position = position;
    particle.previousPosition = position;
    particle.stepImpulseVelocity = Vector2(0.0f, 0.0f);
    particle.mass = mass;
    particle.inverseMass = mass > 0.0f ? (1.0f / mass) : 0.0f;
    particle.radius = radius;

    particles.push_back(particle);
    return particles.size() - 1;
}

void SoftBody::addDistanceConstraint(
    std::size_t indexA,
    std::size_t indexB,
    float stiffness,
    bool collideEdge
)
{
    if (indexA >= particles.size() || indexB >= particles.size() || indexA == indexB)
    {
        throw std::invalid_argument("Invalid particle indices for SoftBody constraint");
    }

    const float clampedStiffness = std::clamp(stiffness, 0.01f, 1.0f);
    const float rest =
        (particles[indexB].position - particles[indexA].position).magnitude();

    distanceConstraints.push_back(SoftBodyDistanceConstraint{
        indexA,
        indexB,
        rest,
        clampedStiffness,
        collideEdge
    });
}

void SoftBody::enableAreaPreservation(
    const std::vector<std::size_t>& orderedBoundaryIndices,
    float pressureRatio,
    float stiffness
)
{
    if (orderedBoundaryIndices.size() < 3)
    {
        throw std::invalid_argument(
            "Area preservation requires at least 3 boundary particles"
        );
    }

    for (std::size_t idx : orderedBoundaryIndices)
    {
        if (idx >= particles.size())
        {
            throw std::invalid_argument("Boundary index out of range");
        }
    }

    boundaryIndices = orderedBoundaryIndices;
    closedShape = true;
    restArea = computeSignedArea();
    pressure = std::max(pressureRatio, 0.1f);
    areaStiffness = std::clamp(stiffness, 0.0f, 1.0f);
}

void SoftBody::integrateVerlet(const Vector2& gravity, float deltaTime)
{
    if (deltaTime <= 0.0f)
    {
        return;
    }

    const float dtSq = deltaTime * deltaTime;
    const float maxDisplacement = 25.0f * deltaTime;
    for (SoftBodyParticle& particle : particles)
    {
        particle.loadMass *= 0.90f;
        if (particle.loadMass < 1e-3f)
        {
            particle.loadMass = 0.0f;
        }
        if (particle.inverseMass <= 0.0f)
        {
            particle.previousPosition = particle.position;
            particle.stepImpulseVelocity = Vector2(0.0f, 0.0f);
            continue;
        }

        Vector2 displacement =
            (particle.position - particle.previousPosition) * damping;
        const float dispSq = displacement.squaredMagnitude();
        if (dispSq > maxDisplacement * maxDisplacement)
        {
            displacement *= (maxDisplacement / std::sqrt(dispSq));
        }

        particle.previousPosition = particle.position;
        particle.position += displacement + gravity * dtSq;
        particle.stepImpulseVelocity = (particle.position - particle.previousPosition) / deltaTime;
    }
}

void SoftBody::solveConstraints(int iterations)
{
    const int solverPasses = std::max(iterations, 1);

    for (int iter = 0; iter < solverPasses; ++iter)
    {
        for (const SoftBodyDistanceConstraint& constraint : distanceConstraints)
        {
            SoftBodyParticle& a = particles[constraint.indexA];
            SoftBodyParticle& b = particles[constraint.indexB];

            const float invMassA = (a.inverseMass > 0.0f)
                ? (closedShape ? a.inverseMass : (1.0f / (a.mass + a.loadMass)))
                : 0.0f;
            const float invMassB = (b.inverseMass > 0.0f)
                ? (closedShape ? b.inverseMass : (1.0f / (b.mass + b.loadMass)))
                : 0.0f;
            const float invMassSum = invMassA + invMassB;
            if (invMassSum <= 0.0f)
            {
                continue;
            }

            const Vector2 delta = b.position - a.position;
            const float currentLength = delta.magnitude();
            if (currentLength <= 1e-6f)
            {
                continue;
            }

            const float edgeLoadMass = 0.5f * (a.loadMass + b.loadMass);
            const float effectiveStiffness = (!closedShape && currentLength > constraint.restLength && edgeLoadMass > 0.0f)
                ? std::max(
                    constraint.stiffness * 0.025f,
                    constraint.stiffness / (1.0f + 4.5f * edgeLoadMass)
                )
                : constraint.stiffness;
            const float diff = (currentLength - constraint.restLength) / currentLength;
            const Vector2 correction = delta * (effectiveStiffness * diff);

            if (invMassA > 0.0f)
            {
                a.position += correction * (invMassA / invMassSum);
            }
            if (invMassB > 0.0f)
            {
                b.position -= correction * (invMassB / invMassSum);
            }
        }

        if (tearable && !distanceConstraints.empty())
        {
            const std::size_t beforeCount = distanceConstraints.size();
            std::erase_if(
                distanceConstraints,
                [&](const SoftBodyDistanceConstraint& dc)
                {
                    if (dc.indexA >= particles.size() || dc.indexB >= particles.size())
                    {
                        return true;
                    }
                    if (dc.restLength <= 1e-5f)
                    {
                        return false;
                    }
                    const SoftBodyParticle& pa = particles[dc.indexA];
                    const SoftBodyParticle& pb = particles[dc.indexB];
                    const float curLen = (pb.position - pa.position).magnitude();
                    if (maxStretchRatio > 1.0f && curLen > dc.restLength * maxStretchRatio)
                    {
                        return true;
                    }
                    if (tearForce > 0.0f && curLen > dc.restLength)
                    {
                        const float load = 0.5f * (pa.loadMass + pb.loadMass);
                        const float tension = (curLen - dc.restLength) * 140.0f * (1.0f + load);
                        if (tension > tearForce)
                        {
                            return true;
                        }
                    }
                    return false;
                }
            );
            if (distanceConstraints.size() < beforeCount && closedShape)
            {
                closedShape = false;
                areaStiffness = 0.0f;
            }
        }

        if (closedShape && boundaryIndices.size() >= 3 && areaStiffness > 0.0f)
        {
            const std::size_t count = boundaryIndices.size();
            const float currentArea = computeSignedArea();
            const float targetArea = restArea * pressure;
            const float areaError = std::clamp(
                currentArea - targetArea,
                -std::fabs(restArea) * 1.5f,
                std::fabs(restArea) * 1.5f
            );

            std::vector<Vector2> grads(count);
            float denom = 0.0f;

            for (std::size_t i = 0; i < count; ++i)
            {
                const std::size_t prevIdx = boundaryIndices[(i + count - 1) % count];
                const std::size_t currIdx = boundaryIndices[i];
                const std::size_t nextIdx = boundaryIndices[(i + 1) % count];

                const Vector2& pPrev = particles[prevIdx].position;
                const Vector2& pNext = particles[nextIdx].position;

                grads[i] = Vector2(
                    0.5f * (pNext.y - pPrev.y),
                    0.5f * (pPrev.x - pNext.x)
                );

                denom += particles[currIdx].inverseMass * grads[i].squaredMagnitude();
            }

            if (denom > 1e-4f)
            {
                const float lambda = areaStiffness * areaError / denom;
                constexpr float kMaxAreaStep = 0.055f;
                std::vector<Vector2> rawDeltas(count, Vector2(0.0f, 0.0f));
                for (std::size_t i = 0; i < count; ++i)
                {
                    const SoftBodyParticle& p = particles[boundaryIndices[i]];
                    if (p.inverseMass > 0.0f)
                    {
                        Vector2 deltaPos = grads[i] * (p.inverseMass * lambda);
                        const float magSq = deltaPos.squaredMagnitude();
                        if (magSq > kMaxAreaStep * kMaxAreaStep)
                        {
                            deltaPos *= (kMaxAreaStep / std::sqrt(magSq));
                        }
                        rawDeltas[i] = deltaPos;
                    }
                }
                // [0.25, 0.5, 0.25] spatial filter suppresses even-odd checkerboard star jitter
                // while preserving uniform radial pressure expansion (0.25 + 0.5 + 0.25 = 1).
                for (std::size_t i = 0; i < count; ++i)
                {
                    SoftBodyParticle& p = particles[boundaryIndices[i]];
                    if (p.inverseMass > 0.0f)
                    {
                        const std::size_t prev = (i + count - 1) % count;
                        const std::size_t next = (i + 1) % count;
                        const Vector2 smoothDelta =
                            rawDeltas[i] * 0.5f +
                            (rawDeltas[prev] + rawDeltas[next]) * 0.25f;
                        p.position -= smoothDelta;
                    }
                }
            }
        }
    }
}

void SoftBody::pinParticle(std::size_t index, bool pinned)
{
    SoftBodyParticle& p = particles.at(index);
    if (pinned)
    {
        p.inverseMass = 0.0f;
        p.previousPosition = p.position;
    }
    else
    {
        p.inverseMass = p.mass > 0.0f ? (1.0f / p.mass) : 0.0f;
    }
}

void SoftBody::setParticlePosition(std::size_t index, const Vector2& position)
{
    SoftBodyParticle& p = particles.at(index);
    p.position = position;
    p.previousPosition = position;
}

std::vector<SoftBodyParticle>& SoftBody::getParticles() { return particles; }
const std::vector<SoftBodyParticle>& SoftBody::getParticles() const { return particles; }

const std::vector<SoftBodyDistanceConstraint>&
SoftBody::getDistanceConstraints() const
{
    return distanceConstraints;
}

const std::vector<std::size_t>& SoftBody::getBoundaryIndices() const
{
    return boundaryIndices;
}

bool SoftBody::isClosedShape() const { return closedShape; }

float SoftBody::computeSignedArea() const
{
    if (boundaryIndices.size() < 3)
    {
        return 0.0f;
    }

    float twiceArea = 0.0f;
    const std::size_t count = boundaryIndices.size();
    for (std::size_t i = 0; i < count; ++i)
    {
        const Vector2& a = particles[boundaryIndices[i]].position;
        const Vector2& b = particles[boundaryIndices[(i + 1) % count]].position;
        twiceArea += a.cross(b);
    }
    return 0.5f * twiceArea;
}

float SoftBody::getRestArea() const { return restArea; }
float SoftBody::getAreaStiffness() const { return areaStiffness; }

Vector2 SoftBody::getCenterOfMass() const
{
    Vector2 weightedSum(0.0f, 0.0f);
    float totalMass = 0.0f;
    for (const SoftBodyParticle& p : particles)
    {
        weightedSum += p.position * p.mass;
        totalMass += p.mass;
    }
    if (totalMass > 0.0f)
    {
        return weightedSum / totalMass;
    }
    if (!particles.empty())
    {
        Vector2 sum(0.0f, 0.0f);
        for (const SoftBodyParticle& p : particles)
        {
            sum += p.position;
        }
        return sum / static_cast<float>(particles.size());
    }
    return Vector2(0.0f, 0.0f);
}

float SoftBody::getBoundingRadius() const
{
    if (particles.empty())
    {
        return 0.0f;
    }

    const Vector2 center = getCenterOfMass();
    float maxRadius = 0.0f;
    for (const SoftBodyParticle& p : particles)
    {
        maxRadius = std::max(maxRadius, (p.position - center).magnitude() + p.radius);
    }
    return maxRadius;
}

void SoftBody::translate(const Vector2& delta)
{
    for (SoftBodyParticle& p : particles)
    {
        p.position += delta;
        p.previousPosition += delta;
    }
}

void SoftBody::rotateAround(const Vector2& pivot, float deltaAngleRadians)
{
    const float cosA = std::cos(deltaAngleRadians);
    const float sinA = std::sin(deltaAngleRadians);
    auto rotPt = [&pivot, cosA, sinA](const Vector2& pt) -> Vector2
    {
        const Vector2 rel = pt - pivot;
        return Vector2(
            pivot.x + rel.x * cosA - rel.y * sinA,
            pivot.y + rel.x * sinA + rel.y * cosA
        );
    };

    for (SoftBodyParticle& p : particles)
    {
        p.position = rotPt(p.position);
        p.previousPosition = rotPt(p.previousPosition);
    }
}

void SoftBody::scaleAround(const Vector2& pivot, float factor)
{
    if (factor <= 0.0f)
    {
        throw std::invalid_argument("SoftBody::scaleAround requires positive scale factor");
    }

    for (SoftBodyParticle& p : particles)
    {
        p.position = pivot + (p.position - pivot) * factor;
        p.previousPosition = pivot + (p.previousPosition - pivot) * factor;
        p.radius = std::clamp(p.radius * factor, 0.015f, 0.35f);
    }
    for (SoftBodyDistanceConstraint& dc : distanceConstraints)
    {
        dc.restLength *= factor;
    }
    restArea *= (factor * factor);
}

bool SoftBody::containsPoint(const Vector2& point, float tolerance) const
{
    const float tol = std::max(0.0f, tolerance);
    for (const SoftBodyParticle& p : particles)
    {
        const float r = p.radius + tol;
        if ((point - p.position).squaredMagnitude() <= r * r)
        {
            return true;
        }
    }

    for (const SoftBodyDistanceConstraint& dc : distanceConstraints)
    {
        if (dc.indexA >= particles.size() || dc.indexB >= particles.size())
        {
            continue;
        }
        const Vector2& a = particles[dc.indexA].position;
        const Vector2& b = particles[dc.indexB].position;
        const Vector2 ab = b - a;
        const float lenSq = ab.squaredMagnitude();
        const float t = (lenSq > 1e-8f)
            ? std::clamp((point - a).dot(ab) / lenSq, 0.0f, 1.0f)
            : 0.0f;
        const Vector2 closest = a + ab * t;
        const float edgeR = std::max(particles[dc.indexA].radius, particles[dc.indexB].radius) + tol;
        if ((point - closest).squaredMagnitude() <= edgeR * edgeR)
        {
            return true;
        }
    }

    if (closedShape && boundaryIndices.size() >= 3)
    {
        bool inside = false;
        const std::size_t n = boundaryIndices.size();
        for (std::size_t i = 0, j = n - 1; i < n; j = i++)
        {
            const Vector2& vi = particles[boundaryIndices[i]].position;
            const Vector2& vj = particles[boundaryIndices[j]].position;
            const bool crossesY = (vi.y > point.y) != (vj.y > point.y);
            if (crossesY)
            {
                const float xIntersect = vj.x + (point.y - vj.y) * (vi.x - vj.x) / (vi.y - vj.y);
                if (point.x < xIntersect)
                {
                    inside = !inside;
                }
            }
        }
        if (inside)
        {
            return true;
        }
    }

    return false;
}

void SoftBody::setPressure(float newPressure)
{
    pressure = std::max(newPressure, 0.1f);
}
float SoftBody::getPressure() const { return pressure; }

void SoftBody::setDamping(float newDamping)
{
    damping = std::clamp(newDamping, 0.0f, 1.0f);
}
float SoftBody::getDamping() const { return damping; }

void SoftBody::setFriction(float newFriction)
{
    friction = std::clamp(newFriction, 0.0f, 1.0f);
}
float SoftBody::getFriction() const { return friction; }

void SoftBody::setRestitution(float newRestitution)
{
    restitution = std::clamp(newRestitution, 0.0f, 1.0f);
}
float SoftBody::getRestitution() const { return restitution; }

const CollisionFilter& SoftBody::getCollisionFilter() const { return filter; }
void SoftBody::setCollisionFilter(const CollisionFilter& newFilter) { filter = newFilter; }

bool SoftBody::isTearable() const { return tearable; }
void SoftBody::setTearable(bool enabled) { tearable = enabled; }

float SoftBody::getMaxStretchRatio() const { return maxStretchRatio; }
void SoftBody::setMaxStretchRatio(float ratio)
{
    maxStretchRatio = (ratio <= 0.0f) ? 0.0f : std::max(1.1f, ratio);
}

float SoftBody::getTearForce() const { return tearForce; }
void SoftBody::setTearForce(float force) { tearForce = std::max(0.0f, force); }

std::size_t SoftBody::sliceWithSegment(const Vector2& segA, const Vector2& segB)
{
    const Vector2 ab = segB - segA;
    if (ab.squaredMagnitude() <= 1e-8f || distanceConstraints.empty())
    {
        return 0;
    }

    auto segmentsIntersect2D = [](
        const Vector2& p1,
        const Vector2& p2,
        const Vector2& q1,
        const Vector2& q2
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
            return std::max(0.0f, std::min(t0, t1)) <= std::min(1.0f, std::max(t0, t1));
        }
        const float t = qp.cross(s) / denom;
        const float u = qp.cross(r) / denom;
        return t >= 0.0f && t <= 1.0f && u >= 0.0f && u <= 1.0f;
    };

    const Vector2 cutPerp = Vector2(-ab.y, ab.x).normalized();
    std::size_t cuts = 0;

    std::erase_if(
        distanceConstraints,
        [&](const SoftBodyDistanceConstraint& dc)
        {
            if (dc.indexA >= particles.size() || dc.indexB >= particles.size())
            {
                return true;
            }
            SoftBodyParticle& pa = particles[dc.indexA];
            SoftBodyParticle& pb = particles[dc.indexB];
            if (segmentsIntersect2D(pa.position, pb.position, segA, segB))
            {
                ++cuts;
                const float sideA = ((pa.position - segA).dot(cutPerp) >= 0.0f) ? 1.0f : -1.0f;
                if (pa.inverseMass > 0.0f) pa.position += cutPerp * (0.015f * sideA);
                if (pb.inverseMass > 0.0f) pb.position -= cutPerp * (0.015f * sideA);
                return true;
            }
            return false;
        }
    );

    if (cuts > 0 && closedShape)
    {
        closedShape = false;
        areaStiffness = 0.0f;
    }
    return cuts;
}

SoftBody SoftBody::makeRope(
    const Vector2& start,
    const Vector2& end,
    int segments,
    float totalMass,
    bool pinStart,
    bool pinEnd,
    float particleRadius,
    float stiffness
)
{
    if (segments < 1 || totalMass <= 0.0f)
    {
        throw std::invalid_argument("SoftBody::makeRope invalid arguments");
    }

    SoftBody rope;
    const int nodeCount = segments + 1;
    const float nodeMass = totalMass / static_cast<float>(nodeCount);

    for (int i = 0; i < nodeCount; ++i)
    {
        const float t = static_cast<float>(i) / static_cast<float>(segments);
        const Vector2 pos = start + (end - start) * t;
        const bool isPinned = (pinStart && i == 0) || (pinEnd && i == segments);
        const std::size_t idx = rope.addParticle(pos, nodeMass, particleRadius);
        if (isPinned)
        {
            rope.pinParticle(idx, true);
        }
    }

    for (int i = 0; i < segments; ++i)
    {
        rope.addDistanceConstraint(
            static_cast<std::size_t>(i),
            static_cast<std::size_t>(i + 1),
            stiffness
        );
    }

    return rope;
}

SoftBody SoftBody::makeClothGrid(
    const Vector2& topLeft,
    int rows,
    int cols,
    float spacingX,
    float spacingY,
    float totalMass,
    bool pinTopCorners,
    float particleRadius,
    float stiffness
)
{
    if (rows < 2 || cols < 2 || spacingX <= 0.0f || spacingY <= 0.0f || totalMass <= 0.0f)
    {
        throw std::invalid_argument("SoftBody::makeClothGrid invalid arguments");
    }

    SoftBody cloth;
    const float nodeMass = totalMass / static_cast<float>(rows * cols);

    auto idxAt = [cols](int r, int c) -> std::size_t
    {
        return static_cast<std::size_t>(r * cols + c);
    };

    for (int r = 0; r < rows; ++r)
    {
        for (int c = 0; c < cols; ++c)
        {
            const Vector2 pos(
                topLeft.x + static_cast<float>(c) * spacingX,
                topLeft.y + static_cast<float>(r) * spacingY
            );
            const std::size_t idx = cloth.addParticle(pos, nodeMass, particleRadius);
            if (pinTopCorners && r == 0 && (c == 0 || c == cols - 1))
            {
                cloth.pinParticle(idx, true);
            }
        }
    }

    // Structural links
    for (int r = 0; r < rows; ++r)
    {
        for (int c = 0; c < cols; ++c)
        {
            if (c + 1 < cols)
            {
                cloth.addDistanceConstraint(idxAt(r, c), idxAt(r, c + 1), stiffness);
            }
            if (r + 1 < rows)
            {
                cloth.addDistanceConstraint(idxAt(r, c), idxAt(r + 1, c), stiffness);
            }
            // Shear links provide angular stiffness without solid edge collision.
            if (r + 1 < rows && c + 1 < cols)
            {
                cloth.addDistanceConstraint(
                    idxAt(r, c),
                    idxAt(r + 1, c + 1),
                    stiffness * 0.7f,
                    false
                );
                cloth.addDistanceConstraint(
                    idxAt(r, c + 1),
                    idxAt(r + 1, c),
                    stiffness * 0.7f,
                    false
                );
            }
        }
    }

    return cloth;
}

SoftBody SoftBody::makeSquishyRing(
    const Vector2& center,
    float radius,
    int segments,
    float totalMass,
    float pressureRatio,
    float perimeterStiffness,
    float areaStiff,
    float particleRadius
)
{
    if (segments < 6 || radius <= 0.0f || totalMass <= 0.0f)
    {
        throw std::invalid_argument("SoftBody::makeSquishyRing invalid arguments");
    }

    SoftBody blob;
    const float nodeMass = totalMass / static_cast<float>(segments);
    std::vector<std::size_t> ring;
    ring.reserve(static_cast<std::size_t>(segments));

    for (int i = 0; i < segments; ++i)
    {
        const float angle = kTwoPi * static_cast<float>(i) / static_cast<float>(segments);
        const Vector2 pos(
            center.x + radius * std::cos(angle),
            center.y + radius * std::sin(angle)
        );
        ring.push_back(blob.addParticle(pos, nodeMass, particleRadius));
    }

    for (int i = 0; i < segments; ++i)
    {
        const std::size_t a = static_cast<std::size_t>(i);
        const std::size_t b = static_cast<std::size_t>((i + 1) % segments);
        blob.addDistanceConstraint(a, b, perimeterStiffness, true);

        // 2-hop bending stabilization
        const std::size_t c = static_cast<std::size_t>((i + 2) % segments);
        blob.addDistanceConstraint(a, c, perimeterStiffness * 0.78f, false);
    }

    // Soft cross-spokes prevent ring inversion under heavy impacts while letting it squish
    if (segments >= 8)
    {
        const int half = segments / 2;
        for (int i = 0; i < half; ++i)
        {
            blob.addDistanceConstraint(
                static_cast<std::size_t>(i),
                static_cast<std::size_t>(i + half),
                perimeterStiffness * 0.2f,
                false
            );
        }
    }

    blob.enableAreaPreservation(ring, pressureRatio, areaStiff);
    return blob;
}
