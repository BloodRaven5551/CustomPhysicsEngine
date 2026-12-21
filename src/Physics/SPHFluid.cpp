#include "Physics/SPHFluid.h"

#include <algorithm>
#include <cmath>

#include "Physics/RigidBody.h"

namespace
{
    constexpr float kPi = 3.14159265358979323846f;
    constexpr float kMaxSpeed = 16.0f;
    constexpr float kMaxAccel = 180.0f;

    Vector2 rotateToLocal(const Vector2& v, float angle)
    {
        const float c = std::cos(angle);
        const float s = std::sin(angle);
        return Vector2(v.x * c + v.y * s, -v.x * s + v.y * c);
    }

    Vector2 rotateToWorld(const Vector2& v, float angle)
    {
        const float c = std::cos(angle);
        const float s = std::sin(angle);
        return Vector2(v.x * c - v.y * s, v.x * s + v.y * c);
    }

    struct ParticleContact
    {
        bool hit = false;
        Vector2 point;
        Vector2 normal; // pointing OUT from body toward particle
        float penetration = 0.0f;
    };

    ParticleContact collideParticleBox(
        const Vector2& p,
        float pRadius,
        const Vector2& boxPos,
        float halfW,
        float halfH,
        float rot
    )
    {
        ParticleContact out;
        const Vector2 local = rotateToLocal(p - boxPos, rot);
        const float clampedX = std::clamp(local.x, -halfW, halfW);
        const float clampedY = std::clamp(local.y, -halfH, halfH);
        const Vector2 delta(local.x - clampedX, local.y - clampedY);
        const float distSq = delta.squaredMagnitude();

        if (distSq > pRadius * pRadius)
        {
            return out;
        }

        Vector2 localN(0.0f, -1.0f);
        float pen = 0.0f;
        Vector2 localPt(clampedX, clampedY);

        if (distSq > 1e-8f)
        {
            const float dist = std::sqrt(distSq);
            localN = delta / dist;
            pen = pRadius - dist;
        }
        else
        {
            // Particle center is inside the box — push to nearest face
            const float dx = halfW - std::fabs(local.x);
            const float dy = halfH - std::fabs(local.y);
            if (dx < dy)
            {
                localN = Vector2(local.x >= 0.0f ? 1.0f : -1.0f, 0.0f);
                localPt.x = localN.x * halfW;
                pen = dx + pRadius;
            }
            else
            {
                localN = Vector2(0.0f, local.y >= 0.0f ? 1.0f : -1.0f);
                localPt.y = localN.y * halfH;
                pen = dy + pRadius;
            }
        }

        out.hit = true;
        out.normal = rotateToWorld(localN, rot);
        out.point = boxPos + rotateToWorld(localPt, rot);
        out.penetration = pen;
        return out;
    }

    ParticleContact collideParticleSegment(
        const Vector2& p,
        float pRadius,
        const Vector2& a,
        const Vector2& b
    )
    {
        ParticleContact out;
        const Vector2 ab = b - a;
        const float lenSq = ab.squaredMagnitude();
        float t = 0.0f;
        if (lenSq > 1e-8f)
        {
            t = std::clamp((p - a).dot(ab) / lenSq, 0.0f, 1.0f);
        }
        const Vector2 closest = a + ab * t;
        const Vector2 diff = p - closest;
        const float distSq = diff.squaredMagnitude();
        if (distSq >= pRadius * pRadius)
        {
            return out;
        }

        out.hit = true;
        out.point = closest;
        if (distSq > 1e-8f)
        {
            const float dist = std::sqrt(distSq);
            out.normal = diff / dist;
            out.penetration = pRadius - dist;
        }
        else
        {
            Vector2 segN(-ab.y, ab.x);
            if (segN.squaredMagnitude() > 1e-8f)
            {
                segN = segN.normalized();
            }
            else
            {
                segN = Vector2(0.0f, -1.0f);
            }
            out.normal = segN;
            out.penetration = pRadius;
        }
        return out;
    }

    ParticleContact collideParticlePolygon(
        const Vector2& p,
        float pRadius,
        const Vector2& bodyPos,
        float rot,
        const std::vector<Vector2>& verts
    )
    {
        ParticleContact out;
        const std::size_t n = verts.size();
        if (n < 3)
        {
            return out;
        }

        const Vector2 local = rotateToLocal(p - bodyPos, rot);

        // Signed distance to each edge assuming CCW winding in local coords; handle either winding cleanly
        float signedArea = 0.0f;
        for (std::size_t i = 0; i < n; ++i)
        {
            const Vector2& v0 = verts[i];
            const Vector2& v1 = verts[(i + 1) % n];
            signedArea += v0.cross(v1);
        }
        const float winding = (signedArea >= 0.0f) ? 1.0f : -1.0f;

        bool inside = true;
        float bestInsideDist = 1e9f;
        Vector2 bestInsideNormal(0.0f, -1.0f);
        Vector2 bestInsidePt = local;

        float bestOutsideDistSq = pRadius * pRadius;
        bool foundOutside = false;
        Vector2 bestOutsideNormal(0.0f, -1.0f);
        Vector2 bestOutsidePt = local;

        for (std::size_t i = 0; i < n; ++i)
        {
            const Vector2& v0 = verts[i];
            const Vector2& v1 = verts[(i + 1) % n];
            const Vector2 edge = v1 - v0;
            const float edgeLen = edge.magnitude();
            if (edgeLen <= 1e-6f) continue;

            // Outward normal
            const Vector2 edgeN = Vector2(edge.y, -edge.x) * (winding / edgeLen);
            const float sd = edgeN.dot(local - v0);
            if (sd > 0.0f)
            {
                inside = false;
            }
            const float depth = -sd;
            if (depth < bestInsideDist)
            {
                bestInsideDist = depth;
                bestInsideNormal = edgeN;
                bestInsidePt = local - edgeN * sd;
            }

            const float t = std::clamp((local - v0).dot(edge) / (edgeLen * edgeLen), 0.0f, 1.0f);
            const Vector2 closest = v0 + edge * t;
            const Vector2 diff = local - closest;
            const float dSq = diff.squaredMagnitude();
            if (dSq < bestOutsideDistSq)
            {
                bestOutsideDistSq = dSq;
                foundOutside = true;
                bestOutsidePt = closest;
                bestOutsideNormal = (dSq > 1e-8f) ? (diff / std::sqrt(dSq)) : edgeN;
            }
        }

        if (inside)
        {
            out.hit = true;
            out.normal = rotateToWorld(bestInsideNormal, rot);
            out.point = bodyPos + rotateToWorld(bestInsidePt, rot);
            out.penetration = bestInsideDist + pRadius;
        }
        else if (foundOutside)
        {
            out.hit = true;
            out.normal = rotateToWorld(bestOutsideNormal, rot);
            out.point = bodyPos + rotateToWorld(bestOutsidePt, rot);
            out.penetration = pRadius - std::sqrt(bestOutsideDistSq);
        }
        return out;
    }

    ParticleContact collideParticleBody(const Vector2& p, float pRadius, const RigidBody& body)
    {
        ParticleContact out;
        const Vector2 pos = body.getPosition();
        const float rot = body.getRotation();
        const ColliderType ct = body.getColliderType();

        switch (ct)
        {
            case ColliderType::Circle:
            {
                const float r = body.getCollider().getRadius() + pRadius;
                const Vector2 diff = p - pos;
                const float distSq = diff.squaredMagnitude();
                if (distSq < r * r)
                {
                    const float dist = std::sqrt(distSq);
                    out.hit = true;
                    out.normal = (dist > 1e-6f) ? (diff / dist) : Vector2(0.0f, -1.0f);
                    out.point = pos + out.normal * body.getCollider().getRadius();
                    out.penetration = r - dist;
                }
                break;
            }
            case ColliderType::AABB:
                out = collideParticleBox(
                    p, pRadius, pos,
                    body.getAABBCollider().getHalfWidth(),
                    body.getAABBCollider().getHalfHeight(),
                    0.0f
                );
                break;
            case ColliderType::OBB:
                out = collideParticleBox(
                    p, pRadius, pos,
                    body.getOBBCollider().getHalfWidth(),
                    body.getOBBCollider().getHalfHeight(),
                    rot
                );
                break;
            case ColliderType::Capsule:
            {
                const CapsuleCollider& cap = body.getCapsuleCollider();
                const Vector2 halfAxis = rotateToWorld(Vector2(0.0f, cap.getHalfLength()), rot);
                out = collideParticleSegment(p, pRadius + cap.getRadius(), pos - halfAxis, pos + halfAxis);
                if (out.hit)
                {
                    out.point = out.point + out.normal * cap.getRadius();
                }
                break;
            }
            case ColliderType::Polygon:
                out = collideParticlePolygon(p, pRadius, pos, rot, body.getPolygonCollider().getVertices());
                break;
            case ColliderType::Chain:
            {
                const ChainCollider& chain = body.getChainCollider();
                const auto& verts = chain.getVertices();
                if (verts.size() >= 2)
                {
                    float bestPen = -1.0f;
                    const std::size_t segCount = chain.isLoop() ? verts.size() : (verts.size() - 1);
                    for (std::size_t i = 0; i < segCount; ++i)
                    {
                        const Vector2 a = pos + rotateToWorld(verts[i], rot);
                        const Vector2 b = pos + rotateToWorld(verts[(i + 1) % verts.size()], rot);
                        const ParticleContact segHit = collideParticleSegment(p, pRadius + 0.03f, a, b);
                        if (segHit.hit && segHit.penetration > bestPen)
                        {
                            bestPen = segHit.penetration;
                            out = segHit;
                        }
                    }
                }
                break;
            }
            case ColliderType::Compound:
            {
                const CompoundCollider& comp = body.getCompoundCollider();
                float bestPen = -1.0f;
                for (const CompoundChildShape& sub : comp.getChildren())
                {
                    const Vector2 subPos = pos + rotateToWorld(sub.localPosition, rot);
                    const float subRot = rot + sub.localRotation;
                    ParticleContact subHit;
                    switch (sub.type)
                    {
                        case CompoundChildShape::Type::Circle:
                        {
                            const float r = sub.circle.getRadius() + pRadius;
                            const Vector2 diff = p - subPos;
                            const float distSq = diff.squaredMagnitude();
                            if (distSq < r * r)
                            {
                                const float dist = std::sqrt(distSq);
                                subHit.hit = true;
                                subHit.normal = (dist > 1e-6f) ? (diff / dist) : Vector2(0.0f, -1.0f);
                                subHit.point = subPos + subHit.normal * sub.circle.getRadius();
                                subHit.penetration = r - dist;
                            }
                            break;
                        }
                        case CompoundChildShape::Type::OBB:
                            subHit = collideParticleBox(
                                p, pRadius, subPos,
                                sub.obb.getHalfWidth(), sub.obb.getHalfHeight(), subRot
                            );
                            break;
                        case CompoundChildShape::Type::Polygon:
                            subHit = collideParticlePolygon(p, pRadius, subPos, subRot, sub.polygon.getVertices());
                            break;
                        case CompoundChildShape::Type::Capsule:
                        {
                            const Vector2 halfAxis = rotateToWorld(Vector2(0.0f, sub.capsule.getHalfLength()), subRot);
                            subHit = collideParticleSegment(p, pRadius + sub.capsule.getRadius(), subPos - halfAxis, subPos + halfAxis);
                            if (subHit.hit) subHit.point = subHit.point + subHit.normal * sub.capsule.getRadius();
                            break;
                        }
                    }
                    if (subHit.hit && subHit.penetration > bestPen)
                    {
                        bestPen = subHit.penetration;
                        out = subHit;
                    }
                }
                break;
            }
        }
        return out;
    }
}

SPHFluid::SPHFluid()
{
    cellHead.assign(kHashTableSize, -1);
}

SPHMaterialParams SPHFluid::getMaterialParams(SPHMaterial material)
{
    SPHMaterialParams params;
    switch (material)
    {
        case SPHMaterial::Water:
            params.restDensity = 2.6f;
            params.particleMass = 0.030f;
            params.stiffness = 16.0f;
            params.viscosity = 0.18f;
            params.cohesion = 0.04f;
            params.friction = 0.01f;
            params.restitution = 0.10f;
            params.linearDamping = 0.08f;
            params.granular = false;
            break;
        case SPHMaterial::Oil:
            params.restDensity = 1.85f;
            params.particleMass = 0.019f;
            params.stiffness = 14.0f;
            params.viscosity = 0.44f;
            params.cohesion = 0.07f;
            params.friction = 0.02f;
            params.restitution = 0.06f;
            params.linearDamping = 0.12f;
            params.granular = false;
            break;
        case SPHMaterial::Lava:
            params.restDensity = 4.6f;
            params.particleMass = 0.056f;
            params.stiffness = 22.0f;
            params.viscosity = 4.4f;
            params.cohesion = 0.36f;
            params.friction = 0.28f;
            params.restitution = 0.02f;
            params.linearDamping = 0.55f;
            params.granular = false;
            break;
        case SPHMaterial::Sand:
            params.restDensity = 4.2f;
            params.particleMass = 0.046f;
            params.stiffness = 10.0f;
            params.viscosity = 1.8f;
            params.cohesion = 0.0f;
            params.friction = 0.82f;
            params.restitution = 0.02f;
            params.linearDamping = 0.70f;
            params.granular = true;
            break;
    }
    return params;
}

bool SPHFluid::addParticle(
    const Vector2& position,
    SPHMaterial material,
    const Vector2& initialVelocity
)
{
    if (particles.size() >= maxParticles)
    {
        return false;
    }
    const SPHMaterialParams mp = getMaterialParams(material);
    SPHParticle p;
    p.position = position;
    p.velocity = initialVelocity;
    p.mass = mp.particleMass;
    p.restDensity = mp.restDensity;
    p.density = mp.restDensity;
    p.temperature = (material == SPHMaterial::Lava) ? 1050.0f : 20.0f;
    p.burning = false;
    p.burnTimer = 0.0f;
    p.material = material;
    p.colorVariant = static_cast<std::uint8_t>((emitCounter * 73U + 19U) & 0xFFU);
    ++emitCounter;
    particles.push_back(p);
    return true;
}

std::size_t SPHFluid::emitBlock(
    const Vector2& center,
    int cols,
    int rows,
    float spacing,
    SPHMaterial material,
    const Vector2& initialVelocity
)
{
    const int cCount = std::max(1, cols);
    const int rCount = std::max(1, rows);
    const float sp = std::max(0.08f, spacing);
    const float startX = center.x - 0.5f * static_cast<float>(cCount - 1) * sp;
    const float startY = center.y - 0.5f * static_cast<float>(rCount - 1) * sp;
    std::size_t added = 0;
    for (int r = 0; r < rCount; ++r)
    {
        const float jitterX = (r % 2 == 1) ? (sp * 0.22f) : 0.0f;
        for (int c = 0; c < cCount; ++c)
        {
            const Vector2 pos(startX + c * sp + jitterX, startY + r * sp);
            if (!addParticle(pos, material, initialVelocity))
            {
                return added;
            }
            ++added;
        }
    }
    return added;
}

std::size_t SPHFluid::emitStream(
    const Vector2& origin,
    float radius,
    int count,
    SPHMaterial material,
    const Vector2& initialVelocity
)
{
    const int n = std::max(1, count);
    std::size_t added = 0;
    for (int i = 0; i < n; ++i)
    {
        const float angle = static_cast<float>(emitCounter * 137U % 360U) * (kPi / 180.0f);
        const float frac = static_cast<float>((emitCounter * 29U) % 100U) / 100.0f;
        const Vector2 offset(std::cos(angle) * radius * frac, std::sin(angle) * radius * frac);
        const Vector2 jitterVel(std::cos(angle) * 0.25f, std::sin(angle) * 0.25f);
        if (!addParticle(origin + offset, material, initialVelocity + jitterVel))
        {
            return added;
        }
        ++added;
    }
    return added;
}

void SPHFluid::clear()
{
    particles.clear();
    particleNext.clear();
    reactionEvents.clear();
}

std::vector<SPHReactionEvent> SPHFluid::drainReactionEvents()
{
    std::vector<SPHReactionEvent> out;
    out.swap(reactionEvents);
    return out;
}

void SPHFluid::pushReactionEvent(const Vector2& position, SPHReactionType type, float intensity)
{
    if (reactionEvents.size() < 96)
    {
        reactionEvents.push_back(SPHReactionEvent{ position, type, intensity });
    }
}

void SPHFluid::setMaxParticles(std::size_t cap)
{
    maxParticles = std::clamp<std::size_t>(cap, 16, 4000);
    if (particles.size() > maxParticles)
    {
        particles.resize(maxParticles);
    }
}

int SPHFluid::hashCell(int cx, int cy) const noexcept
{
    const std::uint32_t h =
        (static_cast<std::uint32_t>(cx) * 73856093U) ^
        (static_cast<std::uint32_t>(cy) * 19349663U);
    return static_cast<int>(h & (kHashTableSize - 1));
}

void SPHFluid::rebuildSpatialHash()
{
    std::fill(cellHead.begin(), cellHead.end(), -1);
    const std::size_t n = particles.size();
    particleNext.assign(n, -1);

    const float invH = 1.0f / smoothingRadius;
    for (std::size_t i = 0; i < n; ++i)
    {
        const int cx = static_cast<int>(std::floor(particles[i].position.x * invH));
        const int cy = static_cast<int>(std::floor(particles[i].position.y * invH));
        const int bucket = hashCell(cx, cy);
        particleNext[i] = cellHead[bucket];
        cellHead[bucket] = static_cast<int>(i);
    }
}

void SPHFluid::computeDensityAndPressure()
{
    const float h = smoothingRadius;
    const float h2 = h * h;
    const float h8 = h2 * h2 * h2 * h2;
    const float poly6Coeff = 4.0f / (kPi * h8);
    const float invH = 1.0f / h;

    const std::size_t n = particles.size();
    for (std::size_t i = 0; i < n; ++i)
    {
        SPHParticle& pi = particles[i];
        const SPHMaterialParams mi = getMaterialParams(pi.material);
        float densitySum = pi.mass * poly6Coeff * (h2 * h2 * h2);

        const int cx = static_cast<int>(std::floor(pi.position.x * invH));
        const int cy = static_cast<int>(std::floor(pi.position.y * invH));

        for (int dy = -1; dy <= 1; ++dy)
        {
            for (int dx = -1; dx <= 1; ++dx)
            {
                const int bucket = hashCell(cx + dx, cy + dy);
                for (int j = cellHead[bucket]; j != -1; j = particleNext[j])
                {
                    if (static_cast<std::size_t>(j) == i) continue;
                    const SPHParticle& pj = particles[j];
                    const Vector2 diff = pi.position - pj.position;
                    const float r2 = diff.squaredMagnitude();
                    if (r2 < h2)
                    {
                        const float diff2 = h2 - r2;
                        densitySum += pj.mass * poly6Coeff * (diff2 * diff2 * diff2);
                    }
                }
            }
        }

        pi.density = std::max(mi.restDensity * 0.35f, densitySum);
        // Clamp pressure >= 0 to prevent tensile clumping instability while preserving stratification.
        pi.pressure = std::max(0.0f, mi.stiffness * (pi.density - pi.restDensity));
    }
}

void SPHFluid::computeForces(const Vector2& gravity)
{
    const float h = smoothingRadius;
    const float h2 = h * h;
    const float h5 = h2 * h2 * h;
    const float spikyGradCoeff = -30.0f / (kPi * h5);
    const float viscLapCoeff = 20.0f / (kPi * h5);
    const float invH = 1.0f / h;
    const float minSep = particleRadius * 1.92f;
    const float minSep2 = minSep * minSep;

    const std::size_t n = particles.size();
    for (std::size_t i = 0; i < n; ++i)
    {
        SPHParticle& pi = particles[i];
        const SPHMaterialParams mi = getMaterialParams(pi.material);
        Vector2 fPressure(0.0f, 0.0f);
        Vector2 fVisc(0.0f, 0.0f);
        Vector2 fCohesion(0.0f, 0.0f);

        const int cx = static_cast<int>(std::floor(pi.position.x * invH));
        const int cy = static_cast<int>(std::floor(pi.position.y * invH));

        for (int dy = -1; dy <= 1; ++dy)
        {
            for (int dx = -1; dx <= 1; ++dx)
            {
                const int bucket = hashCell(cx + dx, cy + dy);
                for (int j = cellHead[bucket]; j != -1; j = particleNext[j])
                {
                    if (static_cast<std::size_t>(j) == i) continue;
                    const SPHParticle& pj = particles[j];
                    const Vector2 diff = pi.position - pj.position;
                    const float r2 = diff.squaredMagnitude();
                    if (r2 >= h2 || r2 <= 1e-10f) continue;

                    const float r = std::sqrt(r2);
                    const Vector2 dir = diff / r;
                    const SPHMaterialParams mj = getMaterialParams(pj.material);

                    if (mi.granular && mj.granular)
                    {
                        // Granular sand contact repulsion & Coulomb-style shear friction
                        if (r2 < minSep2)
                        {
                            const float overlap = minSep - r;
                            fPressure += dir * (overlap * 240.0f * pi.mass);
                            const Vector2 relV = pj.velocity - pi.velocity;
                            const float vn = relV.dot(dir);
                            if (vn > 0.0f)
                            {
                                fVisc += dir * (vn * 14.0f * pi.mass);
                            }
                            const Vector2 tangent(-dir.y, dir.x);
                            const float vt = relV.dot(tangent);
                            fVisc += tangent * (vt * mi.friction * 16.0f * pi.mass);
                        }
                        continue;
                    }

                    // Symmetric SPH pressure force (buoyancy arises naturally from density ratios!)
                    const float avgPressure = 0.5f * (pi.pressure + pj.pressure);
                    const float hMinusR = h - r;
                    const float spGrad = spikyGradCoeff * hMinusR * hMinusR;
                    fPressure += dir * (-pj.mass * (avgPressure / std::max(0.1f, pj.density)) * spGrad);

                    // Viscosity velocity diffusion
                    const float viscBlend = 0.5f * (mi.viscosity + mj.viscosity);
                    const float viscLap = viscLapCoeff * hMinusR;
                    fVisc += (pj.velocity - pi.velocity) * (viscBlend * pj.mass * viscLap / std::max(0.1f, pj.density));

                    // Mild cohesion between matching fluid materials
                    if (pi.material == pj.material && mi.cohesion > 0.0f && r > particleRadius * 1.4f)
                    {
                        const float cohWeight = (1.0f - r / h);
                        fCohesion += dir * (-mi.cohesion * cohWeight * pj.mass * 24.0f);
                    }

                    // Hydrophobic immiscibility between Oil and Water for crisp golden-on-clear layering
                    if ((pi.material == SPHMaterial::Oil && pj.material == SPHMaterial::Water) ||
                        (pi.material == SPHMaterial::Water && pj.material == SPHMaterial::Oil))
                    {
                        const float sepWeight = (1.0f - r / h);
                        fPressure += dir * (sepWeight * 65.0f * pi.mass);
                    }

                    // Near-range incompressible cushion preventing particle overlap/stack collapse
                    if (r2 < minSep2)
                    {
                        const float overlap = minSep - r;
                        fPressure += dir * (overlap * 140.0f * pi.mass);
                    }
                }
            }
        }

        // Apply buoyant gravity scaling in multi-phase mixes using material density
        Vector2 gEff = gravity;
        if (pi.material == SPHMaterial::Oil && pi.density > 2.0f)
        {
            // Light oil surrounded by denser water rises cleanly to the surface
            gEff = gravity * (-0.35f);
        }
        Vector2 totalForce = fPressure + fVisc + fCohesion + gEff * pi.mass;
        const float maxF = kMaxAccel * pi.mass;
        const float fSq = totalForce.squaredMagnitude();
        if (fSq > maxF * maxF)
        {
            totalForce = totalForce * (maxF / std::sqrt(fSq));
        }
        pi.force = totalForce;
    }
}

void SPHFluid::resolveBoundaries(
    float dt,
    const std::vector<RigidBody*>& bodies,
    const std::vector<PlaneCollider*>& planes
)
{
    const float pRadius = particleRadius;
    const std::size_t n = particles.size();
    for (std::size_t i = 0; i < n; ++i)
    {
        SPHParticle& p = particles[i];
        const SPHMaterialParams mp = getMaterialParams(p.material);

        // 1. Infinite planes (floors, walls, ramps)
        for (const PlaneCollider* plane : planes)
        {
            if (plane == nullptr) continue;
            const Vector2 normal = plane->getNormal();
            const float dist = normal.dot(p.position) - plane->getDistance();
            if (dist < pRadius)
            {
                p.position += normal * (pRadius - dist);
                const float vn = p.velocity.dot(normal);
                if (vn < 0.0f)
                {
                    p.velocity -= normal * ((1.0f + mp.restitution) * vn);
                }
                const Vector2 tangent(-normal.y, normal.x);
                const float vt = p.velocity.dot(tangent);
                p.velocity -= tangent * (vt * std::min(0.95f, mp.friction * 18.0f * dt + mp.friction * 0.35f));
            }
        }

        // 2. Two-way coupling with RigidBodies (including ChainCollider bowls!)
        for (RigidBody* body : bodies)
        {
            if (body == nullptr || body->isSensor()) continue;
            const float broadR = body->getBoundingRadius() + pRadius + 0.05f;
            if ((p.position - body->getPosition()).squaredMagnitude() > broadR * broadR)
            {
                continue;
            }

            const ParticleContact hit = collideParticleBody(p.position, pRadius, *body);
            if (!hit.hit) continue;

            p.position += hit.normal * hit.penetration;
            const Vector2 bodyVel = body->getVelocityAtWorldPoint(hit.point);
            const Vector2 relVel = p.velocity - bodyVel;
            const float vn = relVel.dot(hit.normal);

            if (vn < 0.0f)
            {
                const float invMP = 1.0f / std::max(0.01f, p.mass);
                const float invMB = body->getInverseMass();
                const float invMassSum = invMP + invMB;
                const float jn = -(1.0f + mp.restitution) * vn / invMassSum;

                p.velocity += hit.normal * (jn * invMP);

                const Vector2 tangent(-hit.normal.y, hit.normal.x);
                const float vt = relVel.dot(tangent);
                float jt = -vt / invMassSum;
                const float maxJt = mp.friction * jn;
                jt = std::clamp(jt, -maxJt, maxJt);
                p.velocity += tangent * (jt * invMP);

                if (body->isDynamic())
                {
                    body->setAwake(true);
                    const Vector2 bodyImpulse = (hit.normal * jn + tangent * jt) * -1.0f;
                    body->applyImpulseAtPoint(bodyImpulse, hit.point);
                }
            }
            else if (body->isDynamic())
            {
                // Gentle hydrostatic pressure push so light objects float/bob cleanly
                const float push = std::min(0.4f, hit.penetration * 8.0f) * p.mass;
                body->applyImpulseAtPoint(hit.normal * (-push), hit.point);
                body->setAwake(true);
            }
        }

        // Keep speeds strictly finite and bounded
        const float spSq = p.velocity.squaredMagnitude();
        if (spSq > kMaxSpeed * kMaxSpeed)
        {
            p.velocity = p.velocity * (kMaxSpeed / std::sqrt(spSq));
        }
    }
}

void SPHFluid::updatePhaseReactions(float dt, const Vector2& /*gravity*/)
{
    if (particles.empty() || dt <= 0.0f)
    {
        return;
    }

    const float h = smoothingRadius * 1.25f;
    const float h2 = h * h;
    const float invH = 1.0f / smoothingRadius;
    const std::size_t n = particles.size();
    std::vector<std::uint8_t> evaporate(n, 0);

    for (std::size_t i = 0; i < n; ++i)
    {
        SPHParticle& pi = particles[i];
        const int cx = static_cast<int>(std::floor(pi.position.x * invH));
        const int cy = static_cast<int>(std::floor(pi.position.y * invH));

        if (pi.material == SPHMaterial::Water)
        {
            int lavaNear = 0;
            int fireOilNear = 0;
            for (int dy = -1; dy <= 1; ++dy)
            {
                for (int dx = -1; dx <= 1; ++dx)
                {
                    const int bucket = hashCell(cx + dx, cy + dy);
                    for (int j = cellHead[bucket]; j != -1; j = particleNext[j])
                    {
                        if (static_cast<std::size_t>(j) == i) continue;
                        SPHParticle& pj = particles[j];
                        if ((pi.position - pj.position).squaredMagnitude() > h2) continue;

                        if (pj.material == SPHMaterial::Lava)
                        {
                            ++lavaNear;
                            pj.temperature = std::max(300.0f, pj.temperature - 140.0f * dt);
                        }
                        else if (pj.material == SPHMaterial::Oil && pj.burning)
                        {
                            ++fireOilNear;
                            pj.burnTimer = std::max(0.0f, pj.burnTimer - 3.6f * dt);
                            pj.temperature = std::max(20.0f, pj.temperature - 220.0f * dt);
                            if (pj.burnTimer <= 0.0f || pj.temperature < 110.0f)
                            {
                                pj.burning = false;
                                pushReactionEvent(pj.position, SPHReactionType::FireDouse, 1.0f);
                            }
                        }
                    }
                }
            }

            if (lavaNear > 0)
            {
                pi.temperature += 520.0f * static_cast<float>(std::min(lavaNear, 3)) * dt;
            }
            else if (fireOilNear > 0)
            {
                pi.temperature += 320.0f * static_cast<float>(std::min(fireOilNear, 3)) * dt;
            }
            else if (pi.temperature > 20.0f)
            {
                pi.temperature = std::max(20.0f, pi.temperature - 45.0f * dt);
            }

            if (pi.temperature >= 100.0f)
            {
                evaporate[i] = 1;
                pushReactionEvent(pi.position, SPHReactionType::Steam, 1.0f);
            }
        }
        else if (pi.material == SPHMaterial::Oil)
        {
            if (!pi.burning)
            {
                bool touchHeat = false;
                for (int dy = -1; dy <= 1 && !touchHeat; ++dy)
                {
                    for (int dx = -1; dx <= 1 && !touchHeat; ++dx)
                    {
                        const int bucket = hashCell(cx + dx, cy + dy);
                        for (int j = cellHead[bucket]; j != -1; j = particleNext[j])
                        {
                            if (static_cast<std::size_t>(j) == i) continue;
                            const SPHParticle& pj = particles[j];
                            if ((pi.position - pj.position).squaredMagnitude() > h2) continue;
                            if (pj.material == SPHMaterial::Lava ||
                                (pj.material == SPHMaterial::Oil && pj.burning))
                            {
                                touchHeat = true;
                                break;
                            }
                        }
                    }
                }
                if (touchHeat)
                {
                    pi.temperature += 420.0f * dt;
                    if (pi.temperature >= 160.0f)
                    {
                        pi.burning = true;
                        pi.burnTimer = 4.2f;
                        pushReactionEvent(pi.position, SPHReactionType::OilIgnition, 1.0f);
                    }
                }
                else if (pi.temperature > 20.0f)
                {
                    pi.temperature = std::max(20.0f, pi.temperature - 35.0f * dt);
                }
            }
            else
            {
                pi.temperature = std::max(pi.temperature, 380.0f);
                pi.burnTimer -= dt;
                if ((emitCounter++ & 7U) == 0U)
                {
                    pushReactionEvent(pi.position, SPHReactionType::OilIgnition, 0.55f);
                }
                if (pi.burnTimer <= 0.0f)
                {
                    evaporate[i] = 1;
                }
            }
        }
        else if (pi.material == SPHMaterial::Lava && pi.temperature < 1050.0f)
        {
            pi.temperature = std::min(1050.0f, pi.temperature + 18.0f * dt);
        }
    }

    // Compact out evaporated water / spent burning oil
    std::size_t writeIdx = 0;
    for (std::size_t readIdx = 0; readIdx < n; ++readIdx)
    {
        if (!evaporate[readIdx])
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

void SPHFluid::step(
    float deltaTime,
    const Vector2& gravity,
    const std::vector<RigidBody*>& bodies,
    const std::vector<PlaneCollider*>& planes
)
{
    if (particles.empty() || deltaTime <= 0.0f)
    {
        return;
    }

    constexpr int kSubsteps = 2;
    const float dt = std::min(deltaTime, 1.0f / 30.0f) / static_cast<float>(kSubsteps);

    for (int s = 0; s < kSubsteps; ++s)
    {
        rebuildSpatialHash();
        computeDensityAndPressure();
        computeForces(gravity);

        const std::size_t n = particles.size();
        for (std::size_t i = 0; i < n; ++i)
        {
            SPHParticle& p = particles[i];
            const SPHMaterialParams mp = getMaterialParams(p.material);
            const Vector2 accel = p.force * (1.0f / std::max(0.01f, p.mass));
            p.velocity += accel * dt;
            p.velocity *= std::max(0.0f, 1.0f - mp.linearDamping * dt);
            const float spSq = p.velocity.squaredMagnitude();
            if (spSq > kMaxSpeed * kMaxSpeed)
            {
                p.velocity = p.velocity * (kMaxSpeed / std::sqrt(spSq));
            }
            p.position += p.velocity * dt;
        }

        resolveBoundaries(dt, bodies, planes);
    }
    rebuildSpatialHash();
    updatePhaseReactions(std::min(deltaTime, 1.0f / 30.0f), gravity);
}
