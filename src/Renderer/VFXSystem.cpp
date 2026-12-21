#include "Renderer/VFXSystem.h"

#include <algorithm>
#include <cmath>
#include <fstream>
#include <iomanip>

#include "Physics/RigidBody.h"

VFXSystem::VFXSystem()
{
    particles.reserve(kMaxParticles);
}

float VFXSystem::nextRand01() noexcept
{
    // Fast deterministic xorshift32 PRNG
    std::uint32_t x = rngState;
    x ^= x << 13;
    x ^= x >> 17;
    x ^= x << 5;
    rngState = x;
    return static_cast<float>(x & 0x00FFFFFFU) / static_cast<float>(0x01000000U);
}

float VFXSystem::nextRandSigned() noexcept
{
    return nextRand01() * 2.0f - 1.0f;
}

void VFXSystem::pushParticle(const VFXParticle& p)
{
    if (particles.size() >= kMaxParticles)
    {
        return;
    }
    particles.push_back(p);
}

void VFXSystem::emitExhaustPlume(
    const Vector2& origin,
    const Vector2& exhaustDir,
    float thrustScale,
    bool includeShockDiamond
)
{
    const float len = exhaustDir.magnitude();
    if (len <= 1e-5f)
    {
        return;
    }
    const Vector2 dir = exhaustDir / len;
    const Vector2 perp(-dir.y, dir.x);
    const float scale = std::clamp(thrustScale, 0.35f, 3.0f);

    // 1. Hot core flame particle
    VFXParticle flame;
    flame.position = origin + perp * (nextRandSigned() * 0.08f);
    flame.velocity = dir * (5.5f + 3.0f * nextRand01()) * scale + perp * (nextRandSigned() * 0.85f);
    flame.radius = 0.09f + 0.06f * nextRand01();
    flame.growthRate = 0.14f;
    flame.lifetime = 0.18f + 0.14f * nextRand01();
    flame.gravityScale = 0.0f;
    flame.drag = 2.2f;
    flame.r = 255;
    flame.g = static_cast<std::uint8_t>(140 + 85 * nextRand01());
    flame.b = static_cast<std::uint8_t>(35 + 65 * nextRand01());
    flame.a = 235;
    flame.layer = VFXLayer::Exhaust;
    pushParticle(flame);

    // 2. Expanding smoke puff
    if (nextRand01() < 0.65f)
    {
        VFXParticle smoke;
        smoke.position = origin + dir * 0.18f + perp * (nextRandSigned() * 0.12f);
        smoke.velocity = dir * (2.6f + 1.4f * nextRand01()) * scale + perp * (nextRandSigned() * 1.1f);
        smoke.radius = 0.12f + 0.06f * nextRand01();
        smoke.growthRate = 0.48f;
        smoke.lifetime = 0.55f + 0.35f * nextRand01();
        smoke.gravityScale = -0.05f;
        smoke.drag = 2.8f;
        smoke.r = 185;
        smoke.g = 185;
        smoke.b = 195;
        smoke.a = 125;
        smoke.layer = VFXLayer::Smoke;
        pushParticle(smoke);
    }

    // 3. Mach shock diamond node
    if (includeShockDiamond && nextRand01() < 0.35f)
    {
        VFXParticle diamond;
        diamond.position = origin + dir * (0.28f + 0.15f * nextRand01());
        diamond.velocity = dir * (7.5f * scale);
        diamond.radius = 0.075f;
        diamond.growthRate = -0.10f;
        diamond.lifetime = 0.12f;
        diamond.gravityScale = 0.0f;
        diamond.drag = 1.0f;
        diamond.r = 225;
        diamond.g = 248;
        diamond.b = 255;
        diamond.a = 245;
        diamond.layer = VFXLayer::ShockDiamond;
        pushParticle(diamond);
    }
}

void VFXSystem::emitSparks(
    const Vector2& origin,
    const Vector2& normal,
    int count,
    float speed
)
{
    const Vector2 n = (normal.squaredMagnitude() > 1e-6f) ? normal.normalized() : Vector2(0.0f, -1.0f);
    const Vector2 t(-n.y, n.x);
    const int nCount = std::clamp(count, 1, 48);

    for (int i = 0; i < nCount; ++i)
    {
        VFXParticle sp;
        sp.position = origin;
        const float fwd = (0.35f + 0.85f * nextRand01()) * speed;
        const float side = nextRandSigned() * speed * 0.75f;
        sp.velocity = n * fwd + t * side;
        sp.radius = 0.04f + 0.025f * nextRand01();
        sp.growthRate = -0.04f;
        sp.lifetime = 0.25f + 0.28f * nextRand01();
        sp.gravityScale = 0.85f;
        sp.drag = 1.4f;
        sp.r = 255;
        sp.g = static_cast<std::uint8_t>(165 + 85 * nextRand01());
        sp.b = static_cast<std::uint8_t>(75 + 115 * nextRand01());
        sp.a = 255;
        sp.layer = VFXLayer::Spark;
        pushParticle(sp);
    }
}

void VFXSystem::emitDust(
    const Vector2& origin,
    float radius,
    int count
)
{
    const int nCount = std::clamp(count, 1, 40);
    for (int i = 0; i < nCount; ++i)
    {
        const float ang = nextRand01() * 6.2831853f;
        const float r = nextRand01() * std::max(0.1f, radius);
        VFXParticle dust;
        dust.position = origin + Vector2(std::cos(ang), std::sin(ang)) * r;
        dust.velocity = Vector2(std::cos(ang), std::sin(ang)) * (0.8f + 1.8f * nextRand01());
        dust.radius = 0.14f + 0.12f * nextRand01();
        dust.growthRate = 0.36f;
        dust.lifetime = 0.55f + 0.45f * nextRand01();
        dust.gravityScale = -0.04f;
        dust.drag = 2.6f;
        dust.r = 195;
        dust.g = 186;
        dust.b = 172;
        dust.a = 145;
        dust.layer = VFXLayer::Dust;
        pushParticle(dust);
    }
}

void VFXSystem::emitSplash(
    const Vector2& origin,
    int count,
    std::uint8_t r,
    std::uint8_t g,
    std::uint8_t b
)
{
    const int nCount = std::clamp(count, 1, 32);
    for (int i = 0; i < nCount; ++i)
    {
        VFXParticle drop;
        drop.position = origin;
        drop.velocity = Vector2(nextRandSigned() * 3.8f, -(2.0f + 3.2f * nextRand01()));
        drop.radius = 0.055f + 0.03f * nextRand01();
        drop.growthRate = -0.02f;
        drop.lifetime = 0.35f + 0.25f * nextRand01();
        drop.gravityScale = 1.0f;
        drop.drag = 0.8f;
        drop.r = r;
        drop.g = g;
        drop.b = b;
        drop.a = 225;
        drop.layer = VFXLayer::Splash;
        pushParticle(drop);
    }
}

void VFXSystem::emitBlastFX(const Vector2& center, float blastRadius)
{
    emitSparks(center, Vector2(0.0f, -1.0f), 20, std::clamp(blastRadius * 1.9f, 5.0f, 12.0f));
    emitDust(center, std::min(1.8f, blastRadius * 0.4f), 14);
}

void VFXSystem::emitSteam(const Vector2& origin, int count, float scale)
{
    const int nCount = std::clamp(count, 1, 16);
    const float sc = std::clamp(scale, 0.4f, 2.5f);
    for (int i = 0; i < nCount; ++i)
    {
        VFXParticle puff;
        puff.position = origin + Vector2(nextRandSigned() * 0.14f, -0.06f);
        puff.velocity = Vector2(nextRandSigned() * 0.85f, -(1.6f + 1.8f * nextRand01()) * sc);
        puff.radius = (0.10f + 0.08f * nextRand01()) * sc;
        puff.growthRate = 0.46f * sc;
        puff.lifetime = 0.75f + 0.65f * nextRand01();
        puff.gravityScale = -0.18f;
        puff.drag = 1.8f;
        puff.r = 238;
        puff.g = 244;
        puff.b = 250;
        puff.a = 155;
        puff.layer = VFXLayer::Smoke;
        pushParticle(puff);
    }
}

void VFXSystem::emitFirePuff(const Vector2& origin, int count, float scale)
{
    const int nCount = std::clamp(count, 1, 12);
    const float sc = std::clamp(scale, 0.4f, 2.5f);
    for (int i = 0; i < nCount; ++i)
    {
        VFXParticle flame;
        flame.position = origin + Vector2(nextRandSigned() * 0.09f, -0.04f);
        flame.velocity = Vector2(nextRandSigned() * 0.65f, -(1.4f + 1.6f * nextRand01()) * sc);
        flame.radius = (0.065f + 0.05f * nextRand01()) * sc;
        flame.growthRate = 0.08f;
        flame.lifetime = 0.22f + 0.22f * nextRand01();
        flame.gravityScale = -0.12f;
        flame.drag = 2.0f;
        flame.r = 255;
        flame.g = static_cast<std::uint8_t>(115 + 115 * nextRand01());
        flame.b = static_cast<std::uint8_t>(22 + 45 * nextRand01());
        flame.a = 225;
        flame.layer = VFXLayer::Exhaust;
        pushParticle(flame);
    }
}

void VFXSystem::recordTrailPoint(const RigidBody* body, const Vector2& position, float speed)
{
    if (body == nullptr)
    {
        return;
    }

    BodyMotionTrail& trail = trails[body];
    trail.body = body;
    trail.ageSinceUpdate = 0.0f;

    if (!trail.points.empty())
    {
        const Vector2 delta = position - trail.points.back().position;
        if (delta.squaredMagnitude() < 0.045f * 0.045f)
        {
            return;
        }
    }

    trail.points.push_back(TrailPoint{ position, speed });
    if (trail.points.size() > kMaxTrailPoints)
    {
        trail.points.erase(trail.points.begin());
    }
}

void VFXSystem::removeTrailForBody(const RigidBody* body)
{
    trails.erase(body);
}

void VFXSystem::clearTrails()
{
    trails.clear();
}

void VFXSystem::clearParticles()
{
    particles.clear();
}

void VFXSystem::clearAll()
{
    particles.clear();
    trails.clear();
}

void VFXSystem::update(float deltaTime, const Vector2& gravity)
{
    if (deltaTime <= 0.0f)
    {
        return;
    }

    for (VFXParticle& p : particles)
    {
        p.age += deltaTime;
        p.velocity += gravity * (p.gravityScale * deltaTime);
        p.velocity *= std::max(0.0f, 1.0f - p.drag * deltaTime);
        p.position += p.velocity * deltaTime;
        p.radius = std::max(0.01f, p.radius + p.growthRate * deltaTime);
    }

    std::erase_if(
        particles,
        [](const VFXParticle& p) { return p.age >= p.lifetime; }
    );

    for (auto it = trails.begin(); it != trails.end();)
    {
        it->second.ageSinceUpdate += deltaTime;
        if (it->second.ageSinceUpdate > 4.0f)
        {
            it = trails.erase(it);
        }
        else
        {
            ++it;
        }
    }
}

bool VFXSystem::exportBodyStateCSV(
    const std::string& filePath,
    float simTimeSeconds,
    const std::vector<RigidBody*>& bodies,
    std::string* outError
)
{
    std::ofstream file(filePath, std::ios::trunc);
    if (!file.is_open())
    {
        if (outError != nullptr)
        {
            *outError = "Could not open CSV file for writing: " + filePath;
        }
        return false;
    }

    file << "time_s,body_index,x,y,vx,vy,speed,rotation_rad,omega_rad_s,mass,temperature_c,charge_c\n";
    file << std::fixed << std::setprecision(4);

    for (std::size_t i = 0; i < bodies.size(); ++i)
    {
        const RigidBody* b = bodies[i];
        if (b == nullptr) continue;
        const Vector2 pos = b->getPosition();
        const Vector2 vel = b->getVelocity();
        file << simTimeSeconds << ","
             << i << ","
             << pos.x << "," << pos.y << ","
             << vel.x << "," << vel.y << ","
             << vel.magnitude() << ","
             << b->getRotation() << ","
             << b->getAngularVelocity() << ","
             << b->getMass() << ","
             << b->getTemperature() << ","
             << b->getElectricCharge() << "\n";
    }

    if (!file.good())
    {
        if (outError != nullptr)
        {
            *outError = "Failed while writing CSV file: " + filePath;
        }
        return false;
    }
    return true;
}
