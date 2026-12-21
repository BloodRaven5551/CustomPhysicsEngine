#pragma once

#include <cstddef>
#include <cstdint>
#include <string>
#include <unordered_map>
#include <vector>

#include "Math/Vector2.h"

class RigidBody;

enum class VFXLayer : int
{
    Exhaust = 0,
    Smoke = 1,
    ShockDiamond = 2,
    Spark = 3,
    Dust = 4,
    Splash = 5
};

struct VFXParticle
{
    Vector2 position;
    Vector2 velocity;
    float radius = 0.08f;
    float growthRate = 0.0f;
    float age = 0.0f;
    float lifetime = 0.5f;
    float gravityScale = 0.0f;
    float drag = 1.0f;
    std::uint8_t r = 255;
    std::uint8_t g = 255;
    std::uint8_t b = 255;
    std::uint8_t a = 255;
    VFXLayer layer = VFXLayer::Spark;
};

struct TrailPoint
{
    Vector2 position;
    float speed = 0.0f;
};

struct BodyMotionTrail
{
    const RigidBody* body = nullptr;
    std::vector<TrailPoint> points;
    float ageSinceUpdate = 0.0f;
};

struct BodyCSVRow
{
    int id = 0;
    float x = 0.0f;
    float y = 0.0f;
    float vx = 0.0f;
    float vy = 0.0f;
    float rotation = 0.0f;
    float angularVelocity = 0.0f;
    float mass = 0.0f;
    float temperature = 20.0f;
    float charge = 0.0f;
};

class VFXSystem
{
public:
    static constexpr std::size_t kMaxParticles = 1400;
    static constexpr std::size_t kMaxTrailPoints = 96;

    VFXSystem();

    void emitExhaustPlume(
        const Vector2& origin,
        const Vector2& exhaustDir,
        float thrustScale = 1.0f,
        bool includeShockDiamond = true
    );

    void emitSparks(
        const Vector2& origin,
        const Vector2& normal,
        int count = 8,
        float speed = 5.5f
    );

    void emitDust(
        const Vector2& origin,
        float radius = 0.6f,
        int count = 10
    );

    void emitSplash(
        const Vector2& origin,
        int count = 8,
        std::uint8_t r = 90,
        std::uint8_t g = 200,
        std::uint8_t b = 255
    );

    void emitBlastFX(const Vector2& center, float blastRadius = 4.0f);
    void emitSteam(const Vector2& origin, int count = 3, float scale = 1.0f);
    void emitFirePuff(const Vector2& origin, int count = 2, float scale = 1.0f);

    void recordTrailPoint(const RigidBody* body, const Vector2& position, float speed);
    void removeTrailForBody(const RigidBody* body);
    void clearTrails();
    void clearParticles();
    void clearAll();

    void update(float deltaTime, const Vector2& gravity);

    const std::vector<VFXParticle>& getParticles() const { return particles; }
    const std::unordered_map<const RigidBody*, BodyMotionTrail>& getTrails() const { return trails; }
    std::size_t getParticleCount() const { return particles.size(); }
    std::size_t getTrailCount() const { return trails.size(); }

    static bool exportBodyStateCSV(
        const std::string& filePath,
        float simTimeSeconds,
        const std::vector<RigidBody*>& bodies,
        std::string* outError = nullptr
    );

private:
    std::vector<VFXParticle> particles;
    std::unordered_map<const RigidBody*, BodyMotionTrail> trails;
    std::uint32_t rngState = 0x1234ABCDU;

    float nextRand01() noexcept;
    float nextRandSigned() noexcept;
    void pushParticle(const VFXParticle& p);
};
