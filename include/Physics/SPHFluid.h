#pragma once

#include <cstddef>
#include <cstdint>
#include <vector>

#include "Collision/PlaneCollider.h"
#include "Math/Vector2.h"

class RigidBody;

enum class SPHMaterial : int
{
    Water = 0,
    Oil = 1,
    Lava = 2,
    Sand = 3
};

struct SPHParticle
{
    Vector2 position;
    Vector2 velocity;
    Vector2 force;
    float density = 1000.0f;
    float pressure = 0.0f;
    float mass = 0.08f;
    float restDensity = 1000.0f;
    SPHMaterial material = SPHMaterial::Water;
    std::uint8_t colorVariant = 0;
};

struct SPHMaterialParams
{
    float restDensity = 1000.0f;
    float particleMass = 0.08f;
    float stiffness = 18.0f;
    float viscosity = 0.25f;
    float cohesion = 0.08f;
    float friction = 0.02f;
    float restitution = 0.12f;
    float linearDamping = 0.15f;
    bool granular = false;
};

class SPHFluid
{
public:
    static constexpr std::size_t kMaxParticles = 1200;
    static constexpr std::size_t kHashTableSize = 2048; // power of 2

    SPHFluid();

    static SPHMaterialParams getMaterialParams(SPHMaterial material);

    bool addParticle(
        const Vector2& position,
        SPHMaterial material,
        const Vector2& initialVelocity = Vector2(0.0f, 0.0f)
    );

    std::size_t emitBlock(
        const Vector2& center,
        int cols,
        int rows,
        float spacing,
        SPHMaterial material,
        const Vector2& initialVelocity = Vector2(0.0f, 0.0f)
    );

    std::size_t emitStream(
        const Vector2& origin,
        float radius,
        int count,
        SPHMaterial material,
        const Vector2& initialVelocity = Vector2(0.0f, 0.0f)
    );

    void clear();

    void step(
        float deltaTime,
        const Vector2& gravity,
        const std::vector<RigidBody*>& bodies,
        const std::vector<PlaneCollider*>& planes
    );

    std::size_t size() const { return particles.size(); }
    bool empty() const { return particles.empty(); }
    const std::vector<SPHParticle>& getParticles() const { return particles; }
    std::vector<SPHParticle>& getParticles() { return particles; }

    float getSmoothingRadius() const { return smoothingRadius; }
    float getParticleRadius() const { return particleRadius; }
    void setMaxParticles(std::size_t cap);
    std::size_t getMaxParticles() const { return maxParticles; }

private:
    std::vector<SPHParticle> particles;
    std::vector<int> cellHead;
    std::vector<int> particleNext;

    float smoothingRadius = 0.28f;
    float particleRadius = 0.09f;
    std::size_t maxParticles = kMaxParticles;
    std::uint32_t emitCounter = 0;

    int hashCell(int cx, int cy) const noexcept;
    void rebuildSpatialHash();
    void computeDensityAndPressure();
    void computeForces(const Vector2& gravity);
    void resolveBoundaries(
        float dt,
        const std::vector<RigidBody*>& bodies,
        const std::vector<PlaneCollider*>& planes
    );
};
