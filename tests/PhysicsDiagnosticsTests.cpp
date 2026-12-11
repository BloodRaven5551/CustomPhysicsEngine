#include <cassert>
#include <cmath>
#include <iostream>
#include <vector>

#include "Physics/PhysicsDiagnostics.h"
#include "Physics/PhysicsWorld.h"

bool nearlyEqual(float a, float b, float tolerance = 0.001f)
{
    return std::fabs(a - b) < tolerance;
}

void testKineticAndPotentialEnergy()
{
    std::vector<RigidBody> bodies;
    bodies.emplace_back(2.0f, Vector2(0.0f, 4.0f), 0.5f);
    bodies[0].setVelocity(Vector2(3.0f, 4.0f));
    bodies[0].setAngularVelocity(2.0f);

    const Vector2 gravity(0.0f, 9.8f);
    const Vector2 floorRef(0.0f, 10.0f);

    // KE_linear = 0.5 * 2 * (9 + 16) = 25 J
    // I = 0.5 * 2 * 0.25 = 0.25, KE_rot = 0.5 * 0.25 * 4 = 0.5 J
    const float ke = PhysicsDiagnostics::getTotalKineticEnergy(bodies);
    assert(nearlyEqual(ke, 25.5f));

    // Height above floorRef (y = 10) is 6 m -> PE = 2 * 9.8 * 6 = 117.6 J
    const float pe = PhysicsDiagnostics::getTotalPotentialEnergy(
        bodies,
        gravity,
        floorRef
    );
    assert(nearlyEqual(pe, 117.6f));

    const float total = PhysicsDiagnostics::getTotalMechanicalEnergy(
        bodies,
        gravity,
        floorRef
    );
    assert(nearlyEqual(total, 143.1f));
}

void testLinearAndAngularMomentum()
{
    std::vector<RigidBody> bodies;
    bodies.emplace_back(2.0f, Vector2(3.0f, 0.0f), 1.0f);
    bodies[0].setVelocity(Vector2(0.0f, 4.0f));
    bodies[0].setAngularVelocity(5.0f);

    bodies.emplace_back(3.0f, Vector2(-2.0f, 1.0f), 1.0f);
    bodies[1].setVelocity(Vector2(1.0f, -2.0f));
    bodies[1].setAngularVelocity(-2.0f);

    const Vector2 linearMomentum =
        PhysicsDiagnostics::getTotalLinearMomentum(bodies);
    // P = 2*(0, 4) + 3*(1, -2) = (3, 2)
    assert(nearlyEqual(linearMomentum.x, 3.0f));
    assert(nearlyEqual(linearMomentum.y, 2.0f));

    // Body 0: r=(3,0), p=(0,8) -> orbital = 24; I=1, w=5 -> spin = 5 -> 29
    // Body 1: r=(-2,1), p=(3,-6) -> orbital = 12-3 = 9; I=1.5, w=-2 -> spin = -3 -> 6
    const float angularMomentum =
        PhysicsDiagnostics::getTotalAngularMomentum(bodies);
    assert(nearlyEqual(angularMomentum, 35.0f));
}

void testOffCenterCollisionConservesBothMomenta()
{
    PhysicsWorld world;
    world.setGravity(Vector2(0.0f, 0.0f));

    std::vector<RigidBody> bodies;
    bodies.reserve(2);
    // Start just outside contact and use a small step so penetration stays
    // below position-correction slop; impulse solving alone conserves L.
    bodies.emplace_back(2.0f, Vector2(0.0f, 0.0f), 0.5f, 0.4f);
    bodies.emplace_back(1.5f, Vector2(0.91f, 0.44f), 0.5f, 0.4f);

    bodies[0].setVelocity(Vector2(3.0f, 0.0f));
    bodies[1].setVelocity(Vector2(-1.0f, 0.5f));

    world.addBody(&bodies[0]);
    world.addBody(&bodies[1]);

    const Vector2 initialP =
        PhysicsDiagnostics::getTotalLinearMomentum(bodies);
    const float initialL =
        PhysicsDiagnostics::getTotalAngularMomentum(bodies);

    world.update(1.0f / 240.0f);

    const Vector2 finalP =
        PhysicsDiagnostics::getTotalLinearMomentum(bodies);
    const float finalL =
        PhysicsDiagnostics::getTotalAngularMomentum(bodies);

    assert(nearlyEqual(finalP.x, initialP.x));
    assert(nearlyEqual(finalP.y, initialP.y));
    assert(nearlyEqual(finalL, initialL));
}

void testFreeFallConservesMechanicalEnergy()
{
    auto measureEnergyDrift = [](float dt, int steps) -> float
    {
        PhysicsWorld world;
        const Vector2 gravity(0.0f, 9.8f);
        world.setGravity(gravity);

        std::vector<RigidBody> bodies;
        bodies.reserve(1);
        bodies.emplace_back(2.0f, Vector2(0.0f, 2.0f), 0.5f);

        world.addBody(&bodies[0]);

        const Vector2 floorRef(0.0f, 10.0f);
        const float initialEnergy =
            PhysicsDiagnostics::getTotalMechanicalEnergy(
                bodies,
                gravity,
                floorRef
            );

        for (int step = 0; step < steps; ++step)
        {
            world.update(dt);
        }

        const float finalEnergy =
            PhysicsDiagnostics::getTotalMechanicalEnergy(
                bodies,
                gravity,
                floorRef
            );

        return std::fabs(finalEnergy - initialEnergy);
    };

    // Over 0.5 s, Symplectic Euler energy error is O(dt).
    const float coarseDrift = measureEnergyDrift(1.0f / 60.0f, 30);
    const float fineDrift = measureEnergyDrift(1.0f / 600.0f, 300);

    assert(fineDrift < 0.1f);
    assert(fineDrift < coarseDrift * 0.2f);
}

int main()
{
    testKineticAndPotentialEnergy();
    testLinearAndAngularMomentum();
    testOffCenterCollisionConservesBothMomenta();
    testFreeFallConservesMechanicalEnergy();

    std::cout << "All PhysicsDiagnostics tests passed!\n";
    return 0;
}
