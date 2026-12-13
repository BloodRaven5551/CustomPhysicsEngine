#define SDL_MAIN_HANDLED

#include <array>
#include <cmath>
#include <iostream>
#include <vector>
#include <SDL.h>

#include "Physics/PhysicsDiagnostics.h"
#include "Physics/PhysicsWorld.h"

void drawCircle(
    SDL_Renderer* renderer,
    int centerX,
    int centerY,
    int radius
)
{
    for (int y = -radius; y <= radius; y++)
    {
        for (int x = -radius; x <= radius; x++)
        {
            if (x * x + y * y <= radius * radius)
            {
                SDL_RenderDrawPoint(
                    renderer,
                    centerX + x,
                    centerY + y
                );
            }
        }
    }
}

void drawRotatingCircle(
    SDL_Renderer* renderer,
    int centerX,
    int centerY,
    int radius,
    float rotation
)
{
    drawCircle(renderer, centerX, centerY, radius);

    const int markerLength = std::max(radius - 4, 2);
    const int markerX = centerX + static_cast<int>(
        markerLength * std::cos(rotation)
    );
    const int markerY = centerY + static_cast<int>(
        markerLength * std::sin(rotation)
    );

    SDL_SetRenderDrawColor(renderer, 255, 255, 255, 255);
    SDL_RenderDrawLine(
        renderer,
        centerX,
        centerY,
        markerX,
        markerY
    );
}

void drawAABB(
    SDL_Renderer* renderer,
    const RigidBody& body,
    float pixelsPerUnit,
    Uint8 red,
    Uint8 green,
    Uint8 blue
)
{
    const Vector2 pos = body.getPosition();
    const AABBCollider& box = body.getAABBCollider();

    const int x = static_cast<int>(
        (pos.x - box.getHalfWidth()) * pixelsPerUnit
    );
    const int y = static_cast<int>(
        (pos.y - box.getHalfHeight()) * pixelsPerUnit
    );
    const int w = static_cast<int>(box.getWidth() * pixelsPerUnit);
    const int h = static_cast<int>(box.getHeight() * pixelsPerUnit);

    const SDL_Rect rect{ x, y, w, h };

    SDL_SetRenderDrawColor(renderer, red, green, blue, 255);
    SDL_RenderFillRect(renderer, &rect);

    SDL_SetRenderDrawColor(renderer, 230, 235, 245, 255);
    SDL_RenderDrawRect(renderer, &rect);
}

void drawOBB(
    SDL_Renderer* renderer,
    const RigidBody& body,
    float pixelsPerUnit,
    Uint8 red,
    Uint8 green,
    Uint8 blue
)
{
    const auto corners = body.getOBBCollider().getVertices(
        body.getPosition(),
        body.getRotation()
    );

    const SDL_Color fill{ red, green, blue, 255 };
    std::array<SDL_Vertex, 4> verts{};
    std::array<SDL_Point, 5> outline{};

    for (size_t i = 0; i < 4; ++i)
    {
        const float px = corners[i].x * pixelsPerUnit;
        const float py = corners[i].y * pixelsPerUnit;

        verts[i].position = SDL_FPoint{ px, py };
        verts[i].color = fill;
        verts[i].tex_coord = SDL_FPoint{ 0.0f, 0.0f };

        outline[i] = SDL_Point{
            static_cast<int>(px),
            static_cast<int>(py)
        };
    }
    outline[4] = outline[0];

    const int indices[6] = { 0, 1, 2, 0, 2, 3 };
    SDL_RenderGeometry(renderer, nullptr, verts.data(), 4, indices, 6);

    SDL_SetRenderDrawColor(renderer, 230, 235, 245, 255);
    SDL_RenderDrawLines(renderer, outline.data(), 5);
}

void drawPolygon(
    SDL_Renderer* renderer,
    const RigidBody& body,
    float pixelsPerUnit,
    Uint8 red,
    Uint8 green,
    Uint8 blue
)
{
    const std::vector<Vector2> worldVerts =
        body.getPolygonCollider().getWorldVertices(
            body.getPosition(),
            body.getRotation()
        );

    if (worldVerts.size() < 3)
    {
        return;
    }

    const SDL_Color fill{ red, green, blue, 255 };
    std::vector<SDL_Vertex> verts(worldVerts.size());
    std::vector<SDL_Point> outline(worldVerts.size() + 1);
    std::vector<int> indices;
    indices.reserve((worldVerts.size() - 2) * 3);

    for (std::size_t i = 0; i < worldVerts.size(); ++i)
    {
        const float px = worldVerts[i].x * pixelsPerUnit;
        const float py = worldVerts[i].y * pixelsPerUnit;

        verts[i].position = SDL_FPoint{ px, py };
        verts[i].color = fill;
        verts[i].tex_coord = SDL_FPoint{ 0.0f, 0.0f };

        outline[i] = SDL_Point{
            static_cast<int>(px),
            static_cast<int>(py)
        };
    }
    outline[worldVerts.size()] = outline[0];

    for (std::size_t i = 1; i + 1 < worldVerts.size(); ++i)
    {
        indices.push_back(0);
        indices.push_back(static_cast<int>(i));
        indices.push_back(static_cast<int>(i + 1));
    }

    SDL_RenderGeometry(
        renderer,
        nullptr,
        verts.data(),
        static_cast<int>(verts.size()),
        indices.data(),
        static_cast<int>(indices.size())
    );

    SDL_SetRenderDrawColor(renderer, 230, 235, 245, 255);
    SDL_RenderDrawLines(renderer, outline.data(), static_cast<int>(outline.size()));
}

void drawCapsule(
    SDL_Renderer* renderer,
    const RigidBody& body,
    float pixelsPerUnit,
    Uint8 red,
    Uint8 green,
    Uint8 blue
)
{
    const CapsuleCollider& capsule = body.getCapsuleCollider();
    Vector2 endA;
    Vector2 endB;
    capsule.getWorldEndpoints(
        body.getPosition(),
        body.getRotation(),
        endA,
        endB
    );

    const Vector2 axis = CapsuleCollider::getAxis(body.getRotation());
    const Vector2 perp(-axis.y, axis.x);
    const float r = capsule.getRadius();
    const int radiusPx = static_cast<int>(r * pixelsPerUnit);

    SDL_SetRenderDrawColor(renderer, red, green, blue, 255);
    drawCircle(
        renderer,
        static_cast<int>(endA.x * pixelsPerUnit),
        static_cast<int>(endA.y * pixelsPerUnit),
        radiusPx
    );
    drawCircle(
        renderer,
        static_cast<int>(endB.x * pixelsPerUnit),
        static_cast<int>(endB.y * pixelsPerUnit),
        radiusPx
    );

    const std::array<Vector2, 4> corners{
        endA - perp * r,
        endA + perp * r,
        endB + perp * r,
        endB - perp * r
    };

    const SDL_Color fill{ red, green, blue, 255 };
    std::array<SDL_Vertex, 4> verts{};
    for (std::size_t i = 0; i < 4; ++i)
    {
        verts[i].position = SDL_FPoint{
            corners[i].x * pixelsPerUnit,
            corners[i].y * pixelsPerUnit
        };
        verts[i].color = fill;
        verts[i].tex_coord = SDL_FPoint{ 0.0f, 0.0f };
    }
    const int indices[6] = { 0, 1, 2, 0, 2, 3 };
    SDL_RenderGeometry(renderer, nullptr, verts.data(), 4, indices, 6);

    SDL_SetRenderDrawColor(renderer, 230, 235, 245, 255);
    SDL_RenderDrawLine(
        renderer,
        static_cast<int>(corners[0].x * pixelsPerUnit),
        static_cast<int>(corners[0].y * pixelsPerUnit),
        static_cast<int>(corners[3].x * pixelsPerUnit),
        static_cast<int>(corners[3].y * pixelsPerUnit)
    );
    SDL_RenderDrawLine(
        renderer,
        static_cast<int>(corners[1].x * pixelsPerUnit),
        static_cast<int>(corners[1].y * pixelsPerUnit),
        static_cast<int>(corners[2].x * pixelsPerUnit),
        static_cast<int>(corners[2].y * pixelsPerUnit)
    );
}

void drawBody(
    SDL_Renderer* renderer,
    const RigidBody& body,
    float pixelsPerUnit
)
{
    if (body.getColliderType() == ColliderType::AABB)
    {
        if (body.getInverseMass() == 0.0f)
        {
            drawAABB(renderer, body, pixelsPerUnit, 110, 125, 145);
        }
        else
        {
            drawAABB(renderer, body, pixelsPerUnit, 240, 165, 80);
        }
        return;
    }

    if (body.getColliderType() == ColliderType::OBB)
    {
        if (body.getInverseMass() == 0.0f)
        {
            drawOBB(renderer, body, pixelsPerUnit, 110, 125, 145);
        }
        else
        {
            drawOBB(renderer, body, pixelsPerUnit, 90, 210, 140);
        }
        return;
    }

    if (body.getColliderType() == ColliderType::Polygon)
    {
        if (body.getInverseMass() == 0.0f)
        {
            drawPolygon(renderer, body, pixelsPerUnit, 110, 125, 145);
        }
        else
        {
            drawPolygon(renderer, body, pixelsPerUnit, 195, 120, 235);
        }
        return;
    }

    if (body.getColliderType() == ColliderType::Capsule)
    {
        if (body.getInverseMass() == 0.0f)
        {
            drawCapsule(renderer, body, pixelsPerUnit, 110, 125, 145);
        }
        else
        {
            drawCapsule(renderer, body, pixelsPerUnit, 70, 215, 210);
        }
        return;
    }

    const Vector2 pos = body.getPosition();
    const int radiusPx = static_cast<int>(
        body.getCollider().getRadius() * pixelsPerUnit
    );

    SDL_SetRenderDrawColor(renderer, 100, 200, 255, 255);
    drawRotatingCircle(
        renderer,
        static_cast<int>(pos.x * pixelsPerUnit),
        static_cast<int>(pos.y * pixelsPerUnit),
        radiusPx,
        body.getRotation()
    );
}

void printDiagnostics(
    const std::vector<RigidBody>& bodies,
    const PhysicsWorld::StepStats& stats
)
{
    std::cout << "\n========== MIXED CIRCLE + AABB DIAGNOSTICS ==========\n";
    std::cout << "Kinetic Energy: "
              << PhysicsDiagnostics::getTotalKineticEnergy(bodies)
              << " J\n";
    std::cout << "Maximum Linear Speed: "
              << PhysicsDiagnostics::getMaximumLinearSpeed(bodies)
              << " m/s\n";
    std::cout << "Maximum Angular Speed: "
              << PhysicsDiagnostics::getMaximumAngularSpeed(bodies)
              << " rad/s\n";
    std::cout << "Broad-Phase Candidate Pairs: "
              << stats.broadPhasePairCount << "\n";
    std::cout << "Active Contacts: "
              << stats.activeContactCount
              << " (Warm-Started: " << stats.warmStartedContactCount << ")\n";
    std::cout << "Sleeping Dynamic Bodies: "
              << stats.sleepingBodyCount << "\n";
    std::cout << "Max Penetration: "
              << stats.maxPenetration
              << " m (Avg: " << stats.averagePenetration << " m)\n";
    std::cout << "=====================================================\n";
}

int main()
{
    SDL_SetMainReady();

    if (SDL_Init(SDL_INIT_VIDEO) != 0)
    {
        std::cout << SDL_GetError() << std::endl;
        return 1;
    }

    SDL_Window* window = SDL_CreateWindow(
        "Custom Physics Engine - Circle, AABB, OBB, Polygon & Capsule Simulation",
        SDL_WINDOWPOS_CENTERED,
        SDL_WINDOWPOS_CENTERED,
        1000,
        700,
        SDL_WINDOW_SHOWN
    );

    if (window == nullptr)
    {
        std::cout << SDL_GetError() << std::endl;
        SDL_Quit();
        return 1;
    }

    SDL_Renderer* renderer = SDL_CreateRenderer(
        window,
        -1,
        SDL_RENDERER_ACCELERATED
    );

    if (renderer == nullptr)
    {
        std::cout << SDL_GetError() << std::endl;
        SDL_DestroyWindow(window);
        SDL_Quit();
        return 1;
    }

    PhysicsWorld world;
    world.setGravity(Vector2(0.0f, 9.8f));

    PlaneCollider floor(Vector2(0.0f, -1.0f), -12.0f, 0.2f, 0.8f, 0.6f);
    PlaneCollider leftWall(Vector2(1.0f, 0.0f), 1.0f, 0.2f, 0.8f, 0.6f);
    PlaneCollider rightWall(Vector2(-1.0f, 0.0f), -19.0f, 0.2f, 0.8f, 0.6f);

    world.addPlane(&floor);
    world.addPlane(&leftWall);
    world.addPlane(&rightWall);

    std::vector<RigidBody> bodies;
    bodies.reserve(24);

    // Static AABB platform (left) and static tilted OBB ramp (right).
    bodies.emplace_back(
        0.0f,
        Vector2(5.5f, 7.8f),
        AABBCollider(2.4f, 0.35f),
        0.3f
    );
    bodies.emplace_back(
        0.0f,
        Vector2(14.5f, 8.6f),
        OBBCollider(2.8f, 0.3f),
        -0.25f,
        0.3f
    );
    bodies.back().getMaterial().setStaticFriction(0.7f);
    bodies.back().getMaterial().setDynamicFriction(0.5f);

    // Vertical stack of 3 dynamic AABB crates on the left platform.
    const AABBCollider crateShape(0.6f, 0.5f);
    for (int i = 0; i < 3; ++i)
    {
        bodies.emplace_back(
            1.5f,
            Vector2(5.0f, 6.9f - static_cast<float>(i) * 1.1f),
            crateShape,
            0.1f
        );
        bodies.back().getMaterial().setStaticFriction(0.8f);
        bodies.back().getMaterial().setDynamicFriction(0.6f);
    }

    // Sliding AABB crate on the floor.
    bodies.emplace_back(
        2.0f,
        Vector2(11.0f, 11.4f),
        AABBCollider(0.75f, 0.6f),
        0.2f
    );
    bodies.back().setVelocity(Vector2(-3.0f, 0.0f));
    bodies.back().getMaterial().setStaticFriction(0.5f);
    bodies.back().getMaterial().setDynamicFriction(0.3f);

    // Dynamic rotating OBB boxes dropping onto the ramp, floor, and stack.
    const OBBCollider obbBox(0.65f, 0.35f);
    const float obbStartX[] = { 15.2f, 13.6f, 7.2f };
    const float obbStartY[] = { 4.0f, 5.2f, 2.2f };
    const float obbAngles[] = { 0.35f, -0.45f, 0.55f };

    for (int i = 0; i < 3; ++i)
    {
        bodies.emplace_back(
            1.2f,
            Vector2(obbStartX[i], obbStartY[i]),
            obbBox,
            obbAngles[i],
            0.2f
        );
        bodies.back().getMaterial().setStaticFriction(0.7f);
        bodies.back().getMaterial().setDynamicFriction(0.5f);
        bodies.back().setLinearDamping(0.05f);
        bodies.back().setAngularDamping(0.3f);
    }

    // Circles dropping onto platform corners, ramp, crates, and floor.
    const Vector2 circlePositions[] = {
        Vector2(7.6f, 3.8f),
        Vector2(5.7f, 2.0f),
        Vector2(12.2f, 3.0f),
        Vector2(14.8f, 2.5f),
        Vector2(16.4f, 4.8f),
        Vector2(9.2f, 1.5f)
    };

    for (int i = 0; i < 6; ++i)
    {
        bodies.emplace_back(1.0f, circlePositions[i], 0.5f, 0.4f);
        bodies.back().getMaterial().setStaticFriction(0.7f);
        bodies.back().getMaterial().setDynamicFriction(0.5f);
        bodies.back().getMaterial().setRollingResistance(0.02f);
        bodies.back().setLinearDamping(0.05f);
        bodies.back().setAngularDamping(0.2f);
    }

    bodies[9].setVelocity(Vector2(-1.2f, 0.0f));
    bodies[11].setVelocity(Vector2(1.0f, 0.0f));

    // Static convex triangle wedge + dynamic pentagon and hexagon.
    const PolygonCollider wedge({
        Vector2(-1.4f, 0.6f),
        Vector2(1.4f, 0.6f),
        Vector2(-0.4f, -0.5f)
    });
    bodies.emplace_back(0.0f, Vector2(9.2f, 11.633f), wedge, 0.0f, 0.3f);
    bodies.back().getMaterial().setStaticFriction(0.7f);
    bodies.back().getMaterial().setDynamicFriction(0.5f);

    const PolygonCollider pentagon = PolygonCollider::makeRegular(5, 0.55f);
    bodies.emplace_back(1.4f, Vector2(9.8f, 3.5f), pentagon, 0.25f, 0.25f);
    bodies.back().getMaterial().setStaticFriction(0.7f);
    bodies.back().getMaterial().setDynamicFriction(0.5f);
    bodies.back().setLinearDamping(0.05f);
    bodies.back().setAngularDamping(0.25f);

    const PolygonCollider hexagon = PolygonCollider::makeRegular(6, 0.5f);
    bodies.emplace_back(1.3f, Vector2(3.1f, 3.0f), hexagon, 0.1f, 0.25f);
    bodies.back().getMaterial().setStaticFriction(0.7f);
    bodies.back().getMaterial().setDynamicFriction(0.5f);
    bodies.back().setLinearDamping(0.05f);
    bodies.back().setAngularDamping(0.25f);

    // Dynamic capsules dropping onto the ramp and floor.
    const CapsuleCollider capsuleShape(0.32f, 0.55f);
    bodies.emplace_back(1.2f, Vector2(14.0f, 2.2f), capsuleShape, 0.6f, 0.25f);
    bodies.back().getMaterial().setStaticFriction(0.6f);
    bodies.back().getMaterial().setDynamicFriction(0.4f);
    bodies.back().setLinearDamping(0.05f);
    bodies.back().setAngularDamping(0.2f);

    bodies.emplace_back(1.2f, Vector2(4.2f, 1.8f), capsuleShape, 1.5708f, 0.2f);
    bodies.back().getMaterial().setStaticFriction(0.7f);
    bodies.back().getMaterial().setDynamicFriction(0.5f);
    bodies.back().setLinearDamping(0.05f);
    bodies.back().setAngularDamping(0.2f);

    for (RigidBody& body : bodies)
    {
        world.addBody(&body);
    }

    const float pixelsPerUnit = 50.0f;
    Uint64 previousTime = SDL_GetPerformanceCounter();
    float diagnosticTimer = 0.0f;

    bool running = true;
    SDL_Event event;

    while (running)
    {
        while (SDL_PollEvent(&event))
        {
            if (event.type == SDL_QUIT)
            {
                running = false;
            }
        }

        const Uint64 currentTime = SDL_GetPerformanceCounter();
        float deltaTime = static_cast<float>(
            currentTime - previousTime
        ) / SDL_GetPerformanceFrequency();
        previousTime = currentTime;

        if (deltaTime > 0.05f)
        {
            deltaTime = 0.05f;
        }

        world.step(deltaTime);

        diagnosticTimer += deltaTime;
        if (diagnosticTimer >= 1.0f)
        {
            diagnosticTimer = 0.0f;
            printDiagnostics(bodies, world.getLastStepStats());
        }

        SDL_SetRenderDrawColor(renderer, 25, 25, 25, 255);
        SDL_RenderClear(renderer);

        // Draw floor and walls.
        SDL_SetRenderDrawColor(renderer, 160, 160, 160, 255);
        SDL_RenderDrawLine(renderer, 50, 600, 950, 600);
        SDL_RenderDrawLine(renderer, 50, 50, 50, 600);
        SDL_RenderDrawLine(renderer, 950, 50, 950, 600);

        for (const RigidBody& body : bodies)
        {
            drawBody(renderer, body, pixelsPerUnit);
        }

        SDL_RenderPresent(renderer);
        SDL_Delay(1);
    }

    SDL_DestroyRenderer(renderer);
    SDL_DestroyWindow(window);
    SDL_Quit();

    return 0;
}
