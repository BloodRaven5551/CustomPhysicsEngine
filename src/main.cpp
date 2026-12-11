
#define SDL_MAIN_HANDLED

#include <iostream>
#include <cmath>
#include <vector>
#include <SDL.h>

#include "Physics/PhysicsWorld.h"
#include "Physics/PhysicsDiagnostics.h"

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

    int markerLength = radius - 5;

    int markerX = centerX + static_cast<int>(
        markerLength * std::cos(rotation)
    );

    int markerY = centerY + static_cast<int>(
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

void createBallStack(
    PhysicsWorld& world,
    std::vector<RigidBody>& balls,
    float centerX
)
{
    constexpr float radius = 0.6f;
    constexpr float horizontalSpacing = 1.2f;

    const float verticalSpacing = std::sqrt(3.0f) * radius;

    // Bottom row.
    balls.emplace_back(
        1.0f,
        Vector2(centerX - horizontalSpacing, 11.4f),
        radius,
        0.2f
    );

    balls.emplace_back(
        1.0f,
        Vector2(centerX, 11.4f),
        radius,
        0.2f
    );

    balls.emplace_back(
        1.0f,
        Vector2(centerX + horizontalSpacing, 11.4f),
        radius,
        0.2f
    );

    // Middle row.
    balls.emplace_back(
        1.0f,
        Vector2(centerX - radius, 11.4f - verticalSpacing),
        radius,
        0.2f
    );

    balls.emplace_back(
        1.0f,
        Vector2(centerX + radius, 11.4f - verticalSpacing),
        radius,
        0.2f
    );

    // Top row.
    balls.emplace_back(
        1.0f,
        Vector2(centerX, 11.4f - 2.0f * verticalSpacing),
        radius,
        0.2f
    );

    for (RigidBody& ball : balls)
    {
        ball.getMaterial().setStaticFriction(0.8f);
        ball.getMaterial().setDynamicFriction(0.6f);

        ball.setVelocity(Vector2(1.0f, 0.0f));
        ball.setAngularVelocity(0.0f);

        ball.setLinearDamping(0.1f);
        ball.setAngularDamping(0.5f);

        world.addBody(&ball);
    }
}

void drawBallStack(
    SDL_Renderer* renderer,
    const std::vector<RigidBody>& balls,
    float pixelsPerUnit,
    Uint8 red,
    Uint8 green,
    Uint8 blue
)
{
    for (const RigidBody& ball : balls)
    {
        Vector2 position = ball.getPosition();

        SDL_SetRenderDrawColor(
            renderer,
            red,
            green,
            blue,
            255
        );

        drawRotatingCircle(
            renderer,
            static_cast<int>(position.x * pixelsPerUnit),
            static_cast<int>(position.y * pixelsPerUnit),
            30,
            ball.getRotation()
        );
    }
}

void printDiagnostics(
    const char* laneName,
    const std::vector<RigidBody>& balls,
    const PhysicsWorld::StepStats& stats
)
{
    std::cout << "\n" << laneName << ":\n";

    std::cout << "Kinetic Energy: "
              << PhysicsDiagnostics::getTotalKineticEnergy(balls)
              << " J\n";

    std::cout << "Maximum Linear Speed: "
              << PhysicsDiagnostics::getMaximumLinearSpeed(balls)
              << " m/s\n";

    std::cout << "Maximum Angular Speed: "
              << PhysicsDiagnostics::getMaximumAngularSpeed(balls)
              << " rad/s\n";

    std::cout << "Active Contacts: "
              << stats.activeContactCount
              << " (Warm-Started: " << stats.warmStartedContactCount << ")\n";

    std::cout << "Max Penetration: "
              << stats.maxPenetration
              << " m (Avg: " << stats.averagePenetration << " m)\n";

    std::cout << "Individual Angular Velocities:\n";

    for (size_t i = 0; i < balls.size(); i++)
    {
        std::cout << "Ball " << i;

        if (i == 5)
        {
            std::cout << " (TOP)";
        }

        std::cout << ": "
                  << balls[i].getAngularVelocity()
                  << " rad/s\n";
    }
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
        "Custom Physics Engine - Solver Iteration Comparison",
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

    // Create three independent physics worlds.

    PhysicsWorld oneIterationWorld;
    PhysicsWorld fiveIterationWorld;
    PhysicsWorld tenIterationWorld;

    oneIterationWorld.setGravity(Vector2(0.0f, 9.8f));
    fiveIterationWorld.setGravity(Vector2(0.0f, 9.8f));
    tenIterationWorld.setGravity(Vector2(0.0f, 9.8f));

    // Only the solver iteration count differs.

    oneIterationWorld.setSolverIterations(1);
    fiveIterationWorld.setSolverIterations(5);
    tenIterationWorld.setSolverIterations(10);

    // Identical floors.

    PlaneCollider leftFloor(
        Vector2(0.0f, -1.0f), -12.0f,
        0.2f, 0.9f, 0.7f
    );

    PlaneCollider middleFloor(
        Vector2(0.0f, -1.0f), -12.0f,
        0.2f, 0.9f, 0.7f
    );

    PlaneCollider rightFloor(
        Vector2(0.0f, -1.0f), -12.0f,
        0.2f, 0.9f, 0.7f
    );

    // Identical walls.

    PlaneCollider leftWall1(
        Vector2(1.0f, 0.0f), 1.0f,
        0.2f, 0.9f, 0.7f
    );

    PlaneCollider rightWall1(
        Vector2(-1.0f, 0.0f), -7.0f,
        0.2f, 0.9f, 0.7f
    );

    PlaneCollider leftWall2(
        Vector2(1.0f, 0.0f), 7.0f,
        0.2f, 0.9f, 0.7f
    );

    PlaneCollider rightWall2(
        Vector2(-1.0f, 0.0f), -13.0f,
        0.2f, 0.9f, 0.7f
    );

    PlaneCollider leftWall3(
        Vector2(1.0f, 0.0f), 13.0f,
        0.2f, 0.9f, 0.7f
    );

    PlaneCollider rightWall3(
        Vector2(-1.0f, 0.0f), -19.0f,
        0.2f, 0.9f, 0.7f
    );

    // Register planes.

    oneIterationWorld.addPlane(&leftFloor);
    oneIterationWorld.addPlane(&leftWall1);
    oneIterationWorld.addPlane(&rightWall1);

    fiveIterationWorld.addPlane(&middleFloor);
    fiveIterationWorld.addPlane(&leftWall2);
    fiveIterationWorld.addPlane(&rightWall2);

    tenIterationWorld.addPlane(&rightFloor);
    tenIterationWorld.addPlane(&leftWall3);
    tenIterationWorld.addPlane(&rightWall3);

    // Create identical ball pyramids.
    // Reserve memory so registered body pointers remain valid.

    std::vector<RigidBody> oneIterationBalls;
    std::vector<RigidBody> fiveIterationBalls;
    std::vector<RigidBody> tenIterationBalls;

    oneIterationBalls.reserve(6);
    fiveIterationBalls.reserve(6);
    tenIterationBalls.reserve(6);

    createBallStack(
        oneIterationWorld,
        oneIterationBalls,
        4.0f
    );

    createBallStack(
        fiveIterationWorld,
        fiveIterationBalls,
        10.0f
    );

    createBallStack(
        tenIterationWorld,
        tenIterationBalls,
        16.0f
    );

    const float pixelsPerUnit = 50.0f;

    Uint64 previousTime = SDL_GetPerformanceCounter();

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

        Uint64 currentTime = SDL_GetPerformanceCounter();

        float deltaTime = static_cast<float>(
            currentTime - previousTime
        ) / SDL_GetPerformanceFrequency();

        previousTime = currentTime;

        if (deltaTime > 0.05f)
        {
            deltaTime = 0.05f;
        }

        oneIterationWorld.step(deltaTime);
        fiveIterationWorld.step(deltaTime);
        tenIterationWorld.step(deltaTime);

        static float diagnosticTimer = 0.0f;

        diagnosticTimer += deltaTime;

        if (diagnosticTimer >= 1.0f)
        {
            diagnosticTimer = 0.0f;

            std::cout << "\n========== PHYSICS DIAGNOSTICS ==========\n";

            printDiagnostics(
                "1 Iteration",
                oneIterationBalls,
                oneIterationWorld.getLastStepStats()
            );
            printDiagnostics(
                "5 Iterations",
                fiveIterationBalls,
                fiveIterationWorld.getLastStepStats()
            );
            printDiagnostics(
                "10 Iterations",
                tenIterationBalls,
                tenIterationWorld.getLastStepStats()
            );

            std::cout << "\n=========================================\n";
        }

        SDL_SetRenderDrawColor(renderer, 25, 25, 25, 255);
        SDL_RenderClear(renderer);

        // Draw panel separators.

        SDL_SetRenderDrawColor(renderer, 90, 90, 90, 255);

        SDL_RenderDrawLine(renderer, 350, 50, 350, 600);
        SDL_RenderDrawLine(renderer, 650, 50, 650, 600);

        // Draw identical floors.

        SDL_SetRenderDrawColor(renderer, 150, 150, 150, 255);
        SDL_RenderDrawLine(renderer, 50, 600, 350, 600);
        SDL_RenderDrawLine(renderer, 350, 600, 650, 600);
        SDL_RenderDrawLine(renderer, 650, 600, 950, 600);

        // Draw ball pyramids.

        drawBallStack(
            renderer,
            oneIterationBalls,
            pixelsPerUnit,
            255, 100, 100
        );

        drawBallStack(
            renderer,
            fiveIterationBalls,
            pixelsPerUnit,
            100, 200, 255
        );

        drawBallStack(
            renderer,
            tenIterationBalls,
            pixelsPerUnit,
            120, 255, 120
        );

        SDL_RenderPresent(renderer);
        SDL_Delay(1);
    }

    SDL_DestroyRenderer(renderer);
    SDL_DestroyWindow(window);
    SDL_Quit();

    return 0;
}
