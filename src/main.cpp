
#define SDL_MAIN_HANDLED

#include <iostream>
#include <SDL.h>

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

int main()
{
    SDL_SetMainReady();

    if (SDL_Init(SDL_INIT_VIDEO) != 0)
    {
        std::cout << "SDL Initialization Failed: "
                  << SDL_GetError() << std::endl;
        return 1;
    }

    SDL_Window* window = SDL_CreateWindow(
        "Custom Physics Engine - Collision Demo",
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

    // Create physics world
    PhysicsWorld world;

    // Disable gravity for this collision demonstration
    world.setGravity(Vector2(0.0f, 0.0f));

    // Create two rigid bodies
    RigidBody ballA(
        1.0f,
        Vector2(5.0f, 7.0f),
        0.6f
    );

    RigidBody ballB(
        1.0f,
        Vector2(15.0f, 7.0f),
        0.6f
    );

    // Give them opposite velocities
    ballA.setVelocity(Vector2(3.0f, 0.0f));
    ballB.setVelocity(Vector2(-6.0f, 0.0f));

    // Add bodies to physics world
    world.addBody(&ballA);
    world.addBody(&ballB);

    const float pixelsPerUnit = 50.0f;

    Uint64 previousTime = SDL_GetPerformanceCounter();

    bool running = true;
    SDL_Event event;

    // Main loop
    while (running)
    {
        // Handle events
        while (SDL_PollEvent(&event))
        {
            if (event.type == SDL_QUIT)
            {
                running = false;
            }
        }

        // Calculate delta time
        Uint64 currentTime = SDL_GetPerformanceCounter();

        float deltaTime = static_cast<float>(
            currentTime - previousTime
        ) / SDL_GetPerformanceFrequency();

        previousTime = currentTime;

        if (deltaTime > 0.05f)
        {
            deltaTime = 0.05f;
        }

        // Update physics and handle collisions automatically
        world.step(deltaTime);

        // Clear screen
        SDL_SetRenderDrawColor(renderer, 25, 25, 25, 255);
        SDL_RenderClear(renderer);

        // Draw first ball
        Vector2 positionA = ballA.getPosition();

        SDL_SetRenderDrawColor(renderer, 255, 100, 80, 255);

        drawCircle(
            renderer,
            static_cast<int>(positionA.x * pixelsPerUnit),
            static_cast<int>(positionA.y * pixelsPerUnit),
            30
        );

        // Draw second ball
        Vector2 positionB = ballB.getPosition();

        SDL_SetRenderDrawColor(renderer, 80, 160, 255, 255);

        drawCircle(
            renderer,
            static_cast<int>(positionB.x * pixelsPerUnit),
            static_cast<int>(positionB.y * pixelsPerUnit),
            30
        );

        SDL_RenderPresent(renderer);

        SDL_Delay(1);
    }

    // Cleanup
    SDL_DestroyRenderer(renderer);
    SDL_DestroyWindow(window);
    SDL_Quit();

    return 0;
}
