
#define SDL_MAIN_HANDLED

#include <iostream>
#include <SDL.h>

#include "Physics/PhysicsWorld.h"

void drawCircle(SDL_Renderer* renderer, int centerX, int centerY, int radius)
{
    for (int y = -radius; y <= radius; y++)
    {
        for (int x = -radius; x <= radius; x++)
        {
            if (x * x + y * y <= radius * radius)
            {
                SDL_RenderDrawPoint(renderer, centerX + x, centerY + y);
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
        "Custom Physics Engine",
        SDL_WINDOWPOS_CENTERED,
        SDL_WINDOWPOS_CENTERED,
        1000,
        700,
        SDL_WINDOW_SHOWN
    );

    if (window == nullptr)
    {
        std::cout << "Window Creation Failed: "
                  << SDL_GetError() << std::endl;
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
        std::cout << "Renderer Creation Failed: "
                  << SDL_GetError() << std::endl;

        SDL_DestroyWindow(window);
        SDL_Quit();
        return 1;
    }

    // Create physics world and rigid body
    PhysicsWorld world;

    RigidBody ball(1.0f, Vector2(10.0f, 2.0f));

    world.addBody(&ball);

    // Timing variables
    Uint64 previousTime = SDL_GetPerformanceCounter();

    const float pixelsPerUnit = 50.0f;
    const float groundY = 12.8f;
    const float ballRadius = 0.4f;

    const int screenGroundY = static_cast<int>(
        groundY * pixelsPerUnit
    );

    bool running = true;
    SDL_Event event;

    // Main game loop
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

        // Calculate frame time
        Uint64 currentTime = SDL_GetPerformanceCounter();

        float deltaTime = static_cast<float>(
            currentTime - previousTime
        ) / SDL_GetPerformanceFrequency();

        previousTime = currentTime;

        if (deltaTime > 0.05f)
        {
            deltaTime = 0.05f;
        }

        // Update physics
        world.step(deltaTime);

        // Ground collision
        Vector2 position = ball.getPosition();

        if (position.y + ballRadius > groundY)
        {
            position.y = groundY - ballRadius;
            ball.setPosition(position);

            if (ball.getVelocity().y > 0.0f)
            {
                ball.setVelocity(Vector2(
                    ball.getVelocity().x,
                    0.0f
                ));
            }
        }

        // Clear screen
        SDL_SetRenderDrawColor(renderer, 25, 25, 25, 255);
        SDL_RenderClear(renderer);

        // Draw ground
        SDL_SetRenderDrawColor(renderer, 180, 180, 180, 255);

        SDL_RenderDrawLine(
            renderer,
            0,
            screenGroundY,
            1000,
            screenGroundY
        );

        // Convert physics coordinates to screen coordinates
        position = ball.getPosition();

        int screenX = static_cast<int>(
            position.x * pixelsPerUnit
        );

        int screenY = static_cast<int>(
            position.y * pixelsPerUnit
        );

        int screenRadius = static_cast<int>(
            ballRadius * pixelsPerUnit
        );

        // Draw ball
        SDL_SetRenderDrawColor(renderer, 255, 180, 50, 255);

        drawCircle(
            renderer,
            screenX,
            screenY,
            screenRadius
        );

        // Display frame
        SDL_RenderPresent(renderer);
    }

    // Cleanup
    SDL_DestroyRenderer(renderer);
    SDL_DestroyWindow(window);
    SDL_Quit();

    return 0;
}
