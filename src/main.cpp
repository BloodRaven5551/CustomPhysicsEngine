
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
        std::cout << SDL_GetError() << std::endl;
        return 1;
    }

    SDL_Window* window = SDL_CreateWindow(
        "Custom Physics Engine - Restitution Test",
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

    PlaneCollider floor(
        Vector2(0.0f, -1.0f),
        -12.0f
    );

    PlaneCollider leftWall(
        Vector2(1.0f, 0.0f),
        1.0f
    );

    PlaneCollider rightWall(
        Vector2(-1.0f, 0.0f),
        -19.0f
    );

    world.addPlane(&floor);
    world.addPlane(&leftWall);
    world.addPlane(&rightWall);

    RigidBody lowBounceBall(
        1.0f,
        Vector2(5.0f, 3.0f),
        0.6f,
        0.2f
    );

    RigidBody mediumBounceBall(
        1.0f,
        Vector2(10.0f, 3.0f),
        0.6f,
        0.6f
    );

    RigidBody highBounceBall(
        1.0f,
        Vector2(15.0f, 3.0f),
        0.6f,
        0.95f
    );

    world.addBody(&lowBounceBall);
    world.addBody(&mediumBounceBall);
    world.addBody(&highBounceBall);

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

        world.step(deltaTime);

        SDL_SetRenderDrawColor(renderer, 25, 25, 25, 255);
        SDL_RenderClear(renderer);

        // Draw boundaries

        SDL_SetRenderDrawColor(renderer, 180, 180, 180, 255);

        SDL_RenderDrawLine(renderer, 50, 600, 950, 600);
        SDL_RenderDrawLine(renderer, 50, 50, 50, 600);
        SDL_RenderDrawLine(renderer, 950, 50, 950, 600);

        // Draw low restitution ball

        Vector2 lowPosition = lowBounceBall.getPosition();

        SDL_SetRenderDrawColor(renderer, 255, 100, 100, 255);

        drawCircle(
            renderer,
            static_cast<int>(lowPosition.x * pixelsPerUnit),
            static_cast<int>(lowPosition.y * pixelsPerUnit),
            30
        );

        // Draw medium restitution ball

        Vector2 mediumPosition = mediumBounceBall.getPosition();

        SDL_SetRenderDrawColor(renderer, 100, 200, 255, 255);

        drawCircle(
            renderer,
            static_cast<int>(mediumPosition.x * pixelsPerUnit),
            static_cast<int>(mediumPosition.y * pixelsPerUnit),
            30
        );

        // Draw high restitution ball

        Vector2 highPosition = highBounceBall.getPosition();

        SDL_SetRenderDrawColor(renderer, 120, 255, 120, 255);

        drawCircle(
            renderer,
            static_cast<int>(highPosition.x * pixelsPerUnit),
            static_cast<int>(highPosition.y * pixelsPerUnit),
            30
        );

        SDL_RenderPresent(renderer);
        SDL_Delay(1);
    }

    SDL_DestroyRenderer(renderer);
    SDL_DestroyWindow(window);
    SDL_Quit();

    return 0;
}
