
#define SDL_MAIN_HANDLED

#include <iostream>
#include <cmath>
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

void drawRotatingCircle(
    SDL_Renderer* renderer,
    int centerX,
    int centerY,
    int radius,
    float rotation
)
{
    // Draw the ball.
    drawCircle(renderer, centerX, centerY, radius);

    // Calculate the endpoint of the rotation marker.
    int markerLength = radius - 5;

    int markerX = centerX + static_cast<int>(
        markerLength * std::cos(rotation)
    );

    int markerY = centerY - static_cast<int>(
        markerLength * std::sin(rotation)
    );

    // Draw a contrasting marker to show rotation.
    SDL_SetRenderDrawColor(renderer, 255, 255, 255, 255);

    SDL_RenderDrawLine(
        renderer,
        centerX,
        centerY,
        markerX,
        markerY
    );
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
        "Custom Physics Engine - Rotational Friction Test",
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

    // Create independent physics worlds.

    PhysicsWorld concreteWorld;
    PhysicsWorld woodWorld;
    PhysicsWorld iceWorld;

    concreteWorld.setGravity(Vector2(0.0f, 9.8f));
    woodWorld.setGravity(Vector2(0.0f, 9.8f));
    iceWorld.setGravity(Vector2(0.0f, 9.8f));

    // Create surfaces with different friction coefficients.

    PlaneCollider concreteFloor(
        Vector2(0.0f, -1.0f),
        -12.0f,
        0.2f,
        0.9f,
        0.7f
    );

    PlaneCollider woodFloor(
        Vector2(0.0f, -1.0f),
        -12.0f,
        0.2f,
        0.5f,
        0.3f
    );

    PlaneCollider iceFloor(
        Vector2(0.0f, -1.0f),
        -12.0f,
        0.2f,
        0.05f,
        0.02f
    );

    concreteWorld.addPlane(&concreteFloor);
    woodWorld.addPlane(&woodFloor);
    iceWorld.addPlane(&iceFloor);

    // Create identical balls.

    RigidBody concreteBall(
        1.0f,
        Vector2(4.0f, 10.5f),
        0.6f,
        0.2f
    );

    RigidBody woodBall(
        1.0f,
        Vector2(10.0f, 10.5f),
        0.6f,
        0.2f
    );

    RigidBody iceBall(
        1.0f,
        Vector2(16.0f, 10.5f),
        0.6f,
        0.2f
    );

    // Give all balls identical material properties.

    concreteBall.getMaterial().setStaticFriction(0.8f);
    concreteBall.getMaterial().setDynamicFriction(0.6f);

    woodBall.getMaterial().setStaticFriction(0.8f);
    woodBall.getMaterial().setDynamicFriction(0.6f);

    iceBall.getMaterial().setStaticFriction(0.8f);
    iceBall.getMaterial().setDynamicFriction(0.6f);

    // Give all balls identical initial horizontal velocity.

    concreteBall.setVelocity(Vector2(4.0f, 0.0f));
    woodBall.setVelocity(Vector2(4.0f, 0.0f));
    iceBall.setVelocity(Vector2(4.0f, 0.0f));

    concreteWorld.addBody(&concreteBall);
    woodWorld.addBody(&woodBall);
    iceWorld.addBody(&iceBall);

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

        concreteWorld.step(deltaTime);
        woodWorld.step(deltaTime);
        iceWorld.step(deltaTime);

        SDL_SetRenderDrawColor(renderer, 25, 25, 25, 255);
        SDL_RenderClear(renderer);

        // Draw panel separators.

        SDL_SetRenderDrawColor(renderer, 90, 90, 90, 255);

        SDL_RenderDrawLine(renderer, 350, 50, 350, 600);
        SDL_RenderDrawLine(renderer, 650, 50, 650, 600);

        // Draw floors.

        SDL_SetRenderDrawColor(renderer, 150, 150, 150, 255);
        SDL_RenderDrawLine(renderer, 50, 600, 350, 600);

        SDL_SetRenderDrawColor(renderer, 180, 120, 60, 255);
        SDL_RenderDrawLine(renderer, 350, 600, 650, 600);

        SDL_SetRenderDrawColor(renderer, 100, 200, 220, 255);
        SDL_RenderDrawLine(renderer, 650, 600, 950, 600);

        // Draw concrete ball and its rotation marker.

        Vector2 concretePosition = concreteBall.getPosition();

        SDL_SetRenderDrawColor(renderer, 255, 100, 100, 255);

        drawRotatingCircle(
            renderer,
            static_cast<int>(concretePosition.x * pixelsPerUnit),
            static_cast<int>(concretePosition.y * pixelsPerUnit),
            30,
            concreteBall.getRotation()
        );

        // Draw wood ball and its rotation marker.

        Vector2 woodPosition = woodBall.getPosition();

        SDL_SetRenderDrawColor(renderer, 100, 200, 255, 255);

        drawRotatingCircle(
            renderer,
            static_cast<int>(woodPosition.x * pixelsPerUnit),
            static_cast<int>(woodPosition.y * pixelsPerUnit),
            30,
            woodBall.getRotation()
        );

        // Draw ice ball and its rotation marker.

        Vector2 icePosition = iceBall.getPosition();

        SDL_SetRenderDrawColor(renderer, 120, 255, 120, 255);

        drawRotatingCircle(
            renderer,
            static_cast<int>(icePosition.x * pixelsPerUnit),
            static_cast<int>(icePosition.y * pixelsPerUnit),
            30,
            iceBall.getRotation()
        );

        SDL_RenderPresent(renderer);
        SDL_Delay(1);
    }

    SDL_DestroyRenderer(renderer);
    SDL_DestroyWindow(window);
    SDL_Quit();

    return 0;
}
