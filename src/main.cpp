#define SDL_MAIN_HANDLED

#include <iostream>
#include <SDL.h>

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

    std::cout << "Custom Physics Engine initialized!" << std::endl;

    SDL_Delay(3000);

    SDL_DestroyWindow(window);
    SDL_Quit();

    return 0;
}