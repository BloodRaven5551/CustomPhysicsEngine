#pragma once

#include <string>

struct SDL_Window;

namespace FileDialog
{
    /**
     * @brief Opens a native OS Open File dialog filtered to Physics Studio JSON scenes.
     * @return Selected absolute/relative file path, or empty string if cancelled.
     */
    std::string openSceneFile(SDL_Window* ownerWindow = nullptr);

    /**
     * @brief Opens a native OS Save File dialog filtered to Physics Studio JSON scenes.
     * @return Selected file path (defaulting to .json extension), or empty string if cancelled.
     */
    std::string saveSceneFile(
        const std::string& defaultFileName = "studio_scene.json",
        SDL_Window* ownerWindow = nullptr
    );

    /**
     * @brief Opens a native OS Open File dialog filtered to supported audio formats
     *        (.wav, .mp3, .flac, .ogg).
     * @return Selected file path, or empty string if cancelled.
     */
    std::string openAudioFile(SDL_Window* ownerWindow = nullptr);
}
