#pragma once

#include <array>
#include <string>
#include <SDL.h>

enum class TextStyle : int
{
    Body = 0,
    Header = 1,
    Mono = 2,
    Small = 3,
    Count = 4
};

class TextRenderer
{
private:
    struct GlyphInfo
    {
        SDL_Rect src{ 0, 0, 0, 0 };
        int advance = 0;
    };

    struct FontAtlas
    {
        SDL_Texture* texture = nullptr;
        int lineHeight = 16;
        std::array<GlyphInfo, 95> glyphs{}; // ASCII 32..126
    };

    SDL_Renderer* sdlRenderer = nullptr;
    std::array<FontAtlas, static_cast<std::size_t>(TextStyle::Count)> atlases{};
    bool initialized = false;

    bool buildAtlas(
        TextStyle style,
        const char* fontName,
        int pixelHeight,
        int weight
    );

public:
    TextRenderer() = default;
    ~TextRenderer();

    TextRenderer(const TextRenderer&) = delete;
    TextRenderer& operator=(const TextRenderer&) = delete;

    void init(SDL_Renderer* renderer);
    void shutdown();

    int measureWidth(
        const std::string& text,
        TextStyle style = TextStyle::Body
    ) const;

    int getLineHeight(TextStyle style = TextStyle::Body) const;

    void drawText(
        int x,
        int y,
        const std::string& text,
        SDL_Color color,
        TextStyle style = TextStyle::Body
    ) const;
};
