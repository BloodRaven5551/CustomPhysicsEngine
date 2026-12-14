#include "Renderer/TextRenderer.h"

#include <algorithm>
#include <cstdint>
#include <vector>

#include "Renderer/BitmapFont.h"

#ifdef _WIN32
#ifndef NOMINMAX
#define NOMINMAX
#endif
#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif
#include <windows.h>
#endif

TextRenderer::~TextRenderer()
{
    shutdown();
}

void TextRenderer::init(SDL_Renderer* renderer)
{
    shutdown();
    sdlRenderer = renderer;
    if (sdlRenderer == nullptr)
    {
        return;
    }

    const bool okBody = buildAtlas(TextStyle::Body, "Segoe UI", 15, 400);
    const bool okHeader = buildAtlas(TextStyle::Header, "Segoe UI", 15, 600);
    const bool okMono = buildAtlas(TextStyle::Mono, "Consolas", 13, 400);
    const bool okSmall = buildAtlas(TextStyle::Small, "Segoe UI", 12, 400);
    initialized = okBody && okHeader && okMono && okSmall;
}

void TextRenderer::shutdown()
{
    for (FontAtlas& atlas : atlases)
    {
        if (atlas.texture != nullptr)
        {
            SDL_DestroyTexture(atlas.texture);
            atlas.texture = nullptr;
        }
    }
    initialized = false;
    sdlRenderer = nullptr;
}

bool TextRenderer::buildAtlas(
    TextStyle style,
    const char* fontName,
    int pixelHeight,
    int weight
)
{
#ifdef _WIN32
    if (sdlRenderer == nullptr)
    {
        return false;
    }

    HDC hdc = CreateCompatibleDC(nullptr);
    if (hdc == nullptr)
    {
        return false;
    }

    HFONT font = CreateFontA(
        -pixelHeight,
        0,
        0,
        0,
        weight,
        FALSE,
        FALSE,
        FALSE,
        DEFAULT_CHARSET,
        OUT_TT_PRECIS,
        CLIP_DEFAULT_PRECIS,
        ANTIALIASED_QUALITY,
        DEFAULT_PITCH | FF_DONTCARE,
        fontName
    );
    if (font == nullptr)
    {
        DeleteDC(hdc);
        return false;
    }

    HGDIOBJ oldFont = SelectObject(hdc, font);

    TEXTMETRICA tm{};
    GetTextMetricsA(hdc, &tm);
    const int atlasHeight = std::max(pixelHeight + 6, static_cast<int>(tm.tmHeight) + 2);

    std::array<int, 95> charWidths{};
    int totalWidth = 4;
    constexpr int kCellPad = 2;

    for (int i = 0; i < 95; ++i)
    {
        const char ch = static_cast<char>(32 + i);
        SIZE sz{};
        GetTextExtentPoint32A(hdc, &ch, 1, &sz);
        charWidths[i] = std::max(1, static_cast<int>(sz.cx));
        totalWidth += charWidths[i] + kCellPad * 2;
    }

    BITMAPINFO bmi{};
    bmi.bmiHeader.biSize = sizeof(BITMAPINFOHEADER);
    bmi.bmiHeader.biWidth = totalWidth;
    bmi.bmiHeader.biHeight = -atlasHeight; // top-down DIB
    bmi.bmiHeader.biPlanes = 1;
    bmi.bmiHeader.biBitCount = 32;
    bmi.bmiHeader.biCompression = BI_RGB;

    void* dibBits = nullptr;
    HBITMAP dib = CreateDIBSection(hdc, &bmi, DIB_RGB_COLORS, &dibBits, nullptr, 0);
    if (dib == nullptr || dibBits == nullptr)
    {
        SelectObject(hdc, oldFont);
        DeleteObject(font);
        DeleteDC(hdc);
        return false;
    }

    HGDIOBJ oldBmp = SelectObject(hdc, dib);

    std::uint32_t* pixels = static_cast<std::uint32_t*>(dibBits);
    std::fill(pixels, pixels + static_cast<std::size_t>(totalWidth) * atlasHeight, 0U);

    SetBkMode(hdc, TRANSPARENT);
    SetTextColor(hdc, RGB(255, 255, 255));

    FontAtlas& atlas = atlases[static_cast<std::size_t>(style)];
    atlas.lineHeight = atlasHeight;

    int cursorX = 2;
    for (int i = 0; i < 95; ++i)
    {
        const char ch = static_cast<char>(32 + i);
        const int drawX = cursorX + kCellPad;
        TextOutA(hdc, drawX, 1, &ch, 1);

        atlas.glyphs[i].src = SDL_Rect{ drawX, 1, charWidths[i], atlasHeight - 1 };
        atlas.glyphs[i].advance = charWidths[i];
        cursorX += charWidths[i] + kCellPad * 2;
    }

    GdiFlush();

    // Convert grayscale GDI anti-aliased luminance into white + smooth alpha ARGB8888.
    const std::size_t count = static_cast<std::size_t>(totalWidth) * atlasHeight;
    for (std::size_t p = 0; p < count; ++p)
    {
        const std::uint32_t px = pixels[p];
        const std::uint32_t r = (px >> 16) & 0xFFU;
        const std::uint32_t g = (px >> 8) & 0xFFU;
        const std::uint32_t b = px & 0xFFU;
        const std::uint32_t alpha = std::max(r, std::max(g, b));
        pixels[p] = (alpha << 24) | 0x00FFFFFFU;
    }

    SDL_Texture* tex = SDL_CreateTexture(
        sdlRenderer,
        SDL_PIXELFORMAT_ARGB8888,
        SDL_TEXTUREACCESS_STATIC,
        totalWidth,
        atlasHeight
    );
    if (tex != nullptr)
    {
        SDL_UpdateTexture(tex, nullptr, pixels, totalWidth * 4);
        SDL_SetTextureBlendMode(tex, SDL_BLENDMODE_BLEND);
    }

    SelectObject(hdc, oldBmp);
    DeleteObject(dib);
    SelectObject(hdc, oldFont);
    DeleteObject(font);
    DeleteDC(hdc);

    atlas.texture = tex;
    return tex != nullptr;
#else
    (void)style;
    (void)fontName;
    (void)pixelHeight;
    (void)weight;
    return false;
#endif
}

int TextRenderer::measureWidth(const std::string& text, TextStyle style) const
{
    const FontAtlas& atlas = atlases[static_cast<std::size_t>(style)];
    if (!initialized || atlas.texture == nullptr)
    {
        return BitmapFont::measureTextWidth(text, 1);
    }

    int total = 0;
    for (char ch : text)
    {
        const int idx = static_cast<int>(static_cast<unsigned char>(ch)) - 32;
        if (idx >= 0 && idx < 95)
        {
            total += atlas.glyphs[idx].advance;
        }
    }
    return total;
}

int TextRenderer::getLineHeight(TextStyle style) const
{
    const FontAtlas& atlas = atlases[static_cast<std::size_t>(style)];
    if (!initialized || atlas.texture == nullptr)
    {
        return BitmapFont::textHeight(1);
    }
    return atlas.lineHeight;
}

void TextRenderer::drawText(
    int x,
    int y,
    const std::string& text,
    SDL_Color color,
    TextStyle style
) const
{
    if (sdlRenderer == nullptr || text.empty())
    {
        return;
    }

    const FontAtlas& atlas = atlases[static_cast<std::size_t>(style)];
    if (!initialized || atlas.texture == nullptr)
    {
        BitmapFont::drawText(sdlRenderer, x, y, text, color, 1);
        return;
    }

    SDL_SetTextureColorMod(atlas.texture, color.r, color.g, color.b);
    SDL_SetTextureAlphaMod(atlas.texture, color.a);

    int cursorX = x;
    for (char ch : text)
    {
        const int idx = static_cast<int>(static_cast<unsigned char>(ch)) - 32;
        if (idx < 0 || idx >= 95)
        {
            continue;
        }
        const GlyphInfo& g = atlas.glyphs[idx];
        const SDL_Rect dst{ cursorX, y, g.src.w, g.src.h };
        SDL_RenderCopy(sdlRenderer, atlas.texture, &g.src, &dst);
        cursorX += g.advance;
    }
}
