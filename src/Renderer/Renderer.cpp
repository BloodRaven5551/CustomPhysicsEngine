#include "Renderer/Renderer.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <stdexcept>
#include <vector>

#include "Collision/BroadPhase.h"

namespace
{
    constexpr float kTwoPi = 6.28318530717958647692f;
    constexpr int kCircleSegments = 28;

    SDL_Color scaleColor(SDL_Color color, float factor)
    {
        return SDL_Color{
            static_cast<Uint8>(std::clamp(color.r * factor, 0.0f, 255.0f)),
            static_cast<Uint8>(std::clamp(color.g * factor, 0.0f, 255.0f)),
            static_cast<Uint8>(std::clamp(color.b * factor, 0.0f, 255.0f)),
            color.a
        };
    }

    bool isSyntheticGroundAnchor(const RigidBody* body)
    {
        return body == nullptr ||
               (body->getInverseMass() == 0.0f &&
                body->getColliderType() == ColliderType::Circle &&
                body->getCollider().getRadius() <= 0.06f &&
                body->getPosition().squaredMagnitude() <= 1e-6f);
    }

    void drawThickScreenLine(
        SDL_Renderer* sdl,
        const Vector2& sA,
        const Vector2& sB,
        int thicknessPx,
        SDL_Color color
    )
    {
        SDL_SetRenderDrawColor(sdl, color.r, color.g, color.b, color.a);
        const Vector2 delta = sB - sA;
        const float len = delta.magnitude();
        if (len <= 1e-3f || thicknessPx <= 1)
        {
            SDL_RenderDrawLine(
                sdl,
                static_cast<int>(sA.x),
                static_cast<int>(sA.y),
                static_cast<int>(sB.x),
                static_cast<int>(sB.y)
            );
            return;
        }
        const Vector2 perp(-delta.y / len, delta.x / len);
        const int half = thicknessPx / 2;
        for (int offset = -half; offset <= half; ++offset)
        {
            const float o = static_cast<float>(offset);
            SDL_RenderDrawLine(
                sdl,
                static_cast<int>(std::lround(sA.x + perp.x * o)),
                static_cast<int>(std::lround(sA.y + perp.y * o)),
                static_cast<int>(std::lround(sB.x + perp.x * o)),
                static_cast<int>(std::lround(sB.y + perp.y * o))
            );
        }
    }

    void drawGroundAnchorCross(SDL_Renderer* sdl, const Vector2& screenPt, SDL_Color color)
    {
        const int cx = static_cast<int>(screenPt.x);
        const int cy = static_cast<int>(screenPt.y);
        SDL_SetRenderDrawColor(sdl, color.r, color.g, color.b, color.a);
        SDL_RenderDrawLine(sdl, cx - 7, cy - 7, cx + 7, cy + 7);
        SDL_RenderDrawLine(sdl, cx - 7, cy + 7, cx + 7, cy - 7);
    }
}

Renderer::Renderer(
    const std::string& title,
    int width,
    int height,
    float pixelsPerUnit
)
    : window(nullptr),
      sdlRenderer(nullptr),
      ownsSdlInit(false),
      windowWidth(width),
      windowHeight(height),
      pixelsPerUnit(pixelsPerUnit),
      cameraOffset(0.0f, 0.0f)
{
    if (pixelsPerUnit <= 0.0f)
    {
        throw std::invalid_argument("pixelsPerUnit must be positive");
    }

    SDL_SetMainReady();

    if (SDL_Init(SDL_INIT_VIDEO) != 0)
    {
        throw std::runtime_error(
            std::string("SDL_Init failed: ") + SDL_GetError()
        );
    }
    ownsSdlInit = true;

    SDL_Rect usable{ 0, 0, width, height };
    if (SDL_GetDisplayUsableBounds(0, &usable) == 0)
    {
        // Leave room for native Windows title bar, borders, and taskbar
        const int maxClientW = std::max(960, usable.w - 32);
        const int maxClientH = std::max(600, usable.h - 56);
        windowWidth = std::min(width, maxClientW);
        windowHeight = std::min(height, maxClientH);
    }

    window = SDL_CreateWindow(
        title.c_str(),
        SDL_WINDOWPOS_CENTERED,
        SDL_WINDOWPOS_CENTERED,
        windowWidth,
        windowHeight,
        SDL_WINDOW_SHOWN | SDL_WINDOW_RESIZABLE
    );

    if (window != nullptr)
    {
        SDL_SetWindowMinimumSize(window, 960, 600);
        int bTop = 32;
        int bLeft = 8;
        int bBottom = 8;
        int bRight = 8;
        if (SDL_GetWindowBordersSize(window, &bTop, &bLeft, &bBottom, &bRight) == 0 &&
            SDL_GetDisplayUsableBounds(0, &usable) == 0)
        {
            const int maxClientW = std::max(960, usable.w - bLeft - bRight - 12);
            const int maxClientH = std::max(600, usable.h - bTop - bBottom - 12);
            if (windowWidth > maxClientW || windowHeight > maxClientH)
            {
                windowWidth = std::min(windowWidth, maxClientW);
                windowHeight = std::min(windowHeight, maxClientH);
                SDL_SetWindowSize(window, windowWidth, windowHeight);
            }
            const int clientX = usable.x + std::max(bLeft, (usable.w - windowWidth) / 2);
            const int clientY = usable.y + std::max(bTop + 4, (usable.h - windowHeight) / 2);
            SDL_SetWindowPosition(window, clientX, clientY);
        }
    }

    if (window == nullptr)
    {
        SDL_Quit();
        ownsSdlInit = false;
        throw std::runtime_error(
            std::string("SDL_CreateWindow failed: ") + SDL_GetError()
        );
    }

    sdlRenderer = SDL_CreateRenderer(
        window,
        -1,
        SDL_RENDERER_ACCELERATED
    );

    if (sdlRenderer == nullptr)
    {
        SDL_DestroyWindow(window);
        window = nullptr;
        SDL_Quit();
        ownsSdlInit = false;
        throw std::runtime_error(
            std::string("SDL_CreateRenderer failed: ") + SDL_GetError()
        );
    }

    SDL_SetRenderDrawBlendMode(sdlRenderer, SDL_BLENDMODE_BLEND);
}

Renderer::~Renderer()
{
    if (sdlRenderer != nullptr)
    {
        SDL_DestroyRenderer(sdlRenderer);
        sdlRenderer = nullptr;
    }

    if (window != nullptr)
    {
        SDL_DestroyWindow(window);
        window = nullptr;
    }

    if (ownsSdlInit)
    {
        SDL_Quit();
        ownsSdlInit = false;
    }
}

Vector2 Renderer::worldToScreen(const Vector2& worldPos) const
{
    return (worldPos - cameraOffset) * pixelsPerUnit;
}

Vector2 Renderer::screenToWorld(int screenX, int screenY) const
{
    return Vector2(
        static_cast<float>(screenX) / pixelsPerUnit,
        static_cast<float>(screenY) / pixelsPerUnit
    ) + cameraOffset;
}

void Renderer::setPixelsPerUnit(float scale)
{
    if (scale <= 0.0f)
    {
        throw std::invalid_argument("pixelsPerUnit must be positive");
    }
    pixelsPerUnit = scale;
}

float Renderer::getPixelsPerUnit() const
{
    return pixelsPerUnit;
}

void Renderer::setCameraOffset(const Vector2& offset)
{
    cameraOffset = offset;
}

Vector2 Renderer::getCameraOffset() const
{
    return cameraOffset;
}

RenderOptions& Renderer::getOptions()
{
    return options;
}

const RenderOptions& Renderer::getOptions() const
{
    return options;
}

void Renderer::beginFrame(Uint8 red, Uint8 green, Uint8 blue) const
{
    SDL_SetRenderDrawColor(sdlRenderer, red, green, blue, 255);
    SDL_RenderClear(sdlRenderer);
}

void Renderer::endFrame() const
{
    SDL_RenderPresent(sdlRenderer);
}

void Renderer::drawPlane(const PlaneCollider& plane, SDL_Color color) const
{
    const Vector2 normal = plane.getNormal();
    const Vector2 anchor = normal * plane.getDistance();
    const Vector2 tangent(-normal.y, normal.x);

    const float halfSpanMeters = std::max(120.0f, 3000.0f / pixelsPerUnit);
    const Vector2 p0 = worldToScreen(anchor - tangent * halfSpanMeters);
    const Vector2 p1 = worldToScreen(anchor + tangent * halfSpanMeters);

    SDL_SetRenderDrawColor(sdlRenderer, color.r, color.g, color.b, color.a);
    SDL_RenderDrawLine(
        sdlRenderer,
        static_cast<int>(p0.x),
        static_cast<int>(p0.y),
        static_cast<int>(p1.x),
        static_cast<int>(p1.y)
    );
}

SDL_Color Renderer::getBodyColor(const RigidBody& body) const
{
    if (body.isSensor())
    {
        return SDL_Color{ 255, 205, 70, 72 };
    }

    if (options.heatmapMode > 0)
    {
        auto lerpColor = [](SDL_Color a, SDL_Color b, float t) -> SDL_Color
        {
            const float c = std::clamp(t, 0.0f, 1.0f);
            return SDL_Color{
                static_cast<Uint8>(a.r + (b.r - a.r) * c),
                static_cast<Uint8>(a.g + (b.g - a.g) * c),
                static_cast<Uint8>(a.b + (b.b - a.b) * c),
                255
            };
        };
        auto ramp5 = [&](float t, SDL_Color c0, SDL_Color c1, SDL_Color c2, SDL_Color c3, SDL_Color c4) -> SDL_Color
        {
            const float u = std::clamp(t, 0.0f, 1.0f) * 4.0f;
            if (u < 1.0f) return lerpColor(c0, c1, u);
            if (u < 2.0f) return lerpColor(c1, c2, u - 1.0f);
            if (u < 3.0f) return lerpColor(c2, c3, u - 2.0f);
            return lerpColor(c3, c4, u - 3.0f);
        };

        if (options.heatmapMode == 1) // Speed (0 .. 18+ m/s)
        {
            if (body.isStatic()) return SDL_Color{ 92, 102, 118, 255 };
            const float t = std::clamp(body.getVelocity().magnitude() / 18.0f, 0.0f, 1.0f);
            return ramp5(
                t,
                SDL_Color{ 42, 92, 198, 255 },
                SDL_Color{ 36, 188, 224, 255 },
                SDL_Color{ 46, 206, 128, 255 },
                SDL_Color{ 244, 188, 42, 255 },
                SDL_Color{ 236, 56, 62, 255 }
            );
        }
        if (options.heatmapMode == 2) // Temperature (20 .. 600+ C)
        {
            const float t = std::clamp((body.getTemperature() - 20.0f) / 580.0f, 0.0f, 1.0f);
            return ramp5(
                t,
                SDL_Color{ 48, 104, 192, 255 },
                SDL_Color{ 42, 186, 212, 255 },
                SDL_Color{ 248, 216, 52, 255 },
                SDL_Color{ 246, 118, 34, 255 },
                SDL_Color{ 242, 54, 48, 255 }
            );
        }
        if (options.heatmapMode == 3) // Kinetic Energy (0 .. 180+ J)
        {
            if (body.isStatic()) return SDL_Color{ 92, 102, 118, 255 };
            const float v = body.getVelocity().magnitude();
            const float w = body.getAngularVelocity();
            const float ke = 0.5f * body.getMass() * v * v + 0.5f * body.getMomentOfInertia() * w * w;
            const float t = std::clamp(ke / 180.0f, 0.0f, 1.0f);
            return ramp5(
                t,
                SDL_Color{ 52, 62, 152, 255 },
                SDL_Color{ 38, 178, 168, 255 },
                SDL_Color{ 148, 222, 64, 255 },
                SDL_Color{ 248, 184, 38, 255 },
                SDL_Color{ 236, 58, 112, 255 }
            );
        }
        if (options.heatmapMode == 4) // Sleep / Motion State
        {
            if (body.isStatic()) return SDL_Color{ 102, 112, 128, 255 };
            if (body.isKinematic()) return SDL_Color{ 52, 182, 224, 255 };
            if (!body.isAwake()) return SDL_Color{ 68, 106, 168, 255 };
            return (body.getVelocity().magnitude() >= 0.8f)
                ? SDL_Color{ 48, 214, 134, 255 }
                : SDL_Color{ 236, 168, 46, 255 };
        }
    }

    if (body.isKinematic())
    {
        return SDL_Color{ 65, 165, 190, 255 };
    }

    if (body.getInverseMass() == 0.0f)
    {
        return SDL_Color{ 110, 125, 145, 255 };
    }

    SDL_Color base{ 100, 200, 255, 255 };
    switch (body.getColliderType())
    {
    case ColliderType::AABB:
        base = SDL_Color{ 240, 165, 80, 255 };
        break;
    case ColliderType::OBB:
        base = SDL_Color{ 90, 210, 140, 255 };
        break;
    case ColliderType::Polygon:
        base = SDL_Color{ 195, 120, 235, 255 };
        break;
    case ColliderType::Capsule:
        base = SDL_Color{ 70, 215, 210, 255 };
        break;
    case ColliderType::Compound:
        base = SDL_Color{ 245, 130, 110, 255 };
        break;
    case ColliderType::Chain:
        base = SDL_Color{ 130, 175, 210, 255 };
        break;
    case ColliderType::Circle:
    default:
        base = SDL_Color{ 100, 200, 255, 255 };
        break;
    }

    if (options.highlightSleepingBodies && !body.isAwake())
    {
        return scaleColor(base, 0.55f);
    }

    return base;
}

void Renderer::drawFilledCircle(
    const Vector2& worldCenter,
    float radius,
    SDL_Color fillColor
) const
{
    const Vector2 screenCenter = worldToScreen(worldCenter);
    const float radiusPx = radius * pixelsPerUnit;

    std::vector<SDL_Vertex> verts(kCircleSegments + 1);
    verts[0].position = SDL_FPoint{ screenCenter.x, screenCenter.y };
    verts[0].color = fillColor;
    verts[0].tex_coord = SDL_FPoint{ 0.0f, 0.0f };

    std::vector<int> indices;
    indices.reserve(kCircleSegments * 3);

    for (int i = 0; i < kCircleSegments; ++i)
    {
        const float angle = kTwoPi * static_cast<float>(i) /
            static_cast<float>(kCircleSegments);

        verts[i + 1].position = SDL_FPoint{
            screenCenter.x + radiusPx * std::cos(angle),
            screenCenter.y + radiusPx * std::sin(angle)
        };
        verts[i + 1].color = fillColor;
        verts[i + 1].tex_coord = SDL_FPoint{ 0.0f, 0.0f };

        const int nextIndex = (i + 1) % kCircleSegments + 1;
        indices.push_back(0);
        indices.push_back(i + 1);
        indices.push_back(nextIndex);
    }

    SDL_RenderGeometry(
        sdlRenderer,
        nullptr,
        verts.data(),
        static_cast<int>(verts.size()),
        indices.data(),
        static_cast<int>(indices.size())
    );
}

void Renderer::drawCircleBody(
    const RigidBody& body,
    SDL_Color fillColor
) const
{
    const Vector2 pos = body.getPosition();
    const float radius = body.getCollider().getRadius();

    drawFilledCircle(pos, radius, fillColor);

    const Vector2 screenCenter = worldToScreen(pos);
    const float radiusPx = radius * pixelsPerUnit;

    std::array<SDL_Point, kCircleSegments + 1> outline{};
    for (int i = 0; i < kCircleSegments; ++i)
    {
        const float angle = kTwoPi * static_cast<float>(i) /
            static_cast<float>(kCircleSegments);
        outline[i] = SDL_Point{
            static_cast<int>(screenCenter.x + radiusPx * std::cos(angle)),
            static_cast<int>(screenCenter.y + radiusPx * std::sin(angle))
        };
    }
    outline[kCircleSegments] = outline[0];

    SDL_SetRenderDrawColor(sdlRenderer, 230, 235, 245, 255);
    SDL_RenderDrawLines(
        sdlRenderer,
        outline.data(),
        static_cast<int>(outline.size())
    );

    const Vector2 markerEnd = worldToScreen(
        pos + Vector2(std::cos(body.getRotation()), std::sin(body.getRotation())) *
            std::max(radius - 0.08f, radius * 0.5f)
    );

    SDL_SetRenderDrawColor(sdlRenderer, 255, 255, 255, 255);
    SDL_RenderDrawLine(
        sdlRenderer,
        static_cast<int>(screenCenter.x),
        static_cast<int>(screenCenter.y),
        static_cast<int>(markerEnd.x),
        static_cast<int>(markerEnd.y)
    );
}

void Renderer::drawAABBBody(const RigidBody& body, SDL_Color fillColor) const
{
    const Vector2 pos = body.getPosition();
    const AABBCollider& box = body.getAABBCollider();

    const Vector2 topLeft = worldToScreen(box.getMin(pos));
    const Vector2 bottomRight = worldToScreen(box.getMax(pos));

    const SDL_Rect rect{
        static_cast<int>(topLeft.x),
        static_cast<int>(topLeft.y),
        static_cast<int>(bottomRight.x - topLeft.x),
        static_cast<int>(bottomRight.y - topLeft.y)
    };

    SDL_SetRenderDrawColor(
        sdlRenderer,
        fillColor.r,
        fillColor.g,
        fillColor.b,
        fillColor.a
    );
    SDL_RenderFillRect(sdlRenderer, &rect);

    SDL_SetRenderDrawColor(sdlRenderer, 230, 235, 245, 255);
    SDL_RenderDrawRect(sdlRenderer, &rect);
}

void Renderer::drawOBBBody(const RigidBody& body, SDL_Color fillColor) const
{
    const auto corners = body.getOBBCollider().getVertices(
        body.getPosition(),
        body.getRotation()
    );

    std::array<SDL_Vertex, 4> verts{};
    std::array<SDL_Point, 5> outline{};

    for (std::size_t i = 0; i < 4; ++i)
    {
        const Vector2 screenPt = worldToScreen(corners[i]);
        verts[i].position = SDL_FPoint{ screenPt.x, screenPt.y };
        verts[i].color = fillColor;
        verts[i].tex_coord = SDL_FPoint{ 0.0f, 0.0f };

        outline[i] = SDL_Point{
            static_cast<int>(screenPt.x),
            static_cast<int>(screenPt.y)
        };
    }
    outline[4] = outline[0];

    const int indices[6] = { 0, 1, 2, 0, 2, 3 };
    SDL_RenderGeometry(sdlRenderer, nullptr, verts.data(), 4, indices, 6);

    SDL_SetRenderDrawColor(sdlRenderer, 230, 235, 245, 255);
    SDL_RenderDrawLines(sdlRenderer, outline.data(), 5);
}

void Renderer::drawPolygonBody(
    const RigidBody& body,
    SDL_Color fillColor
) const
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

    std::vector<SDL_Vertex> verts(worldVerts.size());
    std::vector<SDL_Point> outline(worldVerts.size() + 1);
    std::vector<int> indices;
    indices.reserve((worldVerts.size() - 2) * 3);

    for (std::size_t i = 0; i < worldVerts.size(); ++i)
    {
        const Vector2 screenPt = worldToScreen(worldVerts[i]);
        verts[i].position = SDL_FPoint{ screenPt.x, screenPt.y };
        verts[i].color = fillColor;
        verts[i].tex_coord = SDL_FPoint{ 0.0f, 0.0f };

        outline[i] = SDL_Point{
            static_cast<int>(screenPt.x),
            static_cast<int>(screenPt.y)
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
        sdlRenderer,
        nullptr,
        verts.data(),
        static_cast<int>(verts.size()),
        indices.data(),
        static_cast<int>(indices.size())
    );

    SDL_SetRenderDrawColor(sdlRenderer, 230, 235, 245, 255);
    SDL_RenderDrawLines(
        sdlRenderer,
        outline.data(),
        static_cast<int>(outline.size())
    );
}

void Renderer::drawCapsuleBody(
    const RigidBody& body,
    SDL_Color fillColor
) const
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

    drawFilledCircle(endA, r, fillColor);
    drawFilledCircle(endB, r, fillColor);

    const std::array<Vector2, 4> corners{
        endA - perp * r,
        endA + perp * r,
        endB + perp * r,
        endB - perp * r
    };

    std::array<SDL_Vertex, 4> verts{};
    std::array<SDL_Point, 4> screenCorners{};
    for (std::size_t i = 0; i < 4; ++i)
    {
        const Vector2 pt = worldToScreen(corners[i]);
        verts[i].position = SDL_FPoint{ pt.x, pt.y };
        verts[i].color = fillColor;
        verts[i].tex_coord = SDL_FPoint{ 0.0f, 0.0f };
        screenCorners[i] = SDL_Point{
            static_cast<int>(pt.x),
            static_cast<int>(pt.y)
        };
    }

    const int indices[6] = { 0, 1, 2, 0, 2, 3 };
    SDL_RenderGeometry(sdlRenderer, nullptr, verts.data(), 4, indices, 6);

    SDL_SetRenderDrawColor(sdlRenderer, 230, 235, 245, 255);
    SDL_RenderDrawLine(
        sdlRenderer,
        screenCorners[0].x,
        screenCorners[0].y,
        screenCorners[3].x,
        screenCorners[3].y
    );
    SDL_RenderDrawLine(
        sdlRenderer,
        screenCorners[1].x,
        screenCorners[1].y,
        screenCorners[2].x,
        screenCorners[2].y
    );

    // Draw semi-circular outlines around both exposed capsule endcaps.
    const float baseAngle = std::atan2(axis.y, axis.x);
    const Vector2 screenEndA = worldToScreen(endA);
    const Vector2 screenEndB = worldToScreen(endB);
    const float radiusPx = r * pixelsPerUnit;
    constexpr float kPi = 3.14159265358979323846f;
    constexpr int kArcSteps = 14;

    std::array<SDL_Point, kArcSteps + 1> arc{};
    for (int i = 0; i <= kArcSteps; ++i)
    {
        const float angle = baseAngle + kPi * 0.5f +
            kPi * static_cast<float>(i) / static_cast<float>(kArcSteps);
        arc[i] = SDL_Point{
            static_cast<int>(screenEndA.x + radiusPx * std::cos(angle)),
            static_cast<int>(screenEndA.y + radiusPx * std::sin(angle))
        };
    }
    SDL_RenderDrawLines(sdlRenderer, arc.data(), kArcSteps + 1);

    for (int i = 0; i <= kArcSteps; ++i)
    {
        const float angle = baseAngle - kPi * 0.5f +
            kPi * static_cast<float>(i) / static_cast<float>(kArcSteps);
        arc[i] = SDL_Point{
            static_cast<int>(screenEndB.x + radiusPx * std::cos(angle)),
            static_cast<int>(screenEndB.y + radiusPx * std::sin(angle))
        };
    }
    SDL_RenderDrawLines(sdlRenderer, arc.data(), kArcSteps + 1);
}

void Renderer::drawCompoundBody(const RigidBody& body, SDL_Color fillColor) const
{
    const CompoundCollider& compound = body.getCompoundCollider();
    const Vector2 pos = body.getPosition();
    const float rot = body.getRotation();

    for (std::size_t i = 0; i < compound.getChildCount(); ++i)
    {
        const CompoundChildShape& child = compound.getChildren()[i];
        Vector2 cPos;
        float cRot = 0.0f;
        compound.getChildWorldPose(i, pos, rot, cPos, cRot);

        switch (child.type)
        {
        case CompoundChildShape::Type::OBB:
            drawOBBBody(RigidBody(0.0f, cPos, child.obb, cRot), fillColor);
            break;
        case CompoundChildShape::Type::Polygon:
            drawPolygonBody(RigidBody(0.0f, cPos, child.polygon, cRot), fillColor);
            break;
        case CompoundChildShape::Type::Capsule:
            drawCapsuleBody(RigidBody(0.0f, cPos, child.capsule, cRot), fillColor);
            break;
        case CompoundChildShape::Type::Circle:
        default:
        {
            RigidBody circleProxy(0.0f, cPos, child.circle.getRadius());
            circleProxy.setRotation(cRot);
            drawCircleBody(circleProxy, fillColor);
            break;
        }
        }
    }
}

void Renderer::drawChainBody(const RigidBody& body, SDL_Color fillColor) const
{
    const ChainCollider& chain = body.getChainCollider();
    const Vector2 pos = body.getPosition();
    const float rot = body.getRotation();
    const float c = std::cos(rot);
    const float s = std::sin(rot);

    auto toWorld = [&](const Vector2& lv)
    {
        return Vector2(
            pos.x + lv.x * c - lv.y * s,
            pos.y + lv.x * s + lv.y * c
        );
    };

    SDL_SetRenderDrawColor(sdlRenderer, fillColor.r, fillColor.g, fillColor.b, 255);
    const std::size_t segCount = chain.getSegmentCount();
    for (std::size_t i = 0; i < segCount; ++i)
    {
        Vector2 la, lb, lp, ln;
        bool hp = false, hn = false;
        chain.getSegment(i, la, lb, hp, lp, hn, ln);

        const Vector2 wa = toWorld(la);
        const Vector2 wb = toWorld(lb);
        const Vector2 sa = worldToScreen(wa);
        const Vector2 sb = worldToScreen(wb);

        SDL_RenderDrawLine(
            sdlRenderer,
            static_cast<int>(sa.x),
            static_cast<int>(sa.y),
            static_cast<int>(sb.x),
            static_cast<int>(sb.y)
        );
        // Subtle 1px thicker line beneath for clean readability
        SDL_RenderDrawLine(
            sdlRenderer,
            static_cast<int>(sa.x),
            static_cast<int>(sa.y) + 1,
            static_cast<int>(sb.x),
            static_cast<int>(sb.y) + 1
        );
    }
}

void Renderer::drawBroadPhaseOverlay(const RigidBody& body) const
{
    const WorldAABB bounds = BroadPhase::computeBodyAABB(body);
    const Vector2 minPt = worldToScreen(bounds.min);
    const Vector2 maxPt = worldToScreen(bounds.max);

    const SDL_Rect aabbRect{
        static_cast<int>(minPt.x),
        static_cast<int>(minPt.y),
        static_cast<int>(maxPt.x - minPt.x),
        static_cast<int>(maxPt.y - minPt.y)
    };

    SDL_SetRenderDrawColor(sdlRenderer, 255, 220, 60, 255);
    SDL_RenderDrawRect(sdlRenderer, &aabbRect);
}

void Renderer::drawVelocityOverlay(const RigidBody& body) const
{
    if (body.getInverseMass() == 0.0f)
    {
        return;
    }

    const Vector2 vel = body.getVelocity();
    if (vel.squaredMagnitude() <= 1e-4f)
    {
        return;
    }

    const Vector2 start = worldToScreen(body.getPosition());
    const Vector2 end = worldToScreen(body.getPosition() + vel * 0.25f);

    SDL_SetRenderDrawColor(sdlRenderer, 140, 255, 110, 255);
    SDL_RenderDrawLine(
        sdlRenderer,
        static_cast<int>(start.x),
        static_cast<int>(start.y),
        static_cast<int>(end.x),
        static_cast<int>(end.y)
    );
}

void Renderer::drawCenterOverlay(const RigidBody& body) const
{
    const Vector2 center = worldToScreen(body.getPosition());
    const int cx = static_cast<int>(center.x);
    const int cy = static_cast<int>(center.y);

    SDL_SetRenderDrawColor(sdlRenderer, 255, 90, 90, 255);
    SDL_RenderDrawLine(sdlRenderer, cx - 4, cy, cx + 4, cy);
    SDL_RenderDrawLine(sdlRenderer, cx, cy - 4, cx, cy + 4);
}

void Renderer::drawBody(const RigidBody& body) const
{
    const SDL_Color fillColor = getBodyColor(body);

    switch (body.getColliderType())
    {
    case ColliderType::AABB:
        drawAABBBody(body, fillColor);
        break;
    case ColliderType::OBB:
        drawOBBBody(body, fillColor);
        break;
    case ColliderType::Polygon:
        drawPolygonBody(body, fillColor);
        break;
    case ColliderType::Capsule:
        drawCapsuleBody(body, fillColor);
        break;
    case ColliderType::Compound:
        drawCompoundBody(body, fillColor);
        break;
    case ColliderType::Chain:
        drawChainBody(body, fillColor);
        break;
    case ColliderType::Circle:
    default:
        drawCircleBody(body, fillColor);
        break;
    }

    if (options.drawBroadPhaseAABBs)
    {
        drawBroadPhaseOverlay(body);
    }

    if (options.drawVelocityVectors)
    {
        drawVelocityOverlay(body);
    }

    if (options.drawCenterMarkers)
    {
        drawCenterOverlay(body);
    }
}

void Renderer::drawDistanceJoint(const DistanceJoint& joint) const
{
    if (joint.isBroken())
    {
        return;
    }

    const Vector2 a = joint.getWorldAnchorA();
    const Vector2 b = joint.getWorldAnchorB();

    if (joint.getFrequencyHz() > 0.0f)
    {
        const Vector2 delta = b - a;
        const float len = delta.magnitude();
        if (len > 1e-4f)
        {
            const Vector2 dir = delta / len;
            const Vector2 perp(-dir.y, dir.x);
            constexpr int kCoils = 10;
            constexpr float kAmplitude = 0.10f;

            std::vector<SDL_Point> pts;
            pts.reserve(kCoils + 3);

            const Vector2 sA = worldToScreen(a);
            pts.push_back(SDL_Point{ static_cast<int>(sA.x), static_cast<int>(sA.y) });

            for (int i = 1; i <= kCoils; ++i)
            {
                const float t = static_cast<float>(i) / static_cast<float>(kCoils + 1);
                const float sign = (i % 2 == 1) ? 1.0f : -1.0f;
                const Vector2 p = worldToScreen(a + delta * t + perp * (kAmplitude * sign));
                pts.push_back(SDL_Point{ static_cast<int>(p.x), static_cast<int>(p.y) });
            }

            const Vector2 sB = worldToScreen(b);
            pts.push_back(SDL_Point{ static_cast<int>(sB.x), static_cast<int>(sB.y) });

            SDL_SetRenderDrawColor(sdlRenderer, 255, 200, 90, 255);
            SDL_RenderDrawLines(sdlRenderer, pts.data(), static_cast<int>(pts.size()));
        }
    }
    else
    {
        const Vector2 sA = worldToScreen(a);
        const Vector2 sB = worldToScreen(b);
        drawThickScreenLine(sdlRenderer, sA, sB, 3, SDL_Color{ 185, 210, 235, 255 });
    }

    drawFilledCircle(a, 0.07f, SDL_Color{ 255, 215, 100, 255 });
    drawFilledCircle(b, 0.07f, SDL_Color{ 255, 215, 100, 255 });
}

void Renderer::drawRevoluteJoint(const RevoluteJoint& joint) const
{
    if (joint.isBroken())
    {
        return;
    }

    const Vector2 anchorA = joint.getWorldAnchorA();
    const Vector2 anchorB = joint.getWorldAnchorB();
    const RigidBody* bodyA = joint.getBodyA();
    const RigidBody* bodyB = joint.getBodyB();

    const SDL_Color armColor{ 235, 175, 85, 215 };
    if (!isSyntheticGroundAnchor(bodyA))
    {
        const Vector2 posA = bodyA->getPosition();
        if ((posA - anchorA).squaredMagnitude() > 0.0064f)
        {
            drawThickScreenLine(sdlRenderer, worldToScreen(posA), worldToScreen(anchorA), 3, armColor);
            drawFilledCircle(posA, 0.055f, armColor);
        }
    }
    else
    {
        drawGroundAnchorCross(sdlRenderer, worldToScreen(anchorA), SDL_Color{ 235, 175, 85, 220 });
    }

    if (!isSyntheticGroundAnchor(bodyB))
    {
        const Vector2 posB = bodyB->getPosition();
        if ((posB - anchorB).squaredMagnitude() > 0.0064f)
        {
            drawThickScreenLine(sdlRenderer, worldToScreen(posB), worldToScreen(anchorB), 3, armColor);
            drawFilledCircle(posB, 0.055f, armColor);
        }
    }

    const SDL_Color pinColor = joint.isMotorEnabled()
        ? SDL_Color{ 90, 240, 190, 255 }
        : SDL_Color{ 255, 180, 70, 255 };

    drawFilledCircle(anchorA, 0.11f, SDL_Color{ 35, 42, 54, 255 });
    drawFilledCircle(anchorA, 0.085f, pinColor);
}

void Renderer::drawWeldJoint(const WeldJoint& joint) const
{
    if (joint.isBroken())
    {
        return;
    }

    const Vector2 anchorA = joint.getWorldAnchorA();
    const Vector2 anchorB = joint.getWorldAnchorB();
    const RigidBody* bodyA = joint.getBodyA();
    const RigidBody* bodyB = joint.getBodyB();

    if (joint.isStickyBond())
    {
        // Adhesive / suction contact bond pad
        float strain = 0.0f;
        if (joint.getMaxForce() > 0.0f)
        {
            const float curForce = joint.getAccumulatedLinearImpulse().magnitude() * 60.0f;
            strain = std::clamp(curForce / joint.getMaxForce(), 0.0f, 1.0f);
        }
        const Uint8 r = static_cast<Uint8>(65.0f + 190.0f * strain);
        const Uint8 g = static_cast<Uint8>(235.0f - 130.0f * strain);
        const Uint8 b = static_cast<Uint8>(145.0f - 95.0f * strain);
        const SDL_Color outerGlow{ r, g, b, 170 };
        const SDL_Color bondCore{ 225, 255, 235, 255 };

        if ((anchorA - anchorB).squaredMagnitude() > 0.0004f)
        {
            drawThickScreenLine(sdlRenderer, worldToScreen(anchorA), worldToScreen(anchorB), 4, outerGlow);
            drawThickScreenLine(sdlRenderer, worldToScreen(anchorA), worldToScreen(anchorB), 2, bondCore);
        }

        const Vector2 mid = (anchorA + anchorB) * 0.5f;
        drawFilledCircle(mid, 0.14f, outerGlow);
        drawFilledCircle(mid, 0.075f, SDL_Color{ r, g, b, 255 });
        drawFilledCircle(mid, 0.035f, bondCore);
        return;
    }

    const Vector2 endA = isSyntheticGroundAnchor(bodyA) ? anchorA : bodyA->getPosition();
    const Vector2 endB = isSyntheticGroundAnchor(bodyB) ? anchorB : bodyB->getPosition();

    const SDL_Color beamColor{ 195, 125, 245, 235 };
    const SDL_Color beamCore{ 235, 210, 255, 255 };
    if ((endA - anchorA).squaredMagnitude() > 0.0036f)
    {
        drawThickScreenLine(sdlRenderer, worldToScreen(endA), worldToScreen(anchorA), 4, beamColor);
        drawThickScreenLine(sdlRenderer, worldToScreen(endA), worldToScreen(anchorA), 1, beamCore);
        drawFilledCircle(endA, 0.06f, beamColor);
    }
    if ((anchorA - anchorB).squaredMagnitude() > 0.0016f)
    {
        drawThickScreenLine(sdlRenderer, worldToScreen(anchorA), worldToScreen(anchorB), 3, beamColor);
    }
    if ((endB - anchorB).squaredMagnitude() > 0.0036f)
    {
        drawThickScreenLine(sdlRenderer, worldToScreen(anchorB), worldToScreen(endB), 4, beamColor);
        drawThickScreenLine(sdlRenderer, worldToScreen(anchorB), worldToScreen(endB), 1, beamCore);
        drawFilledCircle(endB, 0.06f, beamColor);
    }
    if (isSyntheticGroundAnchor(bodyA))
    {
        drawGroundAnchorCross(sdlRenderer, worldToScreen(anchorA), beamCore);
    }

    const Vector2 center = worldToScreen(anchorA);
    const int cx = static_cast<int>(center.x);
    const int cy = static_cast<int>(center.y);

    const SDL_Rect plate{ cx - 6, cy - 6, 12, 12 };
    SDL_SetRenderDrawColor(sdlRenderer, 220, 130, 255, 255);
    SDL_RenderFillRect(sdlRenderer, &plate);

    SDL_SetRenderDrawColor(sdlRenderer, 245, 245, 255, 255);
    SDL_RenderDrawRect(sdlRenderer, &plate);
}

void Renderer::drawPrismaticJoint(const PrismaticJoint& joint) const
{
    const Vector2 anchorA = joint.getWorldAnchorA();
    const Vector2 anchorB = joint.getWorldAnchorB();
    const Vector2 axis = joint.getWorldAxis();
    const RigidBody* bodyA = joint.getBodyA();
    const RigidBody* bodyB = joint.getBodyB();

    Vector2 railStart = anchorA;
    Vector2 railEnd = anchorB;
    if (joint.isLimitEnabled())
    {
        railStart = anchorA + axis * joint.getLowerLimit();
        railEnd = anchorA + axis * joint.getUpperLimit();
    }
    else
    {
        float minProj = -1.2f;
        float maxProj = 1.2f;
        if (!isSyntheticGroundAnchor(bodyA))
        {
            const float p = (bodyA->getPosition() - anchorA).dot(axis);
            minProj = std::min(minProj, p);
            maxProj = std::max(maxProj, p);
        }
        if (!isSyntheticGroundAnchor(bodyB))
        {
            const float p = (bodyB->getPosition() - anchorA).dot(axis);
            minProj = std::min(minProj, p);
            maxProj = std::max(maxProj, p);
        }
        railStart = anchorA + axis * minProj;
        railEnd = anchorA + axis * maxProj;
    }

    const Vector2 sStart = worldToScreen(railStart);
    const Vector2 sEnd = worldToScreen(railEnd);
    const SDL_Color railColor{ 140, 195, 245, 240 };
    drawThickScreenLine(sdlRenderer, sStart, sEnd, 3, railColor);

    // Draw end-stop ticks perpendicular to rail axis
    const Vector2 perp(-axis.y, axis.x);
    drawThickScreenLine(
        sdlRenderer,
        worldToScreen(railStart - perp * 0.14f),
        worldToScreen(railStart + perp * 0.14f),
        2,
        railColor
    );
    drawThickScreenLine(
        sdlRenderer,
        worldToScreen(railEnd - perp * 0.14f),
        worldToScreen(railEnd + perp * 0.14f),
        2,
        railColor
    );

    if (!isSyntheticGroundAnchor(bodyA) && (bodyA->getPosition() - anchorA).squaredMagnitude() > 0.0064f)
    {
        drawThickScreenLine(sdlRenderer, worldToScreen(bodyA->getPosition()), worldToScreen(anchorA), 2, SDL_Color{ 115, 165, 220, 210 });
        drawFilledCircle(bodyA->getPosition(), 0.055f, railColor);
    }
    if (!isSyntheticGroundAnchor(bodyB) && (bodyB->getPosition() - anchorB).squaredMagnitude() > 0.0064f)
    {
        drawThickScreenLine(sdlRenderer, worldToScreen(bodyB->getPosition()), worldToScreen(anchorB), 2, SDL_Color{ 100, 235, 255, 220 });
        drawFilledCircle(bodyB->getPosition(), 0.055f, SDL_Color{ 100, 235, 255, 255 });
    }

    const Vector2 sAnchorB = worldToScreen(anchorB);
    SDL_SetRenderDrawColor(sdlRenderer, 100, 235, 255, 255);
    const SDL_Rect sliderBox{
        static_cast<int>(sAnchorB.x) - 5,
        static_cast<int>(sAnchorB.y) - 5,
        10,
        10
    };
    SDL_RenderFillRect(sdlRenderer, &sliderBox);
}

void Renderer::drawPulleyJoint(const PulleyJoint& joint) const
{
    const Vector2 gA = joint.getGroundAnchorA();
    const Vector2 gB = joint.getGroundAnchorB();
    const Vector2 aA = joint.getWorldAnchorA();
    const Vector2 aB = joint.getWorldAnchorB();

    const Vector2 sGA = worldToScreen(gA);
    const Vector2 sGB = worldToScreen(gB);
    const Vector2 sAA = worldToScreen(aA);
    const Vector2 sAB = worldToScreen(aB);

    SDL_SetRenderDrawColor(sdlRenderer, 235, 200, 110, 255);
    SDL_RenderDrawLine(
        sdlRenderer,
        static_cast<int>(sAA.x),
        static_cast<int>(sAA.y),
        static_cast<int>(sGA.x),
        static_cast<int>(sGA.y)
    );
    SDL_RenderDrawLine(
        sdlRenderer,
        static_cast<int>(sGA.x),
        static_cast<int>(sGA.y),
        static_cast<int>(sGB.x),
        static_cast<int>(sGB.y)
    );
    SDL_RenderDrawLine(
        sdlRenderer,
        static_cast<int>(sGB.x),
        static_cast<int>(sGB.y),
        static_cast<int>(sAB.x),
        static_cast<int>(sAB.y)
    );

    drawFilledCircle(gA, 0.10f, SDL_Color{ 240, 175, 70, 255 });
    drawFilledCircle(gB, 0.10f, SDL_Color{ 240, 175, 70, 255 });
    drawFilledCircle(aA, 0.06f, SDL_Color{ 255, 225, 130, 255 });
    drawFilledCircle(aB, 0.06f, SDL_Color{ 255, 225, 130, 255 });
}

void Renderer::drawGearJoint(const GearJoint& joint) const
{
    const Vector2 p1 = joint.getAnchor1();
    const Vector2 p2 = joint.getAnchor2();
    const Vector2 s1 = worldToScreen(p1);
    const Vector2 s2 = worldToScreen(p2);

    SDL_SetRenderDrawColor(sdlRenderer, 255, 150, 220, 255);
    SDL_RenderDrawLine(
        sdlRenderer,
        static_cast<int>(s1.x),
        static_cast<int>(s1.y),
        static_cast<int>(s2.x),
        static_cast<int>(s2.y)
    );

    drawFilledCircle(p1, 0.08f, SDL_Color{ 255, 150, 220, 255 });
    drawFilledCircle(p2, 0.08f, SDL_Color{ 255, 150, 220, 255 });
}

void Renderer::drawWheelJoint(const WheelJoint& joint) const
{
    const Vector2 chassisPt = joint.getWorldAnchorA();
    const Vector2 wheelPt = joint.getWorldAnchorB();
    const RigidBody* bodyA = joint.getBodyA();
    const SDL_Color strutColor{ 110, 230, 255, 240 };

    if (!isSyntheticGroundAnchor(bodyA) && (bodyA->getPosition() - chassisPt).squaredMagnitude() > 0.0064f)
    {
        drawThickScreenLine(sdlRenderer, worldToScreen(bodyA->getPosition()), worldToScreen(chassisPt), 3, strutColor);
        drawFilledCircle(bodyA->getPosition(), 0.055f, strutColor);
    }

    const Vector2 sA = worldToScreen(chassisPt);
    const Vector2 sB = worldToScreen(wheelPt);
    drawThickScreenLine(sdlRenderer, sA, sB, 3, strutColor);

    const SDL_Color hubColor = joint.isMotorEnabled()
        ? SDL_Color{ 90, 240, 190, 255 }
        : SDL_Color{ 140, 210, 255, 255 };
    drawFilledCircle(wheelPt, 0.085f, hubColor);
}

void Renderer::drawSoftBody(const SoftBody& softBody) const
{
    const auto& particles = softBody.getParticles();
    const auto& constraints = softBody.getDistanceConstraints();

    if (softBody.isClosedShape())
    {
        const auto& boundary = softBody.getBoundaryIndices();
        if (boundary.size() >= 3)
        {
            const Vector2 center = softBody.getCenterOfMass();
            const Vector2 sCenter = worldToScreen(center);
            const std::size_t n = boundary.size();

            std::vector<SDL_Vertex> verts(n + 1);
            verts[0].position = SDL_FPoint{ sCenter.x, sCenter.y };
            verts[0].color = SDL_Color{ 255, 130, 175, 110 };
            verts[0].tex_coord = SDL_FPoint{ 0.0f, 0.0f };

            std::vector<int> indices;
            indices.reserve(n * 3);

            for (std::size_t i = 0; i < n; ++i)
            {
                const Vector2 sPt = worldToScreen(particles[boundary[i]].position);
                verts[i + 1].position = SDL_FPoint{ sPt.x, sPt.y };
                verts[i + 1].color = SDL_Color{ 255, 130, 175, 110 };
                verts[i + 1].tex_coord = SDL_FPoint{ 0.0f, 0.0f };

                indices.push_back(0);
                indices.push_back(static_cast<int>(i + 1));
                indices.push_back(static_cast<int>(((i + 1) % n) + 1));
            }

            SDL_RenderGeometry(
                sdlRenderer,
                nullptr,
                verts.data(),
                static_cast<int>(verts.size()),
                indices.data(),
                static_cast<int>(indices.size())
            );
        }
    }

    SDL_SetRenderDrawColor(sdlRenderer, 245, 165, 200, 220);
    for (const SoftBodyDistanceConstraint& c : constraints)
    {
        const Vector2 sA = worldToScreen(particles[c.indexA].position);
        const Vector2 sB = worldToScreen(particles[c.indexB].position);
        SDL_RenderDrawLine(
            sdlRenderer,
            static_cast<int>(sA.x),
            static_cast<int>(sA.y),
            static_cast<int>(sB.x),
            static_cast<int>(sB.y)
        );
    }

    for (const SoftBodyParticle& p : particles)
    {
        const SDL_Color nodeColor = (p.inverseMass <= 0.0f)
            ? SDL_Color{ 255, 100, 100, 255 }
            : SDL_Color{ 255, 210, 140, 255 };
        drawFilledCircle(p.position, std::max(p.radius, 0.045f), nodeColor);
    }
}

void Renderer::drawFluidVolume(
    const PhysicsWorld::FluidVolume& volume,
    float animTimeSeconds
) const
{
    const Vector2 sMin = worldToScreen(volume.bounds.min);
    const Vector2 sMax = worldToScreen(volume.bounds.max);
    const SDL_Rect rect{
        static_cast<int>(std::floor(sMin.x)),
        static_cast<int>(std::floor(sMin.y)),
        std::max(2, static_cast<int>(std::ceil(sMax.x - sMin.x))),
        std::max(2, static_cast<int>(std::ceil(sMax.y - sMin.y)))
    };

    if (volume.enableBuoyancy)
    {
        SDL_SetRenderDrawColor(sdlRenderer, 36, 138, 215, 62);
    }
    else
    {
        SDL_SetRenderDrawColor(sdlRenderer, 140, 185, 235, 36);
    }
    SDL_RenderFillRect(sdlRenderer, &rect);

    const SDL_Color borderCol = volume.enableBuoyancy
        ? SDL_Color{ 85, 200, 255, 210 }
        : SDL_Color{ 165, 210, 255, 145 };
    SDL_SetRenderDrawColor(sdlRenderer, borderCol.r, borderCol.g, borderCol.b, borderCol.a);
    SDL_RenderDrawRect(sdlRenderer, &rect);

    if (volume.enableBuoyancy)
    {
        // Subtle animated top wave meniscus across the water surface.
        const int segments = 24;
        const float widthM = volume.bounds.max.x - volume.bounds.min.x;
        SDL_SetRenderDrawColor(sdlRenderer, 145, 230, 255, 220);
        for (int i = 0; i < segments; ++i)
        {
            const float x0 = volume.bounds.min.x + widthM * (static_cast<float>(i) / segments);
            const float x1 = volume.bounds.min.x + widthM * (static_cast<float>(i + 1) / segments);
            const float y0 = volume.bounds.min.y +
                0.03f * std::sin(x0 * 2.2f + animTimeSeconds * 3.5f);
            const float y1 = volume.bounds.min.y +
                0.03f * std::sin(x1 * 2.2f + animTimeSeconds * 3.5f);
            const Vector2 p0 = worldToScreen(Vector2(x0, y0));
            const Vector2 p1 = worldToScreen(Vector2(x1, y1));
            SDL_RenderDrawLine(
                sdlRenderer,
                static_cast<int>(p0.x),
                static_cast<int>(p0.y),
                static_cast<int>(p1.x),
                static_cast<int>(p1.y)
            );
        }
    }

    const float flowMag = volume.flowVelocity.magnitude();
    if (flowMag > 0.1f)
    {
        const Vector2 dir = volume.flowVelocity / flowMag;
        const Vector2 perp(-dir.y, dir.x);
        const float midY = 0.5f * (volume.bounds.min.y + volume.bounds.max.y);
        const float minX = volume.bounds.min.x + 0.8f;
        const float maxX = volume.bounds.max.x - 0.8f;
        const float stepX = 1.8f;
        const float shift = std::fmod(animTimeSeconds * 1.4f, stepX);

        SDL_SetRenderDrawColor(sdlRenderer, 180, 235, 255, 165);
        for (float wx = minX + shift; wx <= maxX; wx += stepX)
        {
            const Vector2 base(wx, midY);
            const Vector2 tip = base + dir * 0.55f;
            const Vector2 h1 = tip - dir * 0.16f + perp * 0.10f;
            const Vector2 h2 = tip - dir * 0.16f - perp * 0.10f;
            const Vector2 sB = worldToScreen(base);
            const Vector2 sT = worldToScreen(tip);
            const Vector2 s1 = worldToScreen(h1);
            const Vector2 s2 = worldToScreen(h2);
            SDL_RenderDrawLine(sdlRenderer, static_cast<int>(sB.x), static_cast<int>(sB.y), static_cast<int>(sT.x), static_cast<int>(sT.y));
            SDL_RenderDrawLine(sdlRenderer, static_cast<int>(sT.x), static_cast<int>(sT.y), static_cast<int>(s1.x), static_cast<int>(s1.y));
            SDL_RenderDrawLine(sdlRenderer, static_cast<int>(sT.x), static_cast<int>(sT.y), static_cast<int>(s2.x), static_cast<int>(s2.y));
        }
    }
}

void Renderer::drawFluidVolumeSelection(
    const PhysicsWorld::FluidVolume& volume
) const
{
    const Vector2 tl = volume.bounds.min;
    const Vector2 br = volume.bounds.max;
    const Vector2 tr(br.x, tl.y);
    const Vector2 bl(tl.x, br.y);
    const Vector2 mid = (tl + br) * 0.5f;

    const SDL_Color hiCol{ 115, 240, 255, 245 };
    drawLineWorld(tl, tr, hiCol);
    drawLineWorld(tr, br, hiCol);
    drawLineWorld(br, bl, hiCol);
    drawLineWorld(bl, tl, hiCol);

    const std::array<Vector2, 4> corners{ tl, tr, br, bl };
    for (const Vector2& c : corners)
    {
        drawFilledCircle(c, 0.12f, SDL_Color{ 18, 26, 36, 245 });
        drawFilledCircle(c, 0.085f, hiCol);
    }

    drawFilledCircle(mid, 0.11f, SDL_Color{ 18, 26, 36, 245 });
    drawFilledCircle(mid, 0.075f, SDL_Color{ 255, 210, 90, 255 });
}

void Renderer::drawTerrainSketchPreview(
    const std::vector<Vector2>& points,
    const Vector2* cursorWorld,
    bool closedLoop
) const
{
    if (points.empty())
    {
        return;
    }

    const SDL_Color lineCol{ 72, 235, 190, 235 };
    const SDL_Color previewCol{ 125, 245, 215, 145 };
    for (std::size_t i = 0; i + 1 < points.size(); ++i)
    {
        drawLineWorld(points[i], points[i + 1], lineCol);
    }
    if (cursorWorld != nullptr)
    {
        drawLineWorld(points.back(), *cursorWorld, previewCol);
        if (closedLoop && points.size() >= 2)
        {
            drawLineWorld(*cursorWorld, points.front(), SDL_Color{ 125, 245, 215, 90 });
        }
    }
    else if (closedLoop && points.size() >= 3)
    {
        drawLineWorld(points.back(), points.front(), lineCol);
    }

    for (std::size_t i = 0; i < points.size(); ++i)
    {
        drawFilledCircle(points[i], (i == 0) ? 0.085f : 0.06f, (i == 0) ? SDL_Color{ 255, 210, 95, 255 } : lineCol);
    }
}

void Renderer::drawSliceLinePreview(
    const Vector2& startWorld,
    const Vector2& endWorld,
    float alphaFactor
) const
{
    const float clampedAlpha = std::clamp(alphaFactor, 0.0f, 1.0f);
    if (clampedAlpha <= 0.01f)
    {
        return;
    }
    const Vector2 delta = endWorld - startWorld;
    const float len = delta.magnitude();
    if (len <= 1e-4f)
    {
        drawFilledCircle(startWorld, 0.07f, SDL_Color{ 255, 95, 165, static_cast<Uint8>(235 * clampedAlpha) });
        return;
    }
    const Vector2 perp = Vector2(-delta.y, delta.x) * (0.035f / len);
    const SDL_Color outerCol{ 255, 70, 155, static_cast<Uint8>(190 * clampedAlpha) };
    const SDL_Color coreCol{ 255, 235, 245, static_cast<Uint8>(255 * clampedAlpha) };

    drawLineWorld(startWorld + perp, endWorld + perp, outerCol);
    drawLineWorld(startWorld - perp, endWorld - perp, outerCol);
    drawLineWorld(startWorld, endWorld, coreCol);
    drawFilledCircle(startWorld, 0.065f, outerCol);
    drawFilledCircle(endWorld, 0.065f, coreCol);
}

void Renderer::drawCutJointRemnant(const PhysicsWorld::CutJointRemnant& remnant) const
{
    if (sdlRenderer == nullptr || (!remnant.persistent && remnant.duration <= 0.0f))
    {
        return;
    }

    const float remaining = remnant.duration - remnant.age;
    if (!remnant.persistent && remaining <= 0.0f)
    {
        return;
    }

    const float fade = remnant.persistent
        ? 1.0f
        : std::clamp(remaining / 0.55f, 0.0f, 1.0f);
    const Uint8 alpha = static_cast<Uint8>(255.0f * fade);

    const Vector2 worldA = remnant.bodyA != nullptr
        ? remnant.bodyA->getWorldPoint(remnant.localAnchorA)
        : remnant.cutPoint;
    const Vector2 worldB = remnant.bodyB != nullptr
        ? remnant.bodyB->getWorldPoint(remnant.localAnchorB)
        : remnant.cutPoint;

    auto drawSpringHalf = [&](const Vector2& startW, const Vector2& endW)
    {
        const Vector2 delta = endW - startW;
        const float len = delta.magnitude();
        const Vector2 sA = worldToScreen(startW);
        const Vector2 sB = worldToScreen(endW);
        const SDL_Color springCol{ 255, 200, 90, alpha };
        const SDL_Color endCol{ 255, 215, 100, alpha };

        if (len > 0.06f)
        {
            const Vector2 axis = delta * (1.0f / len);
            const Vector2 perp(-axis.y, axis.x);
            constexpr int kCoils = 5;
            constexpr float kAmplitude = 0.09f;

            Vector2 prev = startW;
            const Vector2 leadEnd = startW + axis * (len * 0.14f);
            drawThickScreenLine(sdlRenderer, worldToScreen(prev), worldToScreen(leadEnd), 2, springCol);
            prev = leadEnd;

            const float coilSpan = len * 0.72f;
            for (int i = 0; i < kCoils; ++i)
            {
                const float tMid = (static_cast<float>(i) + 0.5f) / static_cast<float>(kCoils);
                const float sign = (i % 2 == 0) ? 1.0f : -1.0f;
                const Vector2 peak = leadEnd + axis * (coilSpan * tMid) + perp * (kAmplitude * sign);
                drawThickScreenLine(sdlRenderer, worldToScreen(prev), worldToScreen(peak), 2, springCol);
                prev = peak;
            }
            const Vector2 tailStart = leadEnd + axis * coilSpan;
            drawThickScreenLine(sdlRenderer, worldToScreen(prev), worldToScreen(tailStart), 2, springCol);
            drawThickScreenLine(sdlRenderer, worldToScreen(tailStart), sB, 2, springCol);
        }
        else
        {
            drawThickScreenLine(sdlRenderer, sA, sB, 2, springCol);
        }

        drawFilledCircle(startW, 0.055f, endCol);
        drawFilledCircle(endW, 0.045f, SDL_Color{ 255, 130, 110, alpha });
    };

    switch (remnant.kind)
    {
        case PhysicsWorld::CutJointRemnant::Kind::Spring:
        {
            if (remnant.bodyA != nullptr)
            {
                drawSpringHalf(worldA, remnant.freeEndA);
            }
            if (remnant.bodyB != nullptr)
            {
                drawSpringHalf(worldB, remnant.freeEndB);
            }
            break;
        }
        case PhysicsWorld::CutJointRemnant::Kind::Rod:
        case PhysicsWorld::CutJointRemnant::Kind::Beam:
        {
            const SDL_Color lineCol = (remnant.kind == PhysicsWorld::CutJointRemnant::Kind::Beam)
                ? SDL_Color{ 245, 185, 115, alpha }
                : SDL_Color{ 185, 210, 235, alpha };
            const SDL_Color tipCol{ 255, 135, 115, alpha };
            if (remnant.bodyA != nullptr)
            {
                drawThickScreenLine(sdlRenderer, worldToScreen(worldA), worldToScreen(remnant.freeEndA), 3, lineCol);
                drawFilledCircle(worldA, 0.055f, lineCol);
                drawFilledCircle(remnant.freeEndA, 0.045f, tipCol);
            }
            if (remnant.bodyB != nullptr)
            {
                drawThickScreenLine(sdlRenderer, worldToScreen(worldB), worldToScreen(remnant.freeEndB), 3, lineCol);
                drawFilledCircle(worldB, 0.055f, lineCol);
                drawFilledCircle(remnant.freeEndB, 0.045f, tipCol);
            }
            break;
        }
        case PhysicsWorld::CutJointRemnant::Kind::PulleyRope:
        {
            const SDL_Color ropeCol{ 235, 200, 110, alpha };
            const SDL_Color pulleyCol{ 240, 175, 70, alpha };
            const SDL_Color cutTipCol{ 255, 125, 125, alpha };

            if (remnant.bodyA != nullptr)
            {
                if (remnant.stageA >= 2)
                {
                    drawThickScreenLine(sdlRenderer, worldToScreen(worldA), worldToScreen(remnant.groundA), 3, ropeCol);
                    drawThickScreenLine(sdlRenderer, worldToScreen(remnant.groundA), worldToScreen(remnant.groundB), 3, ropeCol);
                    drawThickScreenLine(sdlRenderer, worldToScreen(remnant.groundB), worldToScreen(remnant.freeEndA), 3, ropeCol);
                }
                else if (remnant.stageA == 1)
                {
                    drawThickScreenLine(sdlRenderer, worldToScreen(worldA), worldToScreen(remnant.groundA), 3, ropeCol);
                    drawThickScreenLine(sdlRenderer, worldToScreen(remnant.groundA), worldToScreen(remnant.freeEndA), 3, ropeCol);
                }
                else
                {
                    drawThickScreenLine(sdlRenderer, worldToScreen(worldA), worldToScreen(remnant.freeEndA), 3, ropeCol);
                }
                drawFilledCircle(worldA, 0.055f, ropeCol);
                drawFilledCircle(remnant.freeEndA, 0.045f, cutTipCol);
            }

            if (remnant.bodyB != nullptr)
            {
                if (remnant.stageB >= 2)
                {
                    drawThickScreenLine(sdlRenderer, worldToScreen(worldB), worldToScreen(remnant.groundB), 3, ropeCol);
                    drawThickScreenLine(sdlRenderer, worldToScreen(remnant.groundB), worldToScreen(remnant.groundA), 3, ropeCol);
                    drawThickScreenLine(sdlRenderer, worldToScreen(remnant.groundA), worldToScreen(remnant.freeEndB), 3, ropeCol);
                }
                else if (remnant.stageB == 1)
                {
                    drawThickScreenLine(sdlRenderer, worldToScreen(worldB), worldToScreen(remnant.groundB), 3, ropeCol);
                    drawThickScreenLine(sdlRenderer, worldToScreen(remnant.groundB), worldToScreen(remnant.freeEndB), 3, ropeCol);
                }
                else
                {
                    drawThickScreenLine(sdlRenderer, worldToScreen(worldB), worldToScreen(remnant.freeEndB), 3, ropeCol);
                }
                drawFilledCircle(worldB, 0.055f, ropeCol);
                drawFilledCircle(remnant.freeEndB, 0.045f, cutTipCol);
            }

            drawFilledCircle(remnant.groundA, 0.10f, pulleyCol);
            drawFilledCircle(remnant.groundB, 0.10f, pulleyCol);
            drawGroundAnchorCross(sdlRenderer, worldToScreen(remnant.groundA), SDL_Color{ 40, 40, 50, alpha });
            drawGroundAnchorCross(sdlRenderer, worldToScreen(remnant.groundB), SDL_Color{ 40, 40, 50, alpha });
            break;
        }
    }

    if (remnant.age < 0.45f)
    {
        const float burstT = remnant.age / 0.45f;
        const Uint8 sparkAlpha = static_cast<Uint8>(255.0f * (1.0f - burstT) * fade);
        const SDL_Color sparkCol{ 255, 165, 220, sparkAlpha };
        const float r = 0.05f + 0.34f * burstT;
        for (int i = 0; i < 6; ++i)
        {
            const float angle = (kTwoPi / 6.0f) * static_cast<float>(i) + burstT * 1.4f;
            const Vector2 dir(std::cos(angle), std::sin(angle));
            drawLineWorld(remnant.cutPoint + dir * (r * 0.45f), remnant.cutPoint + dir * r, sparkCol);
        }
        drawFilledCircle(remnant.cutPoint, 0.055f * (1.0f - burstT), SDL_Color{ 255, 240, 250, sparkAlpha });
    }
}

void Renderer::drawSPHFluid(const SPHFluid& sph, float animTimeSeconds) const
{
    if (sdlRenderer == nullptr || sph.empty())
    {
        return;
    }

    const float baseR = sph.getParticleRadius();
    const float pulse = 0.5f + 0.5f * std::sin(animTimeSeconds * 3.8f);
    const auto& particles = sph.getParticles();

    // Pass 1: Continuous translucent sheet merging neighboring droplets (seamless liquid body!)
    for (const SPHParticle& p : particles)
    {
        if (p.material == SPHMaterial::Sand)
        {
            continue;
        }
        if (p.material == SPHMaterial::Water)
        {
            // Clear translucent pale-blue/aqua water matching realistic glass-tank clarity
            drawFilledCircle(p.position, baseR * 2.55f, SDL_Color{ 148, 212, 245, 76 });
        }
        else if (p.material == SPHMaterial::Oil)
        {
            // Smooth rich golden-yellow oil sheet floating distinctly over clear water
            drawFilledCircle(p.position, baseR * 2.45f, SDL_Color{ 238, 184, 18, 108 });
        }
        else if (p.material == SPHMaterial::Lava)
        {
            // Thick molten deep crimson outer crust glow
            const float heatT = std::clamp((p.temperature - 300.0f) / 750.0f, 0.0f, 1.0f);
            drawFilledCircle(
                p.position,
                baseR * 2.65f,
                SDL_Color{
                    static_cast<Uint8>(135 + 65 * heatT),
                    static_cast<Uint8>(20 + 25 * heatT),
                    10,
                    static_cast<Uint8>(122 + 24 * pulse)
                }
            );
        }
    }

    // Pass 2: Seamless mid-body liquid fill (no hard dark dot edges)
    for (const SPHParticle& p : particles)
    {
        const float jitter = (static_cast<float>(p.colorVariant) / 255.0f - 0.5f);
        switch (p.material)
        {
            case SPHMaterial::Water:
            {
                const float speedT = std::clamp(p.velocity.magnitude() / 7.5f, 0.0f, 1.0f);
                const SDL_Color bodyCol{
                    static_cast<Uint8>(std::clamp(172.0f + 50.0f * speedT + jitter * 12.0f, 0.0f, 255.0f)),
                    static_cast<Uint8>(std::clamp(224.0f + 24.0f * speedT + jitter * 10.0f, 0.0f, 255.0f)),
                    250,
                    128
                };
                drawFilledCircle(p.position, baseR * 1.55f, bodyCol);
                if (speedT > 0.25f)
                {
                    drawFilledCircle(
                        p.position + Vector2(-baseR * 0.35f, -baseR * 0.35f),
                        baseR * 0.52f,
                        SDL_Color{ 240, 252, 255, 130 }
                    );
                }
                break;
            }
            case SPHMaterial::Oil:
            {
                const SDL_Color golden{
                    static_cast<Uint8>(std::clamp(242.0f + jitter * 16.0f, 0.0f, 255.0f)),
                    static_cast<Uint8>(std::clamp(186.0f + jitter * 22.0f, 0.0f, 255.0f)),
                    static_cast<Uint8>(std::clamp(22.0f + jitter * 14.0f, 0.0f, 255.0f)),
                    178
                };
                drawFilledCircle(p.position, baseR * 1.50f, golden);
                // Warm bright yellow sheen glint
                if ((p.colorVariant & 3U) == 0U)
                {
                    drawFilledCircle(
                        p.position + Vector2(-baseR * 0.28f, -baseR * 0.30f),
                        baseR * 0.45f,
                        SDL_Color{ 255, 238, 128, 150 }
                    );
                }
                // Flickering flames when oil catches fire from lava!
                if (p.burning)
                {
                    const float sway = std::sin(animTimeSeconds * 16.0f + p.colorVariant * 0.2f) * baseR * 0.6f;
                    const Vector2 tip = p.position + Vector2(sway, -baseR * (4.2f + 1.4f * pulse));
                    drawThickScreenLine(sdlRenderer, worldToScreen(p.position), worldToScreen(tip), 3, SDL_Color{ 255, 92, 16, 215 });
                    drawFilledCircle(p.position + Vector2(0.0f, -baseR * 1.2f), baseR * 0.9f, SDL_Color{ 255, 224, 78, 220 });
                }
                break;
            }
            case SPHMaterial::Lava:
            {
                const float heatT = std::clamp((p.temperature - 300.0f) / 750.0f, 0.0f, 1.0f);
                const float wave = 0.5f + 0.5f * std::sin(animTimeSeconds * 3.1f + p.colorVariant * 0.09f);
                // Dense red-orange magma body + glowing yellow incandescent vein cores
                const SDL_Color magma{
                    static_cast<Uint8>(195 + 60 * heatT),
                    static_cast<Uint8>(38 + 68 * heatT * wave),
                    static_cast<Uint8>(8 + 16 * heatT),
                    242
                };
                drawFilledCircle(p.position, baseR * 1.55f, magma);
                if (heatT > 0.25f)
                {
                    drawFilledCircle(
                        p.position,
                        baseR * (0.68f + 0.28f * wave),
                        SDL_Color{
                            255,
                            static_cast<Uint8>(std::clamp(165.0f + 78.0f * wave * heatT, 0.0f, 255.0f)),
                            static_cast<Uint8>(std::clamp(25.0f + 55.0f * heatT, 0.0f, 255.0f)),
                            235
                        }
                    );
                }
                break;
            }
            case SPHMaterial::Sand:
            {
                const SDL_Color grain{
                    static_cast<Uint8>(std::clamp(218.0f + jitter * 36.0f, 0.0f, 255.0f)),
                    static_cast<Uint8>(std::clamp(182.0f + jitter * 32.0f, 0.0f, 255.0f)),
                    static_cast<Uint8>(std::clamp(112.0f + jitter * 26.0f, 0.0f, 255.0f)),
                    255
                };
                drawFilledCircle(p.position, baseR * 1.02f, grain);
                break;
            }
        }
    }
}

void Renderer::drawMagneticField(
    const PhysicsWorld::MagneticField& field,
    float animTimeSeconds,
    bool selected
) const
{
    if (sdlRenderer == nullptr)
    {
        return;
    }

    const float minX = std::min(field.bounds.min.x, field.bounds.max.x);
    const float maxX = std::max(field.bounds.min.x, field.bounds.max.x);
    const float minY = std::min(field.bounds.min.y, field.bounds.max.y);
    const float maxY = std::max(field.bounds.min.y, field.bounds.max.y);

    const Vector2 sMin = worldToScreen(Vector2(minX, minY));
    const Vector2 sMax = worldToScreen(Vector2(maxX, maxY));
    const int rx = static_cast<int>(std::min(sMin.x, sMax.x));
    const int ry = static_cast<int>(std::min(sMin.y, sMax.y));
    const int rw = std::max(1, static_cast<int>(std::fabs(sMax.x - sMin.x)));
    const int rh = std::max(1, static_cast<int>(std::fabs(sMax.y - sMin.y)));
    const SDL_Rect rect{ rx, ry, rw, rh };

    const bool outOfScreen = field.strengthB >= 0.0f;
    const float pulse = 0.5f + 0.5f * std::sin(animTimeSeconds * 3.0f);
    const Uint8 fillAlpha = field.enabled ? static_cast<Uint8>(34 + 14 * pulse) : 14;
    const SDL_Color fillCol = outOfScreen
        ? SDL_Color{ 118, 92, 235, fillAlpha }
        : SDL_Color{ 195, 78, 198, fillAlpha };
    const SDL_Color borderCol = selected
        ? SDL_Color{ 255, 224, 102, 255 }
        : (outOfScreen
            ? SDL_Color{ 148, 128, 255, static_cast<Uint8>(field.enabled ? 210 : 100) }
            : SDL_Color{ 228, 118, 232, static_cast<Uint8>(field.enabled ? 210 : 100) });

    SDL_SetRenderDrawBlendMode(sdlRenderer, SDL_BLENDMODE_BLEND);
    SDL_SetRenderDrawColor(sdlRenderer, fillCol.r, fillCol.g, fillCol.b, fillCol.a);
    SDL_RenderFillRect(sdlRenderer, &rect);

    SDL_SetRenderDrawColor(sdlRenderer, borderCol.r, borderCol.g, borderCol.b, borderCol.a);
    SDL_RenderDrawRect(sdlRenderer, &rect);
    if (selected)
    {
        const SDL_Rect outer{ rx - 2, ry - 2, rw + 4, rh + 4 };
        SDL_RenderDrawRect(sdlRenderer, &outer);
    }

    // Draw standard physics B-field glyphs: dot-in-circle (out of page) or cross-in-circle (into page)
    const float spacing = 1.25f;
    const float glyphR = 0.14f;
    for (float y = minY + spacing * 0.5f; y < maxY - 0.1f; y += spacing)
    {
        for (float x = minX + spacing * 0.5f; x < maxX - 0.1f; x += spacing)
        {
            const Vector2 c(x, y);
            const Vector2 sc = worldToScreen(c);
            const int sr = std::max(4, static_cast<int>(glyphR * pixelsPerUnit));
            const int cx = static_cast<int>(sc.x);
            const int cy = static_cast<int>(sc.y);

            SDL_SetRenderDrawColor(sdlRenderer, borderCol.r, borderCol.g, borderCol.b, static_cast<Uint8>(field.enabled ? 175 : 75));
            for (int seg = 0; seg < 12; ++seg)
            {
                const float a0 = kTwoPi * (static_cast<float>(seg) / 12.0f);
                const float a1 = kTwoPi * (static_cast<float>(seg + 1) / 12.0f);
                SDL_RenderDrawLine(
                    sdlRenderer,
                    cx + static_cast<int>(std::cos(a0) * sr),
                    cy + static_cast<int>(std::sin(a0) * sr),
                    cx + static_cast<int>(std::cos(a1) * sr),
                    cy + static_cast<int>(std::sin(a1) * sr)
                );
            }
            if (outOfScreen)
            {
                drawFilledCircle(c, 0.04f, borderCol);
            }
            else
            {
                const int cr = std::max(2, sr - 2);
                SDL_RenderDrawLine(sdlRenderer, cx - cr, cy - cr, cx + cr, cy + cr);
                SDL_RenderDrawLine(sdlRenderer, cx - cr, cy + cr, cx + cr, cy - cr);
            }
        }
    }
}

void Renderer::drawChargeBadge(const RigidBody& body) const
{
    if (sdlRenderer == nullptr)
    {
        return;
    }
    const float q = body.getElectricCharge();
    if (std::fabs(q) <= 1e-3f)
    {
        return;
    }

    const bool positive = (q > 0.0f);
    const SDL_Color ringCol = positive
        ? SDL_Color{ 255, 92, 92, 225 }
        : SDL_Color{ 64, 198, 255, 225 };
    const SDL_Color glowCol = positive
        ? SDL_Color{ 255, 92, 92, 68 }
        : SDL_Color{ 64, 198, 255, 68 };

    const Vector2 pos = body.getPosition();
    const float ringR = body.getBoundingRadius() + 0.14f;
    drawFilledCircle(pos, ringR, glowCol);

    const Vector2 sp = worldToScreen(pos);
    const int sr = std::max(6, static_cast<int>(ringR * pixelsPerUnit));
    const int cx = static_cast<int>(sp.x);
    const int cy = static_cast<int>(sp.y);
    SDL_SetRenderDrawBlendMode(sdlRenderer, SDL_BLENDMODE_BLEND);
    SDL_SetRenderDrawColor(sdlRenderer, ringCol.r, ringCol.g, ringCol.b, ringCol.a);
    for (int seg = 0; seg < 24; ++seg)
    {
        const float a0 = kTwoPi * (static_cast<float>(seg) / 24.0f);
        const float a1 = kTwoPi * (static_cast<float>(seg + 1) / 24.0f);
        SDL_RenderDrawLine(
            sdlRenderer,
            cx + static_cast<int>(std::cos(a0) * sr),
            cy + static_cast<int>(std::sin(a0) * sr),
            cx + static_cast<int>(std::cos(a1) * sr),
            cy + static_cast<int>(std::sin(a1) * sr)
        );
    }

    // Crisp '+' or '-' badge at body center
    SDL_SetRenderDrawColor(sdlRenderer, 255, 255, 255, 245);
    SDL_RenderDrawLine(sdlRenderer, cx - 5, cy, cx + 5, cy);
    SDL_RenderDrawLine(sdlRenderer, cx - 5, cy + 1, cx + 5, cy + 1);
    if (positive)
    {
        SDL_RenderDrawLine(sdlRenderer, cx, cy - 5, cx, cy + 5);
        SDL_RenderDrawLine(sdlRenderer, cx + 1, cy - 5, cx + 1, cy + 5);
    }
}

void Renderer::drawCoulombLinks(const PhysicsWorld& world) const
{
    if (sdlRenderer == nullptr || world.getCoulombConstant() <= 0.0f)
    {
        return;
    }

    const auto& bodies = world.getBodies();
    const std::size_t n = bodies.size();
    for (std::size_t i = 0; i < n; ++i)
    {
        const RigidBody* a = bodies[i];
        if (a == nullptr || std::fabs(a->getElectricCharge()) <= 1e-3f) continue;
        for (std::size_t j = i + 1; j < n; ++j)
        {
            const RigidBody* b = bodies[j];
            if (b == nullptr || std::fabs(b->getElectricCharge()) <= 1e-3f) continue;
            const Vector2 diff = b->getPosition() - a->getPosition();
            const float dist = diff.magnitude();
            if (dist > 14.0f || dist < 0.05f) continue;

            const bool repel = (a->getElectricCharge() * b->getElectricCharge()) > 0.0f;
            const float fade = std::clamp(1.0f - dist / 14.0f, 0.0f, 1.0f);
            const Uint8 alpha = static_cast<Uint8>(130.0f * fade);
            const SDL_Color lineCol = repel
                ? SDL_Color{ 255, 110, 96, alpha }
                : SDL_Color{ 98, 206, 255, alpha };
            drawLineWorld(a->getPosition(), b->getPosition(), lineCol);
        }
    }
}

void Renderer::drawPortalPair(
    const PhysicsWorld::PortalPair& portal,
    float animTimeSeconds
) const
{
    if (sdlRenderer == nullptr)
    {
        return;
    }

    const float flash = std::clamp(portal.flashTimer / 0.35f, 0.0f, 1.0f);
    const float pulse = 0.5f + 0.5f * std::sin(animTimeSeconds * 5.0f);

    // Subtle link line between linked portals
    drawLineWorld(
        portal.centerA,
        portal.centerB,
        SDL_Color{ 185, 195, 255, static_cast<Uint8>(portal.enabled ? (52 + 75 * flash) : 24) }
    );

    auto drawGate = [&](const Vector2& center, const Vector2& normalRaw, float halfLen, SDL_Color baseCol)
    {
        const Vector2 n = (normalRaw.squaredMagnitude() > 1e-6f) ? normalRaw.normalized() : Vector2(1.0f, 0.0f);
        const Vector2 t(-n.y, n.x);
        const Vector2 p0 = center - t * halfLen;
        const Vector2 p1 = center + t * halfLen;

        const Uint8 coreR = static_cast<Uint8>(std::min(255.0f, baseCol.r + (255 - baseCol.r) * flash));
        const Uint8 coreG = static_cast<Uint8>(std::min(255.0f, baseCol.g + (255 - baseCol.g) * flash));
        const Uint8 coreB = static_cast<Uint8>(std::min(255.0f, baseCol.b + (255 - baseCol.b) * flash));
        const Uint8 outerAlpha = portal.enabled ? static_cast<Uint8>(110 + 55 * pulse + 80 * flash) : 45;

        const SDL_Color outerCol{ baseCol.r, baseCol.g, baseCol.b, outerAlpha };
        const SDL_Color coreCol{ coreR, coreG, coreB, static_cast<Uint8>(portal.enabled ? 245 : 95) };

        drawThickScreenLine(sdlRenderer, worldToScreen(p0 - n * 0.07f), worldToScreen(p1 - n * 0.07f), 5, outerCol);
        drawThickScreenLine(sdlRenderer, worldToScreen(p0 + n * 0.07f), worldToScreen(p1 + n * 0.07f), 5, outerCol);
        drawThickScreenLine(sdlRenderer, worldToScreen(p0), worldToScreen(p1), 3, coreCol);

        drawFilledCircle(p0, 0.09f, coreCol);
        drawFilledCircle(p1, 0.09f, coreCol);

        // Exit-normal chevron arrow
        const Vector2 tip = center + n * 0.45f;
        drawLineWorld(center, tip, coreCol);
        drawLineWorld(tip, tip - n * 0.16f + t * 0.12f, coreCol);
        drawLineWorld(tip, tip - n * 0.16f - t * 0.12f, coreCol);
    };

    drawGate(portal.centerA, portal.normalA, portal.halfLengthA, SDL_Color{ 52, 198, 255, 255 });
    drawGate(portal.centerB, portal.normalB, portal.halfLengthB, SDL_Color{ 255, 148, 48, 255 });
}

void Renderer::drawTimeZone(
    const PhysicsWorld::TimeZone& zone,
    float animTimeSeconds
) const
{
    if (sdlRenderer == nullptr)
    {
        return;
    }

    const float minX = std::min(zone.bounds.min.x, zone.bounds.max.x);
    const float maxX = std::max(zone.bounds.min.x, zone.bounds.max.x);
    const float minY = std::min(zone.bounds.min.y, zone.bounds.max.y);
    const float maxY = std::max(zone.bounds.min.y, zone.bounds.max.y);

    const Vector2 sMin = worldToScreen(Vector2(minX, minY));
    const Vector2 sMax = worldToScreen(Vector2(maxX, maxY));
    const int rx = static_cast<int>(std::min(sMin.x, sMax.x));
    const int ry = static_cast<int>(std::min(sMin.y, sMax.y));
    const int rw = std::max(1, static_cast<int>(std::fabs(sMax.x - sMin.x)));
    const int rh = std::max(1, static_cast<int>(std::fabs(sMax.y - sMin.y)));
    const SDL_Rect rect{ rx, ry, rw, rh };

    const bool slowMo = zone.timeScale < 1.0f;
    const SDL_Color fillCol = slowMo
        ? SDL_Color{ 36, 185, 198, static_cast<Uint8>(zone.enabled ? 36 : 12) }
        : SDL_Color{ 238, 172, 42, static_cast<Uint8>(zone.enabled ? 36 : 12) };
    const SDL_Color borderCol = slowMo
        ? SDL_Color{ 78, 224, 232, static_cast<Uint8>(zone.enabled ? 210 : 85) }
        : SDL_Color{ 255, 202, 78, static_cast<Uint8>(zone.enabled ? 210 : 85) };

    SDL_SetRenderDrawBlendMode(sdlRenderer, SDL_BLENDMODE_BLEND);
    SDL_SetRenderDrawColor(sdlRenderer, fillCol.r, fillCol.g, fillCol.b, fillCol.a);
    SDL_RenderFillRect(sdlRenderer, &rect);
    SDL_SetRenderDrawColor(sdlRenderer, borderCol.r, borderCol.g, borderCol.b, borderCol.a);
    SDL_RenderDrawRect(sdlRenderer, &rect);

    // Animated chronometer dial in center spinning at local timeScale!
    const Vector2 center(0.5f * (minX + maxX), 0.5f * (minY + maxY));
    const float dialR = std::clamp(std::min(maxX - minX, maxY - minY) * 0.24f, 0.35f, 1.25f);
    const Vector2 sc = worldToScreen(center);
    const int sr = std::max(8, static_cast<int>(dialR * pixelsPerUnit));
    const int cx = static_cast<int>(sc.x);
    const int cy = static_cast<int>(sc.y);

    SDL_SetRenderDrawColor(sdlRenderer, borderCol.r, borderCol.g, borderCol.b, static_cast<Uint8>(zone.enabled ? 145 : 60));
    for (int seg = 0; seg < 24; ++seg)
    {
        const float a0 = kTwoPi * (static_cast<float>(seg) / 24.0f);
        const float a1 = kTwoPi * (static_cast<float>(seg + 1) / 24.0f);
        SDL_RenderDrawLine(
            sdlRenderer,
            cx + static_cast<int>(std::cos(a0) * sr),
            cy + static_cast<int>(std::sin(a0) * sr),
            cx + static_cast<int>(std::cos(a1) * sr),
            cy + static_cast<int>(std::sin(a1) * sr)
        );
    }

    const float handAngle = animTimeSeconds * zone.timeScale * 2.4f - 1.5707963f;
    const Vector2 handTip = center + Vector2(std::cos(handAngle), std::sin(handAngle)) * (dialR * 0.85f);
    drawLineWorld(center, handTip, borderCol);
    drawFilledCircle(center, 0.06f, borderCol);
}

void Renderer::drawThermalOverlay(
    const RigidBody& body,
    float animTimeSeconds
) const
{
    if (sdlRenderer == nullptr)
    {
        return;
    }

    const float temp = body.getTemperature();
    const bool burning = body.isBurning();
    const bool explosive = body.isExplosive();
    if (temp <= 150.0f && !burning && !explosive)
    {
        return;
    }

    const Vector2 pos = body.getPosition();
    const float r = body.getBoundingRadius();

    // 1. Subtle heat glow rim for genuinely hot bodies (> 150 C)
    if (temp > 150.0f)
    {
        const float heatT = std::clamp((temp - 150.0f) / 500.0f, 0.0f, 1.0f);
        const SDL_Color aura{
            255,
            static_cast<Uint8>(std::clamp(110.0f + 95.0f * heatT, 0.0f, 255.0f)),
            static_cast<Uint8>(std::clamp(22.0f + 65.0f * heatT * heatT, 0.0f, 255.0f)),
            static_cast<Uint8>(16.0f + 38.0f * heatT)
        };
        drawFilledCircle(pos, r + 0.06f * heatT, aura);
    }

    // 2. Explosive hazard pulsing crimson ring + diamond core
    if (explosive)
    {
        const float pulseSpeed = burning ? 18.0f : 4.2f;
        const float pulse = 0.5f + 0.5f * std::sin(animTimeSeconds * pulseSpeed);
        const SDL_Color ringCol{ 255, static_cast<Uint8>(55 + 95 * pulse), 50, static_cast<Uint8>(165 + 75 * pulse) };
        const Vector2 sp = worldToScreen(pos);
        const int sr = std::max(8, static_cast<int>((r * 0.65f) * pixelsPerUnit));
        const int cx = static_cast<int>(sp.x);
        const int cy = static_cast<int>(sp.y);
        SDL_SetRenderDrawBlendMode(sdlRenderer, SDL_BLENDMODE_BLEND);
        SDL_SetRenderDrawColor(sdlRenderer, ringCol.r, ringCol.g, ringCol.b, ringCol.a);
        SDL_RenderDrawLine(sdlRenderer, cx, cy - sr, cx + sr, cy);
        SDL_RenderDrawLine(sdlRenderer, cx + sr, cy, cx, cy + sr);
        SDL_RenderDrawLine(sdlRenderer, cx, cy + sr, cx - sr, cy);
        SDL_RenderDrawLine(sdlRenderer, cx - sr, cy, cx, cy - sr);
    }

    // 3. Animated flickering flame tongues rising upward (-Y in screen-down world)
    if (burning)
    {
        const float baseY = pos.y - r * 0.35f;
        for (int i = 0; i < 4; ++i)
        {
            const float phase = animTimeSeconds * 11.5f + static_cast<float>(i) * 1.7f;
            const float swayX = std::sin(phase) * (r * 0.25f);
            const float offX = (static_cast<float>(i) - 1.5f) * (r * 0.36f);
            const float flameH = r * (0.65f + 0.35f * (0.5f + 0.5f * std::cos(phase * 1.3f)));
            const Vector2 base(pos.x + offX, baseY);
            const Vector2 tip(pos.x + offX + swayX, baseY - flameH);
            const SDL_Color outerF{ 255, static_cast<Uint8>(105 + (i % 2) * 40), 20, 210 };
            const SDL_Color innerF{ 255, 228, 108, 235 };
            drawThickScreenLine(sdlRenderer, worldToScreen(base), worldToScreen(tip), 5, outerF);
            drawThickScreenLine(sdlRenderer, worldToScreen(base), worldToScreen((base + tip) * 0.5f), 3, innerF);
            drawFilledCircle(base, r * 0.19f, outerF);
        }
    }
}

void Renderer::drawTriggerWire(
    const PhysicsWorld::TriggerRule& rule,
    float animTimeSeconds
) const
{
    if (sdlRenderer == nullptr || rule.sourceBody == nullptr || rule.targetBody == nullptr)
    {
        return;
    }
    if (rule.sourceBody == rule.targetBody)
    {
        return;
    }

    const Vector2 a = rule.sourceBody->getPosition();
    const Vector2 b = rule.targetBody->getPosition();
    const float flash = std::clamp(rule.flashTimer / 0.45f, 0.0f, 1.0f);
    const SDL_Color wireCol = rule.enabled
        ? SDL_Color{
            static_cast<Uint8>(92 + 163 * flash),
            static_cast<Uint8>(218 + 37 * flash),
            static_cast<Uint8>(148 - 70 * flash),
            static_cast<Uint8>(110 + 135 * flash)
          }
        : SDL_Color{ 110, 118, 128, 65 };

    drawLineWorld(a, b, wireCol);

    // Animated signal pulse dot traveling source -> target when fired (or gently when active)
    const float pulseT = (flash > 0.01f)
        ? (1.0f - flash)
        : std::fmod(animTimeSeconds * 0.65f, 1.0f);
    const Vector2 pulsePos = a + (b - a) * pulseT;
    drawFilledCircle(pulsePos, flash > 0.01f ? 0.11f : 0.06f, wireCol);
    drawFilledCircle(a, 0.055f, SDL_Color{ 245, 215, 90, static_cast<Uint8>(rule.enabled ? 220 : 90) });
    drawFilledCircle(b, 0.065f, wireCol);
}

void Renderer::drawVFX(const VFXSystem& vfx, bool drawTrails, bool drawParticles) const
{
    if (sdlRenderer == nullptr)
    {
        return;
    }

    SDL_SetRenderDrawBlendMode(sdlRenderer, SDL_BLENDMODE_BLEND);

    // 1. Velocity-tinted persistent motion / orbit ribbon trails
    if (drawTrails)
    {
        for (const auto& entry : vfx.getTrails())
        {
            const auto& pts = entry.second.points;
            if (pts.size() < 2) continue;
            const std::size_t n = pts.size();
            for (std::size_t i = 1; i < n; ++i)
            {
                const float t = static_cast<float>(i) / static_cast<float>(n - 1);
                const float spT = std::clamp(pts[i].speed / 16.0f, 0.0f, 1.0f);
                const SDL_Color col{
                    static_cast<Uint8>(std::clamp(64.0f + 190.0f * spT, 0.0f, 255.0f)),
                    static_cast<Uint8>(std::clamp(215.0f - 60.0f * spT, 0.0f, 255.0f)),
                    static_cast<Uint8>(std::clamp(255.0f - 145.0f * spT, 0.0f, 255.0f)),
                    static_cast<Uint8>(18.0f + 175.0f * t * t)
                };
                drawLineWorld(pts[i - 1].position, pts[i].position, col);
            }
        }
    }

    if (!drawParticles)
    {
        return;
    }

    const auto& particles = vfx.getParticles();

    // Pass A: Soft smoke & shatter dust clouds underneath
    for (const VFXParticle& p : particles)
    {
        if (p.layer != VFXLayer::Smoke && p.layer != VFXLayer::Dust) continue;
        const float fade = std::clamp(1.0f - (p.age / std::max(0.01f, p.lifetime)), 0.0f, 1.0f);
        drawFilledCircle(
            p.position,
            p.radius,
            SDL_Color{ p.r, p.g, p.b, static_cast<Uint8>(p.a * fade) }
        );
    }

    // Pass B: Bright exhaust flames, shock diamonds, splashes & ballistic sparks
    for (const VFXParticle& p : particles)
    {
        if (p.layer == VFXLayer::Smoke || p.layer == VFXLayer::Dust) continue;
        const float fade = std::clamp(1.0f - (p.age / std::max(0.01f, p.lifetime)), 0.0f, 1.0f);
        const SDL_Color col{ p.r, p.g, p.b, static_cast<Uint8>(p.a * fade) };

        if (p.layer == VFXLayer::Spark)
        {
            const Vector2 tail = p.position - p.velocity * 0.028f;
            drawLineWorld(tail, p.position, col);
            drawFilledCircle(p.position, p.radius * 0.7f, col);
        }
        else if (p.layer == VFXLayer::ShockDiamond)
        {
            const Vector2 sp = worldToScreen(p.position);
            const int sr = std::max(3, static_cast<int>(p.radius * pixelsPerUnit));
            const int cx = static_cast<int>(sp.x);
            const int cy = static_cast<int>(sp.y);
            SDL_SetRenderDrawColor(sdlRenderer, col.r, col.g, col.b, col.a);
            SDL_RenderDrawLine(sdlRenderer, cx, cy - sr, cx + sr, cy);
            SDL_RenderDrawLine(sdlRenderer, cx + sr, cy, cx, cy + sr);
            SDL_RenderDrawLine(sdlRenderer, cx, cy + sr, cx - sr, cy);
            SDL_RenderDrawLine(sdlRenderer, cx - sr, cy, cx, cy - sr);
        }
        else
        {
            drawFilledCircle(p.position, p.radius, col);
        }
    }
}

void Renderer::drawThruster(
    const PhysicsWorld::BodyThruster& thruster,
    float animTimeSeconds
) const
{
    if (thruster.body == nullptr)
    {
        return;
    }

    const Vector2 mount = thruster.body->getWorldPoint(thruster.localPoint);
    Vector2 dir = thruster.body->getWorldVector(thruster.localDirection);
    if (dir.squaredMagnitude() <= 1e-6f)
    {
        dir = Vector2(0.0f, -1.0f);
    }
    else
    {
        dir = dir.normalized();
    }

    // Small nozzle bracket attached to body.
    const SDL_Color bracketCol = thruster.isRCS
        ? SDL_Color{ 150, 215, 245, 255 }
        : SDL_Color{ 220, 230, 242, 255 };
    drawFilledCircle(mount, thruster.isRCS ? 0.06f : 0.09f, bracketCol);
    const bool depleted = (thruster.fuelCapacity > 0.0f && thruster.fuelRemaining <= 0.0f);
    const bool delaying = (thruster.ignitionTimer < thruster.burnDelay);
    if (!thruster.enabled || thruster.thrustForce <= 0.0f || depleted || delaying)
    {
        return;
    }

    // Exhaust plume shoots opposite thrust direction.
    const Vector2 exhaustDir = dir * -1.0f;
    const Vector2 perp(-exhaustDir.y, exhaustDir.x);
    const float flicker =
        0.88f + 0.18f * std::sin(animTimeSeconds * 36.0f + mount.x * 3.0f);
    const float flameLen = thruster.isRCS
        ? (0.28f + std::min(thruster.thrustForce * 0.015f, 0.45f)) * flicker
        : (0.45f + std::min(thruster.thrustForce * 0.018f, 0.95f)) * flicker;

    const Vector2 tip = mount + exhaustDir * flameLen;
    const float nozzleHalf = thruster.isRCS ? 0.06f : 0.12f;
    const Vector2 sideA = mount + perp * nozzleHalf;
    const Vector2 sideB = mount - perp * nozzleHalf;
    const SDL_Color plumeBase = thruster.isRCS
        ? SDL_Color{ 175, 235, 255, 215 }
        : SDL_Color{ 255, 130, 35, 225 };
    const SDL_Color plumeTip = thruster.isRCS
        ? SDL_Color{ 220, 248, 255, 40 }
        : SDL_Color{ 255, 215, 70, 60 };

    const std::array<SDL_Vertex, 3> outerFlame{{
        { SDL_FPoint{ worldToScreen(sideA).x, worldToScreen(sideA).y }, plumeBase, SDL_FPoint{ 0.0f, 0.0f } },
        { SDL_FPoint{ worldToScreen(sideB).x, worldToScreen(sideB).y }, plumeBase, SDL_FPoint{ 0.0f, 0.0f } },
        { SDL_FPoint{ worldToScreen(tip).x, worldToScreen(tip).y },     plumeTip,  SDL_FPoint{ 0.0f, 0.0f } }
    }};
    SDL_RenderGeometry(
        sdlRenderer,
        nullptr,
        outerFlame.data(),
        static_cast<int>(outerFlame.size()),
        nullptr,
        0
    );

    const Vector2 innerTip = mount + exhaustDir * (flameLen * 0.55f);
    drawLineWorld(
        mount,
        innerTip,
        thruster.isRCS ? SDL_Color{ 235, 250, 255, 245 } : SDL_Color{ 255, 248, 195, 240 }
    );
}

void Renderer::drawGravityWell(
    const PhysicsWorld::GravityWell& well
) const
{
    if (!well.enabled)
    {
        return;
    }

    const Vector2 center = well.effectiveCenter();
    constexpr int kSegs = 48;

    if (well.atmosphereRadius > well.minRadius && well.atmosphereDensity > 0.0f)
    {
        const float rInner = std::max(0.2f, well.minRadius);
        const float rOuter = well.atmosphereRadius;
        std::vector<SDL_Vertex> verts;
        verts.reserve(static_cast<std::size_t>(kSegs) * 6);

        const SDL_Color innerCol{ 72, 168, 255, 62 };
        const SDL_Color outerCol{ 72, 168, 255, 0 };

        for (int i = 0; i < kSegs; ++i)
        {
            const float a0 = (kTwoPi * static_cast<float>(i)) / kSegs;
            const float a1 = (kTwoPi * static_cast<float>(i + 1)) / kSegs;
            const Vector2 d0(std::cos(a0), std::sin(a0));
            const Vector2 d1(std::cos(a1), std::sin(a1));

            const Vector2 sIn0 = worldToScreen(center + d0 * rInner);
            const Vector2 sIn1 = worldToScreen(center + d1 * rInner);
            const Vector2 sOut0 = worldToScreen(center + d0 * rOuter);
            const Vector2 sOut1 = worldToScreen(center + d1 * rOuter);

            verts.push_back(SDL_Vertex{ SDL_FPoint{ sIn0.x, sIn0.y }, innerCol, SDL_FPoint{ 0.0f, 0.0f } });
            verts.push_back(SDL_Vertex{ SDL_FPoint{ sIn1.x, sIn1.y }, innerCol, SDL_FPoint{ 0.0f, 0.0f } });
            verts.push_back(SDL_Vertex{ SDL_FPoint{ sOut1.x, sOut1.y }, outerCol, SDL_FPoint{ 0.0f, 0.0f } });

            verts.push_back(SDL_Vertex{ SDL_FPoint{ sIn0.x, sIn0.y }, innerCol, SDL_FPoint{ 0.0f, 0.0f } });
            verts.push_back(SDL_Vertex{ SDL_FPoint{ sOut1.x, sOut1.y }, outerCol, SDL_FPoint{ 0.0f, 0.0f } });
            verts.push_back(SDL_Vertex{ SDL_FPoint{ sOut0.x, sOut0.y }, outerCol, SDL_FPoint{ 0.0f, 0.0f } });
        }
        SDL_RenderGeometry(
            sdlRenderer,
            nullptr,
            verts.data(),
            static_cast<int>(verts.size()),
            nullptr,
            0
        );

        SDL_SetRenderDrawColor(sdlRenderer, 100, 196, 255, 115);
        for (int i = 0; i < kSegs; ++i)
        {
            const float a0 = (kTwoPi * static_cast<float>(i)) / kSegs;
            const float a1 = (kTwoPi * static_cast<float>(i + 1)) / kSegs;
            const Vector2 p0 = worldToScreen(center + Vector2(std::cos(a0), std::sin(a0)) * rOuter);
            const Vector2 p1 = worldToScreen(center + Vector2(std::cos(a1), std::sin(a1)) * rOuter);
            SDL_RenderDrawLine(sdlRenderer, static_cast<int>(p0.x), static_cast<int>(p0.y), static_cast<int>(p1.x), static_cast<int>(p1.y));
        }
    }

    if (well.maxRadius > well.minRadius && well.maxRadius <= 80.0f)
    {
        SDL_SetRenderDrawColor(sdlRenderer, 110, 165, 235, 50);
        for (int i = 0; i < kSegs; ++i)
        {
            if ((i % 2) != 0) continue;
            const float a0 = (kTwoPi * static_cast<float>(i)) / kSegs;
            const float a1 = (kTwoPi * static_cast<float>(i + 1)) / kSegs;
            const Vector2 p0 = worldToScreen(center + Vector2(std::cos(a0), std::sin(a0)) * well.maxRadius);
            const Vector2 p1 = worldToScreen(center + Vector2(std::cos(a1), std::sin(a1)) * well.maxRadius);
            SDL_RenderDrawLine(sdlRenderer, static_cast<int>(p0.x), static_cast<int>(p0.y), static_cast<int>(p1.x), static_cast<int>(p1.y));
        }
    }
}

void Renderer::drawStageDecoupler(
    const PhysicsWorld::StageDecoupler& decoupler
) const
{
    if (decoupler.weldJoint == nullptr ||
        decoupler.weldJoint->isBroken() ||
        decoupler.triggered)
    {
        return;
    }

    const RigidBody* a = decoupler.weldJoint->getBodyA();
    const RigidBody* b = decoupler.weldJoint->getBodyB();
    if (a == nullptr || b == nullptr)
    {
        return;
    }

    const Vector2 anchor =
        (decoupler.weldJoint->getWorldAnchorA() + decoupler.weldJoint->getWorldAnchorB()) * 0.5f;
    Vector2 axis = b->getPosition() - a->getPosition();
    if (axis.squaredMagnitude() <= 1e-6f)
    {
        axis = Vector2(0.0f, -1.0f);
    }
    else
    {
        axis = axis.normalized();
    }
    const Vector2 perp(-axis.y, axis.x);
    const SDL_Color ringCol{ 255, 198, 56, 240 };

    // Double decoupler collar bars + stage dot
    drawLineWorld(anchor - perp * 0.24f + axis * 0.03f, anchor + perp * 0.24f + axis * 0.03f, ringCol);
    drawLineWorld(anchor - perp * 0.24f - axis * 0.03f, anchor + perp * 0.24f - axis * 0.03f, ringCol);
    drawFilledCircle(anchor, 0.075f, SDL_Color{ 255, 125, 45, 255 });
}

void Renderer::drawOrbitPrediction(
    const PhysicsWorld::OrbitPrediction& prediction
) const
{
    if (!prediction.valid || prediction.points.size() < 2)
    {
        return;
    }

    const SDL_Color col = prediction.suborbitalImpact
        ? SDL_Color{ 255, 108, 72, 185 }
        : (prediction.boundEllipse
            ? SDL_Color{ 76, 232, 208, 190 }
            : SDL_Color{ 245, 188, 78, 190 });

    for (std::size_t i = 0; i + 1 < prediction.points.size(); ++i)
    {
        if ((i % 2) == 0 || !prediction.boundEllipse)
        {
            drawLineWorld(prediction.points[i], prediction.points[i + 1], col);
        }
    }

    const SDL_Color peCol = prediction.suborbitalImpact
        ? SDL_Color{ 255, 85, 85, 240 }
        : SDL_Color{ 85, 245, 165, 240 };
    drawFilledCircle(prediction.periapsisPoint, 0.095f, peCol);
    if (prediction.boundEllipse)
    {
        drawFilledCircle(prediction.apoapsisPoint, 0.095f, SDL_Color{ 110, 190, 255, 240 });
    }
}

void Renderer::drawKinematicDriverPath(
    const PhysicsWorld::KinematicDriver& driver,
    bool selected
) const
{
    if (driver.body == nullptr ||
        driver.mode == PhysicsWorld::KinematicMotionMode::ManualVelocity)
    {
        return;
    }

    const Uint8 baseAlpha = driver.enabled ? (selected ? 230 : 120) : (selected ? 115 : 55);
    const SDL_Color trackColor = driver.enabled
        ? SDL_Color{ 96, 196, 255, baseAlpha }
        : SDL_Color{ 140, 152, 168, baseAlpha };

    auto drawDashedSegment = [&](const Vector2& a, const Vector2& b, SDL_Color col)
    {
        const Vector2 delta = b - a;
        const float len = delta.magnitude();
        if (len <= 1e-4f)
        {
            return;
        }
        const Vector2 dir = delta / len;
        constexpr float kDashLen = 0.22f;
        constexpr float kGapLen = 0.14f;
        const float stride = kDashLen + kGapLen;
        for (float d = 0.0f; d < len; d += stride)
        {
            const float dEnd = std::min(d + kDashLen, len);
            drawLineWorld(a + dir * d, a + dir * dEnd, col);
        }
    };

    if (driver.mode == PhysicsWorld::KinematicMotionMode::PingPongPath ||
        driver.mode == PhysicsWorld::KinematicMotionMode::LoopPath)
    {
        if (driver.waypoints.size() >= 2)
        {
            for (std::size_t i = 0; i + 1 < driver.waypoints.size(); ++i)
            {
                drawDashedSegment(driver.waypoints[i], driver.waypoints[i + 1], trackColor);
            }
            if (driver.mode == PhysicsWorld::KinematicMotionMode::LoopPath)
            {
                drawDashedSegment(driver.waypoints.back(), driver.waypoints.front(), trackColor);
            }
        }

        for (std::size_t i = 0; i < driver.waypoints.size(); ++i)
        {
            const float r = selected ? 0.11f : 0.06f;
            if (selected)
            {
                drawFilledCircle(driver.waypoints[i], r + 0.03f, SDL_Color{ 20, 24, 32, 235 });
            }
            const SDL_Color nodeCol = (i == 0)
                ? SDL_Color{ 72, 224, 168, baseAlpha }
                : SDL_Color{ 96, 196, 255, baseAlpha };
            drawFilledCircle(driver.waypoints[i], r, nodeCol);
        }
        return;
    }

    if (driver.mode == PhysicsWorld::KinematicMotionMode::CircularOrbit)
    {
        const float r = std::max(0.05f, driver.orbitRadius);
        constexpr int kSegments = 48;
        for (int i = 0; i < kSegments; ++i)
        {
            if ((i % 2) != 0)
            {
                continue;
            }
            const float t0 = (kTwoPi * static_cast<float>(i)) / kSegments;
            const float t1 = (kTwoPi * static_cast<float>(i + 1)) / kSegments;
            const Vector2 p0 = driver.orbitCenter + Vector2(std::cos(t0), std::sin(t0)) * r;
            const Vector2 p1 = driver.orbitCenter + Vector2(std::cos(t1), std::sin(t1)) * r;
            drawLineWorld(p0, p1, trackColor);
        }

        drawDashedSegment(
            driver.orbitCenter,
            driver.body->getPosition(),
            SDL_Color{ 140, 210, 255, static_cast<Uint8>(baseAlpha / 2) }
        );

        const float centerR = selected ? 0.115f : 0.065f;
        if (selected)
        {
            drawFilledCircle(driver.orbitCenter, centerR + 0.03f, SDL_Color{ 20, 24, 32, 235 });
        }
        drawFilledCircle(driver.orbitCenter, centerR, SDL_Color{ 255, 196, 86, baseAlpha });
        return;
    }

    if (driver.mode == PhysicsWorld::KinematicMotionMode::SwingPendulum)
    {
        const Vector2 center = driver.body->getPosition();
        const float amp = std::max(0.05f, std::abs(driver.swingAmplitudeRad));
        const float arcRadius = 0.95f;
        constexpr int kArcSteps = 20;
        for (int i = 0; i < kArcSteps; ++i)
        {
            const float f0 = -1.0f + 2.0f * (static_cast<float>(i) / kArcSteps);
            const float f1 = -1.0f + 2.0f * (static_cast<float>(i + 1) / kArcSteps);
            const float a0 = driver.baseAngle + f0 * amp;
            const float a1 = driver.baseAngle + f1 * amp;
            drawLineWorld(
                center + Vector2(std::cos(a0), std::sin(a0)) * arcRadius,
                center + Vector2(std::cos(a1), std::sin(a1)) * arcRadius,
                trackColor
            );
        }
        drawLineWorld(
            center,
            center + Vector2(std::cos(driver.baseAngle - amp), std::sin(driver.baseAngle - amp)) * arcRadius,
            SDL_Color{ 255, 196, 86, baseAlpha }
        );
        drawLineWorld(
            center,
            center + Vector2(std::cos(driver.baseAngle + amp), std::sin(driver.baseAngle + amp)) * arcRadius,
            SDL_Color{ 255, 196, 86, baseAlpha }
        );
    }
}

void Renderer::drawContactGizmos(
    const std::vector<PhysicsWorld::ContactDebugInfo>& contacts
) const
{
    if (!options.drawContacts)
    {
        return;
    }

    for (const PhysicsWorld::ContactDebugInfo& info : contacts)
    {
        drawFilledCircle(info.point, 0.055f, SDL_Color{ 255, 70, 110, 255 });

        const float arrowLen =
            0.25f + std::min(info.normalImpulse * 0.06f, 0.55f);
        const Vector2 tipWorld = info.point + info.normal * arrowLen;
        const Vector2 tangent(-info.normal.y, info.normal.x);
        const Vector2 headAWorld =
            tipWorld - info.normal * 0.08f + tangent * 0.05f;
        const Vector2 headBWorld =
            tipWorld - info.normal * 0.08f - tangent * 0.05f;

        const Vector2 sStart = worldToScreen(info.point);
        const Vector2 sTip = worldToScreen(tipWorld);
        const Vector2 sHeadA = worldToScreen(headAWorld);
        const Vector2 sHeadB = worldToScreen(headBWorld);

        SDL_SetRenderDrawColor(sdlRenderer, 255, 240, 130, 255);
        SDL_RenderDrawLine(
            sdlRenderer,
            static_cast<int>(sStart.x),
            static_cast<int>(sStart.y),
            static_cast<int>(sTip.x),
            static_cast<int>(sTip.y)
        );
        SDL_RenderDrawLine(
            sdlRenderer,
            static_cast<int>(sTip.x),
            static_cast<int>(sTip.y),
            static_cast<int>(sHeadA.x),
            static_cast<int>(sHeadA.y)
        );
        SDL_RenderDrawLine(
            sdlRenderer,
            static_cast<int>(sTip.x),
            static_cast<int>(sTip.y),
            static_cast<int>(sHeadB.x),
            static_cast<int>(sHeadB.y)
        );
    }
}

void Renderer::drawDragTether(
    const Vector2& bodyAnchor,
    const Vector2& cursorWorld
) const
{
    const Vector2 sA = worldToScreen(bodyAnchor);
    const Vector2 sB = worldToScreen(cursorWorld);

    SDL_SetRenderDrawColor(sdlRenderer, 100, 255, 220, 255);
    SDL_RenderDrawLine(
        sdlRenderer,
        static_cast<int>(sA.x),
        static_cast<int>(sA.y),
        static_cast<int>(sB.x),
        static_cast<int>(sB.y)
    );

    drawFilledCircle(bodyAnchor, 0.07f, SDL_Color{ 100, 255, 220, 255 });
    drawFilledCircle(cursorWorld, 0.06f, SDL_Color{ 255, 255, 255, 255 });
}

namespace
{
    void drawCornerBrackets(
        SDL_Renderer* sdlRenderer,
        const Vector2& sMin,
        const Vector2& sMax,
        SDL_Color color
    )
    {
        const int pad = 5;
        const int left = static_cast<int>(std::floor(sMin.x)) - pad;
        const int top = static_cast<int>(std::floor(sMin.y)) - pad;
        const int right = static_cast<int>(std::ceil(sMax.x)) + pad;
        const int bottom = static_cast<int>(std::ceil(sMax.y)) + pad;
        const int arm = std::min(12, std::max(5, std::min(right - left, bottom - top) / 3));

        SDL_SetRenderDrawColor(sdlRenderer, color.r, color.g, color.b, color.a);
        SDL_RenderDrawLine(sdlRenderer, left, top, left + arm, top);
        SDL_RenderDrawLine(sdlRenderer, left, top, left, top + arm);
        SDL_RenderDrawLine(sdlRenderer, right, top, right - arm, top);
        SDL_RenderDrawLine(sdlRenderer, right, top, right, top + arm);
        SDL_RenderDrawLine(sdlRenderer, left, bottom, left + arm, bottom);
        SDL_RenderDrawLine(sdlRenderer, left, bottom, left, bottom - arm);
        SDL_RenderDrawLine(sdlRenderer, right, bottom, right - arm, bottom);
        SDL_RenderDrawLine(sdlRenderer, right, bottom, right, bottom - arm);
    }

    void computeBodyGizmoExtents(
        const RigidBody& body,
        float& outExtX,
        float& outExtY
    )
    {
        switch (body.getColliderType())
        {
        case ColliderType::Circle:
            outExtX = body.getCollider().getRadius();
            outExtY = outExtX;
            break;
        case ColliderType::OBB:
            outExtX = body.getOBBCollider().getHalfWidth();
            outExtY = body.getOBBCollider().getHalfHeight();
            break;
        case ColliderType::AABB:
            outExtX = body.getAABBCollider().getHalfWidth();
            outExtY = body.getAABBCollider().getHalfHeight();
            break;
        case ColliderType::Capsule:
            outExtX = body.getCapsuleCollider().getRadius();
            outExtY = body.getCapsuleCollider().getHalfLength() + outExtX;
            break;
        case ColliderType::Polygon:
        case ColliderType::Compound:
        case ColliderType::Chain:
        default:
            outExtX = std::max(0.25f, body.getBoundingRadius());
            outExtY = outExtX * 0.72f;
            break;
        }
    }
}

void Renderer::drawSelectionHighlight(const RigidBody& body) const
{
    const WorldAABB bounds = BroadPhase::computeBodyAABB(body);
    drawCornerBrackets(
        sdlRenderer,
        worldToScreen(bounds.min),
        worldToScreen(bounds.max),
        SDL_Color{ 255, 220, 80, 240 }
    );
    drawFilledCircle(body.getPosition(), 0.06f, SDL_Color{ 255, 220, 80, 255 });
}

void Renderer::drawSoftBodySelectionHighlight(const SoftBody& softBody) const
{
    const auto& pts = softBody.getParticles();
    if (pts.empty())
    {
        return;
    }

    Vector2 minPt = pts[0].position;
    Vector2 maxPt = pts[0].position;
    for (const SoftBodyParticle& p : pts)
    {
        minPt.x = std::min(minPt.x, p.position.x - p.radius);
        minPt.y = std::min(minPt.y, p.position.y - p.radius);
        maxPt.x = std::max(maxPt.x, p.position.x + p.radius);
        maxPt.y = std::max(maxPt.y, p.position.y + p.radius);
    }

    drawCornerBrackets(
        sdlRenderer,
        worldToScreen(minPt),
        worldToScreen(maxPt),
        SDL_Color{ 100, 230, 255, 240 }
    );
    drawFilledCircle(softBody.getCenterOfMass(), 0.06f, SDL_Color{ 100, 230, 255, 255 });
}

void Renderer::getBodyGizmoHandles(
    const RigidBody& body,
    Vector2& outRotateWorld,
    Vector2& outResizeWorld
)
{
    float extX = 0.5f;
    float extY = 0.5f;
    computeBodyGizmoExtents(body, extX, extY);
    const float rot = body.getRotation();
    const Vector2 localX(std::cos(rot), std::sin(rot));
    const Vector2 localY(-std::sin(rot), std::cos(rot));
    const Vector2 center = body.getPosition();

    outRotateWorld = center + localX * (extX + 0.72f);
    outResizeWorld = center + localX * extX + localY * extY;
}

void Renderer::getSoftBodyGizmoHandles(
    const SoftBody& softBody,
    float displayRotationRadians,
    Vector2& outRotateWorld,
    Vector2& outResizeWorld,
    Vector2& outCenterWorld
)
{
    const auto& pts = softBody.getParticles();
    if (pts.empty())
    {
        outCenterWorld = Vector2(0.0f, 0.0f);
        outRotateWorld = Vector2(0.75f, 0.0f);
        outResizeWorld = Vector2(0.5f, 0.5f);
        return;
    }

    Vector2 minPt = pts[0].position;
    Vector2 maxPt = pts[0].position;
    for (const SoftBodyParticle& p : pts)
    {
        minPt.x = std::min(minPt.x, p.position.x - p.radius);
        minPt.y = std::min(minPt.y, p.position.y - p.radius);
        maxPt.x = std::max(maxPt.x, p.position.x + p.radius);
        maxPt.y = std::max(maxPt.y, p.position.y + p.radius);
    }
    outCenterWorld = (minPt + maxPt) * 0.5f;
    const float halfW = std::max(0.35f, 0.5f * (maxPt.x - minPt.x));
    const float halfH = std::max(0.35f, 0.5f * (maxPt.y - minPt.y));

    const Vector2 localX(std::cos(displayRotationRadians), std::sin(displayRotationRadians));
    const Vector2 localY(-std::sin(displayRotationRadians), std::cos(displayRotationRadians));
    outRotateWorld = outCenterWorld + localX * (halfW + 0.72f);
    outResizeWorld = outCenterWorld + localX * halfW + localY * halfH;
}

void Renderer::getMoveGizmoHandles(
    const Vector2& centerWorld,
    float axisLength,
    Vector2& outXEndWorld,
    Vector2& outYEndWorld
)
{
    const float len = std::max(0.65f, axisLength);
    outXEndWorld = centerWorld + Vector2(len, 0.0f);
    outYEndWorld = centerWorld + Vector2(0.0f, -len); // up in screen-oriented physics world (Y+ down, so -Y is visual Up)
}

void Renderer::drawTransformGizmo(
    const Vector2& centerWorld,
    const Vector2& rotateWorld,
    const Vector2& resizeWorld,
    bool rotateActive,
    bool resizeActive,
    GizmoMode mode,
    float gizmoRadius,
    int moveAxisActive
) const
{
    const Vector2 sCenter = worldToScreen(centerWorld);

    if (mode == GizmoMode::Move)
    {
        Vector2 xEndW, yEndW;
        getMoveGizmoHandles(centerWorld, gizmoRadius, xEndW, yEndW);
        const Vector2 sX = worldToScreen(xEndW);
        const Vector2 sY = worldToScreen(yEndW);

        // X Axis (Blender Crimson Red)
        const SDL_Color xCol = (moveAxisActive == 1)
            ? SDL_Color{ 255, 225, 110, 255 }
            : SDL_Color{ 230, 72, 72, 240 };
        SDL_SetRenderDrawColor(sdlRenderer, xCol.r, xCol.g, xCol.b, xCol.a);
        SDL_RenderDrawLine(sdlRenderer, static_cast<int>(sCenter.x), static_cast<int>(sCenter.y), static_cast<int>(sX.x), static_cast<int>(sX.y));
        SDL_RenderDrawLine(sdlRenderer, static_cast<int>(sCenter.x), static_cast<int>(sCenter.y) + 1, static_cast<int>(sX.x), static_cast<int>(sX.y) + 1);
        const SDL_Rect xHead{ static_cast<int>(sX.x) - 5, static_cast<int>(sX.y) - 5, 10, 10 };
        SDL_RenderFillRect(sdlRenderer, &xHead);

        // Y Axis (Blender Lime Green)
        const SDL_Color yCol = (moveAxisActive == 2)
            ? SDL_Color{ 255, 225, 110, 255 }
            : SDL_Color{ 98, 212, 82, 240 };
        SDL_SetRenderDrawColor(sdlRenderer, yCol.r, yCol.g, yCol.b, yCol.a);
        SDL_RenderDrawLine(sdlRenderer, static_cast<int>(sCenter.x), static_cast<int>(sCenter.y), static_cast<int>(sY.x), static_cast<int>(sY.y));
        SDL_RenderDrawLine(sdlRenderer, static_cast<int>(sCenter.x) + 1, static_cast<int>(sCenter.y), static_cast<int>(sY.x) + 1, static_cast<int>(sY.y));
        const SDL_Rect yHead{ static_cast<int>(sY.x) - 5, static_cast<int>(sY.y) - 5, 10, 10 };
        SDL_RenderFillRect(sdlRenderer, &yHead);

        // Center free-move square/ring
        const SDL_Rect centerBox{ static_cast<int>(sCenter.x) - 6, static_cast<int>(sCenter.y) - 6, 12, 12 };
        SDL_SetRenderDrawColor(
            sdlRenderer,
            (moveAxisActive == 3) ? 255 : 228,
            (moveAxisActive == 3) ? 220 : 232,
            (moveAxisActive == 3) ? 90 : 240,
            230
        );
        SDL_RenderDrawRect(sdlRenderer, &centerBox);
        return;
    }

    if (mode == GizmoMode::Rotate)
    {
        const float r = std::max(0.65f, (rotateWorld - centerWorld).magnitude());
        constexpr int kSegs = 40;
        constexpr float kTwoPi = 6.28318530718f;
        SDL_SetRenderDrawColor(
            sdlRenderer,
            rotateActive ? 255 : 88,
            rotateActive ? 220 : 185,
            rotateActive ? 80 : 248,
            225
        );
        for (int i = 0; i < kSegs; ++i)
        {
            const float a0 = (static_cast<float>(i) / static_cast<float>(kSegs)) * kTwoPi;
            const float a1 = (static_cast<float>(i + 1) / static_cast<float>(kSegs)) * kTwoPi;
            const Vector2 p0 = worldToScreen(centerWorld + Vector2(std::cos(a0), std::sin(a0)) * r);
            const Vector2 p1 = worldToScreen(centerWorld + Vector2(std::cos(a1), std::sin(a1)) * r);
            SDL_RenderDrawLine(sdlRenderer, static_cast<int>(p0.x), static_cast<int>(p0.y), static_cast<int>(p1.x), static_cast<int>(p1.y));
        }

        const Vector2 sRot = worldToScreen(rotateWorld);
        SDL_RenderDrawLine(sdlRenderer, static_cast<int>(sCenter.x), static_cast<int>(sCenter.y), static_cast<int>(sRot.x), static_cast<int>(sRot.y));
        drawFilledCircle(
            rotateWorld,
            0.14f,
            rotateActive ? SDL_Color{ 255, 220, 80, 255 } : SDL_Color{ 88, 185, 248, 255 }
        );
        drawFilledCircle(rotateWorld, 0.055f, SDL_Color{ 22, 24, 28, 255 });
        return;
    }

    if (mode == GizmoMode::Scale)
    {
        const Vector2 sRes = worldToScreen(resizeWorld);
        const int halfPx = std::max(18, static_cast<int>(std::fabs(sRes.x - sCenter.x)));
        const int halfPy = std::max(18, static_cast<int>(std::fabs(sRes.y - sCenter.y)));
        const SDL_Rect frame{
            static_cast<int>(sCenter.x) - halfPx,
            static_cast<int>(sCenter.y) - halfPy,
            halfPx * 2,
            halfPy * 2
        };
        SDL_SetRenderDrawColor(
            sdlRenderer,
            resizeActive ? 255 : 64,
            resizeActive ? 220 : 205,
            resizeActive ? 80 : 148,
            195
        );
        SDL_RenderDrawRect(sdlRenderer, &frame);
        SDL_RenderDrawLine(sdlRenderer, static_cast<int>(sCenter.x), static_cast<int>(sCenter.y), static_cast<int>(sRes.x), static_cast<int>(sRes.y));

        const SDL_Rect corner{ static_cast<int>(sRes.x) - 7, static_cast<int>(sRes.y) - 7, 14, 14 };
        SDL_RenderFillRect(sdlRenderer, &corner);
        SDL_SetRenderDrawColor(sdlRenderer, 20, 22, 26, 255);
        SDL_RenderDrawRect(sdlRenderer, &corner);
        return;
    }

    const Vector2 sRot = worldToScreen(rotateWorld);
    const Vector2 sRes = worldToScreen(resizeWorld);

    // Stem & circular Rotate Handle (cyan -> gold when dragged)
    SDL_SetRenderDrawColor(
        sdlRenderer,
        rotateActive ? 255 : 56,
        rotateActive ? 220 : 189,
        rotateActive ? 80 : 248,
        220
    );
    SDL_RenderDrawLine(
        sdlRenderer,
        static_cast<int>(sCenter.x),
        static_cast<int>(sCenter.y),
        static_cast<int>(sRot.x),
        static_cast<int>(sRot.y)
    );
    drawFilledCircle(
        rotateWorld,
        0.13f,
        rotateActive
            ? SDL_Color{ 255, 220, 80, 255 }
            : SDL_Color{ 56, 189, 248, 255 }
    );
    drawFilledCircle(rotateWorld, 0.055f, SDL_Color{ 18, 24, 34, 255 });

    // Corner stem & square Resize Handle (emerald -> gold when dragged)
    SDL_SetRenderDrawColor(
        sdlRenderer,
        resizeActive ? 255 : 52,
        resizeActive ? 220 : 211,
        resizeActive ? 80 : 153,
        220
    );
    SDL_RenderDrawLine(
        sdlRenderer,
        static_cast<int>(sCenter.x),
        static_cast<int>(sCenter.y),
        static_cast<int>(sRes.x),
        static_cast<int>(sRes.y)
    );
    const SDL_Rect knobRect{
        static_cast<int>(sRes.x) - 6,
        static_cast<int>(sRes.y) - 6,
        12,
        12
    };
    SDL_RenderFillRect(sdlRenderer, &knobRect);
    SDL_SetRenderDrawColor(sdlRenderer, 18, 24, 34, 255);
    SDL_RenderDrawRect(sdlRenderer, &knobRect);
}

void Renderer::drawLaunchPreview(
    const Vector2& originWorld,
    const Vector2& velocityWorld
) const
{
    const float speed = velocityWorld.magnitude();
    const Vector2 sStart = worldToScreen(originWorld);
    drawFilledCircle(originWorld, 0.14f, SDL_Color{ 255, 195, 70, 140 });

    if (speed <= 0.1f)
    {
        return;
    }

    // Scale visual arrow length comfortably in meters so high speeds stay readable on screen.
    const float arrowMeters = std::min(speed * 0.25f, 8.0f);
    const Vector2 dir = velocityWorld / speed;
    const Vector2 tipWorld = originWorld + dir * arrowMeters;
    const Vector2 perp(-dir.y, dir.x);
    const Vector2 headA = tipWorld - dir * 0.22f + perp * 0.13f;
    const Vector2 headB = tipWorld - dir * 0.22f - perp * 0.13f;

    const Vector2 sTip = worldToScreen(tipWorld);
    const Vector2 sHeadA = worldToScreen(headA);
    const Vector2 sHeadB = worldToScreen(headB);

    SDL_SetRenderDrawColor(sdlRenderer, 255, 210, 85, 255);
    SDL_RenderDrawLine(
        sdlRenderer,
        static_cast<int>(sStart.x),
        static_cast<int>(sStart.y),
        static_cast<int>(sTip.x),
        static_cast<int>(sTip.y)
    );
    SDL_RenderDrawLine(
        sdlRenderer,
        static_cast<int>(sTip.x),
        static_cast<int>(sTip.y),
        static_cast<int>(sHeadA.x),
        static_cast<int>(sHeadA.y)
    );
    SDL_RenderDrawLine(
        sdlRenderer,
        static_cast<int>(sTip.x),
        static_cast<int>(sTip.y),
        static_cast<int>(sHeadB.x),
        static_cast<int>(sHeadB.y)
    );
}

void Renderer::drawLaunchTrajectory(
    const Vector2& originWorld,
    const Vector2& velocityWorld,
    const Vector2& gravity
) const
{
    if (velocityWorld.squaredMagnitude() < 0.04f)
    {
        return;
    }

    constexpr int kSteps = 18;
    constexpr float kStepDt = 0.06f;
    for (int i = 1; i <= kSteps; ++i)
    {
        const float t = static_cast<float>(i) * kStepDt;
        const Vector2 pt =
            originWorld + velocityWorld * t + gravity * (0.5f * t * t);
        const float fade = 1.0f - static_cast<float>(i) / static_cast<float>(kSteps + 1);
        const Uint8 alpha = static_cast<Uint8>(210.0f * fade);
        drawFilledCircle(pt, 0.045f, SDL_Color{ 120, 210, 255, alpha });
    }
}

void Renderer::drawWorldGrid(
    const SDL_Rect& canvasRect,
    float minorStepMeters,
    float majorStepMeters,
    bool lightMode
) const
{
    const Vector2 worldMin = screenToWorld(canvasRect.x, canvasRect.y);
    const Vector2 worldMax = screenToWorld(
        canvasRect.x + canvasRect.w,
        canvasRect.y + canvasRect.h
    );

    if (minorStepMeters > 0.0f)
    {
        if (lightMode) SDL_SetRenderDrawColor(sdlRenderer, 220, 227, 237, 255);
        else SDL_SetRenderDrawColor(sdlRenderer, 25, 29, 38, 255);
        const int startX = static_cast<int>(std::floor(worldMin.x / minorStepMeters));
        const int endX = static_cast<int>(std::ceil(worldMax.x / minorStepMeters));
        for (int i = startX; i <= endX; ++i)
        {
            const float wx = static_cast<float>(i) * minorStepMeters;
            const int sx = static_cast<int>(std::round(worldToScreen(Vector2(wx, 0.0f)).x));
            SDL_RenderDrawLine(sdlRenderer, sx, canvasRect.y, sx, canvasRect.y + canvasRect.h);
        }

        const int startY = static_cast<int>(std::floor(worldMin.y / minorStepMeters));
        const int endY = static_cast<int>(std::ceil(worldMax.y / minorStepMeters));
        for (int j = startY; j <= endY; ++j)
        {
            const float wy = static_cast<float>(j) * minorStepMeters;
            const int sy = static_cast<int>(std::round(worldToScreen(Vector2(0.0f, wy)).y));
            SDL_RenderDrawLine(sdlRenderer, canvasRect.x, sy, canvasRect.x + canvasRect.w, sy);
        }
    }

    if (majorStepMeters > 0.0f)
    {
        if (lightMode) SDL_SetRenderDrawColor(sdlRenderer, 194, 206, 222, 255);
        else SDL_SetRenderDrawColor(sdlRenderer, 36, 42, 54, 255);
        const int startX = static_cast<int>(std::floor(worldMin.x / majorStepMeters));
        const int endX = static_cast<int>(std::ceil(worldMax.x / majorStepMeters));
        for (int i = startX; i <= endX; ++i)
        {
            const float wx = static_cast<float>(i) * majorStepMeters;
            const int sx = static_cast<int>(std::round(worldToScreen(Vector2(wx, 0.0f)).x));
            SDL_RenderDrawLine(sdlRenderer, sx, canvasRect.y, sx, canvasRect.y + canvasRect.h);
        }

        const int startY = static_cast<int>(std::floor(worldMin.y / majorStepMeters));
        const int endY = static_cast<int>(std::ceil(worldMax.y / majorStepMeters));
        for (int j = startY; j <= endY; ++j)
        {
            const float wy = static_cast<float>(j) * majorStepMeters;
            const int sy = static_cast<int>(std::round(worldToScreen(Vector2(0.0f, wy)).y));
            SDL_RenderDrawLine(sdlRenderer, canvasRect.x, sy, canvasRect.x + canvasRect.w, sy);
        }
    }
}

void Renderer::drawShockwaveRing(
    const Vector2& centerWorld,
    float radiusMeters,
    float alphaFactor
) const
{
    if (radiusMeters <= 0.01f || alphaFactor <= 0.0f)
    {
        return;
    }

    const Uint8 a = static_cast<Uint8>(std::clamp(alphaFactor, 0.0f, 1.0f) * 235.0f);
    SDL_SetRenderDrawColor(sdlRenderer, 255, 165, 65, a);

    constexpr int kRingSegments = 40;
    for (int i = 0; i < kRingSegments; ++i)
    {
        const float t0 = (kTwoPi * static_cast<float>(i)) / kRingSegments;
        const float t1 = (kTwoPi * static_cast<float>(i + 1)) / kRingSegments;
        const Vector2 p0 = worldToScreen(centerWorld + Vector2(std::cos(t0), std::sin(t0)) * radiusMeters);
        const Vector2 p1 = worldToScreen(centerWorld + Vector2(std::cos(t1), std::sin(t1)) * radiusMeters);
        SDL_RenderDrawLine(
            sdlRenderer,
            static_cast<int>(p0.x),
            static_cast<int>(p0.y),
            static_cast<int>(p1.x),
            static_cast<int>(p1.y)
        );
    }
}

void Renderer::drawAcousticRipple(
    const Vector2& centerWorld,
    float radiusMeters,
    float alphaFactor,
    SDL_Color color
) const
{
    if (radiusMeters <= 0.02f || alphaFactor <= 0.01f)
    {
        return;
    }

    SDL_SetRenderDrawBlendMode(sdlRenderer, SDL_BLENDMODE_BLEND);
    auto drawRing = [&](float r, Uint8 a)
    {
        if (r <= 0.02f || a == 0) return;
        SDL_SetRenderDrawColor(sdlRenderer, color.r, color.g, color.b, a);
        constexpr int kSegments = 36;
        for (int i = 0; i < kSegments; ++i)
        {
            const float t0 = (kTwoPi * static_cast<float>(i)) / kSegments;
            const float t1 = (kTwoPi * static_cast<float>(i + 1)) / kSegments;
            const Vector2 p0 = worldToScreen(centerWorld + Vector2(std::cos(t0), std::sin(t0)) * r);
            const Vector2 p1 = worldToScreen(centerWorld + Vector2(std::cos(t1), std::sin(t1)) * r);
            SDL_RenderDrawLine(sdlRenderer, static_cast<int>(p0.x), static_cast<int>(p0.y), static_cast<int>(p1.x), static_cast<int>(p1.y));
        }
    };

    const float clamped = std::clamp(alphaFactor, 0.0f, 1.0f);
    drawRing(radiusMeters, static_cast<Uint8>(clamped * 165.0f));
    drawRing(radiusMeters * 0.78f, static_cast<Uint8>(clamped * 75.0f));
}

void Renderer::drawFieldCursor(
    const Vector2& centerWorld,
    float radiusMeters,
    bool attractive
) const
{
    const SDL_Color col = attractive
        ? SDL_Color{ 85, 200, 255, 150 }
        : SDL_Color{ 255, 115, 100, 150 };
    SDL_SetRenderDrawColor(sdlRenderer, col.r, col.g, col.b, col.a);

    constexpr int kRingSegments = 36;
    for (int i = 0; i < kRingSegments; ++i)
    {
        if ((i % 2) != 0)
        {
            continue;
        }
        const float t0 = (kTwoPi * static_cast<float>(i)) / kRingSegments;
        const float t1 = (kTwoPi * static_cast<float>(i + 1)) / kRingSegments;
        const Vector2 p0 = worldToScreen(centerWorld + Vector2(std::cos(t0), std::sin(t0)) * radiusMeters);
        const Vector2 p1 = worldToScreen(centerWorld + Vector2(std::cos(t1), std::sin(t1)) * radiusMeters);
        SDL_RenderDrawLine(
            sdlRenderer,
            static_cast<int>(p0.x),
            static_cast<int>(p0.y),
            static_cast<int>(p1.x),
            static_cast<int>(p1.y)
        );
    }

    drawFilledCircle(centerWorld, 0.08f, col);
}

void Renderer::drawLineWorld(
    const Vector2& a,
    const Vector2& b,
    SDL_Color color
) const
{
    const Vector2 sA = worldToScreen(a);
    const Vector2 sB = worldToScreen(b);
    SDL_SetRenderDrawColor(sdlRenderer, color.r, color.g, color.b, color.a);
    SDL_RenderDrawLine(
        sdlRenderer,
        static_cast<int>(sA.x),
        static_cast<int>(sA.y),
        static_cast<int>(sB.x),
        static_cast<int>(sB.y)
    );
}

void Renderer::setViewportClip(const SDL_Rect* clipRect) const
{
    SDL_RenderSetClipRect(sdlRenderer, clipRect);
}

SDL_Renderer* Renderer::getSDLRenderer() const
{
    return sdlRenderer;
}

SDL_Window* Renderer::getSDLWindow() const
{
    return window;
}

int Renderer::getWindowWidth() const
{
    return windowWidth;
}

int Renderer::getWindowHeight() const
{
    return windowHeight;
}

void Renderer::syncWindowSize()
{
    if (window != nullptr)
    {
        SDL_GetWindowSize(window, &windowWidth, &windowHeight);
    }
}

bool Renderer::isFullscreen() const
{
    if (window == nullptr)
    {
        return false;
    }
    const Uint32 flags = SDL_GetWindowFlags(window);
    return (flags & (SDL_WINDOW_FULLSCREEN | SDL_WINDOW_FULLSCREEN_DESKTOP)) != 0U;
}

void Renderer::setFullscreen(bool fullscreen)
{
    if (window == nullptr)
    {
        return;
    }
    SDL_SetWindowFullscreen(
        window,
        fullscreen ? SDL_WINDOW_FULLSCREEN_DESKTOP : 0U
    );
    syncWindowSize();
}

bool Renderer::isMaximized() const
{
    if (window == nullptr)
    {
        return false;
    }
    return (SDL_GetWindowFlags(window) & SDL_WINDOW_MAXIMIZED) != 0U;
}

void Renderer::toggleMaximize()
{
    if (window == nullptr)
    {
        return;
    }
    if (isFullscreen())
    {
        setFullscreen(false);
        return;
    }
    if (isMaximized())
    {
        SDL_RestoreWindow(window);
    }
    else
    {
        SDL_MaximizeWindow(window);
    }
    syncWindowSize();
}

void Renderer::drawRaycast(
    const Vector2& start,
    const Vector2& end,
    const RaycastHit& hit
) const
{
    const Vector2 beamEnd = hit.hit ? hit.point : end;
    const Vector2 sStart = worldToScreen(start);
    const Vector2 sBeamEnd = worldToScreen(beamEnd);

    SDL_SetRenderDrawColor(
        sdlRenderer,
        hit.hit ? 255 : 210,
        hit.hit ? 90 : 75,
        hit.hit ? 90 : 75,
        255
    );
    SDL_RenderDrawLine(
        sdlRenderer,
        static_cast<int>(sStart.x),
        static_cast<int>(sStart.y),
        static_cast<int>(sBeamEnd.x),
        static_cast<int>(sBeamEnd.y)
    );

    drawFilledCircle(start, 0.08f, SDL_Color{ 255, 130, 90, 255 });

    if (hit.hit)
    {
        drawFilledCircle(hit.point, 0.085f, SDL_Color{ 255, 235, 90, 255 });

        const Vector2 tip = hit.point + hit.normal * 0.45f;
        const Vector2 sTip = worldToScreen(tip);
        SDL_SetRenderDrawColor(sdlRenderer, 120, 255, 170, 255);
        SDL_RenderDrawLine(
            sdlRenderer,
            static_cast<int>(sBeamEnd.x),
            static_cast<int>(sBeamEnd.y),
            static_cast<int>(sTip.x),
            static_cast<int>(sTip.y)
        );
    }
}

void Renderer::setWindowTitle(const std::string& title) const
{
    if (window != nullptr)
    {
        SDL_SetWindowTitle(window, title.c_str());
    }
}

void Renderer::drawStatusOverlay(
    int activePresetIndex,
    int presetCount,
    bool ccdEnabled,
    bool paused,
    ColliderType spawnType
) const
{
    const int baseY = windowHeight - 44;
    int cursorX = 24;

    // Preset pills [F1..F4]
    for (int i = 0; i < presetCount; ++i)
    {
        const bool isActive = (i == activePresetIndex);
        const SDL_Rect pill{ cursorX, baseY, 34, 18 };
        if (isActive)
        {
            SDL_SetRenderDrawColor(sdlRenderer, 90, 200, 255, 255);
        }
        else
        {
            SDL_SetRenderDrawColor(sdlRenderer, 55, 62, 74, 255);
        }
        SDL_RenderFillRect(sdlRenderer, &pill);

        SDL_SetRenderDrawColor(sdlRenderer, 200, 210, 225, 255);
        SDL_RenderDrawRect(sdlRenderer, &pill);

        // Dot bars inside the pill indicating preset index 1..4
        for (int d = 0; d <= i; ++d)
        {
            const SDL_Rect pip{
                cursorX + 5 + d * 6,
                baseY + 7,
                4,
                4
            };
            SDL_SetRenderDrawColor(
                sdlRenderer,
                isActive ? 20 : 190,
                isActive ? 25 : 200,
                isActive ? 35 : 215,
                255
            );
            SDL_RenderFillRect(sdlRenderer, &pip);
        }

        cursorX += 42;
    }

    // CCD pill (green when ON, red when OFF)
    cursorX += 16;
    const SDL_Rect ccdPill{ cursorX, baseY, 22, 18 };
    if (ccdEnabled)
    {
        SDL_SetRenderDrawColor(sdlRenderer, 85, 210, 130, 255);
    }
    else
    {
        SDL_SetRenderDrawColor(sdlRenderer, 220, 80, 80, 255);
    }
    SDL_RenderFillRect(sdlRenderer, &ccdPill);
    SDL_SetRenderDrawColor(sdlRenderer, 220, 225, 235, 255);
    SDL_RenderDrawRect(sdlRenderer, &ccdPill);
    cursorX += 34;

    // Spawn shape swatch pill matching active collider color
    SDL_Color swatchColor{ 100, 200, 255, 255 };
    if (spawnType == ColliderType::OBB)
    {
        swatchColor = SDL_Color{ 100, 215, 135, 255 };
    }
    else if (spawnType == ColliderType::Polygon)
    {
        swatchColor = SDL_Color{ 190, 120, 255, 255 };
    }
    else if (spawnType == ColliderType::Capsule)
    {
        swatchColor = SDL_Color{ 80, 210, 195, 255 };
    }
    const SDL_Rect spawnPill{ cursorX, baseY, 18, 18 };
    SDL_SetRenderDrawColor(
        sdlRenderer,
        swatchColor.r,
        swatchColor.g,
        swatchColor.b,
        255
    );
    SDL_RenderFillRect(sdlRenderer, &spawnPill);
    SDL_SetRenderDrawColor(sdlRenderer, 220, 225, 235, 255);
    SDL_RenderDrawRect(sdlRenderer, &spawnPill);
    cursorX += 30;

    // Pause indicator (amber two-bar icon when paused)
    if (paused)
    {
        const SDL_Rect bar1{ cursorX, baseY + 1, 5, 16 };
        const SDL_Rect bar2{ cursorX + 8, baseY + 1, 5, 16 };
        SDL_SetRenderDrawColor(sdlRenderer, 255, 195, 70, 255);
        SDL_RenderFillRect(sdlRenderer, &bar1);
        SDL_RenderFillRect(sdlRenderer, &bar2);
    }
}
