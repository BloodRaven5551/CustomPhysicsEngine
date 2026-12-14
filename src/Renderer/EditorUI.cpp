#include "Renderer/EditorUI.h"

#include <algorithm>
#include <cmath>
#include <iomanip>
#include <sstream>

namespace
{
    std::string fmtFloat(float value, int precision)
    {
        if (std::fabs(value) < 0.0005f)
        {
            value = 0.0f;
        }
        std::ostringstream oss;
        oss << std::fixed << std::setprecision(precision) << value;
        return oss.str();
    }

    std::string getColliderName(ColliderType type)
    {
        switch (type)
        {
        case ColliderType::Circle:
            return "Circle";
        case ColliderType::AABB:
            return "Static Box";
        case ColliderType::OBB:
            return "Oriented Box";
        case ColliderType::Polygon:
            return "Polygon";
        case ColliderType::Capsule:
            return "Capsule";
        case ColliderType::Compound:
            return "Compound";
        default:
            return "Shape";
        }
    }

    const char* getToolDisplayName(WorkbenchTool tool)
    {
        switch (tool)
        {
        case WorkbenchTool::Drag:
            return "Drag / Grab";
        case WorkbenchTool::Spawn:
            return "Spawn Shape";
        case WorkbenchTool::Launch:
            return "Aim Launch";
        case WorkbenchTool::Measure:
            return "Ray Measure";
        case WorkbenchTool::Blast:
            return "Radial Blast";
        case WorkbenchTool::Vortex:
            return "Vortex Pull";
        case WorkbenchTool::Repel:
            return "Repel Field";
        case WorkbenchTool::BuildJoint:
            return "Joint Builder";
        case WorkbenchTool::Inspect:
            return "Inspector";
        default:
            return "Tool";
        }
    }
}

SDL_Rect EditorUI::getCanvasRect()
{
    return SDL_Rect{
        kSidePanelWidth,
        kTopBarHeight,
        kWindowWidth - kSidePanelWidth,
        kWindowHeight - kTopBarHeight
    };
}

void EditorUI::init(SDL_Renderer* sdl)
{
    textRenderer.init(sdl);
}

void EditorUI::shutdown()
{
    textRenderer.shutdown();
}

const TextRenderer& EditorUI::getTextRenderer() const
{
    return textRenderer;
}

void EditorUI::handleEvent(const SDL_Event& event)
{
    if (event.type == SDL_MOUSEMOTION)
    {
        mouseX = event.motion.x;
        mouseY = event.motion.y;
    }
    else if (event.type == SDL_MOUSEBUTTONDOWN &&
             event.button.button == SDL_BUTTON_LEFT)
    {
        mouseX = event.button.x;
        mouseY = event.button.y;
        mouseDown = true;
        mouseJustPressed = true;
    }
    else if (event.type == SDL_MOUSEBUTTONUP &&
             event.button.button == SDL_BUTTON_LEFT)
    {
        mouseX = event.button.x;
        mouseY = event.button.y;
        mouseDown = false;
        mouseJustReleased = true;
        activeSliderId = 0;
    }
}

void EditorUI::endFrame()
{
    mouseJustPressed = false;
    mouseJustReleased = false;
}

bool EditorUI::isPointerOverUI(int x, int y) const
{
    return x < kSidePanelWidth || y < kTopBarHeight;
}

bool EditorUI::isPointerCaptured() const
{
    return activeSliderId != 0 || isPointerOverUI(mouseX, mouseY);
}

bool EditorUI::isInside(const SDL_Rect& rect, int x, int y) const
{
    return x >= rect.x &&
           x < rect.x + rect.w &&
           y >= rect.y &&
           y < rect.y + rect.h;
}

void EditorUI::drawCard(
    SDL_Renderer* sdl,
    int x,
    int y,
    int w,
    int h,
    const std::string& title
) const
{
    const SDL_Rect card{ x, y, w, h };
    SDL_SetRenderDrawColor(sdl, 32, 36, 46, 255);
    SDL_RenderFillRect(sdl, &card);

    SDL_SetRenderDrawColor(sdl, 48, 55, 70, 255);
    SDL_RenderDrawRect(sdl, &card);

    // Subtle technical header strip + accent bar
    const SDL_Rect headerBand{ x + 1, y + 1, w - 2, 24 };
    SDL_SetRenderDrawColor(sdl, 38, 43, 55, 255);
    SDL_RenderFillRect(sdl, &headerBand);

    const SDL_Rect accent{ x + 1, y + 4, 3, 18 };
    SDL_SetRenderDrawColor(sdl, 59, 158, 255, 255);
    SDL_RenderFillRect(sdl, &accent);

    textRenderer.drawText(
        x + 10,
        y + 5,
        title,
        SDL_Color{ 205, 218, 236, 255 },
        TextStyle::Header
    );
}

bool EditorUI::drawTabButton(
    SDL_Renderer* sdl,
    const SDL_Rect& rect,
    const std::string& label,
    bool active
) const
{
    const bool hovered = isInside(rect, mouseX, mouseY);
    if (active)
    {
        SDL_SetRenderDrawColor(sdl, 34, 40, 52, 255);
    }
    else if (hovered)
    {
        SDL_SetRenderDrawColor(sdl, 30, 34, 43, 255);
    }
    else
    {
        SDL_SetRenderDrawColor(sdl, 23, 26, 33, 255);
    }
    SDL_RenderFillRect(sdl, &rect);

    SDL_SetRenderDrawColor(sdl, 46, 52, 65, 255);
    SDL_RenderDrawLine(sdl, rect.x + rect.w - 1, rect.y, rect.x + rect.w - 1, rect.y + rect.h);
    SDL_RenderDrawLine(sdl, rect.x, rect.y + rect.h - 1, rect.x + rect.w, rect.y + rect.h - 1);

    if (active)
    {
        const SDL_Rect underline{ rect.x + 2, rect.y + rect.h - 3, rect.w - 4, 3 };
        SDL_SetRenderDrawColor(sdl, 59, 158, 255, 255);
        SDL_RenderFillRect(sdl, &underline);
    }

    const int tw = textRenderer.measureWidth(label, TextStyle::Header);
    const int th = textRenderer.getLineHeight(TextStyle::Header);
    const SDL_Color col = active
        ? SDL_Color{ 240, 246, 255, 255 }
        : (hovered ? SDL_Color{ 195, 206, 222, 255 } : SDL_Color{ 138, 150, 170, 255 });
    textRenderer.drawText(
        rect.x + (rect.w - tw) / 2,
        rect.y + (rect.h - th) / 2,
        label,
        col,
        TextStyle::Header
    );

    return hovered && mouseJustPressed && activeSliderId == 0;
}

bool EditorUI::drawButton(
    SDL_Renderer* sdl,
    const SDL_Rect& rect,
    const std::string& label,
    bool active,
    SDL_Color accentColor,
    bool compact
) const
{
    const bool hovered = isInside(rect, mouseX, mouseY);
    if (active)
    {
        const Uint8 r = static_cast<Uint8>(28 + accentColor.r / 7);
        const Uint8 g = static_cast<Uint8>(33 + accentColor.g / 7);
        const Uint8 b = static_cast<Uint8>(44 + accentColor.b / 6);
        SDL_SetRenderDrawColor(sdl, r, g, b, 255);
    }
    else if (hovered)
    {
        SDL_SetRenderDrawColor(sdl, 50, 58, 74, 255);
    }
    else
    {
        SDL_SetRenderDrawColor(sdl, 40, 45, 58, 255);
    }
    SDL_RenderFillRect(sdl, &rect);

    if (active)
    {
        SDL_SetRenderDrawColor(sdl, accentColor.r, accentColor.g, accentColor.b, 255);
    }
    else if (hovered)
    {
        SDL_SetRenderDrawColor(sdl, 96, 112, 138, 255);
    }
    else
    {
        SDL_SetRenderDrawColor(sdl, 60, 68, 84, 255);
    }
    SDL_RenderDrawRect(sdl, &rect);

    if (active)
    {
        const SDL_Rect bar{ rect.x + 1, rect.y + rect.h - 3, rect.w - 2, 2 };
        SDL_SetRenderDrawColor(sdl, accentColor.r, accentColor.g, accentColor.b, 255);
        SDL_RenderFillRect(sdl, &bar);
    }

    const TextStyle style = compact ? TextStyle::Small : TextStyle::Body;
    const int tw = textRenderer.measureWidth(label, style);
    const int th = textRenderer.getLineHeight(style);
    const SDL_Color textCol = active
        ? SDL_Color{ 242, 248, 255, 255 }
        : SDL_Color{ 208, 218, 232, 255 };

    textRenderer.drawText(
        rect.x + std::max(4, (rect.w - tw) / 2),
        rect.y + std::max(2, (rect.h - th) / 2),
        label,
        textCol,
        style
    );

    return hovered && mouseJustPressed && activeSliderId == 0;
}

bool EditorUI::drawSwitchRow(
    SDL_Renderer* sdl,
    int x,
    int y,
    int w,
    const std::string& label,
    bool& value,
    SDL_Color onColor
) const
{
    const SDL_Rect row{ x, y, w, 24 };
    const bool hovered = isInside(row, mouseX, mouseY);
    if (hovered)
    {
        SDL_SetRenderDrawColor(sdl, 42, 48, 60, 255);
        SDL_RenderFillRect(sdl, &row);
    }

    const int th = textRenderer.getLineHeight(TextStyle::Body);
    textRenderer.drawText(
        x + 4,
        y + (24 - th) / 2,
        label,
        hovered ? SDL_Color{ 235, 242, 252, 255 } : SDL_Color{ 196, 206, 222, 255 },
        TextStyle::Body
    );

    // Sleek toggle switch pill on right
    const int swW = 36;
    const int swH = 16;
    const int swX = x + w - swW - 4;
    const int swY = y + 4;
    const SDL_Rect track{ swX, swY, swW, swH };

    if (value)
    {
        SDL_SetRenderDrawColor(
            sdl,
            static_cast<Uint8>(onColor.r / 2 + 20),
            static_cast<Uint8>(onColor.g / 2 + 20),
            static_cast<Uint8>(onColor.b / 2 + 20),
            255
        );
    }
    else
    {
        SDL_SetRenderDrawColor(sdl, 24, 28, 36, 255);
    }
    SDL_RenderFillRect(sdl, &track);
    SDL_SetRenderDrawColor(
        sdl,
        value ? onColor.r : 72,
        value ? onColor.g : 82,
        value ? onColor.b : 100,
        255
    );
    SDL_RenderDrawRect(sdl, &track);

    const SDL_Rect knob{
        value ? (swX + swW - 14) : (swX + 2),
        swY + 2,
        12,
        12
    };
    SDL_SetRenderDrawColor(
        sdl,
        value ? 245 : 145,
        value ? 250 : 155,
        value ? 255 : 172,
        255
    );
    SDL_RenderFillRect(sdl, &knob);

    if (hovered && mouseJustPressed && activeSliderId == 0)
    {
        value = !value;
        return true;
    }
    return false;
}

bool EditorUI::drawSlider(
    SDL_Renderer* sdl,
    int widgetId,
    int x,
    int y,
    int w,
    const std::string& label,
    float& value,
    float minVal,
    float maxVal,
    const std::string& suffix,
    int precision,
    bool enabled,
    SDL_Color fillColor
)
{
    const SDL_Rect hitRect{ x, y + 14, w, 18 };
    const bool hovered = enabled && isInside(hitRect, mouseX, mouseY);
    if (enabled && hovered && mouseJustPressed)
    {
        activeSliderId = widgetId;
    }

    bool changed = false;
    if (enabled && activeSliderId == widgetId && mouseDown)
    {
        const float rawT = static_cast<float>(mouseX - x) / static_cast<float>(std::max(1, w));
        const float clampedT = std::clamp(rawT, 0.0f, 1.0f);
        const float newVal = minVal + clampedT * (maxVal - minVal);
        if (std::fabs(newVal - value) > 1e-4f)
        {
            value = newVal;
            changed = true;
        }
    }

    const SDL_Color lblCol = enabled
        ? SDL_Color{ 190, 202, 220, 255 }
        : SDL_Color{ 102, 110, 125, 255 };
    const SDL_Color valCol = enabled
        ? SDL_Color{ 235, 242, 252, 255 }
        : SDL_Color{ 102, 110, 125, 255 };

    textRenderer.drawText(x, y, label, lblCol, TextStyle::Small);

    const std::string valStr = fmtFloat(value, precision) + suffix;
    const int valW = textRenderer.measureWidth(valStr, TextStyle::Mono);
    textRenderer.drawText(x + w - valW, y, valStr, valCol, TextStyle::Mono);

    // Slim technical track + thumb knob
    const int trackY = y + 20;
    const SDL_Rect track{ x, trackY, w, 6 };
    SDL_SetRenderDrawColor(sdl, 20, 23, 30, 255);
    SDL_RenderFillRect(sdl, &track);
    SDL_SetRenderDrawColor(sdl, 55, 63, 78, 255);
    SDL_RenderDrawRect(sdl, &track);

    const float denom = std::max(1e-5f, maxVal - minVal);
    const float t = std::clamp((value - minVal) / denom, 0.0f, 1.0f);
    const int fillW = static_cast<int>(std::round(t * static_cast<float>(w)));
    if (fillW > 0)
    {
        const SDL_Rect fill{ x + 1, trackY + 1, std::max(0, fillW - 1), 4 };
        SDL_SetRenderDrawColor(
            sdl,
            enabled ? fillColor.r : 70,
            enabled ? fillColor.g : 76,
            enabled ? fillColor.b : 88,
            255
        );
        SDL_RenderFillRect(sdl, &fill);
    }

    if (enabled)
    {
        const int thumbX = std::clamp(x + fillW - 4, x, x + w - 8);
        const SDL_Rect thumb{ thumbX, trackY - 4, 8, 14 };
        const bool active = (activeSliderId == widgetId);
        SDL_SetRenderDrawColor(
            sdl,
            active ? 255 : (hovered ? 242 : 218),
            active ? 255 : (hovered ? 246 : 226),
            active ? 255 : (hovered ? 255 : 238),
            255
        );
        SDL_RenderFillRect(sdl, &thumb);
        SDL_SetRenderDrawColor(sdl, fillColor.r, fillColor.g, fillColor.b, 255);
        SDL_RenderDrawRect(sdl, &thumb);
    }

    return changed;
}

void EditorUI::renderCreateTab(
    SDL_Renderer* sdl,
    EditorViewState& state,
    EditorActions& actions,
    int sx,
    int sy,
    int sw
)
{
    const int ix = sx + 10;
    const int iw = sw - 20; // 280 px inside cards
    const int halfW = (iw - 6) / 2;
    const int thirdW = (iw - 12) / 3;

    // Card 1: Interaction Tool
    drawCard(sdl, sx, sy, sw, 96, "INTERACTION TOOL");
    int cy = sy + 32;
    const SDL_Color blue{ 59, 158, 255, 255 };
    const SDL_Color amber{ 245, 166, 35, 255 };
    const SDL_Color teal{ 45, 212, 191, 255 };

    if (drawButton(sdl, SDL_Rect{ ix, cy, halfW, 26 }, "Drag / Grab", state.activeTool == WorkbenchTool::Drag, blue))
    {
        state.activeTool = WorkbenchTool::Drag;
    }
    if (drawButton(sdl, SDL_Rect{ ix + halfW + 6, cy, halfW, 26 }, "Spawn Shape", state.activeTool == WorkbenchTool::Spawn, blue))
    {
        state.activeTool = WorkbenchTool::Spawn;
    }
    cy += 31;
    if (drawButton(sdl, SDL_Rect{ ix, cy, halfW, 26 }, "Aim Launch", state.activeTool == WorkbenchTool::Launch, amber))
    {
        state.activeTool = WorkbenchTool::Launch;
    }
    if (drawButton(sdl, SDL_Rect{ ix + halfW + 6, cy, halfW, 26 }, "Ray Measure", state.activeTool == WorkbenchTool::Measure, teal))
    {
        state.activeTool = WorkbenchTool::Measure;
    }
    sy += 104;

    // Card 2: Shape Library
    drawCard(sdl, sx, sy, sw, 96, "COLLIDER SHAPE");
    cy = sy + 32;
    if (drawButton(sdl, SDL_Rect{ ix, cy, thirdW, 26 }, "Circle", state.spawn.shape == SpawnPresetShape::Circle, SDL_Color{ 90, 195, 255, 255 }, true))
    {
        state.spawn.shape = SpawnPresetShape::Circle;
    }
    if (drawButton(sdl, SDL_Rect{ ix + thirdW + 6, cy, thirdW, 26 }, "Box (OBB)", state.spawn.shape == SpawnPresetShape::BoxOBB, SDL_Color{ 90, 215, 135, 255 }, true))
    {
        state.spawn.shape = SpawnPresetShape::BoxOBB;
    }
    if (drawButton(sdl, SDL_Rect{ ix + (thirdW + 6) * 2, cy, thirdW, 26 }, "N-Gon", state.spawn.shape == SpawnPresetShape::Polygon, SDL_Color{ 185, 120, 255, 255 }, true))
    {
        state.spawn.shape = SpawnPresetShape::Polygon;
    }
    cy += 31;
    if (drawButton(sdl, SDL_Rect{ ix, cy, thirdW, 26 }, "Capsule", state.spawn.shape == SpawnPresetShape::Capsule, teal, true))
    {
        state.spawn.shape = SpawnPresetShape::Capsule;
    }
    if (drawButton(sdl, SDL_Rect{ ix + thirdW + 6, cy, thirdW, 26 }, "Compound L", state.spawn.shape == SpawnPresetShape::CompoundL, SDL_Color{ 255, 165, 85, 255 }, true))
    {
        state.spawn.shape = SpawnPresetShape::CompoundL;
    }
    if (drawButton(sdl, SDL_Rect{ ix + (thirdW + 6) * 2, cy, thirdW, 26 }, "Platform", state.spawn.shape == SpawnPresetShape::Platform, SDL_Color{ 180, 190, 210, 255 }, true))
    {
        state.spawn.shape = SpawnPresetShape::Platform;
    }
    sy += 104;

    // Card 3: Spawn Properties
    drawCard(sdl, sx, sy, sw, 314, "SPAWN PROPERTIES");
    cy = sy + 30;
    drawSwitchRow(sdl, ix, cy, iw, "Static Body (Immovable)", state.spawn.isStatic, amber);
    cy += 25;
    drawSwitchRow(sdl, ix, cy, iw, "High-Speed Bullet (CCD)", state.spawn.isBullet, SDL_Color{ 239, 83, 80, 255 });
    cy += 25;
    drawSwitchRow(sdl, ix, cy, iw, "Trigger Sensor Zone", state.spawn.isSensor, teal);
    cy += 30;

    drawSlider(sdl, 101, ix, cy, iw, "Mass", state.spawn.mass, 0.2f, 25.0f, " kg", 1, !state.spawn.isStatic);
    cy += 36;
    drawSlider(sdl, 102, ix, cy, iw, "Restitution (Bounce)", state.spawn.restitution, 0.0f, 1.0f, "", 2, true);
    cy += 36;
    drawSlider(sdl, 103, ix, cy, iw, "Friction (Surface)", state.spawn.friction, 0.0f, 1.0f, "", 2, true);
    cy += 36;
    drawSlider(sdl, 104, ix, cy, iw, "Size Scale", state.spawn.scale, 0.4f, 2.2f, "x", 2, true);
    cy += 36;

    if (state.spawn.shape == SpawnPresetShape::Polygon)
    {
        float sidesF = static_cast<float>(state.spawn.polygonSides);
        if (drawSlider(sdl, 105, ix, cy, iw, "Polygon Sides", sidesF, 3.0f, 8.0f, "", 0, true, SDL_Color{ 185, 120, 255, 255 }))
        {
            state.spawn.polygonSides = std::clamp(static_cast<int>(std::round(sidesF)), 3, 8);
        }
    }
    else
    {
        drawSlider(sdl, 106, ix, cy, iw, "Initial Spin", state.spawn.initialSpin, -15.0f, 15.0f, " r/s", 1, !state.spawn.isStatic, SDL_Color{ 185, 120, 255, 255 });
    }
    sy += 322;

    // Card 4: Studio Prefabs
    drawCard(sdl, sx, sy, sw, 94, "QUICK CONSTRUCTS");
    cy = sy + 32;
    const SDL_Color pink{ 255, 120, 175, 255 };
    if (drawButton(sdl, SDL_Rect{ ix, cy, halfW, 25 }, "+ Soft Ring", false, pink, true))
    {
        actions.spawnSoftRing = true;
    }
    if (drawButton(sdl, SDL_Rect{ ix + halfW + 6, cy, halfW, 25 }, "+ Cloth Trampoline", false, pink, true))
    {
        actions.spawnCloth = true;
    }
    cy += 29;
    if (drawButton(sdl, SDL_Rect{ ix, cy, halfW, 25 }, "+ Hanging Rope", false, pink, true))
    {
        actions.spawnRope = true;
    }
    if (drawButton(sdl, SDL_Rect{ ix + halfW + 6, cy, halfW, 25 }, "+ Crate Tower (4x)", false, amber, true))
    {
        actions.spawnTower = true;
    }
}

void EditorUI::renderJointsTab(
    SDL_Renderer* sdl,
    EditorViewState& state,
    EditorActions& actions,
    bool hasPendingJointAnchor,
    int sx,
    int sy,
    int sw
)
{
    const int ix = sx + 10;
    const int iw = sw - 20;
    const int halfW = (iw - 6) / 2;
    const int thirdW = (iw - 12) / 3;

    // Card 1: Force Fields & Shockwaves
    drawCard(sdl, sx, sy, sw, 186, "FORCE FIELDS & BLAST FX");
    int cy = sy + 32;
    if (drawButton(sdl, SDL_Rect{ ix, cy, thirdW, 27 }, "Blast", state.activeTool == WorkbenchTool::Blast, SDL_Color{ 255, 145, 55, 255 }, true))
    {
        state.activeTool = WorkbenchTool::Blast;
    }
    if (drawButton(sdl, SDL_Rect{ ix + thirdW + 6, cy, thirdW, 27 }, "Vortex", state.activeTool == WorkbenchTool::Vortex, SDL_Color{ 59, 158, 255, 255 }, true))
    {
        state.activeTool = WorkbenchTool::Vortex;
    }
    if (drawButton(sdl, SDL_Rect{ ix + (thirdW + 6) * 2, cy, thirdW, 27 }, "Repel", state.activeTool == WorkbenchTool::Repel, SDL_Color{ 239, 83, 80, 255 }, true))
    {
        state.activeTool = WorkbenchTool::Repel;
    }
    cy += 34;

    textRenderer.drawText(
        ix,
        cy,
        "Click or hold-drag inside canvas to apply field.",
        SDL_Color{ 148, 160, 180, 255 },
        TextStyle::Small
    );
    cy += 22;

    drawSlider(sdl, 210, ix, cy, iw, "Field / Blast Strength", state.forceField.strength, 10.0f, 250.0f, "", 0, true, SDL_Color{ 255, 145, 55, 255 });
    cy += 36;
    drawSlider(sdl, 211, ix, cy, iw, "Effect Radius", state.forceField.radius, 1.5f, 12.0f, " m", 1, true, SDL_Color{ 255, 145, 55, 255 });
    sy += 196;

    // Card 2: Interactive 2-Click Joint Builder
    drawCard(sdl, sx, sy, sw, 326, "2-CLICK JOINT BUILDER");
    cy = sy + 32;
    auto selectJoint = [&](JointBuildType jt)
    {
        state.jointBuild.type = jt;
        state.activeTool = WorkbenchTool::BuildJoint;
        actions.cancelPendingJoint = true;
    };

    const SDL_Color cyan{ 80, 210, 220, 255 };
    const bool building = (state.activeTool == WorkbenchTool::BuildJoint);
    if (drawButton(sdl, SDL_Rect{ ix, cy, halfW, 26 }, "Spring / Dist", building && state.jointBuild.type == JointBuildType::Distance, cyan, true))
    {
        selectJoint(JointBuildType::Distance);
    }
    if (drawButton(sdl, SDL_Rect{ ix + halfW + 6, cy, halfW, 26 }, "Hinge (Revolute)", building && state.jointBuild.type == JointBuildType::Revolute, cyan, true))
    {
        selectJoint(JointBuildType::Revolute);
    }
    cy += 30;
    if (drawButton(sdl, SDL_Rect{ ix, cy, halfW, 26 }, "Weld (Rigid)", building && state.jointBuild.type == JointBuildType::Weld, cyan, true))
    {
        selectJoint(JointBuildType::Weld);
    }
    if (drawButton(sdl, SDL_Rect{ ix + halfW + 6, cy, halfW, 26 }, "Slider (Prismatic)", building && state.jointBuild.type == JointBuildType::Prismatic, cyan, true))
    {
        selectJoint(JointBuildType::Prismatic);
    }
    cy += 30;
    if (drawButton(sdl, SDL_Rect{ ix, cy, halfW, 26 }, "Wheel Suspension", building && state.jointBuild.type == JointBuildType::Wheel, cyan, true))
    {
        selectJoint(JointBuildType::Wheel);
    }
    if (drawButton(sdl, SDL_Rect{ ix + halfW + 6, cy, halfW, 26 }, "Pin To World", building && state.jointBuild.type == JointBuildType::PinWorld, SDL_Color{ 52, 211, 153, 255 }, true))
    {
        selectJoint(JointBuildType::PinWorld);
    }
    cy += 32;

    drawSwitchRow(sdl, ix, cy, iw, "Enable Joint Motor", state.jointBuild.enableMotor, SDL_Color{ 52, 211, 153, 255 });
    cy += 25;
    drawSwitchRow(sdl, ix, cy, iw, "Collide Connected Bodies", state.jointBuild.collideConnected, cyan);
    cy += 30;

    drawSlider(sdl, 220, ix, cy, iw, "Spring Frequency (0 = Rigid)", state.jointBuild.frequencyHz, 0.0f, 12.0f, " Hz", 1, true, cyan);
    cy += 36;
    drawSlider(sdl, 221, ix, cy, iw, "Motor Speed", state.jointBuild.motorSpeed, -15.0f, 15.0f, " r/s", 1, state.jointBuild.enableMotor, SDL_Color{ 52, 211, 153, 255 });
    cy += 42;

    std::string guideText = "Click a Joint button above to start linking.";
    SDL_Color guideColor{ 148, 160, 180, 255 };
    if (building)
    {
        if (state.jointBuild.type == JointBuildType::PinWorld)
        {
            guideText = "Step 1: Click any body to pin at cursor.";
            guideColor = SDL_Color{ 110, 235, 185, 255 };
        }
        else if (!hasPendingJointAnchor)
        {
            guideText = "Step 1: Click Body A in canvas.";
            guideColor = SDL_Color{ 125, 210, 255, 255 };
        }
        else
        {
            guideText = "Step 2: Click Body B (or empty = Ground).";
            guideColor = SDL_Color{ 255, 205, 85, 255 };
        }
    }
    textRenderer.drawText(ix, cy, guideText, guideColor, TextStyle::Small);

    if (hasPendingJointAnchor)
    {
        if (drawButton(sdl, SDL_Rect{ ix, cy + 18, iw, 24 }, "Cancel Pending Link", false, SDL_Color{ 239, 83, 80, 255 }, true))
        {
            actions.cancelPendingJoint = true;
        }
    }
}

void EditorUI::renderWorldTab(
    SDL_Renderer* sdl,
    EditorViewState& state,
    EditorActions& actions,
    int sx,
    int sy,
    int sw
)
{
    const int ix = sx + 10;
    const int iw = sw - 20;
    const int fifthW = (iw - 16) / 5;
    const SDL_Color blue{ 59, 158, 255, 255 };

    // Card 1: Gravity
    drawCard(sdl, sx, sy, sw, 146, "GRAVITY ENVIRONMENT");
    int cy = sy + 32;

    auto setGrav = [&](float gx, float gy)
    {
        state.gravity = Vector2(gx, gy);
        actions.gravityChanged = true;
    };
    const auto isNearG = [&](float gx, float gy)
    {
        return std::fabs(state.gravity.x - gx) < 0.08f &&
               std::fabs(state.gravity.y - gy) < 0.08f;
    };

    if (drawButton(sdl, SDL_Rect{ ix, cy, fifthW, 25 }, "0G", isNearG(0.0f, 0.0f), blue, true)) setGrav(0.0f, 0.0f);
    if (drawButton(sdl, SDL_Rect{ ix + (fifthW + 4), cy, fifthW, 25 }, "Moon", isNearG(0.0f, 1.62f), blue, true)) setGrav(0.0f, 1.62f);
    if (drawButton(sdl, SDL_Rect{ ix + (fifthW + 4) * 2, cy, fifthW, 25 }, "Earth", isNearG(0.0f, 9.8f), blue, true)) setGrav(0.0f, 9.8f);
    if (drawButton(sdl, SDL_Rect{ ix + (fifthW + 4) * 3, cy, fifthW, 25 }, "Heavy", isNearG(0.0f, 24.8f), blue, true)) setGrav(0.0f, 24.8f);
    if (drawButton(sdl, SDL_Rect{ ix + (fifthW + 4) * 4, cy, fifthW, 25 }, "Invert", isNearG(0.0f, -9.8f), SDL_Color{ 245, 166, 35, 255 }, true)) setGrav(0.0f, -9.8f);
    cy += 32;

    if (drawSlider(sdl, 301, ix, cy, iw, "Gravity X (Lateral)", state.gravity.x, -20.0f, 20.0f, " m/s2", 2, true))
    {
        actions.gravityChanged = true;
    }
    cy += 36;
    if (drawSlider(sdl, 302, ix, cy, iw, "Gravity Y (Vertical)", state.gravity.y, -25.0f, 30.0f, " m/s2", 2, true))
    {
        actions.gravityChanged = true;
    }
    sy += 154;

    // Card 2: Solver & Simulation
    drawCard(sdl, sx, sy, sw, 268, "SOLVER & SIMULATION");
    cy = sy + 30;
    drawSlider(sdl, 310, ix, cy, iw, "Time Scale (Slow-Mo / Fast)", state.timeScale, 0.1f, 2.0f, "x", 2, true, SDL_Color{ 245, 166, 35, 255 });
    cy += 36;

    float velItersF = static_cast<float>(state.solverIterations);
    if (drawSlider(sdl, 311, ix, cy, iw, "Velocity Solver Iterations", velItersF, 1.0f, 30.0f, "", 0, true))
    {
        state.solverIterations = std::clamp(static_cast<int>(std::round(velItersF)), 1, 30);
        actions.solverConfigChanged = true;
    }
    cy += 36;

    float posItersF = static_cast<float>(state.positionIterations);
    if (drawSlider(sdl, 312, ix, cy, iw, "Position Solver Iterations", posItersF, 1.0f, 12.0f, "", 0, true))
    {
        state.positionIterations = std::clamp(static_cast<int>(std::round(posItersF)), 1, 12);
        actions.solverConfigChanged = true;
    }
    cy += 38;

    if (drawSwitchRow(sdl, ix, cy, iw, "Continuous Collision (CCD)", state.ccdEnabled)) actions.solverConfigChanged = true;
    cy += 24;
    if (drawSwitchRow(sdl, ix, cy, iw, "Contact Warm Starting", state.warmStartingEnabled)) actions.solverConfigChanged = true;
    cy += 24;
    if (drawSwitchRow(sdl, ix, cy, iw, "Rigid Body Sleeping", state.sleepingEnabled)) actions.solverConfigChanged = true;
    cy += 24;
    if (drawSwitchRow(sdl, ix, cy, iw, "Arena Floor & Walls", state.arenaBoundsEnabled)) actions.boundsChanged = true;
    cy += 28;
    if (drawButton(sdl, SDL_Rect{ ix, cy, iw, 24 }, "Wake All Sleeping Bodies", false, blue, true))
    {
        actions.wakeAllBodies = true;
    }
    sy += 276;

    // Card 3: Overlays
    drawCard(sdl, sx, sy, sw, 178, "VISUAL OVERLAYS");
    cy = sy + 30;
    drawSwitchRow(sdl, ix, cy, iw, "1m Engineering Grid", state.showGrid);
    cy += 24;
    drawSwitchRow(sdl, ix, cy, iw, "Contact Points & Normals", state.drawContacts);
    cy += 24;
    drawSwitchRow(sdl, ix, cy, iw, "Broad-Phase AABBs", state.drawBroadPhaseAABBs);
    cy += 24;
    drawSwitchRow(sdl, ix, cy, iw, "Velocity Vectors", state.drawVelocityVectors);
    cy += 24;
    drawSwitchRow(sdl, ix, cy, iw, "Center-of-Mass Markers", state.drawCenterMarkers);
    cy += 24;
    drawSwitchRow(sdl, ix, cy, iw, "Cursor Laser Raycast", state.raycastLaserEnabled, SDL_Color{ 239, 83, 80, 255 });
}

void EditorUI::renderInspectTab(
    SDL_Renderer* sdl,
    EditorViewState& state,
    EditorActions& actions,
    RigidBody* selectedBody,
    const PhysicsWorld::StepStats& stats,
    float linearKE,
    float angularKE,
    int sx,
    int sy,
    int sw
)
{
    const int ix = sx + 10;
    const int iw = sw - 20;
    const int halfW = (iw - 6) / 2;
    const SDL_Color blue{ 59, 158, 255, 255 };

    if (selectedBody != nullptr)
    {
        const bool isDynamic = selectedBody->getInverseMass() > 0.0f;
        const Vector2 pos = selectedBody->getPosition();
        const Vector2 vel = selectedBody->getVelocity();

        // Card 1: Body Identity & Kinematics
        drawCard(sdl, sx, sy, sw, 126, "SELECTED BODY");
        int cy = sy + 30;
        const std::string lineType =
            getColliderName(selectedBody->getColliderType()) +
            (isDynamic ? ("  |  " + fmtFloat(selectedBody->getMass(), 2) + " kg") : "  |  Static");
        textRenderer.drawText(ix, cy, lineType, SDL_Color{ 255, 210, 85, 255 }, TextStyle::Header);
        cy += 21;

        textRenderer.drawText(
            ix,
            cy,
            "Pos: (" + fmtFloat(pos.x, 2) + ", " + fmtFloat(pos.y, 2) + ") m   Ang: " + fmtFloat(selectedBody->getRotation(), 2) + " rad",
            SDL_Color{ 205, 215, 232, 255 },
            TextStyle::Mono
        );
        cy += 19;

        textRenderer.drawText(
            ix,
            cy,
            "Speed: " + fmtFloat(vel.magnitude(), 2) + " m/s   Spin: " + fmtFloat(selectedBody->getAngularVelocity(), 2) + " r/s",
            SDL_Color{ 185, 205, 228, 255 },
            TextStyle::Mono
        );
        cy += 19;

        textRenderer.drawText(
            ix,
            cy,
            std::string("State: ") + (selectedBody->isAwake() ? "Awake" : "Sleeping") +
            "   Inertia: " + (isDynamic ? fmtFloat(selectedBody->getMomentOfInertia(), 2) : "inf"),
            selectedBody->isAwake() ? SDL_Color{ 95, 225, 165, 255 } : SDL_Color{ 150, 160, 180, 255 },
            TextStyle::Mono
        );
        sy += 134;

        // Card 2: Live Physics Editor
        drawCard(sdl, sx, sy, sw, 302, "LIVE BODY EDITOR");
        cy = sy + 30;

        float vx = vel.x;
        float vy = vel.y;
        float w = selectedBody->getAngularVelocity();
        if (drawSlider(sdl, 401, ix, cy, iw, "Velocity X", vx, -35.0f, 35.0f, " m/s", 1, isDynamic, SDL_Color{ 52, 211, 153, 255 }))
        {
            selectedBody->setVelocity(Vector2(vx, vy));
            selectedBody->setAwake(true);
        }
        cy += 36;
        if (drawSlider(sdl, 402, ix, cy, iw, "Velocity Y", vy, -35.0f, 35.0f, " m/s", 1, isDynamic, SDL_Color{ 52, 211, 153, 255 }))
        {
            selectedBody->setVelocity(Vector2(vx, vy));
            selectedBody->setAwake(true);
        }
        cy += 36;
        if (drawSlider(sdl, 403, ix, cy, iw, "Angular Velocity", w, -20.0f, 20.0f, " r/s", 1, isDynamic, SDL_Color{ 185, 120, 255, 255 }))
        {
            selectedBody->setAngularVelocity(w);
            selectedBody->setAwake(true);
        }
        cy += 36;

        float rest = selectedBody->getRestitution();
        if (drawSlider(sdl, 404, ix, cy, iw, "Restitution", rest, 0.0f, 1.0f, "", 2, true))
        {
            selectedBody->setRestitution(rest);
        }
        cy += 36;

        float fric = selectedBody->getDynamicFriction();
        if (drawSlider(sdl, 405, ix, cy, iw, "Friction", fric, 0.0f, 1.0f, "", 2, true))
        {
            const float dyn = std::clamp(fric, 0.0f, 1.0f);
            const float stat = std::min(1.0f, dyn + 0.05f);
            selectedBody->getMaterial().setDynamicFriction(0.0f);
            selectedBody->getMaterial().setStaticFriction(stat);
            selectedBody->getMaterial().setDynamicFriction(dyn);
        }
        cy += 38;

        bool isBullet = selectedBody->isBullet();
        if (drawSwitchRow(sdl, ix, cy, iw, "Bullet CCD Mode", isBullet, SDL_Color{ 239, 83, 80, 255 }))
        {
            selectedBody->setBullet(isBullet);
        }
        cy += 26;

        if (drawButton(sdl, SDL_Rect{ ix, cy, halfW, 24 }, "Zero Velocity", false, blue, true))
        {
            actions.zeroSelectedVelocity = true;
        }
        if (drawButton(sdl, SDL_Rect{ ix + halfW + 6, cy, halfW, 24 }, "Impulse Up", false, SDL_Color{ 52, 211, 153, 255 }, true))
        {
            actions.nudgeSelectedUp = true;
        }
        cy += 28;
        if (drawButton(sdl, SDL_Rect{ ix, cy, halfW, 24 }, "Duplicate", false, blue, true))
        {
            actions.duplicateSelectedBody = true;
        }
        if (drawButton(sdl, SDL_Rect{ ix + halfW + 6, cy, halfW, 24 }, "Delete Body", false, SDL_Color{ 239, 83, 80, 255 }, true))
        {
            actions.deleteSelectedBody = true;
        }
        sy += 310;
    }
    else
    {
        drawCard(sdl, sx, sy, sw, 118, "SELECTED BODY");
        int cy = sy + 34;
        textRenderer.drawText(ix, cy, "No body currently selected.", SDL_Color{ 170, 182, 202, 255 }, TextStyle::Body);
        cy += 20;
        textRenderer.drawText(ix, cy, "Click any body in Drag or Inspect mode.", SDL_Color{ 138, 148, 168, 255 }, TextStyle::Small);
        cy += 24;
        if (drawButton(sdl, SDL_Rect{ ix, cy, halfW, 26 }, "Enter Inspect Mode", state.activeTool == WorkbenchTool::Inspect, blue, true))
        {
            state.activeTool = WorkbenchTool::Inspect;
        }
        if (drawButton(sdl, SDL_Rect{ ix + halfW + 6, cy, halfW, 26 }, "Select Latest", false, blue, true))
        {
            actions.selectLatestBody = true;
        }
        sy += 128;
    }

    // Card 3: Energy & Solver Telemetry
    drawCard(sdl, sx, sy, sw, 158, "SOLVER & ENERGY TELEMETRY");
    int cy = sy + 32;
    const float totalKE = linearKE + angularKE;
    textRenderer.drawText(ix, cy, "Total Kinetic Energy:  " + fmtFloat(totalKE, 2) + " J", SDL_Color{ 110, 220, 255, 255 }, TextStyle::Mono);
    cy += 20;
    textRenderer.drawText(ix, cy, "  Linear: " + fmtFloat(linearKE, 1) + " J   Rot: " + fmtFloat(angularKE, 1) + " J", SDL_Color{ 175, 192, 214, 255 }, TextStyle::Mono);
    cy += 22;
    textRenderer.drawText(ix, cy, "BroadPhase Pairs:      " + std::to_string(stats.broadPhasePairCount), SDL_Color{ 195, 208, 224, 255 }, TextStyle::Mono);
    cy += 19;
    textRenderer.drawText(ix, cy, "Active Contacts (WS):  " + std::to_string(stats.activeContactCount) + " (" + std::to_string(stats.warmStartedContactCount) + ")", SDL_Color{ 195, 208, 224, 255 }, TextStyle::Mono);
    cy += 19;
    textRenderer.drawText(ix, cy, "Max Pen: " + fmtFloat(stats.maxPenetration, 4) + " m   CCD: " + std::to_string(stats.continuousCollisionCount), SDL_Color{ 195, 208, 224, 255 }, TextStyle::Mono);
}

EditorActions EditorUI::render(
    SDL_Renderer* sdl,
    EditorViewState& state,
    RigidBody* selectedBody,
    bool hasPendingJointAnchor,
    const PhysicsWorld::StepStats& stats,
    float linearKE,
    float angularKE,
    std::size_t bodyCount,
    std::size_t softBodyCount,
    float fps
)
{
    EditorActions actions;

    // ---------------------------------------------------------------------
    // 1. TOP TOOLBAR (y = 0 .. kTopBarHeight)
    // ---------------------------------------------------------------------
    const SDL_Rect topBar{ 0, 0, kWindowWidth, kTopBarHeight };
    SDL_SetRenderDrawColor(sdl, 22, 25, 32, 255);
    SDL_RenderFillRect(sdl, &topBar);
    SDL_SetRenderDrawColor(sdl, 46, 52, 65, 255);
    SDL_RenderDrawLine(sdl, 0, kTopBarHeight - 1, kWindowWidth, kTopBarHeight - 1);

    // Brand badge
    const SDL_Rect badgeDot{ 12, 16, 8, 14 };
    SDL_SetRenderDrawColor(sdl, 59, 158, 255, 255);
    SDL_RenderFillRect(sdl, &badgeDot);
    textRenderer.drawText(26, 13, "PHYSICS STUDIO", SDL_Color{ 235, 242, 252, 255 }, TextStyle::Header);

    int x = 166;
    const int topY = 9;
    const int topH = 28;
    const SDL_Color blue{ 59, 158, 255, 255 };
    const SDL_Color green{ 52, 211, 153, 255 };
    const SDL_Color amber{ 245, 166, 35, 255 };

    struct SceneItem
    {
        int index;
        const char* label;
        int width;
    };
    const SceneItem scenes[] = {
        { 0, "Blank", 60 },
        { 1, "F1 Mixed", 72 },
        { 2, "F2 CCD", 64 },
        { 3, "F3 Stack", 70 },
        { 4, "F4 Joints", 72 },
        { 5, "F5 Soft", 64 }
    };
    for (const SceneItem& item : scenes)
    {
        if (drawButton(sdl, SDL_Rect{ x, topY, item.width, topH }, item.label, state.activeSceneIndex == item.index, blue, true))
        {
            actions.requestedSceneIndex = item.index;
        }
        x += item.width + 5;
    }

    x += 8;
    SDL_SetRenderDrawColor(sdl, 52, 60, 75, 255);
    SDL_RenderDrawLine(sdl, x, 9, x, kTopBarHeight - 9);
    x += 12;

    if (drawButton(
            sdl,
            SDL_Rect{ x, topY, 64, topH },
            state.paused ? "Play" : "Pause",
            true,
            state.paused ? green : amber,
            true
        ))
    {
        actions.togglePause = true;
    }
    x += 69;

    if (drawButton(sdl, SDL_Rect{ x, topY, 54, topH }, "Step", false, blue, true))
    {
        actions.stepFrame = true;
    }
    x += 59;

    const bool slowMo = (state.timeScale < 0.99f);
    if (drawButton(sdl, SDL_Rect{ x, topY, 62, topH }, slowMo ? "0.25x" : "1.0x", slowMo, amber, true))
    {
        state.timeScale = slowMo ? 1.0f : 0.25f;
    }
    x += 67;

    if (drawButton(sdl, SDL_Rect{ x, topY, 58, topH }, "Reset", false, blue, true))
    {
        actions.resetScene = true;
    }
    x += 63;

    if (drawButton(sdl, SDL_Rect{ x, topY, 58, topH }, "Clear", false, SDL_Color{ 239, 83, 80, 255 }, true))
    {
        actions.clearScene = true;
    }
    x += 66;

    SDL_SetRenderDrawColor(sdl, 52, 60, 75, 255);
    SDL_RenderDrawLine(sdl, x, 9, x, kTopBarHeight - 9);
    x += 12;

    if (drawButton(sdl, SDL_Rect{ x, topY, 52, topH }, "Grid", state.showGrid, blue, true))
    {
        state.showGrid = !state.showGrid;
    }
    x += 57;

    if (drawButton(sdl, SDL_Rect{ x, topY, 72, topH }, "Contacts", state.drawContacts, green, true))
    {
        state.drawContacts = !state.drawContacts;
    }
    x += 77;

    if (drawButton(sdl, SDL_Rect{ x, topY, 50, topH }, "CCD", state.ccdEnabled, green, true))
    {
        state.ccdEnabled = !state.ccdEnabled;
        actions.solverConfigChanged = true;
    }
    x += 55;

    if (drawButton(sdl, SDL_Rect{ x, topY, 56, topH }, "Laser", state.raycastLaserEnabled, SDL_Color{ 239, 83, 80, 255 }, true))
    {
        state.raycastLaserEnabled = !state.raycastLaserEnabled;
    }

    // Right status indicator in top bar
    const std::string modeTag =
        std::string("Tool: ") + getToolDisplayName(state.activeTool) +
        "  |  " + fmtFloat(fps, 0) + " FPS";
    const int tagW = textRenderer.measureWidth(modeTag, TextStyle::Mono);
    textRenderer.drawText(
        kWindowWidth - tagW - 14,
        15,
        modeTag,
        SDL_Color{ 165, 182, 208, 255 },
        TextStyle::Mono
    );

    // ---------------------------------------------------------------------
    // 2. LEFT WORKBENCH SIDEBAR (x = 0 .. kSidePanelWidth)
    // ---------------------------------------------------------------------
    const SDL_Rect sidePanel{
        0,
        kTopBarHeight,
        kSidePanelWidth,
        kWindowHeight - kTopBarHeight
    };
    SDL_SetRenderDrawColor(sdl, 25, 28, 36, 255);
    SDL_RenderFillRect(sdl, &sidePanel);
    SDL_SetRenderDrawColor(sdl, 46, 52, 65, 255);
    SDL_RenderDrawLine(sdl, kSidePanelWidth - 1, kTopBarHeight, kSidePanelWidth - 1, kWindowHeight);

    // 4 Switchable Studio Tabs
    const int tabY = kTopBarHeight;
    const int tabH = 36;
    const int tabW = kSidePanelWidth / 4; // 81 px each
    if (drawTabButton(sdl, SDL_Rect{ 0, tabY, tabW, tabH }, "Create", state.activeTab == StudioTab::Create))
    {
        state.activeTab = StudioTab::Create;
    }
    if (drawTabButton(sdl, SDL_Rect{ tabW, tabY, tabW, tabH }, "Joints", state.activeTab == StudioTab::Joints))
    {
        state.activeTab = StudioTab::Joints;
    }
    if (drawTabButton(sdl, SDL_Rect{ tabW * 2, tabY, tabW, tabH }, "World", state.activeTab == StudioTab::World))
    {
        state.activeTab = StudioTab::World;
    }
    if (drawTabButton(sdl, SDL_Rect{ tabW * 3, tabY, tabW, tabH }, "Inspect", state.activeTab == StudioTab::Inspect))
    {
        state.activeTab = StudioTab::Inspect;
    }

    const int sx = 12;
    const int sy = kTopBarHeight + tabH + 10; // 92
    const int sw = kSidePanelWidth - 24;      // 300

    switch (state.activeTab)
    {
    case StudioTab::Joints:
        renderJointsTab(sdl, state, actions, hasPendingJointAnchor, sx, sy, sw);
        break;
    case StudioTab::World:
        renderWorldTab(sdl, state, actions, sx, sy, sw);
        break;
    case StudioTab::Inspect:
        renderInspectTab(sdl, state, actions, selectedBody, stats, linearKE, angularKE, sx, sy, sw);
        break;
    case StudioTab::Create:
    default:
        renderCreateTab(sdl, state, actions, sx, sy, sw);
        break;
    }

    // ---------------------------------------------------------------------
    // 3. PINNED LIVE TELEMETRY BAR (Bottom of Left Panel)
    // ---------------------------------------------------------------------
    const int footerH = 54;
    const int footerY = kWindowHeight - footerH;
    const SDL_Rect footerRect{ 0, footerY, kSidePanelWidth - 1, footerH };
    SDL_SetRenderDrawColor(sdl, 20, 23, 30, 255);
    SDL_RenderFillRect(sdl, &footerRect);
    SDL_SetRenderDrawColor(sdl, 46, 52, 65, 255);
    SDL_RenderDrawLine(sdl, 0, footerY, kSidePanelWidth - 1, footerY);

    const std::string statsLine1 =
        "KE: " + fmtFloat(linearKE + angularKE, 1) + " J   Bodies: " + std::to_string(bodyCount) +
        (softBodyCount > 0 ? ("   Soft: " + std::to_string(softBodyCount)) : "");
    const std::string statsLine2 =
        "Pairs: " + std::to_string(stats.broadPhasePairCount) +
        "  Contacts: " + std::to_string(stats.activeContactCount) +
        "  Sleep: " + std::to_string(stats.sleepingBodyCount);

    textRenderer.drawText(14, footerY + 9, statsLine1, SDL_Color{ 130, 212, 255, 255 }, TextStyle::Mono);
    textRenderer.drawText(14, footerY + 29, statsLine2, SDL_Color{ 170, 188, 210, 255 }, TextStyle::Mono);

    return actions;
}

void EditorUI::drawEmptyCanvasHint(SDL_Renderer* sdl) const
{
    const SDL_Rect canvas = getCanvasRect();
    const int cx = canvas.x + canvas.w / 2;
    const int cy = canvas.y + canvas.h / 2 - 48;

    auto drawCentered = [&](int y, const std::string& msg, SDL_Color col, TextStyle st)
    {
        const int w = textRenderer.measureWidth(msg, st);
        textRenderer.drawText(cx - w / 2, y, msg, col, st);
    };

    drawCentered(cy, "PHYSICS SIMULATION STUDIO", SDL_Color{ 115, 175, 235, 190 }, TextStyle::Header);
    drawCentered(cy + 26, "Left tabs: Create objects, build Joints, tune World gravity & solver", SDL_Color{ 148, 162, 184, 175 }, TextStyle::Body);
    drawCentered(cy + 48, "Try Aim Launch (with ballistic arc) or Blast / Vortex in Joints", SDL_Color{ 148, 162, 184, 175 }, TextStyle::Body);
    drawCentered(cy + 70, "Top bar: switch Blank <-> F1..F5 presets, 0.25x Slow-Mo, or Step", SDL_Color{ 125, 148, 178, 170 }, TextStyle::Small);
}
