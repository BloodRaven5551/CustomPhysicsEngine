#include "Renderer/EditorUI.h"

#include <algorithm>
#include <cctype>
#include <cmath>
#include <functional>
#include <iomanip>
#include <sstream>
#include <vector>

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
            return "Box (OBB)";
        case ColliderType::Polygon:
            return "Polygon";
        case ColliderType::Capsule:
            return "Capsule";
        case ColliderType::Compound:
            return "Compound";
        case ColliderType::Chain:
            return "Terrain Chain";
        default:
            return "Body";
        }
    }

    std::vector<std::string> wrapWords(
        const TextRenderer& textRenderer,
        const std::string& text,
        int maxWidth,
        TextStyle style
    )
    {
        std::vector<std::string> lines;
        std::istringstream words(text);
        std::string word;
        std::string current;

        while (words >> word)
        {
            const std::string candidate = current.empty() ? word : (current + " " + word);
            if (textRenderer.measureWidth(candidate, style) <= maxWidth)
            {
                current = candidate;
            }
            else
            {
                if (!current.empty())
                {
                    lines.push_back(current);
                }
                current = word;
            }
        }
        if (!current.empty())
        {
            lines.push_back(current);
        }
        return lines;
    }

    const char* getJointDescription(JointBuildType type)
    {
        switch (type)
        {
        case JointBuildType::Revolute:
            return "Hinge pin: bodies rotate freely around anchor (optional motor).";
        case JointBuildType::Weld:
            return "Rigid weld: locks bodies together so they move as one unit.";
        case JointBuildType::Prismatic:
            return "Linear slider: bodies slide along one axis without rotating.";
        case JointBuildType::Wheel:
            return "Wheel suspension: spring axis + drive rotation for vehicles.";
        case JointBuildType::PinWorld:
            return "World pin: locks clicked body to background at cursor pivot.";
        case JointBuildType::Distance:
        default:
            return "Spring/Rod: keeps distance (Hz=0 rigid rod, Hz>0 bouncy spring).";
        }
    }

    const char* getScenePresetLabel(int sceneIndex)
    {
        switch (sceneIndex)
        {
        case 0: return "Blank Arena";
        case 1: return "F1 Mixed Sandbox";
        case 2: return "F2 Siege & Demolition";
        case 3: return "F3 Dominoes & Pendulum";
        case 4: return "F4 Vehicle & Gears";
        case 5: return "F5 Fluids, Soft & Conveyors";
        case 6: return "F6 Rube Goldberg Factory";
        default: return "Custom Scene";
        }
    }

    const char* getActiveToolLabel(WorkbenchTool tool)
    {
        switch (tool)
        {
        case WorkbenchTool::Drag: return "Select / Drag (W)";
        case WorkbenchTool::Move: return "Move (G)";
        case WorkbenchTool::Rotate: return "Rotate (R)";
        case WorkbenchTool::Scale: return "Scale (S)";
        case WorkbenchTool::Spawn: return "Spawn";
        case WorkbenchTool::Launch: return "Launch";
        case WorkbenchTool::BuildJoint: return "Joint Builder";
        case WorkbenchTool::Blast: return "Blast Field";
        case WorkbenchTool::Vortex: return "Vortex Field";
        case WorkbenchTool::Repel: return "Repel Field";
        case WorkbenchTool::Measure: return "Measure / Ray";
        case WorkbenchTool::Inspect: return "Inspect";
        case WorkbenchTool::SketchTerrain: return "Terrain Sketch (P)";
        case WorkbenchTool::Slice: return "Slicer Blade (/)";
        case WorkbenchTool::PourFluid: return "Pour Fluid/Sand (U)";
        default: return "Tool";
        }
    }
}

SDL_Rect EditorUI::getCanvasRect(
    int winWidth,
    int winHeight,
    bool leftCollapsed,
    bool rightCollapsed
)
{
    const int leftW = leftCollapsed ? 0 : kLeftToolbarWidth;
    const int rightW = rightCollapsed ? 0 : kSidePanelWidth;
    return SDL_Rect{
        leftW,
        kTopChromeHeight,
        std::max(100, winWidth - leftW - rightW),
        std::max(100, winHeight - kTopChromeHeight - kBottomBarHeight)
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
    else if (event.type == SDL_TEXTINPUT && commandPaletteOpen)
    {
        for (const char ch : std::string(event.text.text))
        {
            const unsigned char uch = static_cast<unsigned char>(ch);
            if (uch >= 32 && uch <= 126 && commandPaletteQuery.size() < 64)
            {
                commandPaletteQuery.push_back(ch);
            }
        }
        commandPaletteSelectedIndex = 0;
        commandPaletteScrollOffset = 0;
    }
    else if (event.type == SDL_MOUSEWHEEL && commandPaletteOpen)
    {
        if (commandPaletteLastResultCount > 0)
        {
            commandPaletteScrollOffset = std::max(0, commandPaletteScrollOffset - event.wheel.y * 2);
            const int maxSel = commandPaletteLastResultCount - 1;
            commandPaletteSelectedIndex = std::clamp(commandPaletteSelectedIndex - event.wheel.y, 0, maxSel);
        }
    }
    else if (event.type == SDL_MOUSEWHEEL && triggerGraphOpen)
    {
        const int maxScroll = std::max(0, triggerGraphContentHeight - triggerGraphCanvasRect.h);
        triggerGraphScrollPx = std::clamp(triggerGraphScrollPx - event.wheel.y * 28, 0, maxScroll);
    }
    else if (event.type == SDL_MOUSEWHEEL &&
             !showHelpOverlay &&
             !commandPaletteOpen &&
             !triggerGraphOpen &&
             !radialPieOpen &&
             openMenuIndex < 0 &&
             prefabShelfRect.w > 0 &&
             isInside(prefabShelfRect, mouseX, mouseY))
    {
        const int maxScroll = std::max(0, shelfContentHeight - prefabShelfContentRect.h);
        shelfScrollPx = std::clamp(shelfScrollPx - event.wheel.y * 28, 0, maxScroll);
    }
    else if (event.type == SDL_MOUSEWHEEL &&
             !sidebarCollapsed &&
             !showHelpOverlay &&
             !commandPaletteOpen &&
             !triggerGraphOpen &&
             openMenuIndex < 0)
    {
        if (outlinerListRect.h > 0 && isInside(outlinerListRect, mouseX, mouseY))
        {
            const int maxScroll = std::max(0, outlinerContentHeight - outlinerListRect.h);
            outlinerScrollPx = std::clamp(outlinerScrollPx - event.wheel.y * 22, 0, maxScroll);
        }
        else if (propertiesViewportRect.h > 0 && isInside(propertiesViewportRect, mouseX, mouseY))
        {
            const int maxScroll = std::max(0, propertiesContentHeight - propertiesViewportRect.h);
            propertiesScrollPx = std::clamp(propertiesScrollPx - event.wheel.y * 24, 0, maxScroll);
        }
    }
    else if (event.type == SDL_KEYUP && event.key.keysym.sym == SDLK_z && radialPieOpen)
    {
        if (radialPieKeyHeld)
        {
            radialPieKeyHeld = false;
            if (radialPieHoveredSlice >= 0)
            {
                radialPieExecuteRequested = true;
            }
        }
    }
    else if (event.type == SDL_KEYDOWN)
    {
        const bool ctrlHeld = (event.key.keysym.mod & KMOD_CTRL) != 0;
        const bool shiftHeld = (event.key.keysym.mod & KMOD_SHIFT) != 0;
        const bool altHeld = (event.key.keysym.mod & KMOD_ALT) != 0;
        if (event.key.keysym.sym == SDLK_k && ctrlHeld && event.key.repeat == 0)
        {
            if (commandPaletteOpen)
            {
                closeCommandPalette();
            }
            else
            {
                openCommandPalette();
            }
        }
        else if (event.key.keysym.sym == SDLK_z &&
                 !ctrlHeld && !shiftHeld && !altHeld &&
                 !commandPaletteOpen &&
                 !triggerGraphOpen &&
                 !showHelpOverlay &&
                 event.key.repeat == 0)
        {
            if (radialPieOpen)
            {
                closeRadialPie();
            }
            else
            {
                openRadialPieAtCursor();
                radialPieKeyHeld = true;
            }
        }
        else if (commandPaletteOpen)
        {
            if (event.key.keysym.sym == SDLK_ESCAPE)
            {
                closeCommandPalette();
            }
            else if (event.key.keysym.sym == SDLK_BACKSPACE)
            {
                if (ctrlHeld)
                {
                    commandPaletteQuery.clear();
                }
                else if (!commandPaletteQuery.empty())
                {
                    commandPaletteQuery.pop_back();
                }
                commandPaletteSelectedIndex = 0;
                commandPaletteScrollOffset = 0;
            }
            else if (event.key.keysym.sym == SDLK_DOWN)
            {
                if (commandPaletteLastResultCount > 0)
                {
                    commandPaletteSelectedIndex = (commandPaletteSelectedIndex + 1) % commandPaletteLastResultCount;
                }
            }
            else if (event.key.keysym.sym == SDLK_UP)
            {
                if (commandPaletteLastResultCount > 0)
                {
                    commandPaletteSelectedIndex =
                        (commandPaletteSelectedIndex - 1 + commandPaletteLastResultCount) % commandPaletteLastResultCount;
                }
            }
            else if (event.key.keysym.sym == SDLK_PAGEDOWN)
            {
                if (commandPaletteLastResultCount > 0)
                {
                    commandPaletteSelectedIndex =
                        std::min(commandPaletteLastResultCount - 1, commandPaletteSelectedIndex + 6);
                }
            }
            else if (event.key.keysym.sym == SDLK_PAGEUP)
            {
                commandPaletteSelectedIndex = std::max(0, commandPaletteSelectedIndex - 6);
            }
            else if (event.key.keysym.sym == SDLK_HOME)
            {
                commandPaletteSelectedIndex = 0;
                commandPaletteScrollOffset = 0;
            }
            else if (event.key.keysym.sym == SDLK_END)
            {
                if (commandPaletteLastResultCount > 0)
                {
                    commandPaletteSelectedIndex = commandPaletteLastResultCount - 1;
                }
            }
            else if (event.key.keysym.sym == SDLK_RETURN || event.key.keysym.sym == SDLK_KP_ENTER)
            {
                commandPaletteExecuteRequested = true;
            }
        }
        else if (event.key.keysym.sym == SDLK_ESCAPE)
        {
            if (radialPieOpen)
            {
                closeRadialPie();
            }
            else if (triggerGraphOpen)
            {
                triggerGraphOpen = false;
                triggerGraphDragFromRule = -1;
            }
            else if (showHelpOverlay)
            {
                showHelpOverlay = false;
            }
            else if (openMenuIndex >= 0)
            {
                openMenuIndex = -1;
            }
        }
    }
}

void EditorUI::openCommandPalette()
{
    commandPaletteOpen = true;
    commandPaletteQuery.clear();
    commandPaletteSelectedIndex = 0;
    commandPaletteScrollOffset = 0;
    commandPaletteExecuteRequested = false;
    openMenuIndex = -1;
    showHelpOverlay = false;
    triggerGraphOpen = false;
    triggerGraphDragFromRule = -1;
    closeRadialPie();
    SDL_StartTextInput();
}

void EditorUI::openRadialPieAtCursor()
{
    radialPieOpen = true;
    radialPieKeyHeld = false;
    radialPieHoveredSlice = -1;
    radialPieExecuteRequested = false;
    openMenuIndex = -1;
    showHelpOverlay = false;
    triggerGraphOpen = false;
    triggerGraphDragFromRule = -1;
    const int marginX = 136;
    const int marginTop = 136;
    const int marginBot = 164;
    radialPieCenterX = std::clamp(mouseX, marginX, std::max(marginX, windowWidth - marginX));
    radialPieCenterY = std::clamp(mouseY, marginTop, std::max(marginTop, windowHeight - marginBot));
}

void EditorUI::closeRadialPie()
{
    radialPieOpen = false;
    radialPieKeyHeld = false;
    radialPieHoveredSlice = -1;
    radialPieExecuteRequested = false;
}

void EditorUI::closeCommandPalette()
{
    commandPaletteOpen = false;
    commandPaletteExecuteRequested = false;
    commandPaletteModalRect = SDL_Rect{ 0, 0, 0, 0 };
    commandPaletteListRect = SDL_Rect{ 0, 0, 0, 0 };
    SDL_StopTextInput();
}

void EditorUI::endFrame()
{
    mouseJustPressed = false;
    mouseJustReleased = false;
}

SDL_Color EditorUI::accentColor() const
{
    switch (std::clamp(accentIndex, 0, 4))
    {
    case 1: return SDL_Color{ 217, 130, 43, 255 }; // Amber Gold
    case 2: return SDL_Color{ 38, 162, 138, 255 }; // Emerald Teal
    case 3: return SDL_Color{ 208, 72, 92, 255 };  // Crimson Rose
    case 4: return SDL_Color{ 132, 94, 212, 255 }; // Violet Slate
    case 0:
    default: return SDL_Color{ 71, 114, 179, 255 }; // Studio Blue
    }
}

bool EditorUI::isPointerOverUI(int x, int y) const
{
    if (showHelpOverlay || openMenuIndex >= 0 || commandPaletteOpen || triggerGraphOpen || radialPieOpen)
    {
        return true;
    }
    if (y < kTopChromeHeight || y >= windowHeight - kBottomBarHeight)
    {
        return true;
    }
    if (replayBarRect.w > 0 && isInside(replayBarRect, x, y))
    {
        return true;
    }
    if (prefabShelfRect.w > 0 && isInside(prefabShelfRect, x, y))
    {
        return true;
    }
    if (!leftToolbarCollapsed && x < kLeftToolbarWidth)
    {
        return true;
    }
    return !sidebarCollapsed && x >= windowWidth - kSidePanelWidth;
}

bool EditorUI::isPointerCaptured() const
{
    return activeSliderId != 0 || draggingShelfPrefabId >= 0 || shelfMoving || shelfResizing || isPointerOverUI(mouseX, mouseY);
}

bool EditorUI::isInside(const SDL_Rect& rect, int x, int y) const
{
    return x >= rect.x &&
           x < rect.x + rect.w &&
           y >= rect.y &&
           y < rect.y + rect.h;
}

void EditorUI::queueTooltip(
    int anchorX,
    int anchorY,
    const std::string& title,
    const std::string& body
)
{
    activeTooltip.active = true;
    activeTooltip.anchorX = anchorX;
    activeTooltip.anchorY = anchorY;
    activeTooltip.title = title;
    activeTooltip.body = body;
}

void EditorUI::drawHelpBadge(
    SDL_Renderer* sdl,
    int x,
    int y,
    const std::string& title,
    const std::string& body
)
{
    const SDL_Rect badge{ x, y, 15, 15 };
    const bool hovered = isInside(badge, mouseX, mouseY);

    SDL_SetRenderDrawColor(
        sdl,
        hovered ? 71 : 42,
        hovered ? 114 : 42,
        hovered ? 179 : 42,
        255
    );
    SDL_RenderFillRect(sdl, &badge);

    SDL_SetRenderDrawColor(
        sdl,
        hovered ? 120 : 68,
        hovered ? 165 : 68,
        hovered ? 235 : 68,
        255
    );
    SDL_RenderDrawRect(sdl, &badge);

    const SDL_Color qCol = hovered
        ? SDL_Color{ 255, 255, 255, 255 }
        : SDL_Color{ 165, 168, 174, 255 };
    textRenderer.drawText(x + 5, y + 1, "?", qCol, TextStyle::Small);

    if (hovered)
    {
        queueTooltip(x + 20, y - 4, title, body);
    }
}

void EditorUI::drawSectionLabel(
    SDL_Renderer* sdl,
    int x,
    int y,
    int w,
    const std::string& title,
    const std::string& helpTitle,
    const std::string& helpBody
)
{
    const SDL_Color titleCol = lightTheme ? SDL_Color{ 62, 74, 92, 255 } : SDL_Color{ 148, 152, 160, 255 };
    textRenderer.drawText(x, y, title, titleCol, TextStyle::Small);
    if (!helpTitle.empty())
    {
        const int tw = textRenderer.measureWidth(title, TextStyle::Small);
        drawHelpBadge(sdl, x + tw + 6, y, helpTitle, helpBody);
    }
    if (lightTheme) SDL_SetRenderDrawColor(sdl, 200, 208, 222, 255);
    else SDL_SetRenderDrawColor(sdl, 56, 56, 56, 255);
    SDL_RenderDrawLine(sdl, x, y + 18, x + w, y + 18);
}

void EditorUI::drawGuideBox(
    SDL_Renderer* sdl,
    int x,
    int y,
    int w,
    const std::string& line1,
    const std::string& line2,
    SDL_Color accent
) const
{
    const int h = line2.empty() ? 28 : 42;
    const SDL_Rect box{ x, y, w, h };
    if (lightTheme) SDL_SetRenderDrawColor(sdl, 238, 242, 248, 255);
    else SDL_SetRenderDrawColor(sdl, 26, 26, 26, 255);
    SDL_RenderFillRect(sdl, &box);
    if (lightTheme) SDL_SetRenderDrawColor(sdl, 198, 208, 222, 255);
    else SDL_SetRenderDrawColor(sdl, 48, 48, 48, 255);
    SDL_RenderDrawRect(sdl, &box);

    const SDL_Rect bar{ x, y, 3, h };
    SDL_SetRenderDrawColor(sdl, accent.r, accent.g, accent.b, 255);
    SDL_RenderFillRect(sdl, &bar);

    textRenderer.drawText(x + 9, y + 5, line1, lightTheme ? SDL_Color{ 28, 34, 46, 255 } : SDL_Color{ 222, 224, 228, 255 }, TextStyle::Small);
    if (!line2.empty())
    {
        textRenderer.drawText(x + 9, y + 21, line2, lightTheme ? SDL_Color{ 82, 94, 112, 255 } : SDL_Color{ 162, 166, 174, 255 }, TextStyle::Small);
    }
}

bool EditorUI::drawPillButton(
    SDL_Renderer* sdl,
    const SDL_Rect& rect,
    const std::string& label,
    bool active,
    SDL_Color activeFill,
    bool compact
) const
{
    const bool hovered = isInside(rect, mouseX, mouseY);
    if (active)
    {
        SDL_SetRenderDrawColor(sdl, activeFill.r, activeFill.g, activeFill.b, 255);
    }
    else if (hovered)
    {
        if (lightTheme) SDL_SetRenderDrawColor(sdl, 214, 222, 236, 255);
        else SDL_SetRenderDrawColor(sdl, 66, 66, 66, 255);
    }
    else
    {
        if (lightTheme) SDL_SetRenderDrawColor(sdl, 232, 237, 245, 255);
        else SDL_SetRenderDrawColor(sdl, 48, 48, 48, 255);
    }
    SDL_RenderFillRect(sdl, &rect);

    if (active)
    {
        SDL_SetRenderDrawColor(sdl, std::min(255, activeFill.r + 35), std::min(255, activeFill.g + 35), std::min(255, activeFill.b + 35), 255);
    }
    else if (lightTheme)
    {
        SDL_SetRenderDrawColor(sdl, hovered ? 148 : 192, hovered ? 164 : 202, hovered ? 188 : 218, 255);
    }
    else
    {
        SDL_SetRenderDrawColor(sdl, hovered ? 84 : 62, hovered ? 84 : 62, hovered ? 92 : 62, 255);
    }
    SDL_RenderDrawRect(sdl, &rect);

    const TextStyle style = compact ? TextStyle::Small : TextStyle::Body;
    const int tw = textRenderer.measureWidth(label, style);
    const int th = textRenderer.getLineHeight(style);
    const SDL_Color textCol = active
        ? SDL_Color{ 252, 253, 255, 255 }
        : (lightTheme
            ? (hovered ? SDL_Color{ 18, 24, 34, 255 } : SDL_Color{ 42, 52, 68, 255 })
            : (hovered ? SDL_Color{ 242, 244, 248, 255 } : SDL_Color{ 204, 208, 214, 255 }));

    textRenderer.drawText(
        rect.x + std::max(4, (rect.w - tw) / 2),
        rect.y + std::max(2, (rect.h - th) / 2),
        label,
        textCol,
        style
    );

    return hovered && mouseJustPressed && activeSliderId == 0;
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
        if (lightTheme) SDL_SetRenderDrawColor(sdl, 250, 252, 255, 255);
        else SDL_SetRenderDrawColor(sdl, 38, 38, 38, 255);
    }
    else if (hovered)
    {
        if (lightTheme) SDL_SetRenderDrawColor(sdl, 232, 238, 246, 255);
        else SDL_SetRenderDrawColor(sdl, 32, 32, 32, 255);
    }
    else
    {
        if (lightTheme) SDL_SetRenderDrawColor(sdl, 222, 228, 238, 255);
        else SDL_SetRenderDrawColor(sdl, 26, 26, 26, 255);
    }
    SDL_RenderFillRect(sdl, &rect);

    if (active)
    {
        const SDL_Rect indicator{ rect.x + 6, rect.y + rect.h - 2, rect.w - 12, 2 };
        const SDL_Color acc = accentColor();
        SDL_SetRenderDrawColor(sdl, acc.r, acc.g, acc.b, 255);
        SDL_RenderFillRect(sdl, &indicator);
    }

    const int tw = textRenderer.measureWidth(label, TextStyle::Header);
    const int th = textRenderer.getLineHeight(TextStyle::Header);
    const SDL_Color col = lightTheme
        ? (active ? SDL_Color{ 20, 28, 42, 255 } : (hovered ? SDL_Color{ 48, 58, 74, 255 } : SDL_Color{ 98, 108, 126, 255 }))
        : (active ? SDL_Color{ 240, 242, 246, 255 } : (hovered ? SDL_Color{ 205, 208, 214, 255 } : SDL_Color{ 142, 146, 154, 255 }));
    textRenderer.drawText(
        rect.x + (rect.w - tw) / 2,
        rect.y + (rect.h - th) / 2,
        label,
        col,
        TextStyle::Header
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
    const std::string& helpTitle,
    const std::string& helpBody,
    SDL_Color onColor
)
{
    const int labelW = textRenderer.measureWidth(label, TextStyle::Body);
    if (!helpTitle.empty())
    {
        drawHelpBadge(sdl, x + labelW + 6, y + 4, helpTitle, helpBody);
    }

    const int swW = 32;
    const int swH = 16;
    const int swX = x + w - swW;
    const int swY = y + 4;
    const SDL_Rect rowHit{ x, y, w, 24 };
    const SDL_Rect helpExclude{ x + labelW + 4, y + 2, 19, 19 };
    const bool overRow = isInside(rowHit, mouseX, mouseY) &&
                         (helpTitle.empty() || !isInside(helpExclude, mouseX, mouseY));

    const int th = textRenderer.getLineHeight(TextStyle::Body);
    textRenderer.drawText(
        x,
        y + (24 - th) / 2,
        label,
        lightTheme
            ? (overRow ? SDL_Color{ 18, 24, 34, 255 } : SDL_Color{ 42, 52, 68, 255 })
            : (overRow ? SDL_Color{ 242, 244, 248, 255 } : SDL_Color{ 200, 204, 210, 255 }),
        TextStyle::Body
    );

    const SDL_Rect track{ swX, swY, swW, swH };
    if (value)
    {
        SDL_SetRenderDrawColor(sdl, onColor.r, onColor.g, onColor.b, 225);
    }
    else
    {
        if (lightTheme) SDL_SetRenderDrawColor(sdl, 188, 198, 214, 255);
        else SDL_SetRenderDrawColor(sdl, 56, 56, 56, 255);
    }
    SDL_RenderFillRect(sdl, &track);

    const SDL_Rect knob{
        value ? (swX + swW - 14) : (swX + 2),
        swY + 2,
        12,
        12
    };
    SDL_SetRenderDrawColor(sdl, 245, 248, 255, 255);
    SDL_RenderFillRect(sdl, &knob);

    if (overRow && mouseJustPressed && activeSliderId == 0)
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
    const std::string& helpTitle,
    const std::string& helpBody
)
{
    constexpr int kBarH = 22;
    const SDL_Rect barRect{ x, y, w, kBarH };
    const int lw = textRenderer.measureWidth(label, TextStyle::Small);
    const SDL_Rect helpExclude{ x + 6 + lw + 3, y + 3, 17, 17 };
    const bool overHelp = !helpTitle.empty() && isInside(helpExclude, mouseX, mouseY);
    const bool hovered = enabled && isInside(barRect, mouseX, mouseY) && !overHelp;
    if (enabled && hovered && mouseJustPressed)
    {
        activeSliderId = widgetId;
    }

    const bool active = enabled && (activeSliderId == widgetId);
    bool changed = false;
    if (active && mouseDown)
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

    // Recessed value-bar container
    if (lightTheme)
    {
        SDL_SetRenderDrawColor(
            sdl,
            enabled ? (hovered || active ? 226 : 235) : 240,
            enabled ? (hovered || active ? 232 : 240) : 242,
            enabled ? (hovered || active ? 242 : 248) : 246,
            255
        );
    }
    else
    {
        SDL_SetRenderDrawColor(
            sdl,
            enabled ? (hovered || active ? 46 : 38) : 30,
            enabled ? (hovered || active ? 46 : 38) : 30,
            enabled ? (hovered || active ? 46 : 38) : 30,
            255
        );
    }
    SDL_RenderFillRect(sdl, &barRect);

    // Proportional horizontal fill inside the bar
    const float denom = std::max(1e-5f, maxVal - minVal);
    const float t = std::clamp((value - minVal) / denom, 0.0f, 1.0f);
    const int innerW = std::max(0, w - 2);
    const int fillW = static_cast<int>(std::round(t * static_cast<float>(innerW)));
    if (fillW > 0)
    {
        const SDL_Rect fillRect{ x + 1, y + 1, fillW, kBarH - 2 };
        if (enabled)
        {
            SDL_SetRenderDrawColor(
                sdl,
                active ? 86 : (hovered ? 78 : 66),
                active ? 136 : (hovered ? 124 : 106),
                active ? 210 : (hovered ? 192 : 166),
                255
            );
        }
        else
        {
            SDL_SetRenderDrawColor(sdl, 52, 52, 54, 255);
        }
        SDL_RenderFillRect(sdl, &fillRect);
    }

    // Crisp leading-edge bar hairline when enabled
    if (enabled)
    {
        const int edgeX = std::clamp(x + 1 + fillW, x + 1, x + w - 2);
        SDL_SetRenderDrawColor(
            sdl,
            (active || hovered) ? 185 : 130,
            (active || hovered) ? 215 : 172,
            (active || hovered) ? 255 : 228,
            255
        );
        SDL_RenderDrawLine(sdl, edgeX, y + 2, edgeX, y + kBarH - 3);
    }

    SDL_SetRenderDrawColor(
        sdl,
        active ? 105 : (hovered ? 84 : 58),
        active ? 148 : (hovered ? 86 : 58),
        active ? 215 : (hovered ? 92 : 58),
        255
    );
    SDL_RenderDrawRect(sdl, &barRect);

    const SDL_Color lblCol = enabled
        ? (lightTheme ? SDL_Color{ 24, 32, 46, 255 } : SDL_Color{ 226, 228, 234, 255 })
        : SDL_Color{ 126, 134, 146, 255 };
    const SDL_Color valCol = enabled
        ? (lightTheme ? SDL_Color{ 16, 24, 38, 255 } : SDL_Color{ 244, 246, 250, 255 })
        : SDL_Color{ 126, 134, 146, 255 };

    const int textY = y + (kBarH - textRenderer.getLineHeight(TextStyle::Small)) / 2;
    textRenderer.drawText(x + 6, textY, label, lblCol, TextStyle::Small);
    if (!helpTitle.empty())
    {
        drawHelpBadge(sdl, x + 6 + lw + 4, y + 3, helpTitle, helpBody);
    }

    const std::string valStr = fmtFloat(value, precision) + suffix;
    const int valW = textRenderer.measureWidth(valStr, TextStyle::Mono);
    textRenderer.drawText(x + w - valW - 6, textY, valStr, valCol, TextStyle::Mono);

    return changed;
}

void EditorUI::renderTooltipOverlay(SDL_Renderer* sdl) const
{
    if (!activeTooltip.active)
    {
        return;
    }

    constexpr int kBoxWidth = 256;
    constexpr int kPad = 10;
    const auto lines = wrapWords(
        textRenderer,
        activeTooltip.body,
        kBoxWidth - kPad * 2,
        TextStyle::Small
    );

    const int lineH = textRenderer.getLineHeight(TextStyle::Small) + 2;
    const int titleH = textRenderer.getLineHeight(TextStyle::Header) + 4;
    const int boxHeight = kPad * 2 + titleH + static_cast<int>(lines.size()) * lineH;

    int bx = std::min(activeTooltip.anchorX, windowWidth - kBoxWidth - 10);
    int by = std::min(activeTooltip.anchorY, windowHeight - boxHeight - 10);
    bx = std::max(8, bx);
    by = std::max(8, by);

    const SDL_Rect shadow{ bx + 3, by + 4, kBoxWidth, boxHeight };
    SDL_SetRenderDrawColor(sdl, lightTheme ? 40 : 8, lightTheme ? 52 : 8, lightTheme ? 70 : 8, lightTheme ? 65 : 195);
    SDL_RenderFillRect(sdl, &shadow);

    const SDL_Rect box{ bx, by, kBoxWidth, boxHeight };
    if (lightTheme) SDL_SetRenderDrawColor(sdl, 248, 250, 253, 252);
    else SDL_SetRenderDrawColor(sdl, 30, 30, 30, 250);
    SDL_RenderFillRect(sdl, &box);
    const SDL_Color acc = accentColor();
    SDL_SetRenderDrawColor(sdl, acc.r, acc.g, acc.b, 255);
    SDL_RenderDrawRect(sdl, &box);

    textRenderer.drawText(
        bx + kPad,
        by + kPad - 2,
        activeTooltip.title,
        lightTheme ? SDL_Color{ 36, 78, 148, 255 } : SDL_Color{ 140, 185, 245, 255 },
        TextStyle::Header
    );

    int ty = by + kPad + titleH;
    for (const std::string& line : lines)
    {
        textRenderer.drawText(
            bx + kPad,
            ty,
            line,
            lightTheme ? SDL_Color{ 44, 52, 66, 255 } : SDL_Color{ 212, 222, 238, 255 },
            TextStyle::Small
        );
        ty += lineH;
    }
}

int EditorUI::renderCreateTab(
    SDL_Renderer* sdl,
    EditorViewState& state,
    EditorActions& actions,
    int sx,
    int sy,
    int sw
)
{
    const int quarterW = (sw - 12) / 4;
    const int thirdW = (sw - 8) / 3;
    const int halfW = (sw - 6) / 2;

    // 1. Tool Mode + Contextual Step-by-Step Guide
    drawSectionLabel(sdl, sx, sy, sw, "INTERACTION MODE");
    sy += 23;
    if (drawPillButton(sdl, SDL_Rect{ sx, sy, quarterW, 26 }, "Drag", state.activeTool == WorkbenchTool::Drag, SDL_Color{ 71, 114, 179, 255 }, true))
    {
        state.activeTool = WorkbenchTool::Drag;
    }
    if (drawPillButton(sdl, SDL_Rect{ sx + quarterW + 4, sy, quarterW, 26 }, "Spawn", state.activeTool == WorkbenchTool::Spawn, SDL_Color{ 71, 114, 179, 255 }, true))
    {
        state.activeTool = WorkbenchTool::Spawn;
    }
    if (drawPillButton(sdl, SDL_Rect{ sx + (quarterW + 4) * 2, sy, quarterW, 26 }, "Launch", state.activeTool == WorkbenchTool::Launch, SDL_Color{ 217, 130, 43, 255 }, true))
    {
        state.activeTool = WorkbenchTool::Launch;
    }
    if (drawPillButton(sdl, SDL_Rect{ sx + (quarterW + 4) * 3, sy, quarterW, 26 }, "Measure", state.activeTool == WorkbenchTool::Measure, SDL_Color{ 48, 152, 116, 255 }, true))
    {
        state.activeTool = WorkbenchTool::Measure;
    }
    sy += 30;
    if (drawPillButton(sdl, SDL_Rect{ sx, sy, halfW, 24 }, "Sketch Terrain (P)", state.activeTool == WorkbenchTool::SketchTerrain, SDL_Color{ 24, 165, 148, 255 }, true))
    {
        state.activeTool = WorkbenchTool::SketchTerrain;
    }
    if (drawPillButton(sdl, SDL_Rect{ sx + halfW + 6, sy, halfW, 24 }, "Slicer Blade (/)", state.activeTool == WorkbenchTool::Slice, SDL_Color{ 225, 72, 138, 255 }, true))
    {
        state.activeTool = WorkbenchTool::Slice;
    }
    sy += 28;
    if (drawPillButton(sdl, SDL_Rect{ sx, sy, sw, 22 }, "Pour Fluid / Sand (U)", state.activeTool == WorkbenchTool::PourFluid, SDL_Color{ 36, 156, 232, 255 }, true))
    {
        state.activeTool = WorkbenchTool::PourFluid;
    }
    sy += 27;

    if (state.activeTool == WorkbenchTool::SketchTerrain)
    {
        drawGuideBox(sdl, sx, sy, sw, "Freehand: hold Left-drag & release to build.", "Polyline: click points, then Right-click or Finish.", SDL_Color{ 24, 165, 148, 255 });
        sy += 50;
        drawSwitchRow(sdl, sx, sy, sw, "One-Sided Terrain Edge", state.sketchOneSided, "One-Sided Chain", "Solid from top side only vs solid on both sides.", SDL_Color{ 24, 165, 148, 255 });
        sy += 22;
        drawSwitchRow(sdl, sx, sy, sw, "Closed Loop Contour", state.sketchClosedLoop, "Closed Loop", "Connects the last drawn vertex back to the start point.", SDL_Color{ 46, 124, 246, 255 });
        sy += 22;
        drawSlider(sdl, 450, sx, sy, sw, "Edge Thickness", state.sketchEdgeRadius, 0.02f, 0.18f, " m", 2, true);
        sy += 26;
        if (drawPillButton(sdl, SDL_Rect{ sx, sy, halfW, 22 }, "Finish Chain", false, SDL_Color{ 24, 165, 148, 255 }, true))
        {
            actions.commitTerrainSketch = true;
        }
        if (drawPillButton(sdl, SDL_Rect{ sx + halfW + 6, sy, halfW, 22 }, "Clear Draft", false, SDL_Color{ 192, 68, 68, 255 }, true))
        {
            actions.clearTerrainSketch = true;
        }
        sy += 28;
    }
    else
    {
        if (state.activeTool == WorkbenchTool::Launch)
        {
            drawGuideBox(sdl, sx, sy, sw, "1. Hold left click in arena  2. Pull back to aim.", "3. Release to fire body with trajectory arc.", SDL_Color{ 217, 130, 43, 255 });
        }
        else if (state.activeTool == WorkbenchTool::Spawn)
        {
            drawGuideBox(sdl, sx, sy, sw, "1. Pick a shape & properties below.", "2. Left-click anywhere in arena to place it.");
        }
        else if (state.activeTool == WorkbenchTool::Measure)
        {
            drawGuideBox(sdl, sx, sy, sw, "1. Click & drag between any two points.", "2. Read distance & surface raycast hit.", SDL_Color{ 48, 152, 116, 255 });
        }
        else if (state.activeTool == WorkbenchTool::Slice)
        {
            drawGuideBox(sdl, sx, sy, sw, "1. Drag blade across polygons, cloth, ropes.", "2. Release to slice shapes, soft links & joints!", SDL_Color{ 225, 72, 138, 255 });
        }
        else if (state.activeTool == WorkbenchTool::PourFluid)
        {
            drawGuideBox(sdl, sx, sy, sw, "1. Hold Left-drag to pour Water/Oil/Lava/Sand.", "2. Switch material in World -> SPH Fluid Solver.", SDL_Color{ 36, 156, 232, 255 });
        }
        else
        {
            drawGuideBox(sdl, sx, sy, sw, "1. Drag any shape to pull with a spring.", "2. Right-click empty space to quick-spawn.");
        }
        sy += 50;
    }

    // 2. Shape Picker
    drawSectionLabel(sdl, sx, sy, sw, "SHAPE");
    sy += 23;
    if (drawPillButton(sdl, SDL_Rect{ sx, sy, thirdW, 25 }, "Circle", state.spawn.shape == SpawnPresetShape::Circle, SDL_Color{ 71, 114, 179, 255 }, true))
    {
        state.spawn.shape = SpawnPresetShape::Circle;
    }
    if (drawPillButton(sdl, SDL_Rect{ sx + thirdW + 4, sy, thirdW, 25 }, "Box", state.spawn.shape == SpawnPresetShape::BoxOBB, SDL_Color{ 71, 114, 179, 255 }, true))
    {
        state.spawn.shape = SpawnPresetShape::BoxOBB;
    }
    if (drawPillButton(sdl, SDL_Rect{ sx + (thirdW + 4) * 2, sy, thirdW, 25 }, "N-Gon", state.spawn.shape == SpawnPresetShape::Polygon, SDL_Color{ 71, 114, 179, 255 }, true))
    {
        state.spawn.shape = SpawnPresetShape::Polygon;
    }
    sy += 29;
    if (drawPillButton(sdl, SDL_Rect{ sx, sy, thirdW, 25 }, "Capsule", state.spawn.shape == SpawnPresetShape::Capsule, SDL_Color{ 71, 114, 179, 255 }, true))
    {
        state.spawn.shape = SpawnPresetShape::Capsule;
    }
    if (drawPillButton(sdl, SDL_Rect{ sx + thirdW + 4, sy, thirdW, 25 }, "L-Shape", state.spawn.shape == SpawnPresetShape::CompoundL, SDL_Color{ 71, 114, 179, 255 }, true))
    {
        state.spawn.shape = SpawnPresetShape::CompoundL;
    }
    if (drawPillButton(sdl, SDL_Rect{ sx + (thirdW + 4) * 2, sy, thirdW, 25 }, "Platform", state.spawn.shape == SpawnPresetShape::Platform, SDL_Color{ 71, 114, 179, 255 }, true))
    {
        state.spawn.shape = SpawnPresetShape::Platform;
    }
    sy += 35;

    // 3. Clean Core Properties
    drawSectionLabel(
        sdl,
        sx,
        sy,
        sw,
        "BODY MOTION & PROPERTIES",
        "Body Motion Types",
        "Dynamic reacts to gravity & hits. Kinematic moves at fixed speed ignoring gravity/hits. Static never moves."
    );
    sy += 23;
    if (drawPillButton(sdl, SDL_Rect{ sx, sy, thirdW, 23 }, "Dynamic", state.spawn.bodyType == BodyType::Dynamic, SDL_Color{ 46, 124, 246, 255 }, true))
    {
        state.spawn.bodyType = BodyType::Dynamic;
    }
    if (drawPillButton(sdl, SDL_Rect{ sx + thirdW + 4, sy, thirdW, 23 }, "Kinematic", state.spawn.bodyType == BodyType::Kinematic, SDL_Color{ 24, 165, 148, 255 }, true))
    {
        state.spawn.bodyType = BodyType::Kinematic;
    }
    if (drawPillButton(sdl, SDL_Rect{ sx + (thirdW + 4) * 2, sy, thirdW, 23 }, "Static", state.spawn.bodyType == BodyType::Static, SDL_Color{ 218, 138, 32, 255 }, true))
    {
        state.spawn.bodyType = BodyType::Static;
    }
    sy += 28;

    drawSlider(sdl, 101, sx, sy, sw, "Mass", state.spawn.mass, 0.2f, 25.0f, " kg", 1, state.spawn.bodyType == BodyType::Dynamic);
    sy += 26;
    drawSlider(
        sdl,
        102,
        sx,
        sy,
        sw,
        "Bounce (Restitution)",
        state.spawn.restitution,
        0.0f,
        1.0f,
        "",
        2,
        true,
        "Restitution (Bounce)",
        "Controls how bouncy collisions are: 0.0 = dead thud (clay), 1.0 = full elastic rebound (superball)."
    );
    sy += 26;
    drawSlider(
        sdl,
        103,
        sx,
        sy,
        sw,
        "Surface Friction",
        state.spawn.friction,
        0.0f,
        1.0f,
        "",
        2,
        true,
        "Surface Friction",
        "Resists sliding between touching objects: 0.0 = frictionless ice, 1.0 = high-grip rubber."
    );
    sy += 26;
    drawSlider(sdl, 104, sx, sy, halfW, "Size Scale", state.spawn.scale, 0.4f, 2.2f, "x", 2, true);
    drawSlider(sdl, 107, sx + halfW + 6, sy, halfW, "Angle", state.spawn.angleDeg, -180.0f, 180.0f, " deg", 0, true);
    sy += 26;

    if (state.spawn.shape == SpawnPresetShape::Polygon)
    {
        float sidesF = static_cast<float>(state.spawn.polygonSides);
        if (drawSlider(sdl, 105, sx, sy, sw, "Polygon Sides", sidesF, 3.0f, 8.0f, "", 0, true))
        {
            state.spawn.polygonSides = std::clamp(static_cast<int>(std::round(sidesF)), 3, 8);
        }
        sy += 26;
    }

    // Collapsible Advanced Options (keeps UI minimal unless needed)
    const std::string advLabel = state.advancedSpawnOpen ? "- Advanced Options" : "+ Advanced Options";
    if (drawPillButton(sdl, SDL_Rect{ sx, sy, sw, 23 }, advLabel, state.advancedSpawnOpen, SDL_Color{ 71, 114, 179, 255 }, true))
    {
        state.advancedSpawnOpen = !state.advancedSpawnOpen;
    }
    sy += 27;

    if (state.advancedSpawnOpen)
    {
        drawSwitchRow(
            sdl,
            sx,
            sy,
            sw,
            "High-Speed Bullet (CCD)",
            state.spawn.isBullet,
            "Bullet CCD Flag",
            "Performs continuous swept collision checks so super-fast projectiles never tunnel through thin walls.",
            SDL_Color{ 196, 68, 72, 255 }
        );
        sy += 24;
        drawSwitchRow(
            sdl,
            sx,
            sy,
            sw,
            "Trigger Sensor Zone",
            state.spawn.isSensor,
            "Trigger Sensor",
            "Detects overlaps without physically blocking or bouncing bodies (useful for updrafts and trigger zones).",
            SDL_Color{ 48, 152, 116, 255 }
        );
        sy += 23;
        drawSwitchRow(
            sdl,
            sx,
            sy,
            sw,
            "Brittle / Shatterable",
            state.spawn.fracturable,
            "Voronoi Fracture",
            "Splits Box / Polygon / Circle bodies into convex Voronoi shards upon heavy impact or blast.",
            SDL_Color{ 235, 115, 70, 255 }
        );
        sy += 23;
        drawSwitchRow(
            sdl,
            sx,
            sy,
            sw,
            "Sticky / Adhesive",
            state.spawn.sticky,
            "Sticky Contact Welds",
            "Latches dynamically onto walls, floors, or other bodies upon impact until pulled past break strength.",
            SDL_Color{ 62, 212, 138, 255 }
        );
        sy += 25;
        drawSlider(sdl, 106, sx, sy, sw, "Initial Spin", state.spawn.initialSpin, -15.0f, 15.0f, " r/s", 1, state.spawn.bodyType != BodyType::Static);
        sy += 27;
    }

    // 4. Quick Prefabs (click button, then click anywhere on canvas to place!)
    sy += 4;
    drawSectionLabel(
        sdl,
        sx,
        sy,
        sw,
        "PREFABS (CLICK -> PLACE)",
        "Place Anywhere",
        "Click any prefab button below, then click anywhere on the canvas to place it right at your cursor."
    );
    sy += 23;
    drawSwitchRow(
        sdl,
        sx,
        sy,
        sw,
        "Tearable Soft Prefabs",
        state.spawn.tearableSoft,
        "Tearable Cloth / Ropes",
        "New Cloth, Rope, and Soft Ring prefabs tear/pop when stretched past 2.0x rest length.",
        SDL_Color{ 225, 72, 138, 255 }
    );
    sy += 23;
    auto togglePrefab = [&](PrefabPlacementType ptype)
    {
        state.pendingPrefab =
            (state.pendingPrefab == ptype) ? PrefabPlacementType::None : ptype;
    };
    const SDL_Color placeCyan{ 24, 165, 195, 255 };
    if (drawPillButton(sdl, SDL_Rect{ sx, sy, halfW, 24 }, "+ Soft Ring", state.pendingPrefab == PrefabPlacementType::SoftRing, placeCyan, true))
    {
        togglePrefab(PrefabPlacementType::SoftRing);
    }
    if (drawPillButton(sdl, SDL_Rect{ sx + halfW + 6, sy, halfW, 24 }, "+ Cloth Sheet", state.pendingPrefab == PrefabPlacementType::ClothSheet, placeCyan, true))
    {
        togglePrefab(PrefabPlacementType::ClothSheet);
    }
    sy += 28;
    if (drawPillButton(sdl, SDL_Rect{ sx, sy, halfW, 24 }, "+ Rope", state.pendingPrefab == PrefabPlacementType::Rope, placeCyan, true))
    {
        togglePrefab(PrefabPlacementType::Rope);
    }
    if (drawPillButton(sdl, SDL_Rect{ sx + halfW + 6, sy, halfW, 24 }, "+ Crate Tower", state.pendingPrefab == PrefabPlacementType::CrateTower, placeCyan, true))
    {
        togglePrefab(PrefabPlacementType::CrateTower);
    }
    sy += 28;
    if (drawPillButton(sdl, SDL_Rect{ sx, sy, thirdW, 24 }, "+ Bowl", state.pendingPrefab == PrefabPlacementType::TerrainBowl, SDL_Color{ 24, 165, 148, 255 }, true))
    {
        togglePrefab(PrefabPlacementType::TerrainBowl);
    }
    if (drawPillButton(sdl, SDL_Rect{ sx + thirdW + 4, sy, thirdW, 24 }, "+ Conveyor", state.pendingPrefab == PrefabPlacementType::ConveyorBelt, SDL_Color{ 218, 138, 32, 255 }, true))
    {
        togglePrefab(PrefabPlacementType::ConveyorBelt);
    }
    if (drawPillButton(sdl, SDL_Rect{ sx + (thirdW + 4) * 2, sy, thirdW, 24 }, "+ 1-Way", state.pendingPrefab == PrefabPlacementType::OneWayPlatform, SDL_Color{ 26, 168, 120, 255 }, true))
    {
        togglePrefab(PrefabPlacementType::OneWayPlatform);
    }
    sy += 28;
    if (drawPillButton(sdl, SDL_Rect{ sx, sy, halfW, 24 }, "+ Planet Well", state.pendingPrefab == PrefabPlacementType::PlanetWell, SDL_Color{ 70, 145, 235, 255 }, true))
    {
        togglePrefab(PrefabPlacementType::PlanetWell);
    }
    if (drawPillButton(sdl, SDL_Rect{ sx + halfW + 6, sy, halfW, 24 }, "+ 2-Stage Rocket", state.pendingPrefab == PrefabPlacementType::TwoStageRocket, SDL_Color{ 235, 130, 45, 255 }, true))
    {
        togglePrefab(PrefabPlacementType::TwoStageRocket);
    }
    return sy + 30;
}

int EditorUI::renderJointsTab(
    SDL_Renderer* sdl,
    EditorViewState& state,
    EditorActions& actions,
    bool hasPendingJointAnchor,
    int sx,
    int sy,
    int sw
)
{
    const int halfW = (sw - 6) / 2;
    const int thirdW = (sw - 8) / 3;

    // Clean segmented switcher between Joints and Force Effects
    if (drawPillButton(sdl, SDL_Rect{ sx, sy, halfW, 26 }, "Joint Builder", state.jointsSubMode == JointsSubMode::Constraints, SDL_Color{ 46, 124, 246, 255 }, true))
    {
        state.jointsSubMode = JointsSubMode::Constraints;
        state.activeTool = WorkbenchTool::BuildJoint;
    }
    if (drawPillButton(sdl, SDL_Rect{ sx + halfW + 6, sy, halfW, 26 }, "Force Effects", state.jointsSubMode == JointsSubMode::ForceFields, SDL_Color{ 218, 138, 32, 255 }, true))
    {
        state.jointsSubMode = JointsSubMode::ForceFields;
        if (state.activeTool != WorkbenchTool::Blast &&
            state.activeTool != WorkbenchTool::Vortex &&
            state.activeTool != WorkbenchTool::Repel)
        {
            state.activeTool = WorkbenchTool::Blast;
        }
    }
    sy += 34;

    if (state.jointsSubMode == JointsSubMode::ForceFields)
    {
        drawSectionLabel(
            sdl,
            sx,
            sy,
            sw,
            "CHOOSE FIELD EFFECT",
            "Force Fields",
            "Applies radial shockwaves or continuous gravitational/swirl forces to rigid and soft bodies inside the radius."
        );
        sy += 24;

        if (drawPillButton(sdl, SDL_Rect{ sx, sy, thirdW, 26 }, "Blast", state.activeTool == WorkbenchTool::Blast, SDL_Color{ 218, 120, 38, 255 }, true))
        {
            state.activeTool = WorkbenchTool::Blast;
        }
        if (drawPillButton(sdl, SDL_Rect{ sx + thirdW + 4, sy, thirdW, 26 }, "Vortex", state.activeTool == WorkbenchTool::Vortex, SDL_Color{ 46, 124, 246, 255 }, true))
        {
            state.activeTool = WorkbenchTool::Vortex;
        }
        if (drawPillButton(sdl, SDL_Rect{ sx + (thirdW + 4) * 2, sy, thirdW, 26 }, "Repel", state.activeTool == WorkbenchTool::Repel, SDL_Color{ 225, 85, 85, 255 }, true))
        {
            state.activeTool = WorkbenchTool::Repel;
        }
        sy += 34;

        if (state.activeTool == WorkbenchTool::Blast)
        {
            drawGuideBox(sdl, sx, sy, sw, "1. Adjust Blast strength & radius below.", "2. Click in arena to trigger explosion wave.", SDL_Color{ 218, 120, 38, 255 });
        }
        else if (state.activeTool == WorkbenchTool::Vortex)
        {
            drawGuideBox(sdl, sx, sy, sw, "1. Hold left click in arena near objects.", "2. Objects orbit & spiral toward cursor.");
        }
        else
        {
            drawGuideBox(sdl, sx, sy, sw, "1. Hold left click in arena near objects.", "2. Objects are pushed away from cursor.", SDL_Color{ 225, 85, 85, 255 });
        }
        sy += 52;

        drawSlider(sdl, 210, sx, sy, sw, "Effect Strength", state.forceField.strength, 10.0f, 250.0f, "", 0, true);
        sy += 26;
        drawSlider(sdl, 211, sx, sy, sw, "Radius", state.forceField.radius, 1.5f, 12.0f, " m", 1, true);
        return sy + 28;
    }

    // Joints Sub-Mode
    drawSectionLabel(
        sdl,
        sx,
        sy,
        sw,
        "SELECT JOINT TYPE",
        "Physics Joints",
        "Constraints connect two bodies (or one body to the world) to build pendulums, cars, hinges, and machines."
    );
    sy += 24;

    auto selectJoint = [&](JointBuildType jt)
    {
        state.jointBuild.type = jt;
        state.activeTool = WorkbenchTool::BuildJoint;
        actions.cancelPendingJoint = true;
    };

    const bool building = (state.activeTool == WorkbenchTool::BuildJoint);
    const SDL_Color blue{ 46, 124, 246, 255 };
    if (drawPillButton(sdl, SDL_Rect{ sx, sy, halfW, 25 }, "Spring / Rod", building && state.jointBuild.type == JointBuildType::Distance, blue, true)) selectJoint(JointBuildType::Distance);
    if (drawPillButton(sdl, SDL_Rect{ sx + halfW + 6, sy, halfW, 25 }, "Hinge (Rev)", building && state.jointBuild.type == JointBuildType::Revolute, blue, true)) selectJoint(JointBuildType::Revolute);
    sy += 29;
    if (drawPillButton(sdl, SDL_Rect{ sx, sy, halfW, 25 }, "Weld (Fixed)", building && state.jointBuild.type == JointBuildType::Weld, blue, true)) selectJoint(JointBuildType::Weld);
    if (drawPillButton(sdl, SDL_Rect{ sx + halfW + 6, sy, halfW, 25 }, "Slider (Pris)", building && state.jointBuild.type == JointBuildType::Prismatic, blue, true)) selectJoint(JointBuildType::Prismatic);
    sy += 29;
    if (drawPillButton(sdl, SDL_Rect{ sx, sy, halfW, 25 }, "Wheel", building && state.jointBuild.type == JointBuildType::Wheel, blue, true)) selectJoint(JointBuildType::Wheel);
    if (drawPillButton(sdl, SDL_Rect{ sx + halfW + 6, sy, halfW, 25 }, "Pin World", building && state.jointBuild.type == JointBuildType::PinWorld, SDL_Color{ 24, 165, 148, 255 }, true)) selectJoint(JointBuildType::PinWorld);
    sy += 35;

    std::string stepLine = "1. Click Body A in arena.";
    if (state.jointBuild.type == JointBuildType::PinWorld)
    {
        stepLine = "1. Click any moving body to pin it to world.";
    }
    else if (hasPendingJointAnchor)
    {
        stepLine = "2. Now click Body B (or empty space = ground).";
    }
    drawGuideBox(
        sdl,
        sx,
        sy,
        sw,
        stepLine,
        getJointDescription(state.jointBuild.type),
        hasPendingJointAnchor ? SDL_Color{ 218, 138, 32, 255 } : blue
    );
    sy += 52;

    if (hasPendingJointAnchor)
    {
        if (drawPillButton(sdl, SDL_Rect{ sx, sy, sw, 24 }, "Cancel Pending Link (Esc)", false, SDL_Color{ 225, 85, 85, 255 }, true))
        {
            actions.cancelPendingJoint = true;
        }
        sy += 30;
    }

    drawSectionLabel(sdl, sx, sy, sw, "JOINT SETTINGS");
    sy += 23;
    drawSwitchRow(
        sdl,
        sx,
        sy,
        sw,
        "Enable Drive Motor",
        state.jointBuild.enableMotor,
        "Joint Motor",
        "Applies motorized rotation (Hinge/Wheel) or linear sliding push (Slider) at the target speed.",
        SDL_Color{ 52, 211, 153, 255 }
    );
    sy += 24;
    drawSwitchRow(
        sdl,
        sx,
        sy,
        sw,
        "Collide Connected",
        state.jointBuild.collideConnected,
        "Collide Connected",
        "OFF lets jointed parts overlap cleanly (e.g., arms at a shoulder); ON makes them collide with each other."
    );
    sy += 28;

    drawSlider(
        sdl,
        220,
        sx,
        sy,
        sw,
        "Spring Hz",
        state.jointBuild.frequencyHz,
        0.0f,
        12.0f,
        " Hz",
        1,
        true,
        "Spring Frequency (Hz)",
        "Oscillation stiffness in cycles/sec. 0.0 Hz acts as a rigid non-stretching rod; 2-6 Hz acts like a bouncy spring."
    );
    sy += 26;
    drawSlider(sdl, 221, sx, sy, sw, "Motor Speed", state.jointBuild.motorSpeed, -15.0f, 15.0f, " r/s", 1, state.jointBuild.enableMotor);
    sy += 26;
    drawSlider(
        sdl,
        222,
        sx,
        sy,
        sw,
        "Break Force (0 = Safe)",
        state.jointBuild.maxForce,
        0.0f,
        250.0f,
        " N",
        0,
        true,
        "Breakable Threshold",
        "Maximum force (Newtons) a Spring, Hinge, or Weld can hold before snapping! Leave at 0 N for unbreakable."
    );
    return sy + 28;
}

int EditorUI::renderWorldTab(
    SDL_Renderer* sdl,
    EditorViewState& state,
    EditorActions& actions,
    int sx,
    int sy,
    int sw
)
{
    const int fifthW = (sw - 16) / 5;
    const SDL_Color blue{ 46, 124, 246, 255 };

    // 1. Gravity
    drawSectionLabel(sdl, sx, sy, sw, "GRAVITY");
    sy += 23;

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

    if (drawPillButton(sdl, SDL_Rect{ sx, sy, fifthW, 24 }, "0G", isNearG(0.0f, 0.0f), blue, true)) setGrav(0.0f, 0.0f);
    if (drawPillButton(sdl, SDL_Rect{ sx + (fifthW + 4), sy, fifthW, 24 }, "Moon", isNearG(0.0f, 1.62f), blue, true)) setGrav(0.0f, 1.62f);
    if (drawPillButton(sdl, SDL_Rect{ sx + (fifthW + 4) * 2, sy, fifthW, 24 }, "Earth", isNearG(0.0f, 9.8f), blue, true)) setGrav(0.0f, 9.8f);
    if (drawPillButton(sdl, SDL_Rect{ sx + (fifthW + 4) * 3, sy, fifthW, 24 }, "2.5x", isNearG(0.0f, 24.8f), blue, true)) setGrav(0.0f, 24.8f);
    if (drawPillButton(sdl, SDL_Rect{ sx + (fifthW + 4) * 4, sy, fifthW, 24 }, "Flip", isNearG(0.0f, -9.8f), SDL_Color{ 218, 138, 32, 255 }, true)) setGrav(0.0f, -9.8f);
    sy += 30;

    if (drawSlider(sdl, 301, sx, sy, sw, "Gravity X", state.gravity.x, -20.0f, 20.0f, " m/s2", 2, true))
    {
        actions.gravityChanged = true;
    }
    sy += 26;
    if (drawSlider(sdl, 302, sx, sy, sw, "Gravity Y", state.gravity.y, -25.0f, 30.0f, " m/s2", 2, true))
    {
        actions.gravityChanged = true;
    }
    sy += 28;

    // 2. Solver
    drawSectionLabel(sdl, sx, sy, sw, "SOLVER & SIMULATION");
    sy += 23;
    drawSlider(
        sdl,
        310,
        sx,
        sy,
        sw,
        "Time Scale",
        state.timeScale,
        0.1f,
        2.0f,
        "x",
        2,
        true,
        "Time Scale (Slow-Mo)",
        "Controls simulation speed without losing physics accuracy. Use 0.25x to study fast impacts in slow motion."
    );
    sy += 26;

    float velItersF = static_cast<float>(state.solverIterations);
    if (drawSlider(
            sdl,
            311,
            sx,
            sy,
            sw,
            "Velocity Iterations",
            velItersF,
            1.0f,
            30.0f,
            "",
            0,
            true,
            "Velocity Solver Iterations",
            "How many corrective passes run each step to balance forces & stacks. Higher = stiffer towers & joints."
        ))
    {
        state.solverIterations = std::clamp(static_cast<int>(std::round(velItersF)), 1, 30);
        actions.solverConfigChanged = true;
    }
    sy += 26;

    float posItersF = static_cast<float>(state.positionIterations);
    if (drawSlider(
            sdl,
            312,
            sx,
            sy,
            sw,
            "Position Iterations",
            posItersF,
            1.0f,
            12.0f,
            "",
            0,
            true,
            "Position Solver Iterations",
            "Pushes overlapping shapes apart after velocity solving so stacked boxes do not sink into floors."
        ))
    {
        state.positionIterations = std::clamp(static_cast<int>(std::round(posItersF)), 1, 12);
        actions.solverConfigChanged = true;
    }
    sy += 26;

    if (drawSwitchRow(
            sdl,
            sx,
            sy,
            sw,
            "Continuous Collision (CCD)",
            state.ccdEnabled,
            "Continuous Collision (CCD)",
            "Sweeps fast-moving bodies across the frame to find exact Time-of-Impact so bullets never pass through walls."
        ))
    {
        actions.solverConfigChanged = true;
    }
    sy += 21;
    if (drawSwitchRow(
            sdl,
            sx,
            sy,
            sw,
            "Warm Starting",
            state.warmStartingEnabled,
            "Warm Starting",
            "Reuses last frame's contact impulses as an initial guess, preventing tall stacks from wobbling or sagging."
        ))
    {
        actions.solverConfigChanged = true;
    }
    sy += 21;
    if (drawSwitchRow(
            sdl,
            sx,
            sy,
            sw,
            "Body Sleeping",
            state.sleepingEnabled,
            "Body Sleeping",
            "Puts stationary stacks to sleep (tinted calm gray/blue) to save CPU until another force or collision hits them."
        ))
    {
        actions.solverConfigChanged = true;
    }
    sy += 21;
    if (drawSwitchRow(sdl, sx, sy, sw, "Arena Floor & Walls", state.arenaBoundsEnabled))
    {
        actions.boundsChanged = true;
    }
    sy += 24;

    // 3. Overlays
    drawSectionLabel(sdl, sx, sy, sw, "DEBUG OVERLAYS");
    sy += 22;
    drawSwitchRow(sdl, sx, sy, sw, "1m Engineering Grid", state.showGrid);
    sy += 21;
    drawSwitchRow(sdl, sx, sy, sw, "Contact Points & Normals", state.drawContacts);
    sy += 21;
    drawSwitchRow(
        sdl,
        sx,
        sy,
        sw,
        "Broad-Phase AABBs",
        state.drawBroadPhaseAABBs,
        "Broad-Phase AABBs",
        "Shows coarse Axis-Aligned Bounding Boxes used first to quickly rule out distant objects before exact collision checks."
    );
    sy += 21;
    drawSwitchRow(sdl, sx, sy, sw, "Velocity Vectors", state.drawVelocityVectors);
    sy += 21;
    drawSwitchRow(
        sdl,
        sx,
        sy,
        sw,
        "Kepler Orbit Conics",
        state.drawOrbitPredictions,
        "Orbit Prediction",
        "Plots analytical Keplerian ellipses/hyperbolas plus Periapsis/Apoapsis markers around GravityWells.",
        SDL_Color{ 76, 210, 195, 255 }
    );
    sy += 21;
    drawSwitchRow(
        sdl,
        sx,
        sy,
        sw,
        "Cursor Laser Raycast",
        state.raycastLaserEnabled,
        "Raycast Laser",
        "Casts a continuous laser beam from top-center to your mouse, showing exact hit point and surface normal.",
        SDL_Color{ 225, 85, 85, 255 }
    );
    sy += 23;

    // 4. Fluids & Camera Navigation
    drawSectionLabel(
        sdl,
        sx,
        sy,
        sw,
        "FLUIDS & CAMERA",
        "Buoyancy & Pan/Zoom",
        "Scroll wheel zooms at cursor; Middle-drag (or Alt+Drag) pans infinitely; Home resets camera."
    );
    sy += 23;
    const int thirdW = (sw - 8) / 3;
    if (drawPillButton(sdl, SDL_Rect{ sx, sy, thirdW, 24 }, "+ Pool", false, SDL_Color{ 36, 138, 215, 255 }, true))
    {
        actions.spawnWaterPool = true;
    }
    if (drawPillButton(sdl, SDL_Rect{ sx + thirdW + 4, sy, thirdW, 24 }, "+ Wind", false, SDL_Color{ 24, 165, 148, 255 }, true))
    {
        actions.spawnWindTunnel = true;
    }
    if (drawPillButton(sdl, SDL_Rect{ sx + (thirdW + 4) * 2, sy, thirdW, 24 }, "Clear", false, SDL_Color{ 210, 75, 75, 255 }, true))
    {
        actions.clearFluids = true;
    }
    sy += 28;

    // 4b. SPH Particle Fluid & Granular Sand Solver
    drawSectionLabel(
        sdl,
        sx,
        sy,
        sw,
        ("SPH PARTICLES (" + std::to_string(state.sphParticleCount) + ")").c_str(),
        "2D SPH Fluid & Sand",
        "Spatial-hash SPH particles with two-way rigid coupling. Oil floats on Water; Lava sinks; Sand piles."
    );
    sy += 22;
    const int qW = (sw - 12) / 4;
    if (drawPillButton(sdl, SDL_Rect{ sx, sy, qW, 22 }, "Water", state.sphMaterial == 0, SDL_Color{ 36, 156, 232, 255 }, true)) state.sphMaterial = 0;
    if (drawPillButton(sdl, SDL_Rect{ sx + (qW + 4), sy, qW, 22 }, "Oil", state.sphMaterial == 1, SDL_Color{ 148, 128, 38, 255 }, true)) state.sphMaterial = 1;
    if (drawPillButton(sdl, SDL_Rect{ sx + (qW + 4) * 2, sy, qW, 22 }, "Lava", state.sphMaterial == 2, SDL_Color{ 235, 88, 28, 255 }, true)) state.sphMaterial = 2;
    if (drawPillButton(sdl, SDL_Rect{ sx + (qW + 4) * 3, sy, qW, 22 }, "Sand", state.sphMaterial == 3, SDL_Color{ 208, 172, 98, 255 }, true)) state.sphMaterial = 3;
    sy += 26;
    if (drawPillButton(sdl, SDL_Rect{ sx, sy, thirdW, 22 }, "Pour (U)", state.activeTool == WorkbenchTool::PourFluid, SDL_Color{ 36, 156, 232, 255 }, true))
    {
        state.activeTool = WorkbenchTool::PourFluid;
    }
    if (drawPillButton(sdl, SDL_Rect{ sx + thirdW + 4, sy, thirdW, 22 }, "+ Pool", false, SDL_Color{ 42, 156, 124, 255 }, true))
    {
        actions.emitSPHPool = true;
    }
    if (drawPillButton(sdl, SDL_Rect{ sx + (thirdW + 4) * 2, sy, thirdW, 22 }, "Clear", false, SDL_Color{ 210, 75, 75, 255 }, true))
    {
        actions.clearSPHParticles = true;
    }
    sy += 28;

    // 4c. Electromagnetism (Coulomb & Lorentz Magnetic Fields)
    drawSectionLabel(
        sdl,
        sx,
        sy,
        sw,
        ("ELECTROMAGNETISM (" + std::to_string(state.magneticFieldCount) + " B)").c_str(),
        "Coulomb & Lorentz Forces",
        "Set Electric Charge q on bodies in Inspect. Like charges repel; B-fields curve moving charges via q(v x B)."
    );
    sy += 22;
    if (drawSlider(sdl, 325, sx, sy, sw, "Coulomb k", state.coulombConstant, 0.0f, 100.0f, "", 0, true))
    {
        actions.magneticConfigChanged = true;
    }
    sy += 25;
    if (drawSlider(sdl, 326, sx, sy, sw, "New B-Field |B|", state.magneticFieldStrength, 0.5f, 8.0f, " T", 1, true))
    {
        // used when spawning new magnetic field zones
    }
    sy += 25;
    if (drawPillButton(sdl, SDL_Rect{ sx, sy, thirdW, 22 }, "+ B Out", false, SDL_Color{ 118, 92, 235, 255 }, true))
    {
        actions.spawnMagneticFieldPos = true;
    }
    if (drawPillButton(sdl, SDL_Rect{ sx + thirdW + 4, sy, thirdW, 22 }, "+ B In", false, SDL_Color{ 195, 78, 198, 255 }, true))
    {
        actions.spawnMagneticFieldNeg = true;
    }
    if (drawPillButton(sdl, SDL_Rect{ sx + (thirdW + 4) * 2, sy, thirdW, 22 }, "Clear B", false, SDL_Color{ 210, 75, 75, 255 }, true))
    {
        actions.clearMagneticFields = true;
    }
    sy += 28;

    // 4d. Portals & Time-Dilation Zones
    drawSectionLabel(
        sdl,
        sx,
        sy,
        sw,
        ("PORTALS (" + std::to_string(state.portalPairCount) + ") & TIME (" + std::to_string(state.timeZoneCount) + ")").c_str(),
        "Portals & Time Dilation",
        "Linked portal pairs transform position and momentum across exit frames. Time zones slow or accelerate local physics."
    );
    sy += 22;
    const int portalHalfW = (sw - 6) / 2;
    if (drawPillButton(sdl, SDL_Rect{ sx, sy, portalHalfW, 22 }, "+ Portal Pair", false, SDL_Color{ 52, 168, 232, 255 }, true))
    {
        actions.spawnPortalPair = true;
    }
    if (drawPillButton(sdl, SDL_Rect{ sx + portalHalfW + 6, sy, portalHalfW, 22 }, "Clear Portals", false, SDL_Color{ 210, 75, 75, 255 }, true))
    {
        actions.clearPortalPairs = true;
    }
    sy += 26;
    drawSlider(sdl, 327, sx, sy, sw, "Time Zone Scale", state.newTimeZoneScale, 0.1f, 3.0f, "x", 2, true);
    sy += 25;
    if (drawPillButton(sdl, SDL_Rect{ sx, sy, thirdW, 22 }, "+ Slow-Mo", false, SDL_Color{ 36, 185, 198, 255 }, true))
    {
        actions.spawnSlowMoZone = true;
    }
    if (drawPillButton(sdl, SDL_Rect{ sx + thirdW + 4, sy, thirdW, 22 }, "+ Fast", false, SDL_Color{ 238, 172, 42, 255 }, true))
    {
        actions.spawnFastFwdZone = true;
    }
    if (drawPillButton(sdl, SDL_Rect{ sx + (thirdW + 4) * 2, sy, thirdW, 22 }, "Clear TZ", false, SDL_Color{ 210, 75, 75, 255 }, true))
    {
        actions.clearTimeZones = true;
    }
    sy += 28;
    if (drawPillButton(sdl, SDL_Rect{ sx, sy, sw, 22 }, "+ Explosive Fuel Barrel", false, SDL_Color{ 225, 72, 58, 255 }, true))
    {
        actions.spawnExplosiveBarrel = true;
    }
    sy += 27;

    // 4e. No-Code Trigger Wiring & Playable Game Mode
    drawSectionLabel(
        sdl,
        sx,
        sy,
        sw,
        ("PLAY MODE & WIRES (" + std::to_string(state.triggerRuleCount) + ")").c_str(),
        "No-Code Trigger Wiring",
        "Enable Play Mode so WASD/Arrows/Space/E fire wired rules live (Space jumps or blasts selected body)."
    );
    sy += 22;
    drawSwitchRow(
        sdl,
        sx,
        sy,
        sw,
        "Play Mode (WASD / Space)",
        state.playModeEnabled,
        "Playable Game Mode",
        "Routes WASD, Arrows, Space, and E directly into TriggerRule actuators instead of pausing.",
        SDL_Color{ 62, 212, 138, 255 }
    );
    sy += 24;
    if (drawPillButton(sdl, SDL_Rect{ sx, sy, portalHalfW, 20 }, "Space->Jump", false, SDL_Color{ 46, 152, 232, 255 }, true))
    {
        actions.wireSpaceJumpSelected = true;
    }
    if (drawPillButton(sdl, SDL_Rect{ sx + portalHalfW + 6, sy, portalHalfW, 20 }, "Space->Blast", false, SDL_Color{ 225, 82, 62, 255 }, true))
    {
        actions.wireSpaceBlastSelected = true;
    }
    sy += 24;
    if (drawPillButton(sdl, SDL_Rect{ sx, sy, portalHalfW, 20 }, "2s->Stage 2", false, SDL_Color{ 218, 152, 42, 255 }, true))
    {
        actions.wireTimerStage2 = true;
    }
    if (drawPillButton(sdl, SDL_Rect{ sx + portalHalfW + 6, sy, portalHalfW, 20 }, "Clear Wires", false, SDL_Color{ 210, 75, 75, 255 }, true))
    {
        actions.clearTriggerRules = true;
    }
    sy += 24;
    if (drawPillButton(sdl, SDL_Rect{ sx, sy, sw, 22 }, "Open Node Graph Editor", triggerGraphOpen, SDL_Color{ 118, 92, 212, 255 }, true))
    {
        triggerGraphOpen = !triggerGraphOpen;
        triggerGraphDragFromRule = -1;
        openMenuIndex = -1;
        showHelpOverlay = false;
    }
    sy += 28;

    // 4f. Articulated Assemblies & Inverse Kinematics (IK)
    drawSectionLabel(
        sdl,
        sx,
        sy,
        sw,
        "ASSEMBLIES & IK",
        "1-Click Robotics & Ragdoll",
        "Spawns ready-made Ragdoll, Suspension Rover, 2-Stage Rocket, or Motorized 2-Bone IK Robotic Arm."
    );
    sy += 22;
    if (drawPillButton(sdl, SDL_Rect{ sx, sy, portalHalfW, 20 }, "+ Ragdoll", false, SDL_Color{ 148, 112, 232, 255 }, true))
    {
        actions.spawnRagdollTemplate = true;
    }
    if (drawPillButton(sdl, SDL_Rect{ sx + portalHalfW + 6, sy, portalHalfW, 20 }, "+ Rover", false, SDL_Color{ 48, 162, 128, 255 }, true))
    {
        actions.spawnRoverTemplate = true;
    }
    sy += 24;
    if (drawPillButton(sdl, SDL_Rect{ sx, sy, portalHalfW, 20 }, "+ Robot Arm", false, SDL_Color{ 225, 92, 168, 255 }, true))
    {
        actions.spawnRobotArmTemplate = true;
    }
    if (drawPillButton(sdl, SDL_Rect{ sx + portalHalfW + 6, sy, portalHalfW, 20 }, "+ Rocket", false, SDL_Color{ 235, 132, 48, 255 }, true))
    {
        actions.spawnRocketTemplate = true;
    }
    sy += 24;
    drawSwitchRow(
        sdl,
        sx,
        sy,
        sw,
        "Arm IK Follow Cursor",
        state.armIKFollowCursor,
        "Inverse Kinematics",
        "Drives spawned Robotic Arm motors via analytical 2-bone law-of-cosines IK to track your mouse.",
        SDL_Color{ 225, 92, 168, 255 }
    );
    sy += 26;

    // 4g. Multi-Layer VFX, Orbit Trails, Camera Tracking & CSV Export
    drawSectionLabel(
        sdl,
        sx,
        sy,
        sw,
        "VFX, TRAILS & CAMERA",
        "Polish & Telemetry Export",
        "Spawns rocket plumes, shock diamonds, sparks, dust & splashes, plus velocity trails and Camera Lock-On."
    );
    sy += 22;
    drawSwitchRow(sdl, sx, sy, sw, "VFX Particles", state.vfxEnabled, "Multi-Layer VFX", "Exhaust plumes, mach shock diamonds, sparks, dust & splashes.", SDL_Color{ 245, 162, 52, 255 });
    sy += 22;
    drawSwitchRow(sdl, sx, sy, sw, "Motion / Orbit Trails", state.motionTrailsEnabled, "Ribbon Trails", "Draws speed-tinted fading ribbons behind rockets and fast bodies.", SDL_Color{ 52, 198, 242, 255 });
    sy += 22;
    drawSwitchRow(sdl, sx, sy, sw, "Track Selected Body", state.cameraTrackSelected, "Camera Lock-On", "Smoothly centers and follows the selected body across the arena.", SDL_Color{ 148, 128, 255, 255 });
    sy += 22;
    drawSwitchRow(sdl, sx, sy, sw, "Light Mode Theme", state.lightMode, "Light / Dark Mode", "Switches the viewport canvas, grid, and studio panels between Dark and Light mode.", accentColor());
    sy += 24;
    // Accent Theme Color Picker (persisted in settings.json)
    textRenderer.drawText(sx, sy + 2, "Accent:", lightTheme ? SDL_Color{ 52, 64, 82, 255 } : SDL_Color{ 168, 176, 190, 255 }, TextStyle::Small);
    {
        const char* names[5] = { "Blue", "Amber", "Teal", "Rose", "Violet" };
        const SDL_Color swatches[5] = {
            SDL_Color{ 71, 114, 179, 255 },
            SDL_Color{ 217, 130, 43, 255 },
            SDL_Color{ 38, 162, 138, 255 },
            SDL_Color{ 208, 72, 92, 255 },
            SDL_Color{ 132, 94, 212, 255 }
        };
        const int swatchStartX = sx + 50;
        const int swatchW = (sw - 50 - 16) / 5;
        for (int ci = 0; ci < 5; ++ci)
        {
            const SDL_Rect swRect{ swatchStartX + ci * (swatchW + 4), sy, swatchW, 18 };
            const bool active = (state.accentColorIndex == ci);
            SDL_SetRenderDrawColor(sdl, swatches[ci].r, swatches[ci].g, swatches[ci].b, active ? 255 : 195);
            SDL_RenderFillRect(sdl, &swRect);
            if (active)
            {
                SDL_SetRenderDrawColor(sdl, 255, 255, 255, 255);
                SDL_RenderDrawRect(sdl, &swRect);
                const SDL_Rect inner{ swRect.x + 1, swRect.y + 1, swRect.w - 2, swRect.h - 2 };
                SDL_SetRenderDrawColor(sdl, 18, 22, 28, 200);
                SDL_RenderDrawRect(sdl, &inner);
            }
            const bool hov = isInside(swRect, mouseX, mouseY);
            if (hov && !active)
            {
                SDL_SetRenderDrawColor(sdl, lightTheme ? 28 : 240, lightTheme ? 36 : 244, lightTheme ? 52 : 250, 235);
                SDL_RenderDrawRect(sdl, &swRect);
            }
            if (hov)
            {
                queueTooltip(sx - 278, sy - 12, std::string("Accent: ") + names[ci], "Saved automatically to settings.json.");
                if (mouseJustPressed && activeSliderId == 0)
                {
                    state.accentColorIndex = ci;
                    accentIndex = ci;
                }
            }
        }
    }
    sy += 24;
    // Live Heatmap Overlay Mode selector
    textRenderer.drawText(sx, sy + 2, "Heat:", lightTheme ? SDL_Color{ 52, 64, 82, 255 } : SDL_Color{ 168, 176, 190, 255 }, TextStyle::Small);
    {
        const char* hLabels[5] = { "Off", "Spd", "Temp", "KE", "Slp" };
        const SDL_Color hCols[5] = {
            accentColor(),
            SDL_Color{ 36, 188, 224, 255 },
            SDL_Color{ 246, 118, 34, 255 },
            SDL_Color{ 226, 72, 138, 255 },
            SDL_Color{ 48, 206, 134, 255 }
        };
        const int hStartX = sx + 50;
        const int hW = (sw - 50 - 16) / 5;
        for (int hi = 0; hi < 5; ++hi)
        {
            const SDL_Rect hRect{ hStartX + hi * (hW + 4), sy, hW, 19 };
            if (drawPillButton(sdl, hRect, hLabels[hi], state.heatmapMode == hi, hCols[hi], true))
            {
                state.heatmapMode = hi;
            }
        }
    }
    sy += 24;
    // 5. Audio & Multi-Format SFX Panel
    drawSectionLabel(
        sdl,
        sx,
        sy,
        sw,
        "AUDIO & SFX",
        "Spatial Sound Engine",
        "8 built-in procedural physics sounds. Mute any slot, preview it, or import custom .wav/.mp3/.flac/.ogg files."
    );
    sy += 22;
    {
        const bool prevAudioOn = state.audioEnabled;
        drawSwitchRow(
            sdl,
            sx,
            sy,
            sw,
            state.audioDeviceAvailable ? "Audio Enabled" : "Audio (No Device)",
            state.audioEnabled,
            "Master Audio",
            "Turns all built-in and custom sound effects on or off globally. Saved to settings.json.",
            SDL_Color{ 52, 206, 138, 255 }
        );
        if (state.audioEnabled != prevAudioOn)
        {
            actions.audioSettingsChanged = true;
        }
    }
    sy += 24;
    {
        float volPct = state.masterVolume * 100.0f;
        if (drawSlider(sdl, 328, sx, sy, sw, "Master Volume", volPct, 0.0f, 100.0f, "%", 0, state.audioEnabled))
        {
            state.masterVolume = std::clamp(volPct * 0.01f, 0.0f, 1.0f);
            actions.audioSettingsChanged = true;
        }
    }
    sy += 24;
    {
        static constexpr const char* kAudioSlotNames[8] = {
            "Impact", "Blast", "Shatter", "Slice", "Thruster", "Steam", "Portal", "Trigger"
        };
        const int muteW = 30;
        const int playW = 24;
        const int impW = 34;
        const int rstW = 30;
        const int btnsTotal = playW + impW + rstW + 8;
        const int nameX = sx + muteW + 6;
        const int btnsX = sx + sw - btnsTotal;

        for (int ai = 0; ai < 8; ++ai)
        {
            const std::size_t idx = static_cast<std::size_t>(ai);
            const bool muted = state.audioEventMuted[idx];
            const bool hasCustom = !state.audioCustomPaths[idx].empty();

            if (drawPillButton(sdl, SDL_Rect{ sx, sy, muteW, 19 }, muted ? "Off" : "On", !muted, SDL_Color{ 48, 174, 120, 255 }, true))
            {
                actions.toggleMuteSoundEvent = ai;
            }

            std::string slotLabel = kAudioSlotNames[ai];
            if (hasCustom)
            {
                slotLabel += "*";
            }
            textRenderer.drawText(
                nameX,
                sy + 3,
                slotLabel,
                muted
                    ? (lightTheme ? SDL_Color{ 138, 148, 162, 255 } : SDL_Color{ 112, 118, 128, 255 })
                    : (hasCustom ? accentColor() : (lightTheme ? SDL_Color{ 30, 42, 58, 255 } : SDL_Color{ 216, 224, 236, 255 })),
                TextStyle::Small
            );
            if (hasCustom && isInside(SDL_Rect{ nameX, sy, btnsX - nameX, 19 }, mouseX, mouseY))
            {
                queueTooltip(sx - 278, sy - 8, std::string("Custom ") + kAudioSlotNames[ai], state.audioCustomPaths[idx]);
            }

            if (drawPillButton(sdl, SDL_Rect{ btnsX, sy, playW, 19 }, ">", false, accentColor(), true))
            {
                actions.previewSoundEvent = ai;
            }
            if (drawPillButton(sdl, SDL_Rect{ btnsX + playW + 4, sy, impW, 19 }, "Imp", hasCustom, SDL_Color{ 217, 130, 43, 255 }, true))
            {
                actions.importSoundEvent = ai;
            }
            if (drawPillButton(sdl, SDL_Rect{ btnsX + playW + impW + 8, sy, rstW, 19 }, "Rst", false, SDL_Color{ 192, 68, 68, 255 }, true))
            {
                actions.resetSoundEvent = ai;
            }
            sy += 22;
        }
    }
    sy += 4;
    drawSwitchRow(
        sdl,
        sx,
        sy,
        sw,
        "Sound-Wave Ripples",
        state.showSoundRipples,
        "Acoustic Ripples",
        "Shows expanding translucent wave rings from loud impacts, blasts, shatters, slices, and portals — great even when muted.",
        SDL_Color{ 76, 198, 240, 255 }
    );
    sy += 24;
    if (drawPillButton(sdl, SDL_Rect{ sx, sy, portalHalfW, 20 }, "Clear VFX", false, SDL_Color{ 192, 68, 68, 255 }, true))
    {
        actions.clearVFX = true;
    }
    if (drawPillButton(sdl, SDL_Rect{ sx + portalHalfW + 6, sy, portalHalfW, 20 }, "Export CSV", false, SDL_Color{ 48, 152, 116, 255 }, true))
    {
        actions.exportCSV = true;
    }
    sy += 25;
    drawSlider(sdl, 320, sx, sy, sw, "Camera Zoom", state.cameraZoom, 0.25f, 4.0f, "x", 2, true);
    sy += 26;
    if (drawPillButton(sdl, SDL_Rect{ sx, sy, sw, 24 }, "Reset Camera View (Home)", false, blue, true))
    {
        actions.resetCamera = true;
    }
    return sy + 30;
}

int EditorUI::renderInspectTab(
    SDL_Renderer* sdl,
    EditorViewState& state,
    EditorActions& actions,
    RigidBody* selectedBody,
    SoftBody* selectedSoftBody,
    PhysicsWorld::BodyThruster* selectedThruster,
    PhysicsWorld::KinematicDriver* selectedKinematicDriver,
    PhysicsWorld::GravityWell* selectedGravityWell,
    PhysicsWorld::FluidVolume* selectedFluidVolume,
    const PhysicsWorld::StepStats& stats,
    float linearKE,
    float angularKE,
    const std::vector<TelemetrySample>& telemetry,
    int sx,
    int sy,
    int sw
)
{
    const int halfW = (sw - 6) / 2;
    const int quarterW = (sw - 12) / 4;
    const SDL_Color blue{ 46, 124, 246, 255 };

    if (drawPillButton(sdl, SDL_Rect{ sx, sy, halfW, 24 }, "Properties", state.inspectSubMode == InspectSubMode::Properties, blue, true))
    {
        state.inspectSubMode = InspectSubMode::Properties;
    }
    if (drawPillButton(sdl, SDL_Rect{ sx + halfW + 6, sy, halfW, 24 }, "Energy & Graph", state.inspectSubMode == InspectSubMode::Telemetry, blue, true))
    {
        state.inspectSubMode = InspectSubMode::Telemetry;
    }
    sy += 30;

    if (state.inspectSubMode == InspectSubMode::Properties)
    {
        drawSectionLabel(
            sdl,
            sx,
            sy,
            sw,
            selectedBody != nullptr
                ? "SELECTED BODY"
                : (selectedSoftBody != nullptr
                    ? "SELECTED SOFT BODY"
                    : (selectedFluidVolume != nullptr ? "SELECTED FLUID ZONE" : "SELECTION"))
        );
        sy += 21;

        if (selectedBody != nullptr)
        {
            const bool isDynamic = selectedBody->isDynamic();
            const bool canMove = !selectedBody->isStatic();
            const Vector2 vel = selectedBody->getVelocity();

            const char* typeTag = isDynamic ? "Dynamic" : (selectedBody->isKinematic() ? "Kinematic" : "Static");
            const std::string header =
                getColliderName(selectedBody->getColliderType()) +
                (isDynamic ? ("  (" + fmtFloat(selectedBody->getMass(), 2) + " kg)") : (std::string("  (") + typeTag + ")"));
            textRenderer.drawText(sx, sy, header, SDL_Color{ 245, 200, 90, 255 }, TextStyle::Header);
            sy += 20;

            const int thirdW = (sw - 8) / 3;
            if (drawPillButton(sdl, SDL_Rect{ sx, sy, thirdW, 21 }, "Dynamic", selectedBody->isDynamic(), blue, true))
            {
                selectedBody->setBodyType(BodyType::Dynamic);
            }
            if (drawPillButton(sdl, SDL_Rect{ sx + thirdW + 4, sy, thirdW, 21 }, "Kinematic", selectedBody->isKinematic(), SDL_Color{ 24, 165, 148, 255 }, true))
            {
                selectedBody->setBodyType(BodyType::Kinematic);
            }
            if (drawPillButton(sdl, SDL_Rect{ sx + (thirdW + 4) * 2, sy, thirdW, 21 }, "Static", selectedBody->isStatic(), SDL_Color{ 218, 138, 32, 255 }, true))
            {
                selectedBody->setBodyType(BodyType::Static);
            }
            sy += 25;

            // Live Property Sparklines (Speed / Temp / Altitude)
            const std::uintptr_t curKey = reinterpret_cast<std::uintptr_t>(selectedBody);
            if (curKey != sparkBodyKey)
            {
                sparkBodyKey = curKey;
                sparkSpeed.clear();
                sparkTemp.clear();
                sparkAlt.clear();
            }
            const float curSpeed = vel.magnitude();
            const float curTemp = selectedBody->getTemperature();
            const float curAlt = std::max(0.0f, 12.0f - selectedBody->getPosition().y);
            if (!state.paused || sparkSpeed.empty())
            {
                constexpr std::size_t kMaxSpark = 96;
                sparkSpeed.push_back(curSpeed);
                sparkTemp.push_back(curTemp);
                sparkAlt.push_back(curAlt);
                if (sparkSpeed.size() > kMaxSpark) sparkSpeed.erase(sparkSpeed.begin());
                if (sparkTemp.size() > kMaxSpark) sparkTemp.erase(sparkTemp.begin());
                if (sparkAlt.size() > kMaxSpark) sparkAlt.erase(sparkAlt.begin());
            }
            auto drawSpark = [&](int x, int y, int w, int h, const char* title, const std::string& valStr, const std::vector<float>& data, float minFloor, float minRange, SDL_Color traceCol)
            {
                const SDL_Rect card{ x, y, w, h };
                if (lightTheme) SDL_SetRenderDrawColor(sdl, 236, 241, 248, 255);
                else SDL_SetRenderDrawColor(sdl, 22, 24, 29, 255);
                SDL_RenderFillRect(sdl, &card);
                if (lightTheme) SDL_SetRenderDrawColor(sdl, 188, 198, 214, 255);
                else SDL_SetRenderDrawColor(sdl, 52, 56, 66, 255);
                SDL_RenderDrawRect(sdl, &card);
                if (lightTheme) SDL_SetRenderDrawColor(sdl, 210, 218, 230, 255);
                else SDL_SetRenderDrawColor(sdl, 38, 42, 50, 255);
                SDL_RenderDrawLine(sdl, x + 2, y + h / 2 + 4, x + w - 2, y + h / 2 + 4);

                textRenderer.drawText(x + 4, y + 2, title, lightTheme ? SDL_Color{ 64, 78, 98, 255 } : SDL_Color{ 148, 158, 174, 255 }, TextStyle::Small);
                const int vw = textRenderer.measureWidth(valStr, TextStyle::Small);
                textRenderer.drawText(x + w - vw - 4, y + 2, valStr, traceCol, TextStyle::Small);

                if (data.size() >= 2)
                {
                    float dMin = data[0];
                    float dMax = data[0];
                    for (float v : data) { dMin = std::min(dMin, v); dMax = std::max(dMax, v); }
                    dMin = std::min(dMin, minFloor);
                    const float span = std::max(minRange, dMax - dMin);
                    const int plotX0 = x + 3;
                    const int plotY0 = y + 16;
                    const int plotW = w - 6;
                    const int plotH = h - 19;
                    SDL_SetRenderDrawColor(sdl, traceCol.r, traceCol.g, traceCol.b, 245);
                    for (std::size_t i = 1; i < data.size(); ++i)
                    {
                        const float tx0 = static_cast<float>(i - 1) / static_cast<float>(data.size() - 1);
                        const float tx1 = static_cast<float>(i) / static_cast<float>(data.size() - 1);
                        const float ty0 = std::clamp((data[i - 1] - dMin) / span, 0.0f, 1.0f);
                        const float ty1 = std::clamp((data[i] - dMin) / span, 0.0f, 1.0f);
                        SDL_RenderDrawLine(
                            sdl,
                            plotX0 + static_cast<int>(tx0 * static_cast<float>(plotW)),
                            plotY0 + plotH - static_cast<int>(ty0 * static_cast<float>(plotH)),
                            plotX0 + static_cast<int>(tx1 * static_cast<float>(plotW)),
                            plotY0 + plotH - static_cast<int>(ty1 * static_cast<float>(plotH))
                        );
                    }
                }
            };
            const int spW = (sw - 8) / 3;
            drawSpark(sx, sy, spW, 38, "Spd", fmtFloat(curSpeed, 1), sparkSpeed, 0.0f, 6.0f, SDL_Color{ 42, 198, 232, 255 });
            drawSpark(sx + spW + 4, sy, spW, 38, "Tmp", fmtFloat(curTemp, 0) + "C", sparkTemp, 20.0f, 120.0f, SDL_Color{ 246, 134, 48, 255 });
            drawSpark(sx + (spW + 4) * 2, sy, spW, 38, "Alt", fmtFloat(curAlt, 1), sparkAlt, 0.0f, 4.0f, SDL_Color{ 52, 208, 138, 255 });
            sy += 44;

            // Post-spawn Shape Converter & Geometry Controls
            const ColliderType ctype = selectedBody->getColliderType();
            if (ctype != ColliderType::Compound && ctype != ColliderType::Chain)
            {
                if (drawPillButton(sdl, SDL_Rect{ sx, sy, quarterW, 21 }, "Circle", ctype == ColliderType::Circle, blue, true))
                {
                    actions.requestedSelectedShape = 0;
                }
                if (drawPillButton(sdl, SDL_Rect{ sx + quarterW + 4, sy, quarterW, 21 }, "Box", ctype == ColliderType::OBB || ctype == ColliderType::AABB, blue, true))
                {
                    actions.requestedSelectedShape = 1;
                }
                if (drawPillButton(sdl, SDL_Rect{ sx + (quarterW + 4) * 2, sy, quarterW, 21 }, "Poly", ctype == ColliderType::Polygon, blue, true))
                {
                    actions.requestedSelectedShape = 2;
                }
                if (drawPillButton(sdl, SDL_Rect{ sx + (quarterW + 4) * 3, sy, quarterW, 21 }, "Caps", ctype == ColliderType::Capsule, blue, true))
                {
                    actions.requestedSelectedShape = 3;
                }
                sy += 25;
            }

            // Transform controls: Tilt Angle + Pos X / Pos Y (works on Dynamic, Kinematic, AND Static/Prefabs!)
            if (drawSlider(sdl, 411, sx, sy, sw, "Angle (Tilt)", state.selectedAngleDeg, -180.0f, 180.0f, " deg", 0, true))
            {
                actions.selectedTransformChanged = true;
            }
            sy += 25;
            if (drawSlider(sdl, 412, sx, sy, halfW, "Pos X", state.selectedPosX, -20.0f, 40.0f, " m", 2, true))
            {
                actions.selectedTransformChanged = true;
            }
            if (drawSlider(sdl, 413, sx + halfW + 6, sy, halfW, "Pos Y", state.selectedPosY, -15.0f, 25.0f, " m", 2, true))
            {
                actions.selectedTransformChanged = true;
            }
            sy += 25;

            // Shape-specific Resize controls
            if (ctype == ColliderType::OBB || ctype == ColliderType::AABB)
            {
                if (drawSlider(sdl, 414, sx, sy, halfW, "Width", state.selectedWidth, 0.20f, 14.0f, " m", 2, true))
                {
                    actions.selectedSizeChanged = true;
                }
                if (drawSlider(sdl, 415, sx + halfW + 6, sy, halfW, "Height", state.selectedHeight, 0.15f, 8.0f, " m", 2, true))
                {
                    actions.selectedSizeChanged = true;
                }
                sy += 25;
            }
            else if (ctype == ColliderType::Polygon)
            {
                float sidesF = static_cast<float>(state.selectedPolySides);
                if (drawSlider(sdl, 408, sx, sy, halfW, "Sides", sidesF, 3.0f, 8.0f, "", 0, true))
                {
                    state.selectedPolySides = std::clamp(static_cast<int>(std::round(sidesF)), 3, 8);
                    actions.selectedPolySidesChanged = true;
                }
                if (drawSlider(sdl, 409, sx + halfW + 6, sy, halfW, "Radius", state.selectedSize, 0.20f, 4.0f, " m", 2, true))
                {
                    actions.selectedSizeChanged = true;
                }
                sy += 25;
            }
            else if (ctype == ColliderType::Capsule)
            {
                if (drawSlider(sdl, 409, sx, sy, halfW, "Radius", state.selectedSize, 0.10f, 2.0f, " m", 2, true))
                {
                    actions.selectedSizeChanged = true;
                }
                if (drawSlider(sdl, 415, sx + halfW + 6, sy, halfW, "Length", state.selectedWidth, 0.10f, 6.0f, " m", 2, true))
                {
                    actions.selectedSizeChanged = true;
                }
                sy += 25;
            }
            else if (ctype == ColliderType::Compound || ctype == ColliderType::Chain)
            {
                if (drawSlider(sdl, 416, sx, sy, sw, "Prefab Scale", state.selectedScale, 0.30f, 3.0f, "x", 2, true))
                {
                    actions.selectedScaleChanged = true;
                }
                sy += 25;
            }
            else
            {
                if (drawSlider(sdl, 409, sx, sy, sw, "Radius", state.selectedSize, 0.15f, 4.0f, " m", 2, true))
                {
                    actions.selectedSizeChanged = true;
                }
                sy += 25;
            }

            if (drawSlider(sdl, 410, sx, sy, halfW, "Mass", state.selectedMass, 0.20f, 25.0f, " kg", 1, isDynamic))
            {
                actions.selectedMassChanged = true;
            }
            float fric = selectedBody->getDynamicFriction();
            if (drawSlider(sdl, 405, sx + halfW + 6, sy, halfW, "Friction", fric, 0.0f, 1.0f, "", 2, true))
            {
                const float dyn = std::clamp(fric, 0.0f, 1.0f);
                const float stat = std::min(1.0f, dyn + 0.05f);
                selectedBody->getMaterial().setDynamicFriction(0.0f);
                selectedBody->getMaterial().setStaticFriction(stat);
                selectedBody->getMaterial().setDynamicFriction(dyn);
            }
            sy += 25;

            float rest = selectedBody->getRestitution();
            if (drawSlider(sdl, 404, sx, sy, sw, "Bounce", rest, 0.0f, 1.0f, "", 2, true))
            {
                selectedBody->setRestitution(rest);
            }
            sy += 25;

            float vx = vel.x;
            float vy = vel.y;
            float w = selectedBody->getAngularVelocity();
            if (drawSlider(sdl, 401, sx, sy, halfW, "Vel X", vx, -35.0f, 35.0f, "", 1, canMove))
            {
                selectedBody->setVelocity(Vector2(vx, vy));
                selectedBody->setAwake(true);
            }
            if (drawSlider(sdl, 402, sx + halfW + 6, sy, halfW, "Vel Y", vy, -35.0f, 35.0f, "", 1, canMove))
            {
                selectedBody->setVelocity(Vector2(vx, vy));
                selectedBody->setAwake(true);
            }
            sy += 25;
            if (drawSlider(sdl, 403, sx, sy, sw, "Angular Velocity", w, -20.0f, 20.0f, " r/s", 1, canMove))
            {
                selectedBody->setAngularVelocity(w);
                selectedBody->setAwake(true);
            }
            sy += 25;

            bool isBullet = selectedBody->isBullet();
            if (drawSwitchRow(sdl, sx, sy, sw, "Bullet CCD Mode", isBullet, "Bullet CCD Mode", "Forces continuous swept impact tests for this specific body.", SDL_Color{ 225, 85, 85, 255 }))
            {
                selectedBody->setBullet(isBullet);
            }
            sy += 22;

            if (canMove)
            {
                bool thrusterActive = (selectedThruster != nullptr && selectedThruster->enabled);
                if (drawSwitchRow(
                        sdl,
                        sx,
                        sy,
                        sw,
                        "Rocket Thruster",
                        thrusterActive,
                        "Body Thruster",
                        "Mounts a continuous local-frame thruster at the body base pushing along its local heading.",
                        SDL_Color{ 245, 150, 45, 255 }
                    ))
                {
                    actions.toggleSelectedThruster = true;
                }
                sy += 22;
                drawSlider(sdl, 406, sx, sy, sw, "Thrust Force", state.selectedThrusterForce, 5.0f, 120.0f, " N", 0, thrusterActive || selectedThruster != nullptr);
                sy += 26;

                if (selectedThruster != nullptr)
                {
                    const SDL_Color stageCol{ 235, 130, 45, 255 };
                    for (int st = 1; st <= 4; ++st)
                    {
                        const std::string sLbl = "S" + std::to_string(st);
                        if (drawPillButton(sdl, SDL_Rect{ sx + (st - 1) * (quarterW + 4), sy, quarterW, 20 }, sLbl, selectedThruster->stage == st, stageCol, true))
                        {
                            selectedThruster->stage = st;
                        }
                    }
                    sy += 24;

                    drawSlider(sdl, 440, sx, sy, halfW, "Fuel Cap", selectedThruster->fuelCapacity, 0.0f, 20.0f, " s", 1, true);
                    drawSlider(sdl, 441, sx + halfW + 6, sy, halfW, "Delay", selectedThruster->burnDelay, 0.0f, 3.0f, " s", 2, true);
                    sy += 26;

                    if (selectedThruster->fuelCapacity > 0.0f)
                    {
                        selectedThruster->fuelRemaining = std::clamp(selectedThruster->fuelRemaining, 0.0f, selectedThruster->fuelCapacity);
                        const std::string fTxt = "Fuel Left: " + fmtFloat(selectedThruster->fuelRemaining, 1) + " / " + fmtFloat(selectedThruster->fuelCapacity, 1);
                        textRenderer.drawText(sx, sy, fTxt, SDL_Color{ 245, 195, 120, 255 }, TextStyle::Small);
                        if (drawPillButton(sdl, SDL_Rect{ sx + sw - 64, sy - 2, 64, 17 }, "Refuel", false, SDL_Color{ 48, 152, 116, 255 }, true))
                        {
                            selectedThruster->fuelRemaining = selectedThruster->fuelCapacity;
                            selectedThruster->enabled = true;
                        }
                        sy += 19;
                    }

                    drawSwitchRow(
                        sdl,
                        sx,
                        sy,
                        sw,
                        "RCS Attitude Jet",
                        selectedThruster->isRCS,
                        "RCS Jet",
                        "Marks thruster as an attitude jet driven manually instead of stage auto-burn.",
                        SDL_Color{ 96, 196, 255, 255 }
                    );
                    sy += 22;
                }

                // Stage Fire & Decouple bar
                textRenderer.drawText(sx, sy, "Trigger Stage:", SDL_Color{ 185, 198, 215, 255 }, TextStyle::Small);
                sy += 16;
                for (int st = 1; st <= 4; ++st)
                {
                    if (drawPillButton(sdl, SDL_Rect{ sx + (st - 1) * (quarterW + 4), sy, quarterW, 20 }, "Fire S" + std::to_string(st), false, SDL_Color{ 225, 110, 42, 255 }, true))
                    {
                        actions.triggerRocketStage = st;
                    }
                }
                sy += 24;
                if (drawPillButton(sdl, SDL_Rect{ sx, sy, sw, 20 }, "Flag Attached Weld as S2 Decoupler", false, SDL_Color{ 218, 138, 32, 255 }, true))
                {
                    actions.toggleSelectedDecoupler = true;
                    actions.selectedDecouplerStage = 2;
                }
                sy += 25;

                // Aerodynamics (Lift, Form Drag, Magnus Spin)
                drawSectionLabel(
                    sdl,
                    sx,
                    sy,
                    sw,
                    "AERODYNAMICS",
                    "Lift & Magnus Spin",
                    "Enables angle-of-attack airfoil lift, streamlined drag, and Magnus curve from spin in atmospheres/air."
                );
                sy += 21;
                bool aeroOn = selectedBody->isAerodynamicsEnabled();
                if (drawSwitchRow(sdl, sx, sy, sw, "Aero Lift & Magnus", aeroOn, "Aerodynamics", "Computes dynamic airfoil lift and Magnus spin curvature inside atmospheres or air.", SDL_Color{ 76, 195, 240, 255 }))
                {
                    selectedBody->setAerodynamicsEnabled(aeroOn);
                }
                sy += 22;
                if (aeroOn)
                {
                    float liftC = selectedBody->getAeroLiftCoefficient();
                    float magC = selectedBody->getAeroMagnusCoefficient();
                    float dragC = selectedBody->getAeroDragCoefficient();
                    if (drawSlider(sdl, 442, sx, sy, halfW, "Lift", liftC, 0.0f, 4.0f, "", 2, true))
                    {
                        selectedBody->setAeroLiftCoefficient(liftC);
                    }
                    if (drawSlider(sdl, 443, sx + halfW + 6, sy, halfW, "Magnus", magC, 0.0f, 2.0f, "", 2, true))
                    {
                        selectedBody->setAeroMagnusCoefficient(magC);
                    }
                    sy += 26;
                    if (drawSlider(sdl, 444, sx, sy, sw, "Aero Drag", dragC, 0.0f, 2.0f, "", 2, true))
                    {
                        selectedBody->setAeroDragCoefficient(dragC);
                    }
                    sy += 26;
                }

                if (selectedBody->isKinematic())
                {
                    drawSectionLabel(
                        sdl,
                        sx,
                        sy,
                        sw,
                        "KINEMATIC MOTION DRIVER",
                        "Kinematic Keyframe Driver",
                        "Animates kinematic bodies along waypoints, circular orbits, or pendulum swings while transferring surface friction to resting objects."
                    );
                    sy += 21;

                    const int currentMode = (selectedKinematicDriver != nullptr)
                        ? static_cast<int>(selectedKinematicDriver->mode)
                        : 0;
                    const SDL_Color teal{ 24, 165, 148, 255 };
                    const int thirdW = (sw - 8) / 3;

                    if (drawPillButton(sdl, SDL_Rect{ sx, sy, thirdW, 21 }, "Manual", currentMode == 0, blue, true))
                    {
                        actions.kinematicModeRequested = 0;
                    }
                    if (drawPillButton(sdl, SDL_Rect{ sx + thirdW + 4, sy, thirdW, 21 }, "Ping-Pong", currentMode == 1, teal, true))
                    {
                        actions.kinematicModeRequested = 1;
                    }
                    if (drawPillButton(sdl, SDL_Rect{ sx + (thirdW + 4) * 2, sy, thirdW, 21 }, "Loop", currentMode == 2, teal, true))
                    {
                        actions.kinematicModeRequested = 2;
                    }
                    sy += 24;

                    if (drawPillButton(sdl, SDL_Rect{ sx, sy, halfW, 21 }, "Orbit", currentMode == 3, teal, true))
                    {
                        actions.kinematicModeRequested = 3;
                    }
                    if (drawPillButton(sdl, SDL_Rect{ sx + halfW + 6, sy, halfW, 21 }, "Swing", currentMode == 4, teal, true))
                    {
                        actions.kinematicModeRequested = 4;
                    }
                    sy += 25;

                    if (selectedKinematicDriver != nullptr &&
                        selectedKinematicDriver->mode != PhysicsWorld::KinematicMotionMode::ManualVelocity)
                    {
                        drawSwitchRow(
                            sdl,
                            sx,
                            sy,
                            sw,
                            "Driver Active",
                            selectedKinematicDriver->enabled,
                            "Enable Kinematic Driver",
                            "Pauses or resumes the automated keyframe trajectory without deleting its waypoints.",
                            teal
                        );
                        sy += 22;

                        if (selectedKinematicDriver->mode == PhysicsWorld::KinematicMotionMode::PingPongPath ||
                            selectedKinematicDriver->mode == PhysicsWorld::KinematicMotionMode::LoopPath)
                        {
                            drawSlider(sdl, 430, sx, sy, sw, "Move Speed", selectedKinematicDriver->speed, 0.2f, 15.0f, " m/s", 1, true);
                            sy += 26;
                            drawSlider(sdl, 431, sx, sy, halfW, "Wait", selectedKinematicDriver->waitTime, 0.0f, 4.0f, " s", 2, true);
                            drawSlider(sdl, 432, sx + halfW + 6, sy, halfW, "Spin", selectedKinematicDriver->targetSpinRate, -8.0f, 8.0f, " r/s", 1, true);
                            sy += 26;

                            bool smoothEase = (selectedKinematicDriver->easing == PhysicsWorld::KinematicEasing::EaseInOut);
                            if (drawSwitchRow(
                                    sdl,
                                    sx,
                                    sy,
                                    sw,
                                    "Smooth Ease",
                                    smoothEase,
                                    "Segment Easing",
                                    "Smoothstep acceleration/deceleration across waypoints vs constant speed.",
                                    blue
                                ))
                            {
                                selectedKinematicDriver->easing = smoothEase
                                    ? PhysicsWorld::KinematicEasing::EaseInOut
                                    : PhysicsWorld::KinematicEasing::Linear;
                            }
                            sy += 22;

                            drawSwitchRow(
                                sdl,
                                sx,
                                sy,
                                sw,
                                "Face Travel Dir",
                                selectedKinematicDriver->orientAlongPath,
                                "Auto-Orient",
                                "Aligns the kinematic body angle to the current path direction.",
                                blue
                            );
                            sy += 22;

                            if (drawPillButton(sdl, SDL_Rect{ sx, sy, thirdW, 21 }, "+ Waypoint", false, teal, true))
                            {
                                actions.kinematicAddWaypoint = true;
                            }
                            if (drawPillButton(sdl, SDL_Rect{ sx + thirdW + 4, sy, thirdW, 21 }, "- Pop WP", false, SDL_Color{ 150, 72, 72, 255 }, true))
                            {
                                actions.kinematicPopWaypoint = true;
                            }
                            if (drawPillButton(sdl, SDL_Rect{ sx + (thirdW + 4) * 2, sy, thirdW, 21 }, "Span X", false, blue, true))
                            {
                                actions.kinematicPresetSpanX = true;
                            }
                            sy += 24;

                            const std::string wpInfo =
                                "Waypoints: " + std::to_string(selectedKinematicDriver->waypoints.size()) +
                                "  (Drag dots in canvas)";
                            textRenderer.drawText(sx, sy, wpInfo, SDL_Color{ 165, 195, 225, 255 }, TextStyle::Small);
                            sy += 17;

                            if (drawPillButton(sdl, SDL_Rect{ sx, sy, sw, 21 }, "Reset Path Progress", false, blue, true))
                            {
                                actions.kinematicResetProgress = true;
                            }
                            sy += 26;
                        }
                        else if (selectedKinematicDriver->mode == PhysicsWorld::KinematicMotionMode::CircularOrbit)
                        {
                            drawSlider(sdl, 433, sx, sy, sw, "Orbit Radius", selectedKinematicDriver->orbitRadius, 0.4f, 12.0f, " m", 2, true);
                            sy += 26;
                            drawSlider(sdl, 434, sx, sy, halfW, "Orbit Speed", selectedKinematicDriver->angularSpeed, -8.0f, 8.0f, " r/s", 2, true);
                            drawSlider(sdl, 432, sx + halfW + 6, sy, halfW, "Spin", selectedKinematicDriver->targetSpinRate, -8.0f, 8.0f, " r/s", 1, true);
                            sy += 26;
                            drawSwitchRow(
                                sdl,
                                sx,
                                sy,
                                sw,
                                "Face Orbit Tangent",
                                selectedKinematicDriver->orientAlongPath,
                                "Tangent Facing",
                                "Aligns the orbiting body orientation with its circular tangent.",
                                blue
                            );
                            sy += 22;
                            textRenderer.drawText(sx, sy, "Tip: Drag orange center handle in canvas", SDL_Color{ 225, 195, 130, 255 }, TextStyle::Small);
                            sy += 18;
                        }
                        else if (selectedKinematicDriver->mode == PhysicsWorld::KinematicMotionMode::SwingPendulum)
                        {
                            constexpr float kRadToDeg = 57.2957795f;
                            constexpr float kDegToRad = 0.0174532925f;
                            float ampDeg = selectedKinematicDriver->swingAmplitudeRad * kRadToDeg;
                            if (drawSlider(sdl, 435, sx, sy, sw, "Swing Angle", ampDeg, 5.0f, 175.0f, " deg", 0, true))
                            {
                                selectedKinematicDriver->swingAmplitudeRad = ampDeg * kDegToRad;
                            }
                            sy += 26;
                            drawSlider(sdl, 434, sx, sy, halfW, "Frequency", selectedKinematicDriver->angularSpeed, 0.2f, 8.0f, " r/s", 2, true);
                            float baseDeg = selectedKinematicDriver->baseAngle * kRadToDeg;
                            if (drawSlider(sdl, 436, sx + halfW + 6, sy, halfW, "Center", baseDeg, -180.0f, 180.0f, " deg", 0, true))
                            {
                                selectedKinematicDriver->baseAngle = baseDeg * kDegToRad;
                            }
                            sy += 26;
                        }
                    }
                }
            }
            else
            {
                bool oneWay = state.selectedOneWayPlatform;
                if (drawSwitchRow(
                        sdl,
                        sx,
                        sy,
                        sw,
                        "One-Way Platform",
                        oneWay,
                        "One-Way PreSolve Filter",
                        "Bodies jump cleanly upward through this platform and land solidly on its top surface.",
                        SDL_Color{ 48, 152, 116, 255 }
                    ))
                {
                    state.selectedOneWayPlatform = oneWay;
                    actions.toggleSelectedOneWay = true;
                }
                sy += 22;
                if (drawSlider(
                        sdl,
                        407,
                        sx,
                        sy,
                        sw,
                        "Conveyor Speed",
                        state.selectedConveyorSpeed,
                        -8.0f,
                        8.0f,
                        " m/s",
                        1,
                        true,
                        "Surface Tangent Speed",
                        "Applies PreSolve conveyor belt velocity to resting objects via Coulomb friction (0 = normal ground)."
                    ))
                {
                    actions.conveyorSpeedChanged = true;
                }
                sy += 26;
            }

            // Planet / Radial Gravity Well (available on any rigid body, typically Static planets)
            drawSectionLabel(
                sdl,
                sx,
                sy,
                sw,
                "PLANET GRAVITY WELL",
                "Radial Gravity Well",
                "Turns this body into a planet/moon exerting GM/r^2 gravity and an optional atmospheric shell."
            );
            sy += 21;
            bool wellActive = (selectedGravityWell != nullptr && selectedGravityWell->enabled);
            if (drawSwitchRow(
                    sdl,
                    sx,
                    sy,
                    sw,
                    "Radial Gravity Well",
                    wellActive,
                    "Radial Gravity",
                    "Applies radial inverse-square gravity around this body's center plus atmospheric drag.",
                    SDL_Color{ 76, 175, 255, 255 }
                ))
            {
                actions.toggleSelectedGravityWell = true;
            }
            sy += 22;
            if (selectedGravityWell != nullptr)
            {
                drawSlider(sdl, 445, sx, sy, sw, "Gravity GM", selectedGravityWell->strengthMu, 25.0f, 900.0f, "", 0, true);
                sy += 26;
                drawSlider(sdl, 446, sx, sy, halfW, "Atmo R", selectedGravityWell->atmosphereRadius, 0.0f, 10.0f, " m", 1, true);
                drawSlider(sdl, 447, sx + halfW + 6, sy, halfW, "Air Dens", selectedGravityWell->atmosphereDensity, 0.0f, 4.0f, "", 2, true);
                sy += 26;
                drawSlider(sdl, 448, sx, sy, sw, "SOI Radius", selectedGravityWell->maxRadius, 5.0f, 80.0f, " m", 0, true);
                sy += 26;
            }

            // Voronoi Fracture (Destructible Shattering)
            if (ctype == ColliderType::Polygon ||
                ctype == ColliderType::OBB ||
                ctype == ColliderType::AABB ||
                ctype == ColliderType::Circle)
            {
                drawSectionLabel(
                    sdl,
                    sx,
                    sy,
                    sw,
                    "VORONOI FRACTURE",
                    "Real-Time Voronoi Fracture",
                    "Splits convex bodies into area/mass-conserving shards inheriting linear + angular (w x r) velocity."
                );
                sy += 21;
                bool fracOn = selectedBody->isFracturable();
                if (drawSwitchRow(sdl, sx, sy, sw, "Fracturable / Brittle", fracOn, "Fracturable", "Enables impact & explosion shattering.", SDL_Color{ 235, 115, 70, 255 }))
                {
                    selectedBody->setFracturable(fracOn);
                }
                sy += 22;
                float brkImp = selectedBody->getFractureImpulseThreshold();
                if (drawSlider(sdl, 460, sx, sy, halfW, "Break Imp", brkImp, 2.0f, 50.0f, "", 1, fracOn))
                {
                    selectedBody->setFractureImpulseThreshold(brkImp);
                }
                float sCntF = static_cast<float>(selectedBody->getFractureShardCount());
                if (drawSlider(sdl, 461, sx + halfW + 6, sy, halfW, "Shards", sCntF, 3.0f, 12.0f, "", 0, fracOn))
                {
                    selectedBody->setFractureShardCount(static_cast<int>(std::round(sCntF)));
                }
                sy += 26;
                if (drawPillButton(sdl, SDL_Rect{ sx, sy, sw, 20 }, "Shatter Now (Voronoi Split)", false, SDL_Color{ 225, 92, 65, 255 }, true))
                {
                    actions.shatterSelectedBody = true;
                }
                sy += 25;

                // Sticky / Adhesive Materials & Breakable Contact Welds
                drawSectionLabel(
                    sdl,
                    sx,
                    sy,
                    sw,
                    "ADHESIVE / STICKY",
                    "Sticky Contact Welds",
                    "Bodies latch onto targets via breakable contact welds when impact exceeds Stick Imp (0 = touch)."
                );
                sy += 21;
                bool stickyOn = selectedBody->isSticky();
                if (drawSwitchRow(sdl, sx, sy, sw, "Sticky / Adhesive", stickyOn, "Sticky Material", "Auto-welds on contact with floors, walls, or other bodies.", SDL_Color{ 62, 212, 138, 255 }))
                {
                    selectedBody->setSticky(stickyOn);
                }
                sy += 22;
                float stickImp = selectedBody->getStickyThreshold();
                if (drawSlider(sdl, 465, sx, sy, halfW, "Stick Imp", stickImp, 0.0f, 25.0f, "", 1, stickyOn))
                {
                    selectedBody->setStickyThreshold(stickImp);
                }
                float stickForce = selectedBody->getStickyBreakForce();
                if (drawSlider(sdl, 466, sx + halfW + 6, sy, halfW, "Break Force", stickForce, 0.0f, 150.0f, " N", 0, stickyOn))
                {
                    selectedBody->setStickyBreakForce(stickForce);
                }
                sy += 24;
                float stickTorque = selectedBody->getStickyBreakTorque();
                if (drawSlider(sdl, 467, sx, sy, sw, "Break Torque (0=Perm)", stickTorque, 0.0f, 80.0f, " Nm", 0, stickyOn))
                {
                    selectedBody->setStickyBreakTorque(stickTorque);
                }
                sy += 24;
                if (drawPillButton(sdl, SDL_Rect{ sx, sy, sw, 20 }, "Detach Sticky Bonds", false, SDL_Color{ 52, 168, 128, 255 }, true))
                {
                    actions.detachSelectedSticky = true;
                }
                sy += 25;

                // Electromagnetism (Electric Charge q)
                drawSectionLabel(
                    sdl,
                    sx,
                    sy,
                    sw,
                    "ELECTROMAGNETISM",
                    "Electric Charge (q)",
                    "Positive (+q, red) and negative (-q, cyan) bodies feel 1/r^2 Coulomb force and Lorentz q(v x B) deflection."
                );
                sy += 21;
                float qVal = selectedBody->getElectricCharge();
                if (drawSlider(sdl, 468, sx, sy, sw, "Charge q", qVal, -10.0f, 10.0f, " C", 1, true))
                {
                    selectedBody->setElectricCharge(qVal);
                    selectedBody->setAwake(true);
                }
                sy += 24;
                const int emThird = (sw - 8) / 3;
                if (drawPillButton(sdl, SDL_Rect{ sx, sy, emThird, 19 }, "-2 C", qVal < -0.1f, SDL_Color{ 52, 168, 232, 255 }, true))
                {
                    selectedBody->setElectricCharge(-2.0f);
                    selectedBody->setAwake(true);
                }
                if (drawPillButton(sdl, SDL_Rect{ sx + emThird + 4, sy, emThird, 19 }, "Neutral", std::fabs(qVal) <= 0.1f, SDL_Color{ 92, 98, 112, 255 }, true))
                {
                    selectedBody->setElectricCharge(0.0f);
                }
                if (drawPillButton(sdl, SDL_Rect{ sx + (emThird + 4) * 2, sy, emThird, 19 }, "+2 C", qVal > 0.1f, SDL_Color{ 225, 82, 82, 255 }, true))
                {
                    selectedBody->setElectricCharge(2.0f);
                    selectedBody->setAwake(true);
                }
                sy += 24;

                // Thermal, Ignition & Explosive Barrels
                const std::string thTitle = selectedBody->isBurning()
                    ? ("THERMAL (" + std::to_string(static_cast<int>(selectedBody->getTemperature())) + " C - FIRE)")
                    : ("THERMAL (" + std::to_string(static_cast<int>(selectedBody->getTemperature())) + " C)");
                drawSectionLabel(
                    sdl,
                    sx,
                    sy,
                    sw,
                    thTitle.c_str(),
                    "Ignition & Explosives",
                    "Friction, blasts, exhaust plumes, and Lava heat bodies. Explosive barrels chain-detonate after their fuse."
                );
                sy += 21;
                bool flamOn = selectedBody->isFlammable();
                if (drawSwitchRow(sdl, sx, sy, sw, "Flammable", flamOn, "Flammable Material", "Ignites at Ignition C and spreads heat to neighbors.", SDL_Color{ 245, 138, 42, 255 }))
                {
                    selectedBody->setFlammable(flamOn);
                }
                sy += 22;
                bool expOn = selectedBody->isExplosive();
                if (drawSwitchRow(sdl, sx, sy, sw, "Explosive Barrel", expOn, "Explosive Body", "Triggers radial shockwave + heat blast after fuse burns down.", SDL_Color{ 225, 68, 58, 255 }))
                {
                    selectedBody->setExplosive(expOn);
                }
                sy += 22;
                float igTemp = selectedBody->getIgnitionTemp();
                if (drawSlider(sdl, 470, sx, sy, halfW, "Ignite", igTemp, 60.0f, 800.0f, " C", 0, flamOn || expOn))
                {
                    selectedBody->setIgnitionTemp(igTemp);
                }
                float blastR = selectedBody->getExplosiveRadius();
                if (drawSlider(sdl, 471, sx + halfW + 6, sy, halfW, "Blast R", blastR, 1.5f, 10.0f, " m", 1, expOn))
                {
                    selectedBody->setExplosiveRadius(blastR);
                }
                sy += 24;
                float fuseS = selectedBody->getExplosiveFuse();
                if (drawSlider(sdl, 472, sx, sy, sw, "Fuse Delay", fuseS, 0.0f, 2.5f, " s", 2, expOn))
                {
                    selectedBody->setExplosiveFuse(fuseS);
                }
                sy += 24;
                const int thThird = (sw - 8) / 3;
                if (drawPillButton(sdl, SDL_Rect{ sx, sy, thThird, 19 }, "Ignite", selectedBody->isBurning(), SDL_Color{ 238, 128, 38, 255 }, true))
                {
                    actions.igniteSelectedBody = true;
                }
                if (drawPillButton(sdl, SDL_Rect{ sx + thThird + 4, sy, thThird, 19 }, "Cool", false, SDL_Color{ 52, 168, 212, 255 }, true))
                {
                    selectedBody->setTemperature(20.0f);
                    selectedBody->setBurning(false);
                    selectedBody->setBurnTimer(0.0f);
                }
                if (drawPillButton(sdl, SDL_Rect{ sx + (thThird + 4) * 2, sy, thThird, 19 }, "Detonate", false, SDL_Color{ 218, 58, 52, 255 }, true))
                {
                    actions.detonateSelectedBody = true;
                }
                sy += 24;

                // Per-Object Sound & Custom Impact Override
                drawSectionLabel(
                    sdl,
                    sx,
                    sy,
                    sw,
                    "OBJECT SOUND",
                    "Per-Object Audio",
                    "Mute this individual body, pick its impact material tone, or attach a custom .wav/.mp3/.flac/.ogg sound."
                );
                sy += 20;
                bool sndOn = selectedBody->isSoundEnabled();
                if (drawSwitchRow(sdl, sx, sy, sw, "Sound Enabled", sndOn, "", "", SDL_Color{ 52, 206, 138, 255 }))
                {
                    selectedBody->setSoundEnabled(sndOn);
                }
                sy += 22;
                const char* matLabels[5] = { "Auto", "Def", "Metal", "Glass", "Heavy" };
                const int matW = (sw - 16) / 5;
                const int curMat = selectedBody->getSoundMaterial();
                for (int mi = 0; mi < 5; ++mi)
                {
                    if (drawPillButton(sdl, SDL_Rect{ sx + mi * (matW + 4), sy, matW, 19 }, matLabels[mi], curMat == mi, accentColor(), true))
                    {
                        selectedBody->setSoundMaterial(mi);
                    }
                }
                sy += 23;
                const bool hasObjSound = !selectedBody->getCustomImpactSoundPath().empty();
                const int sndThird = (sw - 8) / 3;
                if (drawPillButton(sdl, SDL_Rect{ sx, sy, sndThird, 20 }, "> Test", false, accentColor(), true))
                {
                    actions.previewSelectedSound = true;
                }
                if (drawPillButton(sdl, SDL_Rect{ sx + sndThird + 4, sy, sndThird, 20 }, hasObjSound ? "Imp *" : "Import", hasObjSound, SDL_Color{ 217, 130, 43, 255 }, true))
                {
                    actions.importSelectedSound = true;
                }
                if (drawPillButton(sdl, SDL_Rect{ sx + (sndThird + 4) * 2, sy, sndThird, 20 }, "Reset", false, SDL_Color{ 192, 68, 68, 255 }, true))
                {
                    actions.resetSelectedSound = true;
                }
                if (hasObjSound && isInside(SDL_Rect{ sx + sndThird + 4, sy, sndThird, 20 }, mouseX, mouseY))
                {
                    queueTooltip(sx - 278, sy - 8, "Custom Object Sound", selectedBody->getCustomImpactSoundPath());
                }
                sy += 24;
            }

            // Collision Filter Layers (categoryBits, maskBits, groupIndex)
            drawSectionLabel(
                sdl,
                sx,
                sy,
                sw,
                "COLLISION LAYERS",
                "Collision Filter Matrix",
                "Assign category bits (what I am), mask bits (what I hit), and group index (- ignores, + forces)."
            );
            sy += 21;
            {
                CollisionFilter cf = selectedBody->getCollisionFilter();
                const int bitW = (sw - 14) / 8;

                textRenderer.drawText(sx, sy, "Category Bits (Identity 1..8):", SDL_Color{ 175, 192, 215, 255 }, TextStyle::Small);
                sy += 15;
                for (int bit = 0; bit < 8; ++bit)
                {
                    const std::uint16_t flag = static_cast<std::uint16_t>(1U << bit);
                    const bool on = (cf.categoryBits & flag) != 0U;
                    if (drawPillButton(sdl, SDL_Rect{ sx + bit * (bitW + 2), sy, bitW, 19 }, std::to_string(bit + 1), on, SDL_Color{ 46, 124, 246, 255 }, true))
                    {
                        cf.categoryBits ^= flag;
                        actions.applyCollisionFilter = true;
                        actions.newCollisionFilter = cf;
                    }
                }
                sy += 22;

                textRenderer.drawText(sx, sy, "Collides With Mask (1..8):", SDL_Color{ 175, 192, 215, 255 }, TextStyle::Small);
                if (drawPillButton(sdl, SDL_Rect{ sx + sw - 74, sy - 1, 35, 16 }, "All", cf.maskBits == 0xFFFFU, SDL_Color{ 48, 152, 116, 255 }, true))
                {
                    cf.maskBits = 0xFFFFU;
                    actions.applyCollisionFilter = true;
                    actions.newCollisionFilter = cf;
                }
                if (drawPillButton(sdl, SDL_Rect{ sx + sw - 36, sy - 1, 36, 16 }, "None", cf.maskBits == 0U, SDL_Color{ 192, 68, 68, 255 }, true))
                {
                    cf.maskBits = 0U;
                    actions.applyCollisionFilter = true;
                    actions.newCollisionFilter = cf;
                }
                sy += 16;
                for (int bit = 0; bit < 8; ++bit)
                {
                    const std::uint16_t flag = static_cast<std::uint16_t>(1U << bit);
                    const bool on = (cf.maskBits & flag) != 0U;
                    if (drawPillButton(sdl, SDL_Rect{ sx + bit * (bitW + 2), sy, bitW, 19 }, std::to_string(bit + 1), on, SDL_Color{ 24, 165, 148, 255 }, true))
                    {
                        cf.maskBits ^= flag;
                        actions.applyCollisionFilter = true;
                        actions.newCollisionFilter = cf;
                    }
                }
                sy += 22;

                textRenderer.drawText(sx, sy, "Group Index (- ignore, + force):", SDL_Color{ 175, 192, 215, 255 }, TextStyle::Small);
                sy += 15;
                const int gValues[5] = { -2, -1, 0, 1, 2 };
                const int fifthW = (sw - 12) / 5;
                for (int gi = 0; gi < 5; ++gi)
                {
                    const int gv = gValues[gi];
                    const std::string gLbl = (gv > 0) ? ("+" + std::to_string(gv)) : std::to_string(gv);
                    const SDL_Color gCol = (gv < 0)
                        ? SDL_Color{ 218, 138, 32, 255 }
                        : ((gv > 0) ? SDL_Color{ 48, 152, 116, 255 } : SDL_Color{ 71, 114, 179, 255 });
                    if (drawPillButton(sdl, SDL_Rect{ sx + gi * (fifthW + 3), sy, fifthW, 19 }, gLbl, cf.groupIndex == gv, gCol, true))
                    {
                        cf.groupIndex = static_cast<std::int16_t>(gv);
                        actions.applyCollisionFilter = true;
                        actions.newCollisionFilter = cf;
                    }
                }
                sy += 24;
            }

            if (drawPillButton(sdl, SDL_Rect{ sx, sy, halfW, 21 }, "Zero Velocity", false, blue, true))
            {
                actions.zeroSelectedVelocity = true;
            }
            if (drawPillButton(sdl, SDL_Rect{ sx + halfW + 6, sy, halfW, 21 }, "Impulse Up", false, SDL_Color{ 24, 165, 148, 255 }, true))
            {
                actions.nudgeSelectedUp = true;
            }
            sy += 24;
            if (drawPillButton(sdl, SDL_Rect{ sx, sy, halfW, 21 }, "Duplicate", false, blue, true))
            {
                actions.duplicateSelectedBody = true;
            }
            if (drawPillButton(sdl, SDL_Rect{ sx + halfW + 6, sy, halfW, 21 }, "Delete", false, SDL_Color{ 225, 85, 85, 255 }, true))
            {
                actions.deleteSelectedBody = true;
            }
            sy += 25;
            textRenderer.drawText(
                sx,
                sy,
                "Shortcuts: Q/E tilt, [ / ] scale, drag knobs",
                SDL_Color{ 148, 166, 190, 255 },
                TextStyle::Small
            );
            sy += 20;
        }
        else if (selectedSoftBody != nullptr)
        {
            const std::string header =
                std::string(selectedSoftBody->isClosedShape() ? "Soft Ring" : "Cloth / Rope") +
                "  (" + std::to_string(selectedSoftBody->getParticles().size()) + " nodes)";
            textRenderer.drawText(sx, sy, header, SDL_Color{ 100, 230, 255, 255 }, TextStyle::Header);
            sy += 22;

            if (drawSlider(sdl, 422, sx, sy, sw, "Angle (Tilt)", state.softAngleDeg, -180.0f, 180.0f, " deg", 0, true))
            {
                actions.softTransformChanged = true;
            }
            sy += 26;
            if (drawSlider(sdl, 420, sx, sy, halfW, "Pos X", state.softPosX, -20.0f, 40.0f, " m", 2, true))
            {
                actions.softTransformChanged = true;
            }
            if (drawSlider(sdl, 421, sx + halfW + 6, sy, halfW, "Pos Y", state.softPosY, -15.0f, 25.0f, " m", 2, true))
            {
                actions.softTransformChanged = true;
            }
            sy += 26;
            if (drawSlider(sdl, 423, sx, sy, sw, "Scale Size", state.softScale, 0.35f, 2.50f, "x", 2, true))
            {
                actions.softScaleChanged = true;
            }
            sy += 26;

            float sFric = selectedSoftBody->getFriction();
            if (drawSlider(sdl, 424, sx, sy, halfW, "Friction", sFric, 0.0f, 1.0f, "", 2, true))
            {
                selectedSoftBody->setFriction(sFric);
            }
            float sRest = selectedSoftBody->getRestitution();
            if (drawSlider(sdl, 425, sx + halfW + 6, sy, halfW, "Bounce", sRest, 0.0f, 1.0f, "", 2, true))
            {
                selectedSoftBody->setRestitution(sRest);
            }
            sy += 26;

            float sDamp = selectedSoftBody->getDamping();
            if (drawSlider(sdl, 426, sx, sy, sw, "Damping", sDamp, 0.90f, 1.00f, "", 3, true))
            {
                selectedSoftBody->setDamping(sDamp);
            }
            sy += 26;

            if (selectedSoftBody->isClosedShape())
            {
                if (drawSlider(sdl, 427, sx, sy, sw, "Ring Pressure", state.softPressure, 0.30f, 2.50f, "", 2, true))
                {
                    selectedSoftBody->setPressure(state.softPressure);
                }
                sy += 26;
            }

            drawSectionLabel(
                sdl,
                sx,
                sy,
                sw,
                "TEARABLE SOFT MATERIAL",
                "Stretch & Blade Tearing",
                "Automatically snaps cloth, ropes, and rings when stretched past Max Stretch or Tear Force."
            );
            sy += 21;
            bool tearOn = selectedSoftBody->isTearable();
            if (drawSwitchRow(sdl, sx, sy, sw, "Tearable / Breakable", tearOn, "Tearable", "Enables automatic overstretch tearing.", SDL_Color{ 225, 72, 138, 255 }))
            {
                selectedSoftBody->setTearable(tearOn);
            }
            sy += 22;
            float stretchR = selectedSoftBody->getMaxStretchRatio();
            if (drawSlider(sdl, 462, sx, sy, halfW, "Max Stretch", stretchR, 1.25f, 3.50f, "x", 2, tearOn))
            {
                selectedSoftBody->setMaxStretchRatio(stretchR);
            }
            float tForce = selectedSoftBody->getTearForce();
            if (drawSlider(sdl, 463, sx + halfW + 6, sy, halfW, "Tear Force", tForce, 0.0f, 300.0f, " N", 0, tearOn))
            {
                selectedSoftBody->setTearForce(tForce);
            }
            sy += 26;

            if (drawPillButton(sdl, SDL_Rect{ sx, sy, sw, 23 }, "Delete Soft Body", false, SDL_Color{ 225, 85, 85, 255 }, true))
            {
                actions.deleteSelectedSoftBody = true;
            }
            sy += 28;
            textRenderer.drawText(
                sx,
                sy,
                "Drag body to move, cyan knob rotates, green resizes",
                SDL_Color{ 148, 166, 190, 255 },
                TextStyle::Small
            );
            sy += 20;
        }
        else if (selectedFluidVolume != nullptr)
        {
            const float curW = std::max(0.4f, selectedFluidVolume->bounds.max.x - selectedFluidVolume->bounds.min.x);
            const float curH = std::max(0.4f, selectedFluidVolume->bounds.max.y - selectedFluidVolume->bounds.min.y);
            float cx = 0.5f * (selectedFluidVolume->bounds.min.x + selectedFluidVolume->bounds.max.x);
            float cy = 0.5f * (selectedFluidVolume->bounds.min.y + selectedFluidVolume->bounds.max.y);
            float w = curW;
            float h = curH;

            const std::string fHeader =
                std::string(selectedFluidVolume->enableBuoyancy ? "Water Tank" : "Wind Zone") +
                "  (" + fmtFloat(w, 1) + " x " + fmtFloat(h, 1) + " m)";
            textRenderer.drawText(sx, sy, fHeader, SDL_Color{ 100, 215, 255, 255 }, TextStyle::Header);
            sy += 22;

            if (drawSlider(sdl, 451, sx, sy, halfW, "Pos X", cx, -20.0f, 40.0f, " m", 2, true))
            {
                selectedFluidVolume->bounds.min.x = cx - 0.5f * w;
                selectedFluidVolume->bounds.max.x = cx + 0.5f * w;
            }
            if (drawSlider(sdl, 452, sx + halfW + 6, sy, halfW, "Pos Y", cy, -15.0f, 25.0f, " m", 2, true))
            {
                selectedFluidVolume->bounds.min.y = cy - 0.5f * h;
                selectedFluidVolume->bounds.max.y = cy + 0.5f * h;
            }
            sy += 26;
            if (drawSlider(sdl, 453, sx, sy, halfW, "Width", w, 0.4f, 30.0f, " m", 2, true))
            {
                selectedFluidVolume->bounds.min.x = cx - 0.5f * w;
                selectedFluidVolume->bounds.max.x = cx + 0.5f * w;
            }
            if (drawSlider(sdl, 454, sx + halfW + 6, sy, halfW, "Height", h, 0.4f, 20.0f, " m", 2, true))
            {
                selectedFluidVolume->bounds.min.y = cy - 0.5f * h;
                selectedFluidVolume->bounds.max.y = cy + 0.5f * h;
            }
            sy += 26;

            drawSwitchRow(
                sdl,
                sx,
                sy,
                sw,
                "Archimedes Buoyancy",
                selectedFluidVolume->enableBuoyancy,
                "Buoyancy Mode",
                "ON = buoyant water tank; OFF = aerodynamic wind tunnel zone.",
                SDL_Color{ 56, 175, 240, 255 }
            );
            sy += 22;

            drawSlider(sdl, 455, sx, sy, sw, "Fluid Density", selectedFluidVolume->density, 0.1f, 8.0f, "", 2, selectedFluidVolume->enableBuoyancy);
            sy += 26;
            drawSlider(sdl, 456, sx, sy, halfW, "Lin Drag", selectedFluidVolume->linearDrag, 0.0f, 12.0f, "", 2, true);
            drawSlider(sdl, 457, sx + halfW + 6, sy, halfW, "Ang Drag", selectedFluidVolume->angularDrag, 0.0f, 8.0f, "", 2, true);
            sy += 26;
            drawSlider(sdl, 458, sx, sy, halfW, "Flow X", selectedFluidVolume->flowVelocity.x, -25.0f, 25.0f, " m/s", 1, true);
            drawSlider(sdl, 459, sx + halfW + 6, sy, halfW, "Flow Y", selectedFluidVolume->flowVelocity.y, -25.0f, 25.0f, " m/s", 1, true);
            sy += 26;

            if (drawPillButton(sdl, SDL_Rect{ sx, sy, sw, 23 }, "Delete Fluid Zone", false, SDL_Color{ 225, 85, 85, 255 }, true))
            {
                actions.deleteSelectedFluidVolume = true;
            }
            sy += 28;
            textRenderer.drawText(
                sx,
                sy,
                "Drag yellow center or cyan corner handles in canvas",
                SDL_Color{ 148, 166, 190, 255 },
                TextStyle::Small
            );
            sy += 20;
        }
        else
        {
            drawGuideBox(sdl, sx, sy, sw, "Click any shape, ramp, bowl, or cloth", "then move, tilt (Q/E or cyan knob), resize, or inspect it!");
            sy += 50;
            if (drawPillButton(sdl, SDL_Rect{ sx, sy, halfW, 25 }, "Inspect Mode", state.activeTool == WorkbenchTool::Inspect, blue, true))
            {
                state.activeTool = WorkbenchTool::Inspect;
            }
            if (drawPillButton(sdl, SDL_Rect{ sx + halfW + 6, sy, halfW, 25 }, "Select Latest", false, blue, true))
            {
                actions.selectLatestBody = true;
            }
            sy += 30;
        }
        return sy;
    }

    drawSectionLabel(sdl, sx, sy, sw, "TELEMETRY & CONSERVATION");
    sy += 23;
    const float totalKE = linearKE + angularKE;
    const float potentialE = telemetry.empty() ? 0.0f : telemetry.back().potentialEnergy;
    const float totalE = totalKE + potentialE;
    textRenderer.drawText(sx, sy, "Total KE:   " + fmtFloat(totalKE, 2) + " J", SDL_Color{ 115, 205, 255, 255 }, TextStyle::Mono);
    sy += 18;
    textRenderer.drawText(sx, sy, "Lin / Rot:  " + fmtFloat(linearKE, 1) + " / " + fmtFloat(angularKE, 1) + " J", SDL_Color{ 175, 190, 212, 255 }, TextStyle::Mono);
    sy += 18;
    textRenderer.drawText(sx, sy, "Potential:  " + fmtFloat(potentialE, 2) + " J", SDL_Color{ 85, 220, 145, 255 }, TextStyle::Mono);
    sy += 18;
    textRenderer.drawText(sx, sy, "Total E:    " + fmtFloat(totalE, 2) + " J", SDL_Color{ 240, 178, 70, 255 }, TextStyle::Mono);
    sy += 18;
    textRenderer.drawText(sx, sy, "BVH Pairs:  " + std::to_string(stats.broadPhasePairCount) + "  Sleep: " + std::to_string(stats.sleepingBodyCount), SDL_Color{ 175, 190, 212, 255 }, TextStyle::Mono);
    sy += 18;
    textRenderer.drawText(sx, sy, "Contacts:   " + std::to_string(stats.activeContactCount) + " (Warm " + std::to_string(stats.warmStartedContactCount) + ")", SDL_Color{ 175, 190, 212, 255 }, TextStyle::Mono);
    sy += 18;
    textRenderer.drawText(sx, sy, "Max Pen:    " + fmtFloat(stats.maxPenetration, 4) + " m", SDL_Color{ 175, 190, 212, 255 }, TextStyle::Mono);
    sy += 26;

    // Large Dual-Trace Oscilloscope Energy Graph
    const int maxBottom = windowHeight - kBottomBarHeight - 10;
    const int unscrolledSy = sy + propertiesScrollPx;
    const int graphH = std::min(180, std::max(95, maxBottom - unscrolledSy));
    if (graphH >= 90)
    {
        const SDL_Rect box{ sx, sy, sw, graphH };
        if (lightTheme) SDL_SetRenderDrawColor(sdl, 238, 242, 248, 255);
        else SDL_SetRenderDrawColor(sdl, 22, 22, 22, 255);
        SDL_RenderFillRect(sdl, &box);
        if (lightTheme) SDL_SetRenderDrawColor(sdl, 186, 196, 210, 255);
        else SDL_SetRenderDrawColor(sdl, 56, 56, 56, 255);
        SDL_RenderDrawRect(sdl, &box);

        if (lightTheme) SDL_SetRenderDrawColor(sdl, 208, 216, 228, 255);
        else SDL_SetRenderDrawColor(sdl, 38, 38, 38, 255);
        SDL_RenderDrawLine(sdl, box.x + 2, box.y + box.h / 2, box.x + box.w - 2, box.y + box.h / 2);

        float maxEnergy = 1.0f;
        for (const TelemetrySample& smp : telemetry)
        {
            const float ke = smp.linearKE + smp.angularKE;
            maxEnergy = std::max({ maxEnergy, ke, smp.potentialEnergy, smp.totalEnergy });
        }

        textRenderer.drawText(box.x + 6, box.y + 4, "KE(cyan) PE(grn) E(amb)", lightTheme ? SDL_Color{ 58, 72, 92, 255 } : SDL_Color{ 148, 166, 190, 255 }, TextStyle::Small);
        const std::string peakTag = fmtFloat(maxEnergy, 0) + "J";
        const int peakW = textRenderer.measureWidth(peakTag, TextStyle::Small);
        textRenderer.drawText(box.x + box.w - peakW - 6, box.y + 4, peakTag, lightTheme ? SDL_Color{ 64, 78, 98, 255 } : SDL_Color{ 130, 148, 174, 255 }, TextStyle::Small);

        if (telemetry.size() >= 2)
        {
            const int plotX0 = box.x + 4;
            const int plotY0 = box.y + 20;
            const int plotW = box.w - 8;
            const int plotH = box.h - 24;
            const float invRange = 1.0f / std::max(1.0f, maxEnergy);
            const std::size_t n = telemetry.size();

            auto mapY = [&](float val) -> int
            {
                const float norm = std::clamp(val * invRange, 0.0f, 1.0f);
                return plotY0 + plotH - static_cast<int>(norm * static_cast<float>(plotH));
            };

            for (std::size_t i = 1; i < n; ++i)
            {
                const int x0 = plotX0 + static_cast<int>((static_cast<float>(i - 1) / static_cast<float>(n - 1)) * plotW);
                const int x1 = plotX0 + static_cast<int>((static_cast<float>(i) / static_cast<float>(n - 1)) * plotW);

                SDL_SetRenderDrawColor(sdl, 75, 205, 135, 180);
                SDL_RenderDrawLine(sdl, x0, mapY(telemetry[i - 1].potentialEnergy), x1, mapY(telemetry[i].potentialEnergy));

                SDL_SetRenderDrawColor(sdl, 235, 165, 55, 220);
                SDL_RenderDrawLine(sdl, x0, mapY(telemetry[i - 1].totalEnergy), x1, mapY(telemetry[i].totalEnergy));

                const float ke0 = telemetry[i - 1].linearKE + telemetry[i - 1].angularKE;
                const float ke1 = telemetry[i].linearKE + telemetry[i].angularKE;
                SDL_SetRenderDrawColor(sdl, 85, 210, 255, 255);
                SDL_RenderDrawLine(sdl, x0, mapY(ke0), x1, mapY(ke1));
            }
        }
        return box.y + box.h + 8;
    }
    return sy + 8;
}

void EditorUI::drawToolIcon(
    SDL_Renderer* sdl,
    WorkbenchTool tool,
    const SDL_Rect& btn,
    SDL_Color col
) const
{
    const int cx = btn.x + btn.w / 2;
    const int cy = btn.y + btn.h / 2;
    SDL_SetRenderDrawColor(sdl, col.r, col.g, col.b, col.a);

    auto line = [&](int x0, int y0, int x1, int y1)
    {
        SDL_RenderDrawLine(sdl, cx + x0, cy + y0, cx + x1, cy + y1);
    };
    auto rect = [&](int x, int y, int w, int h, bool filled)
    {
        const SDL_Rect r{ cx + x, cy + y, w, h };
        if (filled) SDL_RenderFillRect(sdl, &r);
        else SDL_RenderDrawRect(sdl, &r);
    };

    switch (tool)
    {
    case WorkbenchTool::Drag:
        // Crisp selection cursor arrow
        line(-4, -7, -4, 5);
        line(-4, -7, 4, 1);
        line(4, 1, 0, 1);
        line(-4, 5, -1, 2);
        line(0, 1, 3, 6);
        line(-1, 2, 2, 7);
        break;

    case WorkbenchTool::Move:
        // 4-way cardinal move arrows
        line(-7, 0, 7, 0);
        line(0, -7, 0, 7);
        line(-7, 0, -4, -3);
        line(-7, 0, -4, 3);
        line(7, 0, 4, -3);
        line(7, 0, 4, 3);
        line(0, -7, -3, -4);
        line(0, -7, 3, -4);
        line(0, 7, -3, 4);
        line(0, 7, 3, 4);
        break;

    case WorkbenchTool::Rotate:
    {
        // 270-degree orbit arc + tangentially placed arrowhead
        constexpr int kSteps = 12;
        constexpr float kStart = 0.45f;
        constexpr float kSpan = 4.95f;
        for (int i = 0; i < kSteps; ++i)
        {
            const float a0 = kStart + (static_cast<float>(i) / kSteps) * kSpan;
            const float a1 = kStart + (static_cast<float>(i + 1) / kSteps) * kSpan;
            line(
                static_cast<int>(std::round(std::cos(a0) * 6.5f)),
                static_cast<int>(std::round(std::sin(a0) * 6.5f)),
                static_cast<int>(std::round(std::cos(a1) * 6.5f)),
                static_cast<int>(std::round(std::sin(a1) * 6.5f))
            );
        }
        line(6, -1, 3, -4);
        line(6, -1, 8, -4);
        break;
    }

    case WorkbenchTool::Scale:
        // Corner frame + diagonal expand arrow
        rect(-7, -7, 14, 14, false);
        rect(-5, 1, 5, 5, true);
        line(-1, 1, 5, -5);
        line(5, -5, 1, -5);
        line(5, -5, 5, -1);
        break;

    case WorkbenchTool::Inspect:
        // Horizontal mixer/property sliders
        line(-7, -5, 7, -5);
        rect(-4, -7, 4, 4, true);
        line(-7, 0, 7, 0);
        rect(2, -2, 4, 4, true);
        line(-7, 5, 7, 5);
        rect(-2, 3, 4, 4, true);
        break;

    case WorkbenchTool::Spawn:
        // Box silhouette + add cross
        rect(-6, -5, 10, 10, false);
        line(2, -7, 8, -7);
        line(5, -10, 5, -4);
        break;

    case WorkbenchTool::Launch:
        // Trajectory / rocket arrow up-right
        line(-6, 6, 5, -5);
        line(-5, 6, 6, -5);
        line(5, -5, 0, -5);
        line(5, -5, 5, 0);
        line(-7, 2, -4, 2);
        line(-3, 7, -3, 4);
        break;

    case WorkbenchTool::BuildJoint:
        // Two hinge endpoints connected by constraint link
        rect(-7, -6, 5, 5, false);
        rect(2, 1, 5, 5, false);
        line(-3, -2, 3, 2);
        line(-2, -3, 4, 1);
        break;

    case WorkbenchTool::Blast:
        // Radial 8-ray burst
        line(-7, 0, -2, 0);
        line(2, 0, 7, 0);
        line(0, -7, 0, -2);
        line(0, 2, 0, 7);
        line(-5, -5, -2, -2);
        line(2, 2, 5, 5);
        line(-5, 5, -2, 2);
        line(2, -2, 5, -5);
        rect(-1, -1, 3, 3, true);
        break;

    case WorkbenchTool::Vortex:
        // Swirl / spiral arms
        line(-4, -6, 4, -6);
        line(4, -6, 7, 0);
        line(7, 0, 3, 6);
        line(3, 6, -4, 6);
        line(-4, 6, -7, 1);
        line(-7, 1, -3, -3);
        line(-3, -3, 2, -3);
        line(2, -3, 3, 2);
        line(3, 2, -1, 2);
        break;

    case WorkbenchTool::Repel:
        // Center core + diverging outward arrows
        rect(-2, -2, 4, 4, true);
        line(-8, 0, -4, 0);
        line(-8, 0, -5, -3);
        line(-8, 0, -5, 3);
        line(8, 0, 4, 0);
        line(8, 0, 5, -3);
        line(8, 0, 5, 3);
        break;

    case WorkbenchTool::Measure:
        // Precision caliper / ruler beam
        line(-7, 5, 7, -5);
        line(-7, 2, -7, 8);
        line(7, -8, 7, -2);
        line(-2, 1, -1, 3);
        line(2, -2, 3, 0);
        break;

    case WorkbenchTool::SketchTerrain:
        // Drawn terrain polyline curve + stylus nib
        line(-7, 6, -2, 1);
        line(-2, 1, 2, 4);
        line(2, 4, 7, -1);
        line(-1, -1, 5, -7);
        line(-2, -2, 4, -8);
        rect(-3, -2, 3, 3, true);
        break;

    case WorkbenchTool::Slice:
        // Diagonal glowing laser/blade slash splitting corners
        line(-7, 7, 7, -7);
        line(-6, 7, 7, -6);
        rect(-7, -7, 5, 5, false);
        rect(2, 2, 5, 5, false);
        break;

    case WorkbenchTool::PourFluid:
        // Crisp liquid droplet outline
        line(0, -7, -5, 1);
        line(0, -7, 5, 1);
        line(-5, 1, -4, 5);
        line(5, 1, 4, 5);
        line(-4, 5, 0, 7);
        line(4, 5, 0, 7);
        break;

    default:
        rect(-3, -3, 6, 6, false);
        break;
    }
}

void EditorUI::renderLeftToolDock(
    SDL_Renderer* sdl,
    EditorViewState& state,
    int topY,
    int height
)
{
    const SDL_Rect dock{ 0, topY, kLeftToolbarWidth, height };
    if (lightTheme) SDL_SetRenderDrawColor(sdl, 238, 242, 248, 255);
    else SDL_SetRenderDrawColor(sdl, 30, 30, 30, 255);
    SDL_RenderFillRect(sdl, &dock);
    if (lightTheme) SDL_SetRenderDrawColor(sdl, 198, 208, 222, 255);
    else SDL_SetRenderDrawColor(sdl, 48, 48, 48, 255);
    SDL_RenderDrawLine(sdl, kLeftToolbarWidth - 1, topY, kLeftToolbarWidth - 1, topY + height);

    struct ToolSlot
    {
        WorkbenchTool tool;
        const char* title;
        const char* desc;
        SDL_Color accent;
        int syncTab; // -1 keep, 0 Create, 1 Joints, 3 Inspect
    };

    const SDL_Color blenderBlue{ 71, 114, 179, 255 };
    const SDL_Color blenderAmber{ 217, 130, 43, 255 };
    const SDL_Color blenderTeal{ 48, 152, 116, 255 };

    const ToolSlot slots[] = {
        { WorkbenchTool::Drag,       "Select & Drag (W)",   "Click to select bodies; drag dynamic objects with a mouse spring.",                 blenderBlue,  -1 },
        { WorkbenchTool::Move,       "Move Tool (G)",       "Translate any body/soft body smoothly along X/Y axes (hold Shift to snap 0.5m).",   blenderBlue,  -1 },
        { WorkbenchTool::Rotate,     "Rotate Tool (R)",     "Rotate any body/soft body around its center (hold Shift to snap 15 deg).",         blenderBlue,  -1 },
        { WorkbenchTool::Scale,      "Scale Tool (S)",      "Resize shapes or soft bodies directly from center or corner handle.",               blenderBlue,  -1 },
        { WorkbenchTool::Inspect,    "Inspect Properties",  "Click any body or soft body to open and edit all physical parameters.",            blenderBlue,   3 },
        { WorkbenchTool::Spawn,        "Spawn Shape",         "Left-click open canvas to place the shape configured in Create.",                  blenderBlue,   0 },
        { WorkbenchTool::SketchTerrain,"Terrain Sketch (P)",  "Drag freehand or click points to draw continuous ChainCollider terrain ridges.",        blenderTeal,   0 },
        { WorkbenchTool::Slice,        "Slicer Blade (/)",    "Drag across polygons, ropes, cloth, rings, and joints to cut cleanly in half.",        SDL_Color{ 225, 72, 138, 255 }, -1 },
        { WorkbenchTool::PourFluid,    "Pour Fluid/Sand (U)", "Hold Left-drag to pour Water, Oil, Lava, or Sand SPH particles into the scene.",       SDL_Color{ 36, 156, 232, 255 },  2 },
        { WorkbenchTool::Launch,       "Projectile Launch",   "Pull back like a slingshot and release to fire the selected shape.",               blenderAmber,  0 },
        { WorkbenchTool::BuildJoint, "Joint Builder",       "Connect two bodies (or pin to world) with hinges, springs, welds, or sliders.",    blenderBlue,   1 },
        { WorkbenchTool::Blast,      "Blast Field",         "Trigger radial impulse waves at the cursor.",                                     blenderAmber,  1 },
        { WorkbenchTool::Vortex,     "Vortex Field",        "Swirl nearby dynamic bodies around the cursor while held.",                        blenderAmber,  1 },
        { WorkbenchTool::Repel,      "Repel Field",         "Push nearby bodies smoothly away from cursor while held.",                         blenderAmber,  1 },
        { WorkbenchTool::Measure,    "Measure / Raycast",   "Measure world distance and cast precision raycast laser against surfaces.",          blenderTeal,  -1 }
    };

    int ty = topY + 8;
    const int btnW = kLeftToolbarWidth - 10; // 36 px
    const int btnH = 29;
    const int btnX = 5;

    for (std::size_t i = 0; i < sizeof(slots) / sizeof(slots[0]); ++i)
    {
        if (i == 4 || i == 8)
        {
            SDL_SetRenderDrawColor(sdl, 52, 52, 52, 255);
            SDL_RenderDrawLine(sdl, 8, ty + 2, kLeftToolbarWidth - 9, ty + 2);
            ty += 8;
        }

        const ToolSlot& slot = slots[i];
        const SDL_Rect btn{ btnX, ty, btnW, btnH };
        const bool active = (state.activeTool == slot.tool);
        const bool hovered = isInside(btn, mouseX, mouseY);

        if (active)
        {
            SDL_SetRenderDrawColor(sdl, slot.accent.r, slot.accent.g, slot.accent.b, 255);
        }
        else if (hovered)
        {
            if (lightTheme) SDL_SetRenderDrawColor(sdl, 206, 216, 230, 255);
            else SDL_SetRenderDrawColor(sdl, 62, 62, 62, 255);
        }
        else
        {
            if (lightTheme) SDL_SetRenderDrawColor(sdl, 226, 232, 240, 255);
            else SDL_SetRenderDrawColor(sdl, 42, 42, 42, 255);
        }
        SDL_RenderFillRect(sdl, &btn);

        if (lightTheme)
        {
            SDL_SetRenderDrawColor(
                sdl,
                active ? 44 : (hovered ? 120 : 178),
                active ? 82 : (hovered ? 142 : 188),
                active ? 146 : (hovered ? 174 : 204),
                255
            );
        }
        else
        {
            SDL_SetRenderDrawColor(
                sdl,
                active ? 225 : (hovered ? 88 : 56),
                active ? 232 : (hovered ? 88 : 56),
                active ? 245 : (hovered ? 88 : 56),
                255
            );
        }
        SDL_RenderDrawRect(sdl, &btn);

        if (active)
        {
            const SDL_Rect bar{ 1, ty + 4, 3, btnH - 8 };
            SDL_SetRenderDrawColor(sdl, 240, 244, 250, 255);
            SDL_RenderFillRect(sdl, &bar);
        }

        const SDL_Color col = active
            ? SDL_Color{ 255, 255, 255, 255 }
            : (lightTheme
                ? (hovered ? SDL_Color{ 22, 32, 48, 255 } : SDL_Color{ 52, 64, 82, 255 })
                : (hovered ? SDL_Color{ 242, 244, 248, 255 } : SDL_Color{ 202, 206, 212, 255 }));
        drawToolIcon(sdl, slot.tool, btn, col);

        if (hovered)
        {
            queueTooltip(kLeftToolbarWidth + 6, ty, slot.title, slot.desc);
            if (mouseJustPressed && activeSliderId == 0)
            {
                state.activeTool = slot.tool;
                if (slot.syncTab == 0) state.activeTab = StudioTab::Create;
                else if (slot.syncTab == 1)
                {
                    state.activeTab = StudioTab::Joints;
                    state.jointsSubMode = (slot.tool == WorkbenchTool::BuildJoint)
                        ? JointsSubMode::Constraints
                        : JointsSubMode::ForceFields;
                }
                else if (slot.syncTab == 3) state.activeTab = StudioTab::Inspect;
            }
        }

        ty += btnH + 4;
    }
}

void EditorUI::renderTopMenuBar(
    SDL_Renderer* sdl,
    EditorViewState& state,
    EditorActions& actions,
    bool isFullscreen
)
{
    const SDL_Rect bar{ 0, 0, windowWidth, kMenuBarHeight };
    if (lightTheme) SDL_SetRenderDrawColor(sdl, 232, 237, 245, 255);
    else SDL_SetRenderDrawColor(sdl, 20, 20, 20, 255);
    SDL_RenderFillRect(sdl, &bar);
    if (lightTheme) SDL_SetRenderDrawColor(sdl, 192, 202, 218, 255);
    else SDL_SetRenderDrawColor(sdl, 44, 44, 44, 255);
    SDL_RenderDrawLine(sdl, 0, kMenuBarHeight - 1, windowWidth, kMenuBarHeight - 1);

    int x = 10;
    textRenderer.drawText(x, 5, "Physics Studio", lightTheme ? SDL_Color{ 20, 28, 42, 255 } : SDL_Color{ 228, 232, 238, 255 }, TextStyle::Header);
    x += textRenderer.measureWidth("Physics Studio", TextStyle::Header) + 14;

    if (lightTheme) SDL_SetRenderDrawColor(sdl, 190, 200, 216, 255);
    else SDL_SetRenderDrawColor(sdl, 50, 50, 50, 255);
    SDL_RenderDrawLine(sdl, x - 6, 5, x - 6, kMenuBarHeight - 5);

    const char* menus[] = { "File", "Edit", "View", "Select", "Add", "Object", "Help" };
    for (int i = 0; i < 7; ++i)
    {
        const int lw = textRenderer.measureWidth(menus[i], TextStyle::Body);
        const int itemW = lw + 16;
        const SDL_Rect itemRect{ x, 2, itemW, kMenuBarHeight - 4 };
        const bool isOpen = (openMenuIndex == i);
        const bool hovered = isInside(itemRect, mouseX, mouseY);

        if (isOpen)
        {
            const SDL_Color acc = accentColor();
            SDL_SetRenderDrawColor(sdl, acc.r, acc.g, acc.b, 255);
            SDL_RenderFillRect(sdl, &itemRect);
        }
        else if (hovered)
        {
            if (lightTheme) SDL_SetRenderDrawColor(sdl, 210, 220, 234, 255);
            else SDL_SetRenderDrawColor(sdl, 52, 52, 52, 255);
            SDL_RenderFillRect(sdl, &itemRect);
        }

        textRenderer.drawText(
            x + 8,
            5,
            menus[i],
            isOpen
                ? SDL_Color{ 255, 255, 255, 255 }
                : (lightTheme
                    ? (hovered ? SDL_Color{ 16, 24, 38, 255 } : SDL_Color{ 42, 52, 68, 255 })
                    : (hovered ? SDL_Color{ 238, 240, 246, 255 } : SDL_Color{ 196, 200, 208, 255 })),
            TextStyle::Body
        );

        if (hovered && openMenuIndex >= 0 && openMenuIndex != i)
        {
            openMenuIndex = i;
            openMenuAnchorX = x;
        }
        if (hovered && mouseJustPressed && activeSliderId == 0)
        {
            openMenuIndex = isOpen ? -1 : i;
            openMenuAnchorX = x;
            showHelpOverlay = false;
        }

        x += itemW + 2;
    }

    // Right side of Menu Bar: [T] Tools, [N] Dock, Fullscreen, [?] Help Manual
    const SDL_Color blue = accentColor();
    int rx = windowWidth - 8;

    const int nW = 24;
    rx -= nW;
    if (drawPillButton(sdl, SDL_Rect{ rx, 3, nW, 20 }, "N", !state.sidebarCollapsed, blue, true))
    {
        state.sidebarCollapsed = !state.sidebarCollapsed;
        sidebarCollapsed = state.sidebarCollapsed;
    }
    rx -= 4;

    const int tW = 24;
    rx -= tW;
    if (drawPillButton(sdl, SDL_Rect{ rx, 3, tW, 20 }, "T", !state.leftToolbarCollapsed, blue, true))
    {
        state.leftToolbarCollapsed = !state.leftToolbarCollapsed;
        leftToolbarCollapsed = state.leftToolbarCollapsed;
    }
    rx -= 6;

    const int fullW = 72;
    rx -= fullW;
    if (drawPillButton(sdl, SDL_Rect{ rx, 3, fullW, 20 }, isFullscreen ? "Window" : "Full (F11)", isFullscreen, blue, true))
    {
        actions.toggleFullscreen = true;
    }
    rx -= 6;

    const int helpBtnW = 54;
    rx -= helpBtnW;
    if (drawPillButton(sdl, SDL_Rect{ rx, 3, helpBtnW, 20 }, "Manual", showHelpOverlay, blue, true))
    {
        showHelpOverlay = !showHelpOverlay;
        openMenuIndex = -1;
    }
    rx -= 6;
    const int themeBtnW = 48;
    rx -= themeBtnW;
    if (drawPillButton(sdl, SDL_Rect{ rx, 3, themeBtnW, 20 }, state.lightMode ? "Dark" : "Light", state.lightMode, SDL_Color{ 217, 130, 43, 255 }, true))
    {
        state.lightMode = !state.lightMode;
        lightTheme = state.lightMode;
    }
    rx -= 6;
    const int cmdBtnW = 96;
    rx -= cmdBtnW;
    if (drawPillButton(sdl, SDL_Rect{ rx, 3, cmdBtnW, 20 }, "Search Ctrl+K", commandPaletteOpen, blue, true))
    {
        if (commandPaletteOpen)
        {
            closeCommandPalette();
        }
        else
        {
            openCommandPalette();
        }
    }
}

void EditorUI::renderActiveMenuDropdown(
    SDL_Renderer* sdl,
    EditorViewState& state,
    EditorActions& actions,
    bool hasSelection,
    bool canDismissOnClickOutside
)
{
    openMenuDropRect = SDL_Rect{ 0, 0, 0, 0 };
    if (openMenuIndex < 0)
    {
        return;
    }

    struct DropEntry
    {
        bool separator = false;
        std::string label;
        std::string shortcut;
        bool checked = false;
        bool checkable = false;
        bool enabled = true;
        int id = 0;
    };

    std::vector<DropEntry> entries;
    switch (openMenuIndex)
    {
    case 0: // File
        entries = {
            { false, "New Blank Tab",    "Ctrl+N",       false, false, true, 101 },
            { false, "Open Scene...",    "Ctrl+O",       false, false, true, 102 },
            { true },
            { false, "Save Scene",       "Ctrl+S",       false, false, true, 103 },
            { false, "Save Scene As...", "Ctrl+Shift+S", false, false, true, 104 },
            { true },
            { false, "Save Screenshot",  "F12",          false, false, true, 110 },
            { false, "Export Frame Strip","",            false, false, state.replayFrameCount > 1, 111 },
            { true },
            { false, "Capture Snapshot", "F9",           false, false, true, 105 },
            { false, "Rewind Snapshot",  "F10",          false, false, state.hasSnapshot, 106 },
            { false, "Reset Preset",     "Shift+R",      false, false, true, 107 },
            { false, "Clear Arena",      "",             false, false, true, 108 },
            { true },
            { false, "Quit Studio",      "Alt+F4",       false, false, true, 109 }
        };
        break;
    case 1: // Edit
        entries = {
            { false, "Undo",             "Ctrl+Z",       false, false, state.canUndo, 201 },
            { false, "Redo",             "Ctrl+Y",       false, false, state.canRedo, 202 },
            { true },
            { false, "Copy Selected",    "Ctrl+C",       false, false, hasSelection, 203 },
            { false, "Paste",            "Ctrl+V",       false, false, state.hasClipboard, 204 },
            { false, "Duplicate",        "Shift+D",      false, false, hasSelection, 205 },
            { false, "Delete Selected",  "Del / X",      false, false, hasSelection, 206 },
            { true },
            { false, state.paused ? "Resume Simulation" : "Pause Simulation", "Space", false, false, true, 207 },
            { false, "Step One Frame",   "Right",        false, false, state.paused, 208 }
        };
        break;
    case 2: // View
        entries = {
            { false, "Left Tool Dock",          "T",     !state.leftToolbarCollapsed, true, true, 301 },
            { false, "Right Outliner & Props",  "N",     !state.sidebarCollapsed,     true, true, 302 },
            { false, "Expand Scene Outliner",   "",      state.outlinerExpanded,      true, true, 303 },
            { true },
            { false, "Engineering Grid",        "",           state.showGrid,                true, true, 304 },
            { false, "Snap to Grid (0.5m/15d)","Alt+G",      state.snapToGrid,              true, true, 313 },
            { false, "Contact Points & Normals","K",          state.drawContacts,            true, true, 305 },
            { false, "Broad-Phase AABBs",       "B",          state.drawBroadPhaseAABBs,     true, true, 306 },
            { false, "Velocity Vectors",        "V",          state.drawVelocityVectors,     true, true, 307 },
            { false, "Center-of-Mass Markers",  "C",          state.drawCenterMarkers,       true, true, 308 },
            { false, "Sleeping Body Highlight", "Alt+S",      state.highlightSleepingBodies, true, true, 309 },
            { false, "Cursor Raycast Laser",    "L",          state.raycastLaserEnabled,     true, true, 310 },
            { true },
            { false, "Frame All Objects",       "Home",       false, false, true, 314 },
            { false, "Frame Selected Object",   ".",          false, false, hasSelection, 315 },
            { false, "Reset Default Camera",    "Shift+Home", false, false, true, 311 },
            { false, "Light Mode Theme",        "",           state.lightMode, true, true, 316 },
            { false, "Trigger Node Graph",      "",           triggerGraphOpen, true, true, 317 },
            { false, "Prefab Shelf",            "Ctrl+P",     state.showPrefabShelf, true, true, 318 },
            { false, "Cycle Heatmap Mode",      "",           state.heatmapMode > 0, true, true, 319 },
            { false, "Audio Enabled",           "",           state.audioEnabled, true, true, 320 },
            { false, "Sound-Wave Ripples",      "",           state.showSoundRipples, true, true, 321 },
            { false, "Toggle Fullscreen",       "F11",        false, false, true, 312 }
        };
        break;
    case 3: // Select
        entries = {
            { false, "Select Latest Body", "",    false, false, true, 401 },
            { false, "Select Next Body",   "",    false, false, true, 402 },
            { false, "Deselect All",       "",    false, false, hasSelection, 403 },
            { true },
            { false, "Wake All Bodies",    "",    false, false, true, 404 },
            { true },
            { false, "Tool: Select/Drag",  "W",   state.activeTool == WorkbenchTool::Drag,   true, true, 405 },
            { false, "Tool: Move",         "G",   state.activeTool == WorkbenchTool::Move,   true, true, 406 },
            { false, "Tool: Rotate",       "R",   state.activeTool == WorkbenchTool::Rotate, true, true, 407 },
            { false, "Tool: Scale",        "S",   state.activeTool == WorkbenchTool::Scale,  true, true, 408 }
        };
        break;
    case 4: // Add
        entries = {
            { false, "Circle",               "1", false, false, true, 501 },
            { false, "Box (OBB)",            "2", false, false, true, 502 },
            { false, "Regular Polygon",      "3", false, false, true, 503 },
            { false, "Capsule",              "4", false, false, true, 504 },
            { false, "Compound L-Shape",     "5", false, false, true, 505 },
            { false, "Static Platform",      "",  false, false, true, 506 },
            { true },
            { false, "Place Soft Ring",      "",  false, false, true, 507 },
            { false, "Place Cloth Sheet",    "",  false, false, true, 508 },
            { false, "Place Hanging Rope",   "",  false, false, true, 509 },
            { false, "Place Crate Tower",    "",  false, false, true, 510 },
            { false, "Place Terrain Bowl",   "",  false, false, true, 511 },
            { false, "Place Conveyor Belt",  "",  false, false, true, 512 },
            { false, "Place 1-Way Platform", "",  false, false, true, 513 },
            { true },
            { false, "Add Water Pool",       "",  false, false, true, 514 },
            { false, "Add Wind Tunnel",      "",  false, false, true, 515 }
        };
        break;
    case 5: // Object
        entries = {
            { false, "Zero Velocity",         "",      false, false, hasSelection, 601 },
            { false, "Impulse Up (+10 m/s)",  "",      false, false, hasSelection, 602 },
            { false, "Toggle Wake / Sleep",   "",      false, false, hasSelection, 603 },
            { true },
            { false, "Rotate -15 deg",        "Shift+Q", false, false, hasSelection, 604 },
            { false, "Rotate +15 deg",        "Shift+E", false, false, hasSelection, 605 },
            { false, "Scale Down (0.9x)",     "[",     false, false, hasSelection, 606 },
            { false, "Scale Up (1.1x)",       "]",     false, false, hasSelection, 607 },
            { true },
            { false, "Toggle Rocket Thruster","",      false, false, hasSelection, 608 },
            { false, "Toggle 1-Way Platform", "",      false, false, hasSelection, 609 },
            { false, "Delete Object",         "Del",   false, false, hasSelection, 610 }
        };
        break;
    case 6: // Help
    default:
        entries = {
            { false, "Shortcuts & Controls",  "",     false, false, true, 701 },
            { false, "All Engine Features",   "",     false, false, true, 704 },
            { false, "Physics Engine Guide",  "",     false, false, true, 702 },
            { true },
            { false, "Reset Default Camera",  "Shift+Home", false, false, true, 703 }
        };
        break;
    }

    constexpr int kDropW = 246;
    constexpr int kRowH = 22;
    constexpr int kSepH = 7;
    int totalH = 8;
    for (const DropEntry& e : entries)
    {
        totalH += e.separator ? kSepH : kRowH;
    }

    const int dropX = std::clamp(openMenuAnchorX, 4, std::max(4, windowWidth - kDropW - 4));
    const int dropY = kMenuBarHeight;
    openMenuDropRect = SDL_Rect{ dropX, dropY, kDropW, totalH };

    const SDL_Rect shadow{ dropX + 3, dropY + 4, kDropW, totalH };
    SDL_SetRenderDrawBlendMode(sdl, SDL_BLENDMODE_BLEND);
    SDL_SetRenderDrawColor(sdl, lightTheme ? 40 : 0, lightTheme ? 52 : 0, lightTheme ? 72 : 0, lightTheme ? 60 : 140);
    SDL_RenderFillRect(sdl, &shadow);

    if (lightTheme) SDL_SetRenderDrawColor(sdl, 248, 250, 253, 252);
    else SDL_SetRenderDrawColor(sdl, 32, 32, 32, 250);
    SDL_RenderFillRect(sdl, &openMenuDropRect);
    if (lightTheme) SDL_SetRenderDrawColor(sdl, 174, 186, 202, 255);
    else SDL_SetRenderDrawColor(sdl, 70, 70, 70, 255);
    SDL_RenderDrawRect(sdl, &openMenuDropRect);

    int cy = dropY + 4;
    for (const DropEntry& e : entries)
    {
        if (e.separator)
        {
            if (lightTheme) SDL_SetRenderDrawColor(sdl, 212, 220, 232, 255);
            else SDL_SetRenderDrawColor(sdl, 54, 54, 54, 255);
            SDL_RenderDrawLine(sdl, dropX + 8, cy + 3, dropX + kDropW - 8, cy + 3);
            cy += kSepH;
            continue;
        }

        const SDL_Rect rowRect{ dropX + 3, cy, kDropW - 6, kRowH };
        const bool hovered = e.enabled && isInside(rowRect, mouseX, mouseY);
        if (hovered)
        {
            const SDL_Color acc = accentColor();
            SDL_SetRenderDrawColor(sdl, acc.r, acc.g, acc.b, 255);
            SDL_RenderFillRect(sdl, &rowRect);
        }

        if (e.checkable)
        {
            textRenderer.drawText(
                dropX + 10,
                cy + 4,
                e.checked ? "[x]" : "[ ]",
                hovered ? SDL_Color{ 255, 255, 255, 255 } : (lightTheme ? SDL_Color{ 46, 92, 162, 255 } : SDL_Color{ 148, 178, 224, 255 }),
                TextStyle::Small
            );
        }

        const SDL_Color lblCol = !e.enabled
            ? (lightTheme ? SDL_Color{ 152, 162, 176, 255 } : SDL_Color{ 102, 106, 112, 255 })
            : (hovered ? SDL_Color{ 255, 255, 255, 255 } : (lightTheme ? SDL_Color{ 32, 40, 54, 255 } : SDL_Color{ 218, 222, 228, 255 }));
        textRenderer.drawText(dropX + (e.checkable ? 30 : 12), cy + 4, e.label, lblCol, TextStyle::Small);

        if (!e.shortcut.empty())
        {
            const int sw = textRenderer.measureWidth(e.shortcut, TextStyle::Small);
            textRenderer.drawText(
                dropX + kDropW - sw - 10,
                cy + 4,
                e.shortcut,
                hovered ? SDL_Color{ 225, 235, 252, 255 } : (lightTheme ? SDL_Color{ 102, 114, 132, 255 } : SDL_Color{ 138, 142, 150, 255 }),
                TextStyle::Small
            );
        }

        if (hovered && mouseJustPressed && activeSliderId == 0)
        {
            switch (e.id)
            {
            case 101: actions.newBlankWorkspaceTab = true; break;
            case 102: actions.loadSceneFile = true; break;
            case 103: actions.saveSceneFile = true; break;
            case 104: actions.saveSceneAsFile = true; break;
            case 105: actions.captureSnapshot = true; break;
            case 106: actions.restoreSnapshot = true; break;
            case 107: actions.resetScene = true; break;
            case 108: actions.clearScene = true; break;
            case 109: actions.quitApplication = true; break;
            case 110: actions.captureScreenshot = true; break;
            case 111: actions.exportReplayStrip = true; break;
            case 201: actions.undo = true; break;
            case 202: actions.redo = true; break;
            case 203: actions.copySelected = true; break;
            case 204: actions.pasteClipboard = true; break;
            case 205: actions.duplicateSelectedBody = true; break;
            case 206: actions.deleteSelectedAny = true; break;
            case 207: actions.togglePause = true; break;
            case 208: actions.stepFrame = true; break;
            case 301: state.leftToolbarCollapsed = !state.leftToolbarCollapsed; leftToolbarCollapsed = state.leftToolbarCollapsed; break;
            case 302: state.sidebarCollapsed = !state.sidebarCollapsed; sidebarCollapsed = state.sidebarCollapsed; break;
            case 303: state.outlinerExpanded = !state.outlinerExpanded; break;
            case 304: state.showGrid = !state.showGrid; break;
            case 305: state.drawContacts = !state.drawContacts; break;
            case 306: state.drawBroadPhaseAABBs = !state.drawBroadPhaseAABBs; break;
            case 307: state.drawVelocityVectors = !state.drawVelocityVectors; break;
            case 308: state.drawCenterMarkers = !state.drawCenterMarkers; break;
            case 309: state.highlightSleepingBodies = !state.highlightSleepingBodies; break;
            case 310: state.raycastLaserEnabled = !state.raycastLaserEnabled; break;
            case 311: actions.resetCamera = true; break;
            case 312: actions.toggleFullscreen = true; break;
            case 313: state.snapToGrid = !state.snapToGrid; break;
            case 314: actions.frameAll = true; break;
            case 315: actions.frameSelected = true; break;
            case 316: state.lightMode = !state.lightMode; lightTheme = state.lightMode; break;
            case 317: triggerGraphOpen = !triggerGraphOpen; triggerGraphDragFromRule = -1; showHelpOverlay = false; break;
            case 318: state.showPrefabShelf = !state.showPrefabShelf; break;
            case 319: state.heatmapMode = (state.heatmapMode + 1) % 5; break;
            case 320: state.audioEnabled = !state.audioEnabled; actions.audioSettingsChanged = true; break;
            case 321: state.showSoundRipples = !state.showSoundRipples; break;
            case 401: actions.selectLatestBody = true; break;
            case 402: actions.selectNextBody = true; break;
            case 403: actions.deselectAll = true; break;
            case 404: actions.wakeAllBodies = true; break;
            case 405: state.activeTool = WorkbenchTool::Drag; break;
            case 406: state.activeTool = WorkbenchTool::Move; break;
            case 407: state.activeTool = WorkbenchTool::Rotate; break;
            case 408: state.activeTool = WorkbenchTool::Scale; break;
            case 501: actions.quickSpawnShape = 0; break;
            case 502: actions.quickSpawnShape = 1; break;
            case 503: actions.quickSpawnShape = 2; break;
            case 504: actions.quickSpawnShape = 3; break;
            case 505: actions.quickSpawnShape = 4; break;
            case 506: actions.quickSpawnShape = 5; break;
            case 507: state.pendingPrefab = PrefabPlacementType::SoftRing; break;
            case 508: state.pendingPrefab = PrefabPlacementType::ClothSheet; break;
            case 509: state.pendingPrefab = PrefabPlacementType::Rope; break;
            case 510: state.pendingPrefab = PrefabPlacementType::CrateTower; break;
            case 511: state.pendingPrefab = PrefabPlacementType::TerrainBowl; break;
            case 512: state.pendingPrefab = PrefabPlacementType::ConveyorBelt; break;
            case 513: state.pendingPrefab = PrefabPlacementType::OneWayPlatform; break;
            case 514: actions.spawnWaterPool = true; break;
            case 515: actions.spawnWindTunnel = true; break;
            case 601: actions.zeroSelectedVelocity = true; break;
            case 602: actions.nudgeSelectedUp = true; break;
            case 603: actions.toggleSelectedSleep = true; break;
            case 604: actions.nudgeSelectedRotateDeg = -15.0f; break;
            case 605: actions.nudgeSelectedRotateDeg = 15.0f; break;
            case 606: actions.nudgeSelectedScaleFactor = 0.90f; break;
            case 607: actions.nudgeSelectedScaleFactor = 1.10f; break;
            case 608: actions.toggleSelectedThruster = true; break;
            case 609: actions.toggleSelectedOneWay = true; break;
            case 610: actions.deleteSelectedAny = true; break;
            case 701: showHelpOverlay = true; helpOverlayPage = 0; break;
            case 702: showHelpOverlay = true; helpOverlayPage = 2; break;
            case 704: showHelpOverlay = true; helpOverlayPage = 1; break;
            case 703: actions.resetCamera = true; break;
            default: break;
            }
            openMenuIndex = -1;
            return;
        }

        cy += kRowH;
    }

    // Dismiss dropdown only on subsequent clicks outside menu bar & dropdown card
    if (canDismissOnClickOutside &&
        mouseJustPressed &&
        mouseY >= kMenuBarHeight &&
        !isInside(openMenuDropRect, mouseX, mouseY))
    {
        openMenuIndex = -1;
    }
}

void EditorUI::renderHelpOverlayModal(
    SDL_Renderer* sdl,
    EditorActions&,
    bool canDismissOnClickOutside
)
{
    helpModalRect = SDL_Rect{ 0, 0, 0, 0 };
    if (!showHelpOverlay)
    {
        return;
    }

    SDL_SetRenderDrawBlendMode(sdl, SDL_BLENDMODE_BLEND);
    const SDL_Rect backdrop{ 0, 0, windowWidth, windowHeight };
    SDL_SetRenderDrawColor(sdl, 8, 8, 10, 165);
    SDL_RenderFillRect(sdl, &backdrop);

    const int modalW = std::min(760, windowWidth - 36);
    const int modalH = std::min(560, windowHeight - 36);
    const int mx = (windowWidth - modalW) / 2;
    const int my = (windowHeight - modalH) / 2;
    helpModalRect = SDL_Rect{ mx, my, modalW, modalH };

    if (lightTheme) SDL_SetRenderDrawColor(sdl, 246, 248, 252, 255);
    else SDL_SetRenderDrawColor(sdl, 32, 32, 32, 255);
    SDL_RenderFillRect(sdl, &helpModalRect);
    const SDL_Color hAcc = accentColor();
    SDL_SetRenderDrawColor(sdl, hAcc.r, hAcc.g, hAcc.b, 255);
    SDL_RenderDrawRect(sdl, &helpModalRect);

    const SDL_Rect hdr{ mx, my, modalW, 34 };
    if (lightTheme) SDL_SetRenderDrawColor(sdl, 228, 234, 244, 255);
    else SDL_SetRenderDrawColor(sdl, 24, 24, 24, 255);
    SDL_RenderFillRect(sdl, &hdr);
    textRenderer.drawText(mx + 14, my + 9, "Physics Studio — User Manual, Features & Shortcuts", lightTheme ? SDL_Color{ 20, 28, 42, 255 } : SDL_Color{ 236, 240, 246, 255 }, TextStyle::Header);

    const SDL_Color blue = accentColor();
    if (drawPillButton(sdl, SDL_Rect{ mx + modalW - 82, my + 5, 70, 24 }, "Close (Esc)", false, SDL_Color{ 192, 68, 68, 255 }, true))
    {
        showHelpOverlay = false;
        return;
    }

    const int tabY = my + 42;
    const int tabW = (modalW - 40) / 3;
    if (drawTabButton(sdl, SDL_Rect{ mx + 14, tabY, tabW, 28 }, "Controls & Shortcuts", helpOverlayPage == 0)) helpOverlayPage = 0;
    if (drawTabButton(sdl, SDL_Rect{ mx + 20 + tabW, tabY, tabW, 28 }, "All Features", helpOverlayPage == 1)) helpOverlayPage = 1;
    if (drawTabButton(sdl, SDL_Rect{ mx + 26 + tabW * 2, tabY, tabW, 28 }, "Physics Guide", helpOverlayPage == 2)) helpOverlayPage = 2;

    int y = tabY + 38;
    const int lx = mx + 20;
    const int col2X = mx + modalW / 2 + 10;
    const SDL_Color keyCol = lightTheme ? SDL_Color{ 36, 92, 185, 255 } : SDL_Color{ 125, 185, 250, 255 };
    const SDL_Color descCol = lightTheme ? SDL_Color{ 44, 54, 70, 255 } : SDL_Color{ 208, 212, 218, 255 };

    if (helpOverlayPage == 0)
    {
        auto drawRow = [&](int x, int rowY, const char* key, const char* desc)
        {
            textRenderer.drawText(x, rowY, key, keyCol, TextStyle::Mono);
            textRenderer.drawText(x + 124, rowY, desc, descCol, TextStyle::Small);
        };

        drawSectionLabel(sdl, lx, y, modalW / 2 - 26, "TOOLS & INTERACTION");
        drawSectionLabel(sdl, col2X, y, modalW / 2 - 30, "FILES, EDITING & PRESETS");
        y += 24;

        drawRow(lx, y, "W / G / R / S", "Drag / Move / Rotate / Scale");
        drawRow(col2X, y, "Ctrl + N / O", "New Tab / Open Scene (.json)");
        y += 21;
        drawRow(lx, y, "P", "Sketch Terrain ChainCollider");
        drawRow(col2X, y, "Ctrl + S / Sh+S", "Save / Save Scene As...");
        y += 21;
        drawRow(lx, y, "/", "Slicer Blade (Cut Shapes/Joints)");
        drawRow(col2X, y, "Ctrl + Z / Y", "Undo / Redo (50 Steps/Tab)");
        y += 21;
        drawRow(lx, y, "U", "Pour SPH Water/Oil/Lava/Sand");
        drawRow(col2X, y, "Ctrl + C / V", "Copy / Paste Object at Cursor");
        y += 21;
        drawRow(lx, y, "Q / E  |  [ / ]", "Tilt (-/+5d) | Scale 0.9x/1.1x");
        drawRow(col2X, y, "Shift + D", "Duplicate Selected Object");
        y += 21;
        drawRow(lx, y, "Shift + Drag", "Snap Move (0.5m) / Rot (15d)");
        drawRow(col2X, y, "Del / X", "Delete Selected Object");
        y += 21;
        drawRow(lx, y, "RMB Canvas", "Quick-Spawn Configured Shape");
        drawRow(col2X, y, "F1 .. F7", "Core, Joints, Soft, Orbit Labs");
        y += 21;
        drawRow(lx, y, "WASD / Space", "Play Mode Trigger Inputs");
        drawRow(col2X, y, "Ctrl + 8/9/0", "Chem / EM+Portal / Arena Labs");
        y += 30;

        drawSectionLabel(sdl, lx, y, modalW / 2 - 26, "CAMERA & PLAYBACK");
        drawSectionLabel(sdl, col2X, y, modalW / 2 - 30, "OVERLAYS, REPLAY & THEME");
        y += 24;

        drawRow(lx, y, "MMB / Alt+Drag", "Pan Camera");
        drawRow(col2X, y, "T / N", "Toggle Left / Right Docks");
        y += 21;
        drawRow(lx, y, "Mouse Wheel", "Zoom at Cursor / Scroll Lists");
        drawRow(col2X, y, "K / B / V / C", "Contacts / AABBs / Vel / COM");
        y += 21;
        drawRow(lx, y, "Home / .", "Frame All / Frame Selected");
        drawRow(col2X, y, "L / Alt + G", "Raycast Laser / Snap-to-Grid");
        y += 21;
        drawRow(lx, y, "Space / N", "Pause-Play / Step Frame");
        drawRow(col2X, y, "F8", "Start / Stop Replay Recording");
        y += 21;
        drawRow(lx, y, "Shift + R", "Reset Current Preset");
        drawRow(col2X, y, "F9 / F10 / F11", "Save / Rewind Snap / Fullscreen");
    }
    else if (helpOverlayPage == 1)
    {
        auto drawFeat = [&](int x, int& rowY, const char* title, const char* items)
        {
            textRenderer.drawText(x, rowY, title, keyCol, TextStyle::Header);
            rowY += 18;
            const auto wrapped = wrapWords(textRenderer, items, modalW / 2 - 36, TextStyle::Small);
            for (const std::string& ln : wrapped)
            {
                textRenderer.drawText(x + 6, rowY, ln, descCol, TextStyle::Small);
                rowY += 15;
            }
            rowY += 8;
        };

        int ly = y;
        int ry = y;
        drawFeat(lx, ly, "Core & Rigid Body Engine",
                 "Sequential Impulse + Warm Starting, CCD (Time-of-Impact), sleeping islands, 7 colliders (Circle, AABB, OBB, Polygon, Capsule, Compound, Chain), KinematicDriver paths/orbits/pendulums, PreSolve conveyors & 1-way platforms, Collision Filter matrix.");
        drawFeat(lx, ly, "Joints, Robotics & IK",
                 "Distance, Revolute, Weld, Prismatic, Pulley, Gear & Wheel suspension joints; collidable joint links & break snap recoil; PhysicsAssembler 1-click Ragdoll, Rover, 2-Stage Rocket & 2-Bone IK Robotic Arm with live cursor tracking.");
        drawFeat(lx, ly, "Destruction, Cutting & Adhesion",
                 "PBD Cloth, Ropes & Pressure Soft Rings; Tearable soft bodies; Interactive Slicer Blade (/) with finite pulley unwrapping & persistent spring recoil; Real-Time Voronoi Fracture; Sticky/Adhesive breakable contact welds w/ cooldown.");

        drawFeat(col2X, ry, "SPH Fluids & Phase Chemistry",
                 "O(N) spatial-hash 2D SPH (Water, golden Oil, dense crimson-yellow Lava, granular Sand) with 2-way rigid/bowl coupling, Oil-on-Water immiscible layering, Water+Lava white steam evaporation, Oil+Lava ignition & quantity-based fire dousing.");
        drawFeat(col2X, ry, "Fields, Portals & Thermodynamics",
                 "FluidVolume buoyancy/wind; Radial GravityWells + Kepler orbit conics; Electric Charge q, Coulomb 1/r^2 & Lorentz B-fields; Linked PortalPairs & slow-mo/fast-fwd TimeZones; Frictional/aero/exhaust/Lava heating, fire spread & chain-reaction barrels.");
        drawFeat(col2X, ry, "Studio, Logic & VFX Polish",
                 "No-code TriggerRules & Play Mode (WASD/Arrows/Space/E); Multi-layer VFX (plumes, shock diamonds, sparks, dust, steam), speed-tinted trails, Camera Lock-On, Light/Dark theme, 50-step Undo/Redo, JSON save/load, Replay scrubber & CSV export.");
    }
    else
    {
        auto drawConcept = [&](const char* title, const char* body)
        {
            textRenderer.drawText(lx, y, title, keyCol, TextStyle::Header);
            y += 19;
            const auto wrapped = wrapWords(textRenderer, body, modalW - 48, TextStyle::Small);
            for (const std::string& ln : wrapped)
            {
                textRenderer.drawText(lx + 8, y, ln, descCol, TextStyle::Small);
                y += 15;
            }
            y += 7;
        };

        drawConcept("Sequential Impulse, Warm Starting & CCD",
                    "Resolves velocity & position constraints iteratively each 1/60s step, caching impulses for rock-solid stacks and sweeping fast projectiles for tunneling-free Time-of-Impact hits.");
        drawConcept("2D SPH Fluid & Phase Chemistry",
                    "Spatial-hash Poly6/Spiky/Viscosity kernels power continuous Water, golden Oil, thick Lava, and granular Sand. Oil floats immiscibly on Water, Water boils to steam on Lava/fire, and Oil ignites on Lava.");
        drawConcept("Electromagnetism (Coulomb & Lorentz)",
                    "Softened 1/r^2 Coulomb attraction/repulsion acts between charged bodies while uniform out-of-plane MagneticFields bend moving charges via F = q(v x B) with speed conserved.");
        drawConcept("Portals & Localized Time Dilation",
                    "Linked PortalPairs mirror offset and rotate velocity/orientation across exit frames; TimeZones scale per-body velocity and position integration from 0.05x slow-motion up to 4.0x overdrive.");
        drawConcept("Thermodynamics & Chain-Reaction Explosives",
                    "High-energy impacts, fast sliding, exhaust plumes, blasts, and Lava heat bodies past ignition. Burning barrels count down fuses before unleashing radial shockwaves and cascading heat.");
        drawConcept("2-Bone Inverse Kinematics & Trigger Wiring",
                    "Analytical law-of-cosines IK drives motorized Robotic Arm joints to track targets physically. TriggerRules link sensors, impacts, timers, and Play-Mode keys directly to physics actuators.");
    }

    if (canDismissOnClickOutside && mouseJustPressed && !isInside(helpModalRect, mouseX, mouseY))
    {
        showHelpOverlay = false;
    }
}

void EditorUI::renderCommandPaletteModal(
    SDL_Renderer* sdl,
    EditorViewState& state,
    EditorActions& actions,
    bool hasSelection,
    bool canDismissOnClickOutside
)
{
    commandPaletteModalRect = SDL_Rect{ 0, 0, 0, 0 };
    commandPaletteListRect = SDL_Rect{ 0, 0, 0, 0 };
    if (!commandPaletteOpen)
    {
        commandPaletteExecuteRequested = false;
        return;
    }

    struct PaletteCommand
    {
        std::string category;
        std::string label;
        std::string shortcut;
        std::string keywords;
        bool enabled;
        std::function<void()> run;
    };

    std::vector<PaletteCommand> commands;
    commands.reserve(120);
    auto addCmd = [&](const char* cat, const char* lbl, const char* sc, const char* kw, bool en, std::function<void()> fn)
    {
        commands.push_back(PaletteCommand{ cat, lbl, sc, kw, en, std::move(fn) });
    };

    // --- TOOLS ---
    addCmd("Tool", "Select / Drag Body", "W", "grab pointer cursor interact spring", true, [&]() { state.activeTool = WorkbenchTool::Drag; });
    addCmd("Tool", "Move Transform Tool", "G", "translate position drag gizmo", true, [&]() { state.activeTool = WorkbenchTool::Move; });
    addCmd("Tool", "Rotate Transform Tool", "R", "tilt angle spin gizmo", true, [&]() { state.activeTool = WorkbenchTool::Rotate; });
    addCmd("Tool", "Scale / Resize Tool", "S", "size grow shrink gizmo", true, [&]() { state.activeTool = WorkbenchTool::Scale; });
    addCmd("Tool", "Sketch Terrain Chain", "P", "draw ground slope ramp bowl freehand", true, [&]() { state.activeTool = WorkbenchTool::SketchTerrain; });
    addCmd("Tool", "Slicer Blade (Cut Shapes & Joints)", "/", "cut split sever rope spring polygon", true, [&]() { state.activeTool = WorkbenchTool::Slice; });
    addCmd("Tool", "Pour SPH Fluid / Sand", "U", "water oil lava sand particles liquid chemistry", true, [&]() { state.activeTool = WorkbenchTool::PourFluid; });
    addCmd("Tool", "Slingshot Launch Tool", "", "fire throw shoot velocity impulse", true, [&]() { state.activeTool = WorkbenchTool::Launch; });
    addCmd("Tool", "Measure Distance / Ray Tool", "", "ruler probe length angle", true, [&]() { state.activeTool = WorkbenchTool::Measure; });
    addCmd("Tool", "Radial Blast Tool", "", "explosion shockwave push boom", true, [&]() { state.activeTool = WorkbenchTool::Blast; });
    addCmd("Tool", "Vortex Swirl Field Tool", "", "spin tornado force field", true, [&]() { state.activeTool = WorkbenchTool::Vortex; });
    addCmd("Tool", "Repel Force Field Tool", "", "push away force field", true, [&]() { state.activeTool = WorkbenchTool::Repel; });
    addCmd("Tool", "Build Joint Tool", "", "spring weld revolute pulley gear wheel prismatic rope", true, [&]() {
        state.activeTool = WorkbenchTool::BuildJoint;
        state.activeTab = StudioTab::Joints;
        state.jointsSubMode = JointsSubMode::Constraints;
    });
    addCmd("Tool", "Inspect / Pick Tool", "", "select properties body info", true, [&]() {
        state.activeTool = WorkbenchTool::Inspect;
        state.activeTab = StudioTab::Inspect;
    });
    addCmd("Tool", "Spawn Shape Tool", "", "create ball box polygon capsule click", true, [&]() {
        state.activeTool = WorkbenchTool::Spawn;
        state.activeTab = StudioTab::Create;
    });

    // --- PRESETS & SHOWCASE LABS ---
    addCmd("Preset", "Blank Sandbox", "0", "empty clear new arena", true, [&]() { actions.requestedSceneIndex = 0; });
    addCmd("Preset", "Mixed Sandbox", "F1", "shapes demo starter", true, [&]() { actions.requestedSceneIndex = 1; });
    addCmd("Preset", "High-Speed CCD Lab", "F2", "bullet tunneling fast collision", true, [&]() { actions.requestedSceneIndex = 2; });
    addCmd("Preset", "Pyramid Stacking Lab", "F3", "tower stability boxes blocks", true, [&]() { actions.requestedSceneIndex = 3; });
    addCmd("Preset", "Joints Showcase", "F4", "pulley gear wheel spring weld prismatic", true, [&]() { actions.requestedSceneIndex = 4; });
    addCmd("Preset", "Compound & Soft Bodies Lab", "F5", "cloth ring rope softbody", true, [&]() { actions.requestedSceneIndex = 5; });
    addCmd("Preset", "Fluid & Rocket Lab", "F6", "buoyancy thruster water wind", true, [&]() { actions.requestedSceneIndex = 6; });
    addCmd("Preset", "Orbital Rocket Lab", "F7", "space orbit planet gravity staging", true, [&]() { actions.requestedSceneIndex = 7; });
    addCmd("Preset", "Fluid & Chemistry Lab", "Ctrl+8", "oil water lava sand fire steam reaction", true, [&]() { actions.requestedSceneIndex = 8; });
    addCmd("Preset", "Portals & Electromagnetism Lab", "Ctrl+9", "coulomb lorentz magnetic charge time dilation", true, [&]() { actions.requestedSceneIndex = 9; });
    addCmd("Preset", "Robotics & Ragdoll Arena", "Ctrl+0", "ik arm rover ragdoll play mode jump trigger", true, [&]() { actions.requestedSceneIndex = 10; });

    // --- CREATE / SPAWN ---
    addCmd("Create", "Spawn Circle", "1", "ball sphere disc round", true, [&]() { actions.quickSpawnShape = 0; });
    addCmd("Create", "Spawn Box (OBB)", "2", "cube rectangle block square", true, [&]() { actions.quickSpawnShape = 1; });
    addCmd("Create", "Spawn Regular Polygon", "3", "pentagon hexagon triangle shape", true, [&]() { actions.quickSpawnShape = 2; });
    addCmd("Create", "Spawn Capsule", "4", "pill stadium rounded", true, [&]() { actions.quickSpawnShape = 3; });
    addCmd("Create", "Spawn Compound L-Shape", "5", "composite multi fixture", true, [&]() { actions.quickSpawnShape = 4; });
    addCmd("Create", "Spawn Static Platform", "", "floor wall ledge shelf", true, [&]() { actions.quickSpawnShape = 5; });
    addCmd("Create", "Place Soft Ring", "", "softbody squishy bubble", true, [&]() { state.pendingPrefab = PrefabPlacementType::SoftRing; });
    addCmd("Create", "Place Cloth Sheet", "", "fabric net hammock curtain", true, [&]() { state.pendingPrefab = PrefabPlacementType::ClothSheet; });
    addCmd("Create", "Place Hanging Rope", "", "chain string pendulum cable", true, [&]() { state.pendingPrefab = PrefabPlacementType::Rope; });
    addCmd("Create", "Place Crate Tower", "", "stack boxes pyramid demolition", true, [&]() { state.pendingPrefab = PrefabPlacementType::CrateTower; });
    addCmd("Create", "Place Terrain Bowl", "", "basin dish cup container fluid", true, [&]() { state.pendingPrefab = PrefabPlacementType::TerrainBowl; });
    addCmd("Create", "Place Conveyor Belt", "", "moving belt factory surface", true, [&]() { state.pendingPrefab = PrefabPlacementType::ConveyorBelt; });
    addCmd("Create", "Place One-Way Platform", "", "jump through ledge", true, [&]() { state.pendingPrefab = PrefabPlacementType::OneWayPlatform; });
    addCmd("Create", "Add Buoyancy Water Pool", "", "volume swim float drag", true, [&]() { actions.spawnWaterPool = true; });
    addCmd("Create", "Add Wind Tunnel Volume", "", "air push gust blow", true, [&]() { actions.spawnWindTunnel = true; });
    addCmd("Create", "Emit SPH Fluid / Sand Pool", "", "particles water oil lava sand pour", true, [&]() { actions.emitSPHPool = true; });
    addCmd("Create", "Spawn Explosive Fuel Barrel", "", "bomb tnt fire blast chain reaction", true, [&]() { actions.spawnExplosiveBarrel = true; });
    addCmd("Create", "Spawn Magnetic Field (+B)", "", "lorentz out of page charge em", true, [&]() { actions.spawnMagneticFieldPos = true; });
    addCmd("Create", "Spawn Magnetic Field (-B)", "", "lorentz into page charge em", true, [&]() { actions.spawnMagneticFieldNeg = true; });
    addCmd("Create", "Spawn Portal Pair", "", "teleport warp cyan orange gate", true, [&]() { actions.spawnPortalPair = true; });
    addCmd("Create", "Spawn Slow-Mo Time Zone (0.25x)", "", "time dilation slow motion", true, [&]() { actions.spawnSlowMoZone = true; });
    addCmd("Create", "Spawn Fast-Fwd Time Zone (2.0x)", "", "time dilation speed up", true, [&]() { actions.spawnFastFwdZone = true; });
    addCmd("Create", "Spawn Ragdoll (11-Part)", "", "human character articulated doll", true, [&]() { actions.spawnRagdollTemplate = true; });
    addCmd("Create", "Spawn Suspension Rover", "", "car vehicle wheel buggy drive", true, [&]() { actions.spawnRoverTemplate = true; });
    addCmd("Create", "Spawn Robotic Arm (2-Bone IK)", "", "ik robot manipulator crane", true, [&]() { actions.spawnRobotArmTemplate = true; });
    addCmd("Create", "Spawn Multi-Stage Rocket", "", "thruster decoupler launch orbit space", true, [&]() { actions.spawnRocketTemplate = true; });

    // --- FILE & WORKSPACE ---
    addCmd("File", "New Blank Workspace Tab", "Ctrl+N", "scene tab fresh", true, [&]() { actions.newBlankWorkspaceTab = true; });
    addCmd("File", "Open Scene (.json)...", "Ctrl+O", "load import file", true, [&]() { actions.loadSceneFile = true; });
    addCmd("File", "Save Scene", "Ctrl+S", "write json file", true, [&]() { actions.saveSceneFile = true; });
    addCmd("File", "Save Scene As...", "Ctrl+Shift+S", "export json copy", true, [&]() { actions.saveSceneAsFile = true; });
    addCmd("File", "Capture Snapshot", "F9", "save state checkpoint rewind", true, [&]() { actions.captureSnapshot = true; });
    addCmd("File", "Rewind Snapshot", "F10", "restore checkpoint", state.hasSnapshot, [&]() { actions.restoreSnapshot = true; });
    addCmd("File", "Toggle Replay Recording", "F8", "record scrub video timeline", true, [&]() { actions.toggleRecord = true; });
    addCmd("File", "Export Telemetry CSV", "", "data log spreadsheet orbit speed", true, [&]() { actions.exportCSV = true; });
    addCmd("File", "Save Viewport Screenshot (.bmp)", "F12", "capture image photo png bmp export", true, [&]() { actions.captureScreenshot = true; });
    addCmd("File", "Export Replay Frame Strip (.bmp)", "", "contact sheet gif video frames strip export", state.replayFrameCount > 1, [&]() { actions.exportReplayStrip = true; });
    addCmd("File", "Reset Current Preset", "Shift+R", "reload restart", true, [&]() { actions.resetScene = true; });
    addCmd("File", "Clear Arena", "", "empty wipe remove all", true, [&]() { actions.clearScene = true; });
    addCmd("File", "Quit Studio", "Alt+F4", "exit close app", true, [&]() { actions.quitApplication = true; });

    // --- EDIT & SELECTION ---
    addCmd("Edit", "Undo", "Ctrl+Z", "revert step back", state.canUndo, [&]() { actions.undo = true; });
    addCmd("Edit", "Redo", "Ctrl+Y", "repeat step forward", state.canRedo, [&]() { actions.redo = true; });
    addCmd("Edit", "Copy Selected", "Ctrl+C", "clipboard", hasSelection, [&]() { actions.copySelected = true; });
    addCmd("Edit", "Paste at Cursor", "Ctrl+V", "clipboard insert", state.hasClipboard, [&]() { actions.pasteClipboard = true; });
    addCmd("Edit", "Duplicate Selected", "Shift+D", "clone copy", hasSelection, [&]() { actions.duplicateSelectedBody = true; });
    addCmd("Edit", "Delete Selected", "Del / X", "remove trash", hasSelection, [&]() { actions.deleteSelectedAny = true; });
    addCmd("Select", "Select Latest Body", "", "pick newest last", true, [&]() { actions.selectLatestBody = true; });
    addCmd("Select", "Select Next Body", "", "cycle focus", true, [&]() { actions.selectNextBody = true; });
    addCmd("Select", "Deselect All", "", "clear selection", hasSelection, [&]() { actions.deselectAll = true; });
    addCmd("Select", "Wake All Bodies", "", "activate sleep", true, [&]() { actions.wakeAllBodies = true; });

    // --- OBJECT ACTIONS ---
    addCmd("Object", "Zero Velocity", "", "stop freeze halt", hasSelection, [&]() { actions.zeroSelectedVelocity = true; });
    addCmd("Object", "Impulse Up (+10 m/s)", "", "jump launch boost kick", hasSelection, [&]() { actions.nudgeSelectedUp = true; });
    addCmd("Object", "Toggle Wake / Sleep", "", "sleep freeze", hasSelection, [&]() { actions.toggleSelectedSleep = true; });
    addCmd("Object", "Rotate -15 Degrees", "Shift+Q", "tilt angle left", hasSelection, [&]() { actions.nudgeSelectedRotateDeg = -15.0f; });
    addCmd("Object", "Rotate +15 Degrees", "Shift+E", "tilt angle right", hasSelection, [&]() { actions.nudgeSelectedRotateDeg = 15.0f; });
    addCmd("Object", "Scale Down (0.9x)", "[", "shrink smaller resize", hasSelection, [&]() { actions.nudgeSelectedScaleFactor = 0.90f; });
    addCmd("Object", "Scale Up (1.1x)", "]", "grow bigger resize", hasSelection, [&]() { actions.nudgeSelectedScaleFactor = 1.10f; });
    addCmd("Object", "Toggle Rocket Thruster", "", "engine flame boost prop", hasSelection, [&]() { actions.toggleSelectedThruster = true; });
    addCmd("Object", "Trigger Rocket Stage 1", "", "fire launch booster", true, [&]() { actions.triggerRocketStage = 1; });
    addCmd("Object", "Trigger Rocket Stage 2", "", "separate decouple stage", true, [&]() { actions.triggerRocketStage = 2; });
    addCmd("Object", "Shatter Selected (Voronoi)", "", "break fracture crack explode", hasSelection, [&]() { actions.shatterSelectedBody = true; });
    addCmd("Object", "Ignite Selected Body", "", "fire burn heat temperature", hasSelection, [&]() { actions.igniteSelectedBody = true; });
    addCmd("Object", "Detonate Selected Body", "", "explode blast boom", hasSelection, [&]() { actions.detonateSelectedBody = true; });
    addCmd("Object", "Detach Sticky Bonds", "", "unstick release weld adhesive", true, [&]() { actions.detachSelectedSticky = true; });
    addCmd("Object", "Toggle One-Way Platform", "", "pass through ledge", hasSelection, [&]() { actions.toggleSelectedOneWay = true; });
    addCmd("Object", "Wire Trigger: Space -> Jump", "", "play mode control script", hasSelection, [&]() { actions.wireSpaceJumpSelected = true; });
    addCmd("Object", "Wire Trigger: Space -> Blast", "", "play mode bomb script", hasSelection, [&]() { actions.wireSpaceBlastSelected = true; });
    addCmd("Object", "Wire Trigger: Timer -> Stage 2", "", "auto decouple rocket", true, [&]() { actions.wireTimerStage2 = true; });

    // --- SIMULATION, VIEW & THEME ---
    addCmd("Sim", state.paused ? "Resume Simulation" : "Pause Simulation", "Space", "play stop freeze time", true, [&]() { actions.togglePause = true; });
    addCmd("Sim", "Step One Frame", "Right", "advance tick single", true, [&]() { actions.stepFrame = true; });
    addCmd("Sim", "Toggle Play Mode (WASD/Space Inputs)", "", "game trigger live input", true, [&]() { state.playModeEnabled = !state.playModeEnabled; });
    addCmd("Sim", "Toggle Slow Motion (0.25x / 1.0x)", "", "speed timescale bullet time", true, [&]() { state.timeScale = (state.timeScale < 0.99f) ? 1.0f : 0.25f; });
    addCmd("Sim", "Toggle CCD (Continuous Collision)", "", "tunneling fast swept", true, [&]() { state.ccdEnabled = !state.ccdEnabled; actions.solverConfigChanged = true; });
    addCmd("Sim", "Toggle Robotic Arm IK Cursor Follow", "", "inverse kinematics track mouse", true, [&]() { state.armIKFollowCursor = !state.armIKFollowCursor; });
    addCmd("View", state.lightMode ? "Switch to Dark Mode Theme" : "Switch to Light Mode Theme", "", "theme bright dark palette colors", true, [&]() {
        state.lightMode = !state.lightMode;
        lightTheme = state.lightMode;
    });
    addCmd("View", "Accent Theme: Studio Blue", "", "color palette theme blue settings", true, [&]() { state.accentColorIndex = 0; accentIndex = 0; });
    addCmd("View", "Accent Theme: Amber Gold", "", "color palette theme orange amber gold settings", true, [&]() { state.accentColorIndex = 1; accentIndex = 1; });
    addCmd("View", "Accent Theme: Emerald Teal", "", "color palette theme green teal cyan settings", true, [&]() { state.accentColorIndex = 2; accentIndex = 2; });
    addCmd("View", "Accent Theme: Crimson Rose", "", "color palette theme red pink rose settings", true, [&]() { state.accentColorIndex = 3; accentIndex = 3; });
    addCmd("View", "Accent Theme: Violet Slate", "", "color palette theme purple violet settings", true, [&]() { state.accentColorIndex = 4; accentIndex = 4; });
    addCmd("View", "Heatmap: Off", "", "normal material colors reset overlay", true, [&]() { state.heatmapMode = 0; });
    addCmd("View", "Heatmap: Speed (m/s)", "", "velocity fast slow color overlay", true, [&]() { state.heatmapMode = 1; });
    addCmd("View", "Heatmap: Temperature (C)", "", "thermal heat fire lava color overlay", true, [&]() { state.heatmapMode = 2; });
    addCmd("View", "Heatmap: Kinetic Energy (J)", "", "energy joules mass velocity overlay", true, [&]() { state.heatmapMode = 3; });
    addCmd("View", "Heatmap: Sleep / Motion State", "", "sleeping awake static kinematic overlay", true, [&]() { state.heatmapMode = 4; });
    addCmd("View", state.audioEnabled ? "Mute Audio (OFF)" : "Enable Audio (ON)", "", "sound sfx volume mute unmute", true, [&]() { state.audioEnabled = !state.audioEnabled; actions.audioSettingsChanged = true; });
    addCmd("View", state.showSoundRipples ? "Hide Sound-Wave Ripples" : "Show Sound-Wave Ripples", "", "acoustic waves rings visual sound", true, [&]() { state.showSoundRipples = !state.showSoundRipples; });
    addCmd("View", "Preview Sound: Impact", "", "audio test sfx collision", true, [&]() { actions.previewSoundEvent = 0; });
    addCmd("View", "Preview Sound: Blast", "", "audio test sfx explosion boom", true, [&]() { actions.previewSoundEvent = 1; });
    addCmd("View", "Preview Sound: Shatter", "", "audio test sfx glass fracture", true, [&]() { actions.previewSoundEvent = 2; });
    addCmd("View", "Preview Sound: Slice/Snap", "", "audio test sfx blade cut rope", true, [&]() { actions.previewSoundEvent = 3; });
    addCmd("View", "Preview Sound: Thruster", "", "audio test sfx rocket engine", true, [&]() { actions.previewSoundEvent = 4; });
    addCmd("View", "Preview Sound: Steam/Splash", "", "audio test sfx water lava hiss", true, [&]() { actions.previewSoundEvent = 5; });
    addCmd("View", "Preview Sound: Portal", "", "audio test sfx warp teleport", true, [&]() { actions.previewSoundEvent = 6; });
    addCmd("View", "Preview Sound: Trigger", "", "audio test sfx beep wire", true, [&]() { actions.previewSoundEvent = 7; });
    addCmd("View", "Toggle Fullscreen", "F11", "window maximize expand", true, [&]() { actions.toggleFullscreen = true; });
    addCmd("View", "Toggle Left Tool Dock", "T", "sidebar panel hide show", true, [&]() { state.leftToolbarCollapsed = !state.leftToolbarCollapsed; leftToolbarCollapsed = state.leftToolbarCollapsed; });
    addCmd("View", "Toggle Right Outliner & Props", "N", "inspector panel hide show", true, [&]() { state.sidebarCollapsed = !state.sidebarCollapsed; sidebarCollapsed = state.sidebarCollapsed; });
    addCmd("View", "Toggle Expand Scene Outliner", "", "tree height collection", true, [&]() { state.outlinerExpanded = !state.outlinerExpanded; });
    addCmd("View", "Toggle Engineering Grid", "", "lines background", true, [&]() { state.showGrid = !state.showGrid; });
    addCmd("View", "Toggle Snap to Grid (0.5m/15d)", "Alt+G", "align magnet", true, [&]() { state.snapToGrid = !state.snapToGrid; });
    addCmd("View", "Toggle Contact Points & Normals", "K", "manifold debug collision", true, [&]() { state.drawContacts = !state.drawContacts; });
    addCmd("View", "Toggle Broad-Phase AABBs", "B", "bounding box bvh tree", true, [&]() { state.drawBroadPhaseAABBs = !state.drawBroadPhaseAABBs; });
    addCmd("View", "Toggle Velocity Vectors", "V", "arrows speed debug", true, [&]() { state.drawVelocityVectors = !state.drawVelocityVectors; });
    addCmd("View", "Toggle Center-of-Mass Markers", "C", "com pivot debug", true, [&]() { state.drawCenterMarkers = !state.drawCenterMarkers; });
    addCmd("View", "Toggle Sleeping Body Highlight", "Alt+S", "debug rest", true, [&]() { state.highlightSleepingBodies = !state.highlightSleepingBodies; });
    addCmd("View", "Toggle Cursor Raycast Laser", "L", "beam probe hit normal", true, [&]() { state.raycastLaserEnabled = !state.raycastLaserEnabled; });
    addCmd("View", "Toggle Orbit Prediction Arcs", "", "trajectory path rocket", true, [&]() { state.drawOrbitPredictions = !state.drawOrbitPredictions; });
    addCmd("View", "Frame All Objects", "Home", "camera zoom fit", true, [&]() { actions.frameAll = true; });
    addCmd("View", "Frame Selected Object", ".", "camera focus target", hasSelection, [&]() { actions.frameSelected = true; });
    addCmd("View", "Reset Default Camera", "Shift+Home", "camera center", true, [&]() { actions.resetCamera = true; });

    // --- CLEANUP ---
    addCmd("Clean", "Clear SPH Fluid / Sand Particles", "", "remove water oil lava sand", true, [&]() { actions.clearSPHParticles = true; });
    addCmd("Clean", "Clear Fluid & Wind Volumes", "", "remove pool tunnel", true, [&]() { actions.clearFluids = true; });
    addCmd("Clean", "Clear Magnetic Fields", "", "remove em lorentz", true, [&]() { actions.clearMagneticFields = true; });
    addCmd("Clean", "Clear Portal Pairs", "", "remove warp gates", true, [&]() { actions.clearPortalPairs = true; });
    addCmd("Clean", "Clear Time-Dilation Zones", "", "remove slow fast", true, [&]() { actions.clearTimeZones = true; });
    addCmd("Clean", "Clear Trigger Rules", "", "remove wiring events", true, [&]() { actions.clearTriggerRules = true; });
    addCmd("Clean", "Clear VFX & Motion Trails", "", "remove sparks smoke trails", true, [&]() { actions.clearVFX = true; });

    // --- TABS & MANUAL ---
    addCmd("Panel", "Open Create Tab", "", "spawn shapes prefabs", true, [&]() { state.activeTab = StudioTab::Create; state.sidebarCollapsed = false; sidebarCollapsed = false; });
    addCmd("Panel", "Open Joints & Forces Tab", "", "constraints springs fields", true, [&]() { state.activeTab = StudioTab::Joints; state.sidebarCollapsed = false; sidebarCollapsed = false; });
    addCmd("Panel", "Open World & Settings Tab", "", "gravity solver theme labs", true, [&]() { state.activeTab = StudioTab::World; state.sidebarCollapsed = false; sidebarCollapsed = false; });
    addCmd("Panel", "Open Inspect Tab", "", "properties telemetry graph", true, [&]() { state.activeTab = StudioTab::Inspect; state.sidebarCollapsed = false; sidebarCollapsed = false; });
    addCmd("Panel", "Open Trigger Node Graph (Visual Wiring)", "", "node graph wire bezier event action trigger play mode", true, [&]() {
        triggerGraphOpen = true;
        triggerGraphDragFromRule = -1;
        openMenuIndex = -1;
        showHelpOverlay = false;
    });
    addCmd("Panel", "Open Radial Pie Menu", "Z", "wheel ring cursor quick tool menu", true, [&]() {
        openRadialPieAtCursor();
    });
    addCmd("View", state.showPrefabShelf ? "Hide Prefab Shelf" : "Show Prefab Shelf", "Ctrl+P", "drag drop tray rocket rover ragdoll icons", true, [&]() {
        state.showPrefabShelf = !state.showPrefabShelf;
    });
    addCmd("Help", "Open Controls & Shortcuts", "", "manual guide keys", true, [&]() { showHelpOverlay = true; helpOverlayPage = 0; });
    addCmd("Help", "Open All Engine Features", "", "capabilities list manual", true, [&]() { showHelpOverlay = true; helpOverlayPage = 1; });
    addCmd("Help", "Open Physics Guide", "", "docs explanation equations", true, [&]() { showHelpOverlay = true; helpOverlayPage = 2; });

    auto toLowerStr = [](const std::string& s)
    {
        std::string out = s;
        for (char& ch : out)
        {
            ch = static_cast<char>(std::tolower(static_cast<unsigned char>(ch)));
        }
        return out;
    };

    auto fuzzyScore = [&](const PaletteCommand& cmd, const std::string& qLower) -> int
    {
        if (qLower.empty())
        {
            return 1;
        }
        const std::string lbl = toLowerStr(cmd.label);
        const std::string cat = toLowerStr(cmd.category);
        const std::string kw = toLowerStr(cmd.keywords);
        const std::string sc = toLowerStr(cmd.shortcut);

        const std::size_t posLbl = lbl.find(qLower);
        if (posLbl != std::string::npos)
        {
            int score = 1000 - static_cast<int>(posLbl) * 2;
            if (posLbl == 0 || lbl[posLbl - 1] == ' ' || lbl[posLbl - 1] == '/' || lbl[posLbl - 1] == ':')
            {
                score += 220;
            }
            return score;
        }

        const std::size_t posCat = cat.find(qLower);
        if (posCat != std::string::npos)
        {
            return 600 - static_cast<int>(posCat);
        }

        const std::size_t posSc = sc.find(qLower);
        if (posSc != std::string::npos)
        {
            return 560 - static_cast<int>(posSc);
        }

        const std::size_t posKw = kw.find(qLower);
        if (posKw != std::string::npos)
        {
            return 450 - static_cast<int>(posKw);
        }

        // Case-insensitive subsequence match across "category label keywords"
        const std::string combined = cat + " " + lbl + " " + kw;
        std::size_t qi = 0;
        int score = 0;
        int streak = 0;
        for (std::size_t i = 0; i < combined.size() && qi < qLower.size(); ++i)
        {
            if (combined[i] == qLower[qi])
            {
                ++qi;
                ++streak;
                score += 12 + streak * 8;
                if (i == 0 || combined[i - 1] == ' ' || combined[i - 1] == '/')
                {
                    score += 18;
                }
            }
            else
            {
                streak = 0;
            }
        }
        return (qi == qLower.size()) ? std::max(1, score) : -1;
    };

    struct RankedCommand
    {
        int index;
        int score;
    };
    const std::string qLower = toLowerStr(commandPaletteQuery);
    std::vector<RankedCommand> matches;
    matches.reserve(commands.size());
    for (int i = 0; i < static_cast<int>(commands.size()); ++i)
    {
        const int s = fuzzyScore(commands[static_cast<std::size_t>(i)], qLower);
        if (s > 0)
        {
            matches.push_back(RankedCommand{ i, s });
        }
    }
    if (!qLower.empty())
    {
        std::stable_sort(matches.begin(), matches.end(), [](const RankedCommand& a, const RankedCommand& b)
        {
            return a.score > b.score;
        });
    }

    commandPaletteLastResultCount = static_cast<int>(matches.size());
    if (matches.empty())
    {
        commandPaletteSelectedIndex = 0;
        commandPaletteScrollOffset = 0;
        commandPaletteExecuteRequested = false;
    }
    else
    {
        commandPaletteSelectedIndex = std::clamp(commandPaletteSelectedIndex, 0, static_cast<int>(matches.size()) - 1);
    }

    // Geometry
    const int kRowH = 30;
    const int kVisibleRows = 10;
    const int modalW = std::min(620, windowWidth - 40);
    const int inputH = 42;
    const int footerH = 26;
    const int listH = kVisibleRows * kRowH;
    const int modalH = inputH + listH + footerH;
    const int mx = (windowWidth - modalW) / 2;
    const int my = std::max(44, (windowHeight - modalH) / 4);
    commandPaletteModalRect = SDL_Rect{ mx, my, modalW, modalH };
    commandPaletteListRect = SDL_Rect{ mx + 1, my + inputH, modalW - 2, listH };

    if (!matches.empty())
    {
        if (commandPaletteSelectedIndex < commandPaletteScrollOffset)
        {
            commandPaletteScrollOffset = commandPaletteSelectedIndex;
        }
        else if (commandPaletteSelectedIndex >= commandPaletteScrollOffset + kVisibleRows)
        {
            commandPaletteScrollOffset = commandPaletteSelectedIndex - kVisibleRows + 1;
        }
        const int maxScroll = std::max(0, static_cast<int>(matches.size()) - kVisibleRows);
        commandPaletteScrollOffset = std::clamp(commandPaletteScrollOffset, 0, maxScroll);
    }

    // Execute via Enter before drawing rest of frame
    if (commandPaletteExecuteRequested && !matches.empty())
    {
        commandPaletteExecuteRequested = false;
        const PaletteCommand& chosen = commands[static_cast<std::size_t>(matches[static_cast<std::size_t>(commandPaletteSelectedIndex)].index)];
        if (chosen.enabled)
        {
            auto fn = chosen.run;
            closeCommandPalette();
            fn();
            return;
        }
    }

    // Dim backdrop
    SDL_SetRenderDrawBlendMode(sdl, SDL_BLENDMODE_BLEND);
    const SDL_Rect backdrop{ 0, 0, windowWidth, windowHeight };
    SDL_SetRenderDrawColor(sdl, lightTheme ? 24 : 6, lightTheme ? 32 : 8, lightTheme ? 48 : 12, lightTheme ? 82 : 145);
    SDL_RenderFillRect(sdl, &backdrop);

    // Subtle shadow
    const SDL_Rect shadow{ mx + 5, my + 7, modalW, modalH };
    SDL_SetRenderDrawColor(sdl, lightTheme ? 30 : 0, lightTheme ? 42 : 0, lightTheme ? 62 : 0, lightTheme ? 58 : 140);
    SDL_RenderFillRect(sdl, &shadow);

    // Card background & border
    if (lightTheme) SDL_SetRenderDrawColor(sdl, 248, 250, 253, 255);
    else SDL_SetRenderDrawColor(sdl, 30, 32, 37, 255);
    SDL_RenderFillRect(sdl, &commandPaletteModalRect);
    const SDL_Color cpAcc = accentColor();
    SDL_SetRenderDrawColor(sdl, cpAcc.r, cpAcc.g, cpAcc.b, 255);
    SDL_RenderDrawRect(sdl, &commandPaletteModalRect);

    // Search input row
    const SDL_Rect inputBg{ mx + 1, my + 1, modalW - 2, inputH - 1 };
    if (lightTheme) SDL_SetRenderDrawColor(sdl, 238, 243, 250, 255);
    else SDL_SetRenderDrawColor(sdl, 22, 24, 29, 255);
    SDL_RenderFillRect(sdl, &inputBg);
    if (lightTheme) SDL_SetRenderDrawColor(sdl, 186, 198, 216, 255);
    else SDL_SetRenderDrawColor(sdl, 56, 62, 72, 255);
    SDL_RenderDrawLine(sdl, mx, my + inputH, mx + modalW, my + inputH);

    // Prompt glyph
    textRenderer.drawText(
        mx + 14,
        my + 12,
        ">",
        accentColor(),
        TextStyle::Header
    );

    const bool hasQuery = !commandPaletteQuery.empty();
    const std::string displayText = hasQuery
        ? commandPaletteQuery
        : "Type a command, tool, preset, or feature...";
    const SDL_Color queryCol = hasQuery
        ? (lightTheme ? SDL_Color{ 20, 28, 42, 255 } : SDL_Color{ 240, 244, 250, 255 })
        : (lightTheme ? SDL_Color{ 118, 130, 148, 255 } : SDL_Color{ 126, 134, 148, 255 });
    textRenderer.drawText(mx + 34, my + 12, displayText, queryCol, TextStyle::Header);

    // Blinking caret
    if ((SDL_GetTicks() / 500) % 2 == 0)
    {
        const int caretX = hasQuery
            ? (mx + 34 + textRenderer.measureWidth(commandPaletteQuery, TextStyle::Header) + 2)
            : (mx + 34);
        const SDL_Rect caret{ caretX, my + 11, 2, 19 };
        SDL_SetRenderDrawColor(sdl, cpAcc.r, cpAcc.g, cpAcc.b, 255);
        SDL_RenderFillRect(sdl, &caret);
    }

    // Clear button when query non-empty
    if (hasQuery)
    {
        const SDL_Rect clearRect{ mx + modalW - 56, my + 10, 44, 22 };
        if (drawPillButton(sdl, clearRect, "Clear", false, SDL_Color{ 180, 68, 72, 255 }, true))
        {
            commandPaletteQuery.clear();
            commandPaletteSelectedIndex = 0;
            commandPaletteScrollOffset = 0;
        }
    }

    // Results list
    if (matches.empty())
    {
        textRenderer.drawText(
            mx + 22,
            my + inputH + 20,
            "No matching commands for \"" + commandPaletteQuery + "\"",
            lightTheme ? SDL_Color{ 98, 110, 128, 255 } : SDL_Color{ 152, 158, 168, 255 },
            TextStyle::Body
        );
    }
    else
    {
        int ry = my + inputH + 1;
        const int endIdx = std::min(static_cast<int>(matches.size()), commandPaletteScrollOffset + kVisibleRows);
        for (int mi = commandPaletteScrollOffset; mi < endIdx; ++mi)
        {
            const PaletteCommand& cmd = commands[static_cast<std::size_t>(matches[static_cast<std::size_t>(mi)].index)];
            const SDL_Rect rowRect{ mx + 6, ry + 1, modalW - 14, kRowH - 2 };
            const bool hovered = isInside(rowRect, mouseX, mouseY);
            if (hovered && !mouseJustPressed)
            {
                commandPaletteSelectedIndex = mi;
            }
            const bool selected = (mi == commandPaletteSelectedIndex);

            if (selected)
            {
                SDL_SetRenderDrawColor(sdl, cpAcc.r, cpAcc.g, cpAcc.b, cmd.enabled ? 245 : 120);
                SDL_RenderFillRect(sdl, &rowRect);
            }
            else if (hovered)
            {
                if (lightTheme) SDL_SetRenderDrawColor(sdl, 224, 232, 244, 255);
                else SDL_SetRenderDrawColor(sdl, 44, 48, 56, 255);
                SDL_RenderFillRect(sdl, &rowRect);
            }

            // Category badge
            const SDL_Rect badge{ rowRect.x + 8, rowRect.y + 5, 52, rowRect.h - 10 };
            if (selected)
            {
                SDL_SetRenderDrawColor(sdl, 255, 255, 255, 42);
            }
            else if (lightTheme)
            {
                SDL_SetRenderDrawColor(sdl, 220, 228, 240, 255);
            }
            else
            {
                SDL_SetRenderDrawColor(sdl, 46, 52, 62, 255);
            }
            SDL_RenderFillRect(sdl, &badge);

            const int catW = textRenderer.measureWidth(cmd.category, TextStyle::Small);
            textRenderer.drawText(
                badge.x + (badge.w - catW) / 2,
                badge.y + 2,
                cmd.category,
                selected ? SDL_Color{ 242, 246, 255, 255 } : (lightTheme ? SDL_Color{ 52, 74, 108, 255 } : SDL_Color{ 148, 174, 214, 255 }),
                TextStyle::Small
            );

            // Label
            const SDL_Color lblCol = !cmd.enabled
                ? (selected ? SDL_Color{ 205, 214, 228, 220 } : (lightTheme ? SDL_Color{ 148, 158, 172, 255 } : SDL_Color{ 106, 112, 122, 255 }))
                : (selected ? SDL_Color{ 255, 255, 255, 255 } : (lightTheme ? SDL_Color{ 26, 36, 50, 255 } : SDL_Color{ 226, 232, 240, 255 }));
            textRenderer.drawText(rowRect.x + 70, rowRect.y + 6, cmd.label, lblCol, TextStyle::Body);

            // Shortcut chip
            if (!cmd.shortcut.empty())
            {
                const int scW = textRenderer.measureWidth(cmd.shortcut, TextStyle::Mono) + 12;
                const SDL_Rect scRect{ rowRect.x + rowRect.w - scW - 8, rowRect.y + 4, scW, rowRect.h - 8 };
                if (selected)
                {
                    SDL_SetRenderDrawColor(sdl, 255, 255, 255, 38);
                }
                else if (lightTheme)
                {
                    SDL_SetRenderDrawColor(sdl, 226, 232, 242, 255);
                }
                else
                {
                    SDL_SetRenderDrawColor(sdl, 42, 46, 54, 255);
                }
                SDL_RenderFillRect(sdl, &scRect);
                textRenderer.drawText(
                    scRect.x + 6,
                    scRect.y + 3,
                    cmd.shortcut,
                    selected ? SDL_Color{ 238, 244, 255, 255 } : (lightTheme ? SDL_Color{ 76, 88, 108, 255 } : SDL_Color{ 168, 176, 190, 255 }),
                    TextStyle::Mono
                );
            }

            if (hovered && mouseJustPressed && cmd.enabled)
            {
                auto fn = cmd.run;
                closeCommandPalette();
                fn();
                return;
            }

            ry += kRowH;
        }

        // Scrollbar when results overflow
        if (static_cast<int>(matches.size()) > kVisibleRows)
        {
            const int trackX = mx + modalW - 6;
            const int trackY = my + inputH + 4;
            const int trackH = listH - 8;
            const float ratio = static_cast<float>(kVisibleRows) / static_cast<float>(matches.size());
            const int thumbH = std::max(20, static_cast<int>(ratio * static_cast<float>(trackH)));
            const int maxScroll = static_cast<int>(matches.size()) - kVisibleRows;
            const float norm = (maxScroll > 0)
                ? (static_cast<float>(commandPaletteScrollOffset) / static_cast<float>(maxScroll))
                : 0.0f;
            const int thumbY = trackY + static_cast<int>(norm * static_cast<float>(trackH - thumbH));

            if (lightTheme) SDL_SetRenderDrawColor(sdl, 212, 220, 232, 255);
            else SDL_SetRenderDrawColor(sdl, 42, 46, 52, 255);
            const SDL_Rect sTrack{ trackX, trackY, 3, trackH };
            SDL_RenderFillRect(sdl, &sTrack);

            if (lightTheme) SDL_SetRenderDrawColor(sdl, 128, 144, 166, 255);
            else SDL_SetRenderDrawColor(sdl, 108, 118, 134, 255);
            const SDL_Rect sThumb{ trackX, thumbY, 3, thumbH };
            SDL_RenderFillRect(sdl, &sThumb);
        }
    }

    // Footer bar
    const int fy = my + inputH + listH;
    const SDL_Rect foot{ mx + 1, fy, modalW - 2, footerH - 1 };
    if (lightTheme) SDL_SetRenderDrawColor(sdl, 234, 240, 248, 255);
    else SDL_SetRenderDrawColor(sdl, 22, 24, 29, 255);
    SDL_RenderFillRect(sdl, &foot);
    if (lightTheme) SDL_SetRenderDrawColor(sdl, 192, 202, 218, 255);
    else SDL_SetRenderDrawColor(sdl, 50, 56, 66, 255);
    SDL_RenderDrawLine(sdl, mx, fy, mx + modalW, fy);

    const SDL_Color footCol = lightTheme ? SDL_Color{ 82, 94, 112, 255 } : SDL_Color{ 138, 146, 158, 255 };
    textRenderer.drawText(mx + 12, fy + 6, "Up/Down Navigate   Enter Run   Esc Close   Ctrl+Backspace Clear", footCol, TextStyle::Small);

    const std::string countTag = std::to_string(matches.size()) + " commands";
    const int cw = textRenderer.measureWidth(countTag, TextStyle::Small);
    textRenderer.drawText(mx + modalW - cw - 12, fy + 6, countTag, footCol, TextStyle::Small);

    // Dismiss on outside click
    if (canDismissOnClickOutside &&
        mouseJustPressed &&
        !isInside(commandPaletteModalRect, mouseX, mouseY))
    {
        closeCommandPalette();
    }
}

void EditorUI::renderTriggerGraphModal(
    SDL_Renderer* sdl,
    EditorViewState& state,
    EditorActions& actions,
    RigidBody* selectedBody,
    const std::vector<PhysicsWorld::TriggerRule*>* triggerRules,
    bool canDismissOnClickOutside
)
{
    triggerGraphModalRect = SDL_Rect{ 0, 0, 0, 0 };
    triggerGraphCanvasRect = SDL_Rect{ 0, 0, 0, 0 };
    if (!triggerGraphOpen)
    {
        triggerGraphDragFromRule = -1;
        return;
    }

    auto eventLabel = [](PhysicsWorld::TriggerEventType t) -> const char*
    {
        switch (t)
        {
        case PhysicsWorld::TriggerEventType::SensorEnter: return "Sensor Enter";
        case PhysicsWorld::TriggerEventType::ImpactThreshold: return "Impact Hit";
        case PhysicsWorld::TriggerEventType::TimerInterval: return "Timer";
        case PhysicsWorld::TriggerEventType::KeyPressed: return "Key Press";
        default: return "Event";
        }
    };
    auto eventAccent = [](PhysicsWorld::TriggerEventType t) -> SDL_Color
    {
        switch (t)
        {
        case PhysicsWorld::TriggerEventType::SensorEnter: return SDL_Color{ 42, 178, 128, 255 };
        case PhysicsWorld::TriggerEventType::ImpactThreshold: return SDL_Color{ 226, 146, 38, 255 };
        case PhysicsWorld::TriggerEventType::TimerInterval: return SDL_Color{ 48, 174, 224, 255 };
        case PhysicsWorld::TriggerEventType::KeyPressed: return SDL_Color{ 142, 98, 232, 255 };
        default: return SDL_Color{ 110, 130, 160, 255 };
        }
    };
    auto actionLabel = [](PhysicsWorld::TriggerActionType t) -> const char*
    {
        switch (t)
        {
        case PhysicsWorld::TriggerActionType::FireThruster: return "Fire Thruster";
        case PhysicsWorld::TriggerActionType::TriggerDecoupler: return "Decouple Stage";
        case PhysicsWorld::TriggerActionType::SetMotorSpeed: return "Motor Speed";
        case PhysicsWorld::TriggerActionType::TogglePortal: return "Toggle Portal";
        case PhysicsWorld::TriggerActionType::SpawnImpulse: return "Jump / Impulse";
        case PhysicsWorld::TriggerActionType::DetonateBlast: return "Detonate Blast";
        default: return "Action";
        }
    };
    auto actionAccent = [](PhysicsWorld::TriggerActionType t) -> SDL_Color
    {
        switch (t)
        {
        case PhysicsWorld::TriggerActionType::FireThruster: return SDL_Color{ 238, 118, 42, 255 };
        case PhysicsWorld::TriggerActionType::TriggerDecoupler: return SDL_Color{ 218, 172, 48, 255 };
        case PhysicsWorld::TriggerActionType::SetMotorSpeed: return SDL_Color{ 71, 132, 224, 255 };
        case PhysicsWorld::TriggerActionType::TogglePortal: return SDL_Color{ 52, 186, 214, 255 };
        case PhysicsWorld::TriggerActionType::SpawnImpulse: return SDL_Color{ 46, 184, 122, 255 };
        case PhysicsWorld::TriggerActionType::DetonateBlast: return SDL_Color{ 222, 68, 74, 255 };
        default: return SDL_Color{ 120, 130, 150, 255 };
        }
    };
    auto keyName = [](int keyCode) -> const char*
    {
        static constexpr const char* kNames[10] = { "W", "A", "S", "D", "Space", "Up", "Down", "Left", "Right", "E" };
        return kNames[std::clamp(keyCode, 0, 9)];
    };
    auto shortBodyName = [](const RigidBody* body) -> std::string
    {
        if (body == nullptr)
        {
            return "Any";
        }
        std::ostringstream oss;
        oss << getColliderName(body->getColliderType()) << " #" << (reinterpret_cast<std::uintptr_t>(body) % 97);
        return oss.str();
    };
    auto drawCubicBezier = [&](float x0, float y0, float x1, float y1, SDL_Color col, int thickness, float pulseT, bool showPulse)
    {
        const float dx = std::max(55.0f, std::fabs(x1 - x0) * 0.55f);
        const float cx0 = x0 + dx;
        const float cy0 = y0;
        const float cx1 = x1 - dx;
        const float cy1 = y1;
        auto eval = [&](float t) -> SDL_Point
        {
            const float u = 1.0f - t;
            const float tt = t * t;
            const float uu = u * u;
            const float uuu = uu * u;
            const float ttt = tt * t;
            const float px = uuu * x0 + 3.0f * uu * t * cx0 + 3.0f * u * tt * cx1 + ttt * x1;
            const float py = uuu * y0 + 3.0f * uu * t * cy0 + 3.0f * u * tt * cy1 + ttt * y1;
            return SDL_Point{ static_cast<int>(std::round(px)), static_cast<int>(std::round(py)) };
        };

        SDL_SetRenderDrawBlendMode(sdl, SDL_BLENDMODE_BLEND);
        SDL_SetRenderDrawColor(sdl, col.r, col.g, col.b, col.a);
        constexpr int kSegs = 24;
        SDL_Point prev = eval(0.0f);
        for (int s = 1; s <= kSegs; ++s)
        {
            const SDL_Point cur = eval(static_cast<float>(s) / static_cast<float>(kSegs));
            for (int off = -thickness / 2; off <= thickness / 2; ++off)
            {
                SDL_RenderDrawLine(sdl, prev.x, prev.y + off, cur.x, cur.y + off);
            }
            prev = cur;
        }
        if (showPulse)
        {
            const SDL_Point p = eval(std::clamp(pulseT, 0.0f, 1.0f));
            const int r = (thickness >= 3) ? 6 : 4;
            const SDL_Rect glow{ p.x - r - 2, p.y - r - 2, (r + 2) * 2, (r + 2) * 2 };
            SDL_SetRenderDrawColor(sdl, col.r, col.g, col.b, 95);
            SDL_RenderFillRect(sdl, &glow);
            const SDL_Rect dot{ p.x - r, p.y - r, r * 2, r * 2 };
            SDL_SetRenderDrawColor(sdl, 255, 250, 232, 255);
            SDL_RenderFillRect(sdl, &dot);
        }
    };

    // Modal dimensions
    const int modalW = std::min(880, windowWidth - 36);
    const int modalH = std::min(560, windowHeight - 40);
    const int mx = (windowWidth - modalW) / 2;
    const int my = (windowHeight - modalH) / 2;
    triggerGraphModalRect = SDL_Rect{ mx, my, modalW, modalH };

    // Dim backdrop & drop shadow
    SDL_SetRenderDrawBlendMode(sdl, SDL_BLENDMODE_BLEND);
    const SDL_Rect backdrop{ 0, 0, windowWidth, windowHeight };
    SDL_SetRenderDrawColor(sdl, lightTheme ? 24 : 6, lightTheme ? 32 : 8, lightTheme ? 48 : 12, lightTheme ? 92 : 158);
    SDL_RenderFillRect(sdl, &backdrop);

    const SDL_Rect shadow{ mx + 5, my + 7, modalW, modalH };
    SDL_SetRenderDrawColor(sdl, lightTheme ? 32 : 0, lightTheme ? 44 : 0, lightTheme ? 66 : 0, lightTheme ? 60 : 145);
    SDL_RenderFillRect(sdl, &shadow);

    // Outer frame
    if (lightTheme) SDL_SetRenderDrawColor(sdl, 244, 247, 252, 255);
    else SDL_SetRenderDrawColor(sdl, 28, 30, 35, 255);
    SDL_RenderFillRect(sdl, &triggerGraphModalRect);
    SDL_SetRenderDrawColor(sdl, 118, 92, 212, 255);
    SDL_RenderDrawRect(sdl, &triggerGraphModalRect);

    // Header bar
    const int kHdrH = 38;
    const SDL_Rect hdr{ mx + 1, my + 1, modalW - 2, kHdrH - 1 };
    if (lightTheme) SDL_SetRenderDrawColor(sdl, 228, 234, 244, 255);
    else SDL_SetRenderDrawColor(sdl, 20, 22, 26, 255);
    SDL_RenderFillRect(sdl, &hdr);
    textRenderer.drawText(
        mx + 14,
        my + 11,
        "Trigger Node Graph  —  Visual Event -> Action Wiring",
        lightTheme ? SDL_Color{ 22, 32, 48, 255 } : SDL_Color{ 238, 242, 248, 255 },
        TextStyle::Header
    );

    int hrx = mx + modalW - 10;
    hrx -= 76;
    if (drawPillButton(sdl, SDL_Rect{ hrx, my + 7, 76, 24 }, "Close (Esc)", false, SDL_Color{ 192, 68, 68, 255 }, true))
    {
        triggerGraphOpen = false;
        triggerGraphDragFromRule = -1;
        return;
    }
    hrx -= 8;
    hrx -= 72;
    if (drawPillButton(sdl, SDL_Rect{ hrx, my + 7, 72, 24 }, "Clear All", false, SDL_Color{ 196, 78, 72, 255 }, true))
    {
        actions.clearTriggerRules = true;
    }
    hrx -= 8;
    hrx -= 92;
    if (drawPillButton(sdl, SDL_Rect{ hrx, my + 7, 92, 24 }, state.playModeEnabled ? "Play Mode ON" : "Play Mode OFF", state.playModeEnabled, SDL_Color{ 42, 184, 128, 255 }, true))
    {
        state.playModeEnabled = !state.playModeEnabled;
    }

    // Quick-add preset toolbar
    const int kBarH = 34;
    const int barY = my + kHdrH;
    const SDL_Rect qBar{ mx + 1, barY, modalW - 2, kBarH };
    if (lightTheme) SDL_SetRenderDrawColor(sdl, 236, 241, 248, 255);
    else SDL_SetRenderDrawColor(sdl, 26, 28, 33, 255);
    SDL_RenderFillRect(sdl, &qBar);
    if (lightTheme) SDL_SetRenderDrawColor(sdl, 196, 206, 222, 255);
    else SDL_SetRenderDrawColor(sdl, 50, 54, 64, 255);
    SDL_RenderDrawLine(sdl, mx, barY + kBarH, mx + modalW, barY + kBarH);

    int qx = mx + 12;
    textRenderer.drawText(qx, barY + 10, "Quick Wire:", lightTheme ? SDL_Color{ 70, 82, 102, 255 } : SDL_Color{ 148, 158, 174, 255 }, TextStyle::Small);
    qx += 72;
    struct QuickPreset { const char* label; int id; SDL_Color col; int w; };
    const QuickPreset presets[] = {
        { "+ Key -> Jump",     0, SDL_Color{ 46, 158, 224, 255 },  96 },
        { "+ Sensor -> Blast", 1, SDL_Color{ 42, 178, 128, 255 }, 114 },
        { "+ Impact -> Blast", 2, SDL_Color{ 226, 146, 38, 255 }, 112 },
        { "+ Key -> Thruster", 3, SDL_Color{ 238, 118, 42, 255 }, 114 },
        { "+ Timer -> Stage 2",4, SDL_Color{ 142, 98, 232, 255 }, 122 }
    };
    for (const QuickPreset& qp : presets)
    {
        if (drawPillButton(sdl, SDL_Rect{ qx, barY + 6, qp.w, 22 }, qp.label, false, qp.col, true))
        {
            actions.addTriggerRulePreset = qp.id;
        }
        qx += qp.w + 6;
    }

    // Graph canvas viewport with engineering dot-grid
    const int footerH = 26;
    const int canvasTop = barY + kBarH + 1;
    const int canvasH = modalH - kHdrH - kBarH - footerH - 2;
    triggerGraphCanvasRect = SDL_Rect{ mx + 1, canvasTop, modalW - 2, std::max(40, canvasH) };
    if (lightTheme) SDL_SetRenderDrawColor(sdl, 234, 240, 248, 255);
    else SDL_SetRenderDrawColor(sdl, 19, 21, 26, 255);
    SDL_RenderFillRect(sdl, &triggerGraphCanvasRect);

    SDL_RenderSetClipRect(sdl, &triggerGraphCanvasRect);
    SDL_SetRenderDrawColor(
        sdl,
        lightTheme ? 196 : 44,
        lightTheme ? 206 : 50,
        lightTheme ? 222 : 60,
        255
    );
    for (int gx = triggerGraphCanvasRect.x + 18; gx < triggerGraphCanvasRect.x + triggerGraphCanvasRect.w; gx += 22)
    {
        for (int gy = triggerGraphCanvasRect.y + 18; gy < triggerGraphCanvasRect.y + triggerGraphCanvasRect.h; gy += 22)
        {
            SDL_RenderDrawPoint(sdl, gx, gy);
        }
    }

    // Column headers inside graph
    const int nodeW = std::min(312, (modalW - 180) / 2);
    const int leftNodeX = mx + 28;
    const int rightNodeX = mx + modalW - nodeW - 28;
    textRenderer.drawText(leftNodeX + 4, canvasTop + 8, "EVENT NODES  (Drag right pin to rewire)", lightTheme ? SDL_Color{ 64, 78, 98, 255 } : SDL_Color{ 138, 150, 170, 255 }, TextStyle::Small);
    textRenderer.drawText(rightNodeX + 4, canvasTop + 8, "ACTION NODES  (Actuators)", lightTheme ? SDL_Color{ 64, 78, 98, 255 } : SDL_Color{ 138, 150, 170, 255 }, TextStyle::Small);

    const int ruleCount = (triggerRules != nullptr) ? static_cast<int>(triggerRules->size()) : 0;
    const int kNodeH = 74;
    const int kRowGap = 16;
    const int kStartY = canvasTop + 30;
    triggerGraphContentHeight = 38 + ruleCount * (kNodeH + kRowGap);
    const int maxScroll = std::max(0, triggerGraphContentHeight - triggerGraphCanvasRect.h);
    triggerGraphScrollPx = std::clamp(triggerGraphScrollPx, 0, maxScroll);

    const float animTime = static_cast<float>(SDL_GetTicks()) * 0.001f;
    int hoveredDropTarget = -1;
    int dragStartX = 0;
    int dragStartY = 0;
    SDL_Color dragStartCol{ 118, 168, 255, 255 };

    if (ruleCount == 0)
    {
        const std::string emptyMsg = "No trigger wires yet. Click any Quick Wire button above to add a live node pair!";
        const int ew = textRenderer.measureWidth(emptyMsg, TextStyle::Body);
        textRenderer.drawText(
            mx + (modalW - ew) / 2,
            canvasTop + canvasH / 2 - 12,
            emptyMsg,
            lightTheme ? SDL_Color{ 86, 100, 120, 255 } : SDL_Color{ 146, 156, 172, 255 },
            TextStyle::Body
        );
    }
    else
    {
        // Pass 1: Draw wires beneath node cards (with animated signal pulses)
        for (int i = 0; i < ruleCount; ++i)
        {
            PhysicsWorld::TriggerRule* rule = (*triggerRules)[static_cast<std::size_t>(i)];
            if (rule == nullptr)
            {
                continue;
            }
            const int ny = kStartY + i * (kNodeH + kRowGap) - triggerGraphScrollPx;
            const float x0 = static_cast<float>(leftNodeX + nodeW);
            const float y0 = static_cast<float>(ny + kNodeH / 2);
            const float x1 = static_cast<float>(rightNodeX);
            const float y1 = static_cast<float>(ny + kNodeH / 2);

            const bool firedNow = (rule->flashTimer > 0.0f);
            SDL_Color wireCol = firedNow
                ? SDL_Color{ 255, 224, 96, 255 }
                : (rule->enabled ? eventAccent(rule->eventType) : SDL_Color{ 100, 106, 118, 150 });
            if (!firedNow && rule->enabled)
            {
                wireCol.a = 220;
            }
            const float pulseT = firedNow
                ? (1.0f - std::clamp(rule->flashTimer / 0.35f, 0.0f, 1.0f))
                : std::fmod(animTime * 0.55f + static_cast<float>(i) * 0.27f, 1.0f);
            drawCubicBezier(x0, y0, x1, y1, wireCol, firedNow ? 4 : 2, pulseT, rule->enabled || firedNow);

            // Wire midpoint delete chip
            const int midX = static_cast<int>((x0 + x1) * 0.5f);
            const int midY = static_cast<int>((y0 + y1) * 0.5f);
            const SDL_Rect delMid{ midX - 9, midY - 9, 18, 18 };
            const bool overMid = isInside(triggerGraphCanvasRect, mouseX, mouseY) && isInside(delMid, mouseX, mouseY);
            if (overMid)
            {
                SDL_SetRenderDrawColor(sdl, 208, 62, 68, 245);
                SDL_RenderFillRect(sdl, &delMid);
                textRenderer.drawText(delMid.x + 6, delMid.y + 2, "x", SDL_Color{ 255, 255, 255, 255 }, TextStyle::Small);
                if (mouseJustPressed && triggerGraphDragFromRule < 0)
                {
                    actions.deleteTriggerRuleIndex = i;
                }
            }
            else if (ny + kNodeH >= triggerGraphCanvasRect.y && ny <= triggerGraphCanvasRect.y + triggerGraphCanvasRect.h)
            {
                const SDL_Rect chip{ midX - 4, midY - 4, 8, 8 };
                SDL_SetRenderDrawColor(sdl, wireCol.r, wireCol.g, wireCol.b, 220);
                SDL_RenderFillRect(sdl, &chip);
            }
        }

        // Pass 2: Draw interactive Event & Action nodes
        for (int i = 0; i < ruleCount; ++i)
        {
            PhysicsWorld::TriggerRule* rule = (*triggerRules)[static_cast<std::size_t>(i)];
            if (rule == nullptr)
            {
                continue;
            }
            const int ny = kStartY + i * (kNodeH + kRowGap) - triggerGraphScrollPx;
            if (ny + kNodeH < triggerGraphCanvasRect.y - 10 || ny > triggerGraphCanvasRect.y + triggerGraphCanvasRect.h + 10)
            {
                continue;
            }
            const bool inCanvas = isInside(triggerGraphCanvasRect, mouseX, mouseY);
            const bool firedNow = (rule->flashTimer > 0.0f);
            const SDL_Color evCol = eventAccent(rule->eventType);
            const SDL_Color actCol = actionAccent(rule->actionType);

            // --- EVENT NODE (LEFT) ---
            const SDL_Rect evRect{ leftNodeX, ny, nodeW, kNodeH };
            if (lightTheme) SDL_SetRenderDrawColor(sdl, 248, 250, 254, 255);
            else SDL_SetRenderDrawColor(sdl, 34, 37, 44, 255);
            SDL_RenderFillRect(sdl, &evRect);
            SDL_SetRenderDrawColor(sdl, firedNow ? 255 : (rule->enabled ? evCol.r : 86), firedNow ? 216 : (rule->enabled ? evCol.g : 92), firedNow ? 78 : (rule->enabled ? evCol.b : 102), 255);
            SDL_RenderDrawRect(sdl, &evRect);
            const SDL_Rect evStrip{ evRect.x + 1, evRect.y + 1, evRect.w - 2, 5 };
            SDL_SetRenderDrawColor(sdl, evCol.r, evCol.g, evCol.b, rule->enabled ? 255 : 110);
            SDL_RenderFillRect(sdl, &evStrip);

            // Row 1: Event type cycle | 1-Shot/Loop | ON/OFF
            if (drawPillButton(sdl, SDL_Rect{ evRect.x + 8, evRect.y + 12, 118, 22 }, eventLabel(rule->eventType), true, evCol, true) && inCanvas)
            {
                rule->eventType = static_cast<PhysicsWorld::TriggerEventType>((static_cast<int>(rule->eventType) + 1) % 4);
                rule->timerAccum = 0.0f;
                rule->fired = false;
            }
            if (drawPillButton(sdl, SDL_Rect{ evRect.x + 132, evRect.y + 12, 58, 22 }, rule->oneShot ? "1-Shot" : "Loop", rule->oneShot, SDL_Color{ 148, 108, 224, 255 }, true) && inCanvas)
            {
                rule->oneShot = !rule->oneShot;
                rule->fired = false;
            }
            if (drawPillButton(sdl, SDL_Rect{ evRect.x + nodeW - 58, evRect.y + 12, 46, 22 }, rule->enabled ? "ON" : "OFF", rule->enabled, SDL_Color{ 46, 178, 120, 255 }, true) && inCanvas)
            {
                rule->enabled = !rule->enabled;
            }

            // Row 2: Source body bind button | Parameter stepper / Key selector
            const std::string srcLbl = "Src: " + shortBodyName(rule->sourceBody);
            if (drawPillButton(sdl, SDL_Rect{ evRect.x + 8, evRect.y + 42, 138, 22 }, srcLbl, rule->sourceBody != nullptr, SDL_Color{ 71, 114, 179, 255 }, true) && inCanvas)
            {
                actions.bindTriggerSourceBodyIndex = i;
                actions.bindTriggerClearBody = (selectedBody == nullptr);
            }

            if (rule->eventType == PhysicsWorld::TriggerEventType::KeyPressed)
            {
                const std::string kLbl = std::string("Key: ") + keyName(rule->keyCode);
                if (drawPillButton(sdl, SDL_Rect{ evRect.x + 152, evRect.y + 42, nodeW - 164, 22 }, kLbl, true, SDL_Color{ 142, 98, 232, 255 }, true) && inCanvas)
                {
                    rule->keyCode = (rule->keyCode + 1) % 10;
                }
            }
            else if (rule->eventType == PhysicsWorld::TriggerEventType::TimerInterval ||
                     rule->eventType == PhysicsWorld::TriggerEventType::ImpactThreshold)
            {
                const bool isTimer = (rule->eventType == PhysicsWorld::TriggerEventType::TimerInterval);
                const float step = isTimer ? 0.5f : 1.0f;
                const float minV = isTimer ? 0.2f : 0.5f;
                if (drawPillButton(sdl, SDL_Rect{ evRect.x + 152, evRect.y + 42, 26, 22 }, "-", false, evCol, true) && inCanvas)
                {
                    rule->threshold = std::max(minV, rule->threshold - step);
                }
                const std::string tVal = fmtFloat(rule->threshold, 1) + (isTimer ? "s" : "N");
                const int tw = textRenderer.measureWidth(tVal, TextStyle::Mono);
                textRenderer.drawText(evRect.x + 182 + (nodeW - 224 - tw) / 2, evRect.y + 46, tVal, lightTheme ? SDL_Color{ 30, 42, 58, 255 } : SDL_Color{ 224, 232, 242, 255 }, TextStyle::Mono);
                if (drawPillButton(sdl, SDL_Rect{ evRect.x + nodeW - 38, evRect.y + 42, 26, 22 }, "+", false, evCol, true) && inCanvas)
                {
                    rule->threshold = std::min(60.0f, rule->threshold + step);
                }
            }
            else
            {
                textRenderer.drawText(evRect.x + 156, evRect.y + 46, "On overlap", lightTheme ? SDL_Color{ 76, 92, 112, 255 } : SDL_Color{ 158, 174, 194, 255 }, TextStyle::Small);
            }

            // Event Output Pin (right edge)
            const SDL_Rect outPin{ evRect.x + nodeW - 7, evRect.y + kNodeH / 2 - 7, 14, 14 };
            const bool overOutPin = inCanvas && isInside(outPin, mouseX, mouseY);
            SDL_SetRenderDrawColor(sdl, overOutPin ? 255 : evCol.r, overOutPin ? 236 : evCol.g, overOutPin ? 140 : evCol.b, 255);
            SDL_RenderFillRect(sdl, &outPin);
            SDL_SetRenderDrawColor(sdl, 255, 255, 255, 235);
            SDL_RenderDrawRect(sdl, &outPin);
            if (overOutPin && mouseJustPressed)
            {
                triggerGraphDragFromRule = i;
            }
            if (triggerGraphDragFromRule == i)
            {
                dragStartX = outPin.x + outPin.w / 2;
                dragStartY = outPin.y + outPin.h / 2;
                dragStartCol = evCol;
            }

            // --- ACTION NODE (RIGHT) ---
            const SDL_Rect actRect{ rightNodeX, ny, nodeW, kNodeH };
            if (lightTheme) SDL_SetRenderDrawColor(sdl, 248, 250, 254, 255);
            else SDL_SetRenderDrawColor(sdl, 34, 37, 44, 255);
            SDL_RenderFillRect(sdl, &actRect);
            SDL_SetRenderDrawColor(sdl, firedNow ? 255 : (rule->enabled ? actCol.r : 86), firedNow ? 216 : (rule->enabled ? actCol.g : 92), firedNow ? 78 : (rule->enabled ? actCol.b : 102), 255);
            SDL_RenderDrawRect(sdl, &actRect);
            const SDL_Rect actStrip{ actRect.x + 1, actRect.y + 1, actRect.w - 2, 5 };
            SDL_SetRenderDrawColor(sdl, actCol.r, actCol.g, actCol.b, rule->enabled ? 255 : 110);
            SDL_RenderFillRect(sdl, &actStrip);

            // Action Input Pin (left edge)
            const SDL_Rect inPin{ actRect.x - 7, actRect.y + kNodeH / 2 - 7, 14, 14 };
            const bool overInPin = inCanvas && (isInside(inPin, mouseX, mouseY) || (triggerGraphDragFromRule >= 0 && isInside(actRect, mouseX, mouseY)));
            if (triggerGraphDragFromRule >= 0 && triggerGraphDragFromRule != i && overInPin)
            {
                hoveredDropTarget = i;
            }
            const bool dropHighlight = (triggerGraphDragFromRule >= 0 && triggerGraphDragFromRule != i && overInPin);
            SDL_SetRenderDrawColor(sdl, dropHighlight ? 255 : actCol.r, dropHighlight ? 236 : actCol.g, dropHighlight ? 120 : actCol.b, 255);
            SDL_RenderFillRect(sdl, &inPin);
            SDL_SetRenderDrawColor(sdl, 255, 255, 255, 235);
            SDL_RenderDrawRect(sdl, &inPin);

            // Row 1: Action type cycle | Reset (if one-shot fired) | Delete
            if (drawPillButton(sdl, SDL_Rect{ actRect.x + 12, actRect.y + 12, 134, 22 }, actionLabel(rule->actionType), true, actCol, true) && inCanvas)
            {
                rule->actionType = static_cast<PhysicsWorld::TriggerActionType>((static_cast<int>(rule->actionType) + 1) % 6);
                rule->fired = false;
            }
            if (rule->oneShot && rule->fired)
            {
                if (drawPillButton(sdl, SDL_Rect{ actRect.x + 152, actRect.y + 12, 54, 22 }, "Reset", true, SDL_Color{ 218, 152, 42, 255 }, true) && inCanvas)
                {
                    rule->fired = false;
                    rule->timerAccum = 0.0f;
                }
            }
            if (drawPillButton(sdl, SDL_Rect{ actRect.x + nodeW - 34, actRect.y + 12, 26, 22 }, "x", false, SDL_Color{ 198, 66, 72, 255 }, true) && inCanvas)
            {
                actions.deleteTriggerRuleIndex = i;
            }

            // Row 2: Target body bind button | Action value stepper
            const std::string dstLbl = "Dst: " + shortBodyName(rule->targetBody);
            if (drawPillButton(sdl, SDL_Rect{ actRect.x + 12, actRect.y + 42, 138, 22 }, dstLbl, rule->targetBody != nullptr, SDL_Color{ 71, 114, 179, 255 }, true) && inCanvas)
            {
                actions.bindTriggerTargetBodyIndex = i;
                actions.bindTriggerClearBody = (selectedBody == nullptr);
            }
            const bool isStage = (rule->actionType == PhysicsWorld::TriggerActionType::TriggerDecoupler);
            const float aStep = isStage ? 1.0f : 2.0f;
            if (drawPillButton(sdl, SDL_Rect{ actRect.x + 156, actRect.y + 42, 26, 22 }, "-", false, actCol, true) && inCanvas)
            {
                rule->actionValue = isStage ? std::max(1.0f, rule->actionValue - aStep) : std::max(-80.0f, rule->actionValue - aStep);
            }
            const std::string aVal = isStage
                ? ("Stg " + std::to_string(std::clamp(static_cast<int>(std::round(rule->actionValue)), 1, 4)))
                : fmtFloat(rule->actionValue, 0);
            const int aw = textRenderer.measureWidth(aVal, TextStyle::Mono);
            textRenderer.drawText(actRect.x + 184 + (nodeW - 224 - aw) / 2, actRect.y + 46, aVal, lightTheme ? SDL_Color{ 30, 42, 58, 255 } : SDL_Color{ 224, 232, 242, 255 }, TextStyle::Mono);
            if (drawPillButton(sdl, SDL_Rect{ actRect.x + nodeW - 36, actRect.y + 42, 26, 22 }, "+", false, actCol, true) && inCanvas)
            {
                rule->actionValue = isStage ? std::min(4.0f, rule->actionValue + aStep) : std::min(120.0f, rule->actionValue + aStep);
            }
        }
    }

    // Active drag-to-rewire live preview wire
    if (triggerGraphDragFromRule >= 0)
    {
        if (mouseDown)
        {
            drawCubicBezier(
                static_cast<float>(dragStartX),
                static_cast<float>(dragStartY),
                static_cast<float>(mouseX),
                static_cast<float>(mouseY),
                SDL_Color{ 255, 224, 102, 245 },
                3,
                std::fmod(animTime * 1.4f, 1.0f),
                true
            );
        }
        else
        {
            if (hoveredDropTarget >= 0 && hoveredDropTarget != triggerGraphDragFromRule)
            {
                actions.rewireTriggerSourceIndex = triggerGraphDragFromRule;
                actions.rewireTriggerTargetIndex = hoveredDropTarget;
            }
            triggerGraphDragFromRule = -1;
        }
    }

    // Scrollbar when graph overflows
    if (maxScroll > 0 && triggerGraphCanvasRect.h > 20)
    {
        const int trackX = mx + modalW - 8;
        const int trackY = canvasTop + 4;
        const int trackH = canvasH - 8;
        const float ratio = static_cast<float>(triggerGraphCanvasRect.h) / static_cast<float>(triggerGraphContentHeight);
        const int thumbH = std::max(22, static_cast<int>(ratio * static_cast<float>(trackH)));
        const float norm = static_cast<float>(triggerGraphScrollPx) / static_cast<float>(maxScroll);
        const int thumbY = trackY + static_cast<int>(norm * static_cast<float>(trackH - thumbH));

        if (lightTheme) SDL_SetRenderDrawColor(sdl, 206, 216, 230, 255);
        else SDL_SetRenderDrawColor(sdl, 42, 46, 54, 255);
        const SDL_Rect sTrack{ trackX, trackY, 4, trackH };
        SDL_RenderFillRect(sdl, &sTrack);

        SDL_SetRenderDrawColor(sdl, 118, 92, 212, 220);
        const SDL_Rect sThumb{ trackX, thumbY, 4, thumbH };
        SDL_RenderFillRect(sdl, &sThumb);
    }

    SDL_RenderSetClipRect(sdl, nullptr);

    // Footer bar
    const int fy = my + modalH - footerH;
    const SDL_Rect foot{ mx + 1, fy, modalW - 2, footerH - 1 };
    if (lightTheme) SDL_SetRenderDrawColor(sdl, 228, 234, 244, 255);
    else SDL_SetRenderDrawColor(sdl, 20, 22, 26, 255);
    SDL_RenderFillRect(sdl, &foot);
    if (lightTheme) SDL_SetRenderDrawColor(sdl, 192, 202, 218, 255);
    else SDL_SetRenderDrawColor(sdl, 50, 56, 66, 255);
    SDL_RenderDrawLine(sdl, mx, fy, mx + modalW, fy);

    const std::string footLeft = (selectedBody != nullptr)
        ? ("Selected Body: " + shortBodyName(selectedBody) + "  —  click Src/Dst chips to bind, or drag right pin -> left pin to swap wires")
        : "Tip: Select a body in the viewport to bind Src/Dst chips. Drag any right pin -> another left pin to rewire.";
    textRenderer.drawText(mx + 12, fy + 6, footLeft, lightTheme ? SDL_Color{ 64, 78, 98, 255 } : SDL_Color{ 148, 158, 174, 255 }, TextStyle::Small);

    const std::string ruleTag = std::to_string(ruleCount) + " wires";
    const int rw = textRenderer.measureWidth(ruleTag, TextStyle::Small);
    textRenderer.drawText(mx + modalW - rw - 12, fy + 6, ruleTag, lightTheme ? SDL_Color{ 64, 78, 98, 255 } : SDL_Color{ 148, 158, 174, 255 }, TextStyle::Small);

    // Dismiss on outside click
    if (canDismissOnClickOutside &&
        mouseJustPressed &&
        triggerGraphDragFromRule < 0 &&
        !isInside(triggerGraphModalRect, mouseX, mouseY))
    {
        triggerGraphOpen = false;
    }
}

void EditorUI::renderRadialPieMenu(
    SDL_Renderer* sdl,
    EditorViewState& state,
    EditorActions& actions,
    bool canDismissOnClickOutside
)
{
    if (!radialPieOpen)
    {
        return;
    }

    struct PieSlice
    {
        const char* label;
        const char* key;
        WorkbenchTool tool;
        SDL_Color accent;
    };
    // 8 clockwise slices starting at North (12 o'clock)
    const PieSlice slices[8] = {
        { "Drag",    "W", WorkbenchTool::Drag,          SDL_Color{ 71, 114, 179, 255 } },
        { "Move",    "G", WorkbenchTool::Move,          SDL_Color{ 46, 152, 224, 255 } },
        { "Rotate",  "R", WorkbenchTool::Rotate,        SDL_Color{ 142, 98, 232, 255 } },
        { "Scale",   "S", WorkbenchTool::Scale,         SDL_Color{ 42, 178, 162, 255 } },
        { "Fluid",   "U", WorkbenchTool::PourFluid,     SDL_Color{ 38, 186, 228, 255 } },
        { "Slice",   "/", WorkbenchTool::Slice,         SDL_Color{ 222, 68, 74, 255 } },
        { "Terrain", "P", WorkbenchTool::SketchTerrain, SDL_Color{ 48, 168, 112, 255 } },
        { "Spawn",   "+", WorkbenchTool::Spawn,         SDL_Color{ 226, 146, 38, 255 } }
    };

    constexpr float kPi = 3.14159265f;
    constexpr float kSliceAngle = (2.0f * kPi) / 8.0f;
    constexpr float kInnerR = 32.0f;
    constexpr float kOuterR = 104.0f;
    constexpr float kHoverOuterR = 116.0f;

    const float dx = static_cast<float>(mouseX - radialPieCenterX);
    const float dy = static_cast<float>(mouseY - radialPieCenterY);
    const float dist = std::sqrt(dx * dx + dy * dy);

    int hoveredSlice = -1;
    if (dist >= kInnerR - 4.0f && dist <= kHoverOuterR + 48.0f)
    {
        // Angle clockwise from straight up (-PI/2)
        float ang = std::atan2(dy, dx) + (kPi * 0.5f) + (kSliceAngle * 0.5f);
        while (ang < 0.0f) ang += 2.0f * kPi;
        while (ang >= 2.0f * kPi) ang -= 2.0f * kPi;
        hoveredSlice = std::clamp(static_cast<int>(ang / kSliceAngle), 0, 7);
    }
    radialPieHoveredSlice = hoveredSlice;

    auto applySlice = [&](int idx)
    {
        if (idx >= 0 && idx < 8)
        {
            state.activeTool = slices[idx].tool;
            if (slices[idx].tool == WorkbenchTool::Spawn)
            {
                state.activeTab = StudioTab::Create;
            }
        }
    };

    if (radialPieExecuteRequested)
    {
        const int target = radialPieHoveredSlice;
        closeRadialPie();
        applySlice(target);
        return;
    }

    auto drawWedge = [&](float rIn, float rOut, float aStart, float aEnd, SDL_Color fill)
    {
        constexpr int kArcSegs = 12;
        std::vector<SDL_Vertex> verts;
        std::vector<int> indices;
        verts.reserve((kArcSegs + 1) * 2);
        indices.reserve(kArcSegs * 6);
        for (int s = 0; s <= kArcSegs; ++s)
        {
            const float t = static_cast<float>(s) / static_cast<float>(kArcSegs);
            const float a = aStart + (aEnd - aStart) * t;
            const float ca = std::cos(a);
            const float sa = std::sin(a);
            SDL_Vertex vIn{};
            vIn.position.x = static_cast<float>(radialPieCenterX) + ca * rIn;
            vIn.position.y = static_cast<float>(radialPieCenterY) + sa * rIn;
            vIn.color = fill;
            verts.push_back(vIn);

            SDL_Vertex vOut{};
            vOut.position.x = static_cast<float>(radialPieCenterX) + ca * rOut;
            vOut.position.y = static_cast<float>(radialPieCenterY) + sa * rOut;
            vOut.color = fill;
            verts.push_back(vOut);
        }
        for (int s = 0; s < kArcSegs; ++s)
        {
            const int b = s * 2;
            indices.push_back(b);
            indices.push_back(b + 1);
            indices.push_back(b + 2);
            indices.push_back(b + 1);
            indices.push_back(b + 3);
            indices.push_back(b + 2);
        }
        SDL_RenderGeometry(
            sdl,
            nullptr,
            verts.data(),
            static_cast<int>(verts.size()),
            indices.data(),
            static_cast<int>(indices.size())
        );
    };

    auto drawFilledCircle = [&](float radius, SDL_Color fill)
    {
        constexpr int kSegs = 28;
        std::vector<SDL_Vertex> verts;
        std::vector<int> indices;
        verts.reserve(kSegs + 1);
        indices.reserve(kSegs * 3);
        SDL_Vertex center{};
        center.position.x = static_cast<float>(radialPieCenterX);
        center.position.y = static_cast<float>(radialPieCenterY);
        center.color = fill;
        verts.push_back(center);
        for (int s = 0; s <= kSegs; ++s)
        {
            const float a = (2.0f * kPi * static_cast<float>(s)) / static_cast<float>(kSegs);
            SDL_Vertex v{};
            v.position.x = center.position.x + std::cos(a) * radius;
            v.position.y = center.position.y + std::sin(a) * radius;
            v.color = fill;
            verts.push_back(v);
        }
        for (int s = 1; s <= kSegs; ++s)
        {
            indices.push_back(0);
            indices.push_back(s);
            indices.push_back(s + 1);
        }
        SDL_RenderGeometry(
            sdl,
            nullptr,
            verts.data(),
            static_cast<int>(verts.size()),
            indices.data(),
            static_cast<int>(indices.size())
        );
    };

    SDL_SetRenderDrawBlendMode(sdl, SDL_BLENDMODE_BLEND);

    // Subtle soft backdrop scrim so wedges pop cleanly
    const SDL_Rect scrim{ 0, 0, windowWidth, windowHeight };
    SDL_SetRenderDrawColor(sdl, lightTheme ? 24 : 6, lightTheme ? 32 : 8, lightTheme ? 48 : 12, lightTheme ? 44 : 88);
    SDL_RenderFillRect(sdl, &scrim);

    // Soft outer halo behind the ring
    drawFilledCircle(kHoverOuterR + 8.0f, lightTheme ? SDL_Color{ 20, 32, 52, 42 } : SDL_Color{ 0, 0, 0, 105 });

    // Draw all 8 radial wedges
    constexpr float kGap = 0.032f;
    for (int i = 0; i < 8; ++i)
    {
        const float centerAng = -kPi * 0.5f + static_cast<float>(i) * kSliceAngle;
        const float a0 = centerAng - kSliceAngle * 0.5f + kGap;
        const float a1 = centerAng + kSliceAngle * 0.5f - kGap;
        const bool isHover = (i == hoveredSlice);
        const bool isActiveTool = (state.activeTool == slices[i].tool);

        const float rOut = isHover ? kHoverOuterR : kOuterR;
        SDL_Color fill;
        if (isHover)
        {
            fill = slices[i].accent;
            fill.a = 248;
        }
        else if (isActiveTool)
        {
            fill = slices[i].accent;
            fill.a = lightTheme ? 195 : 178;
        }
        else if (lightTheme)
        {
            fill = SDL_Color{ 244, 247, 252, 242 };
        }
        else
        {
            fill = SDL_Color{ 32, 35, 42, 238 };
        }
        drawWedge(kInnerR + 2.0f, rOut, a0, a1, fill);

        // Thin outer accent arc rim
        SDL_Color rimCol = slices[i].accent;
        rimCol.a = isHover ? 255 : (isActiveTool ? 235 : 175);
        drawWedge(rOut - 3.5f, rOut, a0, a1, rimCol);

        // Label + key centered inside wedge
        const float midR = (kInnerR + rOut) * 0.5f;
        const int lx = radialPieCenterX + static_cast<int>(std::cos(centerAng) * midR);
        const int ly = radialPieCenterY + static_cast<int>(std::sin(centerAng) * midR);
        const std::string lbl = slices[i].label;
        const int lw = textRenderer.measureWidth(lbl, TextStyle::Small);
        const SDL_Color tCol = (isHover || isActiveTool)
            ? SDL_Color{ 255, 255, 255, 255 }
            : (lightTheme ? SDL_Color{ 28, 38, 54, 255 } : SDL_Color{ 228, 234, 242, 255 });
        textRenderer.drawText(lx - lw / 2, ly - 11, lbl, tCol, TextStyle::Small);

        const std::string kLbl = std::string("[") + slices[i].key + "]";
        const int kw = textRenderer.measureWidth(kLbl, TextStyle::Mono);
        const SDL_Color kCol = (isHover || isActiveTool)
            ? SDL_Color{ 238, 244, 255, 235 }
            : (lightTheme ? SDL_Color{ 76, 88, 108, 255 } : SDL_Color{ 148, 158, 176, 255 });
        textRenderer.drawText(lx - kw / 2, ly + 2, kLbl, kCol, TextStyle::Mono);
    }

    // Direction ray indicator from center to hovered wedge
    if (hoveredSlice >= 0)
    {
        const float dLen = std::min(dist, kInnerR + 2.0f);
        const float ndx = (dist > 1.0f) ? (dx / dist) : 0.0f;
        const float ndy = (dist > 1.0f) ? (dy / dist) : 0.0f;
        SDL_SetRenderDrawColor(sdl, slices[hoveredSlice].accent.r, slices[hoveredSlice].accent.g, slices[hoveredSlice].accent.b, 255);
        SDL_RenderDrawLine(
            sdl,
            radialPieCenterX,
            radialPieCenterY,
            radialPieCenterX + static_cast<int>(ndx * dLen),
            radialPieCenterY + static_cast<int>(ndy * dLen)
        );
    }

    // Center hub disc
    drawFilledCircle(kInnerR + 1.0f, lightTheme ? SDL_Color{ 248, 250, 254, 252 } : SDL_Color{ 22, 24, 30, 250 });
    const SDL_Color hubBorder = (hoveredSlice >= 0) ? slices[hoveredSlice].accent : SDL_Color{ 71, 114, 179, 255 };
    drawWedge(kInnerR - 2.0f, kInnerR + 1.0f, 0.0f, 2.0f * kPi, hubBorder);

    const std::string hubTitle = (hoveredSlice >= 0) ? slices[hoveredSlice].label : "PIE";
    const int hw = textRenderer.measureWidth(hubTitle, TextStyle::Header);
    textRenderer.drawText(
        radialPieCenterX - hw / 2,
        radialPieCenterY - 12,
        hubTitle,
        (hoveredSlice >= 0) ? slices[hoveredSlice].accent : (lightTheme ? SDL_Color{ 30, 42, 60, 255 } : SDL_Color{ 228, 234, 244, 255 }),
        TextStyle::Header
    );
    const std::string hubSub = radialPieKeyHeld ? "Release Z" : "Esc";
    const int hsw = textRenderer.measureWidth(hubSub, TextStyle::Small);
    textRenderer.drawText(
        radialPieCenterX - hsw / 2,
        radialPieCenterY + 5,
        hubSub,
        lightTheme ? SDL_Color{ 88, 100, 118, 255 } : SDL_Color{ 146, 156, 172, 255 },
        TextStyle::Small
    );

    // Quick-spawn micro-strip right below the pie ring
    const int barW = 204;
    const int barH = 26;
    const int bx = radialPieCenterX - barW / 2;
    const int by = radialPieCenterY + static_cast<int>(kHoverOuterR) + 10;
    const SDL_Rect strip{ bx, by, barW, barH };
    if (lightTheme) SDL_SetRenderDrawColor(sdl, 244, 247, 252, 244);
    else SDL_SetRenderDrawColor(sdl, 24, 27, 34, 242);
    SDL_RenderFillRect(sdl, &strip);
    SDL_SetRenderDrawColor(sdl, 71, 114, 179, 200);
    SDL_RenderDrawRect(sdl, &strip);

    const char* qLabels[4] = { "Cir", "Box", "Poly", "Cap" };
    bool clickedQuickSpawn = false;
    for (int q = 0; q < 4; ++q)
    {
        if (drawPillButton(sdl, SDL_Rect{ bx + 4 + q * 49, by + 3, 46, 20 }, qLabels[q], false, SDL_Color{ 226, 146, 38, 255 }, true))
        {
            actions.quickSpawnShape = q;
            closeRadialPie();
            clickedQuickSpawn = true;
            break;
        }
    }
    if (clickedQuickSpawn)
    {
        return;
    }

    // Click to select slice or dismiss
    if (canDismissOnClickOutside && mouseJustPressed && !isInside(strip, mouseX, mouseY))
    {
        if (hoveredSlice >= 0)
        {
            applySlice(hoveredSlice);
        }
        closeRadialPie();
    }
}

void EditorUI::drawPrefabMiniIcon(
    SDL_Renderer* sdl,
    int prefabId,
    const SDL_Rect& box,
    SDL_Color col
) const
{
    const int cx = box.x + box.w / 2;
    const int cy = box.y + box.h / 2;
    SDL_SetRenderDrawColor(sdl, col.r, col.g, col.b, col.a);
    switch (prefabId)
    {
    case 0: // Rocket
        SDL_RenderDrawLine(sdl, cx, cy - 9, cx - 4, cy - 2);
        SDL_RenderDrawLine(sdl, cx, cy - 9, cx + 4, cy - 2);
        { const SDL_Rect body{ cx - 4, cy - 2, 8, 9 }; SDL_RenderDrawRect(sdl, &body); }
        SDL_RenderDrawLine(sdl, cx - 4, cy + 4, cx - 8, cy + 9);
        SDL_RenderDrawLine(sdl, cx + 4, cy + 4, cx + 8, cy + 9);
        SDL_SetRenderDrawColor(sdl, 248, 152, 52, col.a);
        SDL_RenderDrawLine(sdl, cx - 2, cy + 7, cx, cy + 11);
        SDL_RenderDrawLine(sdl, cx + 2, cy + 7, cx, cy + 11);
        break;
    case 1: // Rover
        { const SDL_Rect ch{ cx - 10, cy - 4, 20, 6 }; SDL_RenderDrawRect(sdl, &ch); }
        SDL_RenderDrawLine(sdl, cx - 7, cy - 4, cx - 4, cy - 8);
        SDL_RenderDrawLine(sdl, cx - 4, cy - 8, cx + 5, cy - 8);
        SDL_RenderDrawLine(sdl, cx + 5, cy - 8, cx + 8, cy - 4);
        { const SDL_Rect w1{ cx - 10, cy + 2, 7, 7 }; SDL_RenderDrawRect(sdl, &w1); }
        { const SDL_Rect w2{ cx + 3, cy + 2, 7, 7 }; SDL_RenderDrawRect(sdl, &w2); }
        break;
    case 2: // Ragdoll
        { const SDL_Rect hd{ cx - 3, cy - 10, 6, 6 }; SDL_RenderDrawRect(sdl, &hd); }
        SDL_RenderDrawLine(sdl, cx, cy - 4, cx, cy + 3);
        SDL_RenderDrawLine(sdl, cx - 7, cy - 1, cx + 7, cy - 1);
        SDL_RenderDrawLine(sdl, cx, cy + 3, cx - 5, cy + 10);
        SDL_RenderDrawLine(sdl, cx, cy + 3, cx + 5, cy + 10);
        break;
    case 3: // IK Arm
        { const SDL_Rect bs{ cx - 8, cy + 5, 16, 4 }; SDL_RenderFillRect(sdl, &bs); }
        SDL_RenderDrawLine(sdl, cx, cy + 5, cx - 6, cy - 2);
        SDL_RenderDrawLine(sdl, cx - 6, cy - 2, cx + 6, cy - 8);
        { const SDL_Rect j1{ cx - 8, cy - 4, 4, 4 }; SDL_RenderFillRect(sdl, &j1); }
        { const SDL_Rect j2{ cx + 5, cy - 10, 4, 4 }; SDL_RenderFillRect(sdl, &j2); }
        break;
    case 4: // Explosive Barrel
        { const SDL_Rect dr{ cx - 6, cy - 8, 12, 17 }; SDL_RenderDrawRect(sdl, &dr); }
        SDL_RenderDrawLine(sdl, cx - 6, cy - 3, cx + 6, cy - 3);
        SDL_RenderDrawLine(sdl, cx - 6, cy + 3, cx + 6, cy + 3);
        SDL_SetRenderDrawColor(sdl, 250, 204, 62, col.a);
        SDL_RenderDrawLine(sdl, cx, cy - 2, cx + 3, cy);
        SDL_RenderDrawLine(sdl, cx + 3, cy, cx, cy + 2);
        SDL_RenderDrawLine(sdl, cx, cy + 2, cx - 3, cy);
        SDL_RenderDrawLine(sdl, cx - 3, cy, cx, cy - 2);
        break;
    case 5: // Soft Ring
        for (int s = 0; s < 12; ++s)
        {
            const float a0 = (6.283185f * s) / 12.0f;
            const float a1 = (6.283185f * (s + 1)) / 12.0f;
            SDL_RenderDrawLine(
                sdl,
                cx + static_cast<int>(std::cos(a0) * 8.0f),
                cy + static_cast<int>(std::sin(a0) * 7.0f),
                cx + static_cast<int>(std::cos(a1) * 8.0f),
                cy + static_cast<int>(std::sin(a1) * 7.0f)
            );
        }
        break;
    case 6: // Cloth Sheet
        for (int r = -1; r <= 1; ++r)
        {
            SDL_RenderDrawLine(sdl, cx - 9, cy + r * 6, cx + 9, cy + r * 6);
        }
        for (int c = -1; c <= 1; ++c)
        {
            SDL_RenderDrawLine(sdl, cx + c * 7, cy - 6, cx + c * 7, cy + 6);
        }
        break;
    case 7: // Hanging Rope
        SDL_RenderDrawLine(sdl, cx - 9, cy - 5, cx - 4, cy + 3);
        SDL_RenderDrawLine(sdl, cx - 4, cy + 3, cx + 4, cy + 3);
        SDL_RenderDrawLine(sdl, cx + 4, cy + 3, cx + 9, cy - 5);
        { const SDL_Rect p1{ cx - 10, cy - 7, 4, 4 }; SDL_RenderFillRect(sdl, &p1); }
        { const SDL_Rect p2{ cx + 7, cy - 7, 4, 4 }; SDL_RenderFillRect(sdl, &p2); }
        break;
    case 8: // Crate Tower
        { const SDL_Rect b1{ cx - 9, cy + 2, 8, 7 }; SDL_RenderDrawRect(sdl, &b1); }
        { const SDL_Rect b2{ cx + 1, cy + 2, 8, 7 }; SDL_RenderDrawRect(sdl, &b2); }
        { const SDL_Rect b3{ cx - 4, cy - 7, 8, 8 }; SDL_RenderDrawRect(sdl, &b3); }
        break;
    case 9: // Terrain Bowl
    default:
        for (int s = 0; s < 10; ++s)
        {
            const float a0 = (3.14159f * s) / 10.0f;
            const float a1 = (3.14159f * (s + 1)) / 10.0f;
            SDL_RenderDrawLine(
                sdl,
                cx + static_cast<int>(std::cos(a0) * 10.0f),
                cy - 2 + static_cast<int>(std::sin(a0) * 9.0f),
                cx + static_cast<int>(std::cos(a1) * 10.0f),
                cy - 2 + static_cast<int>(std::sin(a1) * 9.0f)
            );
        }
        break;
    }
}

void EditorUI::renderPrefabShelf(
    SDL_Renderer* sdl,
    const SDL_Rect& canvas,
    EditorViewState& state,
    EditorActions& actions
)
{
    prefabShelfRect = SDL_Rect{ 0, 0, 0, 0 };
    prefabShelfContentRect = SDL_Rect{ 0, 0, 0, 0 };
    if (!state.showPrefabShelf || state.isRecordingReplay || canvas.w < 200 || canvas.h < 120)
    {
        if (!mouseDown)
        {
            draggingShelfPrefabId = -1;
            shelfMoving = false;
            shelfResizing = false;
        }
        return;
    }

    struct ShelfItem
    {
        int id;
        const char* label;
        SDL_Color accent;
        PrefabPlacementType clickPrefab;
    };
    const ShelfItem items[10] = {
        { 0, "Rocket",  SDL_Color{ 238, 122, 46, 255 }, PrefabPlacementType::None },
        { 1, "Rover",   SDL_Color{ 46, 168, 126, 255 }, PrefabPlacementType::None },
        { 2, "Ragdoll", SDL_Color{ 148, 108, 232, 255 }, PrefabPlacementType::None },
        { 3, "IK Arm",  SDL_Color{ 71, 134, 224, 255 }, PrefabPlacementType::None },
        { 4, "Barrel",  SDL_Color{ 222, 72, 68, 255 },  PrefabPlacementType::None },
        { 5, "Ring",    SDL_Color{ 54, 184, 212, 255 }, PrefabPlacementType::SoftRing },
        { 6, "Cloth",   SDL_Color{ 218, 146, 168, 255 }, PrefabPlacementType::ClothSheet },
        { 7, "Rope",    SDL_Color{ 218, 174, 54, 255 }, PrefabPlacementType::Rope },
        { 8, "Tower",   SDL_Color{ 182, 136, 78, 255 }, PrefabPlacementType::CrateTower },
        { 9, "Bowl",    SDL_Color{ 98, 176, 142, 255 }, PrefabPlacementType::TerrainBowl }
    };

    constexpr int kHdrH = 22;
    constexpr int kPad = 6;
    constexpr int kGap = 4;
    constexpr int kMinTileW = 54;
    constexpr int kTileH = 44;
    constexpr int kMinW = 132;
    constexpr int kMinH = kHdrH + kPad * 2 + kTileH;
    const int maxW = std::max(kMinW, canvas.w - 16);
    const int maxH = std::max(kMinH, canvas.h - 16);

    if (!shelfPosInitialized)
    {
        shelfWidth = std::clamp(592, kMinW, maxW);
        shelfHeight = std::clamp(kHdrH + kPad * 2 + kTileH, kMinH, maxH);
        shelfPosX = canvas.x + (canvas.w - shelfWidth) / 2;
        const int baseBottom = (replayBarRect.w > 0) ? (replayBarRect.y - 8) : (canvas.y + canvas.h - 10);
        shelfPosY = baseBottom - shelfHeight;
        shelfPosInitialized = true;
    }

    // Handle active move drag
    if (shelfMoving)
    {
        if (mouseDown)
        {
            shelfPosX = mouseX - shelfMoveOffsetX;
            shelfPosY = mouseY - shelfMoveOffsetY;
        }
        else
        {
            shelfMoving = false;
        }
    }

    // Handle active resize drag (auto-wraps tiles to match width/height)
    if (shelfResizing)
    {
        if (mouseDown)
        {
            shelfWidth = std::clamp(shelfResizeStartW + (mouseX - shelfResizeStartX), kMinW, maxW);
            shelfHeight = std::clamp(shelfResizeStartH + (mouseY - shelfResizeStartY), kMinH, maxH);
        }
        else
        {
            shelfResizing = false;
        }
    }

    shelfWidth = std::clamp(shelfWidth, kMinW, maxW);
    shelfHeight = std::clamp(shelfHeight, kMinH, maxH);
    shelfPosX = std::clamp(shelfPosX, canvas.x + 4, std::max(canvas.x + 4, canvas.x + canvas.w - shelfWidth - 4));
    shelfPosY = std::clamp(shelfPosY, canvas.y + 4, std::max(canvas.y + 4, canvas.y + canvas.h - shelfHeight - 4));

    const int sx = shelfPosX;
    const int sy = shelfPosY;
    const int shelfW = shelfWidth;
    const int shelfH = shelfHeight;
    prefabShelfRect = SDL_Rect{ sx, sy, shelfW, shelfH };

    SDL_SetRenderDrawBlendMode(sdl, SDL_BLENDMODE_BLEND);
    // Subtle drop shadow
    const SDL_Rect shadow{ sx + 3, sy + 4, shelfW, shelfH };
    SDL_SetRenderDrawColor(sdl, lightTheme ? 28 : 0, lightTheme ? 40 : 0, lightTheme ? 60 : 0, lightTheme ? 48 : 96);
    SDL_RenderFillRect(sdl, &shadow);

    // Body background & frame
    if (lightTheme) SDL_SetRenderDrawColor(sdl, 244, 247, 252, 244);
    else SDL_SetRenderDrawColor(sdl, 24, 27, 34, 238);
    SDL_RenderFillRect(sdl, &prefabShelfRect);
    if (lightTheme) SDL_SetRenderDrawColor(sdl, 172, 186, 206, 245);
    else SDL_SetRenderDrawColor(sdl, 66, 74, 88, 242);
    SDL_RenderDrawRect(sdl, &prefabShelfRect);

    // Draggable header / title strip
    const SDL_Rect hdrRect{ sx + 1, sy + 1, shelfW - 2, kHdrH - 1 };
    if (lightTheme) SDL_SetRenderDrawColor(sdl, shelfMoving ? 206 : 226, shelfMoving ? 220 : 233, shelfMoving ? 238 : 244, 255);
    else SDL_SetRenderDrawColor(sdl, shelfMoving ? 48 : 34, shelfMoving ? 58 : 38, shelfMoving ? 76 : 48, 255);
    SDL_RenderFillRect(sdl, &hdrRect);
    if (lightTheme) SDL_SetRenderDrawColor(sdl, 188, 200, 218, 255);
    else SDL_SetRenderDrawColor(sdl, 56, 62, 74, 255);
    SDL_RenderDrawLine(sdl, sx, sy + kHdrH, sx + shelfW, sy + kHdrH);

    // Grip dots (::)
    SDL_SetRenderDrawColor(sdl, lightTheme ? 108 : 132, lightTheme ? 122 : 142, lightTheme ? 144 : 160, 255);
    for (int gy = 0; gy < 3; ++gy)
    {
        for (int gx = 0; gx < 2; ++gx)
        {
            const SDL_Rect dot{ sx + 8 + gx * 4, sy + 6 + gy * 4, 2, 2 };
            SDL_RenderFillRect(sdl, &dot);
        }
    }

    const std::string hdrLabel = (shelfW >= 210) ? "Prefabs  (Ctrl+P)" : "Prefabs";
    textRenderer.drawText(
        sx + 20,
        sy + 4,
        hdrLabel,
        lightTheme ? SDL_Color{ 36, 48, 66, 255 } : SDL_Color{ 208, 216, 228, 255 },
        TextStyle::Small
    );

    // Close ("x") button in header
    const SDL_Rect closeRect{ sx + shelfW - 22, sy + 3, 18, 16 };
    const bool overClose = !hasBlockingOverlay() && isInside(closeRect, mouseX, mouseY);
    if (drawPillButton(sdl, closeRect, "x", false, SDL_Color{ 186, 68, 72, 255 }, true))
    {
        state.showPrefabShelf = false;
        draggingShelfPrefabId = -1;
        shelfMoving = false;
        shelfResizing = false;
        return;
    }

    // Begin moving shelf when grabbing header strip (outside close button)
    const SDL_Rect moveHandle{ sx + 1, sy + 1, shelfW - 26, kHdrH - 1 };
    const bool overMove = !hasBlockingOverlay() && !overClose && isInside(moveHandle, mouseX, mouseY);
    if (overMove && !shelfResizing && draggingShelfPrefabId < 0)
    {
        queueTooltip(sx, sy - 42, "Move Prefab Shelf", "Drag this bar to move the shelf anywhere in the sandbox.");
        if (mouseJustPressed)
        {
            shelfMoving = true;
            shelfMoveOffsetX = mouseX - sx;
            shelfMoveOffsetY = mouseY - sy;
        }
    }

    // Responsive wrapped tile grid with vertical scroll
    const SDL_Rect baseContent{ sx + kPad, sy + kHdrH + kPad, shelfW - kPad * 2, std::max(0, shelfH - kHdrH - kPad * 2) };
    const int availNoBar = std::max(kMinTileW, baseContent.w);
    const int colsNoBar = std::clamp((availNoBar + kGap) / (kMinTileW + kGap), 1, 10);
    const int rowsNoBar = (10 + colsNoBar - 1) / colsNoBar;
    const int heightNoBar = rowsNoBar * kTileH + std::max(0, rowsNoBar - 1) * kGap;
    const bool needsScroll = (heightNoBar > baseContent.h);

    const int barReserve = needsScroll ? 8 : 0;
    const SDL_Rect contentRect{ baseContent.x, baseContent.y, std::max(kMinTileW, baseContent.w - barReserve), baseContent.h };
    prefabShelfContentRect = contentRect;

    const int availW = std::max(kMinTileW, contentRect.w);
    const int cols = std::clamp((availW + kGap) / (kMinTileW + kGap), 1, 10);
    const int rows = (10 + cols - 1) / cols;
    const int tileW = std::max(kMinTileW, (availW - (cols - 1) * kGap) / cols);
    shelfContentHeight = rows * kTileH + std::max(0, rows - 1) * kGap;

    const int maxShelfScroll = std::max(0, shelfContentHeight - contentRect.h);
    shelfScrollPx = std::clamp(shelfScrollPx, 0, maxShelfScroll);

    SDL_RenderSetClipRect(sdl, &contentRect);
    for (int i = 0; i < 10; ++i)
    {
        const int col = i % cols;
        const int row = i / cols;
        const int tx = contentRect.x + col * (tileW + kGap);
        const int ty = contentRect.y + row * (kTileH + kGap) - shelfScrollPx;
        if (ty + kTileH < contentRect.y || ty > contentRect.y + contentRect.h)
        {
            continue;
        }
        const ShelfItem& it = items[i];
        const SDL_Rect tile{ tx, ty, tileW, kTileH };
        const bool visibleInside = isInside(contentRect, mouseX, mouseY);
        const bool hovered = !hasBlockingOverlay() && !shelfMoving && !shelfResizing && visibleInside && isInside(tile, mouseX, mouseY);
        const bool isDraggingThis = (draggingShelfPrefabId == it.id);

        if (isDraggingThis)
        {
            SDL_SetRenderDrawColor(sdl, it.accent.r, it.accent.g, it.accent.b, 200);
        }
        else if (hovered)
        {
            if (lightTheme) SDL_SetRenderDrawColor(sdl, 222, 232, 246, 255);
            else SDL_SetRenderDrawColor(sdl, 48, 54, 66, 255);
        }
        else
        {
            if (lightTheme) SDL_SetRenderDrawColor(sdl, 236, 241, 248, 255);
            else SDL_SetRenderDrawColor(sdl, 32, 36, 44, 255);
        }
        SDL_RenderFillRect(sdl, &tile);

        SDL_SetRenderDrawColor(
            sdl,
            (hovered || isDraggingThis) ? it.accent.r : (lightTheme ? 188 : 58),
            (hovered || isDraggingThis) ? it.accent.g : (lightTheme ? 198 : 64),
            (hovered || isDraggingThis) ? it.accent.b : (lightTheme ? 214 : 74),
            255
        );
        SDL_RenderDrawRect(sdl, &tile);

        const SDL_Rect iconBox{ tx + (tileW - 42) / 2, ty + 2, 42, 26 };
        drawPrefabMiniIcon(sdl, it.id, iconBox, isDraggingThis ? SDL_Color{ 255, 255, 255, 255 } : it.accent);
        const int lw = textRenderer.measureWidth(it.label, TextStyle::Small);
        textRenderer.drawText(
            tx + (tileW - lw) / 2,
            ty + 28,
            it.label,
            isDraggingThis
                ? SDL_Color{ 255, 255, 255, 255 }
                : (lightTheme ? SDL_Color{ 36, 48, 66, 255 } : SDL_Color{ 212, 220, 232, 255 }),
            TextStyle::Small
        );

        if (hovered)
        {
            queueTooltip(tx, sy - 64, std::string("Drag: ") + it.label, "Drag onto the canvas to drop anywhere, or click to spawn.");
            if (mouseJustPressed && draggingShelfPrefabId < 0)
            {
                draggingShelfPrefabId = it.id;
                shelfDragStartX = mouseX;
                shelfDragStartY = mouseY;
            }
        }
    }
    SDL_RenderSetClipRect(sdl, nullptr);

    // Interactive scrollbar when wrapped tiles exceed shelf height
    if (maxShelfScroll > 0 && contentRect.h > 20)
    {
        const int trackX = sx + shelfW - 8;
        const int trackY = contentRect.y;
        const int trackH = std::max(12, contentRect.h - 10);
        const float ratio = static_cast<float>(contentRect.h) / static_cast<float>(shelfContentHeight);
        const int thumbH = std::max(16, static_cast<int>(ratio * static_cast<float>(trackH)));
        const float norm = static_cast<float>(shelfScrollPx) / static_cast<float>(maxShelfScroll);
        const int thumbY = trackY + static_cast<int>(norm * static_cast<float>(trackH - thumbH));

        const SDL_Rect trackRect{ trackX, trackY, 4, trackH };
        if (lightTheme) SDL_SetRenderDrawColor(sdl, 206, 216, 230, 255);
        else SDL_SetRenderDrawColor(sdl, 42, 46, 56, 255);
        SDL_RenderFillRect(sdl, &trackRect);

        const SDL_Rect thumbRect{ trackX, thumbY, 4, thumbH };
        const SDL_Rect trackHit{ trackX - 3, trackY, 10, trackH };
        const bool overTrack = !hasBlockingOverlay() && !shelfMoving && !shelfResizing && draggingShelfPrefabId < 0 && isInside(trackHit, mouseX, mouseY);
        SDL_SetRenderDrawColor(
            sdl,
            (overTrack || activeSliderId == 950) ? 71 : (lightTheme ? 124 : 108),
            (overTrack || activeSliderId == 950) ? 132 : (lightTheme ? 140 : 122),
            (overTrack || activeSliderId == 950) ? 224 : (lightTheme ? 164 : 144),
            245
        );
        SDL_RenderFillRect(sdl, &thumbRect);

        if (overTrack && mouseJustPressed && activeSliderId == 0)
        {
            activeSliderId = 950;
        }
        if (activeSliderId == 950 && mouseDown && trackH > thumbH)
        {
            const float t = std::clamp(
                static_cast<float>(mouseY - trackY - thumbH / 2) / static_cast<float>(trackH - thumbH),
                0.0f,
                1.0f
            );
            shelfScrollPx = static_cast<int>(std::round(t * static_cast<float>(maxShelfScroll)));
        }
    }

    // Bottom-right corner resize grip (//)
    const SDL_Rect resizeHandle{ sx + shelfW - 14, sy + shelfH - 14, 14, 14 };
    const bool overResize = !hasBlockingOverlay() && !shelfMoving && draggingShelfPrefabId < 0 && isInside(resizeHandle, mouseX, mouseY);
    SDL_SetRenderDrawColor(
        sdl,
        (overResize || shelfResizing) ? 71 : (lightTheme ? 120 : 138),
        (overResize || shelfResizing) ? 142 : (lightTheme ? 136 : 150),
        (overResize || shelfResizing) ? 228 : (lightTheme ? 158 : 170),
        255
    );
    SDL_RenderDrawLine(sdl, sx + shelfW - 4, sy + shelfH - 11, sx + shelfW - 11, sy + shelfH - 4);
    SDL_RenderDrawLine(sdl, sx + shelfW - 4, sy + shelfH - 7, sx + shelfW - 7, sy + shelfH - 4);
    if (overResize)
    {
        queueTooltip(sx + shelfW - 180, sy + shelfH + 6, "Resize Shelf", "Drag corner to resize width/height and auto-wrap tiles.");
        if (mouseJustPressed)
        {
            shelfResizing = true;
            shelfResizeStartX = mouseX;
            shelfResizeStartY = mouseY;
            shelfResizeStartW = shelfW;
            shelfResizeStartH = shelfH;
        }
    }

    // Handle active tile drag ghost preview & drop release
    if (draggingShelfPrefabId >= 0)
    {
        const ShelfItem& active = items[std::clamp(draggingShelfPrefabId, 0, 9)];
        const bool overCanvas = isInside(canvas, mouseX, mouseY) && !isInside(prefabShelfRect, mouseX, mouseY) &&
                                !(replayBarRect.w > 0 && isInside(replayBarRect, mouseX, mouseY));
        const int dragDist = std::abs(mouseX - shelfDragStartX) + std::abs(mouseY - shelfDragStartY);

        if (mouseDown)
        {
            if (dragDist >= 8)
            {
                const SDL_Color gCol = overCanvas ? active.accent : SDL_Color{ 196, 72, 76, 220 };
                const SDL_Rect ghost{ mouseX - 28, mouseY - 22, 56, 44 };
                SDL_SetRenderDrawColor(sdl, gCol.r, gCol.g, gCol.b, overCanvas ? 58 : 40);
                SDL_RenderFillRect(sdl, &ghost);
                SDL_SetRenderDrawColor(sdl, gCol.r, gCol.g, gCol.b, 240);
                SDL_RenderDrawRect(sdl, &ghost);
                drawPrefabMiniIcon(sdl, active.id, SDL_Rect{ ghost.x + 8, ghost.y + 4, 40, 26 }, SDL_Color{ 255, 255, 255, 240 });

                const std::string tag = overCanvas ? (std::string("Drop ") + active.label) : "Cancel";
                const int tw = textRenderer.measureWidth(tag, TextStyle::Small) + 10;
                const SDL_Rect tagBg{ mouseX - tw / 2, ghost.y + ghost.h + 4, tw, 17 };
                SDL_SetRenderDrawColor(sdl, 20, 24, 30, 220);
                SDL_RenderFillRect(sdl, &tagBg);
                textRenderer.drawText(tagBg.x + 5, tagBg.y + 2, tag, SDL_Color{ 244, 248, 255, 255 }, TextStyle::Small);
            }
        }
        else
        {
            if (dragDist >= 8 && overCanvas)
            {
                actions.dropShelfPrefabId = active.id;
                actions.dropShelfScreenX = mouseX;
                actions.dropShelfScreenY = mouseY;
            }
            else if (dragDist < 8)
            {
                switch (active.id)
                {
                case 0: actions.spawnRocketTemplate = true; break;
                case 1: actions.spawnRoverTemplate = true; break;
                case 2: actions.spawnRagdollTemplate = true; break;
                case 3: actions.spawnRobotArmTemplate = true; break;
                case 4: actions.spawnExplosiveBarrel = true; break;
                default:
                    if (active.clickPrefab != PrefabPlacementType::None)
                    {
                        state.pendingPrefab = active.clickPrefab;
                    }
                    break;
                }
            }
            draggingShelfPrefabId = -1;
        }
    }
}

void EditorUI::renderWorkspaceTabBar(
    SDL_Renderer* sdl,
    const EditorViewState& state,
    EditorActions& actions,
    int topY
) const
{
    const SDL_Rect bar{ 0, topY, windowWidth, kTabBarHeight };
    if (lightTheme) SDL_SetRenderDrawColor(sdl, 224, 230, 240, 255);
    else SDL_SetRenderDrawColor(sdl, 20, 20, 20, 255);
    SDL_RenderFillRect(sdl, &bar);
    if (lightTheme) SDL_SetRenderDrawColor(sdl, 192, 202, 218, 255);
    else SDL_SetRenderDrawColor(sdl, 48, 48, 48, 255);
    SDL_RenderDrawLine(sdl, 0, topY + kTabBarHeight - 1, windowWidth, topY + kTabBarHeight - 1);

    // Right-aligned Undo / Redo + active scene file tag + Save As button
    const SDL_Color blenderBlue = accentColor();
    const SDL_Color amber{ 217, 130, 43, 255 };
    const int saveAsW = 58;
    const int saveAsX = windowWidth - saveAsW - 8;
    if (drawPillButton(sdl, SDL_Rect{ saveAsX, topY + 3, saveAsW, kTabBarHeight - 6 }, "Save As", false, blenderBlue, true))
    {
        actions.saveSceneAsFile = true;
    }

    std::string displayPath = state.currentScenePath.empty() ? "Unsaved Scene" : state.currentScenePath;
    const std::size_t slashPos = displayPath.find_last_of("\\/");
    if (slashPos != std::string::npos)
    {
        displayPath = displayPath.substr(slashPos + 1);
    }
    const std::string fileLabel = "File: " + displayPath;
    const int flW = textRenderer.measureWidth(fileLabel, TextStyle::Small);
    const int fileLabelX = saveAsX - flW - 12;
    if (fileLabelX > 280)
    {
        textRenderer.drawText(
            fileLabelX,
            topY + 6,
            fileLabel,
            state.currentScenePath.empty()
                ? SDL_Color{ 138, 142, 150, 255 }
                : SDL_Color{ 165, 205, 175, 255 },
            TextStyle::Small
        );
    }

    const int redoW = 44;
    const int undoW = 44;
    const int redoX = fileLabelX - redoW - 12;
    const int undoX = redoX - undoW - 4;
    if (undoX > 220)
    {
        if (drawPillButton(sdl, SDL_Rect{ undoX, topY + 3, undoW, kTabBarHeight - 6 }, "Undo", state.canUndo, state.canUndo ? amber : blenderBlue, true) &&
            state.canUndo)
        {
            actions.undo = true;
        }
        if (drawPillButton(sdl, SDL_Rect{ redoX, topY + 3, redoW, kTabBarHeight - 6 }, "Redo", state.canRedo, state.canRedo ? blenderBlue : blenderBlue, true) &&
            state.canRedo)
        {
            actions.redo = true;
        }
    }

    // Left-aligned Blender-style Workspace Tabs
    int tx = 8;
    const int tabLimitX = std::max(140, (undoX > 220 ? undoX : fileLabelX) - 40);
    const int tabCount = static_cast<int>(state.workspaceTabs.size());
    const int availForTabs = std::max(80, tabLimitX - tx - 32);
    const int tabW = tabCount > 0 ? std::clamp(availForTabs / tabCount, 78, 154) : 120;
    const bool allowClose = (tabCount > 1);

    for (int i = 0; i < tabCount; ++i)
    {
        if (tx + tabW > tabLimitX)
        {
            break;
        }
        const WorkspaceTabInfo& tab = state.workspaceTabs[static_cast<std::size_t>(i)];
        const bool active = (i == state.activeWorkspaceTabIndex);
        const SDL_Rect tabRect{ tx, topY + 2, tabW - 2, kTabBarHeight - 2 };
        const SDL_Rect closeRect{ tabRect.x + tabRect.w - 18, tabRect.y + 4, 14, 15 };
        const bool overClose = allowClose && isInside(closeRect, mouseX, mouseY);
        const bool overTab = isInside(tabRect, mouseX, mouseY);

        if (active)
        {
            if (lightTheme) SDL_SetRenderDrawColor(sdl, 242, 246, 251, 255);
            else SDL_SetRenderDrawColor(sdl, 38, 38, 38, 255);
        }
        else if (overTab)
        {
            if (lightTheme) SDL_SetRenderDrawColor(sdl, 224, 231, 241, 255);
            else SDL_SetRenderDrawColor(sdl, 31, 31, 31, 255);
        }
        else
        {
            if (lightTheme) SDL_SetRenderDrawColor(sdl, 212, 220, 232, 255);
            else SDL_SetRenderDrawColor(sdl, 24, 24, 24, 255);
        }
        SDL_RenderFillRect(sdl, &tabRect);

        if (lightTheme)
        {
            SDL_SetRenderDrawColor(sdl, active ? 168 : 190, active ? 182 : 200, active ? 202 : 216, 255);
        }
        else
        {
            SDL_SetRenderDrawColor(sdl, active ? 68 : 44, active ? 68 : 44, active ? 68 : 44, 255);
        }
        SDL_RenderDrawLine(sdl, tabRect.x, tabRect.y, tabRect.x + tabRect.w - 1, tabRect.y);
        SDL_RenderDrawLine(sdl, tabRect.x, tabRect.y, tabRect.x, tabRect.y + tabRect.h - 1);
        SDL_RenderDrawLine(sdl, tabRect.x + tabRect.w - 1, tabRect.y, tabRect.x + tabRect.w - 1, tabRect.y + tabRect.h - 1);

        if (active)
        {
            const SDL_Rect accentBar{ tabRect.x + 1, tabRect.y, tabRect.w - 2, 2 };
            const SDL_Color tAcc = accentColor();
            SDL_SetRenderDrawColor(sdl, tAcc.r, tAcc.g, tAcc.b, 255);
            SDL_RenderFillRect(sdl, &accentBar);
        }

        std::string label = tab.title + (tab.dirty ? "*" : "");
        const int maxTitleW = tabRect.w - (allowClose ? 26 : 12);
        while (label.size() > 3 && textRenderer.measureWidth(label, TextStyle::Small) > maxTitleW)
        {
            label.pop_back();
        }
        const SDL_Color tCol = lightTheme
            ? (active
                ? SDL_Color{ 24, 34, 48, 255 }
                : (overTab ? SDL_Color{ 48, 60, 78, 255 } : SDL_Color{ 86, 98, 116, 255 }))
            : (active
                ? SDL_Color{ 238, 240, 245, 255 }
                : (overTab ? SDL_Color{ 206, 210, 218, 255 } : SDL_Color{ 152, 156, 164, 255 }));
        textRenderer.drawText(tabRect.x + 8, tabRect.y + 5, label, tCol, TextStyle::Small);

        if (allowClose)
        {
            if (overClose)
            {
                SDL_SetRenderDrawColor(sdl, 175, 65, 65, 220);
                SDL_RenderFillRect(sdl, &closeRect);
            }
            textRenderer.drawText(
                closeRect.x + 4,
                closeRect.y + 1,
                "x",
                overClose ? SDL_Color{ 255, 255, 255, 255 } : (lightTheme ? SDL_Color{ 98, 108, 124, 255 } : SDL_Color{ 140, 144, 152, 255 }),
                TextStyle::Small
            );
        }

        if (mouseJustPressed && activeSliderId == 0)
        {
            if (overClose)
            {
                actions.closeWorkspaceTab = i;
            }
            else if (overTab && !active)
            {
                actions.switchWorkspaceTab = i;
            }
        }

        tx += tabW;
    }

    // "+ Blank" workspace tab button
    const SDL_Rect newBtn{ tx + 2, topY + 3, 24, kTabBarHeight - 6 };
    if (drawPillButton(sdl, newBtn, "+", false, blenderBlue, true))
    {
        actions.newBlankWorkspaceTab = true;
    }
}

void EditorUI::renderSceneOutliner(
    SDL_Renderer* sdl,
    EditorViewState& state,
    EditorActions& actions,
    const std::vector<OutlinerEntry>& outlinerItems,
    int x,
    int y,
    int w,
    int h,
    std::size_t bodyCount,
    std::size_t softBodyCount
)
{
    const SDL_Rect area{ x, y, w, h };
    if (lightTheme) SDL_SetRenderDrawColor(sdl, 236, 241, 247, 255);
    else SDL_SetRenderDrawColor(sdl, 28, 28, 28, 255);
    SDL_RenderFillRect(sdl, &area);

    // Header strip (24 px)
    const int kHdrH = 24;
    const SDL_Rect hdr{ x, y, w, kHdrH };
    if (lightTheme) SDL_SetRenderDrawColor(sdl, 222, 229, 239, 255);
    else SDL_SetRenderDrawColor(sdl, 38, 38, 38, 255);
    SDL_RenderFillRect(sdl, &hdr);
    if (lightTheme) SDL_SetRenderDrawColor(sdl, 186, 196, 212, 255);
    else SDL_SetRenderDrawColor(sdl, 52, 52, 52, 255);
    SDL_RenderDrawLine(sdl, x, y + kHdrH - 1, x + w, y + kHdrH - 1);

    textRenderer.drawText(x + 10, y + 4, "Scene Collection", lightTheme ? SDL_Color{ 28, 38, 54, 255 } : SDL_Color{ 225, 228, 234, 255 }, TextStyle::Header);

    const SDL_Rect expandBtn{ x + w - 24, y + 3, 18, 18 };
    const SDL_Color blenderBlue = accentColor();
    if (drawPillButton(sdl, expandBtn, state.outlinerExpanded ? "^" : "v", state.outlinerExpanded, blenderBlue, true))
    {
        state.outlinerExpanded = !state.outlinerExpanded;
    }
    if (isInside(expandBtn, mouseX, mouseY))
    {
        queueTooltip(expandBtn.x - 180, y + 24, "Resize Outliner", "Expand or compact the Scene Collection tree.");
    }

    const std::string countTag = std::to_string(bodyCount + softBodyCount) + " objs";
    const int cw = textRenderer.measureWidth(countTag, TextStyle::Small);
    textRenderer.drawText(expandBtn.x - cw - 8, y + 6, countTag, lightTheme ? SDL_Color{ 82, 94, 112, 255 } : SDL_Color{ 148, 152, 160, 255 }, TextStyle::Small);

    // Scrollable list viewport
    constexpr int kRowH = 20;
    outlinerListRect = SDL_Rect{ x, y + kHdrH, w, std::max(0, h - kHdrH) };
    outlinerContentHeight = static_cast<int>(outlinerItems.size()) * kRowH;
    const int maxScroll = std::max(0, outlinerContentHeight - outlinerListRect.h);
    outlinerScrollPx = std::clamp(outlinerScrollPx, 0, maxScroll);

    const bool listHovered = isInside(outlinerListRect, mouseX, mouseY);
    SDL_RenderSetClipRect(sdl, &outlinerListRect);

    const int listW = (maxScroll > 0) ? (w - 8) : w;
    int ry = outlinerListRect.y - outlinerScrollPx;

    for (std::size_t idx = 0; idx < outlinerItems.size(); ++idx)
    {
        const OutlinerEntry& item = outlinerItems[idx];
        const SDL_Rect rowRect{ x + 2, ry, listW - 4, kRowH - 1 };

        if (ry + kRowH < outlinerListRect.y || ry > outlinerListRect.y + outlinerListRect.h)
        {
            ry += kRowH;
            continue;
        }

        const bool rowHover = listHovered && isInside(rowRect, mouseX, mouseY);

        if (item.kind == OutlinerItemKind::CollectionHeader)
        {
            if (lightTheme) SDL_SetRenderDrawColor(sdl, rowHover ? 214 : 226, rowHover ? 224 : 233, rowHover ? 236 : 242, 255);
            else SDL_SetRenderDrawColor(sdl, rowHover ? 44 : 34, rowHover ? 44 : 34, rowHover ? 44 : 34, 255);
            SDL_RenderFillRect(sdl, &rowRect);

            bool expanded = true;
            if (item.collectionId == 0) expanded = state.outlinerShowRigid;
            else if (item.collectionId == 1) expanded = state.outlinerShowSoft;
            else if (item.collectionId == 2) expanded = state.outlinerShowJoints;
            else if (item.collectionId == 3) expanded = state.outlinerShowFluids;

            textRenderer.drawText(x + 8, ry + 2, expanded ? "v" : ">", lightTheme ? SDL_Color{ 76, 88, 108, 255 } : SDL_Color{ 158, 164, 174, 255 }, TextStyle::Small);
            textRenderer.drawText(x + 22, ry + 2, item.label, lightTheme ? SDL_Color{ 34, 46, 64, 255 } : SDL_Color{ 205, 210, 218, 255 }, TextStyle::Small);

            const int tw = textRenderer.measureWidth(item.tag, TextStyle::Small);
            textRenderer.drawText(x + listW - tw - 10, ry + 2, item.tag, lightTheme ? SDL_Color{ 92, 104, 122, 255 } : SDL_Color{ 138, 142, 150, 255 }, TextStyle::Small);

            if (rowHover && mouseJustPressed && activeSliderId == 0)
            {
                if (item.collectionId == 0) state.outlinerShowRigid = !state.outlinerShowRigid;
                else if (item.collectionId == 1) state.outlinerShowSoft = !state.outlinerShowSoft;
                else if (item.collectionId == 2) state.outlinerShowJoints = !state.outlinerShowJoints;
                else if (item.collectionId == 3) state.outlinerShowFluids = !state.outlinerShowFluids;
            }
            ry += kRowH;
            continue;
        }

        if (item.selected)
        {
            SDL_SetRenderDrawColor(sdl, 55, 86, 134, 235);
            SDL_RenderFillRect(sdl, &rowRect);
        }
        else if (rowHover)
        {
            if (lightTheme) SDL_SetRenderDrawColor(sdl, 214, 224, 238, 255);
            else SDL_SetRenderDrawColor(sdl, 45, 45, 45, 255);
            SDL_RenderFillRect(sdl, &rowRect);
        }

        // Swatch color per object category
        SDL_Color swatch{ 71, 114, 179, 255 };
        if (item.kind == OutlinerItemKind::SoftBody) swatch = SDL_Color{ 48, 152, 116, 255 };
        else if (item.kind == OutlinerItemKind::Joint) swatch = SDL_Color{ 217, 130, 43, 255 };
        else if (item.kind == OutlinerItemKind::Fluid) swatch = SDL_Color{ 70, 175, 235, 255 };
        else if (!item.awake) swatch = SDL_Color{ 118, 126, 140, 255 };

        const SDL_Rect dot{ x + 14, ry + 5, 8, 8 };
        SDL_SetRenderDrawColor(sdl, swatch.r, swatch.g, swatch.b, 255);
        SDL_RenderFillRect(sdl, &dot);

        // Action micro-buttons on the right: [Wake/Sleep] and [Delete]
        int rightCursor = x + listW - 6;
        bool overMicroBtn = false;

        if (item.canDelete)
        {
            const SDL_Rect delRect{ rightCursor - 16, ry + 2, 16, 15 };
            const bool overDel = rowHover && isInside(delRect, mouseX, mouseY);
            if (overDel)
            {
                overMicroBtn = true;
                SDL_SetRenderDrawColor(sdl, 190, 62, 62, 230);
                SDL_RenderFillRect(sdl, &delRect);
            }
            textRenderer.drawText(
                delRect.x + 5,
                delRect.y + 1,
                "x",
                overDel ? SDL_Color{ 255, 255, 255, 255 } : SDL_Color{ 148, 152, 160, 255 },
                TextStyle::Small
            );
            if (overDel && mouseJustPressed && activeSliderId == 0)
            {
                actions.outlinerDeleteKind = item.kind;
                actions.outlinerDeleteHandle = item.handle;
            }
            rightCursor -= 18;
        }

        if (item.canSleepToggle)
        {
            const SDL_Rect wakeRect{ rightCursor - 16, ry + 2, 16, 15 };
            const bool overWake = rowHover && isInside(wakeRect, mouseX, mouseY);
            if (overWake)
            {
                overMicroBtn = true;
                SDL_SetRenderDrawColor(sdl, 71, 114, 179, 230);
                SDL_RenderFillRect(sdl, &wakeRect);
            }
            textRenderer.drawText(
                wakeRect.x + 4,
                wakeRect.y + 1,
                item.awake ? "*" : "z",
                overWake
                    ? SDL_Color{ 255, 255, 255, 255 }
                    : (item.awake ? SDL_Color{ 145, 210, 165, 255 } : SDL_Color{ 145, 165, 200, 255 }),
                TextStyle::Small
            );
            if (overWake && mouseJustPressed && activeSliderId == 0)
            {
                actions.outlinerToggleWakeHandle = item.handle;
            }
            rightCursor -= 18;
        }

        const int tagW = item.tag.empty() ? 0 : textRenderer.measureWidth(item.tag, TextStyle::Small);
        if (!item.tag.empty())
        {
            textRenderer.drawText(
                rightCursor - tagW - 4,
                ry + 2,
                item.tag,
                item.selected ? SDL_Color{ 210, 224, 248, 255 } : (lightTheme ? SDL_Color{ 94, 106, 124, 255 } : SDL_Color{ 138, 144, 152, 255 }),
                TextStyle::Small
            );
            rightCursor -= (tagW + 8);
        }

        std::string lbl = item.label;
        const int maxLblW = std::max(28, rightCursor - (x + 27));
        while (lbl.size() > 3 && textRenderer.measureWidth(lbl, TextStyle::Small) > maxLblW)
        {
            lbl.pop_back();
        }
        textRenderer.drawText(
            x + 26,
            ry + 2,
            lbl,
            item.selected ? SDL_Color{ 250, 252, 255, 255 } : (lightTheme ? SDL_Color{ 34, 44, 60, 255 } : SDL_Color{ 204, 208, 214, 255 }),
            TextStyle::Small
        );

        if (rowHover && !overMicroBtn && mouseJustPressed && activeSliderId == 0)
        {
            actions.outlinerSelectKind = item.kind;
            actions.outlinerSelectHandle = item.handle;
        }

        ry += kRowH;
    }

    // Scrollbar thumb when list overflows
    if (maxScroll > 0 && outlinerListRect.h > 12)
    {
        const int trackX = x + w - 5;
        const int trackY = outlinerListRect.y + 2;
        const int trackH = outlinerListRect.h - 4;
        const float ratio = static_cast<float>(outlinerListRect.h) / static_cast<float>(outlinerContentHeight);
        const int thumbH = std::max(14, static_cast<int>(ratio * static_cast<float>(trackH)));
        const float scrollNorm = static_cast<float>(outlinerScrollPx) / static_cast<float>(maxScroll);
        const int thumbY = trackY + static_cast<int>(scrollNorm * static_cast<float>(trackH - thumbH));

        if (lightTheme) SDL_SetRenderDrawColor(sdl, 212, 220, 232, 255);
        else SDL_SetRenderDrawColor(sdl, 38, 38, 38, 255);
        const SDL_Rect sTrack{ trackX, trackY, 3, trackH };
        SDL_RenderFillRect(sdl, &sTrack);

        if (lightTheme) SDL_SetRenderDrawColor(sdl, 132, 146, 166, 255);
        else SDL_SetRenderDrawColor(sdl, 108, 114, 124, 255);
        const SDL_Rect sThumb{ trackX, thumbY, 3, thumbH };
        SDL_RenderFillRect(sdl, &sThumb);
    }

    SDL_RenderSetClipRect(sdl, nullptr);
}

void EditorUI::renderViewportHudOverlay(
    SDL_Renderer* sdl,
    const SDL_Rect& canvas,
    const EditorViewState& state,
    std::size_t bodyCount,
    std::size_t softBodyCount,
    RigidBody* selectedBody,
    SoftBody* selectedSoftBody
) const
{
    if (canvas.w < 240 || canvas.h < 120)
    {
        return;
    }

    const int hx = canvas.x + 14;
    const int hy = canvas.y + 10;

    std::string statusLine = getScenePresetLabel(state.activeSceneIndex);
    if (state.paused)
    {
        statusLine += "  [PAUSED]";
    }
    else if (state.timeScale < 0.99f)
    {
        statusLine += "  [" + fmtFloat(state.timeScale, 2) + "x]";
    }
    textRenderer.drawText(
        hx,
        hy,
        statusLine,
        lightTheme ? SDL_Color{ 24, 34, 52, 235 } : SDL_Color{ 230, 232, 236, 225 },
        TextStyle::Header
    );

    std::string subLine =
        "(1) " + std::string(getActiveToolLabel(state.activeTool)) +
        "  |  Objects: " + std::to_string(bodyCount + softBodyCount) +
        "  |  CCD: " + std::string(state.ccdEnabled ? "On" : "Off");
    if (state.snapToGrid)
    {
        subLine += "  |  Snap: 0.5m/15d";
    }
    if (selectedBody != nullptr)
    {
        subLine += "  |  Sel: " + getColliderName(selectedBody->getColliderType());
    }
    else if (selectedSoftBody != nullptr)
    {
        subLine += "  |  Sel: SoftBody";
    }
    textRenderer.drawText(
        hx,
        hy + 19,
        subLine,
        lightTheme ? SDL_Color{ 62, 76, 98, 225 } : SDL_Color{ 168, 174, 184, 210 },
        TextStyle::Small
    );
}

void EditorUI::renderHeatmapLegend(
    SDL_Renderer* sdl,
    const SDL_Rect& canvas,
    const EditorViewState& state
) const
{
    if (state.heatmapMode <= 0 || canvas.w < 360 || canvas.h < 160)
    {
        return;
    }

    const int boxW = 212;
    const int boxH = (state.heatmapMode == 4) ? 56 : 50;
    const int bx = canvas.x + canvas.w - boxW - 14;
    const int by = canvas.y + 10;
    const SDL_Rect box{ bx, by, boxW, boxH };

    SDL_SetRenderDrawBlendMode(sdl, SDL_BLENDMODE_BLEND);
    if (lightTheme) SDL_SetRenderDrawColor(sdl, 246, 249, 253, 236);
    else SDL_SetRenderDrawColor(sdl, 20, 23, 29, 228);
    SDL_RenderFillRect(sdl, &box);
    if (lightTheme) SDL_SetRenderDrawColor(sdl, 178, 190, 208, 235);
    else SDL_SetRenderDrawColor(sdl, 62, 68, 82, 232);
    SDL_RenderDrawRect(sdl, &box);

    const SDL_Color titleCol = lightTheme ? SDL_Color{ 26, 36, 52, 255 } : SDL_Color{ 230, 236, 246, 255 };
    const SDL_Color subCol = lightTheme ? SDL_Color{ 72, 86, 108, 255 } : SDL_Color{ 164, 174, 190, 255 };

    if (state.heatmapMode == 4)
    {
        textRenderer.drawText(bx + 10, by + 6, "HEATMAP: SLEEP / MOTION", titleCol, TextStyle::Small);
        struct Badge { const char* name; SDL_Color col; };
        const Badge badges[4] = {
            { "Active", SDL_Color{ 48, 214, 134, 255 } },
            { "Slow",   SDL_Color{ 236, 168, 46, 255 } },
            { "Sleep",  SDL_Color{ 68, 106, 168, 255 } },
            { "Static", SDL_Color{ 102, 112, 128, 255 } }
        };
        int px = bx + 10;
        for (const Badge& b : badges)
        {
            const SDL_Rect dot{ px, by + 28, 9, 9 };
            SDL_SetRenderDrawColor(sdl, b.col.r, b.col.g, b.col.b, 255);
            SDL_RenderFillRect(sdl, &dot);
            textRenderer.drawText(px + 12, by + 26, b.name, subCol, TextStyle::Small);
            px += 49;
        }
        return;
    }

    const char* title = "HEATMAP: SPEED";
    const char* minLbl = "0 m/s";
    const char* maxLbl = "18+ m/s";
    SDL_Color stops[5] = {
        SDL_Color{ 42, 92, 198, 255 },
        SDL_Color{ 36, 188, 224, 255 },
        SDL_Color{ 46, 206, 128, 255 },
        SDL_Color{ 244, 188, 42, 255 },
        SDL_Color{ 236, 56, 62, 255 }
    };
    if (state.heatmapMode == 2)
    {
        title = "HEATMAP: TEMPERATURE";
        minLbl = "20 C";
        maxLbl = "600+ C";
        stops[0] = SDL_Color{ 48, 104, 192, 255 };
        stops[1] = SDL_Color{ 42, 186, 212, 255 };
        stops[2] = SDL_Color{ 248, 216, 52, 255 };
        stops[3] = SDL_Color{ 246, 118, 34, 255 };
        stops[4] = SDL_Color{ 242, 54, 48, 255 };
    }
    else if (state.heatmapMode == 3)
    {
        title = "HEATMAP: KINETIC ENERGY";
        minLbl = "0 J";
        maxLbl = "180+ J";
        stops[0] = SDL_Color{ 52, 62, 152, 255 };
        stops[1] = SDL_Color{ 38, 178, 168, 255 };
        stops[2] = SDL_Color{ 148, 222, 64, 255 };
        stops[3] = SDL_Color{ 248, 184, 38, 255 };
        stops[4] = SDL_Color{ 236, 58, 112, 255 };
    }

    textRenderer.drawText(bx + 10, by + 5, title, titleCol, TextStyle::Small);

    const int barX = bx + 10;
    const int barY = by + 22;
    const int barW = boxW - 20;
    const int barH = 9;
    for (int px = 0; px < barW; ++px)
    {
        const float u = (static_cast<float>(px) / static_cast<float>(std::max(1, barW - 1))) * 4.0f;
        const int seg = std::clamp(static_cast<int>(u), 0, 3);
        const float f = std::clamp(u - static_cast<float>(seg), 0.0f, 1.0f);
        const SDL_Color& a = stops[seg];
        const SDL_Color& b = stops[seg + 1];
        SDL_SetRenderDrawColor(
            sdl,
            static_cast<Uint8>(a.r + (b.r - a.r) * f),
            static_cast<Uint8>(a.g + (b.g - a.g) * f),
            static_cast<Uint8>(a.b + (b.b - a.b) * f),
            255
        );
        SDL_RenderDrawLine(sdl, barX + px, barY, barX + px, barY + barH - 1);
    }

    textRenderer.drawText(barX, barY + barH + 3, minLbl, subCol, TextStyle::Small);
    const int maxW = textRenderer.measureWidth(maxLbl, TextStyle::Small);
    textRenderer.drawText(barX + barW - maxW, barY + barH + 3, maxLbl, subCol, TextStyle::Small);
}

void EditorUI::renderBottomStatusBar(
    SDL_Renderer* sdl,
    const EditorViewState& state,
    const PhysicsWorld::StepStats& stats,
    float linearKE,
    float angularKE,
    std::size_t bodyCount,
    std::size_t softBodyCount,
    float fps
) const
{
    const int barY = windowHeight - kBottomBarHeight;
    const SDL_Rect bar{ 0, barY, windowWidth, kBottomBarHeight };
    if (lightTheme) SDL_SetRenderDrawColor(sdl, 228, 234, 244, 255);
    else SDL_SetRenderDrawColor(sdl, 24, 24, 24, 255);
    SDL_RenderFillRect(sdl, &bar);
    if (lightTheme) SDL_SetRenderDrawColor(sdl, 192, 202, 218, 255);
    else SDL_SetRenderDrawColor(sdl, 48, 48, 48, 255);
    SDL_RenderDrawLine(sdl, 0, barY, windowWidth, barY);

    const std::string hints =
        "W/G/R/S Transform | P Terrain | / Slice | U Fluid | Ctrl+Z/Y Undo/Redo | Ctrl+8/9/0 Labs";
    textRenderer.drawText(10, barY + 5, hints, lightTheme ? SDL_Color{ 62, 74, 92, 255 } : SDL_Color{ 148, 152, 160, 255 }, TextStyle::Small);

    const std::string metrics =
        "KE " + fmtFloat(linearKE + angularKE, 1) + "J  |  " +
        std::to_string(bodyCount) + "B" +
        (softBodyCount > 0 ? ("+" + std::to_string(softBodyCount) + "S") : "") +
        "  |  " + std::to_string(stats.activeContactCount) + "C  |  " +
        fmtFloat(state.cameraZoom * 100.0f, 0) + "%  |  " +
        fmtFloat(fps, 0) + " FPS";
    const int mw = textRenderer.measureWidth(metrics, TextStyle::Mono);
    textRenderer.drawText(windowWidth - mw - 10, barY + 5, metrics, lightTheme ? SDL_Color{ 30, 40, 56, 255 } : SDL_Color{ 178, 184, 194, 255 }, TextStyle::Mono);
}

EditorActions EditorUI::render(
    SDL_Renderer* sdl,
    int winWidth,
    int winHeight,
    bool isFullscreen,
    EditorViewState& state,
    RigidBody* selectedBody,
    SoftBody* selectedSoftBody,
    PhysicsWorld::BodyThruster* selectedThruster,
    PhysicsWorld::KinematicDriver* selectedKinematicDriver,
    PhysicsWorld::GravityWell* selectedGravityWell,
    PhysicsWorld::FluidVolume* selectedFluidVolume,
    bool hasPendingJointAnchor,
    const PhysicsWorld::StepStats& stats,
    float linearKE,
    float angularKE,
    const std::vector<TelemetrySample>& telemetry,
    const std::vector<OutlinerEntry>& outlinerItems,
    std::size_t bodyCount,
    std::size_t softBodyCount,
    float fps,
    const std::vector<PhysicsWorld::TriggerRule*>* liveTriggerRules
)
{
    windowWidth = std::max(800, winWidth);
    windowHeight = std::max(600, winHeight);
    leftToolbarCollapsed = state.leftToolbarCollapsed;
    sidebarCollapsed = state.sidebarCollapsed;
    activeTooltip = PendingTooltip{};
    replayBarRect = SDL_Rect{ 0, 0, 0, 0 };
    prefabShelfRect = SDL_Rect{ 0, 0, 0, 0 };
    outlinerListRect = SDL_Rect{ 0, 0, 0, 0 };
    propertiesViewportRect = SDL_Rect{ 0, 0, 0, 0 };

    const bool helpWasOpenAtFrameStart = showHelpOverlay;
    const bool paletteWasOpenAtFrameStart = commandPaletteOpen;
    const bool triggerGraphWasOpenAtFrameStart = triggerGraphOpen;
    const bool pieWasOpenAtFrameStart = radialPieOpen;
    const int menuWasOpenAtFrameStart = openMenuIndex;
    const StudioTab prevActiveTab = state.activeTab;
    lightTheme = state.lightMode;
    accentIndex = std::clamp(state.accentColorIndex, 0, 4);

    EditorActions actions;
    const SDL_Color blue = accentColor();
    const SDL_Color green{ 48, 152, 116, 255 };
    const SDL_Color amber{ 217, 130, 43, 255 };

    // ---------------------------------------------------------------------
    // 1. TOP MENU BAR (y = 0 .. kMenuBarHeight)
    // ---------------------------------------------------------------------
    renderTopMenuBar(sdl, state, actions, isFullscreen);

    // ---------------------------------------------------------------------
    // 1A. SECONDARY TRANSPORT & PRESET BAR (y = kMenuBarHeight .. kMenuBarHeight + kTopBarHeight)
    // ---------------------------------------------------------------------
    const int barTopY = kMenuBarHeight;
    const SDL_Rect topBar{ 0, barTopY, windowWidth, kTopBarHeight };
    if (lightTheme) SDL_SetRenderDrawColor(sdl, 238, 242, 248, 255);
    else SDL_SetRenderDrawColor(sdl, 26, 26, 26, 255);
    SDL_RenderFillRect(sdl, &topBar);
    if (lightTheme) SDL_SetRenderDrawColor(sdl, 198, 208, 222, 255);
    else SDL_SetRenderDrawColor(sdl, 48, 48, 48, 255);
    SDL_RenderDrawLine(sdl, 0, barTopY + kTopBarHeight - 1, windowWidth, barTopY + kTopBarHeight - 1);

    int x = 8;
    const int topY = barTopY + 4;
    const int topH = 26;

    struct SceneItem
    {
        int index;
        const char* label;
        int width;
    };
    const SceneItem scenes[] = {
        { 0, "Blank", 46 },
        { 1, "F1", 24 },
        { 2, "F2", 24 },
        { 3, "F3", 24 },
        { 4, "F4", 24 },
        { 5, "F5", 24 },
        { 6, "F6", 24 },
        { 7, "F7", 24 },
        { 8, "Chem", 42 },
        { 9, "EM", 28 },
        { 10, "Arena", 44 }
    };
    for (const SceneItem& item : scenes)
    {
        if (drawPillButton(sdl, SDL_Rect{ x, topY, item.width, topH }, item.label, state.activeSceneIndex == item.index, blue, true))
        {
            actions.requestedSceneIndex = item.index;
        }
        x += item.width + 3;
    }

    x += 8;
    SDL_SetRenderDrawColor(sdl, 54, 54, 54, 255);
    SDL_RenderDrawLine(sdl, x, barTopY + 6, x, barTopY + kTopBarHeight - 6);
    x += 10;

    if (drawPillButton(sdl, SDL_Rect{ x, topY, 56, topH }, state.paused ? "Play" : "Pause", true, state.paused ? green : amber, true))
    {
        actions.togglePause = true;
    }
    x += 60;

    if (drawPillButton(sdl, SDL_Rect{ x, topY, 46, topH }, "Step", false, blue, true))
    {
        actions.stepFrame = true;
    }
    x += 50;

    const bool slowMo = (state.timeScale < 0.99f);
    if (drawPillButton(sdl, SDL_Rect{ x, topY, 48, topH }, slowMo ? "0.25x" : "1.0x", slowMo, amber, true))
    {
        state.timeScale = slowMo ? 1.0f : 0.25f;
    }
    x += 52;

    if (drawPillButton(sdl, SDL_Rect{ x, topY, 48, topH }, "Reset", false, blue, true))
    {
        actions.resetScene = true;
    }
    x += 52;

    if (drawPillButton(sdl, SDL_Rect{ x, topY, 46, topH }, "Clear", false, SDL_Color{ 192, 68, 68, 255 }, true))
    {
        actions.clearScene = true;
    }
    x += 54;

    SDL_SetRenderDrawColor(sdl, 54, 54, 54, 255);
    SDL_RenderDrawLine(sdl, x, barTopY + 6, x, barTopY + kTopBarHeight - 6);
    x += 10;

    if (drawPillButton(sdl, SDL_Rect{ x, topY, 44, topH }, "Grid", state.showGrid, blue, true))
    {
        state.showGrid = !state.showGrid;
    }
    x += 48;

    if (drawPillButton(sdl, SDL_Rect{ x, topY, 62, topH }, "Contacts", state.drawContacts, green, true))
    {
        state.drawContacts = !state.drawContacts;
    }
    x += 66;

    if (drawPillButton(sdl, SDL_Rect{ x, topY, 44, topH }, "CCD", state.ccdEnabled, green, true))
    {
        state.ccdEnabled = !state.ccdEnabled;
        actions.solverConfigChanged = true;
    }
    x += 46;
    drawHelpBadge(
        sdl,
        x,
        topY + 5,
        "Continuous Collision Detection",
        "Sweeps high-speed objects across the frame to detect exact impact times and stop tunneling."
    );
    x += 22;

    // Scene Snapshot / Rewind + JSON Save / Open / Record toolbar group on right
    const int rightEdge = windowWidth - 8;
    if (x + 240 < rightEdge)
    {
        SDL_SetRenderDrawColor(sdl, 54, 54, 54, 255);
        SDL_RenderDrawLine(sdl, x, barTopY + 6, x, barTopY + kTopBarHeight - 6);
        x += 10;

        if (drawPillButton(sdl, SDL_Rect{ x, topY, 44, topH }, "Snap", false, blue, true))
        {
            actions.captureSnapshot = true;
        }
        x += 48;
        if (drawPillButton(sdl, SDL_Rect{ x, topY, 54, topH }, "Rewind", state.hasSnapshot, state.hasSnapshot ? amber : blue, true))
        {
            actions.restoreSnapshot = true;
        }
        x += 58;
        if (drawPillButton(sdl, SDL_Rect{ x, topY, 44, topH }, "Save", false, green, true))
        {
            actions.saveSceneFile = true;
        }
        x += 48;
        if (drawPillButton(sdl, SDL_Rect{ x, topY, 44, topH }, "Open", false, blue, true))
        {
            actions.loadSceneFile = true;
        }
        x += 48;

        if (x + 48 < rightEdge)
        {
            if (drawPillButton(
                    sdl,
                    SDL_Rect{ x, topY, 42, topH },
                    state.isRecordingReplay ? "Stop" : "Rec",
                    state.isRecordingReplay,
                    SDL_Color{ 205, 65, 72, 255 },
                    true
                ))
            {
                actions.toggleRecord = true;
            }
        }
    }

    // ---------------------------------------------------------------------
    // 1B. MULTI-SCENE WORKSPACE TAB BAR (y = kMenuBarHeight + kTopBarHeight .. kTopChromeHeight)
    // ---------------------------------------------------------------------
    renderWorkspaceTabBar(sdl, state, actions, kMenuBarHeight + kTopBarHeight);

    const int workspaceHeight = windowHeight - kTopChromeHeight - kBottomBarHeight;

    // ---------------------------------------------------------------------
    // 2. LEFT VERTICAL TOOL STRIP (x = 0 .. kLeftToolbarWidth)
    // ---------------------------------------------------------------------
    if (!state.leftToolbarCollapsed)
    {
        renderLeftToolDock(sdl, state, kTopChromeHeight, workspaceHeight);
    }

    // ---------------------------------------------------------------------
    // 3. RIGHT DOCK: OUTLINER + TABBED PROPERTIES
    // ---------------------------------------------------------------------
    if (!state.sidebarCollapsed)
    {
        const int dockX = windowWidth - kSidePanelWidth;
        const SDL_Rect sidePanel{
            dockX,
            kTopChromeHeight,
            kSidePanelWidth,
            workspaceHeight
        };
        if (lightTheme) SDL_SetRenderDrawColor(sdl, 240, 244, 249, 255);
        else SDL_SetRenderDrawColor(sdl, 34, 34, 34, 255);
        SDL_RenderFillRect(sdl, &sidePanel);
        if (lightTheme) SDL_SetRenderDrawColor(sdl, 186, 196, 212, 255);
        else SDL_SetRenderDrawColor(sdl, 50, 50, 50, 255);
        SDL_RenderDrawLine(sdl, dockX, kTopChromeHeight, dockX, kTopChromeHeight + workspaceHeight);

        const int outlinerH = state.outlinerExpanded ? kOutlinerExpandedHeight : kOutlinerHeight;
        renderSceneOutliner(
            sdl,
            state,
            actions,
            outlinerItems,
            dockX + 1,
            kTopChromeHeight,
            kSidePanelWidth - 1,
            outlinerH,
            bodyCount,
            softBodyCount
        );

        // Panel splitter bar
        const int splitY = kTopChromeHeight + outlinerH;
        const SDL_Rect splitter{ dockX + 1, splitY, kSidePanelWidth - 1, 4 };
        if (lightTheme) SDL_SetRenderDrawColor(sdl, 194, 204, 218, 255);
        else SDL_SetRenderDrawColor(sdl, 22, 22, 22, 255);
        SDL_RenderFillRect(sdl, &splitter);

        const int tabY = splitY + 4;
        const int tabH = 30;
        const int tabW = (kSidePanelWidth - 1) / 4;
        if (drawTabButton(sdl, SDL_Rect{ dockX + 1, tabY, tabW, tabH }, "Create", state.activeTab == StudioTab::Create)) state.activeTab = StudioTab::Create;
        if (drawTabButton(sdl, SDL_Rect{ dockX + 1 + tabW, tabY, tabW, tabH }, "Joints", state.activeTab == StudioTab::Joints)) state.activeTab = StudioTab::Joints;
        if (drawTabButton(sdl, SDL_Rect{ dockX + 1 + tabW * 2, tabY, tabW, tabH }, "World", state.activeTab == StudioTab::World)) state.activeTab = StudioTab::World;
        if (drawTabButton(sdl, SDL_Rect{ dockX + 1 + tabW * 3, tabY, (kSidePanelWidth - 1) - tabW * 3, tabH }, "Inspect", state.activeTab == StudioTab::Inspect)) state.activeTab = StudioTab::Inspect;

        if (state.activeTab != prevActiveTab)
        {
            propertiesScrollPx = 0;
        }

        const int propsTop = tabY + tabH;
        const int propsBottom = windowHeight - kBottomBarHeight;
        propertiesViewportRect = SDL_Rect{ dockX + 1, propsTop, kSidePanelWidth - 1, std::max(0, propsBottom - propsTop) };
        const int maxPropScroll = std::max(0, propertiesContentHeight - propertiesViewportRect.h);
        propertiesScrollPx = std::clamp(propertiesScrollPx, 0, maxPropScroll);

        SDL_RenderSetClipRect(sdl, &propertiesViewportRect);
        const int sx = dockX + 14;
        const int syBase = propsTop + 8;
        const int sy = syBase - propertiesScrollPx;
        const int sw = kSidePanelWidth - 28;
        int endY = sy;

        switch (state.activeTab)
        {
        case StudioTab::Joints:
            endY = renderJointsTab(sdl, state, actions, hasPendingJointAnchor, sx, sy, sw);
            break;
        case StudioTab::World:
            endY = renderWorldTab(sdl, state, actions, sx, sy, sw);
            break;
        case StudioTab::Inspect:
            endY = renderInspectTab(
                sdl,
                state,
                actions,
                selectedBody,
                selectedSoftBody,
                selectedThruster,
                selectedKinematicDriver,
                selectedGravityWell,
                selectedFluidVolume,
                stats,
                linearKE,
                angularKE,
                telemetry,
                sx,
                sy,
                sw
            );
            break;
        case StudioTab::Create:
        default:
            endY = renderCreateTab(sdl, state, actions, sx, sy, sw);
            break;
        }
        propertiesContentHeight = std::max(0, (endY + propertiesScrollPx) - propsTop);

        if (maxPropScroll > 0 && propertiesViewportRect.h > 20)
        {
            const int trackX = dockX + kSidePanelWidth - 5;
            const int trackY = propsTop + 4;
            const int trackH = propertiesViewportRect.h - 8;
            const float ratio = static_cast<float>(propertiesViewportRect.h) / static_cast<float>(propertiesContentHeight);
            const int thumbH = std::max(18, static_cast<int>(ratio * static_cast<float>(trackH)));
            const float norm = static_cast<float>(propertiesScrollPx) / static_cast<float>(maxPropScroll);
            const int thumbY = trackY + static_cast<int>(norm * static_cast<float>(trackH - thumbH));

            SDL_SetRenderDrawColor(sdl, 108, 114, 124, 210);
            const SDL_Rect pThumb{ trackX, thumbY, 3, thumbH };
            SDL_RenderFillRect(sdl, &pThumb);
        }
        SDL_RenderSetClipRect(sdl, nullptr);
    }

    // ---------------------------------------------------------------------
    // 4. VIEWPORT CORNER HUD & FLOATING REPLAY TRANSPORT
    // ---------------------------------------------------------------------
    const SDL_Rect canvas = getCanvasRect(windowWidth, windowHeight, state.leftToolbarCollapsed, state.sidebarCollapsed);
    renderViewportHudOverlay(sdl, canvas, state, bodyCount, softBodyCount, selectedBody, selectedSoftBody);
    renderHeatmapLegend(sdl, canvas, state);

    if (state.isRecordingReplay || state.replayFrameCount > 1)
    {
        const int barW = std::min(canvas.w - 32, 620);
        const int barH = 34;
        const int barX = canvas.x + (canvas.w - barW) / 2;
        const int barY = windowHeight - kBottomBarHeight - barH - 10;
        replayBarRect = SDL_Rect{ barX, barY, barW, barH };

        if (lightTheme) SDL_SetRenderDrawColor(sdl, 244, 247, 251, 242);
        else SDL_SetRenderDrawColor(sdl, 26, 26, 26, 240);
        SDL_RenderFillRect(sdl, &replayBarRect);
        SDL_SetRenderDrawColor(sdl, state.isRecordingReplay ? 205 : 71, state.isRecordingReplay ? 65 : 114, state.isRecordingReplay ? 72 : 179, 245);
        SDL_RenderDrawRect(sdl, &replayBarRect);

        int rx = barX + 8;
        const int ry = barY + 5;
        const SDL_Color crimson{ 205, 65, 72, 255 };
        if (drawPillButton(sdl, SDL_Rect{ rx, ry, 54, 24 }, state.isRecordingReplay ? "Stop" : "Rec", state.isRecordingReplay, crimson, true))
        {
            actions.toggleRecord = true;
        }
        rx += 60;

        if (state.isRecordingReplay)
        {
            const std::string recLabel =
                "REC  Frame " + std::to_string(state.replayFrameCount) +
                " / " + std::to_string(SimulationRecorder::kMaxReplayFrames) +
                "  (" + fmtFloat(state.replayCurrentTime, 2) + "s)";
            textRenderer.drawText(rx + 4, barY + 9, recLabel, SDL_Color{ 255, 155, 165, 255 }, TextStyle::Mono);
        }
        else if (state.replayFrameCount > 1)
        {
            if (drawPillButton(sdl, SDL_Rect{ rx, ry, 52, 24 }, state.replayPlaying ? "Pause" : "Play", state.replayPlaying, state.replayPlaying ? amber : green, true))
            {
                actions.toggleReplayPlay = true;
            }
            rx += 58;

            const std::string timeTag =
                std::to_string(state.replayCursor + 1) + "/" +
                std::to_string(state.replayFrameCount) + " (" +
                fmtFloat(state.replayCurrentTime, 2) + "s)";
            const int tagW = textRenderer.measureWidth(timeTag, TextStyle::Mono);
            const int exitW = 46;
            const int stripW = 48;
            const int trackX = rx + 4;
            const int trackW = std::max(60, (barX + barW - exitW - stripW - tagW - 28) - trackX);
            const SDL_Rect trackRect{ trackX, barY + 14, trackW, 6 };
            const SDL_Rect scrubHit{ trackX - 4, barY + 4, trackW + 8, 26 };

            if (lightTheme) SDL_SetRenderDrawColor(sdl, 204, 214, 228, 255);
            else SDL_SetRenderDrawColor(sdl, 52, 52, 52, 255);
            SDL_RenderFillRect(sdl, &trackRect);

            const std::size_t maxIdx = state.replayFrameCount - 1;
            const float norm = (maxIdx > 0)
                ? (static_cast<float>(state.replayCursor) / static_cast<float>(maxIdx))
                : 0.0f;
            const int fillW = static_cast<int>(norm * static_cast<float>(trackW));
            const SDL_Rect fillRect{ trackX, barY + 14, fillW, 6 };
            SDL_SetRenderDrawColor(sdl, 71, 114, 179, 255);
            SDL_RenderFillRect(sdl, &fillRect);

            const SDL_Rect thumb{ std::clamp(trackX + fillW - 5, trackX, trackX + trackW - 10), barY + 10, 10, 14 };
            SDL_SetRenderDrawColor(sdl, 235, 240, 248, 255);
            SDL_RenderFillRect(sdl, &thumb);

            if (mouseJustPressed && activeSliderId == 0 && isInside(scrubHit, mouseX, mouseY))
            {
                activeSliderId = 900;
            }
            if (activeSliderId == 900 && mouseDown && trackW > 0)
            {
                const float t = std::clamp(static_cast<float>(mouseX - trackX) / static_cast<float>(trackW), 0.0f, 1.0f);
                const std::size_t nextCursor = static_cast<std::size_t>(std::round(t * static_cast<float>(maxIdx)));
                if (nextCursor != state.replayCursor || !state.isReplaying)
                {
                    state.replayCursor = nextCursor;
                    actions.scrubReplay = true;
                }
            }

            const int tagX = trackX + trackW + 10;
            textRenderer.drawText(tagX, barY + 10, timeTag, lightTheme ? SDL_Color{ 44, 56, 72, 255 } : SDL_Color{ 195, 200, 208, 255 }, TextStyle::Mono);

            if (drawPillButton(sdl, SDL_Rect{ barX + barW - exitW - stripW - 14, ry, stripW, 24 }, "Strip", false, blue, true))
            {
                actions.exportReplayStrip = true;
            }
            if (drawPillButton(sdl, SDL_Rect{ barX + barW - exitW - 8, ry, exitW, 24 }, "Exit", false, crimson, true))
            {
                actions.exitReplay = true;
            }
        }
    }
    else if (canvas.w >= 320)
    {
        // Compact Floating Viewport Transport Pill (Play/Pause, Step, Speed, Snap, Rec)
        const int barW = std::min(canvas.w - 32, 304);
        const int barH = 32;
        const int barX = canvas.x + (canvas.w - barW) / 2;
        const int barY = windowHeight - kBottomBarHeight - barH - 10;
        replayBarRect = SDL_Rect{ barX, barY, barW, barH };

        SDL_SetRenderDrawBlendMode(sdl, SDL_BLENDMODE_BLEND);
        if (lightTheme) SDL_SetRenderDrawColor(sdl, 244, 247, 251, 236);
        else SDL_SetRenderDrawColor(sdl, 26, 26, 26, 232);
        SDL_RenderFillRect(sdl, &replayBarRect);
        if (lightTheme) SDL_SetRenderDrawColor(sdl, 174, 186, 204, 240);
        else SDL_SetRenderDrawColor(sdl, 62, 64, 70, 240);
        SDL_RenderDrawRect(sdl, &replayBarRect);

        int rx = barX + 8;
        const int ry = barY + 4;
        if (drawPillButton(sdl, SDL_Rect{ rx, ry, 58, 24 }, state.paused ? "Play" : "Pause", true, state.paused ? green : amber, true))
        {
            actions.togglePause = true;
        }
        rx += 62;

        if (drawPillButton(sdl, SDL_Rect{ rx, ry, 46, 24 }, "Step", false, blue, true))
        {
            actions.stepFrame = true;
        }
        rx += 50;

        const bool slowMoPill = (state.timeScale < 0.99f);
        if (drawPillButton(sdl, SDL_Rect{ rx, ry, 48, 24 }, slowMoPill ? "0.25x" : "1.0x", slowMoPill, amber, true))
        {
            state.timeScale = slowMoPill ? 1.0f : 0.25f;
        }
        rx += 52;

        if (drawPillButton(sdl, SDL_Rect{ rx, ry, 72, 24 }, state.snapToGrid ? "Snap ON" : "Snap 0.5", state.snapToGrid, blue, true))
        {
            state.snapToGrid = !state.snapToGrid;
        }
        rx += 76;

        if (drawPillButton(sdl, SDL_Rect{ rx, ry, 48, 24 }, "Rec", false, SDL_Color{ 205, 65, 72, 255 }, true))
        {
            actions.toggleRecord = true;
        }
    }

    renderPrefabShelf(sdl, canvas, state, actions);

    // ---------------------------------------------------------------------
    // 5. BOTTOM STATUS & KEYMAP BAR + DROPDOWN MENUS + HELP MODAL + TOOLTIPS
    // ---------------------------------------------------------------------
    renderBottomStatusBar(sdl, state, stats, linearKE, angularKE, bodyCount, softBodyCount, fps);
    renderActiveMenuDropdown(
        sdl,
        state,
        actions,
        selectedBody != nullptr || selectedSoftBody != nullptr,
        menuWasOpenAtFrameStart >= 0
    );
    renderHelpOverlayModal(sdl, actions, helpWasOpenAtFrameStart);
    renderTriggerGraphModal(
        sdl,
        state,
        actions,
        selectedBody,
        liveTriggerRules,
        triggerGraphWasOpenAtFrameStart
    );
    renderCommandPaletteModal(
        sdl,
        state,
        actions,
        selectedBody != nullptr || selectedSoftBody != nullptr,
        paletteWasOpenAtFrameStart
    );
    renderRadialPieMenu(sdl, state, actions, pieWasOpenAtFrameStart);
    renderTooltipOverlay(sdl);

    return actions;
}

void EditorUI::drawEmptyCanvasHint(
    SDL_Renderer* sdl,
    const SDL_Rect& canvasRect
) const
{
    const int cx = canvasRect.x + canvasRect.w / 2;
    const int cy = canvasRect.y + canvasRect.h / 2 - 42;

    auto drawCentered = [&](int y, const std::string& msg, SDL_Color col, TextStyle st)
    {
        const int w = textRenderer.measureWidth(msg, st);
        textRenderer.drawText(cx - w / 2, y, msg, col, st);
    };

    drawCentered(cy, "Empty Sandbox Arena", SDL_Color{ 170, 195, 232, 185 }, TextStyle::Header);
    drawCentered(cy + 24, "Left Strip: Pick a Tool  |  Right Dock: Create Shapes, Prefabs & Properties", SDL_Color{ 152, 158, 166, 175 }, TextStyle::Body);
    drawCentered(cy + 46, "Press T / N to toggle panels, or hover (?) icons for tooltips", SDL_Color{ 130, 136, 144, 165 }, TextStyle::Small);
}
