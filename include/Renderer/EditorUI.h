#pragma once

#include <cstdint>
#include <string>
#include <SDL.h>

#include "Physics/PhysicsWorld.h"
#include "Physics/RigidBody.h"
#include "Renderer/TextRenderer.h"

enum class StudioTab : int
{
    Create = 0,
    Joints = 1,
    World = 2,
    Inspect = 3
};

enum class WorkbenchTool : int
{
    Drag = 0,
    Spawn = 1,
    Launch = 2,
    Measure = 3,
    Blast = 4,
    Vortex = 5,
    Repel = 6,
    BuildJoint = 7,
    Inspect = 8
};

enum class JointBuildType : int
{
    Distance = 0,
    Revolute = 1,
    Weld = 2,
    Prismatic = 3,
    Wheel = 4,
    PinWorld = 5
};

enum class SpawnPresetShape : int
{
    Circle = 0,
    BoxOBB = 1,
    Polygon = 2,
    Capsule = 3,
    CompoundL = 4,
    Platform = 5
};

struct SpawnConfig
{
    SpawnPresetShape shape = SpawnPresetShape::Circle;
    bool isStatic = false;
    bool isBullet = false;
    bool isSensor = false;
    float mass = 1.5f;
    float restitution = 0.35f;
    float friction = 0.35f;
    float scale = 1.0f;
    int polygonSides = 5;
    float initialSpin = 0.0f;
};

struct JointBuildConfig
{
    JointBuildType type = JointBuildType::Distance;
    bool enableMotor = false;
    bool collideConnected = false;
    float frequencyHz = 3.5f;
    float motorSpeed = 4.0f;
};

struct ForceFieldConfig
{
    float strength = 85.0f;
    float radius = 4.5f;
};

struct EditorViewState
{
    int activeSceneIndex = 0; // 0 = Blank Canvas, 1..5 = Presets F1..F5
    StudioTab activeTab = StudioTab::Create;
    WorkbenchTool activeTool = WorkbenchTool::Drag;

    bool paused = false;
    float timeScale = 1.0f;
    bool arenaBoundsEnabled = true;

    bool ccdEnabled = true;
    bool warmStartingEnabled = true;
    bool sleepingEnabled = true;
    int solverIterations = 10;
    int positionIterations = 4;

    bool showGrid = true;
    bool raycastLaserEnabled = false;
    bool drawContacts = true;
    bool drawBroadPhaseAABBs = false;
    bool drawVelocityVectors = false;
    bool drawCenterMarkers = false;
    bool highlightSleepingBodies = true;

    Vector2 gravity = Vector2(0.0f, 9.8f);
    SpawnConfig spawn;
    JointBuildConfig jointBuild;
    ForceFieldConfig forceField;
};

struct EditorActions
{
    int requestedSceneIndex = -1;
    bool togglePause = false;
    bool stepFrame = false;
    bool resetScene = false;
    bool clearScene = false;
    bool wakeAllBodies = false;

    bool spawnSoftRing = false;
    bool spawnCloth = false;
    bool spawnRope = false;
    bool spawnTower = false;

    bool gravityChanged = false;
    bool solverConfigChanged = false;
    bool boundsChanged = false;

    bool cancelPendingJoint = false;
    bool deleteSelectedBody = false;
    bool duplicateSelectedBody = false;
    bool zeroSelectedVelocity = false;
    bool nudgeSelectedUp = false;
    bool toggleSelectedSleep = false;
    bool selectLatestBody = false;
};

class EditorUI
{
public:
    static constexpr int kWindowWidth = 1440;
    static constexpr int kWindowHeight = 840;
    static constexpr int kTopBarHeight = 46;
    static constexpr int kSidePanelWidth = 324;

private:
    TextRenderer textRenderer;

    int mouseX = 0;
    int mouseY = 0;
    bool mouseDown = false;
    bool mouseJustPressed = false;
    bool mouseJustReleased = false;
    int activeSliderId = 0;

    bool isInside(const SDL_Rect& rect, int x, int y) const;

    void drawCard(
        SDL_Renderer* sdl,
        int x,
        int y,
        int w,
        int h,
        const std::string& title
    ) const;

    bool drawTabButton(
        SDL_Renderer* sdl,
        const SDL_Rect& rect,
        const std::string& label,
        bool active
    ) const;

    bool drawButton(
        SDL_Renderer* sdl,
        const SDL_Rect& rect,
        const std::string& label,
        bool active,
        SDL_Color accentColor = SDL_Color{ 59, 158, 255, 255 },
        bool compact = false
    ) const;

    bool drawSwitchRow(
        SDL_Renderer* sdl,
        int x,
        int y,
        int w,
        const std::string& label,
        bool& value,
        SDL_Color onColor = SDL_Color{ 52, 211, 153, 255 }
    ) const;

    bool drawSlider(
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
        int precision = 2,
        bool enabled = true,
        SDL_Color fillColor = SDL_Color{ 59, 158, 255, 255 }
    );

    void renderCreateTab(
        SDL_Renderer* sdl,
        EditorViewState& state,
        EditorActions& actions,
        int sx,
        int sy,
        int sw
    );

    void renderJointsTab(
        SDL_Renderer* sdl,
        EditorViewState& state,
        EditorActions& actions,
        bool hasPendingJointAnchor,
        int sx,
        int sy,
        int sw
    );

    void renderWorldTab(
        SDL_Renderer* sdl,
        EditorViewState& state,
        EditorActions& actions,
        int sx,
        int sy,
        int sw
    );

    void renderInspectTab(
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
    );

public:
    static SDL_Rect getCanvasRect();

    void init(SDL_Renderer* sdl);
    void shutdown();

    const TextRenderer& getTextRenderer() const;

    void handleEvent(const SDL_Event& event);
    void endFrame();

    bool isPointerOverUI(int x, int y) const;
    bool isPointerCaptured() const;

    EditorActions render(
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
    );

    void drawEmptyCanvasHint(SDL_Renderer* sdl) const;
};
