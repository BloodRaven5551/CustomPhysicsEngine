#pragma once

#include <array>
#include <cstdint>
#include <string>
#include <vector>
#include <SDL.h>

#include "Physics/PhysicsWorld.h"
#include "Physics/RigidBody.h"
#include "Physics/SimulationRecorder.h"
#include "Physics/SoftBody.h"
#include "Renderer/TextRenderer.h"

enum class StudioTab : int
{
    Create = 0,
    Joints = 1,
    World = 2,
    Inspect = 3
};

enum class JointsSubMode : int
{
    Constraints = 0,
    ForceFields = 1
};

enum class InspectSubMode : int
{
    Properties = 0,
    Telemetry = 1
};

enum class PrefabPlacementType : int
{
    None = 0,
    SoftRing = 1,
    ClothSheet = 2,
    Rope = 3,
    CrateTower = 4,
    TerrainBowl = 5,
    ConveyorBelt = 6,
    OneWayPlatform = 7,
    PlanetWell = 8,
    TwoStageRocket = 9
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
    Inspect = 8,
    Move = 9,
    Rotate = 10,
    Scale = 11,
    SketchTerrain = 12,
    Slice = 13,
    PourFluid = 14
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
    BodyType bodyType = BodyType::Dynamic;
    bool isBullet = false;
    bool isSensor = false;
    bool fracturable = false;
    bool sticky = false;
    bool tearableSoft = false;
    float mass = 1.5f;
    float restitution = 0.35f;
    float friction = 0.35f;
    float scale = 1.0f;
    float angleDeg = 0.0f;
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
    float maxForce = 0.0f;
};

struct ForceFieldConfig
{
    float strength = 85.0f;
    float radius = 4.5f;
};

struct WorkspaceTabInfo
{
    std::string title;
    bool dirty = false;
};

enum class OutlinerItemKind : int
{
    CollectionHeader = 0,
    RigidBody = 1,
    SoftBody = 2,
    Joint = 3,
    Fluid = 4
};

struct OutlinerEntry
{
    OutlinerItemKind kind = OutlinerItemKind::RigidBody;
    int collectionId = 0; // 0=Rigid, 1=Soft, 2=Joints, 3=Fluids (when CollectionHeader)
    std::uintptr_t handle = 0;
    std::string label;
    std::string tag;
    bool selected = false;
    bool awake = true;
    bool canSleepToggle = false;
    bool canDelete = false;
};

struct EditorViewState
{
    int activeSceneIndex = 0; // 0 = Blank Canvas, 1..6 = Presets F1..F6
    int sphMaterial = 0;      // 0=Water, 1=Oil, 2=Lava, 3=Sand
    std::size_t sphParticleCount = 0;
    float coulombConstant = 25.0f;
    std::size_t magneticFieldCount = 0;
    float magneticFieldStrength = 2.5f;
    std::size_t portalPairCount = 0;
    std::size_t timeZoneCount = 0;
    float newTimeZoneScale = 0.25f;
    std::size_t triggerRuleCount = 0;
    bool playModeEnabled = false;
    bool armIKFollowCursor = false;
    bool vfxEnabled = true;
    bool motionTrailsEnabled = true;
    bool cameraTrackSelected = false;
    bool lightMode = false;
    int accentColorIndex = 0; // 0=Blue, 1=Amber, 2=Teal, 3=Rose, 4=Violet
    int heatmapMode = 0;      // 0=Off, 1=Speed, 2=Temperature, 3=KE, 4=Sleep/Motion
    bool showPrefabShelf = false;
    bool audioEnabled = true;
    bool showSoundRipples = true;
    bool audioDeviceAvailable = true;
    float masterVolume = 0.72f;
    std::array<bool, 8> audioEventMuted{};
    std::array<std::string, 8> audioCustomPaths{};
    std::vector<WorkspaceTabInfo> workspaceTabs;
    int activeWorkspaceTabIndex = 0;
    std::string currentScenePath;
    StudioTab activeTab = StudioTab::Create;
    JointsSubMode jointsSubMode = JointsSubMode::Constraints;
    InspectSubMode inspectSubMode = InspectSubMode::Properties;
    WorkbenchTool activeTool = WorkbenchTool::Drag;
    PrefabPlacementType pendingPrefab = PrefabPlacementType::None;

    bool leftToolbarCollapsed = false;
    bool sidebarCollapsed = false;
    bool advancedSpawnOpen = false;
    bool outlinerExpanded = false;
    bool outlinerShowRigid = true;
    bool outlinerShowSoft = true;
    bool outlinerShowJoints = true;
    bool outlinerShowFluids = true;

    bool paused = false;
    float timeScale = 1.0f;
    bool arenaBoundsEnabled = true;

    bool ccdEnabled = true;
    bool warmStartingEnabled = true;
    bool sleepingEnabled = true;
    int solverIterations = 10;
    int positionIterations = 4;

    bool showGrid = true;
    bool snapToGrid = false;
    bool raycastLaserEnabled = false;
    bool drawContacts = true;
    bool drawBroadPhaseAABBs = false;
    bool drawVelocityVectors = false;
    bool drawCenterMarkers = false;
    bool highlightSleepingBodies = true;
    bool drawOrbitPredictions = true;

    bool sketchOneSided = false;
    bool sketchClosedLoop = false;
    float sketchEdgeRadius = 0.04f;

    Vector2 gravity = Vector2(0.0f, 9.8f);
    float cameraZoom = 1.0f;
    Vector2 cameraCenterWorld = Vector2(10.0f, 6.0f);
    float selectedThrusterForce = 28.0f;
    float selectedConveyorSpeed = 0.0f;
    bool selectedOneWayPlatform = false;
    float selectedMass = 1.5f;
    float selectedSize = 0.5f;
    float selectedPosX = 0.0f;
    float selectedPosY = 0.0f;
    float selectedAngleDeg = 0.0f;
    float selectedWidth = 1.0f;
    float selectedHeight = 0.72f;
    float selectedScale = 1.0f;
    int selectedPolySides = 5;

    float softPosX = 0.0f;
    float softPosY = 0.0f;
    float softAngleDeg = 0.0f;
    float softScale = 1.0f;
    float softPressure = 1.0f;
    bool hasSnapshot = false;
    bool canUndo = false;
    bool canRedo = false;
    bool hasClipboard = false;

    bool isRecordingReplay = false;
    bool isReplaying = false;
    bool replayPlaying = false;
    std::size_t replayFrameCount = 0;
    std::size_t replayCursor = 0;
    float replayCurrentTime = 0.0f;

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
    bool toggleFullscreen = false;
    bool wakeAllBodies = false;

    bool spawnSoftRing = false;
    bool spawnCloth = false;
    bool spawnRope = false;
    bool spawnTower = false;
    bool spawnTerrainBowl = false;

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

    bool resetCamera = false;
    bool frameAll = false;
    bool frameSelected = false;
    bool toggleSelectedThruster = false;
    int triggerRocketStage = 0;
    bool toggleSelectedGravityWell = false;
    bool toggleSelectedDecoupler = false;
    int selectedDecouplerStage = 2;
    bool commitTerrainSketch = false;
    bool clearTerrainSketch = false;
    bool deleteSelectedFluidVolume = false;
    bool applyCollisionFilter = false;
    CollisionFilter newCollisionFilter;
    bool shatterSelectedBody = false;
    bool detachSelectedSticky = false;
    bool spawnWaterPool = false;
    bool spawnWindTunnel = false;
    bool clearFluids = false;
    bool emitSPHPool = false;
    bool clearSPHParticles = false;
    bool spawnMagneticFieldPos = false;
    bool spawnMagneticFieldNeg = false;
    bool clearMagneticFields = false;
    bool magneticConfigChanged = false;
    bool spawnPortalPair = false;
    bool clearPortalPairs = false;
    bool spawnSlowMoZone = false;
    bool spawnFastFwdZone = false;
    bool clearTimeZones = false;
    bool spawnExplosiveBarrel = false;
    bool igniteSelectedBody = false;
    bool detonateSelectedBody = false;
    bool wireSpaceJumpSelected = false;
    bool wireSpaceBlastSelected = false;
    bool wireTimerStage2 = false;
    bool clearTriggerRules = false;
    int addTriggerRulePreset = -1;
    int deleteTriggerRuleIndex = -1;
    int rewireTriggerSourceIndex = -1;
    int rewireTriggerTargetIndex = -1;
    int bindTriggerSourceBodyIndex = -1;
    int bindTriggerTargetBodyIndex = -1;
    bool bindTriggerClearBody = false;
    bool spawnRagdollTemplate = false;
    bool spawnRoverTemplate = false;
    bool spawnRobotArmTemplate = false;
    bool spawnRocketTemplate = false;
    int dropShelfPrefabId = -1;
    int dropShelfScreenX = 0;
    int dropShelfScreenY = 0;
    bool clearVFX = false;
    bool exportCSV = false;

    bool captureSnapshot = false;
    bool restoreSnapshot = false;
    bool saveSceneFile = false;
    bool saveSceneAsFile = false;
    bool loadSceneFile = false;
    int switchWorkspaceTab = -1;
    bool newBlankWorkspaceTab = false;
    int closeWorkspaceTab = -1;
    bool undo = false;
    bool redo = false;
    bool copySelected = false;
    bool pasteClipboard = false;
    bool spawnConveyorBelt = false;
    bool spawnOneWayPlatform = false;
    bool toggleSelectedOneWay = false;
    bool conveyorSpeedChanged = false;

    int kinematicModeRequested = -1;
    bool kinematicAddWaypoint = false;
    bool kinematicPopWaypoint = false;
    bool kinematicResetProgress = false;
    bool kinematicPresetSpanX = false;

    bool toggleRecord = false;
    bool scrubReplay = false;
    bool toggleReplayPlay = false;
    bool exitReplay = false;
    bool captureScreenshot = false;
    bool exportReplayStrip = false;
    bool audioSettingsChanged = false;
    int previewSoundEvent = -1;
    int importSoundEvent = -1;
    int resetSoundEvent = -1;
    int toggleMuteSoundEvent = -1;
    bool importSelectedSound = false;
    bool previewSelectedSound = false;
    bool resetSelectedSound = false;

    int requestedSelectedShape = -1;
    bool selectedMassChanged = false;
    bool selectedSizeChanged = false;
    bool selectedPolySidesChanged = false;
    bool selectedTransformChanged = false;
    bool selectedScaleChanged = false;
    bool softTransformChanged = false;
    bool softScaleChanged = false;
    bool deleteSelectedSoftBody = false;
    bool deleteSelectedAny = false;
    bool selectNextBody = false;
    bool deselectAll = false;
    int quickSpawnShape = -1;
    float nudgeSelectedRotateDeg = 0.0f;
    float nudgeSelectedScaleFactor = 1.0f;
    bool quitApplication = false;

    OutlinerItemKind outlinerSelectKind = OutlinerItemKind::RigidBody;
    std::uintptr_t outlinerSelectHandle = 0;
    std::uintptr_t outlinerToggleWakeHandle = 0;
    OutlinerItemKind outlinerDeleteKind = OutlinerItemKind::RigidBody;
    std::uintptr_t outlinerDeleteHandle = 0;
};

class EditorUI
{
public:
    static constexpr int kDefaultWindowWidth = 1280;
    static constexpr int kDefaultWindowHeight = 760;
    static constexpr int kMenuBarHeight = 26;
    static constexpr int kTopBarHeight = 34;
    static constexpr int kTabBarHeight = 26;
    static constexpr int kTopChromeHeight = kMenuBarHeight + kTopBarHeight + kTabBarHeight;
    static constexpr int kLeftToolbarWidth = 46;
    static constexpr int kSidePanelWidth = 308;
    static constexpr int kBottomBarHeight = 24;
    static constexpr int kOutlinerHeight = 132;
    static constexpr int kOutlinerExpandedHeight = 224;

private:
    struct PendingTooltip
    {
        bool active = false;
        int anchorX = 0;
        int anchorY = 0;
        std::string title;
        std::string body;
    };

    TextRenderer textRenderer;

    int windowWidth = kDefaultWindowWidth;
    int windowHeight = kDefaultWindowHeight;
    bool leftToolbarCollapsed = false;
    bool sidebarCollapsed = false;

    int mouseX = 0;
    int mouseY = 0;
    bool mouseDown = false;
    bool mouseJustPressed = false;
    bool mouseJustReleased = false;
    int activeSliderId = 0;
    SDL_Rect replayBarRect{ 0, 0, 0, 0 };
    SDL_Rect outlinerListRect{ 0, 0, 0, 0 };
    int outlinerScrollPx = 0;
    int outlinerContentHeight = 0;

    SDL_Rect propertiesViewportRect{ 0, 0, 0, 0 };
    int propertiesScrollPx = 0;
    int propertiesContentHeight = 0;

    int openMenuIndex = -1;
    int openMenuAnchorX = 0;
    SDL_Rect openMenuDropRect{ 0, 0, 0, 0 };
    bool showHelpOverlay = false;
    int helpOverlayPage = 0;
    SDL_Rect helpModalRect{ 0, 0, 0, 0 };
    bool commandPaletteOpen = false;
    std::string commandPaletteQuery;
    int commandPaletteSelectedIndex = 0;
    int commandPaletteScrollOffset = 0;
    bool commandPaletteExecuteRequested = false;
    int commandPaletteLastResultCount = 0;
    SDL_Rect commandPaletteModalRect{ 0, 0, 0, 0 };
    SDL_Rect commandPaletteListRect{ 0, 0, 0, 0 };
    bool triggerGraphOpen = false;
    int triggerGraphScrollPx = 0;
    int triggerGraphContentHeight = 0;
    int triggerGraphDragFromRule = -1;
    SDL_Rect triggerGraphModalRect{ 0, 0, 0, 0 };
    SDL_Rect triggerGraphCanvasRect{ 0, 0, 0, 0 };
    bool radialPieOpen = false;
    bool radialPieKeyHeld = false;
    int radialPieCenterX = 0;
    int radialPieCenterY = 0;
    int radialPieHoveredSlice = -1;
    bool radialPieExecuteRequested = false;
    int draggingShelfPrefabId = -1;
    int shelfDragStartX = 0;
    int shelfDragStartY = 0;
    bool shelfPosInitialized = false;
    int shelfPosX = 0;
    int shelfPosY = 0;
    int shelfWidth = 592;
    int shelfHeight = 76;
    bool shelfMoving = false;
    bool shelfResizing = false;
    int shelfMoveOffsetX = 0;
    int shelfMoveOffsetY = 0;
    int shelfResizeStartX = 0;
    int shelfResizeStartY = 0;
    int shelfResizeStartW = 0;
    int shelfResizeStartH = 0;
    int shelfScrollPx = 0;
    int shelfContentHeight = 0;
    SDL_Rect prefabShelfRect{ 0, 0, 0, 0 };
    SDL_Rect prefabShelfContentRect{ 0, 0, 0, 0 };
    std::uintptr_t sparkBodyKey = 0;
    std::vector<float> sparkSpeed;
    std::vector<float> sparkTemp;
    std::vector<float> sparkAlt;
    mutable bool lightTheme = false;
    mutable int accentIndex = 0;

    SDL_Color accentColor() const;

    PendingTooltip activeTooltip;

    bool isInside(const SDL_Rect& rect, int x, int y) const;

    void queueTooltip(
        int anchorX,
        int anchorY,
        const std::string& title,
        const std::string& body
    );

    void drawHelpBadge(
        SDL_Renderer* sdl,
        int x,
        int y,
        const std::string& title,
        const std::string& body
    );

    void drawSectionLabel(
        SDL_Renderer* sdl,
        int x,
        int y,
        int w,
        const std::string& title,
        const std::string& helpTitle = "",
        const std::string& helpBody = ""
    );

    void drawGuideBox(
        SDL_Renderer* sdl,
        int x,
        int y,
        int w,
        const std::string& line1,
        const std::string& line2,
        SDL_Color accent = SDL_Color{ 59, 130, 246, 255 }
    ) const;

    bool drawPillButton(
        SDL_Renderer* sdl,
        const SDL_Rect& rect,
        const std::string& label,
        bool active,
        SDL_Color activeFill = SDL_Color{ 46, 124, 246, 255 },
        bool compact = false
    ) const;

    bool drawTabButton(
        SDL_Renderer* sdl,
        const SDL_Rect& rect,
        const std::string& label,
        bool active
    ) const;

    bool drawSwitchRow(
        SDL_Renderer* sdl,
        int x,
        int y,
        int w,
        const std::string& label,
        bool& value,
        const std::string& helpTitle = "",
        const std::string& helpBody = "",
        SDL_Color onColor = SDL_Color{ 52, 211, 153, 255 }
    );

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
        const std::string& helpTitle = "",
        const std::string& helpBody = ""
    );

    void renderTooltipOverlay(SDL_Renderer* sdl) const;

    int renderCreateTab(
        SDL_Renderer* sdl,
        EditorViewState& state,
        EditorActions& actions,
        int sx,
        int sy,
        int sw
    );

    int renderJointsTab(
        SDL_Renderer* sdl,
        EditorViewState& state,
        EditorActions& actions,
        bool hasPendingJointAnchor,
        int sx,
        int sy,
        int sw
    );

    int renderWorldTab(
        SDL_Renderer* sdl,
        EditorViewState& state,
        EditorActions& actions,
        int sx,
        int sy,
        int sw
    );

    int renderInspectTab(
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
    );

    void renderLeftToolDock(
        SDL_Renderer* sdl,
        EditorViewState& state,
        int topY,
        int height
    );

    void drawToolIcon(
        SDL_Renderer* sdl,
        WorkbenchTool tool,
        const SDL_Rect& btn,
        SDL_Color col
    ) const;

    void renderTopMenuBar(
        SDL_Renderer* sdl,
        EditorViewState& state,
        EditorActions& actions,
        bool isFullscreen
    );

    void renderActiveMenuDropdown(
        SDL_Renderer* sdl,
        EditorViewState& state,
        EditorActions& actions,
        bool hasSelection,
        bool canDismissOnClickOutside
    );

    void renderHelpOverlayModal(
        SDL_Renderer* sdl,
        EditorActions& actions,
        bool canDismissOnClickOutside
    );

    void openCommandPalette();
    void closeCommandPalette();
    void renderCommandPaletteModal(
        SDL_Renderer* sdl,
        EditorViewState& state,
        EditorActions& actions,
        bool hasSelection,
        bool canDismissOnClickOutside
    );

    void openRadialPieAtCursor();
    void closeRadialPie();
    void renderRadialPieMenu(
        SDL_Renderer* sdl,
        EditorViewState& state,
        EditorActions& actions,
        bool canDismissOnClickOutside
    );

    void drawPrefabMiniIcon(
        SDL_Renderer* sdl,
        int prefabId,
        const SDL_Rect& box,
        SDL_Color col
    ) const;

    void renderPrefabShelf(
        SDL_Renderer* sdl,
        const SDL_Rect& canvas,
        EditorViewState& state,
        EditorActions& actions
    );

    void renderTriggerGraphModal(
        SDL_Renderer* sdl,
        EditorViewState& state,
        EditorActions& actions,
        RigidBody* selectedBody,
        const std::vector<PhysicsWorld::TriggerRule*>* triggerRules,
        bool canDismissOnClickOutside
    );

    void renderWorkspaceTabBar(
        SDL_Renderer* sdl,
        const EditorViewState& state,
        EditorActions& actions,
        int topY
    ) const;

    void renderSceneOutliner(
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
    );

    void renderViewportHudOverlay(
        SDL_Renderer* sdl,
        const SDL_Rect& canvas,
        const EditorViewState& state,
        std::size_t bodyCount,
        std::size_t softBodyCount,
        RigidBody* selectedBody,
        SoftBody* selectedSoftBody
    ) const;

    void renderHeatmapLegend(
        SDL_Renderer* sdl,
        const SDL_Rect& canvas,
        const EditorViewState& state
    ) const;

    void renderBottomStatusBar(
        SDL_Renderer* sdl,
        const EditorViewState& state,
        const PhysicsWorld::StepStats& stats,
        float linearKE,
        float angularKE,
        std::size_t bodyCount,
        std::size_t softBodyCount,
        float fps
    ) const;

public:
    static SDL_Rect getCanvasRect(
        int winWidth,
        int winHeight,
        bool leftToolbarCollapsed,
        bool rightSidebarCollapsed
    );

    void init(SDL_Renderer* sdl);
    void shutdown();

    const TextRenderer& getTextRenderer() const;

    void handleEvent(const SDL_Event& event);
    void endFrame();

    bool isPointerOverUI(int x, int y) const;
    bool isPointerCaptured() const;
    bool isSliderActive() const { return activeSliderId != 0; }
    bool isCommandPaletteOpen() const { return commandPaletteOpen; }
    bool isTriggerGraphOpen() const { return triggerGraphOpen; }
    bool isRadialPieOpen() const { return radialPieOpen; }
    bool hasBlockingOverlay() const { return openMenuIndex >= 0 || showHelpOverlay || commandPaletteOpen || triggerGraphOpen || radialPieOpen; }

    EditorActions render(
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
        const std::vector<PhysicsWorld::TriggerRule*>* liveTriggerRules = nullptr
    );

    void drawEmptyCanvasHint(
        SDL_Renderer* sdl,
        const SDL_Rect& canvasRect
    ) const;
};
