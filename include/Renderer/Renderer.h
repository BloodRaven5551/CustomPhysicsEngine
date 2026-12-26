#pragma once

#ifndef SDL_MAIN_HANDLED
#define SDL_MAIN_HANDLED
#endif

#include <string>
#include <vector>
#include <SDL.h>

#include "Collision/PlaneCollider.h"
#include "Math/Vector2.h"
#include "Physics/DistanceJoint.h"
#include "Physics/GearJoint.h"
#include "Physics/PhysicsWorld.h"
#include "Physics/PrismaticJoint.h"
#include "Physics/PulleyJoint.h"
#include "Physics/RevoluteJoint.h"
#include "Physics/RigidBody.h"
#include "Physics/SoftBody.h"
#include "Physics/WeldJoint.h"
#include "Physics/WheelJoint.h"
#include "Renderer/VFXSystem.h"

struct RenderOptions
{
    bool drawBroadPhaseAABBs = false;
    bool drawVelocityVectors = false;
    bool highlightSleepingBodies = true;
    bool drawCenterMarkers = false;
    bool drawContacts = true;
    int heatmapMode = 0; // 0=Off, 1=Speed, 2=Temperature, 3=Kinetic Energy, 4=Sleep/Motion
};

class Renderer
{
private:
    SDL_Window* window;
    SDL_Renderer* sdlRenderer;
    bool ownsSdlInit;

    int windowWidth;
    int windowHeight;
    float pixelsPerUnit;
    Vector2 cameraOffset;

    RenderOptions options;

    SDL_Color getBodyColor(const RigidBody& body) const;

    void drawFilledCircle(
        const Vector2& worldCenter,
        float radius,
        SDL_Color fillColor
    ) const;

    void drawCircleBody(const RigidBody& body, SDL_Color fillColor) const;
    void drawAABBBody(const RigidBody& body, SDL_Color fillColor) const;
    void drawOBBBody(const RigidBody& body, SDL_Color fillColor) const;
    void drawPolygonBody(const RigidBody& body, SDL_Color fillColor) const;
    void drawCapsuleBody(const RigidBody& body, SDL_Color fillColor) const;
    void drawCompoundBody(const RigidBody& body, SDL_Color fillColor) const;
    void drawChainBody(const RigidBody& body, SDL_Color fillColor) const;

    void drawBroadPhaseOverlay(const RigidBody& body) const;
    void drawVelocityOverlay(const RigidBody& body) const;
    void drawCenterOverlay(const RigidBody& body) const;

public:
    Renderer(
        const std::string& title,
        int width,
        int height,
        float pixelsPerUnit = 50.0f
    );
    ~Renderer();

    Renderer(const Renderer&) = delete;
    Renderer& operator=(const Renderer&) = delete;

    void beginFrame(
        Uint8 red = 25,
        Uint8 green = 25,
        Uint8 blue = 25
    ) const;
    void endFrame() const;

    void setWindowTitle(const std::string& title) const;
    void drawStatusOverlay(
        int activePresetIndex,
        int presetCount,
        bool ccdEnabled,
        bool paused,
        ColliderType spawnType
    ) const;

    void drawPlane(
        const PlaneCollider& plane,
        SDL_Color color = SDL_Color{ 160, 160, 160, 255 }
    ) const;

    void drawBody(const RigidBody& body) const;
    void drawDistanceJoint(const DistanceJoint& joint) const;
    void drawRevoluteJoint(const RevoluteJoint& joint) const;
    void drawWeldJoint(const WeldJoint& joint) const;
    void drawPrismaticJoint(const PrismaticJoint& joint) const;
    void drawPulleyJoint(const PulleyJoint& joint) const;
    void drawGearJoint(const GearJoint& joint) const;
    void drawWheelJoint(const WheelJoint& joint) const;
    void drawSoftBody(const SoftBody& softBody) const;
    void drawFluidVolume(
        const PhysicsWorld::FluidVolume& volume,
        float animTimeSeconds = 0.0f
    ) const;
    void drawFluidVolumeSelection(
        const PhysicsWorld::FluidVolume& volume
    ) const;
    void drawTerrainSketchPreview(
        const std::vector<Vector2>& points,
        const Vector2* cursorWorld = nullptr,
        bool closedLoop = false
    ) const;
    void drawSliceLinePreview(
        const Vector2& startWorld,
        const Vector2& endWorld,
        float alphaFactor = 1.0f
    ) const;
    void drawCutJointRemnant(const PhysicsWorld::CutJointRemnant& remnant) const;
    void drawSPHFluid(const SPHFluid& sph, float animTimeSeconds = 0.0f) const;
    void drawMagneticField(
        const PhysicsWorld::MagneticField& field,
        float animTimeSeconds = 0.0f,
        bool selected = false
    ) const;
    void drawChargeBadge(const RigidBody& body) const;
    void drawCoulombLinks(const PhysicsWorld& world) const;
    void drawPortalPair(
        const PhysicsWorld::PortalPair& portal,
        float animTimeSeconds = 0.0f
    ) const;
    void drawTimeZone(
        const PhysicsWorld::TimeZone& zone,
        float animTimeSeconds = 0.0f
    ) const;
    void drawThermalOverlay(
        const RigidBody& body,
        float animTimeSeconds = 0.0f
    ) const;
    void drawTriggerWire(
        const PhysicsWorld::TriggerRule& rule,
        float animTimeSeconds = 0.0f
    ) const;
    void drawVFX(const VFXSystem& vfx, bool drawTrails = true, bool drawParticles = true) const;
    void drawThruster(
        const PhysicsWorld::BodyThruster& thruster,
        float animTimeSeconds = 0.0f
    ) const;
    void drawGravityWell(
        const PhysicsWorld::GravityWell& well
    ) const;
    void drawStageDecoupler(
        const PhysicsWorld::StageDecoupler& decoupler
    ) const;
    void drawOrbitPrediction(
        const PhysicsWorld::OrbitPrediction& prediction
    ) const;
    void drawKinematicDriverPath(
        const PhysicsWorld::KinematicDriver& driver,
        bool selected = false
    ) const;
    void drawContactGizmos(
        const std::vector<PhysicsWorld::ContactDebugInfo>& contacts
    ) const;
    void drawDragTether(
        const Vector2& bodyAnchor,
        const Vector2& cursorWorld
    ) const;
    void drawSelectionHighlight(const RigidBody& body) const;
    void drawSoftBodySelectionHighlight(const SoftBody& softBody) const;
    enum class GizmoMode : int
    {
        Compact = 0,
        Move = 1,
        Rotate = 2,
        Scale = 3
    };

    void drawTransformGizmo(
        const Vector2& centerWorld,
        const Vector2& rotateWorld,
        const Vector2& resizeWorld,
        bool rotateActive = false,
        bool resizeActive = false,
        GizmoMode mode = GizmoMode::Compact,
        float gizmoRadius = 0.85f,
        int moveAxisActive = 0 // 0=none, 1=X, 2=Y, 3=XY
    ) const;

    static void getMoveGizmoHandles(
        const Vector2& centerWorld,
        float axisLength,
        Vector2& outXEndWorld,
        Vector2& outYEndWorld
    );

    static void getBodyGizmoHandles(
        const RigidBody& body,
        Vector2& outRotateWorld,
        Vector2& outResizeWorld
    );
    static void getSoftBodyGizmoHandles(
        const SoftBody& softBody,
        float displayRotationRadians,
        Vector2& outRotateWorld,
        Vector2& outResizeWorld,
        Vector2& outCenterWorld
    );
    void drawLaunchPreview(
        const Vector2& originWorld,
        const Vector2& velocityWorld
    ) const;
    void drawLaunchTrajectory(
        const Vector2& originWorld,
        const Vector2& velocityWorld,
        const Vector2& gravity
    ) const;
    void drawWorldGrid(
        const SDL_Rect& canvasRect,
        float minorStepMeters = 0.5f,
        float majorStepMeters = 1.0f,
        bool lightMode = false
    ) const;
    void drawShockwaveRing(
        const Vector2& centerWorld,
        float radiusMeters,
        float alphaFactor
    ) const;
    void drawAcousticRipple(
        const Vector2& centerWorld,
        float radiusMeters,
        float alphaFactor,
        SDL_Color color
    ) const;
    void drawFieldCursor(
        const Vector2& centerWorld,
        float radiusMeters,
        bool attractive
    ) const;
    void drawLineWorld(
        const Vector2& a,
        const Vector2& b,
        SDL_Color color
    ) const;
    void drawRaycast(
        const Vector2& start,
        const Vector2& end,
        const RaycastHit& hit
    ) const;

    void setViewportClip(const SDL_Rect* clipRect) const;
    SDL_Renderer* getSDLRenderer() const;
    SDL_Window* getSDLWindow() const;
    int getWindowWidth() const;
    int getWindowHeight() const;
    void syncWindowSize();
    bool isFullscreen() const;
    void setFullscreen(bool fullscreen);
    bool isMaximized() const;
    void toggleMaximize();

    Vector2 worldToScreen(const Vector2& worldPos) const;
    Vector2 screenToWorld(int screenX, int screenY) const;

    void setPixelsPerUnit(float scale);
    float getPixelsPerUnit() const;

    void setCameraOffset(const Vector2& offset);
    Vector2 getCameraOffset() const;

    RenderOptions& getOptions();
    const RenderOptions& getOptions() const;
};
