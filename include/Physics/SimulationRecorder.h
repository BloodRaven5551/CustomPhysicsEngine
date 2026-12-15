#pragma once

#include <cstddef>
#include <string>
#include <vector>

#include "Math/Vector2.h"
#include "Physics/PhysicsWorld.h"
#include "Physics/SceneSerializer.h"

/**
 * @brief Single fixed-step telemetry sample used for live oscilloscope plots.
 */
struct TelemetrySample
{
    float timeSeconds = 0.0f;
    float linearKE = 0.0f;
    float angularKE = 0.0f;
    float potentialEnergy = 0.0f;
    float totalEnergy = 0.0f;
    std::size_t activeContacts = 0;
    std::size_t sleepingBodies = 0;
    float maxPenetration = 0.0f;
};

struct ReplayBodyState
{
    Vector2 position;
    Vector2 velocity;
    float rotation = 0.0f;
    float angularVelocity = 0.0f;
    bool awake = true;
};

struct ReplayFrame
{
    float timeSeconds = 0.0f;
    std::vector<ReplayBodyState> bodies;
    std::vector<std::vector<Vector2>> softBodyPositions;
    std::vector<std::vector<Vector2>> softBodyPreviousPositions;
};

/**
 * @brief Records rolling mechanical-energy telemetry and compact frame-by-frame
 *        simulation replay timelines for scrubbing and post-mortem inspection.
 */
class SimulationRecorder
{
public:
    static constexpr std::size_t kMaxTelemetrySamples = 180;
    static constexpr std::size_t kMaxReplayFrames = 600;

private:
    std::vector<TelemetrySample> telemetryHistory;
    std::vector<ReplayFrame> replayFrames;
    std::string initialSceneJson;
    bool recording = false;

    static ReplayFrame buildFrame(const PhysicsWorld& world, float simTime);

public:
    void pushTelemetry(
        const PhysicsWorld& world,
        float simTime,
        const Vector2& referencePoint = Vector2(0.0f, 12.0f)
    );
    void clearTelemetry();
    const std::vector<TelemetrySample>& getTelemetry() const;

    void startRecording(
        const PhysicsWorld& world,
        const std::vector<SceneSurfaceTag>& surfaceTags = {}
    );
    bool captureFrame(const PhysicsWorld& world, float simTime);
    void stopRecording();
    void clearReplay();

    bool isRecording() const;
    bool hasReplay() const;
    std::size_t getFrameCount() const;
    const std::string& getInitialSceneJson() const;
    const ReplayFrame& getFrame(std::size_t index) const;

    bool applyFrameToWorld(std::size_t index, PhysicsWorld& world) const;
};
