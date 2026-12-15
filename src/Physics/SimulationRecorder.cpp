#include "Physics/SimulationRecorder.h"

#include <algorithm>

void SimulationRecorder::pushTelemetry(
    const PhysicsWorld& world,
    float simTime,
    const Vector2& referencePoint
)
{
    TelemetrySample sample;
    sample.timeSeconds = simTime;

    const Vector2 gravity = world.getGravity();
    for (const RigidBody* body : world.getBodies())
    {
        if (body == nullptr || !body->isDynamic())
        {
            continue;
        }
        const float mass = body->getMass();
        sample.linearKE += 0.5f * mass * body->getVelocity().squaredMagnitude();
        const float w = body->getAngularVelocity();
        sample.angularKE += 0.5f * body->getMomentOfInertia() * w * w;
        sample.potentialEnergy += -mass * gravity.dot(body->getPosition() - referencePoint);
    }
    sample.totalEnergy = sample.linearKE + sample.angularKE + sample.potentialEnergy;

    const PhysicsWorld::StepStats& stats = world.getLastStepStats();
    sample.activeContacts = stats.activeContactCount;
    sample.sleepingBodies = stats.sleepingBodyCount;
    sample.maxPenetration = stats.maxPenetration;

    if (telemetryHistory.size() >= kMaxTelemetrySamples)
    {
        telemetryHistory.erase(telemetryHistory.begin());
    }
    telemetryHistory.push_back(sample);
}

void SimulationRecorder::clearTelemetry()
{
    telemetryHistory.clear();
}

const std::vector<TelemetrySample>& SimulationRecorder::getTelemetry() const
{
    return telemetryHistory;
}

ReplayFrame SimulationRecorder::buildFrame(const PhysicsWorld& world, float simTime)
{
    ReplayFrame frame;
    frame.timeSeconds = simTime;

    const auto& bodies = world.getBodies();
    frame.bodies.reserve(bodies.size());
    for (const RigidBody* body : bodies)
    {
        if (body == nullptr)
        {
            frame.bodies.push_back(ReplayBodyState{});
            continue;
        }
        frame.bodies.push_back(ReplayBodyState{
            body->getPosition(),
            body->getVelocity(),
            body->getRotation(),
            body->getAngularVelocity(),
            body->isAwake()
        });
    }

    const auto& softs = world.getSoftBodies();
    frame.softBodyPositions.reserve(softs.size());
    frame.softBodyPreviousPositions.reserve(softs.size());
    for (const SoftBody* sb : softs)
    {
        std::vector<Vector2> posList;
        std::vector<Vector2> prevList;
        if (sb != nullptr)
        {
            const auto& particles = sb->getParticles();
            posList.reserve(particles.size());
            prevList.reserve(particles.size());
            for (const SoftBodyParticle& p : particles)
            {
                posList.push_back(p.position);
                prevList.push_back(p.previousPosition);
            }
        }
        frame.softBodyPositions.push_back(std::move(posList));
        frame.softBodyPreviousPositions.push_back(std::move(prevList));
    }

    return frame;
}

void SimulationRecorder::startRecording(
    const PhysicsWorld& world,
    const std::vector<SceneSurfaceTag>& surfaceTags
)
{
    replayFrames.clear();
    replayFrames.reserve(kMaxReplayFrames);
    initialSceneJson = SceneSerializer::serializeToJson(world, surfaceTags);
    replayFrames.push_back(buildFrame(world, 0.0f));
    recording = true;
}

bool SimulationRecorder::captureFrame(const PhysicsWorld& world, float simTime)
{
    if (!recording || replayFrames.size() >= kMaxReplayFrames)
    {
        recording = false;
        return false;
    }
    replayFrames.push_back(buildFrame(world, simTime));
    if (replayFrames.size() >= kMaxReplayFrames)
    {
        recording = false;
    }
    return true;
}

void SimulationRecorder::stopRecording()
{
    recording = false;
}

void SimulationRecorder::clearReplay()
{
    recording = false;
    replayFrames.clear();
    initialSceneJson.clear();
}

bool SimulationRecorder::isRecording() const
{
    return recording;
}

bool SimulationRecorder::hasReplay() const
{
    return !replayFrames.empty();
}

std::size_t SimulationRecorder::getFrameCount() const
{
    return replayFrames.size();
}

const std::string& SimulationRecorder::getInitialSceneJson() const
{
    return initialSceneJson;
}

const ReplayFrame& SimulationRecorder::getFrame(std::size_t index) const
{
    return replayFrames.at(index);
}

bool SimulationRecorder::applyFrameToWorld(std::size_t index, PhysicsWorld& world) const
{
    if (index >= replayFrames.size())
    {
        return false;
    }

    const ReplayFrame& frame = replayFrames[index];
    const auto& bodies = world.getBodies();
    const std::size_t bodyCount = std::min(bodies.size(), frame.bodies.size());
    for (std::size_t i = 0; i < bodyCount; ++i)
    {
        RigidBody* b = bodies[i];
        if (b == nullptr)
        {
            continue;
        }
        const ReplayBodyState& state = frame.bodies[i];
        b->setPosition(state.position);
        b->setRotation(state.rotation);
        if (!b->isStatic())
        {
            b->setVelocity(state.velocity);
            b->setAngularVelocity(state.angularVelocity);
            b->setAwake(state.awake);
        }
    }

    const auto& softs = world.getSoftBodies();
    const std::size_t softCount = std::min(softs.size(), frame.softBodyPositions.size());
    for (std::size_t s = 0; s < softCount; ++s)
    {
        SoftBody* sb = softs[s];
        if (sb == nullptr)
        {
            continue;
        }
        auto& particles = sb->getParticles();
        const auto& posList = frame.softBodyPositions[s];
        const auto& prevList = frame.softBodyPreviousPositions[s];
        const std::size_t pCount = std::min(particles.size(), posList.size());
        for (std::size_t p = 0; p < pCount; ++p)
        {
            particles[p].position = posList[p];
            if (p < prevList.size())
            {
                particles[p].previousPosition = prevList[p];
            }
        }
    }

    return true;
}
