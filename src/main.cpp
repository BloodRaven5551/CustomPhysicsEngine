#include <algorithm>
#include <iostream>
#include <memory>
#include <vector>

#include "Physics/PhysicsDiagnostics.h"
#include "Physics/PhysicsWorld.h"
#include "Renderer/Renderer.h"

namespace
{
    void printControls()
    {
        std::cout
            << "\nControls:\n"
            << "  Space       : Pause / Resume\n"
            << "  N           : Step one frame (when paused)\n"
            << "  R           : Reset scene\n"
            << "  B           : Toggle Broad-Phase AABBs\n"
            << "  V           : Toggle Velocity vectors\n"
            << "  C           : Toggle Center-of-mass markers\n"
            << "  S           : Toggle Sleeping body highlight\n"
            << "  K           : Toggle Contact points & normals\n"
            << "  1/2/3/4     : Select spawn shape (Circle / OBB / Pentagon / Capsule)\n"
            << "  Left Drag   : Grab & drag dynamic body (empty space spawns)\n"
            << "  Right Click : Spawn selected shape at cursor\n\n";
    }

    void printDiagnostics(
        const std::vector<RigidBody>& bodies,
        const PhysicsWorld::StepStats& stats
    )
    {
        std::cout << "\n========== SIMULATION DIAGNOSTICS ==========\n";
        std::cout << "Kinetic Energy: "
                  << PhysicsDiagnostics::getTotalKineticEnergy(bodies)
                  << " J\n";
        std::cout << "Maximum Linear Speed: "
                  << PhysicsDiagnostics::getMaximumLinearSpeed(bodies)
                  << " m/s\n";
        std::cout << "Maximum Angular Speed: "
                  << PhysicsDiagnostics::getMaximumAngularSpeed(bodies)
                  << " rad/s\n";
        std::cout << "Broad-Phase Candidate Pairs: "
                  << stats.broadPhasePairCount << "\n";
        std::cout << "Active Contacts: "
                  << stats.activeContactCount
                  << " (Warm-Started: " << stats.warmStartedContactCount << ")\n";
        std::cout << "Sleeping Dynamic Bodies: "
                  << stats.sleepingBodyCount << "\n";
        std::cout << "Max Penetration: "
                  << stats.maxPenetration
                  << " m (Avg: " << stats.averagePenetration << " m)\n";
        std::cout << "============================================\n";
    }

    void setupDemoScene(
        PhysicsWorld& world,
        std::vector<RigidBody>& bodies,
        std::vector<DistanceJoint>& distanceJoints,
        std::vector<RevoluteJoint>& revoluteJoints,
        std::vector<WeldJoint>& weldJoints,
        std::vector<PrismaticJoint>& prismaticJoints,
        PlaneCollider& floor,
        PlaneCollider& leftWall,
        PlaneCollider& rightWall
    )
    {
        world = PhysicsWorld();
        world.setGravity(Vector2(0.0f, 9.8f));

        world.addPlane(&floor);
        world.addPlane(&leftWall);
        world.addPlane(&rightWall);

        distanceJoints.clear();
        distanceJoints.reserve(16);
        revoluteJoints.clear();
        revoluteJoints.reserve(16);
        weldJoints.clear();
        weldJoints.reserve(16);
        prismaticJoints.clear();
        prismaticJoints.reserve(16);

        bodies.clear();
        bodies.reserve(256);

        // Static AABB platform (left) and static tilted OBB ramp (right).
        bodies.emplace_back(
            0.0f,
            Vector2(5.5f, 7.8f),
            AABBCollider(2.4f, 0.35f),
            0.3f
        );
        bodies.emplace_back(
            0.0f,
            Vector2(14.5f, 8.6f),
            OBBCollider(2.8f, 0.3f),
            -0.25f,
            0.3f
        );
        bodies.back().getMaterial().setStaticFriction(0.7f);
        bodies.back().getMaterial().setDynamicFriction(0.5f);

        // Vertical stack of 3 dynamic OBB crates on the left platform.
        const OBBCollider crateShape(0.6f, 0.5f);
        for (int i = 0; i < 3; ++i)
        {
            bodies.emplace_back(
                1.5f,
                Vector2(5.0f, 6.9f - static_cast<float>(i) * 1.1f),
                crateShape,
                0.0f,
                0.1f
            );
            bodies.back().getMaterial().setStaticFriction(0.8f);
            bodies.back().getMaterial().setDynamicFriction(0.6f);
            bodies.back().setLinearDamping(0.05f);
            bodies.back().setAngularDamping(0.25f);
        }

        // Sliding OBB crate on the floor.
        bodies.emplace_back(
            2.0f,
            Vector2(11.0f, 11.4f),
            OBBCollider(0.75f, 0.6f),
            0.0f,
            0.2f
        );
        bodies.back().setVelocity(Vector2(-3.0f, 0.0f));
        bodies.back().getMaterial().setStaticFriction(0.5f);
        bodies.back().getMaterial().setDynamicFriction(0.3f);
        bodies.back().setLinearDamping(0.05f);
        bodies.back().setAngularDamping(0.25f);

        // Dynamic rotating OBB boxes dropping onto the ramp, floor, and stack.
        const OBBCollider obbBox(0.65f, 0.35f);
        const float obbStartX[] = { 15.2f, 13.6f, 7.2f };
        const float obbStartY[] = { 4.0f, 5.2f, 2.2f };
        const float obbAngles[] = { 0.35f, -0.45f, 0.55f };

        for (int i = 0; i < 3; ++i)
        {
            bodies.emplace_back(
                1.2f,
                Vector2(obbStartX[i], obbStartY[i]),
                obbBox,
                obbAngles[i],
                0.2f
            );
            bodies.back().getMaterial().setStaticFriction(0.7f);
            bodies.back().getMaterial().setDynamicFriction(0.5f);
            bodies.back().setLinearDamping(0.05f);
            bodies.back().setAngularDamping(0.3f);
        }

        // Circles dropping onto platform corners, ramp, crates, and floor.
        const Vector2 circlePositions[] = {
            Vector2(7.6f, 3.8f),
            Vector2(5.7f, 2.0f),
            Vector2(12.2f, 3.0f),
            Vector2(14.8f, 2.5f),
            Vector2(16.4f, 4.8f),
            Vector2(9.2f, 1.5f)
        };

        for (int i = 0; i < 6; ++i)
        {
            bodies.emplace_back(1.0f, circlePositions[i], 0.5f, 0.4f);
            bodies.back().getMaterial().setStaticFriction(0.7f);
            bodies.back().getMaterial().setDynamicFriction(0.5f);
            bodies.back().getMaterial().setRollingResistance(0.02f);
            bodies.back().setLinearDamping(0.05f);
            bodies.back().setAngularDamping(0.2f);
        }

        bodies[9].setVelocity(Vector2(-1.2f, 0.0f));
        bodies[11].setVelocity(Vector2(1.0f, 0.0f));

        // Static convex triangle wedge + dynamic pentagon and hexagon.
        const PolygonCollider wedge({
            Vector2(-1.4f, 0.6f),
            Vector2(1.4f, 0.6f),
            Vector2(-0.4f, -0.5f)
        });
        bodies.emplace_back(0.0f, Vector2(9.2f, 11.633f), wedge, 0.0f, 0.3f);
        bodies.back().getMaterial().setStaticFriction(0.7f);
        bodies.back().getMaterial().setDynamicFriction(0.5f);

        const PolygonCollider pentagon = PolygonCollider::makeRegular(5, 0.55f);
        bodies.emplace_back(1.4f, Vector2(9.8f, 3.5f), pentagon, 0.25f, 0.25f);
        bodies.back().getMaterial().setStaticFriction(0.7f);
        bodies.back().getMaterial().setDynamicFriction(0.5f);
        bodies.back().setLinearDamping(0.05f);
        bodies.back().setAngularDamping(0.25f);

        const PolygonCollider hexagon = PolygonCollider::makeRegular(6, 0.5f);
        bodies.emplace_back(1.3f, Vector2(3.1f, 3.0f), hexagon, 0.1f, 0.25f);
        bodies.back().getMaterial().setStaticFriction(0.7f);
        bodies.back().getMaterial().setDynamicFriction(0.5f);
        bodies.back().setLinearDamping(0.05f);
        bodies.back().setAngularDamping(0.25f);

        // Dynamic capsules dropping onto the ramp and floor.
        const CapsuleCollider capsuleShape(0.32f, 0.55f);
        bodies.emplace_back(1.2f, Vector2(14.0f, 2.2f), capsuleShape, 0.6f, 0.25f);
        bodies.back().getMaterial().setStaticFriction(0.6f);
        bodies.back().getMaterial().setDynamicFriction(0.4f);
        bodies.back().setLinearDamping(0.05f);
        bodies.back().setAngularDamping(0.2f);

        bodies.emplace_back(1.2f, Vector2(4.2f, 1.8f), capsuleShape, 1.5708f, 0.2f);
        bodies.back().getMaterial().setStaticFriction(0.7f);
        bodies.back().getMaterial().setDynamicFriction(0.5f);
        bodies.back().setLinearDamping(0.05f);
        bodies.back().setAngularDamping(0.2f);

        // Coil spring DistanceJoint suspending a dynamic OBB weight from a ceiling pin.
        const std::size_t springAnchorIndex = bodies.size();
        bodies.emplace_back(0.0f, Vector2(11.0f, 1.0f), 0.16f, 0.2f);
        const std::size_t springBobIndex = bodies.size();
        bodies.emplace_back(
            1.2f,
            Vector2(11.6f, 2.3f),
            OBBCollider(0.45f, 0.3f),
            -0.2f,
            0.2f
        );
        bodies.back().setLinearDamping(0.15f);
        bodies.back().setAngularDamping(0.25f);

        // Chaotic double pendulum connected by two RevoluteJoints.
        const std::size_t hingeAnchorIndex = bodies.size();
        bodies.emplace_back(0.0f, Vector2(16.8f, 1.2f), 0.14f, 0.2f);
        const std::size_t upperArmIndex = bodies.size();
        bodies.emplace_back(
            1.2f,
            Vector2(16.8f, 1.75f),
            OBBCollider(0.13f, 0.55f),
            0.0f,
            0.2f
        );
        bodies.back().setLinearDamping(0.35f);
        bodies.back().setAngularDamping(0.35f);
        const std::size_t lowerArmIndex = bodies.size();
        bodies.emplace_back(
            1.0f,
            Vector2(16.8f, 2.75f),
            OBBCollider(0.11f, 0.45f),
            0.0f,
            0.2f
        );
        bodies.back().setVelocity(Vector2(-3.2f, 0.0f));
        bodies.back().setLinearDamping(0.35f);
        bodies.back().setAngularDamping(0.35f);

        for (RigidBody& body : bodies)
        {
            world.addBody(&body);
        }

        distanceJoints.emplace_back(
            &bodies[springAnchorIndex],
            &bodies[springBobIndex],
            Vector2(11.0f, 1.0f),
            Vector2(11.6f, 2.3f),
            2.2f,
            0.25f,
            true
        );
        distanceJoints.back().setRestLength(1.0f);
        world.addDistanceJoint(&distanceJoints.back());

        revoluteJoints.emplace_back(
            &bodies[hingeAnchorIndex],
            &bodies[upperArmIndex],
            Vector2(16.8f, 1.2f),
            false
        );
        world.addRevoluteJoint(&revoluteJoints.back());

        revoluteJoints.emplace_back(
            &bodies[upperArmIndex],
            &bodies[lowerArmIndex],
            Vector2(16.8f, 2.3f),
            false
        );
        world.addRevoluteJoint(&revoluteJoints.back());

        // Tilted PrismaticJoint rail with travel limits in the upper-left corner.
        const std::size_t railAnchorIndex = bodies.size();
        bodies.emplace_back(0.0f, Vector2(1.6f, 0.9f), 0.14f, 0.2f);
        const std::size_t sliderBoxIndex = bodies.size();
        bodies.emplace_back(
            1.2f,
            Vector2(1.6f, 0.9f),
            OBBCollider(0.35f, 0.22f),
            0.34f,
            0.2f
        );
        bodies.back().setLinearDamping(0.35f);
        world.addBody(&bodies[railAnchorIndex]);
        world.addBody(&bodies[sliderBoxIndex]);

        prismaticJoints.emplace_back(
            &bodies[railAnchorIndex],
            &bodies[sliderBoxIndex],
            Vector2(1.6f, 0.9f),
            Vector2(0.94f, 0.34f),
            false
        );
        prismaticJoints.back().setLimits(0.0f, 1.5f);
        prismaticJoints.back().enableLimit(true);
        world.addPrismaticJoint(&prismaticJoints.back());
    }

    void spawnShapeAt(
        PhysicsWorld& world,
        std::vector<RigidBody>& bodies,
        ColliderType shapeType,
        const Vector2& worldPos
    )
    {
        if (bodies.size() >= bodies.capacity())
        {
            return;
        }

        switch (shapeType)
        {
        case ColliderType::OBB:
            bodies.emplace_back(1.2f, worldPos, OBBCollider(0.55f, 0.35f), 0.3f, 0.25f);
            break;
        case ColliderType::Polygon:
            bodies.emplace_back(
                1.3f,
                worldPos,
                PolygonCollider::makeRegular(5, 0.5f),
                0.2f,
                0.25f
            );
            break;
        case ColliderType::Capsule:
            bodies.emplace_back(
                1.2f,
                worldPos,
                CapsuleCollider(0.3f, 0.5f),
                0.4f,
                0.25f
            );
            break;
        case ColliderType::Circle:
        default:
            bodies.emplace_back(1.0f, worldPos, 0.45f, 0.4f);
            bodies.back().getMaterial().setRollingResistance(0.02f);
            break;
        }

        bodies.back().getMaterial().setStaticFriction(0.7f);
        bodies.back().getMaterial().setDynamicFriction(0.5f);
        bodies.back().setLinearDamping(0.05f);
        bodies.back().setAngularDamping(0.25f);
        world.addBody(&bodies.back());
    }
}

int main()
{
    try
    {
        Renderer renderer(
            "Custom Physics Engine - Circle, AABB, OBB, Polygon & Capsule Simulation",
            1000,
            700,
            50.0f
        );

        PlaneCollider floor(Vector2(0.0f, -1.0f), -12.0f, 0.2f, 0.8f, 0.6f);
        PlaneCollider leftWall(Vector2(1.0f, 0.0f), 1.0f, 0.2f, 0.8f, 0.6f);
        PlaneCollider rightWall(Vector2(-1.0f, 0.0f), -19.0f, 0.2f, 0.8f, 0.6f);

        PhysicsWorld world;
        std::vector<RigidBody> bodies;
        std::vector<DistanceJoint> distanceJoints;
        std::vector<RevoluteJoint> revoluteJoints;
        std::vector<WeldJoint> weldJoints;
        std::vector<PrismaticJoint> prismaticJoints;
        setupDemoScene(
            world,
            bodies,
            distanceJoints,
            revoluteJoints,
            weldJoints,
            prismaticJoints,
            floor,
            leftWall,
            rightWall
        );
        printControls();

        Uint64 previousTime = SDL_GetPerformanceCounter();
        float diagnosticTimer = 0.0f;
        bool paused = false;
        ColliderType spawnType = ColliderType::Circle;

        RigidBody mouseAnchor(0.0f, Vector2(0.0f, 0.0f), 0.05f);
        std::unique_ptr<DistanceJoint> dragJoint;

        auto releaseDrag = [&]()
        {
            if (dragJoint)
            {
                world.removeDistanceJoint(dragJoint.get());
                dragJoint.reset();
            }
        };

        bool running = true;
        SDL_Event event;

        while (running)
        {
            while (SDL_PollEvent(&event))
            {
                if (event.type == SDL_QUIT)
                {
                    running = false;
                }
                else if (event.type == SDL_KEYDOWN)
                {
                    RenderOptions& opts = renderer.getOptions();
                    switch (event.key.keysym.sym)
                    {
                    case SDLK_SPACE:
                        paused = !paused;
                        break;
                    case SDLK_n:
                        if (paused)
                        {
                            world.update(1.0f / 60.0f);
                            printDiagnostics(bodies, world.getLastStepStats());
                        }
                        break;
                    case SDLK_r:
                        releaseDrag();
                        setupDemoScene(
                            world,
                            bodies,
                            distanceJoints,
                            revoluteJoints,
                            weldJoints,
                            prismaticJoints,
                            floor,
                            leftWall,
                            rightWall
                        );
                        diagnosticTimer = 0.0f;
                        break;
                    case SDLK_b:
                        opts.drawBroadPhaseAABBs = !opts.drawBroadPhaseAABBs;
                        break;
                    case SDLK_v:
                        opts.drawVelocityVectors = !opts.drawVelocityVectors;
                        break;
                    case SDLK_c:
                        opts.drawCenterMarkers = !opts.drawCenterMarkers;
                        break;
                    case SDLK_s:
                        opts.highlightSleepingBodies = !opts.highlightSleepingBodies;
                        break;
                    case SDLK_k:
                        opts.drawContacts = !opts.drawContacts;
                        break;
                    case SDLK_1:
                        spawnType = ColliderType::Circle;
                        break;
                    case SDLK_2:
                        spawnType = ColliderType::OBB;
                        break;
                    case SDLK_3:
                        spawnType = ColliderType::Polygon;
                        break;
                    case SDLK_4:
                        spawnType = ColliderType::Capsule;
                        break;
                    default:
                        break;
                    }
                }
                else if (event.type == SDL_MOUSEBUTTONDOWN)
                {
                    const Vector2 worldPos = renderer.screenToWorld(
                        event.button.x,
                        event.button.y
                    );

                    if (event.button.button == SDL_BUTTON_LEFT)
                    {
                        RigidBody* pickedBody = world.findBodyAtPoint(worldPos);
                        if (pickedBody != nullptr)
                        {
                            releaseDrag();
                            mouseAnchor.setPosition(worldPos);
                            pickedBody->setAwake(true);

                            dragJoint = std::make_unique<DistanceJoint>(
                                &mouseAnchor,
                                pickedBody,
                                worldPos,
                                worldPos,
                                4.5f,
                                0.7f,
                                true
                            );
                            dragJoint->setRestLength(0.0f);
                            world.addDistanceJoint(dragJoint.get());
                        }
                        else
                        {
                            spawnShapeAt(world, bodies, spawnType, worldPos);
                        }
                    }
                    else if (event.button.button == SDL_BUTTON_RIGHT)
                    {
                        spawnShapeAt(world, bodies, spawnType, worldPos);
                    }
                }
                else if (event.type == SDL_MOUSEMOTION && dragJoint)
                {
                    const Vector2 worldPos = renderer.screenToWorld(
                        event.motion.x,
                        event.motion.y
                    );
                    mouseAnchor.setPosition(worldPos);
                    dragJoint->getBodyB()->setAwake(true);
                }
                else if (event.type == SDL_MOUSEBUTTONUP &&
                         event.button.button == SDL_BUTTON_LEFT)
                {
                    releaseDrag();
                }
            }

            const Uint64 currentTime = SDL_GetPerformanceCounter();
            float deltaTime = static_cast<float>(
                currentTime - previousTime
            ) / SDL_GetPerformanceFrequency();
            previousTime = currentTime;

            if (deltaTime > 0.05f)
            {
                deltaTime = 0.05f;
            }

            if (!paused)
            {
                world.step(deltaTime);

                diagnosticTimer += deltaTime;
                if (diagnosticTimer >= 1.0f)
                {
                    diagnosticTimer = 0.0f;
                    printDiagnostics(bodies, world.getLastStepStats());
                }
            }

            renderer.beginFrame();
            renderer.drawPlane(floor);
            renderer.drawPlane(leftWall);
            renderer.drawPlane(rightWall);

            for (const RigidBody& body : bodies)
            {
                renderer.drawBody(body);
            }

            for (const DistanceJoint& joint : distanceJoints)
            {
                renderer.drawDistanceJoint(joint);
            }

            for (const RevoluteJoint& joint : revoluteJoints)
            {
                renderer.drawRevoluteJoint(joint);
            }

            for (const WeldJoint& joint : weldJoints)
            {
                renderer.drawWeldJoint(joint);
            }

            for (const PrismaticJoint& joint : prismaticJoints)
            {
                renderer.drawPrismaticJoint(joint);
            }

            renderer.drawContactGizmos(world.getLastContactDebugInfo());

            if (dragJoint)
            {
                renderer.drawDragTether(
                    dragJoint->getWorldAnchorB(),
                    dragJoint->getWorldAnchorA()
                );
            }

            renderer.endFrame();
            SDL_Delay(1);
        }
    }
    catch (const std::exception& error)
    {
        std::cerr << error.what() << std::endl;
        return 1;
    }

    return 0;
}
