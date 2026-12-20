#include "Physics/PhysicsAssembler.h"

#include <algorithm>
#include <cmath>

namespace
{
    constexpr float kPi = 3.14159265358979323846f;

    float wrapAngle(float a)
    {
        while (a > kPi) a -= 2.0f * kPi;
        while (a < -kPi) a += 2.0f * kPi;
        return a;
    }

    void setupJointLimits(RevoluteJoint& j, float lower, float upper, float brakeTorque = 1.2f)
    {
        j.enableLimit(true);
        j.setLimits(lower, upper);
        // Gentle viscous damping motor keeps limbs realistic rather than floppy
        j.enableMotor(true);
        j.setMotorSpeed(0.0f);
        j.setMaxMotorTorque(brakeTorque);
    }
}

TwoBoneIKSolution PhysicsAssembler::solveTwoBoneIK(
    const Vector2& shoulderPos,
    float length1,
    float length2,
    const Vector2& targetPos,
    bool elbowUp
)
{
    TwoBoneIKSolution out;
    const float l1 = std::max(0.1f, length1);
    const float l2 = std::max(0.1f, length2);

    const Vector2 diff = targetPos - shoulderPos;
    const float rawDist = diff.magnitude();
    const float minReach = std::fabs(l1 - l2) + 0.05f;
    const float maxReach = (l1 + l2) - 0.02f;
    out.reachable = (rawDist >= minReach && rawDist <= maxReach);

    const float dist = std::clamp(rawDist, minReach, maxReach);
    const float baseAngle = (rawDist > 1e-5f) ? std::atan2(diff.y, diff.x) : 0.0f;

    const float cosElbow = std::clamp(
        (dist * dist - l1 * l1 - l2 * l2) / (2.0f * l1 * l2),
        -1.0f,
        1.0f
    );
    const float sign = elbowUp ? -1.0f : 1.0f;
    const float elbow = sign * std::acos(cosElbow);

    const float k1 = l1 + l2 * std::cos(elbow);
    const float k2 = l2 * std::sin(elbow);
    const float shoulder = baseAngle - std::atan2(k2, k1);

    out.shoulderAngle = wrapAngle(shoulder);
    out.elbowAngle = wrapAngle(elbow);
    return out;
}

void PhysicsAssembler::updateRoboticArmIK(
    RoboticArmHandle& arm,
    float gain,
    float maxSpeed
)
{
    if (!arm.ikEnabled ||
        arm.base == nullptr ||
        arm.upperArm == nullptr ||
        arm.foreArm == nullptr ||
        arm.shoulderJoint == nullptr ||
        arm.elbowJoint == nullptr)
    {
        return;
    }

    const Vector2 shoulderWorld = arm.shoulderJoint->getWorldAnchorA();
    const TwoBoneIKSolution sol = solveTwoBoneIK(
        shoulderWorld,
        arm.length1,
        arm.length2,
        arm.target,
        arm.elbowUp
    );

    const float curShoulder = arm.upperArm->getRotation();
    const float curElbow = arm.foreArm->getRotation() - curShoulder;
    const float err1 = wrapAngle(sol.shoulderAngle - curShoulder);
    const float err2 = wrapAngle(sol.elbowAngle - curElbow);

    arm.shoulderJoint->enableMotor(true);
    arm.shoulderJoint->setMaxMotorTorque(220.0f);
    arm.shoulderJoint->setMotorSpeed(std::clamp(err1 * gain, -maxSpeed, maxSpeed));

    arm.elbowJoint->enableMotor(true);
    arm.elbowJoint->setMaxMotorTorque(180.0f);
    arm.elbowJoint->setMotorSpeed(std::clamp(err2 * gain, -maxSpeed, maxSpeed));
}

RagdollHandle PhysicsAssembler::spawnRagdoll(
    PhysicsWorld& world,
    std::vector<RigidBody>& bodyStorage,
    std::vector<RevoluteJoint>& revStorage,
    const Vector2& origin,
    float scale
)
{
    RagdollHandle h;
    if (bodyStorage.size() + 11 > bodyStorage.capacity() ||
        revStorage.size() + 10 > revStorage.capacity())
    {
        return h;
    }

    const float s = std::clamp(scale, 0.4f, 2.5f);
    auto pushBody = [&](RigidBody body) -> RigidBody*
    {
        body.getMaterial().setStaticFriction(0.6f);
        body.getMaterial().setDynamicFriction(0.45f);
        body.setLinearDamping(0.08f);
        body.setAngularDamping(0.22f);
        bodyStorage.push_back(body);
        RigidBody* ptr = &bodyStorage.back();
        world.addBody(ptr);
        h.bodies.push_back(ptr);
        return ptr;
    };

    auto pushJoint = [&](RigidBody* a, RigidBody* b, const Vector2& anchor, float lo, float hi)
    {
        revStorage.emplace_back(a, b, anchor, false);
        RevoluteJoint& j = revStorage.back();
        setupJointLimits(j, lo, hi, 1.5f);
        world.addRevoluteJoint(&j);
        h.joints.push_back(&j);
    };

    // Screen-down Y convention (-Y = up, +Y = down)
    RigidBody* head = pushBody(RigidBody(1.0f, origin + Vector2(0.0f, -1.05f * s), 0.24f * s, 0.15f));
    RigidBody* torso = pushBody(RigidBody(3.2f, origin + Vector2(0.0f, -0.35f * s), OBBCollider(0.26f * s, 0.42f * s), 0.0f, 0.1f));
    RigidBody* pelvis = pushBody(RigidBody(2.2f, origin + Vector2(0.0f, 0.28f * s), OBBCollider(0.24f * s, 0.18f * s), 0.0f, 0.1f));

    RigidBody* upperArmL = pushBody(RigidBody(0.8f, origin + Vector2(-0.56f * s, -0.60f * s), CapsuleCollider(0.09f * s, 0.22f * s), 1.5707963f, 0.1f));
    RigidBody* lowerArmL = pushBody(RigidBody(0.6f, origin + Vector2(-1.08f * s, -0.60f * s), CapsuleCollider(0.08f * s, 0.20f * s), 1.5707963f, 0.1f));
    RigidBody* upperArmR = pushBody(RigidBody(0.8f, origin + Vector2(0.56f * s, -0.60f * s), CapsuleCollider(0.09f * s, 0.22f * s), 1.5707963f, 0.1f));
    RigidBody* lowerArmR = pushBody(RigidBody(0.6f, origin + Vector2(1.08f * s, -0.60f * s), CapsuleCollider(0.08f * s, 0.20f * s), 1.5707963f, 0.1f));

    RigidBody* upperLegL = pushBody(RigidBody(1.3f, origin + Vector2(-0.15f * s, 0.78f * s), CapsuleCollider(0.10f * s, 0.28f * s), 0.0f, 0.1f));
    RigidBody* lowerLegL = pushBody(RigidBody(1.0f, origin + Vector2(-0.15f * s, 1.44f * s), CapsuleCollider(0.09f * s, 0.26f * s), 0.0f, 0.1f));
    RigidBody* upperLegR = pushBody(RigidBody(1.3f, origin + Vector2(0.15f * s, 0.78f * s), CapsuleCollider(0.10f * s, 0.28f * s), 0.0f, 0.1f));
    RigidBody* lowerLegR = pushBody(RigidBody(1.0f, origin + Vector2(0.15f * s, 1.44f * s), CapsuleCollider(0.09f * s, 0.26f * s), 0.0f, 0.1f));

    pushJoint(torso, head, origin + Vector2(0.0f, -0.78f * s), -0.55f, 0.55f);
    pushJoint(torso, pelvis, origin + Vector2(0.0f, 0.09f * s), -0.35f, 0.35f);
    pushJoint(torso, upperArmL, origin + Vector2(-0.28f * s, -0.60f * s), -1.9f, 1.9f);
    pushJoint(upperArmL, lowerArmL, origin + Vector2(-0.82f * s, -0.60f * s), -2.2f, 0.2f);
    pushJoint(torso, upperArmR, origin + Vector2(0.28f * s, -0.60f * s), -1.9f, 1.9f);
    pushJoint(upperArmR, lowerArmR, origin + Vector2(0.82f * s, -0.60f * s), -0.2f, 2.2f);
    pushJoint(pelvis, upperLegL, origin + Vector2(-0.15f * s, 0.45f * s), -1.1f, 1.1f);
    pushJoint(upperLegL, lowerLegL, origin + Vector2(-0.15f * s, 1.12f * s), -1.8f, 0.1f);
    pushJoint(pelvis, upperLegR, origin + Vector2(0.15f * s, 0.45f * s), -1.1f, 1.1f);
    pushJoint(upperLegR, lowerLegR, origin + Vector2(0.15f * s, 1.12f * s), -1.8f, 0.1f);

    return h;
}

RoverHandle PhysicsAssembler::spawnSuspensionRover(
    PhysicsWorld& world,
    std::vector<RigidBody>& bodyStorage,
    std::vector<WheelJoint>& wheelStorage,
    const Vector2& origin,
    float motorSpeed,
    float scale
)
{
    RoverHandle h;
    if (bodyStorage.size() + 3 > bodyStorage.capacity() ||
        wheelStorage.size() + 2 > wheelStorage.capacity())
    {
        return h;
    }

    const float s = std::clamp(scale, 0.5f, 2.5f);
    bodyStorage.emplace_back(3.2f, origin, OBBCollider(1.15f * s, 0.28f * s), 0.0f, 0.1f);
    h.chassis = &bodyStorage.back();
    bodyStorage.emplace_back(0.95f, origin + Vector2(-0.88f * s, 0.68f * s), 0.42f * s, 0.15f);
    h.rearWheel = &bodyStorage.back();
    bodyStorage.emplace_back(0.95f, origin + Vector2(0.88f * s, 0.68f * s), 0.42f * s, 0.15f);
    h.frontWheel = &bodyStorage.back();

    for (RigidBody* w : { h.rearWheel, h.frontWheel })
    {
        w->getMaterial().setStaticFriction(1.25f);
        w->getMaterial().setDynamicFriction(1.05f);
    }
    world.addBody(h.chassis);
    world.addBody(h.rearWheel);
    world.addBody(h.frontWheel);

    wheelStorage.emplace_back(h.chassis, h.rearWheel, h.rearWheel->getPosition(), Vector2(0.0f, -1.0f), 4.5f, 0.72f, false);
    h.rearJoint = &wheelStorage.back();
    h.rearJoint->enableMotor(true);
    h.rearJoint->setMotorSpeed(motorSpeed);
    h.rearJoint->setMaxMotorTorque(32.0f);
    world.addWheelJoint(h.rearJoint);

    wheelStorage.emplace_back(h.chassis, h.frontWheel, h.frontWheel->getPosition(), Vector2(0.0f, -1.0f), 4.5f, 0.72f, false);
    h.frontJoint = &wheelStorage.back();
    h.frontJoint->enableMotor(true);
    h.frontJoint->setMotorSpeed(motorSpeed);
    h.frontJoint->setMaxMotorTorque(26.0f);
    world.addWheelJoint(h.frontJoint);

    return h;
}

RoboticArmHandle PhysicsAssembler::spawnRoboticArm(
    PhysicsWorld& world,
    std::vector<RigidBody>& bodyStorage,
    std::vector<RevoluteJoint>& revStorage,
    const Vector2& origin,
    float length1,
    float length2
)
{
    RoboticArmHandle arm;
    if (bodyStorage.size() + 3 > bodyStorage.capacity() ||
        revStorage.size() + 2 > revStorage.capacity())
    {
        return arm;
    }

    arm.length1 = std::max(0.5f, length1);
    arm.length2 = std::max(0.5f, length2);

    bodyStorage.emplace_back(0.0f, origin, OBBCollider(0.45f, 0.25f), 0.0f, 0.2f);
    arm.base = &bodyStorage.back();

    bodyStorage.emplace_back(1.4f, origin + Vector2(arm.length1 * 0.5f, 0.0f), OBBCollider(arm.length1 * 0.5f, 0.14f), 0.0f, 0.2f);
    arm.upperArm = &bodyStorage.back();
    arm.upperArm->setAngularDamping(0.35f);

    bodyStorage.emplace_back(1.0f, origin + Vector2(arm.length1 + arm.length2 * 0.5f, 0.0f), OBBCollider(arm.length2 * 0.5f, 0.12f), 0.0f, 0.2f);
    arm.foreArm = &bodyStorage.back();
    arm.foreArm->setAngularDamping(0.35f);

    world.addBody(arm.base);
    world.addBody(arm.upperArm);
    world.addBody(arm.foreArm);

    revStorage.emplace_back(arm.base, arm.upperArm, origin, false);
    arm.shoulderJoint = &revStorage.back();
    arm.shoulderJoint->enableMotor(true);
    arm.shoulderJoint->setMaxMotorTorque(220.0f);
    world.addRevoluteJoint(arm.shoulderJoint);

    const Vector2 elbowPos = origin + Vector2(arm.length1, 0.0f);
    revStorage.emplace_back(arm.upperArm, arm.foreArm, elbowPos, false);
    arm.elbowJoint = &revStorage.back();
    arm.elbowJoint->enableMotor(true);
    arm.elbowJoint->setMaxMotorTorque(180.0f);
    world.addRevoluteJoint(arm.elbowJoint);

    arm.target = origin + Vector2(arm.length1 * 0.7f, -arm.length2 * 0.7f);
    return arm;
}

RocketAssemblyHandle PhysicsAssembler::spawnRocketAssembly(
    PhysicsWorld& world,
    std::vector<RigidBody>& bodyStorage,
    std::vector<WeldJoint>& weldStorage,
    std::vector<PhysicsWorld::BodyThruster>& thrusterStorage,
    std::vector<PhysicsWorld::StageDecoupler>& decouplerStorage,
    const Vector2& origin
)
{
    RocketAssemblyHandle h;
    if (bodyStorage.size() + 2 > bodyStorage.capacity() ||
        weldStorage.size() + 1 > weldStorage.capacity() ||
        thrusterStorage.size() + 2 > thrusterStorage.capacity() ||
        decouplerStorage.size() + 1 > decouplerStorage.capacity())
    {
        return h;
    }

    bodyStorage.emplace_back(3.0f, origin, OBBCollider(0.36f, 0.95f), 0.0f, 0.15f);
    h.stage1 = &bodyStorage.back();
    h.stage1->setAerodynamicsEnabled(true);
    h.stage1->setLinearDamping(0.02f);

    bodyStorage.emplace_back(1.6f, origin + Vector2(0.0f, -1.62f), OBBCollider(0.30f, 0.65f), 0.0f, 0.15f);
    h.stage2 = &bodyStorage.back();
    h.stage2->setAerodynamicsEnabled(true);
    h.stage2->setLinearDamping(0.02f);

    world.addBody(h.stage1);
    world.addBody(h.stage2);

    const Vector2 seam = origin + Vector2(0.0f, -0.96f);
    weldStorage.emplace_back(h.stage1, h.stage2, seam, 0.0f, 0.0f, false);
    h.decouplerWeld = &weldStorage.back();
    world.addWeldJoint(h.decouplerWeld);

    PhysicsWorld::BodyThruster t1;
    t1.body = h.stage1;
    t1.localPoint = Vector2(0.0f, 0.92f);
    t1.localDirection = Vector2(0.0f, -1.0f);
    t1.thrustForce = 68.0f;
    t1.stage = 1;
    t1.enabled = true;
    t1.fuelCapacity = 8.0f;
    t1.fuelRemaining = 8.0f;
    t1.burnRate = 1.0f;
    thrusterStorage.push_back(t1);
    h.thruster1 = &thrusterStorage.back();
    world.addThruster(h.thruster1);

    PhysicsWorld::BodyThruster t2;
    t2.body = h.stage2;
    t2.localPoint = Vector2(0.0f, 0.62f);
    t2.localDirection = Vector2(0.0f, -1.0f);
    t2.thrustForce = 42.0f;
    t2.stage = 2;
    t2.enabled = false;
    t2.fuelCapacity = 8.0f;
    t2.fuelRemaining = 8.0f;
    t2.burnRate = 1.0f;
    thrusterStorage.push_back(t2);
    h.thruster2 = &thrusterStorage.back();
    world.addThruster(h.thruster2);

    PhysicsWorld::StageDecoupler dec;
    dec.weldJoint = h.decouplerWeld;
    dec.stage = 2;
    dec.separationImpulse = 6.5f;
    decouplerStorage.push_back(dec);
    h.decoupler = &decouplerStorage.back();
    world.addStageDecoupler(h.decoupler);

    return h;
}
