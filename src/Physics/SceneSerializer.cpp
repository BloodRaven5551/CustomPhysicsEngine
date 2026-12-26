#include "Physics/SceneSerializer.h"

#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstdlib>
#include <fstream>
#include <iomanip>
#include <sstream>
#include <unordered_map>
#include <utility>
#include <variant>

void SerializedSceneData::clearAndReserve(
    std::size_t minBodies,
    std::size_t minJoints,
    std::size_t minSoft,
    std::size_t minFluids,
    std::size_t minThrusters,
    std::size_t minPlanes,
    std::size_t minDrivers,
    std::size_t minWells,
    std::size_t minDecouplers
)
{
    bodies.clear();
    bodies.reserve(minBodies);
    planes.clear();
    planes.reserve(minPlanes);
    distanceJoints.clear();
    distanceJoints.reserve(minJoints);
    revoluteJoints.clear();
    revoluteJoints.reserve(minJoints);
    weldJoints.clear();
    weldJoints.reserve(minJoints);
    prismaticJoints.clear();
    prismaticJoints.reserve(minJoints);
    pulleyJoints.clear();
    pulleyJoints.reserve(minJoints / 2 + 16);
    gearJoints.clear();
    gearJoints.reserve(minJoints / 2 + 16);
    wheelJoints.clear();
    wheelJoints.reserve(minJoints);
    softBodies.clear();
    softBodies.reserve(minSoft);
    fluidVolumes.clear();
    fluidVolumes.reserve(minFluids);
    magneticFields.clear();
    magneticFields.reserve(minFluids);
    portalPairs.clear();
    portalPairs.reserve(minFluids);
    timeZones.clear();
    timeZones.reserve(minFluids);
    triggerRules.clear();
    triggerRules.reserve(64);
    thrusters.clear();
    thrusters.reserve(minThrusters);
    kinematicDrivers.clear();
    kinematicDrivers.reserve(minDrivers);
    gravityWells.clear();
    gravityWells.reserve(minWells);
    stageDecouplers.clear();
    stageDecouplers.reserve(minDecouplers);
    surfaceTags.clear();
}

namespace
{
    struct JsonValue;
    using JsonArray = std::vector<JsonValue>;
    using JsonObject = std::vector<std::pair<std::string, JsonValue>>;

    struct JsonValue
    {
        enum class Type
        {
            Null,
            Bool,
            Number,
            String,
            Array,
            Object
        };

        Type type = Type::Null;
        bool boolVal = false;
        double numVal = 0.0;
        std::string strVal;
        JsonArray arrVal;
        JsonObject objVal;

        const JsonValue* find(const std::string& key) const
        {
            if (type != Type::Object)
            {
                return nullptr;
            }
            for (const auto& entry : objVal)
            {
                if (entry.first == key)
                {
                    return &entry.second;
                }
            }
            return nullptr;
        }

        double asDouble(const std::string& key, double fallback = 0.0) const
        {
            const JsonValue* v = find(key);
            return (v != nullptr && v->type == Type::Number) ? v->numVal : fallback;
        }

        float asFloat(const std::string& key, float fallback = 0.0f) const
        {
            return static_cast<float>(asDouble(key, static_cast<double>(fallback)));
        }

        int asInt(const std::string& key, int fallback = 0) const
        {
            const JsonValue* v = find(key);
            return (v != nullptr && v->type == Type::Number)
                ? static_cast<int>(std::llround(v->numVal))
                : fallback;
        }

        bool asBool(const std::string& key, bool fallback = false) const
        {
            const JsonValue* v = find(key);
            return (v != nullptr && v->type == Type::Bool) ? v->boolVal : fallback;
        }

        std::string asString(const std::string& key, const std::string& fallback = "") const
        {
            const JsonValue* v = find(key);
            return (v != nullptr && v->type == Type::String) ? v->strVal : fallback;
        }
    };

    class JsonParser
    {
    private:
        const std::string& src;
        std::size_t pos = 0;

        void skipWs()
        {
            while (pos < src.size() &&
                   std::isspace(static_cast<unsigned char>(src[pos])))
            {
                ++pos;
            }
        }

        bool consume(char expected)
        {
            skipWs();
            if (pos < src.size() && src[pos] == expected)
            {
                ++pos;
                return true;
            }
            return false;
        }

        bool parseStringRaw(std::string& out)
        {
            skipWs();
            if (pos >= src.size() || src[pos] != '"')
            {
                return false;
            }
            ++pos;
            out.clear();
            while (pos < src.size())
            {
                const char ch = src[pos++];
                if (ch == '"')
                {
                    return true;
                }
                if (ch == '\\')
                {
                    if (pos >= src.size())
                    {
                        return false;
                    }
                    const char esc = src[pos++];
                    switch (esc)
                    {
                    case '"': out.push_back('"'); break;
                    case '\\': out.push_back('\\'); break;
                    case '/': out.push_back('/'); break;
                    case 'n': out.push_back('\n'); break;
                    case 'r': out.push_back('\r'); break;
                    case 't': out.push_back('\t'); break;
                    default: out.push_back(esc); break;
                    }
                }
                else
                {
                    out.push_back(ch);
                }
            }
            return false;
        }

        bool parseNumber(JsonValue& out)
        {
            skipWs();
            const std::size_t start = pos;
            if (pos < src.size() && (src[pos] == '-' || src[pos] == '+'))
            {
                ++pos;
            }
            bool anyDigit = false;
            while (pos < src.size() &&
                   std::isdigit(static_cast<unsigned char>(src[pos])))
            {
                anyDigit = true;
                ++pos;
            }
            if (pos < src.size() && src[pos] == '.')
            {
                ++pos;
                while (pos < src.size() &&
                       std::isdigit(static_cast<unsigned char>(src[pos])))
                {
                    anyDigit = true;
                    ++pos;
                }
            }
            if (pos < src.size() && (src[pos] == 'e' || src[pos] == 'E'))
            {
                ++pos;
                if (pos < src.size() && (src[pos] == '-' || src[pos] == '+'))
                {
                    ++pos;
                }
                while (pos < src.size() &&
                       std::isdigit(static_cast<unsigned char>(src[pos])))
                {
                    ++pos;
                }
            }
            if (!anyDigit)
            {
                return false;
            }
            const std::string token = src.substr(start, pos - start);
            char* endPtr = nullptr;
            const double val = std::strtod(token.c_str(), &endPtr);
            if (endPtr == token.c_str())
            {
                return false;
            }
            out.type = JsonValue::Type::Number;
            out.numVal = val;
            return true;
        }

    public:
        explicit JsonParser(const std::string& text) : src(text) {}

        bool parse(JsonValue& out)
        {
            skipWs();
            if (pos >= src.size())
            {
                return false;
            }

            const char ch = src[pos];
            if (ch == '{')
            {
                ++pos;
                out = JsonValue{};
                out.type = JsonValue::Type::Object;
                if (consume('}'))
                {
                    return true;
                }
                while (true)
                {
                    std::string key;
                    if (!parseStringRaw(key) || !consume(':'))
                    {
                        return false;
                    }
                    JsonValue val;
                    if (!parse(val))
                    {
                        return false;
                    }
                    out.objVal.emplace_back(std::move(key), std::move(val));
                    if (consume('}'))
                    {
                        return true;
                    }
                    if (!consume(','))
                    {
                        return false;
                    }
                }
            }
            if (ch == '[')
            {
                ++pos;
                out = JsonValue{};
                out.type = JsonValue::Type::Array;
                if (consume(']'))
                {
                    return true;
                }
                while (true)
                {
                    JsonValue elem;
                    if (!parse(elem))
                    {
                        return false;
                    }
                    out.arrVal.push_back(std::move(elem));
                    if (consume(']'))
                    {
                        return true;
                    }
                    if (!consume(','))
                    {
                        return false;
                    }
                }
            }
            if (ch == '"')
            {
                out = JsonValue{};
                out.type = JsonValue::Type::String;
                return parseStringRaw(out.strVal);
            }
            if (src.compare(pos, 4, "true") == 0)
            {
                pos += 4;
                out = JsonValue{};
                out.type = JsonValue::Type::Bool;
                out.boolVal = true;
                return true;
            }
            if (src.compare(pos, 5, "false") == 0)
            {
                pos += 5;
                out = JsonValue{};
                out.type = JsonValue::Type::Bool;
                out.boolVal = false;
                return true;
            }
            if (src.compare(pos, 4, "null") == 0)
            {
                pos += 4;
                out = JsonValue{};
                return true;
            }
            return parseNumber(out);
        }
    };

    std::string escapeJsonString(const std::string& text)
    {
        std::string out = "\"";
        for (char c : text)
        {
            switch (c)
            {
            case '"': out += "\\\""; break;
            case '\\': out += "\\\\"; break;
            case '\n': out += "\\n"; break;
            case '\r': out += "\\r"; break;
            case '\t': out += "\\t"; break;
            default: out.push_back(c); break;
            }
        }
        out.push_back('"');
        return out;
    }

    std::string fmtNum(float v)
    {
        if (!std::isfinite(v))
        {
            return "0";
        }
        if (std::fabs(v) < 1e-7f)
        {
            v = 0.0f;
        }
        std::ostringstream oss;
        oss << std::setprecision(7) << v;
        return oss.str();
    }

    void writeVec2(std::ostringstream& oss, const Vector2& v)
    {
        oss << "[" << fmtNum(v.x) << ", " << fmtNum(v.y) << "]";
    }

    Vector2 readVec2(const JsonValue& parent, const std::string& key, Vector2 fallback = Vector2(0.0f, 0.0f))
    {
        const JsonValue* arr = parent.find(key);
        if (arr == nullptr || arr->type != JsonValue::Type::Array || arr->arrVal.size() < 2)
        {
            return fallback;
        }
        if (arr->arrVal[0].type != JsonValue::Type::Number ||
            arr->arrVal[1].type != JsonValue::Type::Number)
        {
            return fallback;
        }
        return Vector2(
            static_cast<float>(arr->arrVal[0].numVal),
            static_cast<float>(arr->arrVal[1].numVal)
        );
    }

    Vector2 readVec2Elem(const JsonValue& arrElem)
    {
        if (arrElem.type != JsonValue::Type::Array || arrElem.arrVal.size() < 2)
        {
            return Vector2(0.0f, 0.0f);
        }
        return Vector2(
            static_cast<float>(arrElem.arrVal[0].numVal),
            static_cast<float>(arrElem.arrVal[1].numVal)
        );
    }

    void writeFilter(std::ostringstream& oss, const CollisionFilter& f)
    {
        oss << "{\"category\": " << f.categoryBits
            << ", \"mask\": " << f.maskBits
            << ", \"group\": " << f.groupIndex << "}";
    }

    CollisionFilter readFilter(const JsonValue& parent, const std::string& key)
    {
        CollisionFilter f;
        const JsonValue* obj = parent.find(key);
        if (obj != nullptr && obj->type == JsonValue::Type::Object)
        {
            f.categoryBits = static_cast<std::uint16_t>(obj->asInt("category", 0x0001));
            f.maskBits = static_cast<std::uint16_t>(obj->asInt("mask", 0xFFFF));
            f.groupIndex = static_cast<std::int16_t>(obj->asInt("group", 0));
        }
        return f;
    }

    const char* bodyTypeToString(BodyType type)
    {
        switch (type)
        {
        case BodyType::Static: return "Static";
        case BodyType::Kinematic: return "Kinematic";
        case BodyType::Dynamic:
        default: return "Dynamic";
        }
    }

    BodyType stringToBodyType(const std::string& name)
    {
        if (name == "Static") return BodyType::Static;
        if (name == "Kinematic") return BodyType::Kinematic;
        return BodyType::Dynamic;
    }

    const char* colliderTypeToString(ColliderType type)
    {
        switch (type)
        {
        case ColliderType::AABB: return "AABB";
        case ColliderType::OBB: return "OBB";
        case ColliderType::Polygon: return "Polygon";
        case ColliderType::Capsule: return "Capsule";
        case ColliderType::Compound: return "Compound";
        case ColliderType::Chain: return "Chain";
        case ColliderType::Circle:
        default: return "Circle";
        }
    }

    void writeCompoundChild(std::ostringstream& oss, const CompoundChildShape& child)
    {
        oss << "{";
        switch (child.type)
        {
        case CompoundChildShape::Type::Circle:
            oss << "\"shape\": \"Circle\", \"radius\": " << fmtNum(child.circle.getRadius());
            break;
        case CompoundChildShape::Type::OBB:
            oss << "\"shape\": \"OBB\", \"halfExtents\": ";
            writeVec2(oss, child.obb.getHalfExtents());
            break;
        case CompoundChildShape::Type::Polygon:
            oss << "\"shape\": \"Polygon\", \"vertices\": [";
            for (std::size_t i = 0; i < child.polygon.getVertices().size(); ++i)
            {
                if (i > 0) oss << ", ";
                writeVec2(oss, child.polygon.getVertices()[i]);
            }
            oss << "]";
            break;
        case CompoundChildShape::Type::Capsule:
            oss << "\"shape\": \"Capsule\", \"radius\": " << fmtNum(child.capsule.getRadius())
                << ", \"halfLength\": " << fmtNum(child.capsule.getHalfLength());
            break;
        }
        oss << ", \"localPosition\": ";
        writeVec2(oss, child.localPosition);
        oss << ", \"localRotation\": " << fmtNum(child.localRotation)
            << ", \"density\": " << fmtNum(child.density) << "}";
    }

    bool readCompoundChild(const JsonValue& v, CompoundChildShape& outChild)
    {
        const std::string shape = v.asString("shape", "Circle");
        const Vector2 localPos = readVec2(v, "localPosition");
        const float localRot = v.asFloat("localRotation", 0.0f);
        const float density = v.asFloat("density", 1.0f);

        if (shape == "Circle")
        {
            outChild = CompoundCollider::makeCircle(v.asFloat("radius", 0.5f), localPos, density);
            return true;
        }
        if (shape == "OBB")
        {
            const Vector2 he = readVec2(v, "halfExtents", Vector2(0.5f, 0.5f));
            outChild = CompoundCollider::makeBox(he.x, he.y, localPos, localRot, density);
            return true;
        }
        if (shape == "Polygon")
        {
            const JsonValue* vertsArr = v.find("vertices");
            if (vertsArr == nullptr || vertsArr->type != JsonValue::Type::Array || vertsArr->arrVal.size() < 3)
            {
                return false;
            }
            std::vector<Vector2> verts;
            verts.reserve(vertsArr->arrVal.size());
            for (const JsonValue& pt : vertsArr->arrVal)
            {
                verts.push_back(readVec2Elem(pt));
            }
            outChild = CompoundCollider::makePolygon(PolygonCollider(verts), localPos, localRot, density);
            return true;
        }
        if (shape == "Capsule")
        {
            outChild = CompoundCollider::makeCapsule(
                v.asFloat("radius", 0.25f),
                v.asFloat("halfLength", 0.5f),
                localPos,
                localRot,
                density
            );
            return true;
        }
        return false;
    }
}

std::string SceneSerializer::serializeToJson(
    const PhysicsWorld& world,
    const std::vector<SceneSurfaceTag>& surfaceTags
)
{
    const auto& bodies = world.getBodies();
    std::unordered_map<const RigidBody*, int> bodyToIndex;
    bodyToIndex.reserve(bodies.size());
    for (std::size_t i = 0; i < bodies.size(); ++i)
    {
        if (bodies[i] != nullptr)
        {
            bodyToIndex[bodies[i]] = static_cast<int>(i);
        }
    }

    auto indexOfBody = [&bodyToIndex](const RigidBody* body) -> int
    {
        if (body == nullptr)
        {
            return -1;
        }
        const auto it = bodyToIndex.find(body);
        return (it != bodyToIndex.end()) ? it->second : -1;
    };

    std::ostringstream oss;
    oss << "{\n";
    oss << "  \"formatVersion\": 1,\n";
    oss << "  \"world\": {\n";
    oss << "    \"gravity\": ";
    writeVec2(oss, world.getGravity());
    oss << ",\n    \"solverIterations\": " << world.getSolverIterations()
        << ",\n    \"positionIterations\": " << world.getPositionIterations()
        << ",\n    \"softBodyIterations\": " << world.getSoftBodyIterations()
        << ",\n    \"warmStarting\": " << (world.isWarmStartingEnabled() ? "true" : "false")
        << ",\n    \"sleeping\": " << (world.isSleepingEnabled() ? "true" : "false")
        << ",\n    \"ccd\": " << (world.isContinuousCollisionEnabled() ? "true" : "false")
        << ",\n    \"coulombConstant\": " << fmtNum(world.getCoulombConstant())
        << "\n  },\n";

    // Planes
    oss << "  \"planes\": [\n";
    const auto& planes = world.getPlanes();
    for (std::size_t i = 0; i < planes.size(); ++i)
    {
        const PlaneCollider* plane = planes[i];
        if (plane == nullptr) continue;
        oss << "    {\"normal\": ";
        writeVec2(oss, plane->getNormal());
        oss << ", \"distance\": " << fmtNum(plane->getDistance())
            << ", \"restitution\": " << fmtNum(plane->getRestitution())
            << ", \"staticFriction\": " << fmtNum(plane->getStaticFriction())
            << ", \"dynamicFriction\": " << fmtNum(plane->getDynamicFriction())
            << ", \"filter\": ";
        writeFilter(oss, plane->getCollisionFilter());
        oss << "}" << ((i + 1 < planes.size()) ? "," : "") << "\n";
    }
    oss << "  ],\n";

    // Bodies
    oss << "  \"bodies\": [\n";
    for (std::size_t i = 0; i < bodies.size(); ++i)
    {
        const RigidBody* b = bodies[i];
        if (b == nullptr) continue;
        oss << "    {\n";
        oss << "      \"bodyType\": " << escapeJsonString(bodyTypeToString(b->getBodyType())) << ",\n";
        oss << "      \"mass\": " << fmtNum(b->isStatic() ? 0.0f : std::max(b->getMass(), b->getDynamicMass())) << ",\n";
        oss << "      \"dynamicMass\": " << fmtNum(b->getDynamicMass()) << ",\n";
        oss << "      \"position\": ";
        writeVec2(oss, b->getPosition());
        oss << ",\n      \"velocity\": ";
        writeVec2(oss, b->getVelocity());
        oss << ",\n      \"rotation\": " << fmtNum(b->getRotation())
            << ",\n      \"angularVelocity\": " << fmtNum(b->getAngularVelocity())
            << ",\n      \"linearDamping\": " << fmtNum(b->getLinearDamping())
            << ",\n      \"angularDamping\": " << fmtNum(b->getAngularDamping())
            << ",\n      \"restitution\": " << fmtNum(b->getRestitution())
            << ",\n      \"staticFriction\": " << fmtNum(b->getStaticFriction())
            << ",\n      \"dynamicFriction\": " << fmtNum(b->getDynamicFriction())
            << ",\n      \"rollingResistance\": " << fmtNum(b->getMaterial().getRollingResistance())
            << ",\n      \"awake\": " << (b->isAwake() ? "true" : "false")
            << ",\n      \"canSleep\": " << (b->canSleep() ? "true" : "false")
            << ",\n      \"isBullet\": " << (b->isBullet() ? "true" : "false")
            << ",\n      \"isSensor\": " << (b->isSensor() ? "true" : "false")
            << ",\n      \"aeroEnabled\": " << (b->isAerodynamicsEnabled() ? "true" : "false")
            << ",\n      \"aeroLift\": " << fmtNum(b->getAeroLiftCoefficient())
            << ",\n      \"aeroDrag\": " << fmtNum(b->getAeroDragCoefficient())
            << ",\n      \"aeroMagnus\": " << fmtNum(b->getAeroMagnusCoefficient())
            << ",\n      \"fracturable\": " << (b->isFracturable() ? "true" : "false")
            << ",\n      \"fractureThreshold\": " << fmtNum(b->getFractureImpulseThreshold())
            << ",\n      \"fractureShards\": " << b->getFractureShardCount()
            << ",\n      \"fractureGen\": " << b->getFractureGeneration()
            << ",\n      \"maxFractureDepth\": " << b->getMaxFractureDepth()
            << ",\n      \"sticky\": " << (b->isSticky() ? "true" : "false")
            << ",\n      \"stickyThreshold\": " << fmtNum(b->getStickyThreshold())
            << ",\n      \"stickyBreakForce\": " << fmtNum(b->getStickyBreakForce())
            << ",\n      \"stickyBreakTorque\": " << fmtNum(b->getStickyBreakTorque())
            << ",\n      \"electricCharge\": " << fmtNum(b->getElectricCharge())
            << ",\n      \"temperature\": " << fmtNum(b->getTemperature())
            << ",\n      \"ignitionTemp\": " << fmtNum(b->getIgnitionTemp())
            << ",\n      \"flammable\": " << (b->isFlammable() ? "true" : "false")
            << ",\n      \"burning\": " << (b->isBurning() ? "true" : "false")
            << ",\n      \"burnTimer\": " << fmtNum(b->getBurnTimer())
            << ",\n      \"explosive\": " << (b->isExplosive() ? "true" : "false")
            << ",\n      \"explosiveRadius\": " << fmtNum(b->getExplosiveRadius())
            << ",\n      \"explosiveStrength\": " << fmtNum(b->getExplosiveStrength())
            << ",\n      \"explosiveFuse\": " << fmtNum(b->getExplosiveFuse())
            << ",\n      \"soundEnabled\": " << (b->isSoundEnabled() ? "true" : "false")
            << ",\n      \"soundMaterial\": " << b->getSoundMaterial()
            << ",\n      \"customImpactSoundPath\": " << escapeJsonString(b->getCustomImpactSoundPath())
            << ",\n      \"filter\": ";
        writeFilter(oss, b->getCollisionFilter());
        oss << ",\n      \"shape\": " << escapeJsonString(colliderTypeToString(b->getColliderType())) << ",\n";

        switch (b->getColliderType())
        {
        case ColliderType::AABB:
            oss << "      \"halfExtents\": ";
            writeVec2(oss, b->getAABBCollider().getHalfExtents());
            break;
        case ColliderType::OBB:
            oss << "      \"halfExtents\": ";
            writeVec2(oss, b->getOBBCollider().getHalfExtents());
            break;
        case ColliderType::Polygon:
            oss << "      \"vertices\": [";
            for (std::size_t v = 0; v < b->getPolygonCollider().getVertices().size(); ++v)
            {
                if (v > 0) oss << ", ";
                writeVec2(oss, b->getPolygonCollider().getVertices()[v]);
            }
            oss << "]";
            break;
        case ColliderType::Capsule:
            oss << "      \"radius\": " << fmtNum(b->getCapsuleCollider().getRadius())
                << ",\n      \"halfLength\": " << fmtNum(b->getCapsuleCollider().getHalfLength());
            break;
        case ColliderType::Compound:
            oss << "      \"children\": [";
            for (std::size_t c = 0; c < b->getCompoundCollider().getChildren().size(); ++c)
            {
                if (c > 0) oss << ", ";
                writeCompoundChild(oss, b->getCompoundCollider().getChildren()[c]);
            }
            oss << "]";
            break;
        case ColliderType::Chain:
            oss << "      \"loop\": " << (b->getChainCollider().isLoop() ? "true" : "false")
                << ",\n      \"oneSided\": " << (b->getChainCollider().isOneSided() ? "true" : "false")
                << ",\n      \"edgeRadius\": " << fmtNum(b->getChainCollider().getEdgeRadius())
                << ",\n      \"vertices\": [";
            for (std::size_t v = 0; v < b->getChainCollider().getVertices().size(); ++v)
            {
                if (v > 0) oss << ", ";
                writeVec2(oss, b->getChainCollider().getVertices()[v]);
            }
            oss << "]";
            break;
        case ColliderType::Circle:
        default:
            oss << "      \"radius\": " << fmtNum(b->getCollider().getRadius());
            break;
        }
        oss << "\n    }" << ((i + 1 < bodies.size()) ? "," : "") << "\n";
    }
    oss << "  ],\n";

    // Distance joints
    oss << "  \"distanceJoints\": [\n";
    const auto& distJ = world.getDistanceJoints();
    for (std::size_t i = 0; i < distJ.size(); ++i)
    {
        const DistanceJoint* j = distJ[i];
        oss << "    {\"bodyA\": " << indexOfBody(j->getBodyA())
            << ", \"bodyB\": " << indexOfBody(j->getBodyB())
            << ", \"anchorA\": ";
        writeVec2(oss, j->getWorldAnchorA());
        oss << ", \"anchorB\": ";
        writeVec2(oss, j->getWorldAnchorB());
        oss << ", \"restLength\": " << fmtNum(j->getRestLength())
            << ", \"frequencyHz\": " << fmtNum(j->getFrequencyHz())
            << ", \"dampingRatio\": " << fmtNum(j->getDampingRatio())
            << ", \"collideConnected\": " << (j->shouldCollideConnected() ? "true" : "false")
            << ", \"maxForce\": " << fmtNum(j->getMaxForce())
            << ", \"broken\": " << (j->isBroken() ? "true" : "false")
            << "}" << ((i + 1 < distJ.size()) ? "," : "") << "\n";
    }
    oss << "  ],\n";

    // Revolute joints (map pointers for GearJoint references)
    std::unordered_map<const RevoluteJoint*, int> revMap;
    oss << "  \"revoluteJoints\": [\n";
    const auto& revJ = world.getRevoluteJoints();
    for (std::size_t i = 0; i < revJ.size(); ++i)
    {
        const RevoluteJoint* j = revJ[i];
        revMap[j] = static_cast<int>(i);
        oss << "    {\"bodyA\": " << indexOfBody(j->getBodyA())
            << ", \"bodyB\": " << indexOfBody(j->getBodyB())
            << ", \"anchor\": ";
        writeVec2(oss, j->getWorldAnchorA());
        oss << ", \"collideConnected\": " << (j->shouldCollideConnected() ? "true" : "false")
            << ", \"motorEnabled\": " << (j->isMotorEnabled() ? "true" : "false")
            << ", \"motorSpeed\": " << fmtNum(j->getMotorSpeed())
            << ", \"maxMotorTorque\": " << fmtNum(j->getMaxMotorTorque())
            << ", \"limitEnabled\": " << (j->isLimitEnabled() ? "true" : "false")
            << ", \"lowerLimit\": " << fmtNum(j->getLowerLimit())
            << ", \"upperLimit\": " << fmtNum(j->getUpperLimit())
            << ", \"maxForce\": " << fmtNum(j->getMaxForce())
            << ", \"maxTorque\": " << fmtNum(j->getMaxTorque())
            << ", \"broken\": " << (j->isBroken() ? "true" : "false")
            << "}" << ((i + 1 < revJ.size()) ? "," : "") << "\n";
    }
    oss << "  ],\n";

    // Weld joints (map pointers for StageDecoupler references)
    std::unordered_map<const WeldJoint*, int> weldMap;
    oss << "  \"weldJoints\": [\n";
    const auto& weldJ = world.getWeldJoints();
    int writtenWeldIdx = 0;
    for (std::size_t i = 0; i < weldJ.size(); ++i)
    {
        const WeldJoint* j = weldJ[i];
        const int idxA = indexOfBody(j->getBodyA());
        const int idxB = indexOfBody(j->getBodyB());
        if (idxA < 0 || idxB < 0)
        {
            continue;
        }
        if (writtenWeldIdx > 0)
        {
            oss << ",\n";
        }
        weldMap[j] = writtenWeldIdx++;
        oss << "    {\"bodyA\": " << idxA
            << ", \"bodyB\": " << idxB
            << ", \"anchor\": ";
        writeVec2(oss, j->getWorldAnchorA());
        oss << ", \"frequencyHz\": " << fmtNum(j->getFrequencyHz())
            << ", \"dampingRatio\": " << fmtNum(j->getDampingRatio())
            << ", \"collideConnected\": " << (j->shouldCollideConnected() ? "true" : "false")
            << ", \"maxForce\": " << fmtNum(j->getMaxForce())
            << ", \"maxTorque\": " << fmtNum(j->getMaxTorque())
            << ", \"broken\": " << (j->isBroken() ? "true" : "false")
            << ", \"stickyBond\": " << (j->isStickyBond() ? "true" : "false")
            << "}";
    }
    if (writtenWeldIdx > 0)
    {
        oss << "\n";
    }
    oss << "  ],\n";

    // Prismatic joints (map pointers for GearJoint references)
    std::unordered_map<const PrismaticJoint*, int> prisMap;
    oss << "  \"prismaticJoints\": [\n";
    const auto& prisJ = world.getPrismaticJoints();
    for (std::size_t i = 0; i < prisJ.size(); ++i)
    {
        const PrismaticJoint* j = prisJ[i];
        prisMap[j] = static_cast<int>(i);
        oss << "    {\"bodyA\": " << indexOfBody(j->getBodyA())
            << ", \"bodyB\": " << indexOfBody(j->getBodyB())
            << ", \"anchor\": ";
        writeVec2(oss, j->getWorldAnchorA());
        oss << ", \"axis\": ";
        writeVec2(oss, j->getWorldAxis());
        oss << ", \"collideConnected\": " << (j->shouldCollideConnected() ? "true" : "false")
            << ", \"limitEnabled\": " << (j->isLimitEnabled() ? "true" : "false")
            << ", \"lowerLimit\": " << fmtNum(j->getLowerLimit())
            << ", \"upperLimit\": " << fmtNum(j->getUpperLimit())
            << ", \"motorEnabled\": " << (j->isMotorEnabled() ? "true" : "false")
            << ", \"motorSpeed\": " << fmtNum(j->getMotorSpeed())
            << ", \"maxMotorForce\": " << fmtNum(j->getMaxMotorForce())
            << "}" << ((i + 1 < prisJ.size()) ? "," : "") << "\n";
    }
    oss << "  ],\n";

    // Pulley joints
    oss << "  \"pulleyJoints\": [\n";
    const auto& pulJ = world.getPulleyJoints();
    for (std::size_t i = 0; i < pulJ.size(); ++i)
    {
        const PulleyJoint* j = pulJ[i];
        oss << "    {\"bodyA\": " << indexOfBody(j->getBodyA())
            << ", \"bodyB\": " << indexOfBody(j->getBodyB())
            << ", \"groundAnchorA\": ";
        writeVec2(oss, j->getGroundAnchorA());
        oss << ", \"groundAnchorB\": ";
        writeVec2(oss, j->getGroundAnchorB());
        oss << ", \"anchorA\": ";
        writeVec2(oss, j->getWorldAnchorA());
        oss << ", \"anchorB\": ";
        writeVec2(oss, j->getWorldAnchorB());
        oss << ", \"ratio\": " << fmtNum(j->getRatio())
            << ", \"collideConnected\": " << (j->shouldCollideConnected() ? "true" : "false")
            << "}" << ((i + 1 < pulJ.size()) ? "," : "") << "\n";
    }
    oss << "  ],\n";

    // Wheel joints
    oss << "  \"wheelJoints\": [\n";
    const auto& whlJ = world.getWheelJoints();
    for (std::size_t i = 0; i < whlJ.size(); ++i)
    {
        const WheelJoint* j = whlJ[i];
        oss << "    {\"bodyA\": " << indexOfBody(j->getBodyA())
            << ", \"bodyB\": " << indexOfBody(j->getBodyB())
            << ", \"anchor\": ";
        writeVec2(oss, j->getWorldAnchorB());
        oss << ", \"axis\": ";
        writeVec2(oss, j->getWorldAxis());
        oss << ", \"frequencyHz\": " << fmtNum(j->getFrequencyHz())
            << ", \"dampingRatio\": " << fmtNum(j->getDampingRatio())
            << ", \"collideConnected\": " << (j->shouldCollideConnected() ? "true" : "false")
            << ", \"limitEnabled\": " << (j->isLimitEnabled() ? "true" : "false")
            << ", \"lowerLimit\": " << fmtNum(j->getLowerLimit())
            << ", \"upperLimit\": " << fmtNum(j->getUpperLimit())
            << ", \"motorEnabled\": " << (j->isMotorEnabled() ? "true" : "false")
            << ", \"motorSpeed\": " << fmtNum(j->getMotorSpeed())
            << ", \"maxMotorTorque\": " << fmtNum(j->getMaxMotorTorque())
            << "}" << ((i + 1 < whlJ.size()) ? "," : "") << "\n";
    }
    oss << "  ],\n";

    // Gear joints
    oss << "  \"gearJoints\": [\n";
    const auto& grJ = world.getGearJoints();
    for (std::size_t i = 0; i < grJ.size(); ++i)
    {
        const GearJoint* j = grJ[i];
        const int idx1 = (j->getType1() == GearJoint::LinkedType::Revolute)
            ? revMap[j->getRevolute1()]
            : prisMap[j->getPrismatic1()];
        const int idx2 = (j->getType2() == GearJoint::LinkedType::Revolute)
            ? revMap[j->getRevolute2()]
            : prisMap[j->getPrismatic2()];
        oss << "    {\"type1\": " << escapeJsonString(j->getType1() == GearJoint::LinkedType::Revolute ? "Revolute" : "Prismatic")
            << ", \"index1\": " << idx1
            << ", \"type2\": " << escapeJsonString(j->getType2() == GearJoint::LinkedType::Revolute ? "Revolute" : "Prismatic")
            << ", \"index2\": " << idx2
            << ", \"ratio\": " << fmtNum(j->getRatio())
            << ", \"collideConnected\": " << (j->shouldCollideConnected() ? "true" : "false")
            << "}" << ((i + 1 < grJ.size()) ? "," : "") << "\n";
    }
    oss << "  ],\n";

    // Soft bodies
    oss << "  \"softBodies\": [\n";
    const auto& softs = world.getSoftBodies();
    for (std::size_t i = 0; i < softs.size(); ++i)
    {
        const SoftBody* s = softs[i];
        oss << "    {\n";
        oss << "      \"pressure\": " << fmtNum(s->getPressure())
            << ",\n      \"areaStiffness\": " << fmtNum(s->getAreaStiffness())
            << ",\n      \"damping\": " << fmtNum(s->getDamping())
            << ",\n      \"friction\": " << fmtNum(s->getFriction())
            << ",\n      \"restitution\": " << fmtNum(s->getRestitution())
            << ",\n      \"tearable\": " << (s->isTearable() ? "true" : "false")
            << ",\n      \"maxStretchRatio\": " << fmtNum(s->getMaxStretchRatio())
            << ",\n      \"tearForce\": " << fmtNum(s->getTearForce())
            << ",\n      \"closedShape\": " << (s->isClosedShape() ? "true" : "false")
            << ",\n      \"filter\": ";
        writeFilter(oss, s->getCollisionFilter());
        oss << ",\n      \"particles\": [";
        for (std::size_t p = 0; p < s->getParticles().size(); ++p)
        {
            const SoftBodyParticle& pt = s->getParticles()[p];
            if (p > 0) oss << ", ";
            oss << "{\"pos\": ";
            writeVec2(oss, pt.position);
            oss << ", \"prev\": ";
            writeVec2(oss, pt.previousPosition);
            oss << ", \"mass\": " << fmtNum(pt.mass)
                << ", \"pinned\": " << (pt.inverseMass <= 0.0f ? "true" : "false")
                << ", \"radius\": " << fmtNum(pt.radius) << "}";
        }
        oss << "],\n      \"constraints\": [";
        for (std::size_t c = 0; c < s->getDistanceConstraints().size(); ++c)
        {
            const SoftBodyDistanceConstraint& dc = s->getDistanceConstraints()[c];
            if (c > 0) oss << ", ";
            oss << "{\"a\": " << dc.indexA << ", \"b\": " << dc.indexB
                << ", \"stiffness\": " << fmtNum(dc.stiffness)
                << ", \"collideEdge\": " << (dc.collideEdge ? "true" : "false") << "}";
        }
        oss << "],\n      \"boundary\": [";
        for (std::size_t bIdx = 0; bIdx < s->getBoundaryIndices().size(); ++bIdx)
        {
            if (bIdx > 0) oss << ", ";
            oss << s->getBoundaryIndices()[bIdx];
        }
        oss << "]\n    }" << ((i + 1 < softs.size()) ? "," : "") << "\n";
    }
    oss << "  ],\n";

    // Fluid volumes
    oss << "  \"fluidVolumes\": [\n";
    const auto& fluids = world.getFluidVolumes();
    for (std::size_t i = 0; i < fluids.size(); ++i)
    {
        const PhysicsWorld::FluidVolume* f = fluids[i];
        oss << "    {\"min\": ";
        writeVec2(oss, f->bounds.min);
        oss << ", \"max\": ";
        writeVec2(oss, f->bounds.max);
        oss << ", \"density\": " << fmtNum(f->density)
            << ", \"linearDrag\": " << fmtNum(f->linearDrag)
            << ", \"angularDrag\": " << fmtNum(f->angularDrag)
            << ", \"flowVelocity\": ";
        writeVec2(oss, f->flowVelocity);
        oss << ", \"enableBuoyancy\": " << (f->enableBuoyancy ? "true" : "false")
            << "}" << ((i + 1 < fluids.size()) ? "," : "") << "\n";
    }
    oss << "  ],\n";

    // Magnetic field zones (Lorentz force F = q v x B)
    oss << "  \"magneticFields\": [\n";
    const auto& magFields = world.getMagneticFields();
    for (std::size_t i = 0; i < magFields.size(); ++i)
    {
        const PhysicsWorld::MagneticField* mf = magFields[i];
        oss << "    {\"min\": ";
        writeVec2(oss, mf->bounds.min);
        oss << ", \"max\": ";
        writeVec2(oss, mf->bounds.max);
        oss << ", \"strengthB\": " << fmtNum(mf->strengthB)
            << ", \"enabled\": " << (mf->enabled ? "true" : "false")
            << "}" << ((i + 1 < magFields.size()) ? "," : "") << "\n";
    }
    oss << "  ],\n";

    // Linked portal pairs
    oss << "  \"portalPairs\": [\n";
    const auto& portals = world.getPortalPairs();
    for (std::size_t i = 0; i < portals.size(); ++i)
    {
        const PhysicsWorld::PortalPair* pp = portals[i];
        oss << "    {\"centerA\": ";
        writeVec2(oss, pp->centerA);
        oss << ", \"normalA\": ";
        writeVec2(oss, pp->normalA);
        oss << ", \"halfLengthA\": " << fmtNum(pp->halfLengthA)
            << ", \"centerB\": ";
        writeVec2(oss, pp->centerB);
        oss << ", \"normalB\": ";
        writeVec2(oss, pp->normalB);
        oss << ", \"halfLengthB\": " << fmtNum(pp->halfLengthB)
            << ", \"enabled\": " << (pp->enabled ? "true" : "false")
            << ", \"bidirectional\": " << (pp->bidirectional ? "true" : "false")
            << ", \"exitSpeedBoost\": " << fmtNum(pp->exitSpeedBoost)
            << "}" << ((i + 1 < portals.size()) ? "," : "") << "\n";
    }
    oss << "  ],\n";

    // Time-dilation zones
    oss << "  \"timeZones\": [\n";
    const auto& tZones = world.getTimeZones();
    for (std::size_t i = 0; i < tZones.size(); ++i)
    {
        const PhysicsWorld::TimeZone* tz = tZones[i];
        oss << "    {\"min\": ";
        writeVec2(oss, tz->bounds.min);
        oss << ", \"max\": ";
        writeVec2(oss, tz->bounds.max);
        oss << ", \"timeScale\": " << fmtNum(tz->timeScale)
            << ", \"enabled\": " << (tz->enabled ? "true" : "false")
            << "}" << ((i + 1 < tZones.size()) ? "," : "") << "\n";
    }
    oss << "  ],\n";

    // No-code trigger wiring rules
    oss << "  \"triggerRules\": [\n";
    const auto& tRules = world.getTriggerRules();
    for (std::size_t i = 0; i < tRules.size(); ++i)
    {
        const PhysicsWorld::TriggerRule* tr = tRules[i];
        oss << "    {\"eventType\": " << static_cast<int>(tr->eventType)
            << ", \"actionType\": " << static_cast<int>(tr->actionType)
            << ", \"sourceBody\": " << indexOfBody(tr->sourceBody)
            << ", \"targetBody\": " << indexOfBody(tr->targetBody)
            << ", \"threshold\": " << fmtNum(tr->threshold)
            << ", \"actionValue\": " << fmtNum(tr->actionValue)
            << ", \"keyCode\": " << tr->keyCode
            << ", \"oneShot\": " << (tr->oneShot ? "true" : "false")
            << ", \"enabled\": " << (tr->enabled ? "true" : "false")
            << "}" << ((i + 1 < tRules.size()) ? "," : "") << "\n";
    }
    oss << "  ],\n";

    // Thrusters
    oss << "  \"thrusters\": [\n";
    const auto& thrusters = world.getThrusters();
    for (std::size_t i = 0; i < thrusters.size(); ++i)
    {
        const PhysicsWorld::BodyThruster* t = thrusters[i];
        oss << "    {\"body\": " << indexOfBody(t->body)
            << ", \"localPoint\": ";
        writeVec2(oss, t->localPoint);
        oss << ", \"localDirection\": ";
        writeVec2(oss, t->localDirection);
        oss << ", \"thrustForce\": " << fmtNum(t->thrustForce)
            << ", \"enabled\": " << (t->enabled ? "true" : "false")
            << ", \"stage\": " << t->stage
            << ", \"fuelCapacity\": " << fmtNum(t->fuelCapacity)
            << ", \"fuelRemaining\": " << fmtNum(t->fuelRemaining)
            << ", \"burnRate\": " << fmtNum(t->burnRate)
            << ", \"burnDelay\": " << fmtNum(t->burnDelay)
            << ", \"ignitionTimer\": " << fmtNum(t->ignitionTimer)
            << ", \"isRCS\": " << (t->isRCS ? "true" : "false")
            << "}" << ((i + 1 < thrusters.size()) ? "," : "") << "\n";
    }
    oss << "  ],\n";

    // Gravity wells (planets/moons + atmospheric shells)
    oss << "  \"gravityWells\": [\n";
    const auto& wells = world.getGravityWells();
    for (std::size_t i = 0; i < wells.size(); ++i)
    {
        const PhysicsWorld::GravityWell* gw = wells[i];
        oss << "    {\"body\": " << indexOfBody(gw->body)
            << ", \"center\": ";
        writeVec2(oss, gw->center);
        oss << ", \"strengthMu\": " << fmtNum(gw->strengthMu)
            << ", \"minRadius\": " << fmtNum(gw->minRadius)
            << ", \"maxRadius\": " << fmtNum(gw->maxRadius)
            << ", \"atmosphereRadius\": " << fmtNum(gw->atmosphereRadius)
            << ", \"atmosphereDensity\": " << fmtNum(gw->atmosphereDensity)
            << ", \"enabled\": " << (gw->enabled ? "true" : "false")
            << "}" << ((i + 1 < wells.size()) ? "," : "") << "\n";
    }
    oss << "  ],\n";

    // Stage decouplers
    oss << "  \"stageDecouplers\": [\n";
    const auto& decouplers = world.getStageDecouplers();
    for (std::size_t i = 0; i < decouplers.size(); ++i)
    {
        const PhysicsWorld::StageDecoupler* sd = decouplers[i];
        auto it = weldMap.find(sd->weldJoint);
        const int wIdx = (it != weldMap.end()) ? it->second : -1;
        oss << "    {\"weldJoint\": " << wIdx
            << ", \"stage\": " << sd->stage
            << ", \"separationImpulse\": " << fmtNum(sd->separationImpulse)
            << ", \"triggered\": " << (sd->triggered ? "true" : "false")
            << "}" << ((i + 1 < decouplers.size()) ? "," : "") << "\n";
    }
    oss << "  ],\n";

    // Kinematic drivers
    oss << "  \"kinematicDrivers\": [\n";
    const auto& kDrivers = world.getKinematicDrivers();
    for (std::size_t i = 0; i < kDrivers.size(); ++i)
    {
        const PhysicsWorld::KinematicDriver* kd = kDrivers[i];
        oss << "    {\"body\": " << indexOfBody(kd->body)
            << ", \"mode\": " << static_cast<int>(kd->mode)
            << ", \"easing\": " << static_cast<int>(kd->easing)
            << ", \"speed\": " << fmtNum(kd->speed)
            << ", \"distanceTraveled\": " << fmtNum(kd->distanceTraveled)
            << ", \"waitTime\": " << fmtNum(kd->waitTime)
            << ", \"dwellTimer\": " << fmtNum(kd->dwellTimer)
            << ", \"forward\": " << (kd->forward ? "true" : "false")
            << ", \"orbitCenter\": ";
        writeVec2(oss, kd->orbitCenter);
        oss << ", \"orbitRadius\": " << fmtNum(kd->orbitRadius)
            << ", \"angularSpeed\": " << fmtNum(kd->angularSpeed)
            << ", \"orientAlongPath\": " << (kd->orientAlongPath ? "true" : "false")
            << ", \"baseAngle\": " << fmtNum(kd->baseAngle)
            << ", \"swingAmplitudeRad\": " << fmtNum(kd->swingAmplitudeRad)
            << ", \"targetSpinRate\": " << fmtNum(kd->targetSpinRate)
            << ", \"enabled\": " << (kd->enabled ? "true" : "false")
            << ", \"waypoints\": [";
        for (std::size_t w = 0; w < kd->waypoints.size(); ++w)
        {
            if (w > 0) oss << ", ";
            writeVec2(oss, kd->waypoints[w]);
        }
        oss << "]}" << ((i + 1 < kDrivers.size()) ? "," : "") << "\n";
    }
    oss << "  ],\n";

    // SPH fluid & granular particles
    oss << "  \"sphParticles\": [\n";
    const auto& sphPts = world.getSPHFluid().getParticles();
    for (std::size_t i = 0; i < sphPts.size(); ++i)
    {
        const SPHParticle& p = sphPts[i];
        oss << "    {\"p\": ";
        writeVec2(oss, p.position);
        oss << ", \"v\": ";
        writeVec2(oss, p.velocity);
        oss << ", \"m\": " << static_cast<int>(p.material)
            << "}" << ((i + 1 < sphPts.size()) ? "," : "") << "\n";
    }
    oss << "  ],\n";

    // Surface tags (conveyor / one-way platform)
    oss << "  \"surfaceTags\": [\n";
    for (std::size_t i = 0; i < surfaceTags.size(); ++i)
    {
        const SceneSurfaceTag& tag = surfaceTags[i];
        oss << "    {\"body\": " << tag.bodyIndex
            << ", \"conveyorSpeed\": " << fmtNum(tag.conveyorSpeed)
            << ", \"oneWayPlatform\": " << (tag.oneWayPlatform ? "true" : "false")
            << "}" << ((i + 1 < surfaceTags.size()) ? "," : "") << "\n";
    }
    oss << "  ]\n";
    oss << "}\n";

    return oss.str();
}

bool SceneSerializer::deserializeFromJson(
    const std::string& jsonText,
    PhysicsWorld& outWorld,
    SerializedSceneData& outData,
    RigidBody* externalGroundBody,
    std::string* outError
)
{
    JsonParser parser(jsonText);
    JsonValue root;
    if (!parser.parse(root) || root.type != JsonValue::Type::Object)
    {
        if (outError != nullptr)
        {
            *outError = "Invalid JSON root object";
        }
        return false;
    }

    const JsonValue* bodiesArr = root.find("bodies");
    const JsonValue* planesArr = root.find("planes");
    const JsonValue* distArr = root.find("distanceJoints");
    const JsonValue* revArr = root.find("revoluteJoints");
    const JsonValue* weldArr = root.find("weldJoints");
    const JsonValue* prisArr = root.find("prismaticJoints");
    const JsonValue* pulArr = root.find("pulleyJoints");
    const JsonValue* whlArr = root.find("wheelJoints");
    const JsonValue* grArr = root.find("gearJoints");
    const JsonValue* softArr = root.find("softBodies");
    const JsonValue* fluidArr = root.find("fluidVolumes");
    const JsonValue* thrArr = root.find("thrusters");
    const JsonValue* gwArr = root.find("gravityWells");
    const JsonValue* decArr = root.find("stageDecouplers");
    const JsonValue* kinArr = root.find("kinematicDrivers");
    const JsonValue* surfArr = root.find("surfaceTags");

    const std::size_t bodyCap = std::max<std::size_t>(512, bodiesArr ? bodiesArr->arrVal.size() + 64 : 512);
    const std::size_t jointCap = std::max<std::size_t>(128,
        std::max({
            distArr ? distArr->arrVal.size() : 0,
            revArr ? revArr->arrVal.size() : 0,
            weldArr ? weldArr->arrVal.size() : 0,
            prisArr ? prisArr->arrVal.size() : 0,
            whlArr ? whlArr->arrVal.size() : 0
        }) + 32
    );

    outWorld = PhysicsWorld();
    outData.clearAndReserve(
        bodyCap,
        jointCap,
        std::max<std::size_t>(64, softArr ? softArr->arrVal.size() + 16 : 64),
        std::max<std::size_t>(32, fluidArr ? fluidArr->arrVal.size() + 8 : 32),
        std::max<std::size_t>(128, thrArr ? thrArr->arrVal.size() + 16 : 128),
        std::max<std::size_t>(16, planesArr ? planesArr->arrVal.size() + 8 : 16),
        std::max<std::size_t>(128, kinArr ? kinArr->arrVal.size() + 16 : 128),
        std::max<std::size_t>(32, gwArr ? gwArr->arrVal.size() + 8 : 32),
        std::max<std::size_t>(64, decArr ? decArr->arrVal.size() + 16 : 64)
    );

    // 1. World config
    if (const JsonValue* wObj = root.find("world"); wObj != nullptr && wObj->type == JsonValue::Type::Object)
    {
        outWorld.setGravity(readVec2(*wObj, "gravity", Vector2(0.0f, 9.8f)));
        outWorld.setSolverIterations(wObj->asInt("solverIterations", 10));
        outWorld.setPositionIterations(wObj->asInt("positionIterations", 4));
        outWorld.setSoftBodyIterations(wObj->asInt("softBodyIterations", 5));
        outWorld.setWarmStarting(wObj->asBool("warmStarting", true));
        outWorld.setSleepingEnabled(wObj->asBool("sleeping", true));
        outWorld.setContinuousCollisionEnabled(wObj->asBool("ccd", true));
        outWorld.setCoulombConstant(wObj->asFloat("coulombConstant", 25.0f));
    }

    // 2. Planes
    if (planesArr != nullptr && planesArr->type == JsonValue::Type::Array)
    {
        for (const JsonValue& pv : planesArr->arrVal)
        {
            outData.planes.emplace_back(
                readVec2(pv, "normal", Vector2(0.0f, -1.0f)),
                pv.asFloat("distance", 0.0f),
                pv.asFloat("restitution", 0.2f),
                pv.asFloat("staticFriction", 0.5f),
                pv.asFloat("dynamicFriction", 0.3f)
            );
            outData.planes.back().setCollisionFilter(readFilter(pv, "filter"));
            outWorld.addPlane(&outData.planes.back());
        }
    }

    // 3. Bodies
    if (bodiesArr != nullptr && bodiesArr->type == JsonValue::Type::Array)
    {
        for (const JsonValue& bv : bodiesArr->arrVal)
        {
            const BodyType bType = stringToBodyType(bv.asString("bodyType", "Dynamic"));
            const float dynamicMass = bv.asFloat("dynamicMass", bv.asFloat("mass", 1.0f));
            const float initMass = (bType == BodyType::Static) ? 0.0f : std::max(0.001f, dynamicMass);
            const Vector2 pos = readVec2(bv, "position");
            const float rot = bv.asFloat("rotation", 0.0f);
            const float rest = std::clamp(bv.asFloat("restitution", 0.2f), 0.0f, 1.0f);
            const std::string shape = bv.asString("shape", "Circle");

            if (shape == "AABB")
            {
                const Vector2 he = readVec2(bv, "halfExtents", Vector2(0.5f, 0.5f));
                outData.bodies.emplace_back(initMass, pos, AABBCollider(he.x, he.y), rest);
            }
            else if (shape == "OBB")
            {
                const Vector2 he = readVec2(bv, "halfExtents", Vector2(0.5f, 0.5f));
                outData.bodies.emplace_back(initMass, pos, OBBCollider(he.x, he.y), rot, rest);
            }
            else if (shape == "Polygon")
            {
                std::vector<Vector2> verts;
                if (const JsonValue* va = bv.find("vertices"); va != nullptr && va->type == JsonValue::Type::Array)
                {
                    for (const JsonValue& pt : va->arrVal)
                    {
                        verts.push_back(readVec2Elem(pt));
                    }
                }
                if (verts.size() < 3)
                {
                    outData.bodies.emplace_back(initMass, pos, PolygonCollider::makeRegular(5, 0.5f), rot, rest);
                }
                else
                {
                    outData.bodies.emplace_back(initMass, pos, PolygonCollider(verts), rot, rest);
                }
            }
            else if (shape == "Capsule")
            {
                outData.bodies.emplace_back(
                    initMass,
                    pos,
                    CapsuleCollider(bv.asFloat("radius", 0.25f), bv.asFloat("halfLength", 0.5f)),
                    rot,
                    rest
                );
            }
            else if (shape == "Compound")
            {
                std::vector<CompoundChildShape> children;
                if (const JsonValue* ca = bv.find("children"); ca != nullptr && ca->type == JsonValue::Type::Array)
                {
                    for (const JsonValue& cObj : ca->arrVal)
                    {
                        CompoundChildShape child;
                        if (readCompoundChild(cObj, child))
                        {
                            children.push_back(child);
                        }
                    }
                }
                if (children.empty())
                {
                    children.push_back(CompoundCollider::makeCircle(0.5f));
                }
                outData.bodies.emplace_back(initMass, pos, CompoundCollider(children, false), rot, rest);
            }
            else if (shape == "Chain")
            {
                std::vector<Vector2> verts;
                if (const JsonValue* va = bv.find("vertices"); va != nullptr && va->type == JsonValue::Type::Array)
                {
                    for (const JsonValue& pt : va->arrVal)
                    {
                        verts.push_back(readVec2Elem(pt));
                    }
                }
                const ChainCollider chain(
                    verts,
                    bv.asBool("loop", false),
                    bv.asBool("oneSided", true),
                    bv.asFloat("edgeRadius", 0.02f)
                );
                outData.bodies.emplace_back(initMass, pos, chain, rot, rest);
            }
            else
            {
                outData.bodies.emplace_back(initMass, pos, bv.asFloat("radius", 0.5f), rest);
            }

            RigidBody& body = outData.bodies.back();
            body.setBodyType(bType);

            const float dynFric = std::max(0.0f, bv.asFloat("dynamicFriction", 0.3f));
            const float statFric = std::max(dynFric, bv.asFloat("staticFriction", 0.5f));
            body.getMaterial().setDynamicFriction(0.0f);
            body.getMaterial().setStaticFriction(statFric);
            body.getMaterial().setDynamicFriction(dynFric);
            body.getMaterial().setRollingResistance(std::max(0.0f, bv.asFloat("rollingResistance", 0.0f)));

            body.setLinearDamping(std::max(0.0f, bv.asFloat("linearDamping", 0.0f)));
            body.setAngularDamping(std::max(0.0f, bv.asFloat("angularDamping", 0.0f)));
            body.setCanSleep(bv.asBool("canSleep", true));
            body.setBullet(bv.asBool("isBullet", false));
            body.setSensor(bv.asBool("isSensor", false));
            body.setAerodynamicsEnabled(bv.asBool("aeroEnabled", false));
            body.setAeroLiftCoefficient(bv.asFloat("aeroLift", 1.4f));
            body.setAeroDragCoefficient(bv.asFloat("aeroDrag", 0.35f));
            body.setAeroMagnusCoefficient(bv.asFloat("aeroMagnus", 0.45f));
            body.setFracturable(bv.asBool("fracturable", false));
            body.setFractureImpulseThreshold(bv.asFloat("fractureThreshold", 14.0f));
            body.setFractureShardCount(bv.asInt("fractureShards", 6));
            body.setFractureGeneration(bv.asInt("fractureGen", 0));
            body.setMaxFractureDepth(bv.asInt("maxFractureDepth", 2));
            body.setSticky(bv.asBool("sticky", false));
            body.setStickyThreshold(bv.asFloat("stickyThreshold", 1.0f));
            body.setStickyBreakForce(bv.asFloat("stickyBreakForce", 35.0f));
            body.setStickyBreakTorque(bv.asFloat("stickyBreakTorque", 18.0f));
            body.setElectricCharge(bv.asFloat("electricCharge", 0.0f));
            body.setTemperature(bv.asFloat("temperature", 20.0f));
            body.setIgnitionTemp(bv.asFloat("ignitionTemp", 260.0f));
            body.setFlammable(bv.asBool("flammable", false));
            body.setBurning(bv.asBool("burning", false));
            body.setBurnTimer(bv.asFloat("burnTimer", 0.0f));
            body.setExplosive(bv.asBool("explosive", false));
            body.setExplosiveRadius(bv.asFloat("explosiveRadius", 4.2f));
            body.setExplosiveStrength(bv.asFloat("explosiveStrength", 28.0f));
            body.setExplosiveFuse(bv.asFloat("explosiveFuse", 0.65f));
            body.setSoundEnabled(bv.asBool("soundEnabled", true));
            body.setSoundMaterial(bv.asInt("soundMaterial", 0));
            body.setCustomImpactSoundPath(bv.asString("customImpactSoundPath", ""));
            body.setCollisionFilter(readFilter(bv, "filter"));

            if (bType != BodyType::Static)
            {
                body.setVelocity(readVec2(bv, "velocity"));
                body.setAngularVelocity(bv.asFloat("angularVelocity", 0.0f));
                body.setAwake(bv.asBool("awake", true));
            }
            outWorld.addBody(&body);
        }
    }

    auto resolveBody = [&outData, externalGroundBody](int idx) -> RigidBody*
    {
        if (idx >= 0 && static_cast<std::size_t>(idx) < outData.bodies.size())
        {
            return &outData.bodies[static_cast<std::size_t>(idx)];
        }
        return externalGroundBody;
    };

    // 4. Joints
    if (distArr != nullptr && distArr->type == JsonValue::Type::Array)
    {
        for (const JsonValue& jv : distArr->arrVal)
        {
            if (jv.asBool("broken", false)) continue;
            RigidBody* a = resolveBody(jv.asInt("bodyA", -1));
            RigidBody* b = resolveBody(jv.asInt("bodyB", -1));
            if (a == nullptr || b == nullptr || a == b) continue;
            outData.distanceJoints.emplace_back(
                a, b,
                readVec2(jv, "anchorA"),
                readVec2(jv, "anchorB"),
                jv.asFloat("frequencyHz", 0.0f),
                jv.asFloat("dampingRatio", 0.0f),
                jv.asBool("collideConnected", true)
            );
            outData.distanceJoints.back().setRestLength(jv.asFloat("restLength", outData.distanceJoints.back().getRestLength()));
            outData.distanceJoints.back().setMaxForce(jv.asFloat("maxForce", 0.0f));
            outWorld.addDistanceJoint(&outData.distanceJoints.back());
        }
    }

    if (revArr != nullptr && revArr->type == JsonValue::Type::Array)
    {
        for (const JsonValue& jv : revArr->arrVal)
        {
            if (jv.asBool("broken", false)) continue;
            RigidBody* a = resolveBody(jv.asInt("bodyA", -1));
            RigidBody* b = resolveBody(jv.asInt("bodyB", -1));
            if (a == nullptr || b == nullptr || a == b) continue;
            outData.revoluteJoints.emplace_back(
                a, b,
                readVec2(jv, "anchor"),
                jv.asBool("collideConnected", false)
            );
            RevoluteJoint& j = outData.revoluteJoints.back();
            j.enableMotor(jv.asBool("motorEnabled", false));
            j.setMotorSpeed(jv.asFloat("motorSpeed", 0.0f));
            j.setMaxMotorTorque(jv.asFloat("maxMotorTorque", 0.0f));
            j.enableLimit(jv.asBool("limitEnabled", false));
            j.setLimits(jv.asFloat("lowerLimit", 0.0f), jv.asFloat("upperLimit", 0.0f));
            j.setMaxForce(jv.asFloat("maxForce", 0.0f));
            j.setMaxTorque(jv.asFloat("maxTorque", 0.0f));
            outWorld.addRevoluteJoint(&j);
        }
    }

    std::vector<WeldJoint*> weldList;
    if (weldArr != nullptr && weldArr->type == JsonValue::Type::Array)
    {
        weldList.resize(weldArr->arrVal.size(), nullptr);
        for (std::size_t wi = 0; wi < weldArr->arrVal.size(); ++wi)
        {
            const JsonValue& jv = weldArr->arrVal[wi];
            if (jv.asBool("broken", false)) continue;
            RigidBody* a = resolveBody(jv.asInt("bodyA", -1));
            RigidBody* b = resolveBody(jv.asInt("bodyB", -1));
            if (a == nullptr || b == nullptr || a == b) continue;
            outData.weldJoints.emplace_back(
                a, b,
                readVec2(jv, "anchor"),
                jv.asFloat("frequencyHz", 0.0f),
                jv.asFloat("dampingRatio", 0.0f),
                jv.asBool("collideConnected", false)
            );
            outData.weldJoints.back().setMaxForce(jv.asFloat("maxForce", 0.0f));
            outData.weldJoints.back().setMaxTorque(jv.asFloat("maxTorque", 0.0f));
            outData.weldJoints.back().setStickyBond(jv.asBool("stickyBond", false));
            outWorld.addWeldJoint(&outData.weldJoints.back());
            weldList[wi] = &outData.weldJoints.back();
        }
    }

    if (prisArr != nullptr && prisArr->type == JsonValue::Type::Array)
    {
        for (const JsonValue& jv : prisArr->arrVal)
        {
            RigidBody* a = resolveBody(jv.asInt("bodyA", -1));
            RigidBody* b = resolveBody(jv.asInt("bodyB", -1));
            if (a == nullptr || b == nullptr || a == b) continue;
            outData.prismaticJoints.emplace_back(
                a, b,
                readVec2(jv, "anchor"),
                readVec2(jv, "axis", Vector2(1.0f, 0.0f)),
                jv.asBool("collideConnected", false)
            );
            PrismaticJoint& j = outData.prismaticJoints.back();
            j.enableLimit(jv.asBool("limitEnabled", false));
            j.setLimits(jv.asFloat("lowerLimit", 0.0f), jv.asFloat("upperLimit", 0.0f));
            j.enableMotor(jv.asBool("motorEnabled", false));
            j.setMotorSpeed(jv.asFloat("motorSpeed", 0.0f));
            j.setMaxMotorForce(jv.asFloat("maxMotorForce", 0.0f));
            outWorld.addPrismaticJoint(&j);
        }
    }

    if (pulArr != nullptr && pulArr->type == JsonValue::Type::Array)
    {
        for (const JsonValue& jv : pulArr->arrVal)
        {
            RigidBody* a = resolveBody(jv.asInt("bodyA", -1));
            RigidBody* b = resolveBody(jv.asInt("bodyB", -1));
            if (a == nullptr || b == nullptr || a == b) continue;
            outData.pulleyJoints.emplace_back(
                a, b,
                readVec2(jv, "groundAnchorA"),
                readVec2(jv, "groundAnchorB"),
                readVec2(jv, "anchorA"),
                readVec2(jv, "anchorB"),
                jv.asFloat("ratio", 1.0f),
                jv.asBool("collideConnected", true)
            );
            outWorld.addPulleyJoint(&outData.pulleyJoints.back());
        }
    }

    if (whlArr != nullptr && whlArr->type == JsonValue::Type::Array)
    {
        for (const JsonValue& jv : whlArr->arrVal)
        {
            RigidBody* a = resolveBody(jv.asInt("bodyA", -1));
            RigidBody* b = resolveBody(jv.asInt("bodyB", -1));
            if (a == nullptr || b == nullptr || a == b) continue;
            outData.wheelJoints.emplace_back(
                a, b,
                readVec2(jv, "anchor"),
                readVec2(jv, "axis", Vector2(0.0f, 1.0f)),
                jv.asFloat("frequencyHz", 4.0f),
                jv.asFloat("dampingRatio", 0.7f),
                jv.asBool("collideConnected", false)
            );
            WheelJoint& j = outData.wheelJoints.back();
            j.enableLimit(jv.asBool("limitEnabled", false));
            j.setLimits(jv.asFloat("lowerLimit", 0.0f), jv.asFloat("upperLimit", 0.0f));
            j.enableMotor(jv.asBool("motorEnabled", false));
            j.setMotorSpeed(jv.asFloat("motorSpeed", 0.0f));
            j.setMaxMotorTorque(jv.asFloat("maxMotorTorque", 0.0f));
            outWorld.addWheelJoint(&j);
        }
    }

    if (grArr != nullptr && grArr->type == JsonValue::Type::Array)
    {
        for (const JsonValue& jv : grArr->arrVal)
        {
            const bool isRev1 = (jv.asString("type1", "Revolute") == "Revolute");
            const bool isRev2 = (jv.asString("type2", "Revolute") == "Revolute");
            const int idx1 = jv.asInt("index1", -1);
            const int idx2 = jv.asInt("index2", -1);
            const float ratio = jv.asFloat("ratio", 1.0f);
            const bool cc = jv.asBool("collideConnected", true);

            if (isRev1 && isRev2 &&
                idx1 >= 0 && static_cast<std::size_t>(idx1) < outData.revoluteJoints.size() &&
                idx2 >= 0 && static_cast<std::size_t>(idx2) < outData.revoluteJoints.size())
            {
                outData.gearJoints.emplace_back(&outData.revoluteJoints[idx1], &outData.revoluteJoints[idx2], ratio, cc);
                outWorld.addGearJoint(&outData.gearJoints.back());
            }
            else if (isRev1 && !isRev2 &&
                     idx1 >= 0 && static_cast<std::size_t>(idx1) < outData.revoluteJoints.size() &&
                     idx2 >= 0 && static_cast<std::size_t>(idx2) < outData.prismaticJoints.size())
            {
                outData.gearJoints.emplace_back(&outData.revoluteJoints[idx1], &outData.prismaticJoints[idx2], ratio, cc);
                outWorld.addGearJoint(&outData.gearJoints.back());
            }
            else if (!isRev1 && isRev2 &&
                     idx1 >= 0 && static_cast<std::size_t>(idx1) < outData.prismaticJoints.size() &&
                     idx2 >= 0 && static_cast<std::size_t>(idx2) < outData.revoluteJoints.size())
            {
                outData.gearJoints.emplace_back(&outData.prismaticJoints[idx1], &outData.revoluteJoints[idx2], ratio, cc);
                outWorld.addGearJoint(&outData.gearJoints.back());
            }
            else if (!isRev1 && !isRev2 &&
                     idx1 >= 0 && static_cast<std::size_t>(idx1) < outData.prismaticJoints.size() &&
                     idx2 >= 0 && static_cast<std::size_t>(idx2) < outData.prismaticJoints.size())
            {
                outData.gearJoints.emplace_back(&outData.prismaticJoints[idx1], &outData.prismaticJoints[idx2], ratio, cc);
                outWorld.addGearJoint(&outData.gearJoints.back());
            }
        }
    }

    // 5. Soft bodies
    if (softArr != nullptr && softArr->type == JsonValue::Type::Array)
    {
        for (const JsonValue& sv : softArr->arrVal)
        {
            SoftBody sb;
            sb.setDamping(sv.asFloat("damping", 0.995f));
            sb.setFriction(sv.asFloat("friction", 0.35f));
            sb.setRestitution(sv.asFloat("restitution", 0.1f));
            sb.setTearable(sv.asBool("tearable", false));
            sb.setMaxStretchRatio(sv.asFloat("maxStretchRatio", 2.15f));
            sb.setTearForce(sv.asFloat("tearForce", 0.0f));
            sb.setCollisionFilter(readFilter(sv, "filter"));

            if (const JsonValue* pa = sv.find("particles"); pa != nullptr && pa->type == JsonValue::Type::Array)
            {
                for (const JsonValue& pv : pa->arrVal)
                {
                    const Vector2 curPos = readVec2(pv, "pos");
                    const Vector2 prevPos = readVec2(pv, "prev", curPos);
                    const std::size_t idx = sb.addParticle(
                        curPos,
                        pv.asFloat("mass", 1.0f),
                        pv.asFloat("radius", 0.06f)
                    );
                    if (pv.asBool("pinned", false))
                    {
                        sb.pinParticle(idx, true);
                    }
                    sb.getParticles()[idx].previousPosition = prevPos;
                }
            }

            if (const JsonValue* ca = sv.find("constraints"); ca != nullptr && ca->type == JsonValue::Type::Array)
            {
                for (const JsonValue& cv : ca->arrVal)
                {
                    const int a = cv.asInt("a", -1);
                    const int b = cv.asInt("b", -1);
                    if (a >= 0 && b >= 0 &&
                        static_cast<std::size_t>(a) < sb.getParticles().size() &&
                        static_cast<std::size_t>(b) < sb.getParticles().size())
                    {
                        sb.addDistanceConstraint(
                            static_cast<std::size_t>(a),
                            static_cast<std::size_t>(b),
                            cv.asFloat("stiffness", 0.9f),
                            cv.asBool("collideEdge", true)
                        );
                    }
                }
            }

            if (sv.asBool("closedShape", false))
            {
                if (const JsonValue* ba = sv.find("boundary"); ba != nullptr && ba->type == JsonValue::Type::Array)
                {
                    std::vector<std::size_t> boundary;
                    for (const JsonValue& idxVal : ba->arrVal)
                    {
                        if (idxVal.type == JsonValue::Type::Number)
                        {
                            boundary.push_back(static_cast<std::size_t>(std::llround(idxVal.numVal)));
                        }
                    }
                    if (boundary.size() >= 3)
                    {
                        sb.enableAreaPreservation(
                            boundary,
                            sv.asFloat("pressure", 1.0f),
                            sv.asFloat("areaStiffness", 0.8f)
                        );
                    }
                }
            }

            outData.softBodies.push_back(std::move(sb));
            outWorld.addSoftBody(&outData.softBodies.back());
        }
    }

    // 6. Fluids
    if (fluidArr != nullptr && fluidArr->type == JsonValue::Type::Array)
    {
        for (const JsonValue& fv : fluidArr->arrVal)
        {
            outData.fluidVolumes.push_back(PhysicsWorld::FluidVolume{
                WorldAABB{ readVec2(fv, "min"), readVec2(fv, "max") },
                fv.asFloat("density", 2.0f),
                fv.asFloat("linearDrag", 2.5f),
                fv.asFloat("angularDrag", 1.5f),
                readVec2(fv, "flowVelocity"),
                fv.asBool("enableBuoyancy", true)
            });
            outWorld.addFluidVolume(&outData.fluidVolumes.back());
        }
    }

    // 6b. Magnetic fields
    if (const JsonValue* magArr = root.find("magneticFields");
        magArr != nullptr && magArr->type == JsonValue::Type::Array)
    {
        outData.magneticFields.reserve(std::max<std::size_t>(32, magArr->arrVal.size() + 8));
        for (const JsonValue& mv : magArr->arrVal)
        {
            outData.magneticFields.push_back(PhysicsWorld::MagneticField{
                WorldAABB{ readVec2(mv, "min"), readVec2(mv, "max") },
                mv.asFloat("strengthB", 2.0f),
                mv.asBool("enabled", true)
            });
            outWorld.addMagneticField(&outData.magneticFields.back());
        }
    }

    // 6c. Portal pairs
    if (const JsonValue* portalArr = root.find("portalPairs");
        portalArr != nullptr && portalArr->type == JsonValue::Type::Array)
    {
        outData.portalPairs.reserve(std::max<std::size_t>(32, portalArr->arrVal.size() + 8));
        for (const JsonValue& pv : portalArr->arrVal)
        {
            PhysicsWorld::PortalPair pp;
            pp.centerA = readVec2(pv, "centerA");
            pp.normalA = readVec2(pv, "normalA", Vector2(1.0f, 0.0f));
            pp.halfLengthA = std::max(0.25f, pv.asFloat("halfLengthA", 0.85f));
            pp.centerB = readVec2(pv, "centerB");
            pp.normalB = readVec2(pv, "normalB", Vector2(-1.0f, 0.0f));
            pp.halfLengthB = std::max(0.25f, pv.asFloat("halfLengthB", 0.85f));
            pp.enabled = pv.asBool("enabled", true);
            pp.bidirectional = pv.asBool("bidirectional", true);
            pp.exitSpeedBoost = pv.asFloat("exitSpeedBoost", 1.0f);
            outData.portalPairs.push_back(pp);
            outWorld.addPortalPair(&outData.portalPairs.back());
        }
    }

    // 6d. Time-dilation zones
    if (const JsonValue* tzArr = root.find("timeZones");
        tzArr != nullptr && tzArr->type == JsonValue::Type::Array)
    {
        outData.timeZones.reserve(std::max<std::size_t>(32, tzArr->arrVal.size() + 8));
        for (const JsonValue& tv : tzArr->arrVal)
        {
            outData.timeZones.push_back(PhysicsWorld::TimeZone{
                WorldAABB{ readVec2(tv, "min"), readVec2(tv, "max") },
                std::clamp(tv.asFloat("timeScale", 0.25f), 0.05f, 4.0f),
                tv.asBool("enabled", true)
            });
            outWorld.addTimeZone(&outData.timeZones.back());
        }
    }

    // 6e. No-code trigger rules
    if (const JsonValue* ruleArr = root.find("triggerRules");
        ruleArr != nullptr && ruleArr->type == JsonValue::Type::Array)
    {
        outData.triggerRules.reserve(std::max<std::size_t>(64, ruleArr->arrVal.size() + 16));
        for (const JsonValue& rv : ruleArr->arrVal)
        {
            PhysicsWorld::TriggerRule tr;
            tr.eventType = static_cast<PhysicsWorld::TriggerEventType>(std::clamp(rv.asInt("eventType", 0), 0, 3));
            tr.actionType = static_cast<PhysicsWorld::TriggerActionType>(std::clamp(rv.asInt("actionType", 5), 0, 5));
            tr.sourceBody = resolveBody(rv.asInt("sourceBody", -1));
            tr.targetBody = resolveBody(rv.asInt("targetBody", -1));
            tr.threshold = rv.asFloat("threshold", 2.0f);
            tr.actionValue = rv.asFloat("actionValue", 16.0f);
            tr.keyCode = std::clamp(rv.asInt("keyCode", 4), 0, 9);
            tr.oneShot = rv.asBool("oneShot", false);
            tr.enabled = rv.asBool("enabled", true);
            outData.triggerRules.push_back(tr);
            outWorld.addTriggerRule(&outData.triggerRules.back());
        }
    }

    // 7. Thrusters
    if (thrArr != nullptr && thrArr->type == JsonValue::Type::Array)
    {
        for (const JsonValue& tv : thrArr->arrVal)
        {
            RigidBody* target = resolveBody(tv.asInt("body", -1));
            if (target == nullptr || target == externalGroundBody)
            {
                continue;
            }
            PhysicsWorld::BodyThruster thr;
            thr.body = target;
            thr.localPoint = readVec2(tv, "localPoint");
            thr.localDirection = readVec2(tv, "localDirection", Vector2(0.0f, -1.0f));
            thr.thrustForce = tv.asFloat("thrustForce", 25.0f);
            thr.enabled = tv.asBool("enabled", true);
            thr.stage = std::clamp(tv.asInt("stage", 1), 1, 4);
            thr.fuelCapacity = tv.asFloat("fuelCapacity", 0.0f);
            thr.fuelRemaining = tv.asFloat("fuelRemaining", thr.fuelCapacity);
            thr.burnRate = tv.asFloat("burnRate", 1.0f);
            thr.burnDelay = tv.asFloat("burnDelay", 0.0f);
            thr.ignitionTimer = tv.asFloat("ignitionTimer", 0.0f);
            thr.isRCS = tv.asBool("isRCS", false);
            outData.thrusters.push_back(thr);
            outWorld.addThruster(&outData.thrusters.back());
        }
    }

    // 7a2. Gravity wells & Stage decouplers
    if (gwArr != nullptr && gwArr->type == JsonValue::Type::Array)
    {
        for (const JsonValue& gwv : gwArr->arrVal)
        {
            const int bodyIdx = gwv.asInt("body", -1);
            RigidBody* attached = (bodyIdx >= 0) ? resolveBody(bodyIdx) : nullptr;
            if (attached == externalGroundBody)
            {
                attached = nullptr;
            }
            PhysicsWorld::GravityWell gw;
            gw.body = attached;
            gw.center = readVec2(gwv, "center");
            gw.strengthMu = gwv.asFloat("strengthMu", 260.0f);
            gw.minRadius = gwv.asFloat("minRadius", 2.0f);
            gw.maxRadius = gwv.asFloat("maxRadius", 45.0f);
            gw.atmosphereRadius = gwv.asFloat("atmosphereRadius", 3.4f);
            gw.atmosphereDensity = gwv.asFloat("atmosphereDensity", 1.2f);
            gw.enabled = gwv.asBool("enabled", true);
            outData.gravityWells.push_back(gw);
            outWorld.addGravityWell(&outData.gravityWells.back());
        }
    }

    if (decArr != nullptr && decArr->type == JsonValue::Type::Array)
    {
        for (const JsonValue& dv : decArr->arrVal)
        {
            const int wIdx = dv.asInt("weldJoint", -1);
            if (wIdx < 0 || static_cast<std::size_t>(wIdx) >= weldList.size())
            {
                continue;
            }
            WeldJoint* wj = weldList[static_cast<std::size_t>(wIdx)];
            if (wj == nullptr || wj->isBroken())
            {
                continue;
            }
            PhysicsWorld::StageDecoupler sd;
            sd.weldJoint = wj;
            sd.stage = std::clamp(dv.asInt("stage", 2), 1, 4);
            sd.separationImpulse = dv.asFloat("separationImpulse", 4.5f);
            sd.triggered = dv.asBool("triggered", false);
            outData.stageDecouplers.push_back(sd);
            outWorld.addStageDecoupler(&outData.stageDecouplers.back());
        }
    }

    // 7b. Kinematic drivers
    if (kinArr != nullptr && kinArr->type == JsonValue::Type::Array)
    {
        for (const JsonValue& kv : kinArr->arrVal)
        {
            RigidBody* target = resolveBody(kv.asInt("body", -1));
            if (target == nullptr || target == externalGroundBody)
            {
                continue;
            }
            PhysicsWorld::KinematicDriver kd;
            kd.body = target;
            kd.mode = static_cast<PhysicsWorld::KinematicMotionMode>(
                std::clamp(kv.asInt("mode", 1), 0, 4)
            );
            kd.easing = static_cast<PhysicsWorld::KinematicEasing>(
                std::clamp(kv.asInt("easing", 1), 0, 1)
            );
            kd.speed = kv.asFloat("speed", 2.5f);
            kd.distanceTraveled = kv.asFloat("distanceTraveled", 0.0f);
            kd.waitTime = kv.asFloat("waitTime", 0.0f);
            kd.dwellTimer = kv.asFloat("dwellTimer", 0.0f);
            kd.forward = kv.asBool("forward", true);
            kd.orbitCenter = readVec2(kv, "orbitCenter");
            kd.orbitRadius = kv.asFloat("orbitRadius", 3.0f);
            kd.angularSpeed = kv.asFloat("angularSpeed", 1.4f);
            kd.orientAlongPath = kv.asBool("orientAlongPath", false);
            kd.baseAngle = kv.asFloat("baseAngle", 0.0f);
            kd.swingAmplitudeRad = kv.asFloat("swingAmplitudeRad", 0.785398f);
            kd.targetSpinRate = kv.asFloat("targetSpinRate", 0.0f);
            kd.enabled = kv.asBool("enabled", true);
            if (const JsonValue* wpArr = kv.find("waypoints");
                wpArr != nullptr && wpArr->type == JsonValue::Type::Array)
            {
                for (const JsonValue& wv : wpArr->arrVal)
                {
                    kd.waypoints.push_back(readVec2Elem(wv));
                }
            }
            outData.kinematicDrivers.push_back(kd);
            outWorld.addKinematicDriver(&outData.kinematicDrivers.back());
        }
    }

    // 7b. SPH fluid & granular particles
    if (const JsonValue* sphArr = root.find("sphParticles");
        sphArr != nullptr && sphArr->type == JsonValue::Type::Array)
    {
        outWorld.clearSPHParticles();
        for (const JsonValue& sv : sphArr->arrVal)
        {
            const int matInt = std::clamp(sv.asInt("m", 0), 0, 3);
            outWorld.getSPHFluid().addParticle(
                readVec2(sv, "p"),
                static_cast<SPHMaterial>(matInt),
                readVec2(sv, "v")
            );
        }
    }

    // 8. Surface tags
    if (surfArr != nullptr && surfArr->type == JsonValue::Type::Array)
    {
        for (const JsonValue& sv : surfArr->arrVal)
        {
            outData.surfaceTags.push_back(SceneSurfaceTag{
                sv.asInt("body", -1),
                sv.asFloat("conveyorSpeed", 0.0f),
                sv.asBool("oneWayPlatform", false)
            });
        }
    }

    return true;
}

bool SceneSerializer::saveToFile(
    const std::string& filePath,
    const PhysicsWorld& world,
    const std::vector<SceneSurfaceTag>& surfaceTags,
    std::string* outError
)
{
    std::ofstream file(filePath, std::ios::binary | std::ios::trunc);
    if (!file.is_open())
    {
        if (outError != nullptr)
        {
            *outError = "Could not open file for writing: " + filePath;
        }
        return false;
    }

    const std::string json = serializeToJson(world, surfaceTags);
    file.write(json.data(), static_cast<std::streamsize>(json.size()));
    if (!file.good())
    {
        if (outError != nullptr)
        {
            *outError = "Failed while writing file: " + filePath;
        }
        return false;
    }
    return true;
}

bool SceneSerializer::loadFromFile(
    const std::string& filePath,
    PhysicsWorld& outWorld,
    SerializedSceneData& outData,
    RigidBody* externalGroundBody,
    std::string* outError
)
{
    std::ifstream file(filePath, std::ios::binary);
    if (!file.is_open())
    {
        if (outError != nullptr)
        {
            *outError = "Could not open file for reading: " + filePath;
        }
        return false;
    }

    std::ostringstream buffer;
    buffer << file.rdbuf();
    return deserializeFromJson(
        buffer.str(),
        outWorld,
        outData,
        externalGroundBody,
        outError
    );
}
