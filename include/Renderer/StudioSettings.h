#pragma once

#include <algorithm>
#include <array>
#include <cctype>
#include <cmath>
#include <fstream>
#include <sstream>
#include <string>

#include "Renderer/EditorUI.h"

/**
 * @brief Lightweight persisted studio preferences (saved to settings.json).
 */
struct StudioSettings
{
    bool lightMode = false;
    int accentColorIndex = 0; // 0=Blue, 1=Amber, 2=Teal, 3=Rose, 4=Violet
    int heatmapMode = 0;      // 0=Off, 1=Speed, 2=Temperature, 3=KE, 4=Sleep/Motion

    bool showGrid = true;
    bool snapToGrid = false;
    bool drawContacts = true;
    bool drawBroadPhaseAABBs = false;
    bool drawVelocityVectors = false;
    bool drawCenterMarkers = false;
    bool highlightSleepingBodies = true;
    bool drawOrbitPredictions = true;

    bool leftToolbarCollapsed = false;
    bool sidebarCollapsed = false;
    bool outlinerExpanded = false;
    bool showPrefabShelf = false;

    bool ccdEnabled = true;
    bool warmStartingEnabled = true;
    bool sleepingEnabled = true;
    int solverIterations = 10;
    int positionIterations = 4;

    bool vfxEnabled = true;
    bool motionTrailsEnabled = true;

    bool audioEnabled = true;
    bool showSoundRipples = true;
    float masterVolume = 0.72f;
    std::array<bool, 8> audioEventMuted{};
    std::array<std::string, 8> audioCustomPaths{};

    void captureFrom(const EditorViewState& s)
    {
        lightMode = s.lightMode;
        accentColorIndex = std::clamp(s.accentColorIndex, 0, 4);
        heatmapMode = std::clamp(s.heatmapMode, 0, 4);
        showGrid = s.showGrid;
        snapToGrid = s.snapToGrid;
        drawContacts = s.drawContacts;
        drawBroadPhaseAABBs = s.drawBroadPhaseAABBs;
        drawVelocityVectors = s.drawVelocityVectors;
        drawCenterMarkers = s.drawCenterMarkers;
        highlightSleepingBodies = s.highlightSleepingBodies;
        drawOrbitPredictions = s.drawOrbitPredictions;
        leftToolbarCollapsed = s.leftToolbarCollapsed;
        sidebarCollapsed = s.sidebarCollapsed;
        outlinerExpanded = s.outlinerExpanded;
        showPrefabShelf = s.showPrefabShelf;
        ccdEnabled = s.ccdEnabled;
        warmStartingEnabled = s.warmStartingEnabled;
        sleepingEnabled = s.sleepingEnabled;
        solverIterations = std::clamp(s.solverIterations, 1, 60);
        positionIterations = std::clamp(s.positionIterations, 1, 30);
        vfxEnabled = s.vfxEnabled;
        motionTrailsEnabled = s.motionTrailsEnabled;
        audioEnabled = s.audioEnabled;
        showSoundRipples = s.showSoundRipples;
        masterVolume = std::clamp(s.masterVolume, 0.0f, 1.0f);
        audioEventMuted = s.audioEventMuted;
        audioCustomPaths = s.audioCustomPaths;
    }

    void applyTo(EditorViewState& s) const
    {
        s.lightMode = lightMode;
        s.accentColorIndex = std::clamp(accentColorIndex, 0, 4);
        s.heatmapMode = std::clamp(heatmapMode, 0, 4);
        s.showGrid = showGrid;
        s.snapToGrid = snapToGrid;
        s.drawContacts = drawContacts;
        s.drawBroadPhaseAABBs = drawBroadPhaseAABBs;
        s.drawVelocityVectors = drawVelocityVectors;
        s.drawCenterMarkers = drawCenterMarkers;
        s.highlightSleepingBodies = highlightSleepingBodies;
        s.drawOrbitPredictions = drawOrbitPredictions;
        s.leftToolbarCollapsed = leftToolbarCollapsed;
        s.sidebarCollapsed = sidebarCollapsed;
        s.outlinerExpanded = outlinerExpanded;
        s.showPrefabShelf = showPrefabShelf;
        s.ccdEnabled = ccdEnabled;
        s.warmStartingEnabled = warmStartingEnabled;
        s.sleepingEnabled = sleepingEnabled;
        s.solverIterations = std::clamp(solverIterations, 1, 60);
        s.positionIterations = std::clamp(positionIterations, 1, 30);
        s.vfxEnabled = vfxEnabled;
        s.motionTrailsEnabled = motionTrailsEnabled;
        s.audioEnabled = audioEnabled;
        s.showSoundRipples = showSoundRipples;
        s.masterVolume = std::clamp(masterVolume, 0.0f, 1.0f);
        s.audioEventMuted = audioEventMuted;
        s.audioCustomPaths = audioCustomPaths;
    }

    bool equals(const StudioSettings& other) const
    {
        return lightMode == other.lightMode &&
               accentColorIndex == other.accentColorIndex &&
               heatmapMode == other.heatmapMode &&
               showGrid == other.showGrid &&
               snapToGrid == other.snapToGrid &&
               drawContacts == other.drawContacts &&
               drawBroadPhaseAABBs == other.drawBroadPhaseAABBs &&
               drawVelocityVectors == other.drawVelocityVectors &&
               drawCenterMarkers == other.drawCenterMarkers &&
               highlightSleepingBodies == other.highlightSleepingBodies &&
               drawOrbitPredictions == other.drawOrbitPredictions &&
               leftToolbarCollapsed == other.leftToolbarCollapsed &&
               sidebarCollapsed == other.sidebarCollapsed &&
               outlinerExpanded == other.outlinerExpanded &&
               showPrefabShelf == other.showPrefabShelf &&
               ccdEnabled == other.ccdEnabled &&
               warmStartingEnabled == other.warmStartingEnabled &&
               sleepingEnabled == other.sleepingEnabled &&
               solverIterations == other.solverIterations &&
               positionIterations == other.positionIterations &&
               vfxEnabled == other.vfxEnabled &&
               motionTrailsEnabled == other.motionTrailsEnabled &&
               audioEnabled == other.audioEnabled &&
               showSoundRipples == other.showSoundRipples &&
               std::fabs(masterVolume - other.masterVolume) < 0.001f &&
               audioEventMuted == other.audioEventMuted &&
               audioCustomPaths == other.audioCustomPaths;
    }

    bool saveToFile(const std::string& path = "settings.json") const
    {
        std::ofstream out(path, std::ios::trunc);
        if (!out.is_open())
        {
            return false;
        }
        auto b = [](bool v) { return v ? "true" : "false"; };
        out << "{\n"
            << "  \"lightMode\": " << b(lightMode) << ",\n"
            << "  \"accentColorIndex\": " << std::clamp(accentColorIndex, 0, 4) << ",\n"
            << "  \"heatmapMode\": " << std::clamp(heatmapMode, 0, 4) << ",\n"
            << "  \"showGrid\": " << b(showGrid) << ",\n"
            << "  \"snapToGrid\": " << b(snapToGrid) << ",\n"
            << "  \"drawContacts\": " << b(drawContacts) << ",\n"
            << "  \"drawBroadPhaseAABBs\": " << b(drawBroadPhaseAABBs) << ",\n"
            << "  \"drawVelocityVectors\": " << b(drawVelocityVectors) << ",\n"
            << "  \"drawCenterMarkers\": " << b(drawCenterMarkers) << ",\n"
            << "  \"highlightSleepingBodies\": " << b(highlightSleepingBodies) << ",\n"
            << "  \"drawOrbitPredictions\": " << b(drawOrbitPredictions) << ",\n"
            << "  \"leftToolbarCollapsed\": " << b(leftToolbarCollapsed) << ",\n"
            << "  \"sidebarCollapsed\": " << b(sidebarCollapsed) << ",\n"
            << "  \"outlinerExpanded\": " << b(outlinerExpanded) << ",\n"
            << "  \"showPrefabShelf\": " << b(showPrefabShelf) << ",\n"
            << "  \"ccdEnabled\": " << b(ccdEnabled) << ",\n"
            << "  \"warmStartingEnabled\": " << b(warmStartingEnabled) << ",\n"
            << "  \"sleepingEnabled\": " << b(sleepingEnabled) << ",\n"
            << "  \"solverIterations\": " << std::clamp(solverIterations, 1, 60) << ",\n"
            << "  \"positionIterations\": " << std::clamp(positionIterations, 1, 30) << ",\n"
            << "  \"vfxEnabled\": " << b(vfxEnabled) << ",\n"
            << "  \"motionTrailsEnabled\": " << b(motionTrailsEnabled) << ",\n"
            << "  \"audioEnabled\": " << b(audioEnabled) << ",\n"
            << "  \"showSoundRipples\": " << b(showSoundRipples) << ",\n"
            << "  \"masterVolume\": " << std::clamp(masterVolume, 0.0f, 1.0f) << ",\n";
        auto escapeStr = [](const std::string& raw)
        {
            std::string out;
            out.reserve(raw.size());
            for (char ch : raw)
            {
                if (ch == '\\') out += "\\\\";
                else if (ch == '"') out += "\\\"";
                else out.push_back(ch);
            }
            return out;
        };
        for (std::size_t i = 0; i < 8; ++i)
        {
            out << "  \"audioMuted_" << i << "\": " << b(audioEventMuted[i]) << ",\n";
            out << "  \"audioPath_" << i << "\": \"" << escapeStr(audioCustomPaths[i]) << "\""
                << (i + 1 < 8 ? ",\n" : "\n");
        }
        out << "}\n";
        return out.good();
    }

    bool loadFromFile(const std::string& path = "settings.json")
    {
        std::ifstream in(path);
        if (!in.is_open())
        {
            return false;
        }
        auto trim = [](std::string s)
        {
            while (!s.empty() && (std::isspace(static_cast<unsigned char>(s.front())) || s.front() == '"'))
            {
                s.erase(s.begin());
            }
            while (!s.empty() && (std::isspace(static_cast<unsigned char>(s.back())) || s.back() == ',' || s.back() == '"'))
            {
                s.pop_back();
            }
            return s;
        };

        std::string line;
        bool parsedAny = false;
        while (std::getline(in, line))
        {
            const std::size_t colon = line.find(':');
            if (colon == std::string::npos)
            {
                continue;
            }
            const std::string key = trim(line.substr(0, colon));
            const std::string val = trim(line.substr(colon + 1));
            auto parseBool = [&]() -> bool { return val == "true" || val == "1"; };
            auto parseInt = [&](int fallback, int lo, int hi) -> int
            {
                try
                {
                    return std::clamp(std::stoi(val), lo, hi);
                }
                catch (...)
                {
                    return fallback;
                }
            };
            auto parseFloat = [&](float fallback, float lo, float hi) -> float
            {
                try
                {
                    return std::clamp(std::stof(val), lo, hi);
                }
                catch (...)
                {
                    return fallback;
                }
            };
            auto unescapeStr = [](const std::string& raw)
            {
                std::string out;
                out.reserve(raw.size());
                for (std::size_t k = 0; k < raw.size(); ++k)
                {
                    if (raw[k] == '\\' && k + 1 < raw.size() && (raw[k + 1] == '\\' || raw[k + 1] == '"'))
                    {
                        out.push_back(raw[k + 1]);
                        ++k;
                    }
                    else
                    {
                        out.push_back(raw[k]);
                    }
                }
                return out;
            };

            if (key == "lightMode") { lightMode = parseBool(); parsedAny = true; }
            else if (key == "accentColorIndex") { accentColorIndex = parseInt(accentColorIndex, 0, 4); parsedAny = true; }
            else if (key == "heatmapMode") { heatmapMode = parseInt(heatmapMode, 0, 4); parsedAny = true; }
            else if (key == "showGrid") { showGrid = parseBool(); parsedAny = true; }
            else if (key == "snapToGrid") { snapToGrid = parseBool(); parsedAny = true; }
            else if (key == "drawContacts") { drawContacts = parseBool(); parsedAny = true; }
            else if (key == "drawBroadPhaseAABBs") { drawBroadPhaseAABBs = parseBool(); parsedAny = true; }
            else if (key == "drawVelocityVectors") { drawVelocityVectors = parseBool(); parsedAny = true; }
            else if (key == "drawCenterMarkers") { drawCenterMarkers = parseBool(); parsedAny = true; }
            else if (key == "highlightSleepingBodies") { highlightSleepingBodies = parseBool(); parsedAny = true; }
            else if (key == "drawOrbitPredictions") { drawOrbitPredictions = parseBool(); parsedAny = true; }
            else if (key == "leftToolbarCollapsed") { leftToolbarCollapsed = parseBool(); parsedAny = true; }
            else if (key == "sidebarCollapsed") { sidebarCollapsed = parseBool(); parsedAny = true; }
            else if (key == "outlinerExpanded") { outlinerExpanded = parseBool(); parsedAny = true; }
            else if (key == "showPrefabShelf") { showPrefabShelf = parseBool(); parsedAny = true; }
            else if (key == "ccdEnabled") { ccdEnabled = parseBool(); parsedAny = true; }
            else if (key == "warmStartingEnabled") { warmStartingEnabled = parseBool(); parsedAny = true; }
            else if (key == "sleepingEnabled") { sleepingEnabled = parseBool(); parsedAny = true; }
            else if (key == "solverIterations") { solverIterations = parseInt(solverIterations, 1, 60); parsedAny = true; }
            else if (key == "positionIterations") { positionIterations = parseInt(positionIterations, 1, 30); parsedAny = true; }
            else if (key == "vfxEnabled") { vfxEnabled = parseBool(); parsedAny = true; }
            else if (key == "motionTrailsEnabled") { motionTrailsEnabled = parseBool(); parsedAny = true; }
            else if (key == "audioEnabled") { audioEnabled = parseBool(); parsedAny = true; }
            else if (key == "showSoundRipples") { showSoundRipples = parseBool(); parsedAny = true; }
            else if (key == "masterVolume") { masterVolume = parseFloat(masterVolume, 0.0f, 1.0f); parsedAny = true; }
            else if (key.rfind("audioMuted_", 0) == 0 && key.size() == 12)
            {
                const int idx = key[11] - '0';
                if (idx >= 0 && idx < 8) { audioEventMuted[static_cast<std::size_t>(idx)] = parseBool(); parsedAny = true; }
            }
            else if (key.rfind("audioPath_", 0) == 0 && key.size() == 11)
            {
                const int idx = key[10] - '0';
                if (idx >= 0 && idx < 8) { audioCustomPaths[static_cast<std::size_t>(idx)] = unescapeStr(val); parsedAny = true; }
            }
        }
        return parsedAny;
    }
};
