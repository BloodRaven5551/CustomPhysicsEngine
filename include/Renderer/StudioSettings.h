#pragma once

#include <algorithm>
#include <cctype>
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
               motionTrailsEnabled == other.motionTrailsEnabled;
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
            << "  \"motionTrailsEnabled\": " << b(motionTrailsEnabled) << "\n"
            << "}\n";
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
        }
        return parsedAny;
    }
};
