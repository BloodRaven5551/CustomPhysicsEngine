#include "Renderer/FileDialog.h"

#include <SDL.h>

#ifdef _WIN32
#ifndef NOMINMAX
#define NOMINMAX
#endif
#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif
#include <windows.h>
#include <commdlg.h>
#include <SDL_syswm.h>
#endif

namespace
{
#ifdef _WIN32
    HWND getWin32WindowHandle(SDL_Window* ownerWindow)
    {
        if (ownerWindow == nullptr)
        {
            return nullptr;
        }
        SDL_SysWMinfo wmInfo;
        SDL_VERSION(&wmInfo.version);
        if (SDL_GetWindowWMInfo(ownerWindow, &wmInfo) == SDL_TRUE &&
            wmInfo.subsystem == SDL_SYSWM_WINDOWS)
        {
            return wmInfo.info.win.window;
        }
        return nullptr;
    }
#endif
}

namespace FileDialog
{
    std::string openSceneFile(SDL_Window* ownerWindow)
    {
#ifdef _WIN32
        char fileBuffer[1024] = {};

        OPENFILENAMEA ofn{};
        ofn.lStructSize = sizeof(OPENFILENAMEA);
        ofn.hwndOwner = getWin32WindowHandle(ownerWindow);
        ofn.lpstrFilter = "Physics Studio Scene (*.json)\0*.json\0All Files (*.*)\0*.*\0";
        ofn.lpstrFile = fileBuffer;
        ofn.nMaxFile = static_cast<DWORD>(sizeof(fileBuffer));
        ofn.lpstrDefExt = "json";
        ofn.lpstrTitle = "Open Physics Studio Scene";
        ofn.Flags = OFN_PATHMUSTEXIST | OFN_FILEMUSTEXIST | OFN_NOCHANGEDIR | OFN_EXPLORER;

        if (GetOpenFileNameA(&ofn) == TRUE)
        {
            return std::string(fileBuffer);
        }
        return "";
#else
        (void)ownerWindow;
        return "";
#endif
    }

    std::string saveSceneFile(
        const std::string& defaultFileName,
        SDL_Window* ownerWindow
    )
    {
#ifdef _WIN32
        char fileBuffer[1024] = {};
        if (!defaultFileName.empty())
        {
            const std::size_t copyLen =
                defaultFileName.size() < sizeof(fileBuffer) - 1
                    ? defaultFileName.size()
                    : sizeof(fileBuffer) - 1;
            defaultFileName.copy(fileBuffer, copyLen);
            fileBuffer[copyLen] = '\0';
        }

        OPENFILENAMEA ofn{};
        ofn.lStructSize = sizeof(OPENFILENAMEA);
        ofn.hwndOwner = getWin32WindowHandle(ownerWindow);
        ofn.lpstrFilter = "Physics Studio Scene (*.json)\0*.json\0All Files (*.*)\0*.*\0";
        ofn.lpstrFile = fileBuffer;
        ofn.nMaxFile = static_cast<DWORD>(sizeof(fileBuffer));
        ofn.lpstrDefExt = "json";
        ofn.lpstrTitle = "Save Physics Studio Scene";
        ofn.Flags = OFN_PATHMUSTEXIST | OFN_OVERWRITEPROMPT | OFN_NOCHANGEDIR | OFN_EXPLORER;

        if (GetSaveFileNameA(&ofn) == TRUE)
        {
            return std::string(fileBuffer);
        }
        return "";
#else
        (void)defaultFileName;
        (void)ownerWindow;
        return "";
#endif
    }
}
