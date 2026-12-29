#pragma once
// Shared RA2 UI widgets, asset lookup, and install picker helpers extracted from simtest/main.cpp.
#include <filesystem>
#include <functional>
#include <string>
#include <vector>

#include "raylib.h"
#include "audio/audio_engine.hpp"
#include "arena_catalog.hpp"
#include "scene_types.hpp"

extern bool gUiInputBlocked;
extern ra2::audio::AudioEngine* gUiAudio;

struct UiTexBg {
    Texture2D tex{};
    Color bg{0, 0, 0, 255};
};

struct Install {
    std::string path;
    int teams = 0, components = 0;
    bool metadataReady = false;
};

void playUiClick(float vol = 0.60f, float pitch = 1.0f);
void playWorkshopSfx(const char* clip, float vol = 0.68f);
bool uiButton(Rectangle r, const char* label, bool selected = false, bool enabled = true, int fontSize = 18);
std::string fitText(const std::string& s, int maxW, int fontSize);
bool samePath(const std::string& a, const std::string& b);
int uiPickList(Rectangle r, const char* title, const std::vector<BotEntry>& items, int& scroll, const std::string& current);
int uiBotList(Rectangle r, const char* title, const std::vector<BotEntry>& items, float& scroll, const std::string& current,
              const std::string& assets, int anchorClass, bool useWeight7 = true,
              const std::function<void(int, std::string&, std::string&, Texture2D&)>& groupHeaderFn = nullptr,
              bool drawFrame = true, Texture2D fallbackThumb = {}, bool gridMode = true);
std::string findUiFile(const std::filesystem::path& exeDir, const std::string& assets, const std::string& rel);
Texture2D uiTex(const std::filesystem::path& exeDir, const std::string& assets, const std::string& rel);
UiTexBg uiTexWithBg(const std::filesystem::path& exeDir, const std::string& assets, const std::string& rel, Color fallbackBg = {18, 22, 28, 255});
std::vector<BotEntry> filteredBots(const std::vector<BotEntry>& src, int weightFilter, bool useWeight7 = true,
                                   bool allowCheatbot2 = true);
bool matchesBotSearch(const BotEntry& e, const std::string& query, const std::string& groupName);
void drawCementBg(Texture2D bg, float sw, float sh);
bool uiRa2Button(Rectangle r, const char* label, bool selected = false, bool enabled = true, int fontSize = 18);
void uiCheckbox(Rectangle hit, const char* label, bool& val, Texture2D texOn, Texture2D texOff, int fontSize = 16, bool clickSfx = true);
void drawTiledDialogBg(Texture2D pat, Rectangle r);
bool uiRadio(Rectangle hit, const char* label, bool selected, Texture2D texOn, Texture2D texOff, int fontSize = 16);
bool uiHorizSlider(Rectangle trackHit, float& val01, bool& dragging, bool& releasedNow, Texture2D knobTex);
bool uiDropdownButton(Rectangle r, const char* text, Texture2D texDown, bool open);
bool uiIntSlider(Rectangle trackHit, int& val, int minVal, int maxVal, int& dragId, int myId, Texture2D knobTex);
int uiArenaList(Rectangle r, const std::vector<ra2::ArenaEntry>& allArenas, const std::vector<int>& indices,
                int currentArenaIdx, float& scroll);
void drawWrappedText(const std::string& text, Rectangle area, int fontSize, Color col);
int drawBottomNav(float sw, float sh, Texture2D gearTex, const char* b0, bool e0,
                  const char* b1, bool e1, const char* b2, bool e2);
bool uiTextInput(Rectangle r, std::string& text, int& activeId, int myId, int maxLen,
                 const char* placeholder, bool multiLine, Color textCol, int fontSize,
                 bool inputAllowed = true);
bool hasMusicFolderTracks(const std::string& assetsRoot, const std::string& folderName);
bool looksLikeGameRoot(const std::filesystem::path& d);
std::vector<std::string> loadSavedInstalls(const std::filesystem::path& exeDir);
void saveInstalls(const std::filesystem::path& exeDir, const std::vector<Install>& all, const std::vector<std::string>& autoFound);
Install describeInstall(const std::filesystem::path& root);
std::vector<Install> findGameInstalls(const std::filesystem::path& exeDir, std::vector<std::string>& autoFound);
std::string pickInstall(std::vector<Install>& installs, const std::vector<std::string>& autoFound, const std::filesystem::path& exeDir);
std::string findDataDir(const std::filesystem::path& exeDir);
void showFatal(const std::string& line1, const std::string& line2);
