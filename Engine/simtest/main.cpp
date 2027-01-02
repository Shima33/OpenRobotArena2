// RA2 physics sandbox: the viewer front end (main menu, four-slot match setup) plus a Jolt physics world.
// Standalone: shares no files or runtime state with ra2_viewer. Press P in a match to drop placeholder bodies.
// Usage: OpenRobotArena2 [file.bot] [--assets DIR] [--data DIR] [--arena FILE] [--shot out.png] [--yaw DEG] [--pitch DEG] [--dist M] [--drop]
// With no bot argument the main menu opens; with a bot (or --shot) it opens that bot directly in the viewer.
#include <algorithm>
#include <array>
#include <atomic>
#include <cctype>
#include <cstdarg>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <ctime>
#include <exception>
#include <filesystem>
#include <fstream>
#include <functional>
#include <iterator>
#include <limits>
#include <map>
#include <memory>
#include <random>
#include <set>
#include <sstream>
#include <string>
#include <thread>
#include <tuple>
#include <typeinfo>
#include <unordered_set>
#include <vector>

#include "raylib.h"
#include "raymath.h"
#include "rlgl.h"
#include "formats/bot.hpp"
#include "formats/cfz.hpp"
#include "formats/gib.hpp"
#include "audio/audio_engine.hpp"
#include "audio/crowd_director.hpp"
#include "audio/announcer.hpp"
#include "game/ai_data.hpp"
#include "game/arena_script.hpp"
#include "game/install_scan.hpp"
#include "game/chassis_builder.hpp"
#include "game/combat.hpp"
#include "game/component_placer.hpp"
#include "game/input_router.hpp"
#include "game/paint_shop.hpp"
#include "game/split_screen.hpp"
#include "game/camera_director.hpp"
#include "game/ra2_config.hpp"
#include "game/team_hq.hpp"
#include "game/weight_class.hpp"
#include "game/wiring_editor.hpp"
#include "scene/bot_assembly.hpp"
#include "sim/physics_world.hpp"
#include "sim/arena_hulls.hpp"
#include "bot_ai.hpp"
#include "chassis_decals.hpp"
#include "chassis_deform.hpp"
#include "particles.hpp"
#include "arena_catalog.hpp"
#include "annihilator.hpp"
#include "rumble_inspect.hpp"
#include "crash_dump.hpp"

namespace fs = std::filesystem;
using namespace ra2;

#include "scene_types.hpp"
#include "ui_widgets.hpp"
#include "sim_types.hpp"
#include "match_audio.hpp"
#include "opaque_batcher.hpp"
#include "sim_script_host.hpp"
namespace {
void ra2RaylibTraceLog(int logLevel, const char* text, va_list args) {
    char buf[1024] = {};
    if (text) std::vsnprintf(buf, sizeof(buf), text, args);
    if (logLevel >= LOG_WARNING) recordGraphicsLogLine(logLevel, buf);
    const bool verbose = (std::getenv("RA2_RAYLIB_LOG") != nullptr);
    if (verbose || logLevel >= LOG_WARNING) {
        const char* tag = (logLevel == LOG_TRACE) ? "TRACE"
                        : (logLevel == LOG_DEBUG) ? "DEBUG"
                        : (logLevel == LOG_INFO) ? "INFO"
                        : (logLevel == LOG_WARNING) ? "WARNING"
                        : (logLevel == LOG_ERROR) ? "ERROR"
                        : (logLevel == LOG_FATAL) ? "FATAL" : "LOG";
        std::fprintf(stderr, "%s: %s\n", tag, buf);
        std::fflush(stderr);
    }
    // Deliberately do NOT call exit(1) on LOG_FATAL so IsWindowReady() can show a clear dialog/fallback.
}
}  // namespace

int main(int argc, char** argv) {
    bool wantConsoleAlloc = (std::getenv("RA2_CONSOLE") != nullptr);
    for (int i = 1; i < argc; ++i) {
        if (std::strcmp(argv[i], "--console") == 0) wantConsoleAlloc = true;
    }
    if (wantConsoleAlloc || argc > 1) {
        attachOrAllocConsole(wantConsoleAlloc);
    }
    installCrashHandler();
    setCrashStage("init");
    SetTraceLogCallback(ra2RaylibTraceLog);
    SetTraceLogLevel(std::getenv("RA2_RAYLIB_LOG") ? LOG_ALL : LOG_WARNING);
    try {
    std::string botPath, arenaPath, assets, data, shot, outPath, cliMode, benchOutPath;
    std::vector<std::string> botPaths;
    float shotDist = 0.f;
    float shotYaw = 35, shotPitch = 25;
    int spawnIdx = 0, headlessRuns = 1, shotStatic = 0, shotWatch = 0, cliBots = 0;
    float headlessSecs = 3.f, cliBenchSecs = 0.f;
    bool noChassis = false, explicitBot = false, menuShot = false, setupShot = false, setupArenaShot = false, setupRobotsShot = false, forceLauncher = false;
    bool chooseShot = false, meshesShot = false, overviewShot = false, ghostShot = false, fourShot = false, dropShot = false, headless = false, untilOver = false;
    for (int i = 1; i < argc; ++i) {
        std::string a = argv[i];
        if (a == "--assets" && i + 1 < argc) assets = argv[++i];
        else if (a == "--data" && i + 1 < argc) data = argv[++i];
        else if (a == "--arena" && i + 1 < argc) arenaPath = argv[++i];
        else if (a == "--mode" && i + 1 < argc) cliMode = argv[++i];
        else if (a == "--bots" && i + 1 < argc) cliBots = std::max(2, std::atoi(argv[++i]));
        else if (a == "--spawn" && i + 1 < argc) spawnIdx = std::max(0, std::atoi(argv[++i]) - 1);
        else if (a == "--nochassis") noChassis = true;
        else if (a == "--shot" && i + 1 < argc) shot = argv[++i];
        else if (a == "--yaw" && i + 1 < argc) shotYaw = static_cast<float>(std::atof(argv[++i]));
        else if (a == "--pitch" && i + 1 < argc) shotPitch = static_cast<float>(std::atof(argv[++i]));
        else if (a == "--dist" && i + 1 < argc) shotDist = static_cast<float>(std::atof(argv[++i]));
        else if (a == "--static" && i + 1 < argc) shotStatic = std::max(0, std::atoi(argv[++i]));
        else if (a == "--watch" && i + 1 < argc) shotWatch = std::max(0, std::atoi(argv[++i]));
        else if (a == "--ghost") ghostShot = true;
        else if (a == "--four") fourShot = true;
        else if (a == "--overview") overviewShot = true;
        else if (a == "--drop") dropShot = true;
        else if (a == "--headless") {
            headless = true; dropShot = true;
            if (i + 1 < argc && std::isdigit(static_cast<unsigned char>(argv[i + 1][0])))
                headlessSecs = std::max(0.1f, static_cast<float>(std::atof(argv[++i])));
        }
        else if (a == "--runs" && i + 1 < argc) headlessRuns = std::max(1, std::atoi(argv[++i]));
        else if (a == "--until-over") untilOver = true;
        else if (a == "--out" && i + 1 < argc) outPath = argv[++i];
        else if (a == "--bench" && i + 1 < argc) cliBenchSecs = std::max(0.5f, static_cast<float>(std::atof(argv[++i])));
        else if (a == "--bench-out" && i + 1 < argc) benchOutPath = argv[++i];
        else if (a == "--console") {}
        else if (a == "--launcher") forceLauncher = true;
        else if (a == "--meshes") meshesShot = true;
        else if (a == "--menu") menuShot = true;
        else if (a == "--setup") { menuShot = true; setupShot = true; }
        else if (a == "--setup-arena") { menuShot = true; setupShot = true; setupArenaShot = true; }
        else if (a == "--setup-robots") { menuShot = true; setupShot = true; setupRobotsShot = true; }
        else if (a == "--choose") { menuShot = true; setupShot = true; setupRobotsShot = true; chooseShot = true; }
        else { if (botPath.empty()) botPath = a; botPaths.push_back(a); explicitBot = true; }
    }

    const char* benchEnv = std::getenv("RA2_BENCH_SECS");
    const float benchSecs = (cliBenchSecs > 0.f) ? cliBenchSecs
                          : (benchEnv ? std::max(0.5f, static_cast<float>(std::atof(benchEnv))) : 0.f);
    if (benchSecs > 0.f) dropShot = true;
    setCrashHeadless(headless || !shot.empty() || benchSecs > 0.f);
    struct BenchProf {
        bool enabled = false;
        double loadBotsMs = 0.0, startDropMs = 0.0;
        double curAiSnapMs = 0.0, curAiThinkMs = 0.0, curAiDriveMs = 0.0;
        double curPhysMs = 0.0, curCombatFxMs = 0.0, curRulesMs = 0.0;
        double curPoseCullMs = 0.0, curAudioMs = 0.0;
        double curDrawOpaqueMs = 0.0, curDrawTransMs = 0.0, curHudSwapMs = 0.0;
        int curPhysSteps = 0, curTransItems = 0;
        double sumAiSnapMs = 0.0, sumAiThinkMs = 0.0, sumAiDriveMs = 0.0;
        double sumPhysMs = 0.0, sumCombatFxMs = 0.0, sumRulesMs = 0.0;
        double sumPoseCullMs = 0.0, sumAudioMs = 0.0;
        double sumDrawOpaqueMs = 0.0, sumDrawTransMs = 0.0, sumHudSwapMs = 0.0;
        std::uint64_t sumPhysSteps = 0, sumTransItems = 0;
        std::vector<double> frameMsSamples;
        void resetCur() {
            curAiSnapMs = curAiThinkMs = curAiDriveMs = 0.0;
            curPhysMs = curCombatFxMs = curRulesMs = 0.0;
            curPoseCullMs = curAudioMs = 0.0;
            curDrawOpaqueMs = curDrawTransMs = curHudSwapMs = 0.0;
            curPhysSteps = curTransItems = 0;
        }
        void commitCur(double frameMs) {
            sumAiSnapMs += curAiSnapMs;
            sumAiThinkMs += curAiThinkMs;
            sumAiDriveMs += curAiDriveMs;
            sumPhysMs += curPhysMs;
            sumCombatFxMs += curCombatFxMs;
            sumRulesMs += curRulesMs;
            sumPoseCullMs += curPoseCullMs;
            sumAudioMs += curAudioMs;
            sumDrawOpaqueMs += curDrawOpaqueMs;
            sumDrawTransMs += curDrawTransMs;
            sumHudSwapMs += curHudSwapMs;
            sumPhysSteps += static_cast<std::uint64_t>(curPhysSteps);
            sumTransItems += static_cast<std::uint64_t>(curTransItems);
            frameMsSamples.push_back(frameMs);
        }
    } benchProf;
    benchProf.enabled = (benchSecs > 0.f);
    auto benchDeltaMs = [](std::chrono::steady_clock::time_point a, std::chrono::steady_clock::time_point b) {
        return std::chrono::duration<double, std::milli>(b - a).count();
    };
    fs::path exeDir = getExecutableDirectory();
    if (exeDir.empty()) {
        try { exeDir = fs::path(GetApplicationDirectory()); } catch (...) {}
    }
    if (assets.empty()) {
        setCrashStage("findGameInstalls");
        std::vector<std::string> autoFound;
        std::vector<Install> installs = findGameInstalls(exeDir, autoFound);
        const bool nonInteractive = (!shot.empty() || headless || benchSecs > 0.f);
        if (nonInteractive) {
            if (!installs.empty()) assets = installs[0].path;
        } else if (!forceLauncher && installs.size() == 1) {
            assets = installs[0].path;
        } else {
            setCrashStage("pickInstall");
            assets = pickInstall(installs, autoFound, exeDir);
            if (assets.empty()) return 0;
        }
    }
    setCrashFile(assets.c_str());
    if (data.empty()) data = findDataDir(exeDir);
    if (assets.empty() || !ra2::looksLikeGameRoot(assets)) {
        const char* msg1 = "Couldn't find the Robot Arena 2 folder.";
        const char* msg2 = "Put this program inside your Robot Arena 2 folder (or a sub-folder of it), or run it with --assets \"<folder>\".";
        if (headless) std::fprintf(stderr, "%s\n%s\n", msg1, msg2);
        else showFatal(msg1, msg2);
        return 1;
    }
    if (data.empty()) {
        const char* msg1 = "Couldn't find the OpenRobotArena2_data folder.";
        const char* msg2 = "Keep the OpenRobotArena2_data folder next to OpenRobotArena2.exe.";
        if (headless) std::fprintf(stderr, "%s\n%s\n", msg1, msg2);
        else showFatal(msg1, msg2);
        return 1;
    }

    const bool direct = (explicitBot || !shot.empty() || headless || benchSecs > 0.f) && !menuShot;
    const std::string cfgPath = (exeDir / "openra2.cfg").string();
    ra2::RA2Config ra2Cfg = ra2::loadRA2ConfigFile(cfgPath);
    if (!headless) {
        std::error_code cfgEc;
        if (!fs::exists(cfgPath, cfgEc)) ra2::saveRA2ConfigFile(cfgPath, ra2Cfg);
    }
    auto applyScreenMode = [&](bool borderless) {
        if (headless) return;
        if (IsWindowState(FLAG_BORDERLESS_WINDOWED_MODE) != borderless) {
            ToggleBorderlessWindowed();
        }
    };

    const bool hasWorkshopMusic = hasMusicFolderTracks(assets, "Workshop");
    const bool hasTeamHqMusic = hasMusicFolderTracks(assets, "Team HQ");
    int appliedTargetFps = -1;
    bool appliedVsync = (ra2Cfg.vsync && benchSecs <= 0.f && shot.empty());
    auto applyFramePacing = [&](bool wantVsync, bool idleOrMenu) {
        if (headless) return;
        const bool effVsync = wantVsync && benchSecs <= 0.f && shot.empty();
        if (effVsync != appliedVsync) {
            if (effVsync) SetWindowState(FLAG_VSYNC_HINT);
            else ClearWindowState(FLAG_VSYNC_HINT);
            appliedVsync = effVsync;
        }
        int targetFps = 0;
        if (benchSecs > 0.f || !shot.empty()) targetFps = 0;
        else if (idleOrMenu) targetFps = 60;
        else targetFps = effVsync ? 0 : ra2::RA2Config::normalizeFrameCap(ra2Cfg.frameCap);
        if (targetFps != appliedTargetFps) {
            SetTargetFPS(targetFps);
            appliedTargetFps = targetFps;
        }
    };

    Shader shader{};
    int envLoc = -1, lmLoc = -1, vcLoc = -1, alphaCutLoc = -1;
    Shader opaqueShader{};
    int opVpLoc = -1, opEnvLoc = -1, opLmLoc = -1, opVcLoc = -1, opAlphaCutLoc = -1;
    Texture2D texSplash{};
    bool splashActive = !headless;
    if (!headless) {
        setCrashStage("initWindow");
        unsigned int winFlags = FLAG_MSAA_4X_HINT | FLAG_WINDOW_RESIZABLE;
        if (appliedVsync) winFlags |= FLAG_VSYNC_HINT;
        SetConfigFlags(winFlags);
        InitWindow(1280, 720, "OpenRobotArena2");
        if (!IsWindowReady()) {
            // Fallback for AMD/overlay drivers that reject 4x MSAA or VSync hints during context creation.
            recordGraphicsLogLine(LOG_WARNING, "Initial InitWindow failed; retrying without MSAA/VSync hints.");
            appliedVsync = false;
            SetConfigFlags(FLAG_WINDOW_RESIZABLE);
            InitWindow(1280, 720, "OpenRobotArena2");
        }
        if (!IsWindowReady()) {
            reportStartupFatal(
                "OpenRobotArena2 — Graphics Initialization Failed",
                "Could not create an OpenGL 3.3 window (even after disabling MSAA/VSync).\n\n"
                "Please install the latest GPU drivers (e.g. AMD Software: Adrenalin Edition) "
                "and try disabling graphics overlays (RTSS/Afterburner/Discord).");
            return 1;
        }
        applyFramePacing(appliedVsync ? ra2Cfg.vsync : false, true);
        applyScreenMode(ra2Cfg.borderless);
        shader = LoadShaderFromMemory(kVs, kFs);
        shader.locs[SHADER_LOC_MATRIX_MODEL] = GetShaderLocation(shader, "matModel");
        shader.locs[SHADER_LOC_MATRIX_VIEW] = GetShaderLocation(shader, "matView");
        shader.locs[SHADER_LOC_COLOR_DIFFUSE] = GetShaderLocation(shader, "colDiffuse");
        shader.locs[SHADER_LOC_MAP_DIFFUSE] = GetShaderLocation(shader, "texture0");
        shader.locs[SHADER_LOC_MAP_OCCLUSION] = GetShaderLocation(shader, "textureLm");
        envLoc = GetShaderLocation(shader, "useEnvMap");
        lmLoc = GetShaderLocation(shader, "useLightmap");
        vcLoc = GetShaderLocation(shader, "useVertexColor");
        alphaCutLoc = GetShaderLocation(shader, "alphaCutoff");
        opaqueShader = LoadShaderFromMemory(kOpaqueVs, kFs);
        opaqueShader.locs[SHADER_LOC_MATRIX_MODEL] = GetShaderLocation(opaqueShader, "matModel");
        opaqueShader.locs[SHADER_LOC_MATRIX_VIEW] = GetShaderLocation(opaqueShader, "matView");
        opaqueShader.locs[SHADER_LOC_COLOR_DIFFUSE] = GetShaderLocation(opaqueShader, "colDiffuse");
        opaqueShader.locs[SHADER_LOC_MAP_DIFFUSE] = GetShaderLocation(opaqueShader, "texture0");
        opaqueShader.locs[SHADER_LOC_MAP_OCCLUSION] = GetShaderLocation(opaqueShader, "textureLm");
        opVpLoc = GetShaderLocation(opaqueShader, "matViewProj");
        opEnvLoc = GetShaderLocation(opaqueShader, "useEnvMap");
        opLmLoc = GetShaderLocation(opaqueShader, "useLightmap");
        opVcLoc = GetShaderLocation(opaqueShader, "useVertexColor");
        opAlphaCutLoc = GetShaderLocation(opaqueShader, "alphaCutoff");
        SetExitKey(KEY_NULL);
        texSplash = uiTex(exeDir, assets, "splash.bmp");
        if (!texSplash.id) {
            std::error_code spEc;
            const fs::path rootSplash = fs::path(assets) / "splash.bmp";
            if (fs::exists(rootSplash, spEc)) texSplash = loadTex(rootSplash.string()).tex;
        }
        if (texSplash.id) {
            SetTextureFilter(texSplash, TEXTURE_FILTER_BILINEAR);
            SetTextureWrap(texSplash, TEXTURE_WRAP_CLAMP);
        }
    }

    ra2::audio::AudioEngine audio;
    std::atomic<float> splashProgress{0.0f};
    std::atomic<float> splashCeiling{0.05f};
    std::atomic<const char*> splashLabel{"Initializing..."};
    float splashDisplayProgress = 0.0f;
    const auto splashStartTime = std::chrono::steady_clock::now();
    auto advanceSplashProgress = [&](float p) {
        p = std::clamp(p, 0.0f, 1.0f);
        float cur = splashProgress.load(std::memory_order_acquire);
        while (p > cur && !splashProgress.compare_exchange_weak(cur, p, std::memory_order_release, std::memory_order_acquire)) {}
    };
    auto setSplashStage = [&](float baseProgress, float ceilingProgress, const char* label) {
        const float b = std::clamp(baseProgress, 0.0f, 1.0f);
        const float c = std::clamp(ceilingProgress, b, 1.0f);
        advanceSplashProgress(b);
        splashCeiling.store(c, std::memory_order_release);
        splashLabel.store(label, std::memory_order_release);
    };
    auto lastSplashSwap = std::chrono::steady_clock::now() - std::chrono::milliseconds(100);
    auto drawSplashFrame = [&](bool force) {
        if (!splashActive) return;
        if (audio.isEnabled()) audio.update(0.016f);
        const auto now = std::chrono::steady_clock::now();
        if (!force && (now - lastSplashSwap) < std::chrono::milliseconds(16)) return;
        lastSplashSwap = now;

        const float target = splashProgress.load(std::memory_order_acquire);
        const float ceil = splashCeiling.load(std::memory_order_acquire);
        if (force && target >= 0.999f) {
            splashDisplayProgress = 1.0f;
        } else if (splashDisplayProgress < target) {
            splashDisplayProgress += (target - splashDisplayProgress) * 0.25f;
        } else if (target - splashDisplayProgress < 0.005f && splashDisplayProgress < ceil - 0.015f) {
            splashDisplayProgress += ((ceil - 0.015f) - splashDisplayProgress) * 0.018f;
        }
        splashDisplayProgress = std::clamp(splashDisplayProgress, 0.0f, 1.0f);

        const float sw = static_cast<float>(GetScreenWidth());
        const float sh = static_cast<float>(GetScreenHeight());
        const float barH = 18.f;
        const float gapBelowSplash = 14.f;
        const float labelH = 20.f;
        const float barAreaH = gapBelowSplash + barH + 8.f + labelH;
        float barW = 0.f;
        float barY = 0.f;

        BeginDrawing();
        ClearBackground(BLACK);
        if (texSplash.id) {
            const float tw = static_cast<float>(texSplash.width);
            const float th = static_cast<float>(texSplash.height);
            const float availW = std::max(160.f, sw * 0.90f);
            const float availH = std::max(120.f, sh - barAreaH - 32.f);
            const float scale = std::min(availW / std::max(1.f, tw), availH / std::max(1.f, th));
            const float dw = std::round(tw * scale);
            const float dh = std::round(th * scale);
            const float blockTop = std::floor((sh - (dh + barAreaH)) * 0.5f);
            DrawTexturePro(texSplash, {0.f, 0.f, tw, th},
                           {std::floor((sw - dw) * 0.5f), blockTop, dw, dh},
                           {0.f, 0.f}, 0.f, WHITE);
            barY = blockTop + dh + gapBelowSplash;
            barW = std::clamp(std::round(dw * 0.85f), std::min(280.f, sw * 0.80f), std::min(620.f, sw * 0.80f));
        } else {
            barW = std::clamp(std::round(sw * 0.45f), 240.f, 560.f);
            barY = std::floor((sh - barH) * 0.5f);
        }

        const float barX = std::floor((sw - barW) * 0.5f);
        // Recessed metallic track
        DrawRectangle(static_cast<int>(barX), static_cast<int>(barY),
                      static_cast<int>(barW), static_cast<int>(barH), Color{22, 24, 28, 245});
        DrawRectangleLinesEx({barX, barY, barW, barH}, 1.f, Color{118, 124, 136, 230});
        DrawLine(static_cast<int>(barX) + 1, static_cast<int>(barY) + 1,
                 static_cast<int>(barX + barW) - 1, static_cast<int>(barY) + 1, Color{58, 62, 72, 180});

        const int innerX = static_cast<int>(barX) + 2;
        const int innerY = static_cast<int>(barY) + 2;
        const int innerW = std::max(0, static_cast<int>(barW) - 4);
        const int innerH = std::max(0, static_cast<int>(barH) - 4);
        const int fillW = static_cast<int>(std::round(static_cast<float>(innerW) * splashDisplayProgress));
        if (fillW > 0 && innerH > 0) {
            DrawRectangleGradientV(innerX, innerY, fillW, innerH,
                                   Color{248, 168, 48, 255}, Color{192, 92, 18, 255});
            DrawLine(innerX, innerY, innerX + fillW - 1, innerY, Color{255, 220, 140, 160});
        }

        // Subtle moving sheen across the bar track while loading so long single stages look alive.
        if (splashDisplayProgress < 0.999f && innerW > 0 && innerH > 0) {
            const float elapsed = std::chrono::duration<float>(now - splashStartTime).count();
            constexpr float kPeriod = 1.4f;
            const float phase = std::fmod(elapsed, kPeriod) / kPeriod;
            const int sheenW = std::max(36, innerW / 5);
            const int sheenX = innerX - sheenW + static_cast<int>(phase * static_cast<float>(innerW + sheenW * 2));
            BeginScissorMode(innerX, innerY, innerW, innerH);
            DrawRectangleGradientH(sheenX, innerY, sheenW, innerH,
                                   Color{255, 255, 255, 0}, Color{255, 232, 180, 52});
            DrawRectangleGradientH(sheenX + sheenW, innerY, sheenW, innerH,
                                   Color{255, 232, 180, 52}, Color{255, 255, 255, 0});
            EndScissorMode();
        }

        const char* lbl = splashLabel.load(std::memory_order_acquire);
        if (!lbl) lbl = "Loading...";
        char buf[128];
        std::snprintf(buf, sizeof(buf), "%s  %d%%", lbl,
                      static_cast<int>(std::round(splashDisplayProgress * 100.f)));
        constexpr int kLabelFont = 16;
        const int tw = MeasureText(buf, kLabelFont);
        const int lx = static_cast<int>(std::floor((sw - static_cast<float>(tw)) * 0.5f));
        const int ly = static_cast<int>(barY + barH + 8.f);
        drawTextOutlined(buf, lx, ly, kLabelFont, Color{230, 234, 242, 255});
        EndDrawing();
    };
    setSplashStage(0.02f, 0.08f, "Initializing audio...");
    drawSplashFrame(true);

    audio.init(assets, headless);
    gUiAudio = &audio;
    auto applyAudioConfig = [&](const ra2::RA2Config& c) {
        audio.setSfxGain(ra2::RA2Config::slider01ToGain(ra2::RA2Config::dbToSlider01(c.soundVolumeDb)));
        audio.setSfxMuted(c.soundMuted);
        audio.setMusicGain(ra2::RA2Config::slider01ToGain(ra2::RA2Config::dbToSlider01(c.musicVolumeDb)));
        audio.setMusicMuted(c.musicMuted);
        audio.setCrowdGain(ra2::RA2Config::slider01ToGain(ra2::RA2Config::dbToSlider01(c.crowdVolumeDb)));
        audio.setCrowdMuted(c.crowdMuted);
        audio.setAnnouncerGain(ra2::RA2Config::slider01ToGain(ra2::RA2Config::dbToSlider01(c.announcerVolumeDb)));
        audio.setAnnouncerMuted(c.announcerMuted);
    };
    applyAudioConfig(ra2Cfg);
    if (!headless && audio.isEnabled() && !direct && !ra2Cfg.musicMuted) {
        audio.playMusicFolder("Main UI", 0.42f);
    }
    setSplashStage(0.08f, 0.28f, "Loading components & AI...");
    drawSplashFrame(true);

    auto runWithSplash = [&](auto&& fn) {
        if (!splashActive) {
            fn();
            return;
        }
        std::atomic<bool> done{false};
        std::exception_ptr eptr;
        std::thread worker([&]() {
            try {
                fn();
            } catch (...) {
                eptr = std::current_exception();
            }
            done.store(true, std::memory_order_release);
        });
        while (!done.load(std::memory_order_acquire)) {
            drawSplashFrame(false);
            std::this_thread::sleep_for(std::chrono::milliseconds(8));
        }
        worker.join();
        if (eptr) std::rethrow_exception(eptr);
    };

    ComponentCatalog catalog;
    setCrashStage("boot_catalog_and_ai");
    setCrashFile(assets.c_str());
    runWithSplash([&]() {
        catalog.loadTsv(data + "/component_models.tsv");
        catalog.loadStatsTsv(data + "/component_stats.tsv");
        catalog.loadAllCfz(assets);
        advanceSplashProgress(0.14f);
        catalog.loadStatsDir(assets + "/Components");
        advanceSplashProgress(0.20f);
        try {
            if (!gAi.loadTeamsTxt(assets + "/AI/Teams.txt"))
                gAi.loadTeams(data + "/teams.tsv");
            gAi.loadBindings(data + "/bot_bindings.tsv");
            gAi.loadBindingsPy(assets + "/AI/Bindings.py");
            gAi.loadAiScripts(assets + "/AI");
        } catch (const std::exception& e) {
            std::fprintf(stderr, "warning: %s\n", e.what());
        }
        advanceSplashProgress(0.28f);
    });
    if (audio.isEnabled()) {
        setSplashStage(0.28f, 0.38f, "Preloading sound effects...");
        static constexpr const char* kPreloadCombatSfx[] = {
            "sounds\\burst_trigger.wav", "sounds\\burstmotor_fire.wav", "sounds\\air_trigger.wav",
            "sounds\\frc_generic1.wav", "sounds\\frc_generic2.wav",
            "sounds\\frc_generic4.wav", "sounds\\frc_generic5.wav",
            "sounds\\critical_hit.wav", "sounds\\zapped_1.wav", "sounds\\zapped_2.wav", "sounds\\zapped_3.wav",
            "sounds\\plastic_collision.wav",
            "sounds\\aluminum_collision.wav", "sounds\\aluminum_collision2.wav", "sounds\\aluminum_collision3.wav",
            "sounds\\steel_collision.wav", "sounds\\steel_collision2.wav",
            "sounds\\titanium_hit.wav", "sounds\\titanium_hit2.wav",
            "sounds\\rubber_collision.wav", "sounds\\rubber_collision2.wav",
            "sounds\\metal_collision_light.wav", "sounds\\button_click.wav",
            "sounds\\crowd\\med_burstcheer.wav", "sounds\\crowd\\loud_burstcheer.wav",
            "sounds\\crowd\\hitemagain.wav", "sounds\\crowd\\waytogo.wav",
            "sounds\\crowd\\boo.wav", "sounds\\crowd\\comeon.wav", "sounds\\crowd\\youmakemesick.wav",
            "sounds\\crowd\\chant.wav", "sounds\\crowd\\stompstompclap.wav",
            "sounds\\match_countdown.wav", "sounds\\match_countdown_high.wav",
            "sounds\\immobile_countdown.wav", "sounds\\start_scoring.wav"
        };
        constexpr size_t kSfxCount = sizeof(kPreloadCombatSfx) / sizeof(kPreloadCombatSfx[0]);
        for (size_t si = 0; si < kSfxCount; ++si) {
            audio.preload(kPreloadCombatSfx[si], 8);
            advanceSplashProgress(0.28f + 0.10f * static_cast<float>(si + 1) / static_cast<float>(kSfxCount));
            drawSplashFrame(false);
        }
    }
    ArenaScene arena;
    setCrashStage("scan_bots_and_arenas");
    setCrashFile(assets.c_str());
    std::vector<BotEntry> aiBots;
    std::vector<ArenaEntry> arenaEntries;
    std::vector<BotEntry> customBots;
    std::vector<BotEntry> teamHqBots;
    const fs::path botCachePath = exeDir / "openra2_botcache.tsv";
    auto rescanCustomBots = [&]() {
        auto metaCache = loadBotMetaCache(botCachePath);
        bool cacheDirty = false;
        customBots.clear();
        std::set<std::string> seen;
        auto addFrom = [&](const fs::path& dir, int groupId, bool recursive) {
            auto found = scanBotDir(dir, assets, &catalog, &metaCache, &cacheDirty, recursive);
            for (BotEntry& b : found) {
                const std::string key = normalizeBotCacheKey(b.path);
                if (!seen.insert(key).second) continue;
                b.team = groupId;
                customBots.push_back(std::move(b));
            }
        };
        addFrom(exeDir / "OpenRA2_Designs", -2, false);
        addFrom(fs::path(assets) / "Robot Designs", -1, true);
        std::sort(customBots.begin(), customBots.end(), [](const BotEntry& a, const BotEntry& b) {
            if (a.team != b.team) return a.team < b.team;
            std::string la = a.name.empty() ? a.label : a.name;
            std::string lb = b.name.empty() ? b.label : b.name;
            std::transform(la.begin(), la.end(), la.begin(), [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
            std::transform(lb.begin(), lb.end(), lb.begin(), [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
            return la < lb;
        });
        if (cacheDirty) saveBotMetaCache(botCachePath, metaCache);
    };
    setSplashStage(0.38f, 0.66f, "Scanning robots & arenas...");
    runWithSplash([&]() {
        auto metaCache = loadBotMetaCache(botCachePath);
        bool cacheDirty = false;
        aiBots = scanAiBots(assets, "AI", &catalog, &metaCache, &cacheDirty);
        advanceSplashProgress(0.54f);
        arenaEntries = scanArenaEntries(arenaPath, assets);
        advanceSplashProgress(0.59f);
        if (cacheDirty) saveBotMetaCache(botCachePath, metaCache);
        rescanCustomBots();
        advanceSplashProgress(0.66f);
    });

    enum class SetupTab { GameSettings, Arena, Robots };
    MatchType matchType = MatchType::Deathmatch;
    SetupTab setupTab = SetupTab::GameSettings;
    int weightFilter = -1;
    bool useWeight7 = true;
    bool hazardsEnabled = true;
    bool allowCheatbot2 = true;
    int rumbleCount = 8;
    int maxRumbleSpawns = 8;
    static constexpr int kMinRumbleClearanceTenths = 5;    // 0.5m
    static constexpr int kMaxRumbleClearanceTenths = 100;  // 10.0m
    const ra2::placer::MaxSphereBounds installMaxSphere = ra2::placer::loadMaxSphereBounds(assets);
    int rumbleClearanceTenths = ra2::placer::defaultRumbleClearanceTenthsFromMaxSphere(installMaxSphere);
    float rumbleClearanceRadius = rumbleClearanceTenths * 0.1f;
    if (installMaxSphere.valid) {
        std::fprintf(stderr, "[MAXSPHERE] size=(%.2fx%.2fx%.2f)m defaultRumbleClearance=%.1fm\n",
                     installMaxSphere.maxPt.x - installMaxSphere.minPt.x,
                     installMaxSphere.maxPt.y - installMaxSphere.minPt.y,
                     installMaxSphere.maxPt.z - installMaxSphere.minPt.z,
                     rumbleClearanceRadius);
    }
    static constexpr int kKothLimits[] = {0, 100, 200, 300, 500};
    static constexpr const char* kKothLabels[] = {"No Limit", "100 Points", "200 Points", "300 Points", "500 Points"};
    int kothLimitIdx = 2;
    int kingZoneIdx = -1;
    botai::Vec kingZoneCenter{0.f, 0.f};
    float kingZoneY = 0.f;
    float kingZoneRadius = 2.0f;
    int kothSoleKing = -1;
    bool kothContested = false;
    float kothScoreAccum = 0.f;
    int winnerTeam = -1;

    auto lowerStr = [](std::string s) {
        std::transform(s.begin(), s.end(), s.begin(), [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
        return s;
    };
    const bool explicitArenaArg = !arenaPath.empty();
    if (!cliMode.empty()) {
        std::string m = lowerStr(cliMode);
        if (m == "dm" || m == "deathmatch") matchType = MatchType::Deathmatch;
        else if (m == "br" || m == "battleroyal" || m == "battle_royal") matchType = MatchType::BattleRoyal;
        else if (m == "team" || m == "teammatch" || m == "team_match") matchType = MatchType::TeamMatch;
        else if (m == "tabletop" || m == "top") matchType = MatchType::Tabletop;
        else if (m == "koth" || m == "king" || m == "kingofthehill") matchType = MatchType::KingOfTheHill;
        else if (m == "rumble") matchType = MatchType::Rumble;
        else if (m == "annihilator" || m == "annih" || m == "ahnihilator") matchType = MatchType::Annihilator;
    }
    auto filteredArenaIndices = [&](MatchType mt) {
        std::vector<int> out;
        for (int i = 0; i < static_cast<int>(arenaEntries.size()); ++i) {
            const ArenaEntry& a = arenaEntries[i];
            if (mt == MatchType::Tabletop && a.isTabletop) out.push_back(i);
            else if (mt == MatchType::KingOfTheHill && a.hasKingZone) out.push_back(i);
            else if ((mt == MatchType::Deathmatch || mt == MatchType::BattleRoyal || mt == MatchType::TeamMatch) && a.isDeathmatch)
                out.push_back(i);
            else if (mt == MatchType::Rumble || mt == MatchType::Annihilator) out.push_back(i);
        }
        if (out.empty()) for (int i = 0; i < static_cast<int>(arenaEntries.size()); ++i) out.push_back(i);
        return out;
    };
    if (arenaPath.empty() && !arenaEntries.empty()) {
        const auto idxs = filteredArenaIndices(matchType);
        arenaPath = arenaEntries[idxs[0]].path;
    } else if (!arenaPath.empty() && arenaPath != "none") {
        auto resolveArenaPath = [&](const std::string& p) {
            std::error_code ec;
            if (fs::is_regular_file(p, ec)) return p;
            fs::path cand = fs::path(assets) / p;
            if (fs::is_regular_file(cand, ec)) return cand.string();
            if (p.rfind("..\\", 0) == 0 || p.rfind("../", 0) == 0) {
                fs::path stripped = fs::path(assets) / p.substr(3);
                if (fs::is_regular_file(stripped, ec)) return stripped.string();
            }
            fs::path inArenas = fs::path(assets) / "Arenas" / p;
            if (fs::is_regular_file(inArenas, ec)) return inArenas.string();
            const std::string lp = lowerStr(p);
            for (const ArenaEntry& a : arenaEntries) {
                const fs::path ap(a.path);
                if (lowerStr(ap.filename().string()) == lp || lowerStr(ap.stem().string()) == lp) return a.path;
            }
            return p;
        };
        arenaPath = resolveArenaPath(arenaPath);
    }
    setSplashStage(0.66f, 0.76f, "Loading arena...");
    drawSplashFrame(true);
    loadArenaScene(arenaPath, assets, shader, arena);
    advanceSplashProgress(0.76f);
    drawSplashFrame(false);

    botai::NavGrid arenaNavGrid;
    std::unique_ptr<ra2::sim::PhysicsWorld> arenaStaticWorld;
    std::vector<botai::NavPoint> arenaNavSpawns;
    std::vector<botai::NavGrid::DynamicObstacle> dynNavObsScratch;
    float nextDynNavStampT = -1.f;
    int lastDynElimCount = -1;
    std::atomic<int> frameRepathBudget{0};
    float arenaSpawnCx = 0.f, arenaSpawnCzDraw = 0.f;
    auto rebuildRumbleSpawns = [&]() {
        arena.startPoints = arena.stockStartPoints;
        arena.startFloorY = arena.stockStartFloorY;
        arena.startHasFloor = arena.stockStartHasFloor;
        if (!arena.colVerts.empty() && arenaStaticWorld) {
            const float clearanceR = rumbleClearanceRadius;
            constexpr float rumbleMaxR = 48.f;
            std::vector<botai::NavPoint> seeded = arenaNavSpawns;
            for (const botai::RumbleSpawnPass& ps : botai::buildRumbleSpawnPasses(clearanceR)) {
                if (seeded.size() >= 512) break;
                const auto extraSpawns = arenaNavGrid.computeRumbleSpawns(
                    seeded, ps.minSpacing, ps.flatRadius,
                    [&](float x, float y, float z) {
                        // Cylinder [y + 0.20m .. y + 1.05m], radius `ps.flatRadius` must not clip any wall, fence, rim bumper, or overhang.
                        return !arenaStaticWorld->hasStaticOverlapCylinder({x, y + 0.625f, z}, ps.flatRadius, 0.425f);
                    },
                    rumbleMaxR);
                if (extraSpawns.size() > seeded.size()) seeded = extraSpawns;
            }
            for (size_t k = arenaNavSpawns.size(); k < seeded.size() && arena.startPoints.size() < 512; ++k) {
                const auto& np = seeded[k];
                const float dx = arenaSpawnCx - np.x, dz = arenaSpawnCzDraw - np.z;
                const float ang = (dx * dx + dz * dz > 1e-4f) ? std::atan2(dx, -dz) : 0.f;
                Mat4 tm = rotationAxisAngle({0, 1, 0}, ang);
                tm.m[3][0] = np.x;
                tm.m[3][1] = np.y;
                tm.m[3][2] = -np.z;
                arena.startPoints.push_back(tm);
                arena.startFloorY.push_back(np.y);
                arena.startHasFloor.push_back(true);
            }
        }
        maxRumbleSpawns = std::clamp(static_cast<int>(arena.startPoints.size()), 2, 512);
        rumbleCount = std::clamp(rumbleCount, 2, maxRumbleSpawns);
        if (std::getenv("RA2_DBGNAV")) {
            std::fprintf(stderr, "[NAV] stockSpawns=%zu rumbleCap=%d clearance=%.1fm\n",
                         arena.stockStartPoints.size(), maxRumbleSpawns, rumbleClearanceRadius);
        }
    };
    auto buildArenaNavAndSpawns = [&]() {
        arena.startPoints = arena.stockStartPoints;
        arena.startFloorY = arena.stockStartFloorY;
        arena.startHasFloor = arena.stockStartHasFloor;
        arenaNavGrid.clear();
        arenaStaticWorld.reset();
        arenaNavSpawns.clear();
        arenaSpawnCx = 0.f;
        arenaSpawnCzDraw = 0.f;
        kingZoneIdx = -1;
        kingZoneCenter = {0.f, 0.f};
        kingZoneY = arena.hasFloorY ? arena.floorY : 0.f;
        kingZoneRadius = 2.0f;
        for (size_t zi = 0; zi < arena.zones.size(); ++zi) {
            const auto& z = arena.zones[zi];
            if (lowerStr(z.name).find("king") == std::string::npos || z.xyz.size() < 9) continue;
            float x0 = 1e9f, y0 = 1e9f, z0 = 1e9f, x1 = -1e9f, y1 = -1e9f, z1 = -1e9f;
            for (size_t k = 0; k + 2 < z.xyz.size(); k += 3) {
                x0 = std::min(x0, z.xyz[k]);     x1 = std::max(x1, z.xyz[k]);
                y0 = std::min(y0, z.xyz[k + 1]); y1 = std::max(y1, z.xyz[k + 1]);
                z0 = std::min(z0, z.xyz[k + 2]); z1 = std::max(z1, z.xyz[k + 2]);
            }
            kingZoneIdx = static_cast<int>(zi);
            kingZoneCenter = {(x0 + x1) * 0.5f, (z0 + z1) * 0.5f};
            kingZoneY = y0;
            kingZoneRadius = std::max(1.2f, 0.5f * std::max(x1 - x0, z1 - z0));
            break;
        }
        if (!arena.colVerts.empty()) {
            arenaStaticWorld = std::make_unique<ra2::sim::PhysicsWorld>();
            arenaStaticWorld->addStaticMesh(arena.colVerts, arena.colIdx);
            arenaNavSpawns.reserve(arena.stockStartPoints.size());
            for (size_t i = 0; i < arena.stockStartPoints.size(); ++i) {
                const Mat4& sp = arena.stockStartPoints[i];
                const float fy = (i < arena.stockStartFloorY.size() && arena.stockStartHasFloor[i])
                                 ? arena.stockStartFloorY[i] : sp.m[3][1];
                arenaNavSpawns.push_back({sp.m[3][0], fy, -sp.m[3][2]});
                arenaSpawnCx += sp.m[3][0];
                arenaSpawnCzDraw += -sp.m[3][2];
            }
            if (!arenaNavSpawns.empty()) { arenaSpawnCx /= arenaNavSpawns.size(); arenaSpawnCzDraw /= arenaNavSpawns.size(); }
            float minX = 1e9f, minY = 1e9f, minZ = 1e9f, maxX = -1e9f, maxY = -1e9f, maxZ = -1e9f;
            if (arena.finiteColVertCount >= 9) {
                const size_t lim = std::min(arena.finiteColVertCount, arena.colVerts.size());
                for (size_t k = 0; k + 2 < lim; k += 3) {
                    minX = std::min(minX, arena.colVerts[k]);
                    maxX = std::max(maxX, arena.colVerts[k]);
                    minY = std::min(minY, arena.colVerts[k + 1]);
                    maxY = std::max(maxY, arena.colVerts[k + 1]);
                    minZ = std::min(minZ, arena.colVerts[k + 2]);
                    maxZ = std::max(maxZ, arena.colVerts[k + 2]);
                }
            } else {
                for (size_t k = 0; k + 2 < arena.colVerts.size(); k += 3) {
                    minY = std::min(minY, arena.colVerts[k + 1]);
                    maxY = std::max(maxY, arena.colVerts[k + 1]);
                }
                if (!arenaNavSpawns.empty()) {
                    for (const auto& sp : arenaNavSpawns) {
                        minX = std::min(minX, sp.x);
                        maxX = std::max(maxX, sp.x);
                        minZ = std::min(minZ, sp.z);
                        maxZ = std::max(maxZ, sp.z);
                    }
                    minX -= 25.f; maxX += 25.f;
                    minZ -= 25.f; maxZ += 25.f;
                } else {
                    minX = -25.f; maxX = 25.f;
                    minZ = -25.f; maxZ = 25.f;
                }
            }
            if (!arenaNavSpawns.empty()) {
                float maxStockR = 0.f;
                for (const auto& sp : arenaNavSpawns) {
                    maxStockR = std::max(maxStockR, std::hypot(sp.x - arenaSpawnCx, sp.z - arenaSpawnCzDraw));
                }
                const float navHalf = std::max(60.f, maxStockR + 25.f);
                minX = std::max(minX, arenaSpawnCx - navHalf);
                maxX = std::min(maxX, arenaSpawnCx + navHalf);
                minZ = std::max(minZ, arenaSpawnCzDraw - navHalf);
                maxZ = std::min(maxZ, arenaSpawnCzDraw + navHalf);
                if (maxX <= minX) { minX = arenaSpawnCx - 25.f; maxX = arenaSpawnCx + 25.f; }
                if (maxZ <= minZ) { minZ = arenaSpawnCzDraw - 25.f; maxZ = arenaSpawnCzDraw + 25.f; }
            }
            std::vector<botai::HazardBox3D> navHazards;
            if (hazardsEnabled) {
                for (const auto& z : arena.zones) {
                    if (lowerStr(z.name).find("king") != std::string::npos) continue;
                    if (z.xyz.size() < 9) continue;
                    float x0 = 1e9f, y0 = 1e9f, z0 = 1e9f, x1 = -1e9f, y1 = -1e9f, z1 = -1e9f;
                    for (size_t k = 0; k + 2 < z.xyz.size(); k += 3) {
                        x0 = std::min(x0, z.xyz[k]);     x1 = std::max(x1, z.xyz[k]);
                        y0 = std::min(y0, z.xyz[k + 1]); y1 = std::max(y1, z.xyz[k + 1]);
                        z0 = std::min(z0, z.xyz[k + 2]); z1 = std::max(z1, z.xyz[k + 2]);
                    }
                    if (x1 <= x0 || z1 <= z0) continue;
                    bool coversAllSpawns = arena.stockStartPoints.size() >= 2;
                    for (const auto& sp : arena.stockStartPoints) {
                        const float sx = sp.m[3][0], sz = -sp.m[3][2];
                        if (sx < x0 || sx > x1 || sz < z0 || sz > z1) { coversAllSpawns = false; break; }
                    }
                    if (!coversAllSpawns) navHazards.push_back({x0, y0, z0, x1, y1, z1});
                }
            }
            const auto mapHaz = hazardsEnabled ? botai::NavGrid::loadMapHazardCells(arenaPath)
                                               : std::vector<std::pair<float, float>>{};
            const float buildDeathY = arena.hasExplicitDeathY ? arena.deathY : -1e6f;
            arenaNavGrid.build(
                minX, maxX, minY, maxY, minZ, maxZ, buildDeathY, arenaNavSpawns, navHazards, mapHaz,
                [&](float x0, float y0, float z0, float x1, float y1, float z1) {
                    std::vector<botai::NavHit> out;
                    for (const auto& h : arenaStaticWorld->raycastStaticAll({x0, y0, z0}, {x1, y1, z1}))
                        out.push_back({h.point.y, h.normal.y, h.normal.x, h.normal.z});
                    return out;
                },
                [&](float x0, float y0, float z0, float x1, float y1, float z1) {
                    return arenaStaticWorld->raycastStaticWall({x0, y0, z0}, {x1, y1, z1}, 0.55f);
                });
            if (!arena.hasExplicitDeathY && !arenaNavGrid.nodes.empty()) {
                float minReachY = 1e9f;
                for (const auto& nd : arenaNavGrid.nodes) {
                    if (nd.reachable) minReachY = std::min(minReachY, nd.y);
                }
                if (minReachY < 1e8f) {
                    arena.floorY = minReachY;
                    arena.hasFloorY = true;
                    arena.deathY = minReachY - 3.0f;
                }
            }
            if (std::getenv("RA2_DBGNAV")) {
                std::fprintf(stderr, "[NAV] nodes=%zu multiLayerCols=%d sloped=%d hazards=%d deathY=%.2f\n",
                             arenaNavGrid.nodes.size(), arenaNavGrid.multiLayerCols, arenaNavGrid.slopedNodes,
                             arenaNavGrid.hazardNodes, arena.deathY);
            }
        }
        rebuildRumbleSpawns();
    };
    setSplashStage(0.76f, 0.86f, "Building arena navigation...");
    runWithSplash([&]() { buildArenaNavAndSpawns(); });
    advanceSplashProgress(0.86f);

    std::array<ra2::input::GamepadSnapshot, 4> curGamepads{};
    std::array<ra2::input::GamepadSnapshot, 4> prevGamepads{};
    std::array<ra2::input::TriggerCalibration, 4> gpTrigCal{};
    std::array<std::string, 4> gpNames{};
    std::array<bool, 4> gpConnected{};
    auto sampleAllGamepads = [&]() {
        prevGamepads = curGamepads;
        if (headless) {
            gpConnected = {false, false, false, false};
            return;
        }
        for (int g = 0; g < 4; ++g) {
            const bool avail = IsGamepadAvailable(g);
            gpConnected[g] = avail;
            if (!avail) {
                curGamepads[g] = {};
                gpTrigCal[g] = {};
                gpNames[g].clear();
                continue;
            }
            const char* nm = GetGamepadName(g);
            gpNames[g] = (nm && nm[0] != '\0') ? std::string(nm) : ("Gamepad " + std::to_string(g + 1));
            ra2::input::GamepadSnapshot& s = curGamepads[g];
            s.connected = true;
            s.leftX = GetGamepadAxisMovement(g, GAMEPAD_AXIS_LEFT_X);
            s.leftY = GetGamepadAxisMovement(g, GAMEPAD_AXIS_LEFT_Y);
            s.rightX = GetGamepadAxisMovement(g, GAMEPAD_AXIS_RIGHT_X);
            s.rightY = GetGamepadAxisMovement(g, GAMEPAD_AXIS_RIGHT_Y);
            s.leftTrigger = gpTrigCal[g].normalizeLeft(
                GetGamepadAxisMovement(g, GAMEPAD_AXIS_LEFT_TRIGGER),
                IsGamepadButtonDown(g, GAMEPAD_BUTTON_LEFT_TRIGGER_2));
            s.rightTrigger = gpTrigCal[g].normalizeRight(
                GetGamepadAxisMovement(g, GAMEPAD_AXIS_RIGHT_TRIGGER),
                IsGamepadButtonDown(g, GAMEPAD_BUTTON_RIGHT_TRIGGER_2));
            s.btnA = IsGamepadButtonDown(g, GAMEPAD_BUTTON_RIGHT_FACE_DOWN);
            s.btnB = IsGamepadButtonDown(g, GAMEPAD_BUTTON_RIGHT_FACE_RIGHT);
            s.btnX = IsGamepadButtonDown(g, GAMEPAD_BUTTON_RIGHT_FACE_LEFT);
            s.btnY = IsGamepadButtonDown(g, GAMEPAD_BUTTON_RIGHT_FACE_UP);
            s.btnLB = IsGamepadButtonDown(g, GAMEPAD_BUTTON_LEFT_TRIGGER_1);
            s.btnRB = IsGamepadButtonDown(g, GAMEPAD_BUTTON_RIGHT_TRIGGER_1);
            s.btnL3 = IsGamepadButtonDown(g, GAMEPAD_BUTTON_LEFT_THUMB);
            s.btnR3 = IsGamepadButtonDown(g, GAMEPAD_BUTTON_RIGHT_THUMB);
            s.dpadUp = IsGamepadButtonDown(g, GAMEPAD_BUTTON_LEFT_FACE_UP);
            s.dpadDown = IsGamepadButtonDown(g, GAMEPAD_BUTTON_LEFT_FACE_DOWN);
            s.dpadLeft = IsGamepadButtonDown(g, GAMEPAD_BUTTON_LEFT_FACE_LEFT);
            s.dpadRight = IsGamepadButtonDown(g, GAMEPAD_BUTTON_LEFT_FACE_RIGHT);
            s.btnBack = IsGamepadButtonDown(g, GAMEPAD_BUTTON_MIDDLE_LEFT);
            s.btnStart = IsGamepadButtonDown(g, GAMEPAD_BUTTON_MIDDLE_RIGHT);
        }
    };
    auto playerAccentColor = [](int slotIdx) -> Color {
        switch (slotIdx & 3) {
            case 0: return Color{60, 155, 245, 255};   // P1: Sky Blue
            case 1: return Color{240, 140, 50, 255};   // P2: Orange
            case 2: return Color{65, 195, 100, 255};   // P3: Green
            default: return Color{200, 95, 235, 255};  // P4: Purple
        }
    };
    std::vector<Slot> slots(2);
    slots[0].setInputSource(ra2::input::InputSource::Keyboard);
    bool slot0AiRefInitialized = false;
    auto assignSlotInputSource = [&](int slotIdx, ra2::input::InputSource next) {
        if (slotIdx < 0 || slotIdx >= static_cast<int>(slots.size())) return;
        // Multiple players may share Keyboard (e.g. WASD + Numpad/Arrows) or any input without kicking other slots back to AI.
        slots[slotIdx].setInputSource(next);
    };
    ra2::split::SplitScreenMode splitMode = ra2::split::parseSplitScreenMode(ra2Cfg.splitScreen);
    ra2::split::SplitCamStyle splitCamStyle = ra2::split::SplitCamStyle::Driver;
    std::array<RenderTexture2D, 4> splitRts{};
    std::array<int, 4> splitRtW{0, 0, 0, 0};
    std::array<int, 4> splitRtH{0, 0, 0, 0};
    std::array<ra2::cam::DriverCameraState, 4> splitDriverCams{};
    std::array<float, 4> splitOrbitDistSmooth{6.f, 6.f, 6.f, 6.f};
    auto unloadSplitRts = [&]() {
        for (int v = 0; v < 4; ++v) {
            if (splitRts[v].id) {
                UnloadRenderTexture(splitRts[v]);
                splitRts[v] = {};
            }
            splitRtW[v] = 0;
            splitRtH[v] = 0;
        }
    };
    (void)slot0AiRefInitialized;
    std::mt19937 rng{std::random_device{}()};
    auto syncSlotMeta = [&](int i) {
        Slot& s = slots[i];
        s.displayName.clear();
        s.displayCls = -1;
        s.displayTier7 = -1;
        s.displayMassKg = 0.f;
        if (s.mode == 0 || s.path.empty()) return;
        for (const auto& b : aiBots) {
            if (b.path == s.path) {
                s.displayName = b.name.empty() ? b.label : b.name;
                s.displayCls = b.cls;
                s.displayTier7 = b.tier7;
                s.displayMassKg = b.massKg;
                return;
            }
        }
        for (const auto& b : customBots) {
            if (b.path == s.path) {
                s.displayName = b.name.empty() ? b.label : b.name;
                s.displayCls = b.cls;
                s.displayTier7 = b.tier7;
                s.displayMassKg = b.massKg;
                return;
            }
        }
        for (const auto& b : teamHqBots) {
            if (b.path == s.path) {
                s.displayName = b.name.empty() ? b.label : b.name;
                s.displayCls = b.cls;
                s.displayTier7 = b.tier7;
                s.displayMassKg = b.massKg;
                return;
            }
        }
        s.displayName = readBotName(s.path);
        if (s.displayName.empty()) s.displayName = fs::path(s.path).stem().string();
        s.displayCls = classOf(s.path);
        s.displayTier7 = ra2::fallbackTierFromStockClass(s.displayCls);
    };
    auto unloadAllSlots = [&]() {
        for (Slot& s : slots) { unloadGpuParts(s.gpu); s.chassisDeform.clear(); s.chassisDecals.clear(); s.chassisGpuIdx = -1; s.loaded = false; }
    };
    auto loadSlot = [&](int i) {
        Slot& s = slots[i];
        unloadGpuParts(s.gpu);
        s.chassisDeform.clear();
        s.chassisDecals.clear();
        s.chassisGpuIdx = -1;
        s.loaded = false;
        setCrashBot(i, (s.mode != 0 && !s.path.empty()) ? s.path.c_str() : "");
        if (s.mode == 0 || s.path.empty()) return;
        syncSlotMeta(i);
        setCrashStage("loadSlot");
        setCrashFile(s.path.c_str());
        s.loaded = loadBotScene(s.path, catalog, assets, shader, arena, s.spawn, s.gpu, s.bot, s.chassisHeight, s.target, s.half, s.yaw, s.hulls, s.origin0, s.axles, s.zones, &s.compCombatGeom, &s.chassisDeform, &s.chassisGpuIdx, &s.chassisInvRot, &s.chassisRot, &s.chassisDecals);
        if (s.loaded) {
            float maxR = std::hypot(s.half.x, std::hypot(s.half.y, s.half.z));
            float maxXZ = std::hypot(s.half.x, s.half.z);
            const float midY = s.chassisHeight * 0.5f;
            for (const SimHull& h : s.hulls) {
                for (size_t hi = 0; hi + 2 < h.xyz.size(); hi += 3) {
                    const float dy = h.xyz[hi + 1] - midY;
                    maxR = std::max(maxR, std::hypot(h.xyz[hi], std::hypot(dy, h.xyz[hi + 2])));
                    maxXZ = std::max(maxXZ, std::hypot(h.xyz[hi], h.xyz[hi + 2]));
                }
            }
            s.boundRadius = std::max(1.5f, maxR + 0.75f);
            s.bodyRadiusXZ = std::clamp(maxXZ, 0.5f, 3.5f);
        }
    };
    auto loadAllActiveSlots = [&]() {
        const int nSpawns = std::max(1, static_cast<int>(arena.startPoints.size()));
        int nextSp = 0;
        auto lastSplashT = std::chrono::steady_clock::now();
        for (int i = 0; i < static_cast<int>(slots.size()); ++i) {
            if (slots[i].mode == 0 || slots[i].path.empty()) { unloadGpuParts(slots[i].gpu); slots[i].loaded = false; continue; }
            slots[i].spawn = nextSp++ % nSpawns;
            loadSlot(i);
            if (!headless && texSplash.id) {
                const auto now = std::chrono::steady_clock::now();
                if (std::chrono::duration<double, std::milli>(now - lastSplashT).count() >= 100.0 ||
                    i + 1 == static_cast<int>(slots.size())) {
                    drawSplashFrame(false);
                    lastSplashT = now;
                }
            }
        }
    };
    auto botClassKeyByPath = [&](const std::string& p) {
        for (const BotEntry& b : aiBots) if (b.path == p) return entryClassKey(b, useWeight7);
        for (const BotEntry& b : customBots) if (b.path == p) return entryClassKey(b, useWeight7);
        for (const BotEntry& b : teamHqBots) if (b.path == p) return entryClassKey(b, useWeight7);
        const int sc = classOf(p);
        if (!useWeight7) return sc;
        return ra2::fallbackTierFromStockClass(sc);
    };
    auto botUsesCheatbot2ByPath = [&](const std::string& p) {
        for (const BotEntry& b : aiBots) if (b.path == p) return b.usesCheatbot2;
        for (const BotEntry& b : customBots) if (b.path == p) return b.usesCheatbot2;
        for (const BotEntry& b : teamHqBots) if (b.path == p) return b.usesCheatbot2;
        return false;
    };
    auto anchorClass = [&](int i) {
        if (weightFilter >= 0) return weightFilter;
        for (int j = 0; j < i && j < static_cast<int>(slots.size()); ++j)
            if (slots[j].mode != 0 && !slots[j].path.empty()) return botClassKeyByPath(slots[j].path);
        return -1;
    };
    auto reroll = [&](int i, bool strictFilter = false) {
        if (aiBots.empty()) return;
        const int cls = strictFilter ? weightFilter : anchorClass(i);
        std::vector<const BotEntry*> cands;
        std::vector<int> counts;
        int minCount = std::numeric_limits<int>::max();
        for (const BotEntry& b : aiBots) {
            if (!allowCheatbot2 && b.usesCheatbot2) continue;
            if (cls >= 0 && entryClassKey(b, useWeight7) != cls) continue;
            int cnt = 0;
            for (int j = 0; j < static_cast<int>(slots.size()); ++j)
                if (j != i && slots[j].mode != 0 && slots[j].path == b.path) ++cnt;
            cands.push_back(&b);
            counts.push_back(cnt);
            if (cnt < minCount) minCount = cnt;
        }
        std::vector<const BotEntry*> best;
        for (size_t k = 0; k < cands.size(); ++k)
            if (counts[k] == minCount) best.push_back(cands[k]);
        if (!best.empty()) {
            slots[i].path = best[rng() % best.size()]->path;
            syncSlotMeta(i);
        }
    };
    auto refreshRandoms = [&]() {
        std::vector<int> toRoll;
        for (int i = 0; i < static_cast<int>(slots.size()); ++i) {
            if (slots[i].mode != 1) continue;
            if ((weightFilter >= 0 && botClassKeyByPath(slots[i].path) != weightFilter) ||
                (!allowCheatbot2 && botUsesCheatbot2ByPath(slots[i].path))) {
                slots[i].path.clear();
                toRoll.push_back(i);
            }
        }
        for (int i : toRoll) reroll(i, true);
    };
    for (size_t i = 0; i < slots.size(); ++i) slots[i].spawn = static_cast<int>(i);

    enum class Scr { Main, Setup, Match, TeamSelect, TeamHQ, Workshop } screen = Scr::Main;
    enum class PickMode { None, Arena, Bot, Custom, Teams } pick = PickMode::None;
    int pickSlot = 0;
    float botScroll = 0.f, arenaScroll = 0.f, robotListScroll = 0.f;
    bool robotRosterGrid = false;
    bool botPickerGrid = true;
    constexpr int kBotSearchInputId = 90;
    std::string botSearchQuery;
    bool botSearchAutoFocus = false;
    constexpr int kArenaSearchInputId = 91;
    std::string arenaSearchQuery;
    int activeSliderId = -1;
    bool quit = false;
    if (botPath.empty()) {
        if (aiBots.empty()) {
            splashActive = false;
            if (!headless && texSplash.id) { UnloadTexture(texSplash); texSplash = {}; }
            CloseWindow();
            return 1;
        }
        for (const BotEntry& b : aiBots) {
            if (allowCheatbot2 || !b.usesCheatbot2) {
                botPath = b.path;
                break;
            }
        }
        if (botPath.empty()) botPath = aiBots[0].path;
    }

    auto resetOverview = [&]() {};  // declared below after computeOverview
    Vector3 overviewTarget{0, 0.25f, 0};
    float overviewDist = 8.f;
    auto computeOverview = [&]() {
        const size_t n = arena.startPoints.size();
        if (n == 0) { overviewTarget = {0, 0.25f, 0}; overviewDist = 6.f; return; }
        float cx = 0, cy = 0, cz = 0;
        for (size_t i = 0; i < n; ++i) { cx += arena.startPoints[i].m[3][0]; cz += arena.startPoints[i].m[3][2]; cy += arena.startFloorY[i]; }
        cx /= n; cy /= n; cz /= n;
        float r = 0;
        for (size_t i = 0; i < n; ++i) r = std::max(r, std::hypot(arena.startPoints[i].m[3][0] - cx, arena.startPoints[i].m[3][2] - cz));
        overviewTarget = {cx, cy + 0.3f, -cz};
        overviewDist = std::max(8.f, r * 2.8f + 4.f);
    };
    computeOverview();

    int focus = (direct && !overviewShot && benchSecs <= 0.f) ? 0 : -1;
    float yaw = shot.empty() ? 35.f : shotYaw, pitch = shot.empty() ? 25.f : shotPitch;
    float dist = focus >= 0 ? 3.4f : overviewDist;
    if (shotDist > 0.f) dist = shotDist;
    enum class CamMode { Orbit, Static, Watch, Driver, Cinematic, Helicopter, Free } camMode = CamMode::Orbit;
    int staticCamIdx = 0, watchCamIdx = 0;
    float camDistSmooth = dist;
    Vector3 watchTarget{0, 0.25f, 0};
    float watchFovSmooth = 45.f;
    bool watchInit = false;
    ra2::cam::DriverCameraState driverCam;
    ra2::cam::CinematicDirector cinematicCam;
    ra2::cam::HelicopterCameraState helicopterCam;
    ra2::cam::FreeCameraState freeCam;
    bool freeCursorLocked = false;
    bool freeMouselook = true;
    int freeCursorSkipFrames = 0;
    Vector3 lastCamPos{0.f, 6.f, 10.f}, lastCamTarget{0.f, 0.f, 0.f};
    std::string camToastText;
    float camToastT = 0.f;
    std::vector<ra2::cam::BotKinematics> camBotsScratch;
    const bool autoDrive = std::getenv("RA2_AUTODRIVE") != nullptr;
    auto showCamToast = [&](const std::string& msg) {
        camToastText = msg;
        camToastT = 2.6f;
    };
    auto syncFreeCursor = [&](bool wantLocked) {
        if (headless) { freeCursorLocked = false; return; }
        if (wantLocked == freeCursorLocked) return;
        if (wantLocked) {
            DisableCursor();
            freeCursorLocked = true;
            freeCursorSkipFrames = 2;
        } else {
            EnableCursor();
            freeCursorLocked = false;
            freeCursorSkipFrames = 0;
        }
    };
    if (shotStatic > 0 && shotStatic <= static_cast<int>(arena.staticCams.size())) {
        camMode = CamMode::Static;
        staticCamIdx = shotStatic - 1;
    } else if (shotWatch > 0 && shotWatch <= static_cast<int>(arena.watchCams.size())) {
        camMode = CamMode::Watch;
        watchCamIdx = shotWatch - 1;
    }
    auto playerOrbitDist = [&](int slotIdx) -> float {
        float r = 1.1f;
        if (slotIdx >= 0 && slotIdx < static_cast<int>(slots.size()) && slots[slotIdx].loaded)
            r = std::max(r, slots[slotIdx].boundRadius);
        return std::clamp(std::max(6.5f, r * 4.8f), 6.5f, 11.5f);
    };
    bool frameInit = false;
    auto applyFocus = [&](int f) {
        camMode = CamMode::Orbit;
        focus = f;
        if (f == -2) {
            frameInit = false;
        } else {
            dist = f < 0 ? overviewDist : ((!shot.empty() && shotDist <= 0.f) ? 3.4f : playerOrbitDist(f));
            camDistSmooth = dist;
        }
    };
    bool autoOrbit = false;
    auto applyDefaultCamera = [&]() {
        const std::string dc = ra2::RA2Config::normalizeCameraName(ra2Cfg.defaultCamera);
        if (dc == "static" && !arena.staticCams.empty()) {
            camMode = CamMode::Static;
            staticCamIdx = 0;
            autoOrbit = false;
            return;
        }
        if (dc == "watch" && !arena.watchCams.empty()) {
            camMode = CamMode::Watch;
            watchCamIdx = 0;
            watchInit = false;
            autoOrbit = false;
            return;
        }
        int humanStartCount = 0;
        int firstHumanSlot = -1;
        if (!autoDrive) {
            for (size_t i = 0; i < slots.size(); ++i) {
                if (slots[i].loaded && ra2::input::isHumanSource(slots[i].inputSource)) {
                    if (firstHumanSlot < 0) firstHumanSlot = static_cast<int>(i);
                    ++humanStartCount;
                }
            }
        }
        if (dc == "driver") {
            camMode = CamMode::Driver;
            driverCam.reset();
            driverCam.setTarget(firstHumanSlot >= 0 ? firstHumanSlot : -1);
            autoOrbit = false;
            return;
        }
        if (dc == "cinematic") {
            camMode = CamMode::Cinematic;
            cinematicCam.reset();
            autoOrbit = false;
            return;
        }
        if (dc == "helicopter") {
            camMode = CamMode::Helicopter;
            helicopterCam.reset();
            autoOrbit = false;
            return;
        }
        if (!shot.empty() || overviewShot || benchSecs > 0.f) {
            applyFocus(overviewShot ? -1 : (direct ? 0 : -1));
            autoOrbit = false;
            return;
        }
        if (humanStartCount == 1 && firstHumanSlot >= 0) {
            applyFocus(firstHumanSlot);
            dist = playerOrbitDist(firstHumanSlot);
            camDistSmooth = dist;
            pitch = 24.f;
        } else {
            applyFocus(-2);
            pitch = 28.f;
        }
        autoOrbit = false;
    };
    int hudMode = 0;
    Vector3 frameTarget{0, 0, 0};
    bool slot0Ai = (benchSecs > 0.f);
    auto clampRumbleSlots = [&]() {
        if (matchType == MatchType::Rumble || matchType == MatchType::Tabletop) {
            rumbleCount = std::clamp(rumbleCount, 2, maxRumbleSpawns);
            if (static_cast<int>(slots.size()) > rumbleCount) {
                unloadAllSlots();
                slots.resize(rumbleCount);
                if (pickSlot >= rumbleCount) { pick = PickMode::None; pickSlot = 0; botSearchQuery.clear(); botSearchAutoFocus = false; }
                robotListScroll = 0.f;
            }
        }
        const int nSpawns = std::max(1, static_cast<int>(arena.startPoints.size()));
        for (size_t i = 0; i < slots.size(); ++i) slots[i].spawn = static_cast<int>(i) % nSpawns;
    };
    auto setArena = [&](int idx) {
        if (arenaEntries.empty()) return;
        idx = (idx % static_cast<int>(arenaEntries.size()) + static_cast<int>(arenaEntries.size())) % static_cast<int>(arenaEntries.size());
        if (!loadArenaScene(arenaEntries[idx].path, assets, shader, arena)) return;
        arenaPath = arenaEntries[idx].path;
        if (audio.isEnabled()) audio.update(0.016f);
        buildArenaNavAndSpawns();
        if (audio.isEnabled()) audio.update(0.016f);
        unloadAllSlots();
        clampRumbleSlots();
        computeOverview();
        staticCamIdx = 0; watchCamIdx = 0; watchInit = false;
        applyFocus(-1);
    };
    ra2::AnnihilatorState annih;
    auto applyMatchType = [&](MatchType mt, bool keepArena = false) {
        matchType = mt;
        annih.clear();
        if (!keepArena && !arenaEntries.empty()) {
            const auto idxs = filteredArenaIndices(mt);
            int curIdx = -1;
            for (int i = 0; i < static_cast<int>(arenaEntries.size()); ++i)
                if (samePath(arenaEntries[i].path, arenaPath)) { curIdx = i; break; }
            if (std::find(idxs.begin(), idxs.end(), curIdx) == idxs.end()) setArena(idxs[0]);
        }
        int targetCount = 2;
        if (mt == MatchType::Deathmatch) targetCount = 2;
        else if (mt == MatchType::BattleRoyal || mt == MatchType::KingOfTheHill || mt == MatchType::TeamMatch) targetCount = 4;
        else if (mt == MatchType::Annihilator) {
            targetCount = (cliBots >= 2) ? std::clamp(cliBots, 2, maxRumbleSpawns) : std::min(6, maxRumbleSpawns);
        } else {
            if (cliBots >= 2) rumbleCount = std::clamp(cliBots, 2, maxRumbleSpawns);
            targetCount = std::clamp(rumbleCount, 2, maxRumbleSpawns);
        }
        std::array<ra2::input::InputSource, 4> savedSources = {
            slot0Ai ? ra2::input::InputSource::AI : ra2::input::InputSource::Keyboard,
            ra2::input::InputSource::AI,
            ra2::input::InputSource::AI,
            ra2::input::InputSource::AI,
        };
        for (size_t i = 0; i < slots.size() && i < 4; ++i) {
            savedSources[i] = slots[i].inputSource;
        }
        unloadAllSlots();
        slots.resize(targetCount);
        const int nSpawns = std::max(1, static_cast<int>(arena.startPoints.size()));
        for (int i = 0; i < targetCount; ++i) {
            slots[i].spawn = i % nSpawns;
            slots[i].setInputSource(i < 4 ? savedSources[i] : ra2::input::InputSource::AI);
            slots[i].team = (mt == MatchType::TeamMatch) ? (i < targetCount / 2 ? 0 : 1) : i;
            if (mt == MatchType::BattleRoyal || mt == MatchType::KingOfTheHill) {
                if (i < 2 && (slots[i].mode == 0 || slots[i].path.empty())) { slots[i].mode = 1; reroll(i, true); }
            } else {
                if (slots[i].mode == 0 || slots[i].path.empty()) { slots[i].mode = 1; reroll(i, true); }
            }
            syncSlotMeta(i);
        }
        robotListScroll = 0.f;
        pick = PickMode::None;
        botSearchQuery.clear();
        botSearchAutoFocus = false;
    };
    if (direct) {
        auto resolveBotPath = [&](const std::string& p) {
            std::error_code ec;
            if (fs::exists(p, ec)) return p;
            fs::path cand = fs::path(assets) / p;
            if (fs::exists(cand, ec)) return cand.string();
            if (p.rfind("..\\", 0) == 0 || p.rfind("../", 0) == 0) {
                fs::path stripped = fs::path(assets) / p.substr(3);
                if (fs::exists(stripped, ec)) return stripped.string();
            }
            return p;
        };
        const int nSpawns = std::max(1, static_cast<int>(arena.startPoints.size()));
        if (!cliMode.empty()) applyMatchType(matchType, explicitArenaArg);
        if (botPaths.size() > 1) {
            const int cnt = std::max(static_cast<int>(botPaths.size()), (cliBots >= 2 ? std::min(cliBots, maxRumbleSpawns) : 0));
            if (cnt > static_cast<int>(slots.size())) slots.resize(cnt);
            for (size_t i = 0; i < botPaths.size(); ++i) {
                slots[i].mode = 2; slots[i].path = resolveBotPath(botPaths[i]);
                slots[i].spawn = (spawnIdx + static_cast<int>(i)) % nSpawns;
                slots[i].team = (matchType == MatchType::TeamMatch) ? (static_cast<int>(i) < cnt / 2 ? 0 : 1) : static_cast<int>(i);
                slots[i].setInputSource(((i > 0) || headless || slot0Ai)
                                            ? ra2::input::InputSource::AI
                                            : ra2::input::InputSource::Keyboard);
            }
            for (int i = static_cast<int>(botPaths.size()); i < static_cast<int>(slots.size()); ++i) {
                if (slots[i].mode == 0 || slots[i].path.empty()) { slots[i].mode = 1; reroll(i, true); }
                slots[i].team = (matchType == MatchType::TeamMatch) ? (i < cnt / 2 ? 0 : 1) : i;
                slots[i].setInputSource(ra2::input::InputSource::AI);
            }
            const auto tLoad0 = std::chrono::steady_clock::now();
            loadAllActiveSlots();
            if (benchProf.enabled) benchProf.loadBotsMs = benchDeltaMs(tLoad0, std::chrono::steady_clock::now());
            for (size_t i = 0; i < botPaths.size(); ++i)
                if (!slots[i].loaded) { if (!headless) CloseWindow(); return 1; }
        } else if (explicitBot) {
            if (fourShot) { matchType = MatchType::BattleRoyal; applyMatchType(matchType, true); }
            else if (cliBots >= 2 && (matchType == MatchType::Rumble || matchType == MatchType::Tabletop)) {
                rumbleCount = std::clamp(cliBots, 2, maxRumbleSpawns);
                applyMatchType(matchType, true);
            }
            slots[0].mode = 2; slots[0].path = resolveBotPath(botPath); slots[0].spawn = spawnIdx % nSpawns;
            if (fourShot || !cliMode.empty()) {
                for (size_t i = 1; i < slots.size(); ++i) { slots[i].mode = 1; reroll(static_cast<int>(i), true); }
            } else {
                for (size_t i = 1; i < slots.size(); ++i) slots[i].mode = 0;
            }
            const auto tLoad0 = std::chrono::steady_clock::now();
            loadAllActiveSlots();
            if (benchProf.enabled) benchProf.loadBotsMs = benchDeltaMs(tLoad0, std::chrono::steady_clock::now());
            if (!slots[0].loaded) { if (!headless) CloseWindow(); return 1; }
        } else {
            applyMatchType(matchType, explicitArenaArg);
            const auto tLoad0 = std::chrono::steady_clock::now();
            loadAllActiveSlots();
            if (benchProf.enabled) benchProf.loadBotsMs = benchDeltaMs(tLoad0, std::chrono::steady_clock::now());
        }
        if (shotStatic <= 0 && shotWatch <= 0) applyDefaultCamera();
        screen = Scr::Match;
    } else {
        applyMatchType(matchType, explicitArenaArg);
        if (setupShot) screen = Scr::Setup;
        if (setupArenaShot) setupTab = SetupTab::Arena;
        if (setupRobotsShot) setupTab = SetupTab::Robots;
        if (chooseShot) {
            if (slots.size() < 3) slots.resize(3);
            pick = PickMode::Bot; pickSlot = 2;
        }
    }
    (void)resetOverview;
    bool showControls = false;
    bool showPauseMenu = false;
    bool showOptions = false;
    bool optionsFromPause = false;
    int optionsTab = 0;  // 0: Video, 1: Audio
    ra2::RA2Config draftCfg = ra2Cfg;
    bool optScreenDrop = false, optCamDrop = false, optFpsDrop = false, optSplitDrop = false;
    bool dragSfxVol = false, dragMusVol = false, dragCrowdVol = false, dragAnnVol = false;
    bool musicPreviewActive = false;
    float musicPreviewT = 0.f;
    constexpr float kMusicPreviewBaseVol = 0.55f;
    constexpr float kMusicPreviewHoldSecs = 1.0f;
    constexpr float kMusicPreviewFadeSecs = 0.8f;
    auto stopMusicPreview = [&]() {
        if (musicPreviewActive) {
            audio.stopMusic();
            musicPreviewActive = false;
            musicPreviewT = 0.f;
        }
    };
    auto openOptions = [&](bool fromPause) {
        draftCfg = ra2Cfg;
        showOptions = true;
        optionsFromPause = fromPause;
        optScreenDrop = optCamDrop = optFpsDrop = optSplitDrop = false;
        dragSfxVol = dragMusVol = dragCrowdVol = dragAnnVol = false;
        stopMusicPreview();
    };
    auto cancelOptions = [&]() {
        stopMusicPreview();
        if (screen != Scr::Match || optionsFromPause) audio.stopAnnouncer();
        applyAudioConfig(ra2Cfg);
        showOptions = false;
        optScreenDrop = optCamDrop = optFpsDrop = optSplitDrop = false;
        dragSfxVol = dragMusVol = dragCrowdVol = dragAnnVol = false;
    };
    auto commitOptions = [&]() {
        stopMusicPreview();
        if (screen != Scr::Match || optionsFromPause) audio.stopAnnouncer();
        ra2Cfg = draftCfg;
        splitMode = ra2::split::parseSplitScreenMode(ra2Cfg.splitScreen);
        applyAudioConfig(ra2Cfg);
        applyScreenMode(ra2Cfg.borderless);
        applyFramePacing(ra2Cfg.vsync, true);
        ra2::saveRA2ConfigFile(cfgPath, ra2Cfg);
        showOptions = false;
        optScreenDrop = optCamDrop = optFpsDrop = optSplitDrop = false;
        dragSfxVol = dragMusVol = dragCrowdVol = dragAnnVol = false;
    };
    bool showChassis = !noChassis;
    bool showMeshes = meshesShot;
    bool matchOver = false, timeUp = false;
    int winnerSlot = -1;
    ElimReason lastElimReason = ElimReason::None;
    std::vector<std::string> recentElims;
    int rumbleInspectSlot = -1;
    Rectangle rumbleInspectRect{0.f, 0.f, 0.f, 0.f};
    Rectangle matchSpeedBtnRect{0.f, 0.f, 0.f, 0.f};
    static constexpr int kTimeLimits[] = {0, 60, 120, 180, 240, 300, 600, 900, 1200};
    static constexpr const char* kTimeLabels[] = {"No Limit", "1:00", "2:00", "3:00", "4:00", "5:00", "10:00", "15:00", "20:00"};
    int timeLimitIdx = 3;  // 3:00 default
    float matchElapsed = 0.f;
    MatchPhase matchPhase = MatchPhase::Fighting;
    float introTimer = 0.f;
    float introDuration = 5.5f;
    std::string introMusicTrack;
    float countdownRem = 0.f;
    int countdownLastSec = 4;
    float beginAnnounceDelay = -1.f;
    bool matchEndAnnounced = false;
    bool matchEndMusicFailed = false;
    ra2::audio::AnnouncerQueue announcerQueue;
    auto beginMatchCountdown = [&](bool fromIntro) {
        matchPhase = MatchPhase::Countdown;
        countdownRem = 3.0f;
        countdownLastSec = 4;
        beginAnnounceDelay = -1.f;
        if (fromIntro) {
            announcerQueue.clear();
            audio.stopAnnouncer();
            if (!musicPreviewActive && audio.isMusicPlaying() && !audio.isMusicFolderActive("Main UI")) {
                audio.stopMusic();
            }
            applyDefaultCamera();
        }
    };
    static constexpr float kTimeScales[] = {0.25f, 0.5f, 1.f, 2.f, 4.f, 8.f};
    static constexpr const char* kTimeScaleLabels[] = {"0.25x", "0.5x", "1x", "2x", "4x", "8x"};
    int timeScaleIdx = 2;  // 1x default
    std::unique_ptr<ra2::sim::PhysicsWorld> physics;
    std::vector<BotSimState> sim;
    std::vector<DebrisBody> debrisBodies;
    static constexpr size_t kDebrisPerBot = 64;
    ra2fx::ParticlePool particles;
    ra2fx::DamagePopupPool dmgPopups;
    ra2fx::ElectricArcPool electricArcs;
    size_t decalFlushCursor = 0;
    size_t deformFlushCursor = 0;
    float smokeEmitAcc = 0.f;
    float arenaEmitterAcc = 0.f;
    float flameDmgAcc = 0.f;
    std::uint32_t smokeTickIdx = 0;
    std::vector<ra2::sim::PhysicsWorld::ZoneId> arenaZoneIds;
    std::vector<ra2::sim::BodyId> arenaDynBodies;
    std::vector<ra2::sim::BodyId> arenaStaticSubBodies;
    ra2::sim::BodyId arenaStaticBody = ra2::sim::kInvalidBody;
    std::vector<std::array<float, 16>> arenaDynMats;
    std::vector<botai::HazardZone> arenaHazards;
    std::string lastZoneMsg;
    float lastZoneMsgT = 0.f;

    SimArenaScriptHost arenaScriptHost{
        physics, arena, arenaZoneIds, arenaDynBodies, arenaStaticSubBodies, arenaStaticBody, sim, slots, audio,
        assets, exeDir, matchType, matchOver, showControls, showPauseMenu, showOptions, matchElapsed};
    ra2::script::ArenaScriptRuntime arenaScript;
    std::vector<ScriptXtraEntry> scriptXtras;
    auto clearScriptXtras = [&]() {
        for (auto& sx : scriptXtras) unloadGpuParts(sx.gpu);
        scriptXtras.clear();
    };
    auto drainScriptXtraOps = [&]() {
        if (arenaScriptHost.pendingXtraOps.empty()) return;
        for (const auto& op : arenaScriptHost.pendingXtraOps) {
            const std::string tagLow = SimArenaScriptHost::lowStr(op.tag);
            if (op.isAdd) {
                const std::string resolved = arenaScriptHost.resolveAssetPath(op.gmfRelPath);
                if (resolved.empty() || headless || shader.id == 0) continue;
                try {
                    GmfModel xm = loadGmfFile(resolved);
                    const std::vector<GmfVisualInstance> xvis = resolveArenaVisualInstances(xm);
                    ScriptXtraEntry entry;
                    entry.tagLower = tagLow;
                    const std::string modelDir = fs::path(resolved).parent_path().string();
                    uploadGmfModel(xm, modelDir, assets, shader, Mat4{}, entry.gpu,
                                   nullptr, nullptr, nullptr, nullptr, nullptr, false,
                                   nullptr, nullptr, {}, nullptr, {}, {},
                                   nullptr, nullptr, nullptr, false, false, &xvis, nullptr);
                    for (GpuPart& g : entry.gpu) {
                        if (g.translucent && g.kind == 0 && g.model.materialCount > 0 &&
                            g.model.materials[0].maps[MATERIAL_MAP_DIFFUSE].texture.id == rlGetTextureIdDefault()) {
                            g.additive = true;
                        }
                    }
                    scriptXtras.push_back(std::move(entry));
                } catch (const std::exception& e) {
                    std::fprintf(stderr, "[SCRIPT] AddXtra '%s' failed: %s\n", resolved.c_str(), e.what());
                }
            } else {
                auto it = std::find_if(scriptXtras.begin(), scriptXtras.end(),
                                       [&](const ScriptXtraEntry& e) { return e.tagLower == tagLow; });
                if (it != scriptXtras.end()) {
                    unloadGpuParts(it->gpu);
                    scriptXtras.erase(it);
                }
            }
        }
        arenaScriptHost.pendingXtraOps.clear();
    };
    auto shutdownArenaScript = [&]() {
        arenaScript.shutdown();
        arenaScriptHost.destroyAll();
        clearScriptXtras();
    };
    constexpr float kImmobileGrace = 5.f, kImmobileCountdown = 10.f;
    const fs::path uiCommon = fs::path(assets) / "UI" / "common";
    const ra2::gib::StatusMeterLayout statusLayout =
        ra2::gib::loadStatusMeterLayout(findUiFile(exeDir, assets, "common/statusmeters.gib"));
    const ra2::gib::ImmobilityCountdownLayout immobLayout =
        ra2::gib::loadImmobilityCountdownLayout(findUiFile(exeDir, assets, "common/immobility_countdown.gib"));
    auto loadStatusPartTex = [&](const std::string& rel, const char* fallbackRel) -> Texture2D {
        if (!rel.empty()) {
            Texture2D t = uiTex(exeDir, assets, rel);
            if (t.id) return t;
        }
        return uiTex(exeDir, assets, fallbackRel);
    };
    Texture2D texWarn = headless ? Texture2D{} : loadStatusPartTex(immobLayout.bgFilename, "common/immobility_warning.tga");
    if (!headless && !texWarn.id) texWarn = loadTex((uiCommon / "immobility_warning.tga").string()).tex;
    Texture2D texOut = headless ? Texture2D{} : loadTex((uiCommon / "immobile.tga").string()).tex;
    Texture2D texElim = headless ? Texture2D{} : loadTex((uiCommon / "eliminated.tga").string()).tex;
    Texture2D texDestroyed = headless ? Texture2D{} : uiTex(exeDir, assets, "common/controlboard_destroyed.tga");
    auto elimTagFor = [&](const BotSimState& st) -> const Texture2D& {
        if (st.elimReason == ElimReason::RingOut && texElim.id) return texElim;
        if (st.elimReason == ElimReason::Destroyed) {
            if (texDestroyed.id) return texDestroyed;
            if (texElim.id) return texElim;
        }
        return texOut.id ? texOut : texElim;
    };
    Texture2D texStatusMeter = headless ? Texture2D{} : loadStatusPartTex(statusLayout.bgFilename, "common/status_meters.tga");
    Texture2D texStatusMeterGray{};
    if (!headless && texStatusMeter.id) {
        Image gi = LoadImageFromTexture(texStatusMeter);
        Color* px = LoadImageColors(gi);
        if (px) {
            for (int pi = 0; pi < gi.width * gi.height; ++pi) {
                const uint8_t lum = static_cast<uint8_t>(0.299f * px[pi].r + 0.587f * px[pi].g + 0.114f * px[pi].b);
                px[pi] = Color{lum, lum, lum, px[pi].a};
            }
            Image grayImg{px, gi.width, gi.height, 1, PIXELFORMAT_UNCOMPRESSED_R8G8B8A8};
            texStatusMeterGray = LoadTextureFromImage(grayImg);
            UnloadImageColors(px);
        }
        UnloadImage(gi);
    }
    Texture2D texGreenBar = headless ? Texture2D{} : loadStatusPartTex(statusLayout.batteryBar.filename, "common/greenbar.bmp");
    Texture2D texBlueBar = headless ? Texture2D{} : loadStatusPartTex(statusLayout.airBar.filename, "common/bluebar.bmp");
    Texture2D texRedBar = headless ? Texture2D{} : loadStatusPartTex(statusLayout.armorBar.filename, "common/redbar.bmp");
    Texture2D texWhiteBar = headless ? Texture2D{} : uiTex(exeDir, assets, "common/whitebar.bmp");
    Texture2D texGreenDot = headless ? Texture2D{} : loadStatusPartTex(statusLayout.greenDot.filename, "common/greendot.bmp");
    Texture2D texYellowDot = headless ? Texture2D{} : loadStatusPartTex(statusLayout.yellowDot.filename, "common/yellowdot.bmp");
    Texture2D texRedDot = headless ? Texture2D{} : loadStatusPartTex(statusLayout.redDot.filename, "common/reddot.bmp");
    auto drawStatusMeterCard = [&](float cx, float cy, float mScale, const std::string& botName,
                                   const char* ptsText, float elecFrac, float airFrac,
                                   const ra2::combat::BotCombatState* combat, bool isOut,
                                   const Texture2D* elimTag) {
        if (!texStatusMeter.id) return;
        const float mcW = statusLayout.width * mScale;
        const float mcH = statusLayout.height * mScale;
        const Texture2D& meterTex = (isOut && texStatusMeterGray.id) ? texStatusMeterGray : texStatusMeter;
        const Color cardTint = isOut ? Color{135, 135, 135, 200} : WHITE;
        const Color textTint = isOut ? Color{165, 165, 165, 215} : WHITE;
        DrawTexturePro(meterTex,
                       {0.f, 0.f, static_cast<float>(meterTex.width), static_cast<float>(meterTex.height)},
                       {cx, cy, mcW, mcH}, {0.f, 0.f}, 0.f, cardTint);

        // Name label
        const float nameBoxX = cx + statusLayout.name.x * mScale;
        const float nameBoxY = cy + statusLayout.name.y * mScale;
        const float nameBoxW = std::max(12.f, statusLayout.name.w * mScale);
        const float nameBoxH = std::max(10.f, statusLayout.name.h * mScale);
        const int nameFs = std::max(10, static_cast<int>(std::round(std::clamp(statusLayout.name.h * 0.78f, 9.f, 13.f) * mScale)));
        const std::string nm = fitText(botName, static_cast<int>(std::max(12.f, nameBoxW - 4.f)), nameFs);
        const int nmW = MeasureText(nm.c_str(), nameFs);
        const float nmDrawX = (statusLayout.name.alignment == 18) ? (nameBoxX + (nameBoxW - nmW) * 0.5f) : nameBoxX;
        const float nmDrawY = nameBoxY + std::max(0.f, (nameBoxH - nameFs) * 0.5f);
        DrawText(nm.c_str(), static_cast<int>(nmDrawX), static_cast<int>(nmDrawY), nameFs, textTint);

        // Power / Air / Armor bars (retail PlayerStatus 0x004B3540/0x004B3570/0x004B35A0 caps widths to 52/52/26 px)
        const float armorFrac = combat ? combat->armorFrac() : 1.f;
        const auto barTintFor = [&](float layoutAlpha, bool armorTint) -> Color {
            const uint8_t a = static_cast<uint8_t>(std::round(std::clamp(layoutAlpha, 0.f, 1.f) * (isOut ? 185.f : 255.f)));
            if (isOut) return Color{110, 110, 110, a};
            if (armorTint) return Color{255, 128, 64, a};
            return Color{255, 255, 255, a};
        };
        const Texture2D& elecBarTex = (isOut && texWhiteBar.id) ? texWhiteBar : texGreenBar;
        const Texture2D& airBarTex = (isOut && texWhiteBar.id) ? texWhiteBar : texBlueBar;
        const Texture2D& armorBarTex = (isOut && texWhiteBar.id) ? texWhiteBar : texRedBar;
        if (elecBarTex.id && elecFrac > 0.f) {
            DrawTexturePro(elecBarTex,
                           {0.f, 0.f, static_cast<float>(elecBarTex.width), static_cast<float>(elecBarTex.height)},
                           {cx + statusLayout.batteryBar.x * mScale, cy + statusLayout.batteryBar.y * mScale,
                            52.f * elecFrac * mScale, statusLayout.batteryBar.h * mScale},
                           {0.f, 0.f}, 0.f, barTintFor(statusLayout.batteryBar.alpha, false));
        }
        if (airBarTex.id && airFrac > 0.f) {
            DrawTexturePro(airBarTex,
                           {0.f, 0.f, static_cast<float>(airBarTex.width), static_cast<float>(airBarTex.height)},
                           {cx + statusLayout.airBar.x * mScale, cy + statusLayout.airBar.y * mScale,
                            52.f * airFrac * mScale, statusLayout.airBar.h * mScale},
                           {0.f, 0.f}, 0.f, barTintFor(statusLayout.airBar.alpha, false));
        }
        if (armorBarTex.id && armorFrac > 0.f) {
            DrawTexturePro(armorBarTex,
                           {0.f, 0.f, static_cast<float>(armorBarTex.width), static_cast<float>(armorBarTex.height)},
                           {cx + statusLayout.armorBar.x * mScale, cy + statusLayout.armorBar.y * mScale,
                            26.f * armorFrac * mScale, statusLayout.armorBar.h * mScale},
                           {0.f, 0.f}, 0.f, barTintFor(statusLayout.armorBar.alpha, true));
        }

        // Programmatic retail ALERT bar (0x004B3252 / 0x004B35EC / 0x004B3A6F): always at (49 + armorPx, 39, 26 - armorPx, 4)
        if (combat && combat->showArmorAlert(isOut) && texWhiteBar.id) {
            const float armorPx = std::floor(armorFrac * 26.f);
            const float alertW = std::max(0.f, 26.f - armorPx);
            if (alertW > 0.f) {
                DrawTexturePro(texWhiteBar,
                               {0.f, 0.f, static_cast<float>(texWhiteBar.width), static_cast<float>(texWhiteBar.height)},
                               {cx + (49.f + armorPx) * mScale, cy + 39.f * mScale, alertW * mScale, 4.f * mScale},
                               {0.f, 0.f}, 0.f, Color{255, 128, 64, 255});
            }
        }

        // Traffic-light / control-board status indicator (retail 0x004B3B1D pulses 1.0 <-> 0.5)
        const int crits = combat ? combat->critHits : 0;
        if (isOut || crits < ra2::combat::kChassisDestroyCritHits) {
            Texture2D dotTex{};
            const ra2::gib::StatusMeterRect* dotRect = &statusLayout.greenDot;
            Color dotTint = WHITE;
            if (crits <= 0) {
                dotTex = texGreenDot;
                dotRect = &statusLayout.greenDot;
            } else if (crits == 1) {
                dotTex = texYellowDot;
                dotRect = &statusLayout.yellowDot;
                const float bt = combat ? combat->trafficBlinkT : 0.f;
                const bool bright = std::fmod(bt, 2.f * ra2::combat::kTrafficBlinkYellowPeriod) <
                                    ra2::combat::kTrafficBlinkYellowPeriod;
                dotTint = bright ? WHITE : Color{128, 128, 128, 255};
            } else {
                dotTex = texRedDot;
                dotRect = &statusLayout.redDot;
                const float bt = combat ? combat->trafficBlinkT : 0.f;
                const bool bright = std::fmod(bt, 2.f * ra2::combat::kTrafficBlinkRedPeriod) <
                                    ra2::combat::kTrafficBlinkRedPeriod;
                dotTint = bright ? WHITE : Color{128, 128, 128, 255};
            }
            if (isOut) dotTint = Color{96, 96, 96, 200};
            if (dotTex.id) {
                DrawTexturePro(dotTex,
                               {0.f, 0.f, static_cast<float>(dotTex.width), static_cast<float>(dotTex.height)},
                               {cx + dotRect->x * mScale, cy + dotRect->y * mScale,
                                dotRect->w * mScale, dotRect->h * mScale},
                               {0.f, 0.f}, 0.f, dotTint);
            }
        }

        // Points label
        const float ptsBoxX = cx + statusLayout.points.x * mScale;
        const float ptsBoxY = cy + statusLayout.points.y * mScale;
        const float ptsBoxW = std::max(12.f, statusLayout.points.w * mScale);
        const float ptsBoxH = std::max(10.f, statusLayout.points.h * mScale);
        const int ptsFs = std::max(10, static_cast<int>(std::round(std::clamp(statusLayout.points.h * 0.85f, 10.f, 14.f) * mScale)));
        const int ptsW = MeasureText(ptsText, ptsFs);
        const float ptsDrawX = (statusLayout.points.alignment == 18) ? (ptsBoxX + (ptsBoxW - ptsW) * 0.5f) : ptsBoxX;
        const float ptsDrawY = ptsBoxY + std::max(0.f, (ptsBoxH - ptsFs) * 0.5f);
        DrawText(ptsText, static_cast<int>(ptsDrawX), static_cast<int>(ptsDrawY), ptsFs, textTint);

        // Elimination tag overlay
        if (isOut && elimTag && elimTag->id) {
            const float sc = std::min((mcW * 0.96f) / elimTag->width, (mcH * 0.65f) / elimTag->height);
            const float dw = elimTag->width * sc, dh = elimTag->height * sc;
            DrawTexturePro(*elimTag,
                           {0.f, 0.f, static_cast<float>(elimTag->width), static_cast<float>(elimTag->height)},
                           {cx + (mcW - dw) * 0.5f, cy + (mcH - dh) * 0.5f, dw, dh},
                           {0.f, 0.f}, 0.f, WHITE);
        }
    };
    setSplashStage(0.86f, 0.94f, "Loading interface...");
    drawSplashFrame(true);
    Texture2D texCement = headless ? Texture2D{} : uiTex(exeDir, assets, "common/cement_background.bmp");
    Texture2D texLogo{};
    bool texLogoIsCustom = false;
    if (!headless) {
        for (const char* name : {"openra2_logo.png", "Openra2_logo.png"}) {
            const fs::path customLogo = fs::path(data) / name;
            if (fs::exists(customLogo)) {
                texLogo = loadTex(customLogo.string()).tex;
                if (texLogo.id) {
                    texLogoIsCustom = true;
                    break;
                }
            }
        }
        if (!texLogo.id) {
            texLogo = uiTex(exeDir, assets, "mainmenu/ra2_logo.tga");
        }
        if (texLogo.id) {
            GenTextureMipmaps(&texLogo);
            SetTextureFilter(texLogo, TEXTURE_FILTER_TRILINEAR);
            SetTextureWrap(texLogo, TEXTURE_WRAP_CLAMP);
        }
    }
    Texture2D texMainCard = headless ? Texture2D{} : uiTex(exeDir, assets, "mainmenu/main_backdrop.tga");
    Texture2D texSide1 = headless ? Texture2D{} : uiTex(exeDir, assets, "mainmenu/main_backdrop_side1.tga");
    Texture2D texSide2 = headless ? Texture2D{} : uiTex(exeDir, assets, "mainmenu/main_backdrop_side2.tga");
    Texture2D texSide3 = headless ? Texture2D{} : uiTex(exeDir, assets, "mainmenu/main_backdrop_side3.tga");
    advanceSplashProgress(0.89f);
    drawSplashFrame(false);
    Texture2D texBarUL = headless ? Texture2D{} : uiTex(exeDir, assets, "mainmenu/main_bar_UL.tga");
    Texture2D texBarUR = headless ? Texture2D{} : uiTex(exeDir, assets, "mainmenu/main_bar_UR.tga");
    Texture2D texBarLL = headless ? Texture2D{} : uiTex(exeDir, assets, "mainmenu/main_bar_LL.tga");
    Texture2D texBarLR = headless ? Texture2D{} : uiTex(exeDir, assets, "mainmenu/main_bar_LR.tga");
    for (Texture2D bt : {texBarUL, texBarUR, texBarLL, texBarLR}) {
        if (bt.id) SetTextureWrap(bt, TEXTURE_WRAP_CLAMP);
    }
    Texture2D texGear = headless ? Texture2D{} : uiTex(exeDir, assets, "common/little_gear.tga");
    Texture2D texChkOn = headless ? Texture2D{} : uiTex(exeDir, assets, "common/checkbox_checked.tga");
    Texture2D texChkOff = headless ? Texture2D{} : uiTex(exeDir, assets, "common/checkbox_unchecked.tga");
    Texture2D texSlider = headless ? Texture2D{} : uiTex(exeDir, assets, "common/slider_h.tga");
    Texture2D texDialogPat = headless ? Texture2D{} : uiTex(exeDir, assets, "common/dialog_pattern1.bmp");
    advanceSplashProgress(0.91f);
    drawSplashFrame(false);
    Texture2D texOptVidOn = headless ? Texture2D{} : uiTex(exeDir, assets, "common/opt_video_bc.bmp");
    Texture2D texOptVidOff = headless ? Texture2D{} : uiTex(exeDir, assets, "common/opt_video_bn.bmp");
    Texture2D texOptAudOn = headless ? Texture2D{} : uiTex(exeDir, assets, "common/opt_audio_bc.bmp");
    Texture2D texOptAudOff = headless ? Texture2D{} : uiTex(exeDir, assets, "common/opt_audio_bn.bmp");
    Texture2D texRadioOn = headless ? Texture2D{} : uiTex(exeDir, assets, "common/radio_checked.tga");
    Texture2D texRadioOff = headless ? Texture2D{} : uiTex(exeDir, assets, "common/radio_unchecked.tga");
    Texture2D texDownArrow = headless ? Texture2D{} : uiTex(exeDir, assets, "common/downarrow.bmp");
    Texture2D texMetalDots = headless ? Texture2D{} : uiTex(exeDir, assets, "common/metaldots_pattern.bmp");
    Texture2D texTeamIcon = headless ? Texture2D{} : uiTex(exeDir, assets, "teamhq/roboticsteam.tga");
    Texture2D texNoBot = headless ? Texture2D{} : uiTex(exeDir, assets, "teamhq/nobot.bmp");
    Texture2D texCrossingWires = headless ? Texture2D{} : uiTex(exeDir, assets, "botlab/crossing_wires.tga");
    if (texCrossingWires.id) SetTextureWrap(texCrossingWires, TEXTURE_WRAP_CLAMP);
    Texture2D texTipIcon = headless ? Texture2D{} : uiTex(exeDir, assets, "botlab/tip.bmp");
    Texture2D texAlertIcon = headless ? Texture2D{} : uiTex(exeDir, assets, "botlab/alert.tga");
    Texture2D texMouseZr = headless ? Texture2D{} : uiTex(exeDir, assets, "botlab/mouse_zr.tga");
    Texture2D texMouseAzr = headless ? Texture2D{} : uiTex(exeDir, assets, "botlab/mouse_azr.tga");
    Texture2D texShiftRotate = headless ? Texture2D{} : uiTex(exeDir, assets, "botlab/shift_rotate.tga");
    Texture2D texAttachBtn = headless ? Texture2D{} : uiTex(exeDir, assets, "botlab/attach_button_s.bmp");
    Texture2D texRemoveBtn = headless ? Texture2D{} : uiTex(exeDir, assets, "botlab/remove_button_s.bmp");
    Texture2D texBaseplateGrid = headless ? Texture2D{} : uiTex(exeDir, assets, "botlab/baseplate_grid.bmp");
    if (texBaseplateGrid.id) {
        SetTextureWrap(texBaseplateGrid, TEXTURE_WRAP_REPEAT);
        SetTextureFilter(texBaseplateGrid, TEXTURE_FILTER_POINT);
    }
    UiTexBg texCompCatN[6] = {};
    UiTexBg texCompCatS[6] = {};
    if (!headless) {
        static constexpr const char* kCatStem[6] = {
            "co_power", "co_extender", "co_mechanics", "co_mobility", "co_weapons", "co_extras"
        };
        for (int ci = 0; ci < 6; ++ci) {
            texCompCatN[ci] = uiTexWithBg(exeDir, assets, std::string("botlab/") + kCatStem[ci] + "_n.bmp", Color{103, 102, 102, 255});
            texCompCatS[ci] = uiTexWithBg(exeDir, assets, std::string("botlab/") + kCatStem[ci] + "_s.bmp", Color{90, 76, 135, 255});
        }
    }
    std::map<std::string, Texture2D> compPreviewIconCache;
    auto getCompPreviewIcon = [&](const std::string& relImg) -> Texture2D {
        if (headless || relImg.empty() || assets.empty()) return {};
        auto it = compPreviewIconCache.find(relImg);
        if (it != compPreviewIconCache.end()) return it->second;
        const std::string full = (fs::path(assets) / "Components" / relImg).string();
        Texture2D tex = loadTex(full).tex;
        compPreviewIconCache[relImg] = tex;
        return tex;
    };
    Texture2D texChStructure = headless ? Texture2D{} : uiTex(exeDir, assets, "botlab/ch_structure_n.bmp");
    Texture2D texChStructureS = headless ? Texture2D{} : uiTex(exeDir, assets, "botlab/ch_structure_s.bmp");
    Texture2D texChArmor = headless ? Texture2D{} : uiTex(exeDir, assets, "botlab/ch_armor_n.bmp");
    Texture2D texChArmorS = headless ? Texture2D{} : uiTex(exeDir, assets, "botlab/ch_armor_s.bmp");
    Texture2D texBlueprint = headless ? Texture2D{} : uiTex(exeDir, assets, "botlab/blueprint.bmp");
    Texture2D texSnapOn = headless ? Texture2D{} : uiTex(exeDir, assets, "botlab/snap_checked.bmp");
    Texture2D texSnapOff = headless ? Texture2D{} : uiTex(exeDir, assets, "botlab/snap_unchecked.bmp");
    Texture2D texSliderV = headless ? Texture2D{} : uiTex(exeDir, assets, "common/slider_v.tga");
    Texture2D texArmorImg[4] = {};
    if (!headless) {
        texArmorImg[0] = uiTex(exeDir, assets, "botlab/armor_plastic.tga");
        texArmorImg[1] = uiTex(exeDir, assets, "botlab/armor_aluminum.tga");
        texArmorImg[2] = uiTex(exeDir, assets, "botlab/armor_steel.tga");
        texArmorImg[3] = uiTex(exeDir, assets, "botlab/armor_titanium.tga");
    }
    const std::vector<ra2::chassis::ArmorDefinition> armorDefs = ra2::chassis::loadArmorDefinitions(assets);
    std::vector<Texture2D> armorDefIcons(armorDefs.size(), Texture2D{});
    std::vector<bool> armorDefIconOwned(armorDefs.size(), false);
    if (!headless) {
        for (size_t i = 0; i < armorDefs.size(); ++i) {
            Texture2D icon{};
            if (!armorDefs[i].iconRel.empty()) {
                icon = uiTex(exeDir, assets, armorDefs[i].iconRel.c_str());
            }
            if (icon.id) {
                armorDefIcons[i] = icon;
                armorDefIconOwned[i] = true;
            } else {
                armorDefIcons[i] = texArmorImg[std::clamp(armorDefs[i].id, 0, 3)];
                armorDefIconOwned[i] = false;
            }
        }
    }
    Texture2D texWashers = headless ? Texture2D{} : uiTex(exeDir, assets, "common/junk_washers.tga");
    Texture2D texBolt = headless ? Texture2D{} : uiTex(exeDir, assets, "common/junk_bolt.tga");
    Texture2D texSampleArena = headless ? Texture2D{} : uiTex(exeDir, assets, "exhibition/sample_arena.bmp");
    advanceSplashProgress(0.93f);
    drawSplashFrame(false);
    Texture2D texModeCard[5] = {};
    if (!headless) {
        texModeCard[0] = uiTex(exeDir, assets, "exhibition/deathmatch.bmp");
        texModeCard[1] = uiTex(exeDir, assets, "exhibition/battleroyal.bmp");
        texModeCard[2] = uiTex(exeDir, assets, "exhibition/teams.bmp");
        texModeCard[3] = uiTex(exeDir, assets, "exhibition/tabletop.bmp");
        texModeCard[4] = uiTex(exeDir, assets, "exhibition/kingofthehill.bmp");
    }
    advanceSplashProgress(0.94f);
    drawSplashFrame(false);
    Texture2D texWeightBtn[4] = {};
    Texture2D texCtrlBg{}, texCtrlAnalog{}, texCtrlSwitch{}, texCtrlButton{};
    UiTexBg texCtrlIconSwitch{}, texCtrlIconButton{}, texCtrlIconAnalog{};
    Texture2D texGamepad{}, texKeyboard{};
    if (!headless) {
        texWeightBtn[0] = uiTex(exeDir, assets, "exhibition/allclasses_button.bmp");
        texWeightBtn[1] = uiTex(exeDir, assets, "exhibition/lightweight_button.bmp");
        texWeightBtn[2] = uiTex(exeDir, assets, "exhibition/mediumweight_button.bmp");
        texWeightBtn[3] = uiTex(exeDir, assets, "exhibition/heavyweight_button.bmp");
        texCtrlBg = uiTex(exeDir, assets, "botlab/wiring_controller.tga");
        texCtrlAnalog = uiTex(exeDir, assets, "botlab/ctrl_analog.bmp");
        texCtrlSwitch = uiTex(exeDir, assets, "botlab/ctrl_switch.bmp");
        texCtrlButton = uiTex(exeDir, assets, "botlab/ctrl_button.bmp");
        texCtrlIconSwitch = uiTexWithBg(exeDir, assets, "botlab/ctrl_icon_switch.bmp", Color{59, 59, 59, 255});
        texCtrlIconButton = uiTexWithBg(exeDir, assets, "botlab/ctrl_icon_button.bmp", Color{56, 56, 56, 255});
        texCtrlIconAnalog = uiTexWithBg(exeDir, assets, "botlab/ctrl_icon_analog.bmp", Color{63, 63, 63, 255});
        texGamepad = uiTex(exeDir, assets, "botlab/gamepad.tga");
        texKeyboard = uiTex(exeDir, assets, "botlab/keyboard.tga");
    }
    Texture2D texColorPicker{}, texColorLum{}, texColorTarget{}, texTransPattern{}, texSliderMini{};
    ra2::paint::RgbaImage colorPickerCpu;
    ra2::paint::PaintLibrary paintLib = ra2::paint::scanPaintLibrary(assets);
    if (!headless) {
        texColorPicker = uiTex(exeDir, assets, "botlab/colorpicker.bmp");
        const std::string cpPath = findUiFile(exeDir, assets, "botlab/colorpicker.bmp");
        if (!cpPath.empty()) ra2::paint::loadImageFile(cpPath, colorPickerCpu);
        texColorLum = uiTex(exeDir, assets, "botlab/color_lum.bmp");
        texColorTarget = uiTex(exeDir, assets, "botlab/colorpicker_target.tga");
        texTransPattern = uiTex(exeDir, assets, "botlab/trans_pattern.bmp");
        texSliderMini = uiTex(exeDir, assets, "common/slider_hmini.tga");
    }
    setSplashStage(0.94f, 0.99f, "Loading effects...");
    drawSplashFrame(false);
    Texture2D texParticles[static_cast<size_t>(ra2fx::ParticleTex::Count)] = {};
    if (!headless && !assets.empty()) {
        static constexpr const char* kParticleFiles[static_cast<size_t>(ra2fx::ParticleTex::Count)] = {
            "spark.tga", "smoke.tga", "smoke2.tga", "smoke3.tga",
            "metal.tga", "metalplate.tga", "metalslice.tga", "metal_nutbolt.tga",
            "rubber.tga", "rubberslice.tga", "flame.tga",
        };
        const fs::path pDir = fs::path(assets) / "Arenas" / "particles";
        constexpr size_t kPartCount = static_cast<size_t>(ra2fx::ParticleTex::Count);
        for (size_t pi = 0; pi < kPartCount; ++pi) {
            texParticles[pi] = loadTex((pDir / kParticleFiles[pi]).string()).tex;
            if (texParticles[pi].id) SetTextureWrap(texParticles[pi], TEXTURE_WRAP_CLAMP);
            advanceSplashProgress(0.94f + 0.03f * static_cast<float>(pi + 1) / static_cast<float>(kPartCount));
            drawSplashFrame(false);
        }
    }
    std::map<std::string, ra2fx::DecalBitmap> decalBitmaps;
    if (!headless && !assets.empty()) {
        static constexpr const char* kDecalFiles[] = {
            "batter01.tga", "batter02.tga", "pierce01.tga", "pierce02.tga",
            "single_slash.tga", "double_slash.tga", "fire.tga",
        };
        const fs::path dDir = fs::path(assets) / "Arenas" / "decals";
        constexpr size_t kDecalCount = sizeof(kDecalFiles) / sizeof(kDecalFiles[0]);
        for (size_t di = 0; di < kDecalCount; ++di) {
            const char* dfn = kDecalFiles[di];
            std::ifstream f((dDir / dfn).string(), std::ios::binary);
            if (!f) continue;
            std::vector<std::uint8_t> bytes((std::istreambuf_iterator<char>(f)), std::istreambuf_iterator<char>());
            ra2fx::DecalBitmap bmp;
            if (ra2fx::DecalBitmap::decodeTga(bytes, false, bmp)) decalBitmaps[dfn] = std::move(bmp);
            advanceSplashProgress(0.97f + 0.02f * static_cast<float>(di + 1) / static_cast<float>(kDecalCount));
            drawSplashFrame(false);
        }
    }
    setSplashStage(1.0f, 1.0f, "Ready");
    drawSplashFrame(true);
    splashActive = false;
    if (!headless && texSplash.id) {
        UnloadTexture(texSplash);
        texSplash = {};
    }

    // --- Menu fade-to-black transition state ---
    enum class MenuFadePhase { None, Out, In };
    MenuFadePhase menuFadePhase = MenuFadePhase::None;
    float menuFadeAlpha = 0.f;
    std::function<void()> menuFadeAction;
    constexpr float kMenuFadeDuration = 0.14f;
    auto beginMenuTransition = [&](std::function<void()> action) {
        if (headless || !shot.empty()) {
            if (action) action();
            return;
        }
        if (menuFadePhase != MenuFadePhase::None) return;
        menuFadeAction = std::move(action);
        menuFadePhase = MenuFadePhase::Out;
        menuFadeAlpha = 0.f;
    };

    // --- Milestone 6: Team HQ & Robot Workshop (no-physics preview) state ---
    ra2::TeamHqStore teamHqStore;
    bool teamHqInit = false;
    std::vector<ra2::TeamLogoEntry> teamLogos;
    int selectedTeamIdx = 0;
    float teamListScroll = 0.f;
    double lastTeamClickT = -10.0;
    int lastTeamClickIdx = -1;
    int hqSelectedSlot = 0;
    double lastHqSlotClickT = -10.0;
    int lastHqSlotClickIdx = -1;
    int activeTextInputId = -1;
    auto closeBotPicker = [&]() {
        pick = PickMode::None;
        botSearchQuery.clear();
        botSearchAutoFocus = false;
        if (activeTextInputId == kBotSearchInputId) activeTextInputId = -1;
    };
    auto openBotPicker = [&](PickMode mode, int slotIdx) {
        pick = mode;
        pickSlot = slotIdx;
        botScroll = 0.f;
        botSearchQuery.clear();
        botSearchAutoFocus = true;
    };
    std::string hqToastText;
    float hqToastT = 0.f;
    auto showHqToast = [&](const std::string& msg) {
        hqToastText = msg;
        hqToastT = 3.0f;
    };

    enum class TeamModalMode { None, NewTeam, EditTeam, DeleteTeam, ScrapBot, ImportBot } teamModal = TeamModalMode::None;
    std::string modalTeamName, modalTeamMotto, modalTeamLogo;
    float modalLogoScroll = 0.f;
    struct ImportBotCandidate {
        std::string label;
        std::string source;
        std::string path;
        std::string fileName;
        std::string fileStem;
        bool showFileSuffix = false;
    };
    std::vector<ImportBotCandidate> importCandidates;
    int importSelIdx = 0;
    float importListScroll = 0.f;
    Texture2D importPreviewTex{};
    std::string importPreviewPath;
    std::string importPreviewName;
    int importPreviewCls = -1;
    double lastImportClickT = -10.0;
    int lastImportClickIdx = -1;
    auto clearImportPreview = [&]() {
        if (importPreviewTex.id) { UnloadTexture(importPreviewTex); importPreviewTex = {}; }
        importPreviewPath.clear();
        importPreviewName.clear();
        importPreviewCls = -1;
    };
    auto refreshImportPreview = [&]() {
        if (importSelIdx < 0 || importSelIdx >= static_cast<int>(importCandidates.size())) {
            clearImportPreview();
            return;
        }
        const std::string& targetPath = importCandidates[importSelIdx].path;
        if (targetPath == importPreviewPath) return;
        clearImportPreview();
        importPreviewPath = targetPath;
        std::vector<uint8_t> thumb;
        if (ra2::loadBotHeaderAndThumb(targetPath, importPreviewName, importPreviewCls, thumb)) {
            if (!headless && thumb.size() >= 18) {
                importPreviewTex = textureFromTga(thumb, true);
            }
        }
        if (importPreviewName.empty()) importPreviewName = importCandidates[importSelIdx].label;
    };

    struct HqBotSlotView {
        bool occupied = false;
        std::string name;
        int stockClass = 0;
        float massKg = 0.f;
        int tier7 = 0;
        bool hasChassisMesh = false;
        Texture2D thumbTex{};
    };
    std::array<HqBotSlotView, 6> hqSlotViews{};
    auto unloadHqSlotThumbs = [&]() {
        for (auto& sv : hqSlotViews) {
            if (sv.thumbTex.id) { UnloadTexture(sv.thumbTex); sv.thumbTex = {}; }
        }
    };
    std::map<std::string, GmfRootMassEntry> wsGmfMassCache;
    auto refreshHqSlotViews = [&]() {
        unloadHqSlotThumbs();
        for (auto& sv : hqSlotViews) sv = {};
        if (selectedTeamIdx < 0 || selectedTeamIdx >= static_cast<int>(teamHqStore.teams().size())) return;
        teamHqStore.refreshSlotFlags(selectedTeamIdx);
        for (int s = 0; s < 6; ++s) {
            const fs::path bp = teamHqStore.botSlotPath(selectedTeamIdx, s);
            std::error_code ec;
            if (bp.empty() || !fs::is_regular_file(bp, ec)) continue;
            auto& sv = hqSlotViews[s];
            sv.occupied = true;
            try {
                const Bot b = loadBotFile(bp.string());
                sv.name = b.name;
                sv.stockClass = b.weightClass;
                sv.hasChassisMesh = ra2::botHasChassisMesh(b);
                if (sv.hasChassisMesh) {
                    sv.massKg = computeBotMassKg(bp, catalog, assets, wsGmfMassCache);
                    sv.tier7 = ra2::classifyMass7(sv.massKg);
                } else {
                    sv.massKg = 0.f;
                    sv.tier7 = 0;
                }
                if (!headless && !b.thumbTga.empty() && b.thumbTga.size() >= 18) {
                    sv.thumbTex = textureFromTga(b.thumbTga, true);
                }
            } catch (const std::exception&) {
                sv.name = "(Unreadable Bot)";
            }
        }
    };
    auto ensureTeamHqInit = [&]() {
        if (!teamHqInit) {
            const fs::path teamStoreDir = ra2::TeamHqStore::installStoreDir(exeDir, assets);
            teamHqStore.init(teamStoreDir, assets);
            teamLogos = ra2::TeamHqStore::scanLogos(teamStoreDir, assets);
            teamHqInit = true;
        }
        if (teamHqStore.teams().empty()) selectedTeamIdx = 0;
        else selectedTeamIdx = std::clamp(selectedTeamIdx, 0, static_cast<int>(teamHqStore.teams().size()) - 1);
    };
    auto refreshTeamHqBots = [&]() {
        ensureTeamHqInit();
        teamHqBots.clear();
        auto metaCache = loadBotMetaCache(botCachePath);
        bool cacheDirty = false;
        std::map<std::string, GmfRootMassEntry> gmfMassCache;
        const auto& teams = teamHqStore.teams();
        for (int ti = 0; ti < static_cast<int>(teams.size()); ++ti) {
            teamHqStore.refreshSlotFlags(ti);
            for (int sl = 0; sl < 6; ++sl) {
                if (!teamHqStore.teams()[ti].hasSlot[sl]) continue;
                const fs::path bp = teamHqStore.botSlotPath(ti, sl);
                std::error_code ec;
                if (!fs::is_regular_file(bp, ec)) continue;
                const std::string fullPath = bp.string();
                const std::uint64_t fsize = static_cast<std::uint64_t>(fs::file_size(bp, ec));
                const auto ftime = fs::last_write_time(bp, ec);
                const std::int64_t mtimeSec = ec ? 0 : static_cast<std::int64_t>(ftime.time_since_epoch().count() / 10000000);
                const std::string key = normalizeBotCacheKey(fullPath);

                std::string name;
                int stockCls = -1;
                float massKg = 0.f;
                int tier7 = -1;
                bool usesCb2 = false;
                bool cacheHit = false;
                auto it = metaCache.find(key);
                if (it != metaCache.end() && it->second.fileSize == fsize && it->second.mtimeSec == mtimeSec &&
                    it->second.tier7 >= 0) {
                    name = it->second.name;
                    stockCls = it->second.stockClass;
                    massKg = it->second.massKg;
                    tier7 = it->second.tier7;
                    usesCb2 = it->second.usesCheatbot2;
                    cacheHit = true;
                }
                if (!cacheHit) {
                    name = readBotName(bp);
                    stockCls = readBotClass(bp);
                    massKg = computeBotMassKg(bp, catalog, assets, gmfMassCache, &usesCb2);
                    if (massKg > 0.f) tier7 = classifyMass7(massKg);
                    if (tier7 < 0) tier7 = ra2::fallbackTierFromStockClass(stockCls);
                    metaCache[key] = {fsize, mtimeSec, name, stockCls, massKg, tier7, usesCb2};
                    cacheDirty = true;
                }
                // Skip blank/unbuilt Team HQ slots so players cannot launch empty bots in Exhibition.
                if (massKg <= 0.f) {
                    try {
                        if (!ra2::botHasChassisMesh(ra2::loadBotFile(fullPath))) continue;
                    } catch (const std::exception&) {
                        continue;
                    }
                }
                if (name.empty()) name = "Slot #" + std::to_string(sl + 1);
                teamHqBots.push_back({fullPath, name, name, stockCls, ti, sl, massKg, tier7, usesCb2});
            }
        }
        if (cacheDirty) saveBotMetaCache(botCachePath, metaCache);
    };
    auto refreshExhibitionRosters = [&]() {
        rescanCustomBots();
        refreshTeamHqBots();
        for (int i = 0; i < static_cast<int>(slots.size()); ++i) {
            if (slots[i].mode != 0 && !slots[i].path.empty()) syncSlotMeta(i);
        }
    };
    refreshTeamHqBots();
    auto scanImportCandidates = [&]() {
        importCandidates.clear();
        auto toLowerAscii = [](const std::string& s) {
            std::string out = s;
            std::transform(out.begin(), out.end(), out.begin(),
                           [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
            return out;
        };
        auto scanDir = [&](const fs::path& dir, const char* srcTag, bool recursive) {
            std::error_code ec;
            if (dir.empty() || !fs::is_directory(dir, ec)) return;
            auto addFile = [&](const fs::path& p) {
                std::string ext = toLowerAscii(ra2::safePathToString(p.extension()));
                if (ext != ".bot") return;
                const std::string fullStr = ra2::safePathToString(p);
                const std::string fname = ra2::safePathToString(p.filename());
                const std::string stem = ra2::safePathToString(p.stem());
                std::string bn = readBotName(fullStr);
                if (bn.empty()) bn = stem;
                importCandidates.push_back({bn, srcTag, fullStr, fname, stem, false});
            };
            if (recursive) {
                for (const auto& e : fs::recursive_directory_iterator(dir, ec)) {
                    if (e.is_regular_file(ec)) addFile(e.path());
                }
            } else {
                for (const auto& e : fs::directory_iterator(dir, ec)) {
                    if (e.is_regular_file(ec)) addFile(e.path());
                }
            }
        };
        scanDir(exeDir / "OpenRA2_Designs", "Exported", false);
        scanDir(fs::path(assets) / "Robot Designs", "Designs", true);
        std::sort(importCandidates.begin(), importCandidates.end(),
                  [&](const ImportBotCandidate& a, const ImportBotCandidate& b) {
                      const std::string la = toLowerAscii(a.label), lb = toLowerAscii(b.label);
                      if (la != lb) return la < lb;
                      return toLowerAscii(a.fileName) < toLowerAscii(b.fileName);
                  });
        std::map<std::string, int> labelCounts;
        for (const auto& c : importCandidates) ++labelCounts[toLowerAscii(c.label)];
        for (auto& c : importCandidates) {
            const std::string ll = toLowerAscii(c.label);
            c.showFileSuffix = !c.fileName.empty() && (ll != toLowerAscii(c.fileStem) || labelCounts[ll] > 1);
        }
        importSelIdx = 0;
        importListScroll = 0.f;
        clearImportPreview();
        refreshImportPreview();
    };

    struct WorkshopState {
        enum class Tab { Overview, Chassis, Components, Wiring, PaintShop, TestRobot };
        enum class ChassisSub { Main, Structure1, Structure2, Armor };
        enum class OutlineTool { Freeform, Circle, Rectangle };
        Tab tab = Tab::Overview;
        ChassisSub chassisSub = ChassisSub::Main;
        std::string botPath;
        int teamIdx = -1;
        int slotIdx = -1;
        std::string name;
        int stockClass = 0;
        float weightKg = 0.f;
        float orientation = 0.f;
        int armorId = 1;
        float armorWeight = 12.f;
        float armorStrength = 200.f;
        float chassisSurfaceArea = 0.f;
        float nonChassisMassKg = 0.f;
        bool armorDirty = false;
        float armorScroll = 0.f;
        bool applyArmorAppearance = true;
        bool chassisSkinDirty = false;
        bool confirmClearCompsModal = false;
        bool confirmAutoWireModal = false;
        bool angleLock10 = true;  // ON = 10 deg stock lock, OFF = 1 deg free rotation.
        bool mirrorX = false;
        bool mirrorZ = false;
        ra2::placer::MirroredPlacementGroup placeGroup{};
        bool hasGeometry = false;
        bool dirty = false;
        bool dragging = false;
        bool draggingRight = false;
        Vector2 pressPos{0.f, 0.f};
        bool pressMoved = false;
        float yaw = 35.f;
        float pitch = 22.f;
        float dist = 3.2f;
        Vector3 center{0.f, 0.25f, 0.f};
        float radius = 1.0f;
        std::vector<GpuPart> gpu;
        std::vector<uint8_t> thumbTga;
        Texture2D thumbTex{};
        RenderTexture2D viewportRt{};
        int vpW = 0, vpH = 0;
        // Cached bot & assembly for interactive component editing.
        ra2::Bot loadedBot;
        ra2::AssembledBot assembled;
        // Cached blueprint geometry from loaded bot (for editing).
        std::vector<ra2::BotPoint2> loadedBottomBp, loadedTopBp;
        float loadedChassisHeightM = ra2::chassis::kDefaultHeightM;
        // Structure Design editor state.
        OutlineTool sdTool = OutlineTool::Freeform;
        bool sdClosed = false;
        bool sdSnap = true;
        float sdCircleRadius = 200.f;
        float sdRectLength = 300.f;
        float sdRectWidth = 250.f;
        float sdHeightM = ra2::chassis::kDefaultHeightM;
        std::vector<ra2::BotPoint2> sdBottom, sdTop;
        int sdDragVert = -1;
        int sdSelVert = -1;
        std::string sdEditX, sdEditZ;
        std::string sdCoordError;
        bool sdPreviewDirty = true;
        bool sdDragHeight = false, sdDragRadius = false, sdDragLen = false, sdDragWid = false;
        std::vector<GpuPart> sdPreviewGpu;
        RenderTexture2D sdPreviewRt{};
        int sdRtW = 0, sdRtH = 0;
        float sdYaw = 35.f, sdPitch = 22.f, sdDist = 3.0f;
        Vector3 sdCenter{0.f, 0.25f, 0.f};
        float sdRadius = 1.0f;
        bool sdDraggingCam = false;
        double sdLastEdgeClickT = -10.0;
        // Components tab state.
        int compCat = 1;  // 1..6 (Power, Extenders, Mechanics, Wheels, Weapons, Extras)
        int compStripSel = -1;
        float compStripScroll = 0.f;
        bool compStripDragging = false;
        float compStripDragOffX = 0.f;
        int compStyleIdx = 0;
        bool compStyleDropdownOpen = false;
        float compStyleScroll = 0.f;
        bool compStyleScrollDrag = false;
        float compStyleScrollDragOffY = 0.f;
        std::string compActiveFile;
        std::shared_ptr<const ra2::GmfModel> compPreviewModel;
        std::vector<GpuPart> compPreviewGpu;
        std::vector<ra2::placer::AttachPointInfo> compPreviewAps;
        int compSelectedMountId = 1;
        float compPreviewMassKg = 0.f;
        RenderTexture2D compPreviewRt{};
        int cpRtW = 0, cpRtH = 0;
        float cpYaw = 35.f, cpPitch = 22.f, cpDist = 1.4f;
        Vector3 cpCenter{0.f, 0.f, 0.f};
        float cpRadius = 0.35f;
        bool cpDragging = false;
        bool cpPressLeft = false;
        Vector2 cpPressPos{0.f, 0.f};
        bool cpPressMoved = false;
        // Active placement ghost state.
        bool placingActive = false;
        float placeAngleDeg = 0.f;
        float placeAngleAccumDeg = 0.f;
        float placeHeightM = 0.f;
        float placeHeightAccumM = 0.f;
        ra2::Vec3 placePosXZ{0.f, 0.f, 0.f};
        bool placeHasPos = false;
        bool placeHasCandidate = false;
        ra2::BotComponent placeCandidate;
        ra2::Mat4 placeCandidateWorld{};
        ra2::placer::PlacementValidation placeValidation{};
        int placeSnapHostSlot = -1;
        // Selected already-placed component & adjustments state.
        int selPlacedComp = -1;
        bool dragBurstStart = false;
        bool dragBurstEnd = false;
        bool burstPreviewEnd = false;
        // Superstructure / subtree transform editor & 3D gizmo state.
        enum class GizmoAxis { None, MoveX, MoveY, MoveZ, MoveXZ, Rotate };
        GizmoAxis gizmoHoverAxis = GizmoAxis::None;
        GizmoAxis gizmoActiveAxis = GizmoAxis::None;
        ra2::placer::ComponentGizmoFrame gizmoFrame{};
        ra2::Vec3 gizmoOrigPosXZ{};
        float gizmoOrigHeight = 0.f;
        float gizmoOrigAngleDeg = 0.f;
        float gizmoStartParam = 0.f;
        ra2::Vec3 gizmoStartPlanePt{};
        ra2::Vec3 gizmoStartRotVec{};
        float gizmoStartMouseX = 0.f;
        ra2::placer::SubtreeTransformPreview gizmoPreview{};
        std::string compEditX, compEditY, compEditZ, compEditAng;
        int compEditSyncedIdx = -1;
        std::string compAlertMsg;
        float compAlertT = 0.f;
        // Wiring tab state.
        int wireSelCtrl = -1;
        int wireHoverComp = -1;
        bool wireDragging = false;
        int wireDragCtrlType = 0;
        int wireDragFromIdx = -1;
        Vector2 wireDragStartPos{0.f, 0.f};
        bool wireCtrlModalOpen = false;
        bool wireCtrlModalIsNew = false;
        int wireCtrlModalIdx = -1;
        int wireCtrlModalCol = 0;
        int wireCtrlModalRow = 0;
        int wireCtrlModalType = 2;
        std::string wireCtrlModalName;
        int wireCtrlModalKey0 = 0;
        int wireCtrlModalKey1 = 0;
        int wireCtrlCaptureSlot = -1;
        bool wireConnModalOpen = false;
        int wireConnCompIdx = -1;
        int wireConnCtrlIdx = -1;
        std::string wireConnAct0;
        std::string wireConnAct1;
        int wireConnDropOpen = -1;
        std::map<int, bool> wirePreviewSwitch;
        std::map<int, float> wirePreviewSignals;
        ra2::wiring::WiringPreviewPose wirePreviewPose;
        struct WireMotorVoice {
            bool isWeapon = false;
            std::string clip;
            ra2::audio::AudioEngine::LoopId loopId = ra2::audio::AudioEngine::kInvalidLoop;
            float curVol = 0.f;
            float curPitch = 1.f;
        };
        std::vector<WireMotorVoice> wireMotorVoices;
        // Paint Shop tab state.
        ra2::paint::PaintEffect paintEffect = ra2::paint::PaintEffect::ColorFill;
        bool paintEffectDropOpen = false;
        float paintHueU = 0.14f, paintSatV = 0.15f, paintLum = 0.5f;
        bool paintDraggingColor = false, paintDraggingLum = false, paintDraggingDecalSize = false;
        int paintTexSel = 0, paintSurfSel = 0, paintEdgeSel = 0, paintDecalSel = 0;
        float paintListScroll = 0.f;
        float paintDecalSize = 0.75f, paintDecalAngleDeg = 0.f;
        ra2::paint::ChassisPanelInfo paintPanels;
        ra2::paint::RgbaImage paintCanvas, paintPreviewCanvas;
        bool paintPreviewActive = false;
        int paintHoverPanel = -1;
        std::vector<ra2::paint::RgbaImage> paintUndoStack;
        std::string paintSelImgPath;
        ra2::paint::RgbaImage paintSelCpu;
        Texture2D paintSelTex{};
        std::string paintEdgePrevPath;
        Texture2D paintEdgePrevTex{};
        bool paintExportModalOpen = false;
        std::string paintExportName;
        bool paintExportCurrent = false;
        bool paintImportModalOpen = false;
        std::vector<ra2::paint::LibraryItem> paintCustomList;
        int paintImportSel = 0;
        float paintImportScroll = 0.f;
        std::string paintImportPrevPath;
        Texture2D paintImportPrevTex{};
        std::string paintStatusMsg;
        float paintStatusT = 0.f;
        // Test Robot tab state.
        bool testActive = false;
        int testObstacleIdx = 0; // 0=None, 1=Crates, 2=Blocks, 3=Barrels, 4=Cones, 5=Ramps
        RenderTexture2D testRt{};
        int testRtW = 0, testRtH = 0;
        bool testDraggingCam = false;
        struct SavedSlotRef {
            std::string path;
            int mode = 0;
            int team = 0;
            bool isAi = true;
            ra2::input::InputSource inputSource = ra2::input::InputSource::AI;
            int spawn = 0;
            bool loaded = false;
        };
        std::string testSavedArenaPath;
        MatchType testSavedMatchType = MatchType::Deathmatch;
        bool testSavedHazards = true;
        CamMode testSavedCamMode = CamMode::Orbit;
        int testSavedFocus = -1;
        float testSavedYaw = 35.f, testSavedPitch = 25.f, testSavedDist = 8.f;
        bool testSavedAutoOrbit = false;
        int testSavedTimeScaleIdx = 2;
        std::vector<SavedSlotRef> testSavedSlots;
        // Cheatbot2 & Component Freedom easter egg session state.
        bool cheatbotUnlocked = false;
        bool componentFreedomUnlocked = false;
        bool componentFreedom = false;
        float cheatFlashT = 0.f;
        std::string nameBeforeEdit;
    } ws;
    std::function<void()> exitTestRobotFn;
    auto stopWorkshopWiringAudio = [&]() {
        for (auto& v : ws.wireMotorVoices) {
            if (v.loopId != ra2::audio::AudioEngine::kInvalidLoop) {
                audio.destroyLoop(v.loopId);
            }
        }
        ws.wireMotorVoices.clear();
    };
    auto clearWorkshopGpu = [&]() {
        unloadGpuParts(ws.gpu);
        unloadGpuParts(ws.sdPreviewGpu);
        unloadGpuParts(ws.compPreviewGpu);
        ws.compPreviewModel.reset();
        ws.compPreviewAps.clear();
        ws.compActiveFile.clear();
        ws.placingActive = false;
        ws.placeHasPos = false;
        ws.placeSnapHostSlot = -1;
        ws.placeHasCandidate = false;
        ws.placeGroup = {};
        ws.selPlacedComp = -1;
        ws.burstPreviewEnd = false;
        ws.gizmoHoverAxis = WorkshopState::GizmoAxis::None;
        ws.gizmoActiveAxis = WorkshopState::GizmoAxis::None;
        ws.gizmoFrame = {};
        ws.gizmoPreview = {};
        ws.compEditX.clear();
        ws.compEditY.clear();
        ws.compEditZ.clear();
        ws.compEditAng.clear();
        ws.compEditSyncedIdx = -1;
        ws.confirmClearCompsModal = false;
        ws.confirmAutoWireModal = false;
        ws.compStyleDropdownOpen = false;
        ws.compStyleScroll = 0.f;
        ws.compStyleScrollDrag = false;
        ws.compStripDragging = false;
        ws.wireSelCtrl = -1;
        ws.wireHoverComp = -1;
        ws.wireDragging = false;
        ws.wireDragCtrlType = 0;
        ws.wireDragFromIdx = -1;
        ws.wireCtrlModalOpen = false;
        ws.wireCtrlCaptureSlot = -1;
        ws.wireConnModalOpen = false;
        ws.sdSelVert = -1;
        ws.sdEditX.clear();
        ws.sdEditZ.clear();
        ws.sdCoordError.clear();
        ws.paintEffectDropOpen = false;
        ws.paintDraggingColor = false;
        ws.paintDraggingLum = false;
        ws.paintDraggingDecalSize = false;
        ws.paintPreviewActive = false;
        ws.paintHoverPanel = -1;
        ws.paintPanels = {};
        ws.paintCanvas = {};
        ws.paintPreviewCanvas = {};
        ws.paintUndoStack.clear();
        ws.paintSelImgPath.clear();
        ws.paintSelCpu = {};
        if (ws.paintSelTex.id) { UnloadTexture(ws.paintSelTex); ws.paintSelTex = {}; }
        ws.paintEdgePrevPath.clear();
        if (ws.paintEdgePrevTex.id) { UnloadTexture(ws.paintEdgePrevTex); ws.paintEdgePrevTex = {}; }
        ws.paintExportModalOpen = false;
        ws.paintImportModalOpen = false;
        ws.paintCustomList.clear();
        ws.paintImportPrevPath.clear();
        if (ws.paintImportPrevTex.id) { UnloadTexture(ws.paintImportPrevTex); ws.paintImportPrevTex = {}; }
        ws.paintStatusMsg.clear();
        ws.paintStatusT = 0.f;
        ws.wireConnDropOpen = -1;
        ws.wirePreviewSwitch.clear();
        ws.wirePreviewSignals.clear();
        ws.wirePreviewPose.reset();
        stopWorkshopWiringAudio();
        if (ws.thumbTex.id) { UnloadTexture(ws.thumbTex); ws.thumbTex = {}; }
        if (ws.testRt.id) { UnloadRenderTexture(ws.testRt); ws.testRt = {}; ws.testRtW = ws.testRtH = 0; }
    unloadSplitRts();
        ws.thumbTga.clear();
        ws.hasGeometry = false;
    };
    auto showCompAlert = [&](const std::string& msg) {
        ws.compAlertMsg = msg;
        ws.compAlertT = 3.0f;
    };
    auto loadComponentPreview = [&](const std::string& canonicalFile, bool preserveOrbit = false) {
        unloadGpuParts(ws.compPreviewGpu);
        ws.compPreviewModel.reset();
        ws.compPreviewAps.clear();
        ws.compPreviewMassKg = 0.f;
        ws.compActiveFile = canonicalFile;
        if (canonicalFile.empty() || assets.empty()) return;
        const std::string relGmf = catalog.modelFor(canonicalFile);
        if (relGmf.empty()) return;
        const std::string fullPath = (fs::path(assets) / "Components" / relGmf).string();
        try {
            auto mdl = std::make_shared<ra2::GmfModel>(loadGmfFile(fullPath));
            ws.compPreviewModel = mdl;
            ws.compPreviewAps = ra2::placer::listAttachPoints(*mdl);
            ws.compSelectedMountId = ra2::placer::defaultMountId(*mdl, ws.componentFreedom);
            const ComponentStats* cst = catalog.statsFor(canonicalFile);
            ws.compPreviewMassKg = ra2::placer::computeGmfComponentMassKg(*mdl, cst);
            wsGmfMassCache[fullPath] = buildGmfRootMassEntry(*mdl);

            Vec3 bbMin{1e9f, 1e9f, 1e9f}, bbMax{-1e9f, -1e9f, -1e9f};
            const std::string previewContact = cst ? cst->contactMesh : std::string();
            auto accumulateBounds = [&](bool onlyVisible) {
                for (const GmfObject& o : mdl->objects) {
                    if ((o.type != 2 && o.type != 24) || o.mesh.verts.empty()) continue;
                    if (onlyVisible) {
                        std::string low = o.name;
                        std::transform(low.begin(), low.end(), low.begin(),
                                       [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
                        if (debugKind(*mdl, o, low, false, previewContact) != 0) continue;
                    }
                    const Mat4 objTm = mdl->resolveObjectTm(o);
                    for (const Vec3& v : o.mesh.verts) {
                        const Vec3 wp = transformPt(objTm, v);
                        bbMin = {std::min(bbMin.x, wp.x), std::min(bbMin.y, wp.y), std::min(bbMin.z, wp.z)};
                        bbMax = {std::max(bbMax.x, wp.x), std::max(bbMax.y, wp.y), std::max(bbMax.z, wp.z)};
                    }
                }
            };
            accumulateBounds(true);
            if (!(bbMin.x < bbMax.x)) accumulateBounds(false);
            if (bbMin.x < bbMax.x) {
                ws.cpCenter = {(bbMin.x + bbMax.x) * 0.5f, (bbMin.y + bbMax.y) * 0.5f, -(bbMin.z + bbMax.z) * 0.5f};
                const float hx = (bbMax.x - bbMin.x) * 0.5f;
                const float hy = (bbMax.y - bbMin.y) * 0.5f;
                const float hz = (bbMax.z - bbMin.z) * 0.5f;
                ws.cpRadius = std::max(0.12f, std::sqrt(hx * hx + hy * hy + hz * hz));
                if (!preserveOrbit) {
                    ws.cpYaw = 35.f;
                    ws.cpPitch = 22.f;
                    ws.cpDist = std::max(0.45f, ws.cpRadius * 2.9f);
                }
            }
            if (shader.id != 0) {
                PlacedPart idPart;
                idPart.componentIndex = 0;
                idPart.modelPath = fullPath;
                idPart.model = mdl;
                idPart.world = Mat4{};
                const std::string modelDir = fs::path(fullPath).parent_path().string();
                uploadGmfModel(*mdl, modelDir, assets, shader, idPart.world, ws.compPreviewGpu,
                               nullptr, &idPart, nullptr, nullptr, nullptr, false,
                               nullptr, nullptr, cst ? cst->prismaticBody : std::string(),
                               nullptr, cst ? cst->attachingMesh : std::string(),
                               cst ? cst->contactMesh : std::string());
            }
        } catch (const std::exception& e) {
            std::fprintf(stderr, "component preview load failed for %s: %s\n", canonicalFile.c_str(), e.what());
        }
    };
    auto rebuildWorkshopGpuFromBot = [&](bool recenterCamera, bool resetLivePose = true) {
        unloadGpuParts(ws.gpu);
        ws.assembled = {};
        if (resetLivePose) ws.wirePreviewPose.reset();
        ws.hasGeometry = ra2::botHasChassisMesh(ws.loadedBot);
        if (!ws.hasGeometry) {
            ws.weightKg = 0.f;
            ws.nonChassisMassKg = 0.f;
            return;
        }
        float totalMass = 0.f;
        float chassisMass = 0.f;
        for (const BotComponent& bc : ws.loadedBot.components) {
            if (bc.type == "Chassis") {
                const float cm = (bc.armorWeight > 0.f && bc.surfaceArea > 0.f) ? (bc.armorWeight * bc.surfaceArea) : 30.f;
                chassisMass += cm;
                totalMass += cm;
                continue;
            }
            const std::string relGmf = catalog.modelFor(bc.file);
            if (!relGmf.empty()) {
                const ComponentStats* st = catalog.statsFor(bc.file);
                const std::string master = (st && !st->masterBody.empty()) ? st->masterBody : catalog.masterFor(bc.file);
                totalMass += componentMassCached((fs::path(assets) / "Components" / relGmf).string(),
                                                 master, st ? st->massOverride : 0.f, wsGmfMassCache);
            }
        }
        ws.weightKg = totalMass;
        ws.nonChassisMassKg = std::max(0.f, totalMass - chassisMass);
        ws.stockClass = (ws.weightKg < 249.f) ? 0 : (ws.weightKg < 399.f) ? 1 : 2;

        // When previewing a BurstMotor's "Range of motion end", assemble from a temp copy rotated to burstStart + burstEnd.
        if (ws.burstPreviewEnd && ws.selPlacedComp >= 1 &&
            ws.selPlacedComp < static_cast<int>(ws.loadedBot.components.size()) &&
            ws.loadedBot.components[ws.selPlacedComp].type == "BurstMotor") {
            ra2::Bot previewBot = ws.loadedBot;
            previewBot.components[ws.selPlacedComp].burstStart += previewBot.components[ws.selPlacedComp].burstEnd;
            ws.assembled = assembleBot(previewBot, catalog, assets + "/Components");
        } else {
            ws.assembled = assembleBot(ws.loadedBot, catalog, assets + "/Components");
        }
        Vec3 bbMin{1e9f, 1e9f, 1e9f}, bbMax{-1e9f, -1e9f, -1e9f};
        for (const PlacedPart& p : ws.assembled.parts) {
            const BotComponent& comp = ws.loadedBot.components[p.componentIndex];
            if (!p.model) {
                if (!comp.hasMesh || comp.mesh.points.empty()) continue;
                const BotMesh& bm = comp.mesh;
                for (const Vec3& v : bm.points) {
                    bbMin = {std::min(bbMin.x, v.x), std::min(bbMin.y, v.y), std::min(bbMin.z, v.z)};
                    bbMax = {std::max(bbMax.x, v.x), std::max(bbMax.y, v.y), std::max(bbMax.z, v.z)};
                }
                if (shader.id == 0) continue;
                const int rawTriCount = static_cast<int>(bm.indices.size() / 3);
                Mesh m = newMesh(rawTriCount);
                for (size_t tri = 0; tri + 2 < bm.indices.size(); tri += 3) {
                    int idx[3] = {bm.indices[tri], bm.indices[tri + 1], bm.indices[tri + 2]};
                    const Vec3 &p0 = bm.points[idx[0]], &p1 = bm.points[idx[1]], &p2 = bm.points[idx[2]];
                    const Vec3 e1{p1.x - p0.x, p1.y - p0.y, p1.z - p0.z};
                    const Vec3 e2{p2.x - p0.x, p2.y - p0.y, p2.z - p0.z};
                    const Vec3 cr{e1.y * e2.z - e1.z * e2.y, e1.z * e2.x - e1.x * e2.z, e1.x * e2.y - e1.y * e2.x};
                    const Vec3 &n0 = bm.normals[idx[0]], &n1 = bm.normals[idx[1]], &n2 = bm.normals[idx[2]];
                    const Vec3 navg{n0.x + n1.x + n2.x, n0.y + n1.y + n2.y, n0.z + n1.z + n2.z};
                    if (cr.x * navg.x + cr.y * navg.y + cr.z * navg.z > 0.f) std::swap(idx[1], idx[2]);
                    for (int c = 0; c < 3; ++c) {
                        const size_t k = tri + c;
                        const int v = idx[c];
                        m.vertices[k * 3] = bm.points[v].x;
                        m.vertices[k * 3 + 1] = bm.points[v].y;
                        m.vertices[k * 3 + 2] = bm.points[v].z;
                        m.normals[k * 3] = bm.normals[v].x;
                        m.normals[k * 3 + 1] = bm.normals[v].y;
                        m.normals[k * 3 + 2] = bm.normals[v].z;
                        m.texcoords[k * 2] = bm.uvs[v * 2];
                        m.texcoords[k * 2 + 1] = bm.uvs[v * 2 + 1];
                    }
                }
                UploadMesh(&m, false);
                GpuPart g;
                g.model = LoadModelFromMesh(m);
                g.model.materials[0].shader = shader;
                if (!comp.chassisTga.empty()) {
                    g.tex = textureFromTga(comp.chassisTga, true);
                    g.ownsTex = true;
                    g.model.materials[0].maps[MATERIAL_MAP_DIFFUSE].texture = g.tex;
                }
                g.isChassis = true;
                g.comp = p.componentIndex;
                ws.gpu.push_back(g);
                continue;
            }
            const ComponentStats* ust = catalog.statsFor(comp.file);
            const bool isSmartZone = comp.type == "SmartZone" || (ust && ust->base == "SmartZone");
            if (isSmartZone) continue;
            const std::string modelDir = fs::path(p.modelPath).parent_path().string();
            const size_t before = ws.gpu.size();
            uploadGmfModel(*p.model, modelDir, assets, shader, p.world, ws.gpu,
                           nullptr, &p, nullptr, nullptr, nullptr, false,
                           nullptr, nullptr, ust ? ust->prismaticBody : std::string(),
                           nullptr, ust ? ust->attachingMesh : std::string(),
                           ust ? ust->contactMesh : std::string());
            for (size_t gi = before; gi < ws.gpu.size(); ++gi) {
                ws.gpu[gi].comp = p.componentIndex;
            }
            for (const GmfObject& o : p.model->objects) {
                if (o.type != 2 || o.mesh.verts.empty()) continue;
                const Mat4 ow = p.objectWorld(o);
                for (const Vec3& v : o.mesh.verts) {
                    const Vec3 wp = transformPt(ow, v);
                    bbMin = {std::min(bbMin.x, wp.x), std::min(bbMin.y, wp.y), std::min(bbMin.z, wp.z)};
                    bbMax = {std::max(bbMax.x, wp.x), std::max(bbMax.y, wp.y), std::max(bbMax.z, wp.z)};
                }
            }
        }
        if (recenterCamera && bbMin.x < bbMax.x) {
            ws.center = {(bbMin.x + bbMax.x) * 0.5f, (bbMin.y + bbMax.y) * 0.5f, -(bbMin.z + bbMax.z) * 0.5f};
            const float hx = (bbMax.x - bbMin.x) * 0.5f;
            const float hy = (bbMax.y - bbMin.y) * 0.5f;
            const float hz = (bbMax.z - bbMin.z) * 0.5f;
            ws.radius = std::max(0.6f, std::sqrt(hx * hx + hy * hy + hz * hz));
            ws.dist = std::max(2.6f, ws.radius * 2.8f);
        }
        if (!resetLivePose) {
            ws.wirePreviewPose.repreparePreservingPose(ws.loadedBot, ws.assembled, catalog);
        }
    };
    auto saveWorkshopOverviewIfDirty = [&]() {
        if (!ws.dirty || ws.botPath.empty()) return;
        const std::vector<uint8_t>* thumbPtr = ws.thumbTga.empty() ? nullptr : &ws.thumbTga;
        const ra2::BotArmorSpec armorSpec{ws.armorId, ws.armorWeight, ws.armorStrength};
        const ra2::BotArmorSpec* armorPtr = ws.armorDirty ? &armorSpec : nullptr;
        const std::vector<uint8_t>* skinPtr =
            (ws.chassisSkinDirty && !ws.loadedBot.components.empty() && !ws.loadedBot.components[0].chassisTga.empty())
                ? &ws.loadedBot.components[0].chassisTga
                : nullptr;
        ws.loadedBot.orientation = ws.orientation;
        if (ra2::updateBotOverviewFile(ws.botPath, ws.name, ws.stockClass, ws.orientation, thumbPtr, armorPtr, skinPtr)) {
            invalidateBotThumb(ws.botPath);
            ws.dirty = false;
            ws.armorDirty = false;
            ws.chassisSkinDirty = false;
        }
    };
    auto showPaintStatus = [&](const std::string& msg) {
        ws.paintStatusMsg = msg;
        ws.paintStatusT = 3.5f;
    };
    auto uploadPaintCanvasToGpu = [&](const ra2::paint::RgbaImage& img) {
        if (headless || img.empty()) return;
        for (GpuPart& g : ws.gpu) {
            if (!g.isChassis) continue;
            if (g.tex.id != 0 && g.ownsTex && g.tex.width == img.w && g.tex.height == img.h) {
                UpdateTexture(g.tex, img.px.data());
            } else {
                if (g.ownsTex && g.tex.id != 0) UnloadTexture(g.tex);
                void* copyPx = MemAlloc(img.px.size());
                std::memcpy(copyPx, img.px.data(), img.px.size());
                Image rimg{copyPx, img.w, img.h, 1, PIXELFORMAT_UNCOMPRESSED_R8G8B8A8};
                g.tex = LoadTextureFromImage(rimg);
                UnloadImage(rimg);
                if (g.tex.id) SetTextureFilter(g.tex, TEXTURE_FILTER_BILINEAR);
                g.ownsTex = true;
                g.model.materials[0].maps[MATERIAL_MAP_DIFFUSE].texture = g.tex;
            }
            break;
        }
    };
    auto initWorkshopPaintState = [&](bool clearUndo) {
        if (ws.loadedBot.components.empty() || ws.loadedBot.components[0].type != "Chassis") {
            ws.paintPanels = {};
            ws.paintCanvas = {};
            ws.paintPreviewActive = false;
            ws.paintHoverPanel = -1;
            if (clearUndo) ws.paintUndoStack.clear();
            return;
        }
        ws.paintPanels = ra2::paint::buildChassisPanels(ws.loadedBot.components[0]);
        ws.paintCanvas = ra2::paint::loadChassisCanvas(ws.loadedBot.components[0].chassisTga);
        ws.paintPreviewActive = false;
        ws.paintHoverPanel = -1;
        if (clearUndo) ws.paintUndoStack.clear();
    };
    auto pushPaintUndo = [&]() {
        if (ws.paintCanvas.empty()) return;
        if (ws.paintUndoStack.size() >= 20u) {
            ws.paintUndoStack.erase(ws.paintUndoStack.begin());
        }
        ws.paintUndoStack.push_back(ws.paintCanvas);
    };
    auto commitPaintCanvasToBot = [&]() {
        if (ws.loadedBot.components.empty() || ws.loadedBot.components[0].type != "Chassis") return;
        ws.loadedBot.components[0].chassisTga = ra2::paint::encodeChassisTga(ws.paintCanvas);
        ws.paintPreviewActive = false;
        ws.chassisSkinDirty = true;
        ws.dirty = true;
        uploadPaintCanvasToGpu(ws.paintCanvas);
        saveWorkshopOverviewIfDirty();
    };
    auto loadPaintSelTexture = [&](const std::string& path) {
        if (ws.paintSelImgPath == path) return;
        ws.paintSelImgPath = path;
        ws.paintSelCpu = {};
        if (ws.paintSelTex.id) { UnloadTexture(ws.paintSelTex); ws.paintSelTex = {}; }
        if (path.empty()) return;
        if (ra2::paint::loadImageFile(path, ws.paintSelCpu) && !ws.paintSelCpu.empty() && !headless) {
            void* copyPx = MemAlloc(ws.paintSelCpu.px.size());
            std::memcpy(copyPx, ws.paintSelCpu.px.data(), ws.paintSelCpu.px.size());
            Image rimg{copyPx, ws.paintSelCpu.w, ws.paintSelCpu.h, 1, PIXELFORMAT_UNCOMPRESSED_R8G8B8A8};
            ws.paintSelTex = LoadTextureFromImage(rimg);
            UnloadImage(rimg);
            if (ws.paintSelTex.id) SetTextureFilter(ws.paintSelTex, TEXTURE_FILTER_BILINEAR);
        }
    };
    auto loadPaintEdgePreview = [&](const std::string& path) {
        if (ws.paintEdgePrevPath == path) return;
        ws.paintEdgePrevPath = path;
        if (ws.paintEdgePrevTex.id) { UnloadTexture(ws.paintEdgePrevTex); ws.paintEdgePrevTex = {}; }
        if (path.empty() || headless) return;
        ra2::paint::RgbaImage img;
        if (ra2::paint::loadImageFile(path, img) && !img.empty()) {
            void* copyPx = MemAlloc(img.px.size());
            std::memcpy(copyPx, img.px.data(), img.px.size());
            Image rimg{copyPx, img.w, img.h, 1, PIXELFORMAT_UNCOMPRESSED_R8G8B8A8};
            ws.paintEdgePrevTex = LoadTextureFromImage(rimg);
            UnloadImage(rimg);
            if (ws.paintEdgePrevTex.id) SetTextureFilter(ws.paintEdgePrevTex, TEXTURE_FILTER_BILINEAR);
        }
    };
    auto loadPaintImportPreview = [&](const std::string& path) {
        if (ws.paintImportPrevPath == path) return;
        ws.paintImportPrevPath = path;
        if (ws.paintImportPrevTex.id) { UnloadTexture(ws.paintImportPrevTex); ws.paintImportPrevTex = {}; }
        if (path.empty() || headless) return;
        ra2::paint::RgbaImage img;
        if (ra2::paint::loadImageFile(path, img) && !img.empty()) {
            void* copyPx = MemAlloc(img.px.size());
            std::memcpy(copyPx, img.px.data(), img.px.size());
            Image rimg{copyPx, img.w, img.h, 1, PIXELFORMAT_UNCOMPRESSED_R8G8B8A8};
            ws.paintImportPrevTex = LoadTextureFromImage(rimg);
            UnloadImage(rimg);
            if (ws.paintImportPrevTex.id) SetTextureFilter(ws.paintImportPrevTex, TEXTURE_FILTER_BILINEAR);
        }
    };
    auto loadWorkshopBot = [&](const std::string& path, int tIdx, int sIdx) {
        if (ws.testActive && exitTestRobotFn) exitTestRobotFn();
        clearWorkshopGpu();
        ws.tab = WorkshopState::Tab::Overview;
        ws.chassisSub = WorkshopState::ChassisSub::Main;
        ws.botPath = path;
        ws.teamIdx = tIdx;
        ws.slotIdx = sIdx;
        ws.name.clear();
        ws.stockClass = 0;
        ws.weightKg = 0.f;
        ws.orientation = 0.f;
        ws.armorId = 1;
        ws.armorWeight = 12.f;
        ws.armorStrength = 200.f;
        ws.chassisSurfaceArea = 0.f;
        ws.nonChassisMassKg = 0.f;
        ws.armorDirty = false;
        ws.armorScroll = 0.f;
        ws.chassisSkinDirty = false;
        ws.dirty = false;
        ws.dragging = false;
        ws.draggingRight = false;
        ws.yaw = 35.f;
        ws.pitch = 22.f;
        ws.dist = 3.2f;
        ws.center = {0.f, 0.25f, 0.f};
        ws.radius = 1.0f;
        ws.loadedBot = {};
        ws.assembled = {};
        ws.compCat = 1;
        ws.compStripSel = -1;
        ws.compStripScroll = 0.f;
        ws.compStripDragging = false;
        ws.compStyleIdx = 0;
        ws.compStyleDropdownOpen = false;
        ws.compStyleScroll = 0.f;
        ws.compStyleScrollDrag = false;
        ws.compStripDragging = false;
        ws.placingActive = false;
        ws.placeHasPos = false;
        ws.placeSnapHostSlot = -1;
        ws.placeHasCandidate = false;
        ws.placeGroup = {};
        ws.selPlacedComp = -1;
        ws.burstPreviewEnd = false;
        ws.gizmoHoverAxis = WorkshopState::GizmoAxis::None;
        ws.gizmoActiveAxis = WorkshopState::GizmoAxis::None;
        ws.gizmoFrame = {};
        ws.gizmoPreview = {};
        ws.compEditX.clear();
        ws.compEditY.clear();
        ws.compEditZ.clear();
        ws.compEditAng.clear();
        ws.compEditSyncedIdx = -1;
        ws.confirmClearCompsModal = false;
        ws.confirmAutoWireModal = false;
        try {
            ws.loadedBot = loadBotFile(path);
            ws.name = ws.loadedBot.name;
            ws.nameBeforeEdit = ws.name;
            ws.stockClass = ws.loadedBot.weightClass;
            ws.orientation = ws.loadedBot.orientation;
            ws.thumbTga = ws.loadedBot.thumbTga;
            for (const BotComponent& bc : ws.loadedBot.components) {
                if (bc.type == "Chassis") {
                    ws.armorId = bc.armorId;
                    ws.armorWeight = bc.armorWeight > 0.f ? bc.armorWeight : 12.f;
                    ws.armorStrength = bc.armorStrength > 0.f ? bc.armorStrength : 200.f;
                    ws.chassisSurfaceArea = bc.surfaceArea;
                    ws.loadedBottomBp = bc.bottomPlate;
                    ws.loadedTopBp = bc.topPlate;
                    ws.loadedChassisHeightM = bc.chassisHeight > 0.f ? bc.chassisHeight : ra2::chassis::kDefaultHeightM;
                    break;
                }
            }
            if (!headless && !ws.thumbTga.empty() && ws.thumbTga.size() >= 18) {
                ws.thumbTex = textureFromTga(ws.thumbTga, true);
            }
            rebuildWorkshopGpuFromBot(true);
            initWorkshopPaintState(true);
        } catch (const std::exception& e) {
            std::fprintf(stderr, "workshop load failed for %s: %s\n", path.c_str(), e.what());
        }
    };
    auto openStructureDesign = [&]() {
        ws.sdTool = WorkshopState::OutlineTool::Freeform;
        ws.sdDragVert = -1;
        ws.sdCoordError.clear();
        ws.sdDragHeight = ws.sdDragRadius = ws.sdDragLen = ws.sdDragWid = false;
        ws.sdDraggingCam = false;
        ws.sdYaw = 35.f;
        ws.sdPitch = 22.f;
        if (ws.hasGeometry && ws.loadedBottomBp.size() >= 3) {
            ws.sdBottom = ws.loadedBottomBp;
            ws.sdTop = (ws.loadedTopBp.size() == ws.loadedBottomBp.size()) ? ws.loadedTopBp : ws.loadedBottomBp;
            ws.sdHeightM = std::clamp(ws.loadedChassisHeightM, ra2::chassis::kMinHeightM, ra2::chassis::kMaxHeightM);
            ws.sdClosed = true;
            ws.sdSelVert = 0;
            ws.sdEditX = TextFormat("%.0f", ws.sdBottom[0].x);
            ws.sdEditZ = TextFormat("%.0f", ws.sdBottom[0].y);
        } else {
            ws.sdBottom.clear();
            ws.sdTop.clear();
            ws.sdHeightM = ra2::chassis::kDefaultHeightM;
            ws.sdCircleRadius = 200.f;
            ws.sdRectLength = 300.f;
            ws.sdRectWidth = 250.f;
            ws.sdClosed = false;
            ws.sdSelVert = -1;
            ws.sdEditX.clear();
            ws.sdEditZ.clear();
        }
        ws.sdPreviewDirty = true;
        ws.chassisSub = WorkshopState::ChassisSub::Structure1;
    };
    auto rebuildStructurePreviewGpu = [&]() {
        unloadGpuParts(ws.sdPreviewGpu);
        ws.sdPreviewDirty = false;
        if (!ws.sdClosed || ws.sdBottom.size() < 3 || ws.sdTop.size() != ws.sdBottom.size()) return;
        ra2::chassis::BuiltChassis built;
        if (!ra2::chassis::buildChassisGeometry(ws.sdBottom, ws.sdTop, ws.sdHeightM, built)) return;
        if (shader.id == 0 || built.mesh.indices.size() < 3) return;
        const int triCount = static_cast<int>(built.mesh.indices.size() / 3);
        Mesh m = newMesh(triCount);
        Vec3 bbMin{1e9f, 1e9f, 1e9f}, bbMax{-1e9f, -1e9f, -1e9f};
        for (size_t tri = 0; tri + 2 < built.mesh.indices.size(); tri += 3) {
            int idx[3] = {built.mesh.indices[tri], built.mesh.indices[tri + 1], built.mesh.indices[tri + 2]};
            const Vec3 &p0 = built.mesh.points[idx[0]], &p1 = built.mesh.points[idx[1]], &p2 = built.mesh.points[idx[2]];
            const Vec3 e1{p1.x - p0.x, p1.y - p0.y, p1.z - p0.z};
            const Vec3 e2{p2.x - p0.x, p2.y - p0.y, p2.z - p0.z};
            const Vec3 cr{e1.y * e2.z - e1.z * e2.y, e1.z * e2.x - e1.x * e2.z, e1.x * e2.y - e1.y * e2.x};
            const Vec3 &n0 = built.mesh.normals[idx[0]], &n1 = built.mesh.normals[idx[1]], &n2 = built.mesh.normals[idx[2]];
            const Vec3 navg{n0.x + n1.x + n2.x, n0.y + n1.y + n2.y, n0.z + n1.z + n2.z};
            if (cr.x * navg.x + cr.y * navg.y + cr.z * navg.z > 0.f) std::swap(idx[1], idx[2]);
            for (int c = 0; c < 3; ++c) {
                const size_t k = tri + c;
                const int v = idx[c];
                const Vec3& pt = built.mesh.points[v];
                m.vertices[k * 3] = pt.x;
                m.vertices[k * 3 + 1] = pt.y;
                m.vertices[k * 3 + 2] = pt.z;
                m.normals[k * 3] = built.mesh.normals[v].x;
                m.normals[k * 3 + 1] = built.mesh.normals[v].y;
                m.normals[k * 3 + 2] = built.mesh.normals[v].z;
                m.texcoords[k * 2] = built.mesh.uvs[v * 2];
                m.texcoords[k * 2 + 1] = built.mesh.uvs[v * 2 + 1];
                bbMin = {std::min(bbMin.x, pt.x), std::min(bbMin.y, pt.y), std::min(bbMin.z, pt.z)};
                bbMax = {std::max(bbMax.x, pt.x), std::max(bbMax.y, pt.y), std::max(bbMax.z, pt.z)};
            }
        }
        UploadMesh(&m, false);
        GpuPart g;
        g.model = LoadModelFromMesh(m);
        g.model.materials[0].shader = shader;
        g.model.materials[0].maps[MATERIAL_MAP_DIFFUSE].texture =
            Texture2D{rlGetTextureIdDefault(), 1, 1, 1, PIXELFORMAT_UNCOMPRESSED_R8G8B8A8};
        g.model.materials[0].maps[MATERIAL_MAP_DIFFUSE].color = WHITE;
        g.isChassis = true;
        ws.sdPreviewGpu.push_back(g);
        if (bbMin.x < bbMax.x) {
            ws.sdCenter = {(bbMin.x + bbMax.x) * 0.5f, (bbMin.y + bbMax.y) * 0.5f, -(bbMin.z + bbMax.z) * 0.5f};
            const float hx = (bbMax.x - bbMin.x) * 0.5f;
            const float hy = (bbMax.y - bbMin.y) * 0.5f;
            const float hz = (bbMax.z - bbMin.z) * 0.5f;
            ws.sdRadius = std::max(0.25f, std::sqrt(hx * hx + hy * hy + hz * hz));
            if (ws.sdDist < ws.sdRadius * 1.1f || ws.sdDist > ws.sdRadius * 7.f) {
                ws.sdDist = std::max(1.2f, ws.sdRadius * 3.0f);
            }
        }
    };
    auto commitStructureDesign = [&]() -> bool {
        if (!ws.sdClosed) return false;
        std::string err;
        ra2::chassis::BuiltChassis built;
        if (!ra2::chassis::buildChassisGeometry(ws.sdBottom, ws.sdTop, ws.sdHeightM, built, &err)) {
            showHqToast(err.empty() ? "Invalid chassis outline" : err);
            return false;
        }
        saveWorkshopOverviewIfDirty();
        const float estWeight = ws.nonChassisMassKg + ws.armorWeight * built.surfaceArea;
        const int newCls = (estWeight < 249.f) ? 0 : (estWeight < 399.f) ? 1 : 2;
        const ra2::BotArmorSpec armorSpec{ws.armorId, ws.armorWeight, ws.armorStrength};
        if (!ra2::saveBotChassisStructureFile(ws.botPath, ws.sdBottom, ws.sdTop, ws.sdHeightM, armorSpec, newCls)) {
            showHqToast("Failed to save chassis");
            return false;
        }
        const int keepTeam = ws.teamIdx;
        const int keepSlot = ws.slotIdx;
        const std::string keepPath = ws.botPath;
        loadWorkshopBot(keepPath, keepTeam, keepSlot);
        ws.tab = WorkshopState::Tab::Chassis;
        ws.chassisSub = WorkshopState::ChassisSub::Main;
        refreshHqSlotViews();
        showHqToast("Chassis saved");
        return true;
    };
    auto lower = [](std::string s) {
        std::transform(s.begin(), s.end(), s.begin(), [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
        return s;
    };
    auto bodyFor = [&](int slot, const GpuPart& g) -> ra2::sim::BodyId {
        if (slot < 0 || slot >= static_cast<int>(sim.size())) return ra2::sim::kInvalidBody;
        const auto& st = sim[slot];
        const int comp = g.comp;
        if (comp < 0 || comp >= static_cast<int>(st.bodyOfComp.size())) return st.dropBody;
        int idx = (g.onAxle && st.axleIdx[comp] >= 0) ? st.axleIdx[comp] : st.bodyOfComp[comp];
        if (g.steerHub >= 0) {
            auto it = st.steerBodyIdx.find({comp, g.steerHub});
            if (it != st.steerBodyIdx.end() && it->second >= 0) idx = it->second;
        }
        return (idx >= 0 && idx < static_cast<int>(st.simBodies.size())) ? st.simBodies[idx] : st.dropBody;
    };
    // Placeholder tuning (see ENGINE_SPEC): motor torque limit = gain * kTorqueScale, speed in rad/s, sign flips the spin sense.
    // Magic Mobility tuning: push force per wheel = motor power (gain) * driveScale; the push fades out near maxSpeed.
    float torqueScale = 70.f, motorSign = -1.f, maxSpeed = 24.f, burstTorqueScale = 1.08f, wheelDriveScale = 2.f, pistonForceScale = 50.f;
    if (const char* e = std::getenv("RA2_TORQUE")) torqueScale = static_cast<float>(std::atof(e));
    if (const char* e = std::getenv("RA2_MAXSPEED")) maxSpeed = static_cast<float>(std::atof(e));
    if (const char* e = std::getenv("RA2_MOTORSIGN")) motorSign = static_cast<float>(std::atof(e));
    if (const char* e = std::getenv("RA2_BURST_TORQUE")) burstTorqueScale = static_cast<float>(std::atof(e));
    if (const char* e = std::getenv("RA2_DRIVE_SCALE")) wheelDriveScale = static_cast<float>(std::atof(e));
    if (const char* e = std::getenv("RA2_PISTON_FORCE")) pistonForceScale = static_cast<float>(std::atof(e));
    auto flushChassisMesh = [&](Slot& s) {
        if (headless || s.chassisGpuIdx < 0 || s.chassisGpuIdx >= static_cast<int>(s.gpu.size())) {
            s.chassisDeform.dirty = false;
            return;
        }
        Model& mdl = s.gpu[s.chassisGpuIdx].model;
        if (mdl.meshCount <= 0) {
            s.chassisDeform.dirty = false;
            return;
        }
        Mesh& mesh = mdl.meshes[0];
        if (!mesh.vertices || !mesh.normals || mesh.vertexCount < 3) {
            s.chassisDeform.dirty = false;
            return;
        }
        s.chassisDeform.writeToMesh(mesh.vertices, mesh.normals, mesh.vertexCount);
        UpdateMeshBuffer(mesh, RL_DEFAULT_SHADER_ATTRIB_LOCATION_POSITION,
                         mesh.vertices, mesh.vertexCount * 3 * static_cast<int>(sizeof(float)), 0);
        UpdateMeshBuffer(mesh, RL_DEFAULT_SHADER_ATTRIB_LOCATION_NORMAL,
                         mesh.normals, mesh.vertexCount * 3 * static_cast<int>(sizeof(float)), 0);
        s.chassisDeform.dirty = false;
    };
    std::vector<std::uint8_t> decalPatchScratch;
    auto flushChassisDecalTex = [&](Slot& s) {
        if (headless || s.chassisGpuIdx < 0 || s.chassisGpuIdx >= static_cast<int>(s.gpu.size())) {
            s.chassisDecals.clearDirtyRect();
            return;
        }
        Texture2D& tex = s.gpu[s.chassisGpuIdx].tex;
        if (tex.id == 0 || s.chassisDecals.curPixels.size() !=
                               static_cast<size_t>(s.chassisDecals.texW) * s.chassisDecals.texH * 4u) {
            s.chassisDecals.clearDirtyRect();
            return;
        }
        int rx = 0, ry = 0, rw = 0, rh = 0;
        if (s.chassisDecals.extractDirtyRect(rx, ry, rw, rh, decalPatchScratch)) {
            UpdateTextureRec(tex, Rectangle{static_cast<float>(rx), static_cast<float>(ry),
                                            static_cast<float>(rw), static_cast<float>(rh)},
                             decalPatchScratch.data());
        } else {
            UpdateTexture(tex, s.chassisDecals.curPixels.data());
        }
        s.chassisDecals.clearDirtyRect();
        if (!s.chassisDecals.hasStamps) s.chassisDecals.releaseCpuCache();
    };
    MotorAudioPool motorAudio;
    CrowdAudioPlayer crowdAudio;
    std::uint32_t audioRngState = 0x5A17BEEFu;
    float lastCritSfxT = -1.f;
    float lastPropClatterT = -1.f;
    auto nextAudioRand01 = [&]() -> float {
        audioRngState ^= audioRngState << 13;
        audioRngState ^= audioRngState >> 17;
        audioRngState ^= audioRngState << 5;
        return static_cast<float>(audioRngState & 0xFFFFu) / 65535.f;
    };
    auto pickAudioVariant = [&](const std::vector<std::string>& list) -> const std::string& {
        const size_t idx = static_cast<size_t>(nextAudioRand01() * static_cast<float>(list.size())) % list.size();
        return list[idx];
    };
    auto stopAllCheatbotAudio = [&]() {
        for (auto& st : sim) {
            for (auto& fl : st.flamers) {
                if (fl.loopId != ra2::audio::AudioEngine::kInvalidLoop) {
                    audio.destroyLoop(fl.loopId);
                    fl.loopId = ra2::audio::AudioEngine::kInvalidLoop;
                }
            }
            for (auto& hv : st.hovers) {
                if (hv.loopId != ra2::audio::AudioEngine::kInvalidLoop) {
                    audio.destroyLoop(hv.loopId);
                    hv.loopId = ra2::audio::AudioEngine::kInvalidLoop;
                }
            }
            for (auto& mg : st.magnets) {
                if (mg.loopId != ra2::audio::AudioEngine::kInvalidLoop) {
                    audio.destroyLoop(mg.loopId);
                    mg.loopId = ra2::audio::AudioEngine::kInvalidLoop;
                }
            }
        }
    };
    auto rebuildBodyOpaqueBatches = [&](int slotIdx, int bi) {
        if (slotIdx >= 0 && slotIdx < static_cast<int>(slots.size()) && slotIdx < static_cast<int>(sim.size()))
            ::rebuildBodyOpaqueBatches(slots[slotIdx], sim[slotIdx], bi, headless);
    };
    float stepDtAcc = 0.f;
    auto startDrop = [&]() {
        const auto tDrop0 = benchProf.enabled ? std::chrono::steady_clock::now() : std::chrono::steady_clock::time_point{};
        setCrashStage("startDrop");
        stepDtAcc = 0.f;
        showPauseMenu = false;
        shutdownArenaScript();
        stopAllCheatbotAudio();
        motorAudio.destroyAll(audio);
        crowdAudio.destroyAll(audio);
        announcerQueue.clear();
        audio.stopAnnouncer();
        audio.stopAllClips();
        beginAnnounceDelay = -1.f;
        matchEndAnnounced = false;
        matchEndMusicFailed = false;
        if (!musicPreviewActive && audio.isEnabled() && !audio.currentMusicKey().empty()) {
            audio.stopMusic();
        }
        lastCritSfxT = -1.f;
        lastPropClatterT = -1.f;
        physics = std::make_unique<ra2::sim::PhysicsWorld>();
        const int nSlots = static_cast<int>(slots.size());
        decalFlushCursor = 0;
        deformFlushCursor = 0;
        for (Slot& s : slots) {
            if (s.loaded && s.chassisDeform.reset()) flushChassisMesh(s);
            if (s.loaded && !s.bot.components.empty() && !s.bot.components[0].chassisTga.empty() &&
                s.chassisDecals.reset(s.bot.components[0].chassisTga)) {
                flushChassisDecalTex(s);
            }
        }
        sim.clear();
        sim.resize(nSlots);
        debrisBodies.clear();
        particles.clear();
        dmgPopups.clear();
        electricArcs.clear();
        cinematicCam.reset();
        driverCam.reset();
        for (int v = 0; v < 4; ++v) {
            splitDriverCams[v].reset();
            splitOrbitDistSmooth[v] = 6.f;
        }
        smokeEmitAcc = 0.f;
        arenaEmitterAcc = 0.f;
        flameDmgAcc = 0.f;
        smokeTickIdx = 0;
        arenaZoneIds.clear();
        arenaDynBodies.clear();
        arenaStaticSubBodies.clear();
        arenaStaticBody = ra2::sim::kInvalidBody;
        arenaDynMats.clear();
        arenaNavGrid.clearDynamicObstacles();
        nextDynNavStampT = -1.f;
        lastDynElimCount = -1;
        arenaHazards.clear();
        lastZoneMsg.clear();
        lastZoneMsgT = 0.f;
        matchOver = false; timeUp = false; winnerSlot = -1; winnerTeam = -1; lastElimReason = ElimReason::None; matchElapsed = 0.f;
        recentElims.clear();
        rumbleInspectSlot = -1;
        rumbleInspectRect = {0.f, 0.f, 0.f, 0.f};
        matchSpeedBtnRect = {0.f, 0.f, 0.f, 0.f};
        showControls = false;
        kothSoleKing = -1; kothContested = false; kothScoreAccum = 0.f;
        for (int i = 0; i < nSlots; ++i) {
            sim[i].immobileT = std::getenv("RA2_IMMOBILE_T") ? static_cast<float>(std::atof(std::getenv("RA2_IMMOBILE_T"))) : 0.f;
            sim[i].writeOff.assign(nSlots, 0);
            if (slots[i].loaded) {
                sim[i].gamepadMap = ra2::input::buildGamepadBotMap(slots[i].bot);
            }
        }
        physics->setMagicMaxSpeed(maxSpeed);
        {
            const std::string arenaFile = lower(fs::path(arena.sourcePath).filename().string());
            const bool isIceArena = (arenaFile == "ice_arena.gmf");
            physics->setArenaSurfaceGripScale(isIceArena ? 0.12f : 1.0f);
        }
        if (hazardsEnabled && (!arena.dynBodies.empty() || !arena.staticSubBodies.empty())) {
            if (!arena.staticOnlyColIdx.empty())
                arenaStaticBody = physics->addStaticMesh(arena.staticOnlyColVerts, arena.staticOnlyColIdx);
            for (const auto& sb : arena.staticSubBodies) {
                const ra2::sim::BodyId sbid = physics->addStaticMesh(sb.verts, sb.idx);
                arenaStaticSubBodies.push_back(sbid);
            }
            for (const auto& d : arena.dynBodies) {
                ra2::sim::PhysicsWorld::ArenaBodyOptions opts;
                opts.friction = d.friction;
                opts.restitution = d.restitution;
                opts.noCollision = d.noCollision;
                opts.startInactive = d.inactive;
                opts.allowSleeping = d.allowSleeping;
                const ra2::sim::BodyId bid = physics->addDynamicArenaBody(d.hulls, d.origin0, d.mass, opts);
                if (bid != ra2::sim::kInvalidBody && d.hasPivot)
                    physics->addPointConstraint(ra2::sim::kInvalidBody, bid, d.worldPivot);
                if (bid != ra2::sim::kInvalidBody && d.dashpotStiffness > 0.f)
                    physics->addAngularDashpot(bid, d.dashpotStiffness, d.dashpotDampingRatio,
                                               d.dashpotStiffness * 1.25f, 0.38f);
                if (bid != ra2::sim::kInvalidBody && !d.obstacleSoundPath.empty()) {
                    const int tag = arenaScriptHost.registerSoundTag(d.obstacleSoundPath);
                    if (tag >= 0) {
                        ra2::sim::PhysicsWorld::ArenaSubMaterial sub;
                        sub.hasOverride = true;
                        sub.materialKind = 0;
                        sub.damageScale = 0.f;
                        sub.soundTag = tag;
                        physics->setArenaBodySubMaterial(bid, sub);
                    }
                }
                arenaDynBodies.push_back(bid);
            }
            for (const auto& dp : arena.disabledPairs) {
                const auto ba = arenaScriptHost.findArenaBody(dp.b1);
                const auto bb = arenaScriptHost.findArenaBody(dp.b2);
                if (ba != ra2::sim::kInvalidBody && bb != ra2::sim::kInvalidBody) {
                    physics->disableBodyPairCollision(ba, bb);
                } else if (arenaStaticBody != ra2::sim::kInvalidBody) {
                    const auto dyn = (ba != ra2::sim::kInvalidBody) ? ba : bb;
                    const std::string& statName = (ba != ra2::sim::kInvalidBody) ? dp.b2 : dp.b1;
                    std::string sl;
                    sl.reserve(statName.size());
                    for (char c : statName) sl += static_cast<char>(std::tolower(static_cast<unsigned char>(c)));
                    // Only disable against the merged static arena mesh when the pair explicitly names a
                    // main shell/floor body — never when paired with a zone (e.g. parkinglot hazardzone1/2
                    // -> cinderblock1..25) or an individual static prop (h_scaffold/h_barrel).
                    if (dyn != ra2::sim::kInvalidBody &&
                        (sl == "main_collision" || sl == "collision box" || sl == "floor_collision")) {
                        physics->disableBodyPairCollision(arenaStaticBody, dyn);
                    }
                }
            }
        } else {
            if (!arena.colIdx.empty()) arenaStaticBody = physics->addStaticMesh(arena.colVerts, arena.colIdx);
        }
        for (const auto& z : arena.zones) {
            arenaZoneIds.push_back(physics->addZone(z.xyz, ra2::sim::kInvalidBody, -1));
            if (!hazardsEnabled) continue;
            if (lower(z.name).find("king") != std::string::npos) continue;
            if (z.xyz.size() < 9) continue;
            float x0 = 1e9f, z0 = 1e9f, x1 = -1e9f, z1 = -1e9f;
            for (size_t k = 0; k + 2 < z.xyz.size(); k += 3) {
                x0 = std::min(x0, z.xyz[k]);
                x1 = std::max(x1, z.xyz[k]);
                z0 = std::min(z0, z.xyz[k + 2]);
                z1 = std::max(z1, z.xyz[k + 2]);
            }
            if (x1 <= x0 || z1 <= z0) continue;
            bool coversAllSpawns = arena.stockStartPoints.size() >= 2;
            for (const auto& sp : arena.stockStartPoints) {
                const float sx = sp.m[3][0], sz = -sp.m[3][2];
                if (sx < x0 || sx > x1 || sz < z0 || sz > z1) { coversAllSpawns = false; break; }
            }
            if (!coversAllSpawns) arenaHazards.push_back({{x0, z0}, {x1, z1}});
        }
        if (arenaNavGrid.empty() && !arena.colVerts.empty()) buildArenaNavAndSpawns();
        for (int i = 0; i < nSlots; ++i) {
            auto& st = sim[i];
            const Slot& s = slots[i];
            if (!s.loaded) continue;
            const float lift = 0.3f;
            const std::vector<SimHull>& hulls = s.hulls;
            const std::vector<AxleDef>& axleDefs = s.axles;
            const int n = static_cast<int>(s.bot.components.size());
            st.axleIdx.assign(n, -1);
            st.bodyOfComp.assign(n, 0);
            st.axleMountBody.clear();
            st.steerBodyIdx.clear();
            st.steerMountBody.clear();
            st.steerRolls.clear();
            auto resolve = [&]() {
                for (int c = 0; c < n; ++c) {
                    int cur = c, body = 0;
                    for (int depth = 0; depth < 32; ++depth) {
                        const int par = s.bot.components[cur].parent;
                        if (par < 0 || par >= n) break;
                        auto sit = st.steerMountBody.find({par, s.bot.components[cur].parentMount});
                        if (sit != st.steerMountBody.end() && sit->second >= 0) { body = sit->second; break; }
                        auto ait = st.axleMountBody.find({par, s.bot.components[cur].parentMount});
                        if (ait != st.axleMountBody.end() && ait->second >= 0) { body = ait->second; break; }
                        cur = par;
                    }
                    st.bodyOfComp[c] = body;
                }
            };
            int next = 1;
            for (const AxleDef& a : axleDefs) {
                if (a.comp < 0 || a.comp >= n) continue;
                if (a.isSteering) {
                    const int bi = next++;
                    st.steerBodyIdx[{a.comp, a.steerHub}] = bi;
                    if (a.mountId >= 0) st.steerMountBody[{a.comp, a.mountId}] = bi;
                } else {
                    const int bi = next++;
                    st.axleIdx[a.comp] = bi;
                    for (int mid : a.axleMountIds) st.axleMountBody[{a.comp, mid}] = bi;
                }
            }
            auto hullBodyIdx = [&](const SimHull& h) -> int {
                if (h.steerHub >= 0 && h.comp < n) {
                    auto it = st.steerBodyIdx.find({h.comp, h.steerHub});
                    if (it != st.steerBodyIdx.end() && it->second >= 0) return it->second;
                }
                return (h.onAxle && h.comp < n && st.axleIdx[h.comp] >= 0) ? st.axleIdx[h.comp] : st.bodyOfComp[h.comp];
            };
            for (int pass = 0; pass < 2; ++pass) {
                resolve();
                std::vector<int> count(next, 0);
                for (const SimHull& h : hulls) ++count[hullBodyIdx(h)];
                for (int c = 0; c < n; ++c) if (st.axleIdx[c] > 0 && count[st.axleIdx[c]] == 0) st.axleIdx[c] = -1;
                for (auto& kv : st.axleMountBody) if (kv.second > 0 && count[kv.second] == 0) kv.second = -1;
                for (auto& kv : st.steerBodyIdx) if (kv.second > 0 && count[kv.second] == 0) kv.second = -1;
                for (auto& kv : st.steerMountBody) if (kv.second > 0 && count[kv.second] == 0) kv.second = -1;
            }
            resolve();
            if (std::getenv("RA2_DBGOBJ"))
                for (int c = 0; c < n; ++c)
                    std::fprintf(stderr, "comp %d %s parent %d -> body %d axle %d\n", c, s.bot.components[c].file.c_str(), s.bot.components[c].parent, st.bodyOfComp[c], st.axleIdx[c]);
            std::vector<std::vector<ra2::sim::PhysicsWorld::HullPart>> groups(next);
            st.hullBodyIdx.assign(hulls.size(), 0);
            for (size_t hi = 0; hi < hulls.size(); ++hi) {
                const int bIdx = hullBodyIdx(hulls[hi]);
                st.hullBodyIdx[hi] = bIdx;
                groups[bIdx].push_back(hulls[hi]);
            }
            // Record true un-inflated RA2 mass before minChildMass stabilization so damage impulse J matches Robot Arena 2.exe.
            std::vector<float> rawGroupMass(next, 0.f);
            for (int k = 0; k < next; ++k) {
                for (const auto& h : groups[k]) if (h.mass > 0.f) rawGroupMass[k] += h.mass;
            }
            const float chassisMass = rawGroupMass[0];
            st.minChildMass = std::max(1.0f, chassisMass * 0.05f);
            st.minBodyMass.assign(next, st.minChildMass);
            if (!st.minBodyMass.empty()) st.minBodyMass[0] = 0.f;
            for (const AxleDef& a : axleDefs) {
                if (a.isSteering || a.comp < 0 || a.comp >= n) continue;
                const int bi = st.axleIdx[a.comp];
                if (bi <= 0 || bi >= next) continue;
                if (!a.isWheel && !a.isBurst && !a.isServo && !a.isSlider && a.gain <= 0.f) {
                    st.minBodyMass[bi] = 1.0f;
                }
            }
            for (int k = 1; k < next; ++k) {
                if (groups[k].empty()) continue;
                const float m = rawGroupMass[k];
                const float minM = st.minBodyMass[k];
                if (m > 0.f && m < minM) {
                    const float scale = minM / m;
                    for (auto& h : groups[k]) if (h.mass > 0.f) h.mass *= scale;
                }
            }
            std::uniform_real_distribution<float> jxz(-0.08f, 0.08f), jy(0.f, 0.03f);
            const float dx = shot.empty() ? jxz(rng) : 0.f;
            const float dy = shot.empty() ? jy(rng) : 0.f;
            const float dz = shot.empty() ? jxz(rng) : 0.f;
            const ra2::sim::V3 org{s.origin0.x + dx, s.origin0.y + lift + dy, s.origin0.z + dz};
            for (int k = 0; k < next; ++k)
                st.simBodies.push_back(groups[k].empty() ? ra2::sim::kInvalidBody
                                                         : physics->addDynamicCompound(groups[k], org, 0.5f, i, k, rawGroupMass[k]));
            st.dropBody = st.simBodies[0];
            for (const BotZoneDef& z : slots[i].zones) {
                const int bIdx = (z.comp >= 0 && z.comp < n) ? st.bodyOfComp[z.comp] : 0;
                const ra2::sim::BodyId host =
                    (bIdx >= 0 && bIdx < static_cast<int>(st.simBodies.size()) && st.simBodies[bIdx] != ra2::sim::kInvalidBody)
                    ? st.simBodies[bIdx] : st.dropBody;
                st.botZoneIds.push_back(physics->addZone(z.xyz, host, i));
            }
            {
                float elecMaxCharge = 0.f, elecMaxOut = 0.f, airMaxCharge = 0.f, airMaxOut = 0.f;
                bool hasBattery = false, hasAirTank = false;
                float chassisMaxHp = 100.f;
                for (const BotComponent& comp : s.bot.components) {
                    if (comp.hasMesh && comp.surfaceArea > 0.f && comp.armorStrength > 0.f) {
                        chassisMaxHp = static_cast<float>(std::max(1, static_cast<int>(comp.armorStrength * comp.surfaceArea)));
                    } else if (comp.hasMesh && comp.armorWeight > 0.f) {
                        chassisMaxHp = comp.armorWeight <= 10.f ? 80.f
                                     : comp.armorWeight <= 14.f ? 100.f
                                     : comp.armorWeight <= 18.f ? 150.f : 175.f;
                    }
                    const ComponentStats* cst = catalog.statsFor(comp.file);
                    if (!cst) continue;
                    if (cst->base == "Battery") {
                        elecMaxCharge += std::max(0.f, cst->elecTotal);
                        elecMaxOut += std::max(0.f, cst->elecRate);
                        hasBattery = true;
                    } else if (cst->base == "AirTank") {
                        airMaxCharge += std::max(0.f, cst->airTotal);
                        airMaxOut += std::max(0.f, cst->airRate);
                        hasAirTank = true;
                    }
                }
                st.combat = {};
                st.combat.comps.resize(s.bot.components.size());
                for (size_t ci = 0; ci < s.bot.components.size(); ++ci) {
                    const BotComponent& comp = s.bot.components[ci];
                    auto& cc = st.combat.comps[ci];
                    cc.isChassis = (ci == 0 || comp.type == "Chassis");
                    cc.mountZone = cc.isChassis ? 0 : (comp.parent <= 0 ? 1 : 2);
                    if (cc.isChassis) {
                        cc.maxHp = chassisMaxHp;
                        cc.curHp = chassisMaxHp;
                        cc.fracture = 0.f;
                        cc.damageable = true;
                        cc.material = MaterialKind::Metal;
                        cc.damageScale = 0.1f;
                        cc.piercing = 0.f;
                        cc.concussion = 1.f;
                        static constexpr const char* kChassisTxt[] = {
                            "Components\\chassis_plast.txt",
                            "Components\\chassis_alum.txt",
                            "Components\\chassis_steel.txt",
                            "Components\\chassis_tit.txt"
                        };
                        const int aid = std::clamp(comp.armorId, 0, 3);
                        if (const ComponentStats* chSt = catalog.statsFor(kChassisTxt[aid])) {
                            cc.damageSounds = chSt->damageSounds;
                        }
                        if (cc.damageSounds.empty()) cc.damageSounds.push_back("sounds\\aluminum_collision.wav");
                    } else if (const ComponentStats* cst = catalog.statsFor(comp.file)) {
                        cc.maxHp = std::max(1.f, cst->hitpoints);
                        cc.curHp = cc.maxHp;
                        cc.fracture = cst->fracture;
                        cc.damageable = cst->damageable;
                        cc.material = cst->material;
                        cc.damageScale = cst->damageScale;
                        cc.piercing = cst->piercing;
                        cc.concussion = cst->concussion;
                        cc.normalBothSides = cst->normalBothSides;
                        cc.decalFile = cst->decalFile;
                        cc.decalSx = cst->decalSx;
                        cc.decalSy = cst->decalSy;
                        cc.damageSounds = cst->damageSounds;
                    }
                    if (ci < s.compCombatGeom.size()) {
                        cc.bodyLocalPos = s.compCombatGeom[ci].localPos;
                        cc.bodyEdgeNormals = s.compCombatGeom[ci].edgeNormals;
                    }
                }
                physics->setBotPowerSources(i, elecMaxCharge, elecMaxOut, airMaxCharge, airMaxOut, hasBattery, hasAirTank);
            }
            auto collectWheelComps = [&](const AxleDef& a) {
                std::vector<int> wc;
                for (int c = 0; c < n; ++c) {
                    const ComponentStats* cst = catalog.statsFor(s.bot.components[c].file);
                    if (!cst || cst->base != "Wheel") continue;
                    if (a.isSteering) {
                        if (s.bot.components[c].parent != a.comp) continue;
                        if (a.mountId >= 0 && s.bot.components[c].parentMount != a.mountId) continue;
                    } else if (c != a.comp && s.bot.components[c].parent != a.comp) {
                        continue;
                    }
                    wc.push_back(c);
                }
                return wc;
            };
            std::map<int, int> steerBodyToRoll;
            for (const AxleDef& a : axleDefs) {
                if (a.comp < 0 || a.comp >= n) continue;
                if (a.isSteering) {
                    auto sit = st.steerBodyIdx.find({a.comp, a.steerHub});
                    if (sit == st.steerBodyIdx.end() || sit->second < 0) continue;
                    const ra2::sim::BodyId ba = st.simBodies[st.bodyOfComp[a.comp]];
                    const ra2::sim::BodyId bb = st.simBodies[sit->second];
                    if (ba == ra2::sim::kInvalidBody || bb == ra2::sim::kInvalidBody) continue;
                    const ra2::sim::V3 pt{org.x + a.point.x, org.y + a.point.y, org.z + a.point.z};
                    const auto sh = physics->addSteerHinge(ba, bb, pt, a.steerAxis, 0.61f);
                    if (sh >= 0) {
                        const auto wheel = physics->addMagicWheel(st.simBodies[0], bb, pt, a.axis, -1, a.grip,
                                                                  a.gain > 0.f, a.speed, sh, 0.61f, a.resistance,
                                                                  i, a.elecRate);
                        if (wheel >= 0) {
                            if (!a.gripHulls.empty()) physics->setWheelGripShape(wheel, a.gripHulls);
                            st.steerRolls.push_back({wheel, a.comp, a.point, a.axis});
                            steerBodyToRoll[sit->second] = static_cast<int>(st.steerRolls.size()) - 1;
                        }
                        Drive nd{sh, wheel, -1, -1, -1, a.comp, a.speed, a.gain, true, 0.f, true, sit->second};
                        nd.parentBodyIdx = st.bodyOfComp[a.comp];
                        nd.motorSound = a.motorSound;
                        nd.wheelComps = collectWheelComps(a);
                        st.drives.push_back(std::move(nd));
                    }
                    continue;
                }
                if (st.axleIdx[a.comp] < 0) continue;
                if (a.isSlider) {
                    const ra2::sim::BodyId ba = st.simBodies[st.bodyOfComp[a.comp]];
                    const ra2::sim::BodyId bb = st.simBodies[st.axleIdx[a.comp]];
                    const auto slider = physics->addSlider(ba, bb, a.axis, 0.f, a.stroke, a.slideDamp * 10.f,
                                                           i, a.isServoPiston ? a.airRate : 0.f);
                    if (slider >= 0) {
                        ra2::sim::PhysicsWorld::PistonId piston = -1;
                        if (a.isBurstPiston) {
                            const ra2::sim::V3 sliderWorldPt{org.x + a.point.x, org.y + a.point.y, org.z + a.point.z};
                            if (a.isInvertedThruster) {
                                const float fireSpeed = std::max(a.speed, 10.f);
                                const float fireForce = std::min(std::max(a.gain, 20.f) * pistonForceScale * 0.40f, 6000.f);
                                piston = physics->addBurstPiston(slider, ba, bb, a.stroke,
                                                                 fireSpeed, fireForce, fireSpeed, 0.f,
                                                                 0.f, 0.50f, i, a.airRate,
                                                                 true, sliderWorldPt, a.axis);
                            } else {
                                const float fireSpeed = std::max(a.speed, 10.f);
                                const float fireForce = std::max(a.gain, 20.f) * pistonForceScale;
                                const float retractSpeed = std::clamp(fireSpeed * 0.05f, 2.0f, 3.0f);
                                const float retractForce = fireForce * 0.5f;
                                piston = physics->addBurstPiston(slider, ba, bb, a.stroke,
                                                                 fireSpeed, fireForce, retractSpeed, retractForce,
                                                                 0.20f, 1.0f, i, a.airRate);
                            }
                        }
                        Drive nd{-1, -1, -1, slider, piston, a.comp, a.speed, a.gain, false, a.stroke, false, st.axleIdx[a.comp]};
                        nd.parentBodyIdx = st.bodyOfComp[a.comp];
                        nd.isServo = a.isServoPiston;
                        nd.fireSound = a.fireSound;
                        st.drives.push_back(std::move(nd));
                    }
                    if (std::getenv("RA2_DBGOBJ"))
                        std::fprintf(stderr, "slider comp %d axis (%.3f %.3f %.3f) stroke %.3f body %d parentbody %d\n",
                                     a.comp, a.axis.x, a.axis.y, a.axis.z, a.stroke, st.axleIdx[a.comp], st.bodyOfComp[a.comp]);
                    continue;
                }
                const ra2::sim::V3 pt{org.x + a.point.x, org.y + a.point.y, org.z + a.point.z};
                const float hingeElec = (a.isWheel || a.isBurst || a.hingeLocked) ? 0.f : a.elecRate;
                const auto hinge = physics->addHinge(st.simBodies[st.bodyOfComp[a.comp]], st.simBodies[st.axleIdx[a.comp]],
                                                     pt, a.axis, i, hingeElec,
                                                     a.hingeLimited, a.hingeMinLimit, a.hingeMaxLimit, a.hingeFriction);
                if (hinge >= 0) {
                    const ra2::sim::V3 wAxis{a.axis.x * a.wheelAxisSign, a.axis.y * a.wheelAxisSign, a.axis.z * a.wheelAxisSign};
                    const auto wheel = a.isWheel ? physics->addMagicWheel(st.simBodies[0], st.simBodies[st.axleIdx[a.comp]], pt, wAxis, hinge, a.grip, a.gain > 0.f, a.speed > 0.f ? a.speed : 36.f, -1, 0.61f, a.resistance, i, a.elecRate, a.noWheelSpin) : -1;
                    if (wheel >= 0 && !a.gripHulls.empty()) physics->setWheelGripShape(wheel, a.gripHulls);
                    ra2::sim::PhysicsWorld::BurstId burst = -1;
                    if (a.isBurst) {
                        const float rawFireSpeed = a.burstSpeed > 0.f ? a.burstSpeed : std::max(a.speed, 0.f);
                        const float fireSpeed = rawFireSpeed > 0.f ? ra2::sim::ra2EffectiveSpinSpeed(rawFireSpeed) : 0.f;
                        const float fireGain = a.burstGain > 0.f ? a.burstGain : std::max(a.gain, 0.f);
                        const float fireTorque = fireGain * (torqueScale * kMotorPowerFrac) * burstTorqueScale;
                        const float retractSpeed = a.speed > 0.f ? (fireSpeed > 0.f ? std::min(a.speed, fireSpeed * 0.5f) : a.speed)
                                                                 : (fireSpeed * 0.5f);
                        const float rawRetractTorque = a.gain * (torqueScale * kMotorPowerFrac) * burstTorqueScale;
                        const float retractTorque = a.gain > 0.f ? (fireTorque > 0.f ? std::min(rawRetractTorque, fireTorque) : rawRetractTorque)
                                                                 : (fireTorque * 0.5f);
                        burst = physics->addBurstMotor(hinge, st.simBodies[st.bodyOfComp[a.comp]], st.simBodies[st.axleIdx[a.comp]],
                                                       a.burstSweep, fireSpeed, fireTorque, retractSpeed, retractTorque,
                                                       0.60f, i, a.elecRate);
                    }
                    Drive nd{hinge, wheel, burst, -1, -1, a.comp, a.speed, a.gain, a.freewheel, 0.f, false, st.axleIdx[a.comp]};
                    nd.parentBodyIdx = st.bodyOfComp[a.comp];
                    nd.isServo = a.isServo;
                    nd.hingeLimited = a.hingeLimited;
                    nd.hingeLocked = a.hingeLocked;
                    nd.motorSound = a.motorSound;
                    nd.fireSound = a.fireSound;
                    if (a.isWheel) nd.wheelComps = collectWheelComps(a);
                    st.drives.push_back(std::move(nd));
                }
                if (std::getenv("RA2_DBGOBJ")) std::fprintf(stderr, "axle comp %d point (%.3f %.3f %.3f) axis (%.3f %.3f %.3f) body %d parentbody %d\n", a.comp, a.point.x, a.point.y, a.point.z, a.axis.x, a.axis.y, a.axis.z, st.axleIdx[a.comp], st.bodyOfComp[a.comp]);
            }
            if (nSlots <= 6 || std::getenv("RA2_DBGOBJ")) {
                std::fprintf(stderr, "slot %d: %d bodies, %d driven axles\n", i, static_cast<int>(st.simBodies.size()),
                             static_cast<int>(st.drives.size()));
            }
            // Precompile drive links & body draw grouping for zero-alloc simulation + rendering.
            {
                bool needsCheatAsm = false;
                for (int ci = 1; ci < n; ++ci) {
                    const std::string& ty = s.bot.components[ci].type;
                    if (ty == "Cannon" || ty == "Flamethrower" || ty == "Hovercraft" || ty == "Magnet") {
                        needsCheatAsm = true;
                        break;
                    }
                }
                if (needsCheatAsm) {
                    const AssembledBot cAsm = assembleBot(s.bot, catalog, assets + "/Components");
                    auto ra2ToJoltLocal = [&](Vec3 v) -> ra2::sim::V3 {
                        const Vec3 r = transformPt(s.chassisRot, v);
                        return {r.x, r.y, -r.z};
                    };
                    auto compileLinksForComp = [&](int compIdx, std::vector<Drive::CompiledLink>& outLinks) {
                        std::vector<std::pair<int, int>> pairs;
                        for (const BotLink& l : s.bot.links) {
                            if (l.component != compIdx || l.control < 0) continue;
                            const int idx = (l.control << 4) | (l.axis & 0xF);
                            if (idx < 0) continue;
                            int pid = -1;
                            for (size_t pi = 0; pi < pairs.size(); ++pi) {
                                if (pairs[pi].first == l.control && pairs[pi].second == l.axis) { pid = static_cast<int>(pi); break; }
                            }
                            if (pid < 0) { pid = static_cast<int>(pairs.size()); pairs.push_back({l.control, l.axis}); }
                            const float sg = l.invert ? -1.f : 1.f;
                            auto addRole = [&](std::uint8_t role) {
                                outLinks.push_back({idx, sg, static_cast<std::uint8_t>(pid), role});
                            };
                            if (l.function.find("Fire") != std::string::npos) addRole(2);
                            if (l.function.find("Backward") != std::string::npos) addRole(4);
                            else if (l.function.find("Forward") != std::string::npos) addRole(3);
                            if (l.function.find("Right") != std::string::npos) addRole(6);
                            else if (l.function.find("Left") != std::string::npos) addRole(5);
                            if (l.function.find("Attract") != std::string::npos) addRole(0);
                            else if (l.function.find("Repel") != std::string::npos) addRole(1);
                        }
                    };
                    for (const PlacedPart& pp : cAsm.parts) {
                        if (pp.componentIndex < 1 || pp.componentIndex >= n) continue;
                        const BotComponent& bc = s.bot.components[pp.componentIndex];
                        const ComponentStats* cst = catalog.statsFor(bc.file);
                        Mat4 rotOnly = pp.world;
                        rotOnly.m[3][0] = rotOnly.m[3][1] = rotOnly.m[3][2] = 0.f;
                        const int bIdx = (pp.componentIndex < static_cast<int>(st.bodyOfComp.size()) &&
                                          st.bodyOfComp[pp.componentIndex] >= 0 &&
                                          st.bodyOfComp[pp.componentIndex] < static_cast<int>(st.simBodies.size()) &&
                                          st.simBodies[st.bodyOfComp[pp.componentIndex]] != ra2::sim::kInvalidBody)
                                             ? st.bodyOfComp[pp.componentIndex]
                                             : 0;
                        const ra2::sim::BodyId hostBid = st.simBodies[bIdx];
                        if (bc.type == "Cannon" || (cst && cst->base == "Cannon")) {
                            BotSimState::CannonState cs;
                            cs.comp = pp.componentIndex;
                            cs.bodyIdx = bIdx;
                            cs.localMuzzle = ra2ToJoltLocal(transformPt(pp.world, {0.f, 0.40f, -0.50f}));
                            const Vec3 dirR = transformPt(rotOnly, {0.f, 0.f, -1.f});
                            cs.localDir = ra2ToJoltLocal(dirR);
                            cs.airRate = (cst && std::fabs(cst->airRate) > 0.f) ? std::fabs(cst->airRate) : 100.f;
                            cs.fireSound = (cst && !cst->fireSound.empty()) ? cst->fireSound : "sounds\\cannon_fire.wav";
                            for (int gi = 0; gi < static_cast<int>(s.gpu.size()); ++gi) {
                                if (s.gpu[gi].comp == pp.componentIndex && s.gpu[gi].isCannonBall) {
                                    cs.ballGpuIdx = gi;
                                    break;
                                }
                            }
                            compileLinksForComp(pp.componentIndex, cs.compiledLinks);
                            st.cannons.push_back(std::move(cs));
                        } else if (bc.type == "Flamethrower" || (cst && cst->base == "Flamethrower")) {
                            BotSimState::FlamerState fs;
                            fs.comp = pp.componentIndex;
                            fs.bodyIdx = bIdx;
                            fs.localNozzle = ra2ToJoltLocal(transformPt(pp.world, {0.f, 0.176f, -0.90f}));
                            fs.localDir = ra2ToJoltLocal(transformPt(rotOnly, {0.f, 0.f, -1.f}));
                            fs.airRate = (cst && std::fabs(cst->airRate) > 0.f) ? std::fabs(cst->airRate) : 100.f;
                            fs.elecRate = (cst && std::fabs(cst->elecRate) > 0.f) ? std::fabs(cst->elecRate) : 100.f;
                            fs.fireSound = (cst && !cst->fireSound.empty()) ? cst->fireSound : "sounds\\flame_thrower.wav";
                            compileLinksForComp(pp.componentIndex, fs.compiledLinks);
                            st.flamers.push_back(std::move(fs));
                        } else if (bc.type == "Hovercraft" || (cst && cst->base == "Hovercraft")) {
                            BotSimState::HoverState hs;
                            hs.comp = pp.componentIndex;
                            hs.bodyIdx = bIdx;
                            hs.fireSound = (cst && !cst->fireSound.empty()) ? cst->fireSound : "sounds\\hovercraft.wav";
                            const float hPower = (cst && cst->speed > 0.f) ? cst->speed : 14.f;
                            const float hAir = (cst && std::fabs(cst->airRate) > 0.f) ? std::fabs(cst->airRate) : 20.f;
                            const ra2::sim::V3 lPos = ra2ToJoltLocal(transformPt(pp.world, {0.f, 0.f, 0.f}));
                            const ra2::sim::V3 lFwd = ra2ToJoltLocal(transformPt(rotOnly, {0.f, 0.f, -1.f}));
                            const ra2::sim::V3 lUp = ra2ToJoltLocal(transformPt(rotOnly, {0.f, 1.f, 0.f}));
                            hs.localFwd = lFwd;
                            hs.hoverId = physics->addHovercraft(hostBid, lPos, lFwd, lUp, hPower, i, hAir);
                            compileLinksForComp(pp.componentIndex, hs.compiledLinks);
                            st.hovers.push_back(std::move(hs));
                        } else if (bc.type == "Magnet" || (cst && cst->base == "Magnet")) {
                            BotSimState::MagnetState ms;
                            ms.comp = pp.componentIndex;
                            ms.bodyIdx = bIdx;
                            ms.localPos = ra2ToJoltLocal(transformPt(pp.world, {0.f, 0.f, -0.20f}));
                            ms.localAxis = ra2ToJoltLocal(transformPt(rotOnly, {0.f, 0.f, -1.f}));
                            ms.fireSound = (cst && !cst->fireSound.empty()) ? cst->fireSound : "sounds\\magnet.wav";
                            const float mElec = (cst && std::fabs(cst->elecRate) > 0.f) ? std::fabs(cst->elecRate) : 600.f;
                            ms.magnetId = physics->addMagnet(hostBid, ms.localPos, ms.localAxis, i, mElec);
                            compileLinksForComp(pp.componentIndex, ms.compiledLinks);
                            st.magnets.push_back(std::move(ms));
                        }
                    }
                }
            }
            for (Drive& d : st.drives) {
                std::vector<std::pair<int, int>> pairs;
                for (const BotLink& l : s.bot.links) {
                    if (l.component != d.comp || l.control < 0) continue;
                    const int idx = (l.control << 4) | (l.axis & 0xF);
                    if (idx < 0) continue;
                    int pid = -1;
                    for (size_t pi = 0; pi < pairs.size(); ++pi) {
                        if (pairs[pi].first == l.control && pairs[pi].second == l.axis) { pid = static_cast<int>(pi); break; }
                    }
                    if (pid < 0) { pid = static_cast<int>(pairs.size()); pairs.push_back({l.control, l.axis}); }
                    const float sg = l.invert ? -1.f : 1.f;
                    auto addRole = [&](std::uint8_t role) {
                        d.compiledLinks.push_back({idx, sg, static_cast<std::uint8_t>(pid), role});
                    };
                    if (l.function.find("Counter-clockwise") != std::string::npos) addRole(1);
                    else if (l.function.find("Clockwise") != std::string::npos) addRole(0);
                    if (l.function.find("Retract") != std::string::npos) addRole(1);
                    else if (l.function.find("Extend") != std::string::npos) addRole(0);
                    if (l.function.find("Fire") != std::string::npos) addRole(2);
                    if (l.function.find("Backward") != std::string::npos) addRole(4);
                    else if (l.function.find("Forward") != std::string::npos) addRole(3);
                    if (l.function.find("Right") != std::string::npos) addRole(6);
                    else if (l.function.find("Left") != std::string::npos) addRole(5);
                }
                d.numPairs = static_cast<int>(pairs.size());
            }
            const int nBodies = static_cast<int>(st.simBodies.size());
            st.bodyMatrices.resize(nBodies);
            st.bodyValid.assign(nBodies, false);
            st.opaqueByBody.assign(nBodies, {});
            st.opaqueBatches.clear();
            st.opaqueBatches.resize(nBodies);
            st.opaqueUnmergedByBody.assign(nBodies, {});
            st.partBodyIdx.assign(s.gpu.size(), 0);
            st.partSteerRoll.assign(s.gpu.size(), -1);
            for (int gi = 0; gi < static_cast<int>(s.gpu.size()); ++gi) {
                const GpuPart& g = s.gpu[gi];
                int bIdx = 0;
                if (g.comp >= 0 && g.comp < n) {
                    bIdx = (g.onAxle && st.axleIdx[g.comp] >= 0) ? st.axleIdx[g.comp] : st.bodyOfComp[g.comp];
                    if (g.steerHub >= 0) {
                        auto it = st.steerBodyIdx.find({g.comp, g.steerHub});
                        if (it != st.steerBodyIdx.end() && it->second >= 0) bIdx = it->second;
                    }
                }
                if (bIdx < 0 || bIdx >= nBodies || st.simBodies[bIdx] == ra2::sim::kInvalidBody) bIdx = 0;
                st.partBodyIdx[gi] = bIdx;
                if (g.steerHub < 0) {
                    auto rit = steerBodyToRoll.find(bIdx);
                    if (rit != steerBodyToRoll.end() && g.comp != st.steerRolls[rit->second].steerComp)
                        st.partSteerRoll[gi] = rit->second;
                }
                if (g.kind == 0 && !g.translucent && !g.isInternalHidden && !g.isCannonBall) st.opaqueByBody[bIdx].push_back(gi);
            }
            auto texIdOf = [](const GpuPart& g) -> unsigned int {
                return g.model.materialCount > 0 ? g.model.materials[0].maps[MATERIAL_MAP_DIFFUSE].texture.id : 0u;
            };
            for (int bi = 0; bi < nBodies; ++bi) {
                std::sort(st.opaqueByBody[bi].begin(), st.opaqueByBody[bi].end(), [&](int a, int b) {
                    const GpuPart& ga = s.gpu[a];
                    const GpuPart& gb = s.gpu[b];
                    return std::make_tuple(ga.twoSided, ga.useEnvMap, ga.useLightmap, ga.useVertexColor, texIdOf(ga)) <
                           std::make_tuple(gb.twoSided, gb.useEnvMap, gb.useLightmap, gb.useVertexColor, texIdOf(gb));
                });
                rebuildBodyOpaqueBatches(i, bi);
            }
            // Precompute AI brain, signs, and control/SmartZone mappings once per drop.
            st.aiRngState = static_cast<std::uint32_t>(i * 747796405u + 2891336453u) | 1u;
            st.sigSize = 65;
            for (const BotControl& c : s.bot.controls) {
                const int id = c.kind[0], ax = c.kind[1] & 0xF;
                if (id < 0 || id > 64) continue;
                st.sigSize = std::max(st.sigSize, ((id << 4) | ax) + 1);
            }
            st.cmdSignals.assign(st.sigSize, 0.f);
            std::vector<float> fsig(st.sigSize, 0.f), tsig(st.sigSize, 0.f);
            auto isFwdCtrl = [](const BotControl& c) {
                if (c.name == "Forward") return true;
                return c.keys.size() >= 2 && ((c.keys[0] == 17 || c.keys[0] == 200) && (c.keys[1] == 31 || c.keys[1] == 208));
            };
            auto isTurnCtrl = [](const BotControl& c) {
                if (c.name == "LeftRight") return true;
                return c.keys.size() >= 2 && ((c.keys[0] == 30 || c.keys[0] == 203) && (c.keys[1] == 32 || c.keys[1] == 205));
            };
            for (const BotControl& c : s.bot.controls) {
                const int id = c.kind[0], ax = c.kind[1] & 0xF;
                if (id < 0 || id > 64) continue;
                const int idx = (id << 4) | ax;
                if (c.name == "Forward") fsig[idx] = 1.f;
                if (c.name == "LeftRight") tsig[idx] = 1.f;
            }
            bool anyFs = false, anyTs = false;
            for (float v : fsig) if (v != 0.f) { anyFs = true; break; }
            for (float v : tsig) if (v != 0.f) { anyTs = true; break; }
            if (!anyFs || !anyTs) {
                for (const BotControl& c : s.bot.controls) {
                    const int id = c.kind[0], ax = c.kind[1] & 0xF;
                    if (id < 0 || id > 64) continue;
                    const int idx = (id << 4) | ax;
                    if (!anyFs && isFwdCtrl(c)) fsig[idx] = 1.f;
                    if (!anyTs && isTurnCtrl(c)) tsig[idx] = 1.f;
                }
            }
            auto evalLinksInit = [&](const std::vector<Drive::CompiledLink>& links, const std::vector<float>& sig,
                                     std::uint8_t rPos, std::uint8_t rNeg) {
                float total = 0.f;
                for (const auto& cl : links) {
                    if (cl.role != rPos && cl.role != rNeg) continue;
                    if (cl.sigIdx < 0 || cl.sigIdx >= static_cast<int>(sig.size())) continue;
                    const float halfMag = std::max(0.f, sig[cl.sigIdx] * cl.sign);
                    if (cl.role == rNeg) total -= halfMag;
                    else total += halfMag;
                }
                return std::clamp(total, -1.f, 1.f);
            };
            auto evalPairsInit = [&](const Drive& d, const std::vector<float>& sig, std::uint8_t rPos, std::uint8_t rNeg) {
                return evalLinksInit(d.compiledLinks, sig, rPos, rNeg);
            };
            float fx = 0.f, fz = 0.f, torqueY = 0.f, cx = 0.f, cz = 0.f;
            int cnt = 0;
            for (const Drive& d : st.drives) {
                if (d.wheel < 0) continue;
                for (const AxleDef& a : s.axles) if (a.comp == d.comp && (!d.isSteering || a.isSteering)) { cx += a.point.x; cz += a.point.z; ++cnt; }
            }
            if (cnt) { cx /= cnt; cz /= cnt; }
            st.nfx = -std::sin(s.yaw);
            st.nfz = -std::cos(s.yaw);
            for (const Drive& d : st.drives) {
                if (d.wheel < 0) continue;
                for (const AxleDef& a : s.axles) {
                    if (a.comp != d.comp) continue;
                    if (d.isSteering) {
                        if (!a.isSteering) continue;
                        const float sf = motorSign * evalPairsInit(d, fsig, 3, 4);
                        const float stVal = evalPairsInit(d, tsig, 5, 6);
                        const float rx = -a.axis.z, rz = a.axis.x;
                        fx += sf * d.gain * rx; fz += sf * d.gain * rz;
                        torqueY += stVal * a.steerAxis.y * ((a.point.x - cx) * st.nfx + (a.point.z - cz) * st.nfz) * d.gain;
                    } else {
                        const float sf = motorSign * evalPairsInit(d, fsig, 0, 1);
                        const float stVal = motorSign * evalPairsInit(d, tsig, 0, 1);
                        const float rx = -a.axis.z * a.wheelAxisSign, rz = a.axis.x * a.wheelAxisSign;
                        fx += sf * d.gain * rx; fz += sf * d.gain * rz;
                        torqueY += ((a.point.z - cz) * stVal * d.gain * rx - (a.point.x - cx) * stVal * d.gain * rz);
                    }
                }
            }
            for (const auto& hv : st.hovers) {
                if (hv.detached || hv.hoverId < 0) continue;
                const float hf = evalLinksInit(hv.compiledLinks, fsig, 3, 4);
                const float ht = evalLinksInit(hv.compiledLinks, tsig, 5, 6);
                const float hLen = std::hypot(hv.localFwd.x, hv.localFwd.z);
                if (hLen > 1e-4f) {
                    fx += hf * (hv.localFwd.x / hLen) * 100.f;
                    fz += hf * (hv.localFwd.z / hLen) * 100.f;
                }
                // stepHovercrafts() applies yawImp proportional to -h.turn along +Y.
                torqueY += -ht * 100.f;
            }
            bool anyCrawlerCtrl = false;
            if (fx == 0.f && fz == 0.f && torqueY == 0.f) {
                float cCx = 0.f, cCz = 0.f;
                int cCnt = 0;
                for (const Drive& d : st.drives) {
                    if (d.wheel >= 0 || d.hinge < 0 || d.isSteering || d.isServo || d.burst >= 0 || d.hingeLocked) continue;
                    const float sf = evalPairsInit(d, fsig, 0, 1);
                    const float stVal = evalPairsInit(d, tsig, 0, 1);
                    if (sf == 0.f && stVal == 0.f) continue;
                    anyCrawlerCtrl = true;
                    for (const AxleDef& a : s.axles) {
                        if (a.comp == d.comp) { cCx += a.point.x; cCz += a.point.z; ++cCnt; }
                    }
                }
                if (cCnt) { cCx /= cCnt; cCz /= cCnt; }
                for (const Drive& d : st.drives) {
                    if (d.wheel >= 0 || d.hinge < 0 || d.isSteering || d.isServo || d.burst >= 0 || d.hingeLocked) continue;
                    const float sf = motorSign * evalPairsInit(d, fsig, 0, 1);
                    const float stVal = motorSign * evalPairsInit(d, tsig, 0, 1);
                    if (sf == 0.f && stVal == 0.f) continue;
                    for (const AxleDef& a : s.axles) {
                        if (a.comp != d.comp) continue;
                        const float rx = -a.axis.z, rz = a.axis.x;
                        fx += sf * d.gain * rx; fz += sf * d.gain * rz;
                        torqueY += ((a.point.z - cCz) * stVal * d.gain * rx - (a.point.x - cCx) * stVal * d.gain * rz);
                    }
                }
            }
            st.hasAiDrive = (st.dropBody != ra2::sim::kInvalidBody) &&
                            (fx != 0.f || fz != 0.f || torqueY != 0.f || anyCrawlerCtrl);
            st.driveSign = (fx * st.nfx + fz * st.nfz) >= 0.f ? 1.f : -1.f;
            st.steerSign = torqueY >= 0.f ? 1.f : -1.f;
            botai::Params bp;
            bp.bodyRadius = std::clamp(s.bodyRadiusXZ, 0.6f, 3.0f);
            std::string aiName = "Rammer";
            st.whipZone.clear();
            st.isPoker = false;
            st.pokerTriggers.clear();
            st.pokerTrigIdx = 0;
            st.pokerCooldown = 0.f;
            st.isJudge = false;
            st.judgeMotorComp = -1;
            st.judgeDriveIdx = -1;
            st.judgeTargetJoltAngle = 0.f;
            st.judgeTolerance = 3.1415927f / 8.f;
            st.judgeReloadDelay = 4;
            st.judgeReloadTime = 0;
            st.judgeTickAcc = 0.f;
            st.judgeHammerCmd = 0.f;
            st.judgeFirePulse = false;
            st.judgeTrigIdx = 0;
            st.judgeBetaForce = 0.f;
            st.judgeHammerCtrlIdxs.clear();
            st.judgeFireCtrlIdxs.clear();
            st.judgeZoneIdxs.clear();
            st.invertReverseSpin = false;
            st.ctrlAlwaysOnIdxs.clear();
            st.isTurret = false;
            st.turretRequiresZone = false;
            st.turretDriveIdx = -1;
            st.turretServoRange = 14.f;
            st.turretDelta = 0.2f;
            st.turretServoNose = 1.0f;
            st.turretMayFire = true;
            st.turretAxisYSign = 1.f;
            st.turretCmdSign = 1.f;
            st.turretServoCtrlIdxs.clear();
            st.turretFireCtrlIdxs.clear();
            st.turretZoneIdxs.clear();
            st.ctrlSrimechIdxs.clear();
            st.ctrlWhipIdxs.clear();
            st.isGrabber = false;
            st.grabZone.clear();
            st.grabOpenVal = 1.0f;
            st.grabCloseVal = -1.0f;
            st.ctrlGrabIdxs.clear();
            st.aiZoneRules.clear();
            const BotBinding* b = gAi.bindingFor(s.path, s.bot.name);
            if (b) {
                aiName = b->ai;
                if (b->topSpeed) bp.topSpeed = *b->topSpeed;
                if (b->throttle) bp.maxThrottle = *b->throttle;
                if (b->turn) bp.maxTurn = *b->turn;
                if (b->turnSpeed) bp.maxTurnSpeed = *b->turnSpeed;
                if (b->radius) bp.radius = *b->radius;
                if (b->range) bp.spinRange = std::min(*b->range * 4.f, 1e6f);
            }
            const AiClassProfile* prof = gAi.profileFor(aiName);
            if (prof) {
                bp.useProfile = true;
                bp.profNoBrain = prof->isNoBrain;
                bp.profEngage = prof->useEngage;
                bp.profCharge = prof->useCharge;
                bp.profReorient = prof->useReorient;
                bp.profSpinner = prof->isSpinner;
                bp.profWhipper = prof->isWhipper;
                bp.profFlipper = prof->isFlipper;
                bp.profWhipAnalog = prof->isWhipper && !prof->whipChannel.empty();
                if (prof->isFbs) {
                    bp.profFbs = true;
                    const float rawFbsR = (b && b->fbsRange) ? *b->fbsRange : prof->defaultFbsRange;
                    bp.fbsRange = std::min(rawFbsR * 4.f, 1e6f);
                    bp.fbsClockwise = (b && b->clockwise) ? *b->clockwise : false;
                    bp.fbsChaseTime = (b && b->chaseTime) ? std::max(2.f, *b->chaseTime) : 60.f;
                }
                if ((!b || !b->range) && prof->isSpinner && prof->defaultSpinRange > 0.f)
                    bp.spinRange = prof->defaultSpinRange * 4.f;
            }
            st.isPoker = (prof && prof->isPoker) || (aiName == "Poker");
            st.isJudge = (prof && prof->isJudge) || (lower(aiName) == "judge");
            if (b && !b->tactic.empty()) {
                const std::string lt = lower(b->tactic);
                bp.useProfile = true;
                if (lt == "charge" || lt == "ram" || lt == "shove") {
                    bp.profCharge = true;
                    bp.profEngage = false;
                } else {
                    bp.profEngage = true;
                    bp.profCharge = false;
                }
            }
            if (st.isPoker && b) {
                if (!b->triggers.empty()) {
                    for (const std::string& t : b->triggers) st.pokerTriggers.push_back(lower(t));
                } else if (auto trs = b->extra.find("triggers"); trs != b->extra.end()) {
                    std::string cur;
                    for (char ch : trs->second) {
                        if (std::isalnum(static_cast<unsigned char>(ch)) || ch == '_' || ch == '-') cur.push_back(ch);
                        else if (!cur.empty()) { st.pokerTriggers.push_back(lower(cur)); cur.clear(); }
                    }
                    if (!cur.empty()) st.pokerTriggers.push_back(lower(cur));
                }
            }
            if (b && !b->trigger.empty()) st.spinTrigger = b->trigger;
            else if (b && b->extra.find("trigger") != b->extra.end()) st.spinTrigger = b->extra.find("trigger")->second;
            else if (prof && !prof->spinTrigger.empty()) st.spinTrigger = prof->spinTrigger;
            else st.spinTrigger = "Spin";

            if (b) {
                const std::string wh = !b->whip.empty() ? b->whip : (b->extra.find("whip") != b->extra.end() ? b->extra.find("whip")->second : "");
                bp.whipAround = (lower(wh) == "around");
            }
            if (aiName == "Whipper" || (prof && prof->isWhipper)) {
                std::string zn = b ? b->zone : "";
                if (zn.empty() && b && b->extra.find("zone") != b->extra.end()) zn = b->extra.find("zone")->second;
                if (zn.empty() && prof && !prof->whipZone.empty()) zn = prof->whipZone;
                st.whipZone = zn.empty() ? "whipzone" : lower(zn);
            }
            bp.invertible = gAi.isInvertible(s.path, s.bot.name);
            st.invertible = bp.invertible;
            bool hasBurst = false, hasSteering = false;
            for (const Drive& d : st.drives) {
                if (d.burst >= 0) hasBurst = true;
                if (d.isSteering) hasSteering = true;
            }
            bp.hasFlipper = (aiName == "Flipper") || (prof && prof->isFlipper) || ((aiName == "Rammer" || (prof && prof->useCharge && !prof->useEngage)) && hasBurst);
            bp.carSteering = gAi.isCarSteering(s.path, s.bot.name) || hasSteering;
            if (!b) {
                const std::string lowSpinCheck = lower(st.spinTrigger);
                bool hasSpinCtrl = false;
                for (const BotControl& ctl : s.bot.controls) {
                    if (lower(ctl.name) == lowSpinCheck) { hasSpinCtrl = true; break; }
                }
                if (hasSpinCtrl) {
                    bp.useProfile = true;
                    bp.profCharge = true;
                    bp.profSpinner = true;
                    bp.spinRange = std::max(bp.spinRange, 40.f);
                }
            }
            st.brain = std::make_unique<botai::Brain>(aiName, bp);
            st.brain->setTickPhase(static_cast<float>(i % 8) * (botai::Brain::kTickInterval / 8.f));
            const std::string lowSpinTrig = lower(st.spinTrigger);
            const std::string lowWhipChan = prof ? prof->whipChannel : "";
            auto ctrlMatchIdx = [&](const std::string& lowName, std::vector<int>& dst) {
                if (lowName.empty()) return;
                for (const BotControl& ctl : s.bot.controls) {
                    const int id = ctl.kind[0], ax = ctl.kind[1] & 0xF;
                    if (id < 0) continue;
                    const int idx = (id << 4) | ax;
                    if (idx < 0 || idx >= st.sigSize) continue;
                    if (lower(ctl.name) == lowName && std::find(dst.begin(), dst.end(), idx) == dst.end())
                        dst.push_back(idx);
                }
            };
            bool anyExplicitFwd = false, anyExplicitTurn = false;
            for (const BotControl& ctl : s.bot.controls) {
                if (ctl.name == "Forward") anyExplicitFwd = true;
                if (ctl.name == "LeftRight") anyExplicitTurn = true;
            }
            for (const BotControl& ctl : s.bot.controls) {
                const int id = ctl.kind[0], ax = ctl.kind[1] & 0xF;
                if (id < 0) continue;
                const int idx = (id << 4) | ax;
                if (idx < 0 || idx >= st.sigSize) continue;
                if (ctl.name == "Forward" || (!anyExplicitFwd && isFwdCtrl(ctl))) st.ctrlFwdIdxs.push_back(idx);
                else if (ctl.name == "LeftRight" || (!anyExplicitTurn && isTurnCtrl(ctl))) st.ctrlTurnIdxs.push_back(idx);
                else if (lower(ctl.name) == "fire") st.ctrlFireIdxs.push_back(idx);
                else if (lower(ctl.name) == lowSpinTrig) st.ctrlSpinIdxs.push_back(idx);
                if (!lowWhipChan.empty() && lower(ctl.name) == lowWhipChan) st.ctrlWhipIdxs.push_back(idx);
            }
            st.invertReverseSpin = prof && prof->invertReverseSpin;
            if (prof) {
                for (const std::string& ch : prof->alwaysOnChannels) ctrlMatchIdx(ch, st.ctrlAlwaysOnIdxs);
            }
            if (prof && prof->isTurret) {
                st.isTurret = true;
                st.turretRequiresZone = prof->turretRequiresZone;
                const float rawSR = (b && b->servoRange) ? *b->servoRange : prof->defaultServoRange;
                st.turretServoRange = std::min(rawSR * 4.f, 1e6f);
                st.turretDelta = (b && b->turretDelta) ? *b->turretDelta : prof->defaultTurretDelta;
                st.turretServoNose = (b && b->servoNose) ? *b->servoNose : prof->defaultServoNose;
                st.turretMayFire = (b && b->mayFire) ? *b->mayFire : true;
                ctrlMatchIdx(prof->turretServoChannel, st.turretServoCtrlIdxs);
                ctrlMatchIdx(prof->turretFireChannel, st.turretFireCtrlIdxs);
                const std::string zName = (b && !b->zone.empty()) ? lower(b->zone) : "weapon";
                for (size_t zi = 0; zi < s.zones.size() && zi < st.botZoneIds.size(); ++zi) {
                    if (lower(s.zones[zi].name) == zName) st.turretZoneIdxs.push_back(static_cast<int>(zi));
                }
                if (st.turretZoneIdxs.empty()) {
                    for (size_t zi = 0; zi < st.botZoneIds.size(); ++zi) st.turretZoneIdxs.push_back(static_cast<int>(zi));
                }
                if (!st.turretServoCtrlIdxs.empty()) {
                    for (size_t di = 0; di < st.drives.size(); ++di) {
                        if (st.drives[di].wheel >= 0 || st.drives[di].hinge < 0) continue;
                        for (const auto& cl : st.drives[di].compiledLinks) {
                            if (std::find(st.turretServoCtrlIdxs.begin(), st.turretServoCtrlIdxs.end(), cl.sigIdx) != st.turretServoCtrlIdxs.end()) {
                                st.turretDriveIdx = static_cast<int>(di);
                                break;
                            }
                        }
                    }
                    if (st.turretDriveIdx >= 0) {
                        const Drive& td = st.drives[st.turretDriveIdx];
                        for (const AxleDef& a : s.axles) {
                            if (a.comp == td.comp) {
                                st.turretAxisYSign = (a.axis.y >= 0.f) ? 1.f : -1.f;
                                break;
                            }
                        }
                        std::vector<float> testPos(st.sigSize, 0.f);
                        for (int idx : st.turretServoCtrlIdxs) testPos[idx] = 1.f;
                        const float posT = evalLinksInit(td.compiledLinks, testPos, 0, 1);
                        const float posVel = motorSign * posT * td.speed * st.turretAxisYSign;
                        st.turretCmdSign = (std::fabs(posVel) > 1e-4f && posVel < 0.f) ? -1.f : 1.f;
                    }
                }
            }
            if (prof && prof->isGrabber) {
                st.isGrabber = true;
                st.grabOpenVal = prof->grabOpenVal;
                st.grabCloseVal = prof->grabCloseVal;
                std::string zn = b ? b->zone : "";
                if (zn.empty() && b && b->extra.find("zone") != b->extra.end()) zn = b->extra.find("zone")->second;
                if (zn.empty() && !prof->grabZone.empty()) zn = prof->grabZone;
                st.grabZone = zn.empty() ? "squeeze" : lower(zn);
                for (const std::string& ch : prof->grabChannels) ctrlMatchIdx(ch, st.ctrlGrabIdxs);
            }
            if (!st.hasAiDrive && st.dropBody != ra2::sim::kInvalidBody &&
                (!st.ctrlSpinIdxs.empty() || !st.ctrlFireIdxs.empty() ||
                 !st.ctrlAlwaysOnIdxs.empty() || !st.ctrlGrabIdxs.empty() ||
                 !st.turretServoCtrlIdxs.empty() || !st.turretFireCtrlIdxs.empty())) {
                st.hasAiDrive = true;
            }
            if (st.isJudge) {
                st.judgeMotorComp = (b && b->motorId) ? *b->motorId : (prof ? prof->defaultMotorId : 8);
                st.judgeReloadDelay = (b && b->reload) ? std::max(1, *b->reload)
                                                       : (prof && prof->defaultReloadTicks > 0 ? prof->defaultReloadTicks : 4);
                st.judgeBetaForce = (b && b->betaForce) ? *b->betaForce : 0.f;
                // Retail Judge.py line 40 never overwrites self.tolerance with args['Tolerance'].
                st.judgeTolerance = 3.1415927f / 8.f;
                ctrlMatchIdx(prof && !prof->hammerChannel.empty() ? prof->hammerChannel : "hammer", st.judgeHammerCtrlIdxs);
                if (b && !b->triggers.empty()) {
                    for (const std::string& tn : b->triggers) ctrlMatchIdx(lower(tn), st.judgeFireCtrlIdxs);
                } else {
                    ctrlMatchIdx("fire", st.judgeFireCtrlIdxs);
                }
                const std::string zName = (b && !b->zone.empty()) ? lower(b->zone) : "weapon";
                for (size_t zi = 0; zi < s.zones.size() && zi < st.botZoneIds.size(); ++zi) {
                    if (lower(s.zones[zi].name) == zName) st.judgeZoneIdxs.push_back(static_cast<int>(zi));
                }
                if (st.judgeZoneIdxs.empty()) {
                    for (size_t zi = 0; zi < st.botZoneIds.size(); ++zi) st.judgeZoneIdxs.push_back(static_cast<int>(zi));
                }
                for (size_t di = 0; di < st.drives.size(); ++di) {
                    if (st.drives[di].comp == st.judgeMotorComp && st.drives[di].hinge >= 0) {
                        st.judgeDriveIdx = static_cast<int>(di);
                        break;
                    }
                }
                if (st.judgeDriveIdx < 0 && !st.judgeHammerCtrlIdxs.empty()) {
                    for (size_t di = 0; di < st.drives.size(); ++di) {
                        if (st.drives[di].wheel >= 0 || st.drives[di].hinge < 0) continue;
                        bool refsHammer = false;
                        for (const auto& cl : st.drives[di].compiledLinks) {
                            if (std::find(st.judgeHammerCtrlIdxs.begin(), st.judgeHammerCtrlIdxs.end(), cl.sigIdx) != st.judgeHammerCtrlIdxs.end()) {
                                refsHammer = true;
                                break;
                            }
                        }
                        if (refsHammer) { st.judgeDriveIdx = static_cast<int>(di); break; }
                    }
                }
                const float rawStart = (b && b->startAngle) ? *b->startAngle
                                                            : (prof ? prof->defaultStartAngle : 3.1415927f);
                const float startMag = std::fabs(rawStart);
                if (startMag < 1e-3f) {
                    st.judgeTargetJoltAngle = 0.f;
                } else if (st.judgeDriveIdx >= 0 && !st.judgeHammerCtrlIdxs.empty()) {
                    std::vector<float> testRet(st.sigSize, 0.f);
                    for (int idx : st.judgeHammerCtrlIdxs) testRet[idx] = -1.f;
                    const float retT = evalLinksInit(st.drives[st.judgeDriveIdx].compiledLinks, testRet, 0, 1);
                    const float retVel = motorSign * retT * st.drives[st.judgeDriveIdx].speed;
                    if (std::fabs(retVel) > 1e-4f) st.judgeTargetJoltAngle = (retVel > 0.f) ? startMag : -startMag;
                    else st.judgeTargetJoltAngle = -rawStart;
                } else {
                    st.judgeTargetJoltAngle = -rawStart;
                }
                if (std::getenv("RA2_DBGJUDGE")) {
                    std::fprintf(stderr, "[JUDGE INIT] slot=%d(%s) motorComp=%d driveIdx=%d rawStart=%.3f targetJolt=%.3f reload=%d beta=%.0f hammerCtrls=%zu fireCtrls=%zu zones=%zu\n",
                                 i, s.bot.name.c_str(), st.judgeMotorComp, st.judgeDriveIdx, rawStart,
                                 st.judgeTargetJoltAngle, st.judgeReloadDelay, st.judgeBetaForce,
                                 st.judgeHammerCtrlIdxs.size(), st.judgeFireCtrlIdxs.size(), st.judgeZoneIdxs.size());
                }
            }
            if (prof) {
                for (const std::string& sr : prof->srimechTriggers) ctrlMatchIdx(sr, st.ctrlSrimechIdxs);
                if (!st.isPoker && !st.isJudge && !prof->zoneRules.empty()) {
                    for (size_t ri = 0; ri < prof->zoneRules.size(); ++ri) {
                        const AiZoneRule& xr = prof->zoneRules[ri];
                        BotSimState::AiZoneRuleState rs;
                        const std::vector<std::string>& trigNames = (ri == 0 && b && !b->triggers.empty()) ? b->triggers : xr.triggers;
                        for (const std::string& tn : trigNames) ctrlMatchIdx(lower(tn), rs.ctrlIdxs);
                        if (rs.ctrlIdxs.empty()) continue;
                        const std::string zName = (ri == 0 && b && !b->zone.empty()) ? lower(b->zone) : xr.zone;
                        for (size_t zi = 0; zi < s.zones.size() && zi < st.botZoneIds.size(); ++zi) {
                            if (lower(s.zones[zi].name) == zName) rs.zoneIdxs.push_back(static_cast<int>(zi));
                        }
                        const int rTicks = (b && b->reload) ? *b->reload : xr.reloadTicks;
                        rs.reloadSecs = std::max(0, rTicks) * botai::Brain::kTickInterval;
                        st.aiZoneRules.push_back(std::move(rs));
                    }
                }
            }
            for (const BotLink& l : s.bot.links) {
                if (l.control < 0 || l.function.find("Fire") == std::string::npos) continue;
                const int idx = (l.control << 4) | (l.axis & 0xF);
                if (idx < 0 || idx >= st.sigSize) continue;
                auto inVec = [](const std::vector<int>& v, int x) {
                    return std::find(v.begin(), v.end(), x) != v.end();
                };
                if (inVec(st.ctrlSpinIdxs, idx) || inVec(st.ctrlFwdIdxs, idx) ||
                    inVec(st.ctrlTurnIdxs, idx) || inVec(st.ctrlAlwaysOnIdxs, idx)) {
                    continue;
                }
                std::string ctlName;
                for (const BotControl& ctl : s.bot.controls) {
                    if (ctl.kind[0] == l.control && (ctl.kind[1] & 0xF) == (l.axis & 0xF)) {
                        ctlName = lower(ctl.name);
                        break;
                    }
                }
                BotSimState::AiFireLink afl;
                afl.comp = l.component;
                afl.idx = idx;
                if (!ctlName.empty()) {
                    for (size_t zi = 0; zi < s.zones.size() && zi < st.botZoneIds.size(); ++zi) {
                        if (lower(s.zones[zi].name) == ctlName) {
                            afl.hasMatchingZone = true;
                            afl.zoneIdxs.push_back(static_cast<int>(zi));
                        }
                    }
                    for (size_t ti = 0; ti < st.pokerTriggers.size(); ++ti) {
                        if (st.pokerTriggers[ti] == ctlName) { afl.trigOrder = static_cast<int>(ti); break; }
                    }
                    const bool inSrimech = std::find(st.ctrlSrimechIdxs.begin(), st.ctrlSrimechIdxs.end(), idx) != st.ctrlSrimechIdxs.end();
                    const bool inFire = std::find(st.ctrlFireIdxs.begin(), st.ctrlFireIdxs.end(), idx) != st.ctrlFireIdxs.end();
                    bool inZoneRule = false;
                    for (const auto& zr : st.aiZoneRules) {
                        if (std::find(zr.ctrlIdxs.begin(), zr.ctrlIdxs.end(), idx) != zr.ctrlIdxs.end()) {
                            inZoneRule = true;
                            break;
                        }
                    }
                    afl.isSrimechOnly = (inSrimech && !inFire && !inZoneRule &&
                                         (st.isGrabber || ctlName == "srimech" || ctlName == "srm"));
                }
                st.aiFireLinks.push_back(std::move(afl));
            }
            st.aiInitialized = true;
        }
        if (headless || !shot.empty() || dropShot || benchSecs > 0.f) {
            matchPhase = MatchPhase::Fighting;
            countdownRem = 0.f;
            introTimer = 0.f;
        }
        if (!arena.sourcePath.empty()) {
            const std::string scriptMod = ra2::script::findArenaScriptModule(
                arena.sourcePath, arenaScriptHost.moduleSearchRoots());
            if (!scriptMod.empty()) {
                if (!arenaScript.loadModule(&arenaScriptHost, scriptMod, hazardsEnabled)) {
                    std::fprintf(stderr, "[SCRIPT] load '%s' failed: %s\n",
                                 scriptMod.c_str(), arenaScript.lastError().c_str());
                } else {
                    drainScriptXtraOps();
                    if (matchPhase == MatchPhase::Fighting) arenaScript.activate(true);
                }
            }
        }
        if (!(headless || !shot.empty() || dropShot || benchSecs > 0.f) && ra2Cfg.arenaIntros) {
            matchPhase = MatchPhase::Intro;
            introTimer = 0.f;
            introDuration = 5.5f;
            countdownRem = 0.f;
            countdownLastSec = 4;
            applyFocus(-1);
            pitch = 24.f;
            introMusicTrack = pickAudioVariant(ra2::audio::introMusicTracks());
            if (audio.isEnabled() && !musicPreviewActive) {
                audio.playMusic(introMusicTrack, 0.45f, false);
            }
            const auto welc = ra2::audio::arenaWelcomeLines(arenaPath);
            if (!welc.empty()) {
                announcerQueue.enqueue(pickAudioVariant(welc), ra2::audio::AnnouncerPriority::High, 0.90f, 6.0f, false);
            }
            const auto flav = ra2::audio::arenaFlavorIntroLines(arenaPath);
            if (!flav.empty()) {
                announcerQueue.enqueue(pickAudioVariant(flav), ra2::audio::AnnouncerPriority::Normal, 0.88f, 6.0f, false);
            }
        } else if (!(headless || !shot.empty() || dropShot || benchSecs > 0.f)) {
            beginMatchCountdown(false);
        }
        physics->optimizeBroadPhase();
        if (benchProf.enabled) benchProf.startDropMs = benchDeltaMs(tDrop0, std::chrono::steady_clock::now());
    };
    auto loadAnnihilatorRoundSlots = [&]() {
        const int nSpawns = std::max(1, static_cast<int>(arena.startPoints.size()));
        int nextSp = 0;
        for (int i = 0; i < static_cast<int>(slots.size()); ++i) {
            if (!annih.isActive(i) || slots[i].mode == 0 || slots[i].path.empty()) {
                unloadGpuParts(slots[i].gpu);
                slots[i].chassisDeform.clear();
                slots[i].chassisDecals.clear();
                slots[i].chassisGpuIdx = -1;
                slots[i].loaded = false;
                continue;
            }
            slots[i].spawn = nextSp++ % nSpawns;
            loadSlot(i);
            if (!headless && texSplash.id) drawSplashFrame(false);
        }
        if (!annih.isActive(0)) {
            applyFocus(-1);
        }
    };
    auto startAnnihilatorTournament = [&]() {
        loadAllActiveSlots();
        std::vector<bool> loadedMask(slots.size(), false);
        for (size_t i = 0; i < slots.size(); ++i) loadedMask[i] = slots[i].loaded;
        annih.startTournament(loadedMask);
        startDrop();
    };
    auto advanceAnnihilatorRound = [&]() {
        annih.beginNextRound();
        loadAnnihilatorRoundSlots();
        startDrop();
        if (matchPhase == MatchPhase::Intro) beginMatchCountdown(false);
    };
    // Sets every driven axle of a bot from its precompiled control links (zero heap allocations).
    auto evalPairLinks = [&](const Drive& d, const std::vector<float>& signal, std::uint8_t rolePos, std::uint8_t roleNeg) {
        float total = 0.f;
        for (const auto& cl : d.compiledLinks) {
            if (cl.role != rolePos && cl.role != roleNeg) continue;
            if (cl.sigIdx < 0 || cl.sigIdx >= static_cast<int>(signal.size())) continue;
            const float halfMag = std::max(0.f, signal[cl.sigIdx] * cl.sign);
            if (cl.role == roleNeg) total -= halfMag;
            else total += halfMag;
        }
        return std::clamp(total, -1.f, 1.f);
    };
    auto fireOf = [&](const Drive& d, const std::vector<float>& signal) {
        for (const auto& cl : d.compiledLinks) {
            if (cl.role != 2) continue;
            if (cl.sigIdx >= 0 && cl.sigIdx < static_cast<int>(signal.size()) && std::fabs(signal[cl.sigIdx]) > 0.5f) return true;
        }
        return false;
    };
    auto applyDrive = [&](int slot, const std::vector<float>& signal) {
        if (slot < 0 || slot >= static_cast<int>(sim.size())) return;
        for (Drive& d : sim[slot].drives) {
            if (d.detached) {
                d.lastThrottle = 0.f;
                continue;
            }
            d.lastThrottle = 0.f;
            if (d.piston >= 0) {
                physics->triggerBurstPiston(d.piston, fireOf(d, signal));
            } else if (d.slider >= 0) {
                const float e = evalPairLinks(d, signal, 0, 1);
                const float maxForce = d.gain * pistonForceScale;
                if (d.isServo) {
                    const float throttleFrac = std::fabs(e) * sim[slot].combat.compHpScale(d.comp);
                    physics->setSliderServo(d.slider, e == 0.f ? 0.f : e * d.speed,
                                            maxForce * 4.0f, maxForce * 6.0f, throttleFrac);
                } else {
                    physics->setSliderMotor(d.slider, e == 0.f ? 0.f : e * d.speed, maxForce);
                }
            } else if (d.burst >= 0) {
                physics->triggerBurstMotor(d.burst, fireOf(d, signal));
            } else if (d.isSteering && d.wheel >= 0) {
                const float thr = evalPairLinks(d, signal, 3, 4);
                const float stv = evalPairLinks(d, signal, 5, 6);
                d.lastThrottle = thr;
                physics->setWheelDrive(d.wheel, motorSign * thr * d.gain * torqueScale * wheelDriveScale, motorSign * thr);
                physics->setWheelSteer(d.wheel, stv * 0.61f);
            } else if (d.isSteering) {
                // Wheel detached from an intact Steering hub: keep its kingpin steerHinge attached without spin-motor drive.
                d.lastThrottle = 0.f;
            } else if (d.wheel >= 0) {
                const float t = evalPairLinks(d, signal, 0, 1);
                d.lastThrottle = t;
                physics->setWheelDrive(d.wheel, motorSign * t * d.gain * torqueScale * wheelDriveScale, motorSign * t);
            } else if (d.isServo) {
                const float t = evalPairLinks(d, signal, 0, 1);
                d.lastThrottle = t;
                const float activeTorque = d.gain * torqueScale * 4.5f;
                const float holdTorque = d.gain * torqueScale * 8.0f;
                const float throttleFrac = std::fabs(t) * sim[slot].combat.compHpScale(d.comp);
                bool thrusterFiring = false;
                if (d.bodyIdx > 0) {
                    for (const Drive& pd : sim[slot].drives) {
                        if (!pd.detached && pd.piston >= 0 && pd.parentBodyIdx == d.bodyIdx &&
                            physics->burstPistonState(pd.piston) == ra2::sim::PhysicsWorld::BurstState::Firing) {
                            thrusterFiring = true;
                            break;
                        }
                    }
                }
                physics->setHingeServo(d.hinge, motorSign * t * d.speed, activeTorque, holdTorque, throttleFrac, thrusterFiring);
            } else if (d.hingeLocked) {
                d.lastThrottle = 0.f;
                physics->setHingeMotor(d.hinge, 0.f, 0.f, 0.f);
            } else {
                const float t = evalPairLinks(d, signal, 0, 1);
                d.lastThrottle = t;
                const float power = d.gain * torqueScale * kMotorPowerFrac;
                const float throttleFrac = !d.freewheel ? (std::fabs(t) * sim[slot].combat.compHpScale(d.comp)) : -1.f;
                if (d.hingeLimited && t == 0.f) {
                    physics->setHingeMotor(d.hinge, 0.f, 0.f, 0.f);
                } else {
                    const float cmdSpeed = d.hingeLimited ? d.speed : ra2::sim::ra2EffectiveSpinSpeed(d.speed);
                    physics->setHingeMotor(d.hinge, motorSign * t * cmdSpeed, t == 0.f && d.freewheel ? power * 0.5f : power, throttleFrac);
                }
            }
        }
        auto evalCheatPair = [&](const std::vector<Drive::CompiledLink>& links, std::uint8_t rPos, std::uint8_t rNeg) {
            float total = 0.f;
            for (const auto& cl : links) {
                if (cl.role != rPos && cl.role != rNeg) continue;
                if (cl.sigIdx < 0 || cl.sigIdx >= static_cast<int>(signal.size())) continue;
                const float mag = std::max(0.f, signal[cl.sigIdx] * cl.sign);
                total += (cl.role == rNeg) ? -mag : mag;
            }
            return std::clamp(total, -1.f, 1.f);
        };
        auto evalCheatFire = [&](const std::vector<Drive::CompiledLink>& links) {
            for (const auto& cl : links) {
                if (cl.role != 2) continue;
                if (cl.sigIdx >= 0 && cl.sigIdx < static_cast<int>(signal.size()) && std::fabs(signal[cl.sigIdx]) > 0.25f)
                    return std::clamp(std::fabs(signal[cl.sigIdx]), 0.f, 1.f);
            }
            return 0.f;
        };
        for (auto& cs : sim[slot].cannons) {
            cs.fireCmd = !cs.detached && (evalCheatFire(cs.compiledLinks) > 0.5f);
        }
        for (auto& fl : sim[slot].flamers) {
            fl.cmdMag = fl.detached ? 0.f : evalCheatFire(fl.compiledLinks);
        }
        for (auto& hv : sim[slot].hovers) {
            if (hv.detached || hv.hoverId < 0) continue;
            hv.fwd = evalCheatPair(hv.compiledLinks, 3, 4);
            hv.turn = evalCheatPair(hv.compiledLinks, 5, 6);
            physics->setHovercraftInput(hv.hoverId, hv.fwd, hv.turn);
        }
        for (auto& mg : sim[slot].magnets) {
            if (mg.detached || mg.magnetId < 0) continue;
            mg.strength = evalCheatPair(mg.compiledLinks, 0, 1);
            physics->setMagnetInput(mg.magnetId, mg.strength);
        }
    };
    const bool dbgBurst = std::getenv("RA2_DBGBURST") != nullptr;
    auto logBurstTransitions = [&]() {
        if (!dbgBurst || !physics) return;
        static const char* const kStateNames[] = {"Idle", "Firing", "Holding", "Retracting"};
        for (size_t s = 0; s < sim.size(); ++s) {
            for (Drive& d : sim[s].drives) {
                if (d.detached || d.burst < 0) continue;
                const auto st = physics->burstMotorState(d.burst);
                if (st != d.lastBurstState) {
                    const float ang = physics->hingeAngle(d.hinge);
                    const int prevI = static_cast<int>(d.lastBurstState);
                    const int curI = static_cast<int>(st);
                    std::fprintf(stderr, "[BURST] t=%.2fs slot=%zu(%s) comp=%d %s->%s angle=%.3f%s\n",
                                 matchElapsed, s + 1, slots[s].bot.name.c_str(), d.comp,
                                 kStateNames[prevI], kStateNames[curI], ang,
                                 (sim[s].dropBody != ra2::sim::kInvalidBody &&
                                  (1.f - 2.f * (physics->orientation(sim[s].dropBody).x * physics->orientation(sim[s].dropBody).x +
                                                physics->orientation(sim[s].dropBody).z * physics->orientation(sim[s].dropBody).z)) < 0.f)
                                     ? " inverted=1" : "");
                    d.lastBurstState = st;
                }
            }
        }
    };
    const bool dbgPiston = std::getenv("RA2_DBGPISTON") != nullptr;
    auto logPistonTransitions = [&]() {
        if (!dbgPiston || !physics) return;
        static const char* const kStateNames[] = {"Idle", "Firing", "Holding", "Retracting"};
        for (size_t s = 0; s < sim.size(); ++s) {
            for (Drive& d : sim[s].drives) {
                if (d.detached || d.piston < 0) continue;
                const auto st = physics->burstPistonState(d.piston);
                if (st != d.lastPistonState) {
                    const float pos = physics->sliderPosition(d.slider);
                    std::fprintf(stderr, "[PISTON] t=%.2fs slot=%zu(%s) comp=%d %s->%s pos=%.3f\n",
                                 matchElapsed, s + 1, slots[s].bot.name.c_str(), d.comp,
                                 kStateNames[static_cast<int>(d.lastPistonState)],
                                 kStateNames[static_cast<int>(st)], pos);
                    d.lastPistonState = st;
                }
            }
        }
    };
    auto pollWeaponFireAudio = [&]() {
        const bool liveArenaSim = (screen == Scr::Match ||
                                   (screen == Scr::Workshop && ws.tab == WorkshopState::Tab::TestRobot && ws.testActive));
        if (!audio.isEnabled() || !physics || !liveArenaSim || showControls) return;
        const float slowPitch = (kTimeScales[timeScaleIdx] < 1.f) ? std::max(0.60f, kTimeScales[timeScaleIdx]) : 1.f;
        for (size_t s = 0; s < sim.size(); ++s) {
            if (sim[s].eliminated) continue;
            const auto ps = physics->botPowerStatus(static_cast<int>(s));
            auto drivePos = [&](const Drive& d) -> Vec3 {
                if (d.bodyIdx >= 0 && d.bodyIdx < static_cast<int>(sim[s].simBodies.size()) &&
                    sim[s].simBodies[d.bodyIdx] != ra2::sim::kInvalidBody) {
                    const auto p = physics->position(sim[s].simBodies[d.bodyIdx]);
                    return {p.x, p.y, p.z};
                }
                if (sim[s].dropBody != ra2::sim::kInvalidBody) {
                    const auto p = physics->position(sim[s].dropBody);
                    return {p.x, p.y, p.z};
                }
                return {0.f, 0.f, 0.f};
            };
            for (Drive& d : sim[s].drives) {
                if (d.detached) continue;
                if (d.burst >= 0) {
                    const auto st = physics->burstMotorState(d.burst);
                    if (st == ra2::sim::PhysicsWorld::BurstState::Firing &&
                        d.lastAudioBurstState != ra2::sim::PhysicsWorld::BurstState::Firing &&
                        !d.fireSound.empty()) {
                        const float pwr = std::clamp(ps.elecScale * sim[s].combat.compHpScale(d.comp), 0.f, 1.f);
                        const float vol = 0.78f * (0.55f + 0.45f * pwr);
                        const float pitch = (0.94f + 0.06f * pwr + (nextAudioRand01() - 0.5f) * 0.04f) * slowPitch;
                        audio.play3D(d.fireSound, drivePos(d), vol, pitch, 7.0f, 55.0f);
                    }
                    d.lastAudioBurstState = st;
                }
                if (d.piston >= 0) {
                    const auto st = physics->burstPistonState(d.piston);
                    if (st == ra2::sim::PhysicsWorld::BurstState::Firing &&
                        d.lastAudioPistonState != ra2::sim::PhysicsWorld::BurstState::Firing &&
                        !d.fireSound.empty()) {
                        const float pwr = std::clamp(ps.airScale * sim[s].combat.compHpScale(d.comp), 0.f, 1.f);
                        const float vol = 0.78f * (0.55f + 0.45f * pwr);
                        const float pitch = (0.94f + 0.06f * pwr + (nextAudioRand01() - 0.5f) * 0.04f) * slowPitch;
                        audio.play3D(d.fireSound, drivePos(d), vol, pitch, 7.0f, 55.0f);
                    }
                    d.lastAudioPistonState = st;
                }
            }
        }
    };
    // Links refer to a control by its id (first number of its "kind" triple), not by its position in the file.
    auto makeSignals = [&](int slot, auto&& valueOf) {
        std::vector<float> sig;
        for (const BotControl& c : slots[slot].bot.controls) {
            const int id = c.kind[0], ax = c.kind[1] & 0xF;
            if (id < 0 || id > 64) continue;
            const int idx = (id << 4) | ax;
            if (static_cast<int>(sig.size()) <= idx) sig.resize(idx + 1, 0.f);
            sig[idx] = valueOf(c);
        }
        return sig;
    };
    auto pollPlayerSwitchInputs = [&](int slot, bool testRobotDualInput) {
        if (slot < 0 || slot >= static_cast<int>(slots.size()) || slot >= static_cast<int>(sim.size())) return;
        std::map<int, bool>& swState = sim[slot].switchStates;
        const auto src = slots[slot].inputSource;
        const bool useKb = testRobotDualInput || (src == ra2::input::InputSource::Keyboard);
        if (useKb) {
            for (const BotControl& c : slots[slot].bot.controls) {
                if (c.kind[2] != ra2::wiring::kCtrlSwitch) continue;
                const int id = c.kind[0], ax = c.kind[1] & 0xF;
                if (id < 0 || id > 64) continue;
                const int idx = (id << 4) | ax;
                if (!c.keys.empty() && c.keys[0] > 0) {
                    const int rk = diToRaylib(c.keys[0]);
                    if (rk != KEY_NULL && IsKeyPressed(rk)) swState[idx] = !swState[idx];
                }
            }
        }
        const int gi = ra2::input::gamepadIndex(src);
        if (gi >= 0 && gi < 4 && gpConnected[gi]) {
            ra2::input::pollGamepadSwitchEdges(sim[slot].gamepadMap, curGamepads[gi], prevGamepads[gi], swState);
        }
        if (testRobotDualInput && gi != 0 && gpConnected[0]) {
            ra2::input::pollGamepadSwitchEdges(sim[slot].gamepadMap, curGamepads[0], prevGamepads[0], swState);
        }
    };
    auto humanSignals = [&](int slot, bool testRobotDualInput) -> const std::vector<float>& {
        std::vector<float>& sig = sim[slot].cmdSignals;
        std::fill(sig.begin(), sig.end(), 0.f);
        std::map<int, bool>& swState = sim[slot].switchStates;
        const auto src = slots[slot].inputSource;
        const bool useKb = testRobotDualInput || (src == ra2::input::InputSource::Keyboard);
        if (useKb) {
            for (const BotControl& c : slots[slot].bot.controls) {
                const int id = c.kind[0], ax = c.kind[1] & 0xF;
                if (id < 0 || id > 64) continue;
                const int idx = (id << 4) | ax;
                if (static_cast<int>(sig.size()) <= idx) sig.resize(idx + 1, 0.f);
                if (c.kind[2] == ra2::wiring::kCtrlSwitch) {
                    sig[idx] = swState[idx] ? 1.f : 0.f;
                } else {
                    auto down = [&](size_t k) { return k < c.keys.size() && c.keys[k] > 0 && IsKeyDown(diToRaylib(c.keys[k])); };
                    sig[idx] = c.keys.size() >= 2 ? (down(0) ? 1.f : 0.f) - (down(1) ? 1.f : 0.f) : (down(0) ? 1.f : 0.f);
                }
            }
        }
        const int gi = ra2::input::gamepadIndex(src);
        if (gi >= 0 && gi < 4 && gpConnected[gi]) {
            ra2::input::evalGamepadSignals(sim[slot].gamepadMap, curGamepads[gi], swState, sig, useKb);
        }
        if (testRobotDualInput && gi != 0 && gpConnected[0]) {
            ra2::input::evalGamepadSignals(sim[slot].gamepadMap, curGamepads[0], swState, sig, true);
        }
        return sig;
    };
    auto autoSignals = [&](int slot) {
        const bool turn = std::getenv("RA2_AUTOTURN") != nullptr;
        const bool osc = std::getenv("RA2_AUTOOSC") != nullptr;
        const long sec = physics ? static_cast<long>(physics->stepCount() / ra2::sim::PhysicsWorld::kStepHz) : 0;
        return makeSignals(slot, [&](const BotControl& c) {
            if (osc) {
                if (c.name == "Forward") return sec % 2 == 0 ? 1.f : -1.f;
                if (c.name == "LeftRight") return (sec / 2) % 2 == 0 ? 0.5f : -0.5f;
                return 0.f;
            }
            if (const char* sp = std::getenv("RA2_AUTOSPIN")) if (c.name == sp) return 1.f;
            return c.name == (turn ? "LeftRight" : "Forward") ? 1.f : 0.f;
        });
    };
    std::vector<BotSnap> botSnaps;
    std::vector<int> activeAiSlots;
    const std::vector<float> kZeroSignals(65, 0.f);
    // Snapshot all bot poses once per tick (O(N) Jolt reads), then run AI brains & A* in parallel across cores.
    auto snapshotBots = [&]() {
        const size_t n = sim.size();
        botSnaps.resize(n);
        for (size_t j = 0; j < n; ++j) {
            BotSnap& bs = botSnaps[j];
            bs.eliminated = sim[j].eliminated;
            bs.immobileT = sim[j].immobileT;
            bs.team = slots[j].team;
            bs.radius = std::clamp(slots[j].boundRadius, 0.6f, 2.2f);
            bs.isHuman = ra2::input::isHumanSource(slots[j].inputSource) && !autoDrive && !headless;
            const ra2::sim::BodyId b = sim[j].dropBody;
            bs.valid = (b != ra2::sim::kInvalidBody);
            if (!bs.valid) continue;
            const auto p = physics->position(b);
            const auto q = physics->orientation(b);
            const auto v = physics->linearVelocity(b);
            const auto w = physics->angularVelocity(b);
            bs.px = p.x; bs.py = p.y; bs.pz = p.z;
            bs.qx = q.x; bs.qy = q.y; bs.qz = q.z; bs.qw = q.w;
            bs.vx = v.x; bs.vy = v.y; bs.vz = v.z;
            bs.wx = w.x; bs.wy = w.y; bs.wz = w.z;
        }
    };
    auto computeAiSignalsForSlot = [&](int slot, float dt) {
        const Slot& s = slots[slot];
        BotSimState& st = sim[slot];
        std::vector<float>& out = st.cmdSignals;
        out.assign(st.sigSize, 0.f);
        if (!st.aiInitialized || !st.hasAiDrive || !st.brain) return;
        const BotSnap& me = botSnaps[slot];
        if (!me.valid) return;
        const float tx = 2.f * (me.qy * st.nfz);
        const float ty = 2.f * (me.qz * st.nfx - me.qx * st.nfz);
        const float tz = 2.f * (-me.qy * st.nfx);
        float wx = st.nfx + me.qw * tx + (me.qy * tz - me.qz * ty);
        float wz = st.nfz + me.qw * tz + (me.qx * ty - me.qy * tx);
        const float wl = std::hypot(wx, wz);
        if (wl < 1e-4f) return;
        wx /= wl; wz /= wl;

        botai::Self sense;
        sense.pos = {me.px, me.pz};
        sense.fwd = {wx, wz};
        sense.y = me.py;
        sense.speed = me.vx * wx + me.vz * wz;
        sense.yawRate = me.wy;
        sense.time = static_cast<float>(physics->stepCount()) / ra2::sim::PhysicsWorld::kStepHz;
        if (st.immobileT > kImmobileGrace) sense.immobileFor = st.immobileT - kImmobileGrace;
        auto hasLiveTargetInZone = [&](ra2::sim::PhysicsWorld::ZoneId zid) {
            for (int grp : physics->zoneOccupants(zid)) {
                if (grp < 0 || grp >= static_cast<int>(botSnaps.size()) || grp == slot) continue;
                if (matchType == MatchType::TeamMatch && botSnaps[grp].team == me.team) continue;
                if (!botSnaps[grp].eliminated && botSnaps[grp].immobileT <= kImmobileGrace) return true;
            }
            return false;
        };
        if (!st.whipZone.empty()) {
            bool hasMatching = false;
            for (size_t zi = 0; zi < s.zones.size() && zi < st.botZoneIds.size(); ++zi) {
                if (lower(s.zones[zi].name) == st.whipZone) {
                    hasMatching = true;
                    if (hasLiveTargetInZone(st.botZoneIds[zi])) { sense.inSmartZone = true; break; }
                }
            }
            if (!hasMatching) {
                for (auto zid : st.botZoneIds) {
                    if (hasLiveTargetInZone(zid)) { sense.inSmartZone = true; break; }
                }
            }
        } else {
            for (auto zid : st.botZoneIds) {
                if (hasLiveTargetInZone(zid)) { sense.inSmartZone = true; break; }
            }
        }
        const bool isInverted = (1.f - 2.f * (me.qx * me.qx + me.qz * me.qz)) < 0.f;
        sense.inverted = !matchOver && isInverted;
        std::vector<botai::Enemy> enemies;
        enemies.reserve(botSnaps.size());
        for (int j = 0; j < static_cast<int>(botSnaps.size()); ++j) {
            const BotSnap& ej = botSnaps[j];
            if (j == slot || !ej.valid || ej.eliminated) continue;
            if (matchType == MatchType::TeamMatch && ej.team == me.team) continue;
            int& view = st.writeOff[j];
            if (ej.immobileT > kImmobileGrace) {
                if (view == 0) {
                    st.aiRngState ^= st.aiRngState << 13;
                    st.aiRngState ^= st.aiRngState >> 17;
                    st.aiRngState ^= st.aiRngState << 5;
                    view = (st.aiRngState % 10 == 0) ? 2 : 1;
                }
                if (view == 1) continue;
            } else view = 0;
            enemies.push_back({j, {ej.px, ej.pz}, ej.isHuman, ej.py, {ej.vx, ej.vz}});
        }
        botai::KothInfo kothInfo;
        const botai::KothInfo* kothPtr = nullptr;
        if (matchType == MatchType::KingOfTheHill && kingZoneIdx >= 0 && kingZoneIdx < static_cast<int>(arenaZoneIds.size())) {
            kothInfo.active = true;
            kothInfo.center = kingZoneCenter;
            kothInfo.y = kingZoneY;
            kothInfo.radius = kingZoneRadius;
            kothInfo.soleKingId = kothSoleKing;
            for (int grp : physics->zoneOccupants(arenaZoneIds[kingZoneIdx])) {
                if (grp == slot) { kothInfo.selfInZone = true; break; }
            }
            kothPtr = &kothInfo;
        }
        const botai::Output bo = st.brain->step(dt, sense, enemies, arenaHazards, &arenaNavGrid, kothPtr, &frameRepathBudget);
        const float go = bo.throttle / 100.f * st.driveSign * (isInverted ? -1.f : 1.f);
        const float turn = bo.turn / 100.f * st.steerSign;
        for (int idx : st.ctrlFwdIdxs) out[idx] = go;
        for (int idx : st.ctrlTurnIdxs) out[idx] = turn;
        const float fireVal = (bo.fire || bo.selfRight) ? 1.f : 0.f;
        if (!st.isJudge && st.aiZoneRules.empty()) {
            for (int idx : st.ctrlFireIdxs) out[idx] = fireVal;
        }
        float spinVal = bo.spin ? 1.f : 0.f;
        if (st.invertReverseSpin && sense.inverted) spinVal = -1.f;
        for (int idx : st.ctrlSpinIdxs) out[idx] = spinVal;
        for (int idx : st.ctrlWhipIdxs) out[idx] = bo.whipAnalog;
        if (st.isGrabber && !st.ctrlGrabIdxs.empty()) {
            bool grabOcc = false;
            bool hasMatchingGrabZone = false;
            for (size_t zi = 0; zi < s.zones.size() && zi < st.botZoneIds.size(); ++zi) {
                if (lower(s.zones[zi].name) == st.grabZone) {
                    hasMatchingGrabZone = true;
                    if (hasLiveTargetInZone(st.botZoneIds[zi])) { grabOcc = true; break; }
                }
            }
            if (!hasMatchingGrabZone) {
                for (auto zid : st.botZoneIds) {
                    if (hasLiveTargetInZone(zid)) { grabOcc = true; break; }
                }
            }
            const float grabVal = grabOcc ? st.grabCloseVal : st.grabOpenVal;
            for (int idx : st.ctrlGrabIdxs) out[idx] = grabVal;
        }
        for (int idx : st.ctrlAlwaysOnIdxs) out[idx] = 1.f;
        if (bo.selfRight) {
            for (int idx : st.ctrlSrimechIdxs) out[idx] = 1.f;
        }
        if (st.isTurret) {
            if (sense.inverted && !st.invertible) {
                for (int idx : st.turretServoCtrlIdxs) out[idx] = -1.f;
            } else if (sense.immobileFor >= 3.75f) {
                for (int idx : st.turretServoCtrlIdxs) out[idx] = 1.f;
                if (std::fmod(sense.immobileFor, 0.5f) < 0.15f) {
                    for (int idx : st.turretFireCtrlIdxs) out[idx] = 1.f;
                }
            } else if (!enemies.empty()) {
                float bestDist = 1e9f;
                float ex = me.px, ez = me.pz;
                for (const botai::Enemy& e : enemies) {
                    const float d = std::hypot(e.pos.x - me.px, e.pos.z - me.pz);
                    if (d < bestDist) { bestDist = d; ex = e.pos.x; ez = e.pos.z; }
                }
                const float dx = ex - me.px, dz = ez - me.pz;
                const float enemyYaw = std::atan2(wz * dx - wx * dz, wx * dx + wz * dz);
                const bool hasServo = (st.turretDriveIdx >= 0 &&
                                       st.turretDriveIdx < static_cast<int>(st.drives.size()) &&
                                       !st.drives[st.turretDriveIdx].detached &&
                                       !st.turretServoCtrlIdxs.empty());
                float turretYaw = 0.f;
                if (hasServo) {
                    turretYaw = st.turretAxisYSign * physics->hingeAngle(st.drives[st.turretDriveIdx].hinge) * (isInverted ? -1.f : 1.f);
                }
                constexpr float kPiF = 3.1415927f;
                constexpr float kTwoPiF = 6.2831853f;
                float err = enemyYaw - turretYaw;
                while (err > kPiF) err -= kTwoPiF;
                while (err < -kPiF) err += kTwoPiF;
                const bool aimed = !hasServo || (std::fabs(err) <= st.turretDelta);
                if (hasServo && !aimed) {
                    const float h = std::min(std::fabs(err), 1.75f);
                    const float mag = std::clamp((h / 1.5f) + 0.2f, 0.2f, 1.0f);
                    const float cmd = std::clamp(st.turretCmdSign * (err > 0.f ? mag : -mag) * (isInverted ? -1.f : 1.f), -1.f, 1.f);
                    for (int idx : st.turretServoCtrlIdxs) out[idx] = cmd;
                } else {
                    for (int idx : st.turretServoCtrlIdxs) out[idx] = 0.f;
                }
                bool inZone = !st.turretRequiresZone;
                if (st.turretRequiresZone) {
                    if (!st.turretZoneIdxs.empty()) {
                        for (int zi : st.turretZoneIdxs) {
                            if (hasLiveTargetInZone(st.botZoneIds[zi])) { inZone = true; break; }
                        }
                    } else {
                        inZone = sense.inSmartZone;
                    }
                }
                if (aimed && st.turretMayFire && bestDist <= st.turretServoRange && inZone) {
                    for (int idx : st.turretFireCtrlIdxs) out[idx] = 1.f;
                }
            }
        }

        if (st.isJudge) {
            st.judgeTickAcc += dt;
            while (st.judgeTickAcc >= botai::Brain::kTickInterval) {
                st.judgeTickAcc -= botai::Brain::kTickInterval;
                st.judgeFirePulse = false;
                if (st.judgeDriveIdx >= 0 && st.judgeDriveIdx < static_cast<int>(st.drives.size()) &&
                    !st.drives[st.judgeDriveIdx].detached) {
                    const float curAng = physics->hingeAngle(st.drives[st.judgeDriveIdx].hinge);
                    const bool atStart = std::fabs(curAng - st.judgeTargetJoltAngle) <= st.judgeTolerance;
                    bool hasTarget = false;
                    if (!st.judgeZoneIdxs.empty()) {
                        for (int zi : st.judgeZoneIdxs) {
                            if (hasLiveTargetInZone(st.botZoneIds[zi])) { hasTarget = true; break; }
                        }
                    } else {
                        hasTarget = sense.inSmartZone;
                    }
                    const float prevCmd = st.judgeHammerCmd;
                    if (st.judgeReloadTime <= 0 && !atStart) {
                        st.judgeHammerCmd = -1.f;
                    }
                    if ((hasTarget || sense.inverted) && atStart) {
                        st.judgeFirePulse = true;
                        st.judgeHammerCmd = 1.f;
                        st.judgeReloadTime = st.judgeReloadDelay;
                        if (!st.judgeFireCtrlIdxs.empty()) {
                            st.judgeTrigIdx = (st.judgeTrigIdx + 1) % static_cast<int>(st.judgeFireCtrlIdxs.size());
                        }
                    }
                    if (st.judgeReloadTime <= 0 && atStart) {
                        st.judgeHammerCmd = 0.f;
                    }
                    if (st.judgeReloadTime > 0) {
                        --st.judgeReloadTime;
                    }
                    if (std::getenv("RA2_DBGJUDGE") && (st.judgeHammerCmd != prevCmd || st.judgeFirePulse)) {
                        const char* stName = st.judgeFirePulse ? "FIRE"
                                           : (st.judgeHammerCmd < 0.f ? "RETRACT" : "HOLD");
                        std::fprintf(stderr, "[JUDGE] t=%.2fs slot=%d(%s) %s ang=%.3f target=%.3f reload=%d tgt=%d\n",
                                     matchElapsed, slot, s.bot.name.c_str(), stName,
                                     curAng, st.judgeTargetJoltAngle, st.judgeReloadTime, hasTarget ? 1 : 0);
                    }
                }
            }
            for (int idx : st.judgeHammerCtrlIdxs) out[idx] = st.judgeHammerCmd;
            if (st.judgeFirePulse && !st.judgeFireCtrlIdxs.empty()) {
                out[st.judgeFireCtrlIdxs[st.judgeTrigIdx % static_cast<int>(st.judgeFireCtrlIdxs.size())]] = 1.f;
            }
            return;
        }

        if (st.isPoker) st.pokerCooldown = std::max(0.f, st.pokerCooldown - dt);
        struct FireLinkReq { int comp; int idx; int trigOrder; bool want; };
        FireLinkReq reqBuf[16];
        std::vector<FireLinkReq> reqHeap;
        int nReqs = 0;
        const int totalLinks = static_cast<int>(st.aiFireLinks.size());
        FireLinkReq* reqs = totalLinks <= 16 ? reqBuf : (reqHeap.resize(totalLinks), reqHeap.data());
        for (const auto& afl : st.aiFireLinks) {
            bool matchingOcc = false;
            if (afl.hasMatchingZone) {
                for (int zi : afl.zoneIdxs) {
                    if (hasLiveTargetInZone(st.botZoneIds[zi])) { matchingOcc = true; break; }
                }
            }
            const bool shouldFire = bo.selfRight || (!afl.isSrimechOnly && (afl.hasMatchingZone ? matchingOcc : bo.fire));
            reqs[nReqs++] = {afl.comp, afl.idx, afl.trigOrder, shouldFire};
        }
        auto isCompIdle = [&](int comp) {
            for (const Drive& d : st.drives) {
                if (d.detached || d.comp != comp) continue;
                if (d.piston >= 0 && !physics->burstPistonReady(d.piston)) return false;
                if (d.burst >= 0 && physics->burstMotorState(d.burst) != ra2::sim::PhysicsWorld::BurstState::Idle) return false;
            }
            return true;
        };
        if (st.isPoker && st.pokerTriggers.size() > 1 && !bo.selfRight) {
            int chosen = -1;
            if (st.pokerCooldown <= 0.f) {
                const int tn = static_cast<int>(st.pokerTriggers.size());
                for (int off = 0; off < tn; ++off) {
                    const int cand = (st.pokerTrigIdx + off) % tn;
                    for (int ri = 0; ri < nReqs; ++ri) {
                        if (reqs[ri].trigOrder == cand && reqs[ri].want && isCompIdle(reqs[ri].comp)) { chosen = cand; break; }
                    }
                    if (chosen >= 0) {
                        st.pokerTrigIdx = (chosen + 1) % tn;
                        st.pokerCooldown = 0.5f;
                        break;
                    }
                }
            }
            for (int ri = 0; ri < nReqs; ++ri)
                out[reqs[ri].idx] = (reqs[ri].trigOrder >= 0 ? (reqs[ri].trigOrder == chosen) : reqs[ri].want) ? 1.f : 0.f;
        } else if (st.aiZoneRules.empty()) {
            for (int ri = 0; ri < nReqs; ++ri) out[reqs[ri].idx] = reqs[ri].want ? 1.f : 0.f;
        }
        if (!st.aiZoneRules.empty()) {
            for (BotSimState::AiZoneRuleState& zr : st.aiZoneRules) {
                zr.cooldown = std::max(0.f, zr.cooldown - dt);
                bool trig = false;
                if (!zr.zoneIdxs.empty()) {
                    for (int zi : zr.zoneIdxs) {
                        if (hasLiveTargetInZone(st.botZoneIds[zi])) { trig = true; break; }
                    }
                } else {
                    trig = sense.inSmartZone;
                }
                if (trig && zr.cooldown <= 0.f && !zr.ctrlIdxs.empty()) {
                    const int cidx = zr.ctrlIdxs[zr.rrIdx % static_cast<int>(zr.ctrlIdxs.size())];
                    out[cidx] = 1.f;
                    zr.rrIdx = (zr.rrIdx + 1) % static_cast<int>(zr.ctrlIdxs.size());
                    zr.cooldown = zr.reloadSecs;
                }
            }
            if (bo.selfRight && st.ctrlSrimechIdxs.empty()) {
                for (int ri = 0; ri < nReqs; ++ri) out[reqs[ri].idx] = 1.f;
            }
        }
    };
    auto stepAiBatch = [&](float dt, bool allowHumanPlayers) {
        const bool inTestRobotNow = (screen == Scr::Workshop && ws.tab == WorkshopState::Tab::TestRobot && ws.testActive);
        auto isSlotHumanNow = [&](size_t k) -> bool {
            if (!allowHumanPlayers || k >= slots.size()) return false;
            if (inTestRobotNow && k == 0) return true;
            return !autoDrive && ra2::input::isHumanSource(slots[k].inputSource);
        };
        const auto tAi0 = benchProf.enabled ? std::chrono::steady_clock::now() : std::chrono::steady_clock::time_point{};
        snapshotBots();
        if (!arenaNavGrid.empty()) {
            int elimCount = 0;
            for (const BotSnap& bs : botSnaps) {
                if (bs.valid && bs.eliminated && bs.py > arena.deathY + 0.05f) ++elimCount;
            }
            const float simTime = static_cast<float>(physics->stepCount()) / ra2::sim::PhysicsWorld::kStepHz;
            if (elimCount != lastDynElimCount || (elimCount > 0 && simTime >= nextDynNavStampT)) {
                dynNavObsScratch.clear();
                for (const BotSnap& bs : botSnaps) {
                    if (bs.valid && bs.eliminated && bs.py > arena.deathY + 0.05f) {
                        dynNavObsScratch.push_back({bs.px, bs.py, bs.pz, bs.radius});
                    }
                }
                arenaNavGrid.stampDynamicObstacles(dynNavObsScratch);
                lastDynElimCount = elimCount;
                nextDynNavStampT = simTime + 0.25f;
            }
        }
        frameRepathBudget.store(headless ? 16 : 8, std::memory_order_relaxed);
        activeAiSlots.clear();
        for (size_t k = 0; k < sim.size(); ++k) {
            if (sim[k].drives.empty() && !sim[k].hasAnyCheatbotActuator()) continue;
            if (sim[k].eliminated || (matchOver && static_cast<int>(k) != winnerSlot)) continue;
            if (isSlotHumanNow(k)) continue;
            activeAiSlots.push_back(static_cast<int>(k));
        }
        const auto tAi1 = benchProf.enabled ? std::chrono::steady_clock::now() : std::chrono::steady_clock::time_point{};
        const int nAi = static_cast<int>(activeAiSlots.size());
        if (nAi >= 8) {
            physics->parallelFor(nAi, 4, [&](int b, int e) {
                for (int ai = b; ai < e; ++ai) computeAiSignalsForSlot(activeAiSlots[ai], dt);
            });
        } else {
            for (int ai = 0; ai < nAi; ++ai) computeAiSignalsForSlot(activeAiSlots[ai], dt);
        }
        const auto tAi2 = benchProf.enabled ? std::chrono::steady_clock::now() : std::chrono::steady_clock::time_point{};
        for (size_t k = 0; k < sim.size(); ++k) {
            if (sim[k].drives.empty() && !sim[k].hasAnyCheatbotActuator()) continue;
            if (sim[k].eliminated || (matchOver && static_cast<int>(k) != winnerSlot)) {
                applyDrive(static_cast<int>(k), kZeroSignals);
            } else if (isSlotHumanNow(k)) {
                applyDrive(static_cast<int>(k), humanSignals(static_cast<int>(k), inTestRobotNow && k == 0));
            } else {
                applyDrive(static_cast<int>(k), sim[k].cmdSignals);
                if (sim[k].isJudge && sim[k].judgeBetaForce < 0.f && sim[k].dropBody != ra2::sim::kInvalidBody) {
                    int grounded = 0;
                    for (const Drive& d : sim[k].drives) {
                        if (!d.detached && d.wheel >= 0 && physics->wheelGrounded(d.wheel)) ++grounded;
                    }
                    if (grounded >= 2) {
                        const float avgFy = std::clamp(sim[k].judgeBetaForce * (8.f / 60.f), -25000.f, 0.f);
                        physics->applyBodyWorldImpulse(sim[k].dropBody, {0.f, avgFy * dt, 0.f});
                    }
                }
            }
        }
        if (benchProf.enabled) {
            const auto tAi3 = std::chrono::steady_clock::now();
            benchProf.curAiSnapMs += benchDeltaMs(tAi0, tAi1);
            benchProf.curAiThinkMs += benchDeltaMs(tAi1, tAi2);
            benchProf.curAiDriveMs += benchDeltaMs(tAi2, tAi3);
        }
    };
    auto markBotEliminated = [&](size_t k, ElimReason reason) {
        if (k >= sim.size() || sim[k].eliminated) return;
        sim[k].eliminated = true;
        sim[k].elimReason = reason;
        lastElimReason = reason;
        const char* rTxt = (reason == ElimReason::RingOut) ? "Eliminated"
                         : (reason == ElimReason::Destroyed) ? "Destroyed" : "Immobile";
        const std::string nm = (k < slots.size() && !slots[k].bot.name.empty())
                             ? slots[k].bot.name : ("Bot " + std::to_string(k + 1));
        recentElims.push_back(nm + " (" + rTxt + ")");
        if (recentElims.size() > 3) recentElims.erase(recentElims.begin());
        int aliveLoaded = 0;
        for (size_t j = 0; j < slots.size() && j < sim.size(); ++j) {
            if (slots[j].loaded && !sim[j].eliminated) ++aliveLoaded;
        }
        const bool activeAudio = audio.isEnabled() && screen == Scr::Match && !showControls && !showPauseMenu && !showOptions;
        crowdAudio.onElimination(audio, activeAudio, aliveLoaded <= 1);
        if (reason == ElimReason::Destroyed) {
            Vec3 elimPos{0.f, 0.f, 0.f};
            if (physics && sim[k].dropBody != ra2::sim::kInvalidBody) {
                const auto ep = physics->position(sim[k].dropBody);
                elimPos = {ep.x, ep.y, ep.z};
            } else if (k < slots.size()) {
                elimPos = {slots[k].target.x, slots[k].target.y, slots[k].target.z};
            }
            cinematicCam.onElimination(matchElapsed, {elimPos.x, elimPos.y, elimPos.z}, static_cast<int>(k), true);
        }
    };
    auto updateImmobility = [&](float dt) {
        for (size_t k = 0; k < sim.size(); ++k) {
            auto& st = sim[k];
            if (st.dropBody == ra2::sim::kInvalidBody || st.eliminated) continue;
            const auto p = physics->position(st.dropBody);
            if (p.y < arena.deathY) { markBotEliminated(k, ElimReason::RingOut); continue; }
            const auto w = physics->angularVelocity(st.dropBody);
            const auto q = physics->orientation(st.dropBody);
            if (!st.anchorSet) {
                float r = 0.f;
                for (const SimHull& h : slots[k].hulls) {
                    if (!h.isChassis) continue;
                    for (size_t i = 0; i + 2 < h.xyz.size(); i += 3) r = std::max(r, std::hypot(h.xyz[i], h.xyz[i + 2]));
                }
                if (r <= 0.f) {
                    for (const SimHull& h : slots[k].hulls)
                        for (size_t i = 0; i + 2 < h.xyz.size(); i += 3) r = std::max(r, std::hypot(h.xyz[i], h.xyz[i + 2]));
                }
                st.immobileR = std::clamp(r * 0.80f, 0.50f, 0.95f);
                st.invertible = gAi.isInvertible(slots[k].path, slots[k].bot.name);
                st.anchor = {p.x, p.y, p.z}; st.turned = 0.f; st.anchorSet = true;
            }
            const float upY = 1.f - 2.f * (q.x * q.x + q.z * q.z);
            const bool canTurnReset = (upY >= 0.2f) || st.invertible;
            if (canTurnReset) st.turned += w.y * dt;
            else st.turned = 0.f;
            const float dx = p.x - st.anchor.x, dy = p.y - st.anchor.y, dz = p.z - st.anchor.z;
            const float distXZ = std::hypot(dx, dz);
            const float immobileY = std::max(0.85f, st.immobileR);
            if (distXZ > st.immobileR || std::fabs(dy) > immobileY ||
                (canTurnReset && std::fabs(st.turned) > 3.14159f)) {
                st.anchor = {p.x, p.y, p.z}; st.turned = 0.f; st.immobileT = 0.f;
                st.lastImmobileBeepSec = -1;
            } else {
                st.immobileT += dt;
                if (st.immobileT > kImmobileGrace) {
                    const int rem = std::max(0, static_cast<int>(std::ceil(kImmobileGrace + kImmobileCountdown - st.immobileT)));
                    if (rem >= 1 && rem <= 10 && rem != st.lastImmobileBeepSec) {
                        st.lastImmobileBeepSec = rem;
                        if (audio.isEnabled() && screen == Scr::Match && (matchElapsed - crowdAudio.lastImmobileBeepT) >= 0.25f) {
                            audio.play3D("sounds\\immobile_countdown.wav", {p.x, p.y, p.z}, 0.55f, 1.0f, 10.0f, 55.0f);
                            crowdAudio.lastImmobileBeepT = matchElapsed;
                        }
                    }
                } else {
                    st.lastImmobileBeepSec = -1;
                }
            }
            if (st.immobileT > kImmobileGrace + kImmobileCountdown) { markBotEliminated(k, ElimReason::Immobile); }
        }
    };
    const bool dbgZone = std::getenv("RA2_DBGZONE") != nullptr;
    const bool dbgDmg = std::getenv("RA2_DBGDMG") != nullptr;
    auto syncBotCombatDegradation = [&](int botIdx) {
        if (!physics || botIdx < 0 || botIdx >= static_cast<int>(sim.size()) || botIdx >= static_cast<int>(slots.size())) return;
        const auto& st = sim[botIdx];
        const auto& s = slots[botIdx];
        float elecWeighted = 0.f, elecRateSum = 0.f;
        float airWeighted = 0.f, airRateSum = 0.f;
        for (size_t ci = 0; ci < s.bot.components.size() && ci < st.combat.comps.size(); ++ci) {
            const ComponentStats* cst = catalog.statsFor(s.bot.components[ci].file);
            if (!cst) continue;
            const float sc = st.combat.comps[ci].hpScale();
            if (cst->base == "Battery") {
                const float w = std::max(0.f, cst->elecRate);
                elecWeighted += w * sc;
                elecRateSum += w;
            } else if (cst->base == "AirTank") {
                const float w = std::max(0.f, cst->airRate);
                airWeighted += w * sc;
                airRateSum += w;
            }
        }
        physics->setBotPowerHpScale(botIdx, elecRateSum > 0.f ? (elecWeighted / elecRateSum) : 1.f,
                                    airRateSum > 0.f ? (airWeighted / airRateSum) : 1.f);
        for (const Drive& d : st.drives) {
            if (d.detached) continue;
            const float sc = st.combat.compHpScale(d.comp);
            if (d.piston >= 0) physics->setBurstPistonHpScale(d.piston, sc);
            if (d.slider >= 0) physics->setSliderHpScale(d.slider, sc);
            if (d.burst >= 0) physics->setBurstMotorHpScale(d.burst, sc);
            if (d.wheel >= 0) physics->setWheelHpScale(d.wheel, sc);
            if (d.hinge >= 0 && d.burst < 0 && d.wheel < 0) physics->setHingeHpScale(d.hinge, sc);
        }
        for (const auto& hv : st.hovers) {
            if (!hv.detached && hv.hoverId >= 0) physics->setHovercraftHpScale(hv.hoverId, st.combat.compHpScale(hv.comp));
        }
        for (const auto& mg : st.magnets) {
            if (!mg.detached && mg.magnetId >= 0) physics->setMagnetHpScale(mg.magnetId, st.combat.compHpScale(mg.comp));
        }
    };
    auto compWorldPos = [&](int botIdx, int compIdx) -> Vec3 {
        if (!physics || botIdx < 0 || botIdx >= static_cast<int>(sim.size())) return {0.f, 0.f, 0.f};
        const auto& st = sim[botIdx];
        const int bIdx = (compIdx >= 0 && compIdx < static_cast<int>(st.bodyOfComp.size())) ? st.bodyOfComp[compIdx] : 0;
        const ra2::sim::BodyId bid =
            (bIdx >= 0 && bIdx < static_cast<int>(st.simBodies.size()) && st.simBodies[bIdx] != ra2::sim::kInvalidBody)
                ? st.simBodies[bIdx]
                : st.dropBody;
        if (bid == ra2::sim::kInvalidBody) return {0.f, 0.f, 0.f};
        const auto org = physics->origin(bid);
        const auto q = physics->orientation(bid);
        const float q4[4] = {q.x, q.y, q.z, q.w};
        const Vec3 lp = (compIdx >= 0 && compIdx < static_cast<int>(st.combat.comps.size()))
                            ? st.combat.comps[compIdx].bodyLocalPos
                            : Vec3{};
        const Vec3 r = ra2::combat::rotateByQuat(q4, lp);
        return {org.x + r.x, org.y + r.y, org.z + r.z};
    };
    const bool dbgDetach = std::getenv("RA2_DBGDETACH") != nullptr;
    struct DetachBatch {
        std::vector<std::uint8_t> dirtyBodies;
        bool powerChanged = false;
    };
    auto flushDetachBatch = [&](int botIdx, DetachBatch& batch) {
        if (!physics || botIdx < 0 || botIdx >= static_cast<int>(sim.size()) || botIdx >= static_cast<int>(slots.size())) return;
        auto& st = sim[botIdx];
        const auto& s = slots[botIdx];
        const int nComps = static_cast<int>(s.bot.components.size());
        const int nBodies = static_cast<int>(st.simBodies.size());
        if (batch.dirtyBodies.size() < static_cast<size_t>(nBodies)) batch.dirtyBodies.resize(nBodies, 0);

        bool anyDirty = false;
        for (int bi = 0; bi < nBodies; ++bi) {
            if (batch.dirtyBodies[bi]) { anyDirty = true; break; }
        }
        if (anyDirty) {
            std::vector<std::vector<ra2::sim::PhysicsWorld::HullPart>> remByBody(nBodies);
            std::vector<float> rawRemMass(nBodies, 0.f);
            for (size_t hi = 0; hi < s.hulls.size() && hi < st.hullBodyIdx.size(); ++hi) {
                const int hb = st.hullBodyIdx[hi];
                if (hb < 0 || hb >= nBodies || !batch.dirtyBodies[hb]) continue;
                remByBody[hb].push_back(s.hulls[hi]);
                if (s.hulls[hi].mass > 0.f) rawRemMass[hb] += s.hulls[hi].mass;
            }

            // Disable any remaining drives whose child body just became empty.
            for (Drive& d : st.drives) {
                if (d.detached) continue;
                if (d.bodyIdx > 0 && d.bodyIdx < nBodies && batch.dirtyBodies[d.bodyIdx] && remByBody[d.bodyIdx].empty()) {
                    if (d.burst >= 0) physics->disableBurstMotor(d.burst);
                    if (d.piston >= 0) physics->disableBurstPiston(d.piston);
                    if (d.wheel >= 0) { physics->disableWheel(d.wheel, true); d.wheel = -1; }
                    if (d.slider >= 0) physics->disableConstraint(d.slider);
                    if (d.hinge >= 0) physics->disableConstraint(d.hinge);
                    d.detached = true;
                }
            }

            std::vector<std::uint8_t> dirtyBatchBody(nBodies, 0);
            for (int bi = 0; bi < nBodies; ++bi) {
                if (!batch.dirtyBodies[bi] || st.simBodies[bi] == ra2::sim::kInvalidBody) continue;
                dirtyBatchBody[bi] = 1;
                if (remByBody[bi].empty() && bi > 0) {
                    // Defensively re-parent any still-attached visual parts (e.g. hull-less custom/DSL motor axles).
                    for (size_t gi = 0; gi < s.gpu.size() && gi < st.partBodyIdx.size(); ++gi) {
                        if (st.partBodyIdx[gi] != bi) continue;
                        const GpuPart& g = s.gpu[gi];
                        if (g.comp < 0 || g.comp >= nComps || st.combat.comps[g.comp].detachState != 0) continue;
                        const int fallbackB = std::clamp(st.bodyOfComp[g.comp], 0, nBodies - 1);
                        if (fallbackB != bi && st.simBodies[fallbackB] != ra2::sim::kInvalidBody) {
                            st.partBodyIdx[gi] = fallbackB;
                            auto& srcOb = st.opaqueByBody[bi];
                            srcOb.erase(std::remove(srcOb.begin(), srcOb.end(), static_cast<int>(gi)), srcOb.end());
                            if (g.kind == 0 && !g.translucent && !g.isInternalHidden) {
                                st.opaqueByBody[fallbackB].push_back(static_cast<int>(gi));
                            }
                            dirtyBatchBody[fallbackB] = 1;
                        }
                    }
                    physics->removeBody(st.simBodies[bi]);
                    st.simBodies[bi] = ra2::sim::kInvalidBody;
                    if (bi < static_cast<int>(st.bodyValid.size())) st.bodyValid[bi] = false;
                } else if (!remByBody[bi].empty()) {
                    const float minM = (bi < static_cast<int>(st.minBodyMass.size())) ? st.minBodyMass[bi] : st.minChildMass;
                    if (bi > 0 && rawRemMass[bi] > 0.f && rawRemMass[bi] < minM) {
                        const float sc = minM / rawRemMass[bi];
                        for (auto& h : remByBody[bi]) if (h.mass > 0.f) h.mass *= sc;
                    }
                    physics->rebuildDynamicCompound(st.simBodies[bi], remByBody[bi], 0.5f, rawRemMass[bi]);
                }
            }
            for (int bi = 0; bi < nBodies; ++bi) {
                auto& ob = st.opaqueByBody[bi];
                const size_t prevSz = ob.size();
                ob.erase(std::remove_if(ob.begin(), ob.end(),
                                        [&](int gi) { return gi >= 0 && gi < static_cast<int>(st.partBodyIdx.size()) && st.partBodyIdx[gi] < 0; }),
                         ob.end());
                if (ob.size() != prevSz) dirtyBatchBody[bi] = 1;
            }
            // Rebuild/clear opaque batches only after detached parts have been removed from partBodyIdx & opaqueByBody.
            for (int bi = 0; bi < nBodies; ++bi) {
                if (!dirtyBatchBody[bi]) continue;
                if (st.simBodies[bi] == ra2::sim::kInvalidBody) {
                    if (bi < static_cast<int>(st.opaqueBatches.size())) st.opaqueBatches[bi].clear();
                    if (bi < static_cast<int>(st.opaqueUnmergedByBody.size())) st.opaqueUnmergedByBody[bi].clear();
                } else {
                    rebuildBodyOpaqueBatches(botIdx, bi);
                }
            }
        }
        if (batch.powerChanged) {
            float elecMaxCharge = 0.f, elecMaxOut = 0.f, airMaxCharge = 0.f, airMaxOut = 0.f;
            bool hasBattery = false, hasAirTank = false;
            for (int ci = 0; ci < nComps && ci < static_cast<int>(st.combat.comps.size()); ++ci) {
                if (st.combat.comps[ci].detachState != 0) continue;
                const ComponentStats* cst = catalog.statsFor(s.bot.components[ci].file);
                if (!cst) continue;
                if (cst->base == "Battery") {
                    elecMaxCharge += std::max(0.f, cst->elecTotal);
                    elecMaxOut += std::max(0.f, cst->elecRate);
                    hasBattery = true;
                } else if (cst->base == "AirTank") {
                    airMaxCharge += std::max(0.f, cst->airTotal);
                    airMaxOut += std::max(0.f, cst->airRate);
                    hasAirTank = true;
                }
            }
            physics->updateBotPowerCapacity(botIdx, elecMaxCharge, elecMaxOut, airMaxCharge, airMaxOut, hasBattery, hasAirTank);
        }
        syncBotCombatDegradation(botIdx);
        std::fill(batch.dirtyBodies.begin(), batch.dirtyBodies.end(), 0);
        batch.powerChanged = false;
    };
    auto detachBotComponent = [&](int botIdx, int rootCompIdx, DetachBatch* batch = nullptr) {
        if (!physics || botIdx < 0 || botIdx >= static_cast<int>(sim.size()) || botIdx >= static_cast<int>(slots.size())) return;
        auto& st = sim[botIdx];
        const auto& s = slots[botIdx];
        const int nComps = static_cast<int>(s.bot.components.size());
        const int nBodies = static_cast<int>(st.simBodies.size());
        const std::vector<int> detached = ra2::combat::detachSubtree(s.bot, st.combat, rootCompIdx);
        if (detached.empty()) return;

        std::vector<bool> isDetached(nComps, false);
        for (int ci : detached) if (ci >= 0 && ci < nComps) isDetached[ci] = true;

        struct BodySnap {
            bool valid = false;
            ra2::sim::V3 org{}, com{}, linVel{}, angVel{};
            ra2::sim::Quat4 q{};
            std::array<float, 16> mat{};
        };
        std::vector<BodySnap> snaps(nBodies);
        for (int bi = 0; bi < nBodies; ++bi) {
            const ra2::sim::BodyId bid = st.simBodies[bi];
            if (bid == ra2::sim::kInvalidBody) continue;
            BodySnap& bs = snaps[bi];
            bs.valid = true;
            bs.org = physics->origin(bid);
            bs.com = physics->position(bid);
            bs.q = physics->orientation(bid);
            bs.linVel = physics->linearVelocity(bid);
            bs.angVel = physics->angularVelocity(bid);
            const float xx = bs.q.x * bs.q.x, yy = bs.q.y * bs.q.y, zz = bs.q.z * bs.q.z;
            bs.mat = {
                1.f - 2.f * (yy + zz), 2.f * (bs.q.x * bs.q.y + bs.q.z * bs.q.w), 2.f * (bs.q.x * bs.q.z - bs.q.y * bs.q.w), 0.f,
                2.f * (bs.q.x * bs.q.y - bs.q.z * bs.q.w), 1.f - 2.f * (xx + zz), 2.f * (bs.q.y * bs.q.z + bs.q.x * bs.q.w), 0.f,
                2.f * (bs.q.x * bs.q.z + bs.q.y * bs.q.w), 2.f * (bs.q.y * bs.q.z - bs.q.x * bs.q.w), 1.f - 2.f * (xx + yy), 0.f,
                bs.org.x, bs.org.y, bs.org.z, 1.f
            };
        }

        std::vector<bool> affectedBody(nBodies, false);
        std::vector<ra2::sim::PhysicsWorld::HullPart> rawDetachedHulls;
        std::vector<Vec3> worldVerts;
        Vec3 ptSum{0.f, 0.f, 0.f};
        size_t ptCount = 0;
        float rawDebrisMass = 0.f;
        for (size_t hi = 0; hi < s.hulls.size() && hi < st.hullBodyIdx.size(); ++hi) {
            const int hb = st.hullBodyIdx[hi];
            if (hb < 0 || hb >= nBodies) continue;
            const SimHull& h = s.hulls[hi];
            if (h.comp < 0 || h.comp >= nComps || !isDetached[h.comp]) continue;
            affectedBody[hb] = true;
            if (!snaps[hb].valid) continue;
            const float q4[4] = {snaps[hb].q.x, snaps[hb].q.y, snaps[hb].q.z, snaps[hb].q.w};
            ra2::sim::PhysicsWorld::HullPart wp = h;
            for (size_t k = 0; k + 2 < wp.xyz.size(); k += 3) {
                const Vec3 r = ra2::combat::rotateByQuat(q4, Vec3{wp.xyz[k], wp.xyz[k + 1], wp.xyz[k + 2]});
                const Vec3 wpt{snaps[hb].org.x + r.x, snaps[hb].org.y + r.y, snaps[hb].org.z + r.z};
                wp.xyz[k] = wpt.x; wp.xyz[k + 1] = wpt.y; wp.xyz[k + 2] = wpt.z;
                ptSum.x += wpt.x; ptSum.y += wpt.y; ptSum.z += wpt.z;
                worldVerts.push_back(wpt);
                ++ptCount;
            }
            if (h.mass > 0.f) rawDebrisMass += h.mass;
            rawDetachedHulls.push_back(std::move(wp));
            st.hullBodyIdx[hi] = -2;
        }
        for (size_t gi = 0; gi < s.gpu.size() && gi < st.partBodyIdx.size(); ++gi) {
            const int c = s.gpu[gi].comp;
            if (c >= 0 && c < nComps && isDetached[c] && st.partBodyIdx[gi] >= 0 && st.partBodyIdx[gi] < nBodies) {
                affectedBody[st.partBodyIdx[gi]] = true;
            }
        }

        // Disable Drive constraints when the motor/actuator itself detached.
        // Empty-body drive checks and compound/VBO rebuilds run in flushDetachBatch().
        for (Drive& d : st.drives) {
            if (d.detached) continue;
            const bool motorGone = (d.comp >= 0 && d.comp < nComps && st.combat.comps[d.comp].detachState != 0);
            if (motorGone) {
                if (d.burst >= 0) physics->disableBurstMotor(d.burst);
                if (d.piston >= 0) physics->disableBurstPiston(d.piston);
                if (d.wheel >= 0) { physics->disableWheel(d.wheel, true); d.wheel = -1; }
                if (d.slider >= 0) physics->disableConstraint(d.slider);
                if (d.hinge >= 0) physics->disableConstraint(d.hinge);
                d.detached = true;
                continue;
            }
            if (d.wheel >= 0 && !d.wheelComps.empty()) {
                bool anyWheelLeft = false;
                for (int wc : d.wheelComps) {
                    if (wc >= 0 && wc < nComps && st.combat.comps[wc].detachState == 0) { anyWheelLeft = true; break; }
                }
                if (!anyWheelLeft) {
                    physics->disableWheel(d.wheel, false);
                    d.wheel = -1;
                }
            }
        }
        for (size_t zi = 0; zi < s.zones.size() && zi < st.botZoneIds.size(); ++zi) {
            const int zc = s.zones[zi].comp;
            if (zc >= 0 && zc < nComps && st.combat.comps[zc].detachState != 0) {
                physics->disableZone(st.botZoneIds[zi]);
            }
        }
        for (auto& cs : st.cannons) {
            if (!cs.detached && cs.comp >= 0 && cs.comp < nComps && st.combat.comps[cs.comp].detachState != 0) {
                cs.detached = true;
                cs.fireCmd = false;
            }
        }
        for (auto& fl : st.flamers) {
            if (!fl.detached && fl.comp >= 0 && fl.comp < nComps && st.combat.comps[fl.comp].detachState != 0) {
                fl.detached = true;
                fl.cmdMag = 0.f;
                if (fl.loopId != ra2::audio::AudioEngine::kInvalidLoop) {
                    audio.destroyLoop(fl.loopId);
                    fl.loopId = ra2::audio::AudioEngine::kInvalidLoop;
                }
            }
        }
        for (auto& hv : st.hovers) {
            if (!hv.detached && hv.comp >= 0 && hv.comp < nComps && st.combat.comps[hv.comp].detachState != 0) {
                hv.detached = true;
                if (hv.hoverId >= 0) physics->disableHovercraft(hv.hoverId);
                if (hv.loopId != ra2::audio::AudioEngine::kInvalidLoop) {
                    audio.destroyLoop(hv.loopId);
                    hv.loopId = ra2::audio::AudioEngine::kInvalidLoop;
                }
            }
        }
        for (auto& mg : st.magnets) {
            if (!mg.detached && mg.comp >= 0 && mg.comp < nComps && st.combat.comps[mg.comp].detachState != 0) {
                mg.detached = true;
                if (mg.magnetId >= 0) physics->disableMagnet(mg.magnetId);
                if (mg.loopId != ra2::audio::AudioEngine::kInvalidLoop) {
                    audio.destroyLoop(mg.loopId);
                    mg.loopId = ra2::audio::AudioEngine::kInvalidLoop;
                }
            }
        }

        DetachBatch localBatch;
        DetachBatch& targetBatch = batch ? *batch : localBatch;
        if (targetBatch.dirtyBodies.size() < static_cast<size_t>(nBodies)) {
            targetBatch.dirtyBodies.resize(nBodies, 0);
        }
        for (int bi = 0; bi < nBodies; ++bi) {
            if (affectedBody[bi]) targetBatch.dirtyBodies[bi] = 1;
        }

        // Spawn a single loose Arenium debris body preserving exact live world pose & momentum.
        ra2::sim::BodyId debrisBodyId = ra2::sim::kInvalidBody;
        ra2::sim::V3 debrisOrigin{};
        float debrisBoundR = 0.5f;
        if (ptCount > 0 && !rawDetachedHulls.empty()) {
            debrisOrigin = {ptSum.x / static_cast<float>(ptCount), ptSum.y / static_cast<float>(ptCount),
                            ptSum.z / static_cast<float>(ptCount)};
            for (auto& wp : rawDetachedHulls) {
                for (size_t k = 0; k + 2 < wp.xyz.size(); k += 3) {
                    wp.xyz[k] -= debrisOrigin.x;
                    wp.xyz[k + 1] -= debrisOrigin.y;
                    wp.xyz[k + 2] -= debrisOrigin.z;
                    const float distSq = wp.xyz[k] * wp.xyz[k] + wp.xyz[k + 1] * wp.xyz[k + 1] + wp.xyz[k + 2] * wp.xyz[k + 2];
                    debrisBoundR = std::max(debrisBoundR, std::sqrt(distSq) + 0.35f);
                }
            }
            int rootBIdx = (rootCompIdx >= 0 && rootCompIdx < static_cast<int>(st.bodyOfComp.size()))
                               ? st.bodyOfComp[rootCompIdx]
                               : 0;
            if (rootCompIdx >= 0 && rootCompIdx < static_cast<int>(st.axleIdx.size()) && st.axleIdx[rootCompIdx] >= 0) {
                rootBIdx = st.axleIdx[rootCompIdx];
            }
            if (rootBIdx < 0 || rootBIdx >= nBodies || !snaps[rootBIdx].valid) rootBIdx = 0;
            const BodySnap& rp = snaps[rootBIdx];
            const float rx = debrisOrigin.x - rp.com.x, ry = debrisOrigin.y - rp.com.y, rz = debrisOrigin.z - rp.com.z;
            ra2::sim::V3 linVel{
                rp.linVel.x + (rp.angVel.y * rz - rp.angVel.z * ry),
                rp.linVel.y + (rp.angVel.z * rx - rp.angVel.x * rz),
                rp.linVel.z + (rp.angVel.x * ry - rp.angVel.y * rx)
            };
            if (snaps[0].valid) {
                const float ox = debrisOrigin.x - snaps[0].com.x;
                const float oy = debrisOrigin.y - snaps[0].com.y;
                const float oz = debrisOrigin.z - snaps[0].com.z;
                const float ol = std::sqrt(ox * ox + oy * oy + oz * oz);
                if (ol > 1e-3f) {
                    linVel.x += (ox / ol) * 1.2f;
                    linVel.y += (oy / ol) * 0.6f + 0.35f;
                    linVel.z += (oz / ol) * 1.2f;
                }
            }
            const float lSpd = std::sqrt(linVel.x * linVel.x + linVel.y * linVel.y + linVel.z * linVel.z);
            if (lSpd > 35.f) {
                const float sCap = 35.f / lSpd;
                linVel.x *= sCap; linVel.y *= sCap; linVel.z *= sCap;
            }
            ra2::sim::V3 angVel = rp.angVel;
            const float aSpd = std::sqrt(angVel.x * angVel.x + angVel.y * angVel.y + angVel.z * angVel.z);
            if (aSpd > 30.f) {
                const float aCap = 30.f / aSpd;
                angVel.x *= aCap; angVel.y *= aCap; angVel.z *= aCap;
            }
            debrisBodyId = physics->addDebrisCompound(rawDetachedHulls, debrisOrigin, 0.5f, linVel, angVel,
                                                      botIdx, 0.25f, rawDebrisMass);
        }

        auto mulColMat = [](const std::array<float, 16>& a, const std::array<float, 16>& b) {
            std::array<float, 16> out{};
            for (int col = 0; col < 4; ++col)
                for (int row = 0; row < 4; ++row)
                    for (int k = 0; k < 4; ++k) out[col * 4 + row] += a[k * 4 + row] * b[col * 4 + k];
            return out;
        };
        auto transColMat = [](float x, float y, float z) {
            return std::array<float, 16>{1, 0, 0, 0,  0, 1, 0, 0,  0, 0, 1, 0,  x, y, z, 1};
        };
        auto rotAxisColMat = [](ra2::sim::V3 ax, float rad) {
            const float al = std::sqrt(ax.x * ax.x + ax.y * ax.y + ax.z * ax.z);
            if (al < 1e-6f) return std::array<float, 16>{1, 0, 0, 0,  0, 1, 0, 0,  0, 0, 1, 0,  0, 0, 0, 1};
            const float x = ax.x / al, y = ax.y / al, z = ax.z / al;
            const float c = std::cos(rad), s = std::sin(rad), t = 1.f - c;
            return std::array<float, 16>{
                t * x * x + c,     t * x * y + s * z, t * x * z - s * y, 0.f,
                t * x * y - s * z, t * y * y + c,     t * y * z + s * x, 0.f,
                t * x * z + s * y, t * y * z - s * x, t * z * z + c,     0.f,
                0.f,               0.f,               0.f,               1.f
            };
        };

        DebrisBody db;
        db.body = debrisBodyId;
        db.boundRadius = debrisBoundR;
        if (debrisBodyId != ra2::sim::kInvalidBody) {
            const auto dCom = physics->position(debrisBodyId);
            const float dx = dCom.x - debrisOrigin.x, dy = dCom.y - debrisOrigin.y, dz = dCom.z - debrisOrigin.z;
            db.boundRadius += std::sqrt(dx * dx + dy * dy + dz * dz);
        }
        const std::array<float, 16> tNegDebris = transColMat(-debrisOrigin.x, -debrisOrigin.y, -debrisOrigin.z);
        const std::array<float, 16> tNegOrig0 = transColMat(-s.origin0.x, -s.origin0.y, -s.origin0.z);
        bool powerChanged = false;
        for (int ci : detached) {
            if (ci < 0 || ci >= nComps) continue;
            if (const ComponentStats* cst = catalog.statsFor(s.bot.components[ci].file)) {
                if (cst->base == "Battery" || cst->base == "AirTank") powerChanged = true;
            }
        }
        for (size_t gi = 0; gi < s.gpu.size() && gi < st.partBodyIdx.size(); ++gi) {
            const int c = s.gpu[gi].comp;
            if (c < 0 || c >= nComps || !isDetached[c] || st.partBodyIdx[gi] == -2) continue;
            const int oldBIdx = std::clamp(st.partBodyIdx[gi], 0, std::max(0, nBodies - 1));
            if (debrisBodyId != ra2::sim::kInvalidBody && oldBIdx < nBodies && snaps[oldBIdx].valid) {
                std::array<float, 16> relMat = mulColMat(tNegDebris, mulColMat(snaps[oldBIdx].mat, tNegOrig0));
                if (gi < st.partSteerRoll.size() && st.partSteerRoll[gi] >= 0 &&
                    st.partSteerRoll[gi] < static_cast<int>(st.steerRolls.size())) {
                    const auto& sr = st.steerRolls[st.partSteerRoll[gi]];
                    const float rollRad = physics->wheelRollAngle(sr.wheel);
                    const float px = s.origin0.x + sr.pivot.x, py = s.origin0.y + sr.pivot.y, pz = s.origin0.z + sr.pivot.z;
                    relMat = mulColMat(relMat, mulColMat(transColMat(px, py, pz),
                                                         mulColMat(rotAxisColMat(sr.axis, rollRad), transColMat(-px, -py, -pz))));
                }
                db.parts.push_back({botIdx, static_cast<int>(gi), relMat});
            }
            st.partBodyIdx[gi] = -2;
            if (gi < st.partSteerRoll.size()) st.partSteerRoll[gi] = -1;
        }
        for (int bi = 0; bi < nBodies; ++bi) {
            auto& ob = st.opaqueByBody[bi];
            const size_t prevSz = ob.size();
            ob.erase(std::remove_if(ob.begin(), ob.end(),
                                    [&](int gi) { return gi >= 0 && gi < static_cast<int>(st.partBodyIdx.size()) && st.partBodyIdx[gi] < 0; }),
                     ob.end());
            if (ob.size() != prevSz) targetBatch.dirtyBodies[bi] = 1;
        }
        if (debrisBodyId != ra2::sim::kInvalidBody && !db.parts.empty()) {
            if (!headless) particles.emitDetachBurst(debrisOrigin.x, debrisOrigin.y, debrisOrigin.z);
            debrisBodies.push_back(std::move(db));
            size_t matchBots = 0;
            for (const Slot& sl : slots) if (sl.loaded) ++matchBots;
            const size_t maxDebrisBodies = std::max<size_t>(1, matchBots) * kDebrisPerBot;
            while (debrisBodies.size() > maxDebrisBodies) {
                // Priority eviction: prefer behind/off-screen, sleeping, distant, older debris; never evict the newest.
                float fx = lastCamTarget.x - lastCamPos.x;
                float fy = lastCamTarget.y - lastCamPos.y;
                float fz = lastCamTarget.z - lastCamPos.z;
                const float fl = std::sqrt(fx * fx + fy * fy + fz * fz);
                if (fl > 1e-4f) { fx /= fl; fy /= fl; fz /= fl; }
                else { fx = 0.f; fy = 0.f; fz = -1.f; }
                size_t victim = 0;
                float bestScore = -1e30f;
                const size_t limit = debrisBodies.size() > 1 ? debrisBodies.size() - 1 : 1;
                for (size_t di = 0; di < limit; ++di) {
                    const DebrisBody& cand = debrisBodies[di];
                    const auto cp = physics->position(cand.body);
                    const float vx = cp.x - lastCamPos.x, vy = cp.y - lastCamPos.y, vz = cp.z - lastCamPos.z;
                    const float dist = std::sqrt(vx * vx + vy * vy + vz * vz);
                    const float fwdDot = vx * fx + vy * fy + vz * fz;
                    float score = dist * 0.5f + static_cast<float>(limit - di) * 0.02f;
                    if (fwdDot < -cand.boundRadius) score += 1000.f;
                    if (physics->isSleeping(cand.body)) score += 200.f;
                    if (score > bestScore) { bestScore = score; victim = di; }
                }
                physics->removeBody(debrisBodies[victim].body);
                debrisBodies.erase(debrisBodies.begin() + static_cast<ptrdiff_t>(victim));
            }
        } else if (debrisBodyId != ra2::sim::kInvalidBody) {
            physics->removeBody(debrisBodyId);
        }
        if (powerChanged) targetBatch.powerChanged = true;
        if (!batch) flushDetachBatch(botIdx, localBatch);
        if (dbgDmg || dbgDetach) {
            std::fprintf(stderr, "[DETACH] t=%.2f slot=%d(%s) root=c%d(%s) chain=%zu mass=%.1f debris=%zu\n",
                         matchElapsed, botIdx + 1, s.bot.name.c_str(), rootCompIdx,
                         s.bot.components[rootCompIdx].file.c_str(), detached.size(),
                         rawDebrisMass, debrisBodies.size());
        }
    };
    auto processCombatImpacts = [&]() {
        if (!physics) return;
        const auto impacts = physics->drainImpacts();
        if (matchOver || impacts.empty()) return;
        static thread_local std::vector<std::pair<int, int>> pendingFractures;
        pendingFractures.clear();
        static thread_local std::vector<std::uint8_t> degradeDirtyBots;
        degradeDirtyBots.assign(sim.size(), 0);
        struct PendingImpactSfx {
            std::string clip;
            Vec3 pos{};
            float volume = 0.f;
            float pitch = 1.f;
            float refDist = 6.f;
            float maxDist = 55.f;
            float priority = 0.f;
        };
        static thread_local std::vector<PendingImpactSfx> pendingImpactSfx;
        pendingImpactSfx.clear();
        const bool liveArenaSim = (screen == Scr::Match ||
                                   (screen == Scr::Workshop && ws.tab == WorkshopState::Tab::TestRobot && ws.testActive));
        const bool playCombatAudio = audio.isEnabled() && liveArenaSim && !showControls;
        const float slowPitch = (kTimeScales[timeScaleIdx] < 1.f) ? std::max(0.60f, kTimeScales[timeScaleIdx]) : 1.f;
        const Vec3 lisPos = audio.listenerPos();
        const Vec3 lisRight = audio.listenerRight();
        auto queueImpactSfx = [&](const std::string& clip, Vec3 pos, float vol, float pitch,
                                  float refDist, float maxDist, float bonusPriority = 0.f) {
            if (!playCombatAudio || clip.empty() || vol <= 1e-3f) return;
            const auto sp = ra2::audio::computeSpatial(pos, lisPos, lisRight, vol, refDist, maxDist);
            if (!sp.audible) return;
            pendingImpactSfx.push_back({clip, pos, vol, pitch, refDist, maxDist, sp.volume + bonusPriority});
        };

        auto applyOneDir = [&](int atkBot, int atkComp, ra2::sim::BodyId atkBody, bool atkStatic,
                               int atkArenaMatKind, float atkArenaDmgScale, int atkArenaSoundTag,
                               int tgtBot, int tgtComp, float closingSpeed, float impulseJ,
                               Vec3 impactPt, Vec3 normalAtkToTgt, bool atkIsCannonBall = false) {
            if (tgtBot < 0 || tgtBot >= static_cast<int>(sim.size())) return;
            auto& tgtState = sim[tgtBot];
            const bool tgtEliminated = tgtState.eliminated;
            if (tgtState.combat.comps.empty()) return;
            const int tgtCompIdx =
                (tgtComp >= 0 && tgtComp < static_cast<int>(tgtState.combat.comps.size())) ? tgtComp : 0;
            const auto& tgtCc = tgtState.combat.comps[tgtCompIdx];
            const MaterialKind tgtMat = tgtCc.material;

            ra2::combat::AttackerSpec atkSpec = ra2::combat::AttackerSpec::arenium();
            const ra2::combat::CompCombatState* atkCcPtr = nullptr;
            float atkQuat[4] = {0.f, 0.f, 0.f, 1.f};
            if (!atkStatic && atkBot >= 0 && atkBot < static_cast<int>(sim.size()) && !sim[atkBot].combat.comps.empty()) {
                const auto& atkState = sim[atkBot];
                const int atkCompIdx =
                    (atkComp >= 0 && atkComp < static_cast<int>(atkState.combat.comps.size())) ? atkComp : 0;
                atkCcPtr = &atkState.combat.comps[atkCompIdx];
                atkSpec = ra2::combat::AttackerSpec::fromComp(*atkCcPtr);
                if (atkBody != ra2::sim::kInvalidBody) {
                    const auto q = physics->orientation(atkBody);
                    atkQuat[0] = q.x; atkQuat[1] = q.y; atkQuat[2] = q.z; atkQuat[3] = q.w;
                }
            }

            // Arena::vt[6] sub-material override (e.g. SetSubMaterial/SetSubMaterialSound): dmg = impulseJ * scale, bypasses Rubber immunity.
            const bool hasArenaSubOverride = (atkBot < 0 && atkArenaDmgScale >= 0.f);
            float dmg = 0.f;
            if (atkIsCannonBall) {
                // Ghidra-verified Cannon::vt[6] (0x00503c30): J_calibrated * 0.8 + 2.0 * relSpeed.
                dmg = impulseJ * 0.8f + 2.0f * closingSpeed;
                if (playCombatAudio && closingSpeed >= 1.2f && (matchElapsed - tgtState.lastImpactSfxT) >= 0.08f) {
                    const auto da = ra2::audio::computeDamageAudio(std::max(25.f, dmg), closingSpeed, true, false, nextAudioRand01());
                    queueImpactSfx("sounds\\cannon_ball.wav", impactPt, std::max(0.65f, da.volume),
                                   da.pitch * slowPitch, 9.0f, 70.f, 0.35f);
                    tgtState.lastImpactSfxT = matchElapsed;
                }
            } else if (hasArenaSubOverride) {
                (void)atkArenaMatKind;
                dmg = impulseJ * atkArenaDmgScale;
            } else {
                dmg = ra2::combat::computeImpactDamage(
                    atkSpec, tgtMat, closingSpeed, impulseJ, normalAtkToTgt, atkQuat);
            }
            const bool wantObstaclePropSfx = (hasArenaSubOverride && atkArenaDmgScale == 0.f && closingSpeed >= 1.2f);
            if (hasArenaSubOverride && (dmg > 0.5f || wantObstaclePropSfx) && playCombatAudio &&
                atkArenaSoundTag >= 0 && atkArenaSoundTag < static_cast<int>(arenaScriptHost.soundTags.size()) &&
                (matchElapsed - tgtState.lastImpactSfxT) >= 0.14f) {
                const auto da = ra2::audio::computeDamageAudio(std::max(15.f, dmg), closingSpeed, true, false, nextAudioRand01());
                const float vol = (dmg > 0.5f)
                    ? std::max(0.45f, da.volume)
                    : std::clamp(0.24f + closingSpeed * 0.12f, 0.25f, 0.85f);
                queueImpactSfx(arenaScriptHost.soundTags[atkArenaSoundTag], impactPt,
                               vol, da.pitch * slowPitch, 8.0f, 65.f, 0.2f);
                tgtState.lastImpactSfxT = matchElapsed;
            }
            if (dmg < ra2::combat::kMinDamageThreshold) {
                if (!headless && ra2Cfg.graphicEffects && closingSpeed > 2.5f && tgtMat != MaterialKind::Rubber &&
                    atkSpec.material != MaterialKind::Rubber) {
                    particles.emitImpactSparks(impactPt.x, impactPt.y, impactPt.z,
                                              -normalAtkToTgt.x, -normalAtkToTgt.y, -normalAtkToTgt.z,
                                              0.f, false);
                }
                if (playCombatAudio && closingSpeed >= 2.5f && (matchElapsed - tgtState.lastBumpSfxT) >= 0.18f) {
                    const auto da = ra2::audio::computeDamageAudio(0.f, closingSpeed, false, false, nextAudioRand01());
                    if (da.audible) {
                        const std::string& clip = !tgtCc.damageSounds.empty() ? pickAudioVariant(tgtCc.damageSounds)
                                                : (atkCcPtr && !atkCcPtr->damageSounds.empty()) ? pickAudioVariant(atkCcPtr->damageSounds)
                                                : std::string("sounds\\metal_collision_light.wav");
                        queueImpactSfx(clip, impactPt, da.volume, da.pitch * slowPitch, 9.0f, 65.f, tgtCc.isChassis ? 0.10f : 0.f);
                        tgtState.lastBumpSfxT = matchElapsed;
                    }
                }
                return;
            }

            const auto res = ra2::combat::applyDamageToBot(
                tgtState.combat, tgtCompIdx, dmg, impactPt,
                [&](int ci) { return compWorldPos(tgtBot, ci); });
            if (res.fracturedComp >= 0) pendingFractures.emplace_back(tgtBot, res.fracturedComp);
            if (res.appliedDmg <= 0.f && res.fracturedComp < 0) return;
            if (!tgtEliminated) {
                crowdAudio.onDamageHit(audio, playCombatAudio, res.appliedDmg, res.critTriggered, res.fracturedComp >= 0);
                cinematicCam.onHit(matchElapsed, {impactPt.x, impactPt.y, impactPt.z},
                                   atkStatic ? -1 : atkBot, tgtBot, res.appliedDmg,
                                   res.critTriggered, res.fracturedComp >= 0);
            }
            if (playCombatAudio) {
                const bool atkHasSfx = (atkCcPtr && !atkCcPtr->isChassis && !atkCcPtr->damageSounds.empty());
                const float minCd = (atkHasSfx && atkCcPtr->damageSounds[0].find("sawblade") != std::string::npos) ? 0.18f : 0.065f;
                float& lastSfxT = tgtCc.isChassis ? tgtState.lastChassisSfxT : tgtState.lastImpactSfxT;
                if (res.critTriggered || res.fracturedComp >= 0 || (matchElapsed - lastSfxT) >= minCd) {
                    const auto da = ra2::audio::computeDamageAudio(
                        res.appliedDmg, closingSpeed, atkHasSfx, res.critTriggered, nextAudioRand01());
                    if (da.audible) {
                        const float bonus = res.critTriggered ? 0.50f : (res.fracturedComp >= 0 ? 0.35f : 0.f);
                        const float pitch = da.pitch * slowPitch;
                        if (tgtCc.isChassis) {
                            const std::string& chClip = !tgtCc.damageSounds.empty()
                                                            ? pickAudioVariant(tgtCc.damageSounds)
                                                            : std::string("sounds\\aluminum_collision.wav");
                            queueImpactSfx(chClip, impactPt, da.volume, pitch, 10.0f, 75.f, bonus + 0.15f);
                            if (atkHasSfx) {
                                queueImpactSfx(pickAudioVariant(atkCcPtr->damageSounds), impactPt,
                                               da.volume * 0.90f, pitch, 9.0f, 70.f, bonus);
                            }
                        } else if (atkHasSfx) {
                            queueImpactSfx(pickAudioVariant(atkCcPtr->damageSounds), impactPt,
                                           da.volume, pitch, 9.0f, 70.f, bonus);
                            if (!tgtCc.damageSounds.empty() && res.appliedDmg >= 15.f) {
                                queueImpactSfx(pickAudioVariant(tgtCc.damageSounds), impactPt,
                                               da.volume * 0.75f, pitch, 8.5f, 65.f, bonus * 0.5f);
                            }
                        } else {
                            const std::string& clip = !tgtCc.damageSounds.empty()
                                                          ? pickAudioVariant(tgtCc.damageSounds)
                                                          : std::string("sounds\\aluminum_collision.wav");
                            queueImpactSfx(clip, impactPt, da.volume, pitch, 9.0f, 70.f, bonus);
                        }
                        lastSfxT = matchElapsed;
                    }
                }
                if (!tgtEliminated && res.critTriggered && (matchElapsed - lastCritSfxT) >= 0.15f) {
                    static constexpr const char* kZapSfx[] = {
                        "sounds\\zapped_1.wav", "sounds\\zapped_2.wav", "sounds\\zapped_3.wav"
                    };
                    const int zi = static_cast<int>(nextAudioRand01() * 3.f) % 3;
                    audio.play3D("sounds\\critical_hit.wav", impactPt, 0.95f, slowPitch, 10.0f, 70.0f);
                    audio.play3D(kZapSfx[zi], impactPt, 0.55f, (0.98f + 0.04f * nextAudioRand01()) * slowPitch, 8.0f, 60.0f);
                    lastCritSfxT = matchElapsed;
                }
            }
            if (!headless) {
                if (ra2Cfg.graphicEffects) {
                    particles.emitImpactSparks(impactPt.x, impactPt.y, impactPt.z,
                                              -normalAtkToTgt.x, -normalAtkToTgt.y, -normalAtkToTgt.z,
                                              dmg, tgtMat == MaterialKind::Rubber);
                    if (!tgtEliminated && res.critTriggered) {
                        particles.emitCritBurst(impactPt.x, impactPt.y, impactPt.z, tgtState.combat.critHits);
                        electricArcs.emitChassisCritArcs(tgtBot, tgtState.combat.critHits,
                                                         slots[tgtBot].chassisDeform.curVerts.size(),
                                                         slots[tgtBot].half.x, slots[tgtBot].half.y, slots[tgtBot].half.z);
                    }
                }
                if (!tgtEliminated && ra2Cfg.statusMessages) {
                    dmgPopups.addHit(tgtBot, impactPt.x, impactPt.y, impactPt.z,
                                     res.appliedDmg, res.critTriggered, res.fracturedComp >= 0, atkBot < 0);
                }
                if (tgtState.combat.comps[tgtCompIdx].isChassis && tgtState.dropBody != ra2::sim::kInvalidBody) {
                    Slot& tgtSlot = slots[tgtBot];
                    if (tgtSlot.chassisDeform.valid() || tgtSlot.chassisDecals.valid()) {
                        const auto org = physics->origin(tgtState.dropBody);
                        const auto q = physics->orientation(tgtState.dropBody);
                        const float q4[4] = {q.x, q.y, q.z, q.w};
                        const Vec3 jPt = ra2::combat::rotateByQuatInv(
                            q4, {impactPt.x - org.x, impactPt.y - org.y, impactPt.z - org.z});
                        const Vec3 jDir = ra2::combat::rotateByQuatInv(q4, normalAtkToTgt);
                        const Vec3 rawPt = transformPt(tgtSlot.chassisInvRot, {jPt.x, jPt.y, -jPt.z});
                        const Vec3 rawDir = transformPt(tgtSlot.chassisInvRot, {jDir.x, jDir.y, -jDir.z});
                        if (tgtSlot.chassisDeform.valid()) tgtSlot.chassisDeform.applyHit(rawPt, rawDir, dmg);
                        if (tgtSlot.chassisDecals.valid() && !tgtSlot.bot.components.empty() &&
                            !tgtSlot.bot.components[0].chassisTga.empty() && !decalBitmaps.empty()) {
                            const ra2::combat::CompCombatState* atkCc = nullptr;
                            if (!atkStatic && atkBot >= 0 && atkBot < static_cast<int>(sim.size()) &&
                                !sim[atkBot].combat.comps.empty()) {
                                const int aci = (atkComp >= 0 && atkComp < static_cast<int>(sim[atkBot].combat.comps.size()))
                                                    ? atkComp
                                                    : 0;
                                atkCc = &sim[atkBot].combat.comps[aci];
                            }
                            std::string dKey;
                            float bsx = 0.45f, bsy = 0.45f;
                            if (atkCc && !atkCc->decalFile.empty() && decalBitmaps.count(atkCc->decalFile)) {
                                dKey = atkCc->decalFile;
                                if (atkCc->decalSx > 0.f) bsx = atkCc->decalSx;
                                if (atkCc->decalSy > 0.f) bsy = atkCc->decalSy;
                            } else if (atkCc && atkCc->piercing > atkCc->concussion) {
                                dKey = (dmg >= 75.f) ? "pierce02.tga" : "pierce01.tga";
                                bsx = bsy = 0.42f;
                            } else {
                                dKey = (dmg >= 75.f) ? "batter02.tga" : "batter01.tga";
                                bsx = bsy = 0.45f;
                            }
                            auto dit = decalBitmaps.find(dKey);
                            if (dit == decalBitmaps.end()) dit = decalBitmaps.find("batter01.tga");
                            if (dit != decalBitmaps.end()) {
                                const float dmgScale = std::clamp(0.65f + 0.45f * (dmg / 100.f), 0.65f, 1.25f);
                                tgtSlot.chassisDecals.applyStamp(
                                    tgtSlot.bot.components[0].chassisTga, dit->second,
                                    rawPt, rawDir, bsx * dmgScale, bsy * dmgScale, matchElapsed);
                            }
                        }
                    }
                }
            }
            degradeDirtyBots[tgtBot] = 1;

            if (!tgtEliminated && !atkStatic && atkBot >= 0 && atkBot < static_cast<int>(sim.size()) &&
                atkBot != tgtBot && !sim[atkBot].eliminated &&
                matchType != MatchType::KingOfTheHill &&
                (matchType != MatchType::TeamMatch || slots[atkBot].team != slots[tgtBot].team)) {
                sim[atkBot].combat.matchPointsAccum += res.appliedDmg;
            }
            if (dbgDmg) {
                std::fprintf(stderr,
                             "[DMG] t=%.2f atk=%d(c%d)->tgt=%d(c%d) v=%.2f J=%.2f dmg=%.1f applied=%.1f chHp=%.1f/%.0f crit=%d spill=%d\n",
                             matchElapsed, atkBot, atkComp, tgtBot, tgtComp, closingSpeed, impulseJ,
                             dmg, res.appliedDmg, tgtState.combat.chassisHp(), tgtState.combat.chassisMaxHp(),
                             tgtState.combat.critHits, res.internalSpillHits);
            }
            if (!tgtEliminated && res.destroyedNow) {
                markBotEliminated(static_cast<size_t>(tgtBot), ElimReason::Destroyed);
            }
        };

        for (const auto& ev : impacts) {
            if (ev.botA < 0 && ev.botB < 0) {
                if (playCombatAudio && ev.closingSpeed >= 1.6f && (matchElapsed - lastPropClatterT) >= 0.12f) {
                    const int sTag = (ev.arenaSoundTagA >= 0) ? ev.arenaSoundTagA : ev.arenaSoundTagB;
                    if (sTag >= 0 && sTag < static_cast<int>(arenaScriptHost.soundTags.size())) {
                        const auto da = ra2::audio::computeDamageAudio(0.f, ev.closingSpeed, true, false, nextAudioRand01());
                        const float vol = std::clamp(0.18f + ev.closingSpeed * 0.10f, 0.18f, 0.72f);
                        queueImpactSfx(arenaScriptHost.soundTags[sTag], {ev.point.x, ev.point.y, ev.point.z},
                                       vol, da.pitch * slowPitch, 8.0f, 55.f, 0.05f);
                        lastPropClatterT = matchElapsed;
                    }
                }
                continue;
            }
            if (ev.staticA && ev.staticB) continue;
            if (!(ev.isCannonBallA || ev.isCannonBallB) && ev.botA >= 0 && ev.botA == ev.botB) continue;
            const Vec3 pt{ev.point.x, ev.point.y, ev.point.z};
            const Vec3 nAB{ev.normal.x, ev.normal.y, ev.normal.z};
            const Vec3 nBA{-ev.normal.x, -ev.normal.y, -ev.normal.z};
            applyOneDir(ev.botA, ev.compA, ev.bodyA, ev.staticA,
                        ev.arenaMatKindA, ev.arenaDamageScaleA, ev.arenaSoundTagA,
                        ev.botB, ev.compB, ev.closingSpeed, ev.impulseJ, pt, nAB, ev.isCannonBallA);
            if (!ev.unidirectional) {
                applyOneDir(ev.botB, ev.compB, ev.bodyB, ev.staticB,
                            ev.arenaMatKindB, ev.arenaDamageScaleB, ev.arenaSoundTagB,
                            ev.botA, ev.compA, ev.closingSpeed, ev.impulseJ, pt, nBA, ev.isCannonBallB);
            }
        }
        if (!pendingFractures.empty()) {
            std::vector<DetachBatch> batches(sim.size());
            std::vector<std::uint8_t> batchUsed(sim.size(), 0);
            for (const auto& [bIdx, cIdx] : pendingFractures) {
                if (bIdx >= 0 && bIdx < static_cast<int>(sim.size())) {
                    detachBotComponent(bIdx, cIdx, &batches[bIdx]);
                    batchUsed[bIdx] = 1;
                    degradeDirtyBots[bIdx] = 0;  // flushDetachBatch syncs combat degradation once
                }
                if (playCombatAudio) {
                    static constexpr const char* kFrcSfx[] = {
                        "sounds\\frc_generic1.wav", "sounds\\frc_generic2.wav",
                        "sounds\\frc_generic4.wav", "sounds\\frc_generic5.wav"
                    };
                    const int fi = static_cast<int>(nextAudioRand01() * 4.f) % 4;
                    audio.play3D(kFrcSfx[fi], compWorldPos(bIdx, cIdx), 0.88f,
                                 (0.98f + 0.04f * nextAudioRand01()) * slowPitch, 8.0f, 60.0f);
                }
            }
            for (size_t b = 0; b < batches.size(); ++b) {
                if (batchUsed[b]) flushDetachBatch(static_cast<int>(b), batches[b]);
            }
        }
        for (size_t b = 0; b < degradeDirtyBots.size(); ++b) {
            if (degradeDirtyBots[b]) syncBotCombatDegradation(static_cast<int>(b));
        }
        if (!pendingImpactSfx.empty()) {
            constexpr size_t kMaxImpactSfxPerTick = 8;
            if (pendingImpactSfx.size() > kMaxImpactSfxPerTick) {
                std::partial_sort(pendingImpactSfx.begin(), pendingImpactSfx.begin() + kMaxImpactSfxPerTick,
                                  pendingImpactSfx.end(),
                                  [](const PendingImpactSfx& a, const PendingImpactSfx& b) {
                                      return a.priority > b.priority;
                                  });
                pendingImpactSfx.resize(kMaxImpactSfxPerTick);
            }
            for (const PendingImpactSfx& sfx : pendingImpactSfx) {
                audio.play3D(sfx.clip, sfx.pos, sfx.volume, sfx.pitch, sfx.refDist, sfx.maxDist);
            }
        }
    };
    auto pollZones = [&]() {
        if (!physics) return;
        const auto events = physics->updateZones();
        for (const auto& ev : events) {
            bool handled = false;
            for (size_t idx = 0; idx < arenaZoneIds.size() && idx < arena.zones.size(); ++idx) {
                if (arenaZoneIds[idx] != ev.zone) continue;
                const auto& z = arena.zones[idx];
                if (arenaScript.isLoaded() && z.callbackId >= 0) {
                    arenaScript.sendZoneEvent(ev.direction > 0 ? 1 : -1, z.callbackId,
                                              ev.robotGroup + 1, ev.hitChassis);
                }
                if (dbgZone)
                    std::fprintf(stderr, "[ZONE] %s \"%s\" (cb=%d) slot=%d chassis=%d\n",
                                 ev.direction > 0 ? "ENTER" : "EXIT", z.name.c_str(), z.callbackId,
                                 ev.robotGroup + 1, ev.hitChassis ? 1 : 0);
                lastZoneMsg = TextFormat("ZONE %s: %s (cb=%d) [Slot %d%s]",
                                         ev.direction > 0 ? "ENTER" : "EXIT", z.name.c_str(), z.callbackId,
                                         ev.robotGroup + 1, ev.hitChassis ? " chassis" : "");
                lastZoneMsgT = 2.5f;
                handled = true;
                break;
            }
            if (handled) continue;
            for (size_t s = 0; s < sim.size(); ++s) {
                for (size_t idx = 0; idx < sim[s].botZoneIds.size() && idx < slots[s].zones.size(); ++idx) {
                    if (sim[s].botZoneIds[idx] != ev.zone) continue;
                    const auto& z = slots[s].zones[idx];
                    if (dbgZone)
                        std::fprintf(stderr, "[BOTZONE] %s slot=%zu(%s) zone=\"%s\" by slot=%d chassis=%d\n",
                                     ev.direction > 0 ? "ENTER" : "EXIT", s + 1, slots[s].bot.name.c_str(),
                                     z.name.c_str(), ev.robotGroup + 1, ev.hitChassis ? 1 : 0);
                    lastZoneMsg = TextFormat("BOTZONE %s: %s \"%s\" <- [Slot %d%s]",
                                             ev.direction > 0 ? "ENTER" : "EXIT", slots[s].bot.name.c_str(),
                                             z.name.c_str(), ev.robotGroup + 1, ev.hitChassis ? " chassis" : "");
                    lastZoneMsgT = 2.5f;
                    break;
                }
            }
        }
    };
    auto drainScriptEffects = [&]() {
        std::vector<std::pair<int, int>> scriptFractures;
        for (const auto& d : arenaScriptHost.pendingDmg) {
            if (d.bot < 0 || d.bot >= static_cast<int>(sim.size()) || sim[d.bot].combat.comps.empty()) continue;
            auto& st = sim[d.bot];
            const bool wasElim = st.eliminated;
            const int ci = (d.comp >= 0 && d.comp < static_cast<int>(st.combat.comps.size())) ? d.comp : 0;
            const auto res = ra2::combat::applyDamageToBot(
                st.combat, ci, d.amt, {d.hit.x, d.hit.y, d.hit.z},
                [&](int cidx) { return compWorldPos(d.bot, cidx); },
                /*allowFracture*/ false);
            if (res.appliedDmg > 0.f) {
                syncBotCombatDegradation(d.bot);
                if (!headless && !wasElim && ra2Cfg.statusMessages) {
                    dmgPopups.addHit(d.bot, d.hit.x, d.hit.y, d.hit.z,
                                     res.appliedDmg, res.critTriggered, false, true);
                }
                if (!wasElim && res.destroyedNow) {
                    markBotEliminated(static_cast<size_t>(d.bot), ElimReason::Destroyed);
                }
            }
        }
        arenaScriptHost.pendingDmg.clear();
        for (const auto& [bi, ci] : scriptFractures) detachBotComponent(bi, ci);

        for (const auto& z : arenaScriptHost.pendingZaps) {
            if (headless || !ra2Cfg.graphicEffects) continue;
            if (z.bot >= 0 && z.bot < static_cast<int>(sim.size()) && z.bot < static_cast<int>(slots.size())) {
                electricArcs.emitChassisCritArcs(z.bot, std::max(1, z.arcs),
                                                 slots[z.bot].chassisDeform.curVerts.size(),
                                                 slots[z.bot].half.x, slots[z.bot].half.y, slots[z.bot].half.z);
            }
        }
        arenaScriptHost.pendingZaps.clear();

        if (!(matchType == MatchType::KingOfTheHill && kingZoneIdx >= 0)) {
            for (const auto& [bi, pts] : arenaScriptHost.pendingPts) {
                if (bi >= 0 && bi < static_cast<int>(sim.size())) sim[bi].kothPoints += pts;
            }
        }
        arenaScriptHost.pendingPts.clear();

        for (int bi : arenaScriptHost.pendingElims) {
            if (bi >= 0 && bi < static_cast<int>(sim.size())) {
                markBotEliminated(static_cast<size_t>(bi), ElimReason::RingOut);
            }
        }
        arenaScriptHost.pendingElims.clear();
        drainScriptXtraOps();
    };
    const float headlessTimeLimit = std::getenv("RA2_SECS")
        ? std::max(0.1f, static_cast<float>(std::atof(std::getenv("RA2_SECS"))))
        : headlessSecs;
    auto stepMatchRules = [&](float simDt) {
        updateImmobility(simDt);
        for (auto& st : sim) {
            st.combat.stepHudBlinks(simDt, st.eliminated);
        }
        matchElapsed += simDt;
        if (matchType == MatchType::KingOfTheHill && kingZoneIdx >= 0 && kingZoneIdx < static_cast<int>(arenaZoneIds.size())) {
            std::vector<int> aliveInZone;
            for (int grp : physics->zoneOccupants(arenaZoneIds[kingZoneIdx])) {
                if (grp >= 0 && grp < static_cast<int>(sim.size()) && !sim[grp].eliminated) {
                    if (std::find(aliveInZone.begin(), aliveInZone.end(), grp) == aliveInZone.end())
                        aliveInZone.push_back(grp);
                }
            }
            if (aliveInZone.size() == 1) {
                crowdAudio.prevKothScoring = true;
                const int k = aliveInZone[0];
                if (kothSoleKing != k) { kothSoleKing = k; kothScoreAccum = 0.f; }
                kothContested = false;
                kothScoreAccum += simDt;
                while (kothScoreAccum >= 1.0f) {
                    sim[k].kothPoints += 10;
                    kothScoreAccum -= 1.0f;
                    if (!headless && audio.isEnabled() && screen == Scr::Match) {
                        audio.play2D("sounds\\start_scoring.wav", 0.72f, 1.0f, ra2::audio::AudioBus::Sfx);
                    }
                    if (dbgZone || headless)
                        std::fprintf(stderr, "[KOTH] t=%.2fs slot=%d(%s) pts=%d\n",
                                     matchElapsed, k + 1, slots[k].bot.name.c_str(), sim[k].kothPoints);
                }
                if (kKothLimits[kothLimitIdx] > 0 && sim[k].kothPoints >= kKothLimits[kothLimitIdx]) {
                    matchOver = true;
                    winnerSlot = k;
                    return;
                }
            } else if (aliveInZone.size() > 1) {
                crowdAudio.prevKothScoring = false;
                kothContested = true;
            } else {
                crowdAudio.prevKothScoring = false;
                kothSoleKing = -1;
                kothContested = false;
                kothScoreAccum = 0.f;
            }
        }
        if (matchType == MatchType::Annihilator && annih.active) {
            const float effectiveTimeLimit = headless ? headlessTimeLimit : static_cast<float>(kTimeLimits[timeLimitIdx]);
            std::vector<ra2::AnnihilatorCompetitorSnap> snaps;
            snaps.reserve(slots.size());
            for (int k = 0; k < static_cast<int>(slots.size()) && k < static_cast<int>(sim.size()); ++k) {
                if (!slots[k].loaded || !annih.isActive(k)) continue;
                ra2::AnnihilatorCompetitorSnap sn;
                sn.slot = k;
                sn.name = slots[k].bot.name;
                sn.eliminated = sim[k].eliminated;
                sn.elimReasonCode = static_cast<int>(sim[k].elimReason);
                sn.points = sim[k].combat.matchPoints();
                const float cMax = sim[k].combat.chassisMaxHp();
                sn.chassisHpFrac = (cMax > 0.f) ? std::clamp(sim[k].combat.chassisHp() / cMax, 0.f, 1.f) : 0.f;
                float sumCur = 0.f, sumMax = 0.f;
                for (const auto& cp : sim[k].combat.comps) {
                    sumCur += std::max(0.f, cp.curHp);
                    sumMax += std::max(0.f, cp.maxHp);
                }
                sn.totalHpFrac = (sumMax > 0.f) ? std::clamp(sumCur / sumMax, 0.f, 1.f) : sn.chassisHpFrac;
                snaps.push_back(std::move(sn));
            }
            const bool clockExpired = (effectiveTimeLimit > 0.f && matchElapsed >= effectiveTimeLimit - 1e-3f);
            std::string reason;
            const int elimSlot = annih.pickEliminatedSlot(snaps, clockExpired, reason);
            if (elimSlot >= 0) {
                int elimPts = 0;
                for (const auto& sn : snaps) if (sn.slot == elimSlot) { elimPts = sn.points; break; }
                annih.finishRound(elimSlot, slots[elimSlot].bot.name, reason, elimPts);
                if (clockExpired) matchElapsed = effectiveTimeLimit;
                matchOver = true;
                timeUp = clockExpired;
                winnerSlot = annih.tournamentOver ? annih.championSlot : -1;
            }
            return;
        }
        int loadedCount = 0, aliveCount = 0, lastAlive = -1;
        int aliveTeams[2] = {0, 0}, firstAliveTeamSlot[2] = {-1, -1};
        for (int k = 0; k < static_cast<int>(slots.size()); ++k) {
            if (!slots[k].loaded) continue;
            ++loadedCount;
            if (!sim[k].eliminated) {
                ++aliveCount;
                lastAlive = k;
                const int tm = (slots[k].team == 1) ? 1 : 0;
                ++aliveTeams[tm];
                if (firstAliveTeamSlot[tm] < 0) firstAliveTeamSlot[tm] = k;
            }
        }
        if (matchType == MatchType::TeamMatch && loadedCount >= 2) {
            if (aliveTeams[0] == 0 || aliveTeams[1] == 0) {
                matchOver = true;
                if (aliveTeams[0] > 0) { winnerTeam = 0; winnerSlot = firstAliveTeamSlot[0]; }
                else if (aliveTeams[1] > 0) { winnerTeam = 1; winnerSlot = firstAliveTeamSlot[1]; }
                else { winnerTeam = -1; winnerSlot = -1; }
                return;
            }
        } else if (loadedCount >= 2 && aliveCount <= 1) {
            matchOver = true;
            winnerSlot = lastAlive;
            return;
        }
        const float effectiveTimeLimit = headless ? headlessTimeLimit : static_cast<float>(kTimeLimits[timeLimitIdx]);
        if (effectiveTimeLimit > 0.f && matchElapsed >= effectiveTimeLimit - 1e-3f) {
            matchElapsed = effectiveTimeLimit;
            matchOver = true;
            timeUp = true;
            if (matchType == MatchType::KingOfTheHill) {
                int bestPts = 0, bestSlot = -1;
                bool tie = false;
                for (int k = 0; k < static_cast<int>(sim.size()); ++k) {
                    if (!slots[k].loaded) continue;
                    if (sim[k].kothPoints > bestPts) { bestPts = sim[k].kothPoints; bestSlot = k; tie = false; }
                    else if (sim[k].kothPoints == bestPts && bestPts > 0) tie = true;
                }
                winnerSlot = tie ? -1 : bestSlot;
            } else if (matchType == MatchType::TeamMatch) {
                int teamPts[2] = {0, 0};
                int firstSlot[2] = {-1, -1};
                for (int k = 0; k < static_cast<int>(sim.size()) && k < static_cast<int>(slots.size()); ++k) {
                    if (!slots[k].loaded) continue;
                    const int tm = (slots[k].team == 1) ? 1 : 0;
                    teamPts[tm] += sim[k].combat.matchPoints();
                    if (firstSlot[tm] < 0 || (!sim[k].eliminated && sim[firstSlot[tm]].eliminated)) firstSlot[tm] = k;
                }
                if (teamPts[0] > teamPts[1]) { winnerTeam = 0; winnerSlot = firstSlot[0]; }
                else if (teamPts[1] > teamPts[0]) { winnerTeam = 1; winnerSlot = firstSlot[1]; }
                else { winnerTeam = -1; winnerSlot = -1; }
            } else {
                int bestPts = 0, bestSlot = -1;
                bool tie = false;
                for (int k = 0; k < static_cast<int>(sim.size()) && k < static_cast<int>(slots.size()); ++k) {
                    if (!slots[k].loaded || sim[k].eliminated) continue;
                    const int pts = sim[k].combat.matchPoints();
                    if (pts > bestPts) { bestPts = pts; bestSlot = k; tie = false; }
                    else if (pts == bestPts && bestPts > 0) tie = true;
                }
                winnerSlot = tie ? -1 : bestSlot;
            }
        }
    };
    if (dropShot) {
        if (!shot.empty() || headless) {
            const float simSecs = std::getenv("RA2_SECS") ? static_cast<float>(std::atof(std::getenv("RA2_SECS"))) : headlessSecs;
            const int totalSteps = static_cast<int>(ra2::sim::PhysicsWorld::kStepHz * simSecs);
            const float stepDt = 1.f / ra2::sim::PhysicsWorld::kStepHz;
            const bool runAi = headless || std::getenv("RA2_AI") != nullptr;
            const bool stopOnOver = untilOver || headlessRuns > 1;
            std::vector<int> wins(slots.size(), 0);
            int draws = 0;
            const int nRuns = headless ? headlessRuns : 1;
            std::string savePath = outPath;
            if (savePath.empty() && nRuns > 1) {
                char ts[32] = {};
                std::time_t now = std::time(nullptr);
                if (const std::tm* lt = std::localtime(&now))
                    std::snprintf(ts, sizeof(ts), "%04d%02d%02d_%02d%02d%02d",
                                  lt->tm_year + 1900, lt->tm_mon + 1, lt->tm_mday, lt->tm_hour, lt->tm_min, lt->tm_sec);
                fs::path resDir = exeDir / "match_results";
                std::error_code ec;
                fs::create_directories(resDir, ec);
                fs::path outDir = fs::is_directory(resDir, ec) ? resDir : exeDir;
                savePath = ra2::safePathToString(outDir / (std::string("OpenRobotArena2_results_") + ts + ".txt"));
            }
            if (!savePath.empty()) {
                fs::path parent = fs::path(savePath).parent_path();
                if (!parent.empty()) {
                    std::error_code ec;
                    fs::create_directories(parent, ec);
                }
            }
            FILE* outFile = !savePath.empty() ? std::fopen(savePath.c_str(), "w") : nullptr;
            if (outFile) {
                std::fprintf(outFile, "Arena: %s\nMaxSecs: %.2f\nRuns: %d\n", arenaPath.c_str(), simSecs, nRuns);
                for (size_t k = 0; k < slots.size(); ++k)
                    if (slots[k].loaded) std::fprintf(outFile, "Slot %zu: %s (%s)\n", k + 1, slots[k].bot.name.c_str(), slots[k].path.c_str());
                std::fprintf(outFile, "\n");
            }
            int totalNanBodies = 0;
            size_t loadedBots = 0;
            for (const Slot& sl : slots) if (sl.loaded) ++loadedBots;
            for (int r = 0; r < nRuns; ++r) {
                if (matchType == MatchType::Annihilator) {
                    startAnnihilatorTournament();
                    while (true) {
                        int runSteps = 0;
                        int runNanBodies = 0;
                        float runMaxSpeed = 0.f;
                        size_t roundLoaded = 0;
                        for (const Slot& sl : slots) if (sl.loaded) ++roundLoaded;
                        for (int i = 0; i < totalSteps; ++i) {
                            if (autoDrive) {
                                for (size_t k = 0; k < slots.size(); ++k)
                                    if (!sim[k].drives.empty()) applyDrive(static_cast<int>(k), sim[k].eliminated ? kZeroSignals : autoSignals(static_cast<int>(k)));
                            } else if (runAi) {
                                stepAiBatch(stepDt, false);
                            }
                            physics->advance(stepDt);
                            processCombatImpacts();
                            logBurstTransitions();
                            logPistonTransitions();
                            pollZones();
                            if (arenaScript.isLoaded()) arenaScript.step(stepDt);
                            drainScriptEffects();
                            stepMatchRules(stepDt);
                            ++runSteps;
                            const bool doneStep = (i + 1 == totalSteps) || matchOver;
                            if ((i % 24 == 0) || doneStep) {
                                for (size_t k = 0; k < sim.size(); ++k) {
                                    for (ra2::sim::BodyId bid : sim[k].simBodies) {
                                        if (bid == ra2::sim::kInvalidBody) continue;
                                        const auto bp = physics->position(bid);
                                        const auto bv = physics->linearVelocity(bid);
                                        if (!std::isfinite(bp.x) || !std::isfinite(bp.y) || !std::isfinite(bp.z) ||
                                            !std::isfinite(bv.x) || !std::isfinite(bv.y) || !std::isfinite(bv.z)) {
                                            ++runNanBodies;
                                        } else {
                                            const float spd = std::sqrt(bv.x * bv.x + bv.y * bv.y + bv.z * bv.z);
                                            if (spd > runMaxSpeed) runMaxSpeed = spd;
                                        }
                                    }
                                }
                            }
                            if (matchOver) break;
                        }
                        totalNanBodies += runNanBodies;
                        std::fprintf(stderr, "[SOAK] arena=%s bots=%zu secs=%.1f steps=%d nanBodies=%d maxSpeed=%.2f\n",
                                     arenaPath.c_str(), roundLoaded, static_cast<float>(runSteps) * stepDt, runSteps,
                                     runNanBodies, runMaxSpeed);
                        if (annih.roundOver) {
                            std::fprintf(stderr, "[ANNIHILATOR] round=%d/%d eliminated=slot%d(%s) reason=\"%s\" pts=%d remain=%d\n",
                                         annih.round, annih.totalRounds(), annih.lastElimSlot + 1,
                                         annih.lastElimName.c_str(), annih.lastElimReason.c_str(),
                                         annih.lastElimPoints, annih.activeCount());
                        } else {
                            break;
                        }
                        if (annih.tournamentOver) {
                            const char* champName = (annih.championSlot >= 0 && annih.championSlot < static_cast<int>(slots.size()))
                                                        ? slots[annih.championSlot].bot.name.c_str() : "draw";
                            std::fprintf(stderr, "[ANNIHILATOR] champion=slot%d(%s) rounds=%d\n",
                                         annih.championSlot + 1, champName, annih.round);
                            if (winnerSlot >= 0) ++wins[winnerSlot];
                            else ++draws;
                            std::fprintf(stdout, "run %d/%d: winner=%d name=\"%s\" reason=annihilator elapsed=%.2fs\n",
                                         r + 1, nRuns, winnerSlot >= 0 ? (winnerSlot + 1) : 0, champName, matchElapsed);
                            if (outFile)
                                std::fprintf(outFile, "run %d/%d: winner=%d name=\"%s\" reason=annihilator elapsed=%.2fs\n",
                                             r + 1, nRuns, winnerSlot >= 0 ? (winnerSlot + 1) : 0, champName, matchElapsed);
                            break;
                        }
                        advanceAnnihilatorRound();
                    }
                    continue;
                }
                startDrop();
                int runSteps = 0;
                int runNanBodies = 0;
                float runMaxSpeed = 0.f;
                for (int i = 0; i < totalSteps; ++i) {
                    if (autoDrive) {
                        for (size_t k = 0; k < slots.size(); ++k)
                            if (!sim[k].drives.empty()) applyDrive(static_cast<int>(k), sim[k].eliminated ? kZeroSignals : autoSignals(static_cast<int>(k)));
                    } else if (runAi) {
                        stepAiBatch(stepDt, false);
                    }
                    physics->advance(stepDt);
                    processCombatImpacts();
                    logBurstTransitions();
                    logPistonTransitions();
                    pollZones();
                    if (arenaScript.isLoaded()) arenaScript.step(stepDt);
                    drainScriptEffects();
                    stepMatchRules(stepDt);
                    ++runSteps;
                    const bool doneStep = (i + 1 == totalSteps) || (stopOnOver && matchOver);
                    if ((i % 24 == 0) || doneStep) {
                        for (size_t k = 0; k < sim.size(); ++k) {
                            for (ra2::sim::BodyId bid : sim[k].simBodies) {
                                if (bid == ra2::sim::kInvalidBody) continue;
                                const auto bp = physics->position(bid);
                                const auto bv = physics->linearVelocity(bid);
                                if (!std::isfinite(bp.x) || !std::isfinite(bp.y) || !std::isfinite(bp.z) ||
                                    !std::isfinite(bv.x) || !std::isfinite(bv.y) || !std::isfinite(bv.z)) {
                                    ++runNanBodies;
                                } else {
                                    const float spd = std::sqrt(bv.x * bv.x + bv.y * bv.y + bv.z * bv.z);
                                    if (spd > runMaxSpeed) runMaxSpeed = spd;
                                }
                            }
                        }
                    } else if (i % 12 == 0) {
                        for (size_t k = 0; k < sim.size(); ++k) {
                            const ra2::sim::BodyId bid = sim[k].dropBody;
                            if (bid == ra2::sim::kInvalidBody) continue;
                            const auto bp = physics->position(bid);
                            const auto bv = physics->linearVelocity(bid);
                            if (!std::isfinite(bp.x) || !std::isfinite(bp.y) || !std::isfinite(bp.z) ||
                                !std::isfinite(bv.x) || !std::isfinite(bv.y) || !std::isfinite(bv.z)) {
                                ++runNanBodies;
                            } else {
                                const float spd = std::sqrt(bv.x * bv.x + bv.y * bv.y + bv.z * bv.z);
                                if (spd > runMaxSpeed) runMaxSpeed = spd;
                            }
                        }
                    }
                    if (stopOnOver && matchOver) break;
                }
                totalNanBodies += runNanBodies;
                std::fprintf(stderr, "[SOAK] arena=%s bots=%zu secs=%.1f steps=%d nanBodies=%d maxSpeed=%.2f\n",
                             arenaPath.c_str(), loadedBots, static_cast<float>(runSteps) * stepDt, runSteps,
                             runNanBodies, runMaxSpeed);
                if (std::getenv("RA2_DBGPWR") && physics) {
                    for (size_t s = 0; s < slots.size() && s < 4; ++s) {
                        if (!slots[s].loaded) continue;
                        const auto ps = physics->botPowerStatus(static_cast<int>(s));
                        std::fprintf(stderr, "[PWR] slot=%zu (%s) elec=%.1f/%.0f (scale=%.2f) air=%.1f/%.0f (scale=%.2f)\n",
                                     s + 1, slots[s].bot.name.c_str(),
                                     ps.elecCharge, ps.elecMaxCharge, ps.elecScale,
                                     ps.airCharge, ps.airMaxCharge, ps.airScale);
                    }
                }
                if (stopOnOver) {
                    if (winnerSlot >= 0) ++wins[winnerSlot];
                    else ++draws;
                    const char* wName = winnerSlot >= 0 ? slots[winnerSlot].bot.name.c_str() : "draw";
                    const char* reason = "timeup";
                    if (!timeUp && matchOver) {
                        if (lastElimReason == ElimReason::Immobile) reason = "immobilized";
                        else if (lastElimReason == ElimReason::RingOut) reason = "eliminated";
                        else if (lastElimReason == ElimReason::Destroyed) reason = "destroyed";
                        else if (matchType == MatchType::KingOfTheHill && winnerSlot >= 0) reason = "points";
                        else reason = "eliminated";
                    }
                    std::fprintf(stdout, "run %d/%d: winner=%d name=\"%s\" reason=%s elapsed=%.2fs\n",
                                 r + 1, nRuns, winnerSlot >= 0 ? (winnerSlot + 1) : 0, wName, reason, matchElapsed);
                    if (outFile)
                        std::fprintf(outFile, "run %d/%d: winner=%d name=\"%s\" reason=%s elapsed=%.2fs\n",
                                     r + 1, nRuns, winnerSlot >= 0 ? (winnerSlot + 1) : 0, wName, reason, matchElapsed);
                }
            }
            if (nRuns > 1) {
                std::fprintf(stdout, "SUMMARY (%d runs):", nRuns);
                if (outFile) std::fprintf(outFile, "\nSUMMARY (%d runs):", nRuns);
                for (size_t k = 0; k < slots.size(); ++k)
                    if (slots[k].loaded) {
                        std::fprintf(stdout, "  Slot%zu(%s)=%d (%.1f%%)", k + 1, slots[k].bot.name.c_str(), wins[k], 100.f * wins[k] / nRuns);
                        if (outFile) std::fprintf(outFile, "  Slot%zu(%s)=%d (%.1f%%)", k + 1, slots[k].bot.name.c_str(), wins[k], 100.f * wins[k] / nRuns);
                    }
                std::fprintf(stdout, "  Draws=%d (%.1f%%)\n", draws, 100.f * draws / nRuns);
                if (outFile) std::fprintf(outFile, "  Draws=%d (%.1f%%)\n", draws, 100.f * draws / nRuns);
            }
            if (outFile) {
                std::fclose(outFile);
                std::fprintf(stdout, "Results saved to: %s\n", savePath.c_str());
            }
            for (size_t k = 0; k < sim.size(); ++k)
                if (sim[k].dropBody != ra2::sim::kInvalidBody) {
                    const auto q = physics->orientation(sim[k].dropBody);
                    const auto p = physics->position(sim[k].dropBody);
                    const auto lv = physics->linearVelocity(sim[k].dropBody);
                    std::fprintf(stderr, "slot %zu(%s) yaw %.1f deg | COM (%.3f %.3f %.3f), start (%.3f %.3f %.3f), |v_xz|=%.2f m/s",
                                 k, slots[k].bot.name.c_str(), 2.f * std::atan2(q.y, q.w) * 57.2958f,
                                 p.x, p.y, p.z, slots[k].origin0.x, slots[k].origin0.y, slots[k].origin0.z, std::hypot(lv.x, lv.z));
                    if (matchType == MatchType::KingOfTheHill) std::fprintf(stderr, " kothPts=%d", sim[k].kothPoints);
                    else std::fprintf(stderr, " hp=%.0f/%.0f crit=%d pts=%d",
                                      sim[k].combat.chassisHp(), sim[k].combat.chassisMaxHp(),
                                      sim[k].combat.critHits, sim[k].combat.matchPoints());
                    std::fprintf(stderr, "\n");
                }
            if (headless) return (totalNanBodies > 0) ? 1 : 0;
        } else if (matchType == MatchType::Annihilator) {
            startAnnihilatorTournament();
        } else startDrop();
        if (headless) return 0;
    }
    struct TestObstacleDef {
        const char* label;
        const char* relGmf;
        const char* soundPath;
    };
    static constexpr TestObstacleDef kTestObstacles[6] = {
        {"None",    "",                                 ""},
        {"Crates",  "Arenas/crates/crates.gmf",         "Sounds\\crate.wav"},
        {"Blocks",  "Arenas/cinderblocks/blocks.gmf",   "Sounds\\cinderblock2.wav"},
        {"Barrels", "Arenas/barrels/barrels.gmf",       "Sounds\\barrel_collision2.wav"},
        {"Cones",   "Arenas/cones/cones.gmf",           "Sounds\\cone.wav"},
        {"Ramps",   "Arenas/ramps/ramps.gmf",           ""},
    };
    auto enterTestRobot = [&](int obstacleIdx) -> bool {
        if (!ws.hasGeometry || ws.botPath.empty()) return false;
        saveWorkshopOverviewIfDirty();
        stopWorkshopWiringAudio();
        if (!musicPreviewActive && audio.isEnabled() && !audio.currentMusicKey().empty()) {
            audio.stopMusic();
        }
        if (!ws.testActive) {
            ws.testSavedArenaPath = arena.sourcePath;
            ws.testSavedMatchType = matchType;
            ws.testSavedHazards = hazardsEnabled;
            ws.testSavedCamMode = camMode;
            ws.testSavedFocus = focus;
            ws.testSavedYaw = yaw;
            ws.testSavedPitch = pitch;
            ws.testSavedDist = dist;
            ws.testSavedAutoOrbit = autoOrbit;
            ws.testSavedTimeScaleIdx = timeScaleIdx;
            ws.testSavedSlots.clear();
            ws.testSavedSlots.reserve(slots.size());
            for (const Slot& s : slots) {
                ws.testSavedSlots.push_back({s.path, s.mode, s.team, s.isAi, s.inputSource, s.spawn, s.loaded});
            }
        }
        ws.testActive = true;
        ws.testObstacleIdx = std::clamp(obstacleIdx, 0, 5);
        matchType = MatchType::Deathmatch;
        hazardsEnabled = true;
        timeScaleIdx = 2;
        showControls = false;
        showPauseMenu = false;

        const fs::path practicePath = fs::path(assets) / "Arenas" / "practice arena" / "practice_arena.gmf";
        if (!loadArenaScene(practicePath.string(), assets, shader, arena)) {
            showCompAlert("Failed to load Practice Arena.");
            return false;
        }
        if (ws.testObstacleIdx > 0) {
            const fs::path obsPath = fs::path(assets) / kTestObstacles[ws.testObstacleIdx].relGmf;
            appendArenaObstacleGmf(obsPath.string(), kTestObstacles[ws.testObstacleIdx].soundPath, assets, shader, arena);
        }

        unloadAllSlots();
        slots.resize(1);
        slots[0].mode = 3;
        slots[0].path = ws.botPath;
        slots[0].team = 0;
        slots[0].setInputSource(ra2::input::InputSource::Keyboard);
        slots[0].spawn = 0;
        buildArenaNavAndSpawns();
        loadSlot(0);
        computeOverview();

        startDrop();
        matchPhase = MatchPhase::Fighting;
        matchOver = false;
        timeUp = false;
        camMode = CamMode::Orbit;
        focus = 0;
        yaw = -24.f;
        pitch = 16.f;
        dist = playerOrbitDist(0);
        camDistSmooth = dist;
        autoOrbit = false;
        driverCam.reset();
        return true;
    };
    auto stepCheatbotActuators = [&](float simDt, bool allowLiveAudio, bool paused, float timeScale) {
        if (!physics) return;
        const bool playFxAudio = allowLiveAudio && audio.isEnabled() && !paused && !showControls;
        const float slowPitch = (timeScale < 1.f) ? std::max(0.60f, timeScale) : 1.f;
        const Vec3 lisPos = audio.listenerPos();
        const Vec3 lisRight = audio.listenerRight();

        auto ensureLoop = [&](ra2::audio::AudioEngine::LoopId& loopId, const std::string& clip) {
            if (loopId == ra2::audio::AudioEngine::kInvalidLoop && !clip.empty()) {
                loopId = audio.createLoop(clip, 1.f, ra2::audio::AudioBus::Sfx);
            }
        };
        auto stopLoop = [&](ra2::audio::AudioEngine::LoopId& loopId) {
            if (loopId != ra2::audio::AudioEngine::kInvalidLoop) {
                audio.setLoopState(loopId, false, 0.f, 1.f, 0.f);
            }
        };
        auto hostBodyFor = [&](const BotSimState& st, int bodyIdx) -> ra2::sim::BodyId {
            if (bodyIdx >= 0 && bodyIdx < static_cast<int>(st.simBodies.size()) &&
                st.simBodies[bodyIdx] != ra2::sim::kInvalidBody) {
                return st.simBodies[bodyIdx];
            }
            return st.dropBody;
        };
        auto bodyPointWorld = [&](ra2::sim::BodyId bid, ra2::sim::V3 lp) -> ra2::sim::V3 {
            const auto org = physics->origin(bid);
            const auto q = physics->orientation(bid);
            const float q4[4] = {q.x, q.y, q.z, q.w};
            const Vec3 r = ra2::combat::rotateByQuat(q4, {lp.x, lp.y, lp.z});
            return {org.x + r.x, org.y + r.y, org.z + r.z};
        };
        auto bodyDirWorld = [&](ra2::sim::BodyId bid, ra2::sim::V3 ld) -> ra2::sim::V3 {
            const auto q = physics->orientation(bid);
            const float q4[4] = {q.x, q.y, q.z, q.w};
            const Vec3 r = ra2::combat::rotateByQuat(q4, {ld.x, ld.y, ld.z});
            const float len = std::max(1e-5f, std::sqrt(r.x * r.x + r.y * r.y + r.z * r.z));
            return {r.x / len, r.y / len, r.z / len};
        };

        for (size_t sIdx = 0; sIdx < sim.size() && sIdx < slots.size(); ++sIdx) {
            auto& st = sim[sIdx];
            if (!slots[sIdx].loaded || !st.hasAnyCheatbotActuator()) continue;
            const auto pwr = physics->botPowerStatus(static_cast<int>(sIdx));
            float extraElec = 0.f;
            float extraAir = 0.f;
            const bool botCanAct = !st.eliminated && (!matchOver || static_cast<int>(sIdx) == winnerSlot);

            // 1. Cannons
            for (auto& cs : st.cannons) {
                if (cs.cooldown > 0.f) cs.cooldown = std::max(0.f, cs.cooldown - simDt);
                if (cs.airDrainT > 0.f) {
                    cs.airDrainT = std::max(0.f, cs.airDrainT - simDt);
                    extraAir += cs.airRate;
                }
                if (cs.projBody != ra2::sim::kInvalidBody) {
                    cs.projAge += simDt;
                    if (cs.projAge > 6.0f) {
                        physics->removeBody(cs.projBody);
                        cs.projBody = ra2::sim::kInvalidBody;
                        cs.projAge = 0.f;
                    }
                }
                const bool rising = cs.fireCmd && !cs.prevFire;
                cs.prevFire = cs.fireCmd;
                if (!botCanAct || cs.detached || !rising || cs.cooldown > 0.f) continue;
                if (!pwr.hasAirTank || pwr.airCharge <= 0.f || pwr.airScale <= 0.05f) continue;
                const ra2::sim::BodyId hbid = hostBodyFor(st, cs.bodyIdx);
                if (hbid == ra2::sim::kInvalidBody) continue;
                const ra2::sim::V3 muzzleW = bodyPointWorld(hbid, cs.localMuzzle);
                const ra2::sim::V3 dirW = bodyDirWorld(hbid, cs.localDir);
                const auto hVel = physics->linearVelocity(hbid);
                const float hpSc = st.combat.compHpScale(cs.comp);
                const float spd = 26.f * std::max(0.35f, pwr.airScale) * hpSc;
                const ra2::sim::V3 launchVel{hVel.x + dirW.x * spd, hVel.y + dirW.y * spd + 1.2f, hVel.z + dirW.z * spd};
                if (cs.projBody == ra2::sim::kInvalidBody) {
                    cs.projBody = physics->addProjectileSphere(0.24f, muzzleW, 25.f, launchVel, static_cast<int>(sIdx), cs.comp, 0.30f);
                } else {
                    physics->resetProjectileSphere(cs.projBody, muzzleW, launchVel, static_cast<int>(sIdx), 0.30f);
                }
                cs.projAge = 0.f;
                cs.cooldown = 1.25f;
                cs.airDrainT = 0.60f;
                extraAir += cs.airRate;
                physics->applyBodyWorldImpulse(hbid, {-dirW.x * 225.f, -dirW.y * 225.f, -dirW.z * 225.f});
                if (!headless && ra2Cfg.graphicEffects) {
                    particles.emitFlameJet(muzzleW.x, muzzleW.y, muzzleW.z, dirW.x * 8.f, dirW.y * 8.f, dirW.z * 8.f, 0.25f, 0.25f, 0.25f);
                    particles.emitSmokePuff(muzzleW.x, muzzleW.y, muzzleW.z, dirW.x * 4.f, dirW.y * 4.f + 1.f, dirW.z * 4.f, false);
                }
                if (playFxAudio) {
                    audio.play3D(cs.fireSound, {muzzleW.x, muzzleW.y, muzzleW.z}, 0.92f, slowPitch, 10.0f, 80.f);
                }
            }

            // 2. Flamethrowers
            for (auto& fl : st.flamers) {
                const bool active = botCanAct && !fl.detached && fl.cmdMag > 0.05f &&
                                    pwr.hasAirTank && pwr.hasBattery && pwr.airCharge > 0.f && pwr.elecCharge > 0.f &&
                                    pwr.airScale > 0.05f && pwr.elecScale > 0.05f;
                if (!active) {
                    fl.emitAcc = 0.f;
                    fl.dmgAcc = 0.f;
                    stopLoop(fl.loopId);
                    continue;
                }
                extraAir += fl.airRate * fl.cmdMag;
                extraElec += fl.elecRate * fl.cmdMag;
                const ra2::sim::BodyId hbid = hostBodyFor(st, fl.bodyIdx);
                if (hbid == ra2::sim::kInvalidBody) { stopLoop(fl.loopId); continue; }
                const ra2::sim::V3 nozW = bodyPointWorld(hbid, fl.localNozzle);
                const ra2::sim::V3 dirW = bodyDirWorld(hbid, fl.localDir);
                const auto hVel = physics->linearVelocity(hbid);
                const float rangeScale = std::min(pwr.airScale, pwr.elecScale) * st.combat.compHpScale(fl.comp);
                if (!headless && ra2Cfg.graphicEffects) {
                    fl.emitAcc = std::min(fl.emitAcc + simDt, 0.12f);
                    while (fl.emitAcc >= 0.022f) {
                        fl.emitAcc -= 0.022f;
                        const float jSpd = 7.5f * fl.cmdMag * std::max(0.4f, rangeScale);
                        particles.emitFlameJet(nozW.x, nozW.y, nozW.z,
                                               hVel.x + dirW.x * jSpd, hVel.y + dirW.y * jSpd, hVel.z + dirW.z * jSpd,
                                               0.35f, 0.25f, 0.35f);
                    }
                }
                fl.dmgAcc = std::min(fl.dmgAcc + simDt, 0.50f);
                while (fl.dmgAcc >= 0.25f) {
                    fl.dmgAcc -= 0.25f;
                    const float len = 3.6f * std::max(0.4f, rangeScale);
                    const ra2::sim::V3 tipW{nozW.x + dirW.x * len, nozW.y + dirW.y * len, nozW.z + dirW.z * len};
                    const auto hit = physics->raycastBots(nozW, tipW, true);
                    if (hit.botSlot >= 0 && hit.botSlot != static_cast<int>(sIdx) && hit.botSlot < static_cast<int>(sim.size())) {
                        auto& tgt = sim[hit.botSlot];
                        if (!tgt.combat.comps.empty()) {
                            const bool wasElim = tgt.eliminated;
                            const auto res = ra2::combat::applyDamageToBot(
                                tgt.combat, 0, 25.f * fl.cmdMag, {hit.point.x, hit.point.y, hit.point.z},
                                [&](int ci) { return compWorldPos(hit.botSlot, ci); }, false);
                            if (res.appliedDmg > 0.f) {
                                syncBotCombatDegradation(hit.botSlot);
                                if (!wasElim && matchType != MatchType::KingOfTheHill &&
                                    (matchType != MatchType::TeamMatch || slots[sIdx].team != slots[hit.botSlot].team)) {
                                    st.combat.matchPointsAccum += res.appliedDmg;
                                }
                                if (!headless && !wasElim && ra2Cfg.statusMessages) {
                                    dmgPopups.addHit(hit.botSlot, hit.point.x, hit.point.y, hit.point.z,
                                                     res.appliedDmg, res.critTriggered, false, false);
                                }
                                if (screen == Scr::Match && !wasElim && res.destroyedNow) {
                                    markBotEliminated(static_cast<size_t>(hit.botSlot), ElimReason::Destroyed);
                                }
                            }
                        }
                    }
                }
                if (playFxAudio) {
                    ensureLoop(fl.loopId, fl.fireSound);
                    if (fl.loopId != ra2::audio::AudioEngine::kInvalidLoop) {
                        const auto sp = ra2::audio::computeSpatial({nozW.x, nozW.y, nozW.z}, lisPos, lisRight, 0.72f * fl.cmdMag, 8.f, 55.f);
                        audio.setLoopState(fl.loopId, sp.audible, sp.volume, (0.95f + 0.15f * fl.cmdMag) * slowPitch, sp.pan);
                    }
                } else {
                    stopLoop(fl.loopId);
                }
            }

            // 3. Hovercraft audio
            for (auto& hv : st.hovers) {
                const bool active = botCanAct && !hv.detached && pwr.hasAirTank && pwr.airCharge > 0.f && pwr.airScale > 0.05f;
                if (active && playFxAudio) {
                    ensureLoop(hv.loopId, hv.fireSound);
                    if (hv.loopId != ra2::audio::AudioEngine::kInvalidLoop) {
                        const float mag = std::clamp(std::max(std::fabs(hv.fwd), std::fabs(hv.turn)), 0.f, 1.f);
                        const auto pos = physics->position(hostBodyFor(st, hv.bodyIdx));
                        const auto sp = ra2::audio::computeSpatial({pos.x, pos.y, pos.z}, lisPos, lisRight, 0.28f + 0.34f * mag, 9.f, 65.f);
                        audio.setLoopState(hv.loopId, sp.audible, sp.volume, (0.85f + 0.35f * mag) * slowPitch, sp.pan);
                    }
                } else {
                    stopLoop(hv.loopId);
                }
            }

            // 4. Magnet audio & sparks
            for (auto& mg : st.magnets) {
                const float strAbs = std::fabs(mg.strength);
                const bool active = botCanAct && !mg.detached && strAbs > 0.05f &&
                                    pwr.hasBattery && pwr.elecCharge > 0.f && pwr.elecScale > 0.05f;
                if (active) {
                    const ra2::sim::BodyId hbid = hostBodyFor(st, mg.bodyIdx);
                    const ra2::sim::V3 mPos = bodyPointWorld(hbid, mg.localPos);
                    if (!headless && ra2Cfg.graphicEffects) {
                        mg.sparkAcc += simDt;
                        if (mg.sparkAcc >= 0.14f) {
                            mg.sparkAcc = 0.f;
                            const ra2::sim::V3 mDir = bodyDirWorld(hbid, mg.localAxis);
                            particles.emitImpactSparks(mPos.x + mDir.x * 0.25f, mPos.y + mDir.y * 0.25f, mPos.z + mDir.z * 0.25f,
                                                       mDir.x, mDir.y, mDir.z, 25.f, false);
                        }
                    }
                    if (playFxAudio) {
                        ensureLoop(mg.loopId, mg.fireSound);
                        if (mg.loopId != ra2::audio::AudioEngine::kInvalidLoop) {
                            const auto sp = ra2::audio::computeSpatial({mPos.x, mPos.y, mPos.z}, lisPos, lisRight, 0.45f * strAbs, 8.f, 60.f);
                            audio.setLoopState(mg.loopId, sp.audible, sp.volume, (mg.strength > 0.f ? 1.05f : 0.85f) * slowPitch, sp.pan);
                        }
                    } else {
                        stopLoop(mg.loopId);
                    }
                } else {
                    mg.sparkAcc = 0.f;
                    stopLoop(mg.loopId);
                }
            }
            physics->setBotExtraPowerDemand(static_cast<int>(sIdx), extraElec, extraAir);
        }
    };
    auto exitTestRobot = [&]() {
        if (!ws.testActive) return;
        shutdownArenaScript();
        stopAllCheatbotAudio();
        motorAudio.destroyAll(audio);
        crowdAudio.destroyAll(audio);
        announcerQueue.clear();
        audio.stopAnnouncer();
        audio.stopAllClips();
        physics.reset();
        debrisBodies.clear();
        particles.clear();
        dmgPopups.clear();
        electricArcs.clear();

        matchType = ws.testSavedMatchType;
        hazardsEnabled = ws.testSavedHazards;
        camMode = ws.testSavedCamMode;
        focus = ws.testSavedFocus;
        yaw = ws.testSavedYaw;
        pitch = ws.testSavedPitch;
        dist = ws.testSavedDist;
        camDistSmooth = dist;
        autoOrbit = ws.testSavedAutoOrbit;
        timeScaleIdx = ws.testSavedTimeScaleIdx;

        loadArenaScene(ws.testSavedArenaPath, assets, shader, arena);
        unloadAllSlots();
        slots.resize(ws.testSavedSlots.size());
        for (size_t i = 0; i < ws.testSavedSlots.size(); ++i) {
            const auto& sr = ws.testSavedSlots[i];
            slots[i].path = sr.path;
            slots[i].mode = sr.mode;
            slots[i].team = sr.team;
            slots[i].setInputSource(sr.inputSource);
            slots[i].spawn = sr.spawn;
            if (sr.loaded && !sr.path.empty()) loadSlot(static_cast<int>(i));
        }
        buildArenaNavAndSpawns();
        computeOverview();
        ws.testSavedSlots.clear();
        ws.testActive = false;
        ws.testDraggingCam = false;
    };
    exitTestRobotFn = exitTestRobot;

    int frame = 0;
    std::vector<Vector3> camPtsScratch;
    std::vector<TransRenderItem> transScratch;
    std::vector<OpaqueDrawCmd> opaqueQueue;
    double benchElapsed = 0.0, benchMinMs = 1e9, benchMaxMs = 0.0;
    int benchFrames = 0;
    std::uint64_t benchDrawCallsSum = 0, benchCulledBotsSum = 0;
    std::chrono::steady_clock::time_point benchHudT0{};
    bool benchHudStarted = false;
    while (!quit && !WindowShouldClose()) {
        const auto frameWallT0 = benchProf.enabled ? std::chrono::steady_clock::now() : std::chrono::steady_clock::time_point{};
        if (benchProf.enabled) benchProf.resetCur();
        benchHudStarted = false;
        float dt = GetFrameTime();
        const Vector2 mouse = GetMousePosition();
        sampleAllGamepads();
        const float sw = static_cast<float>(GetScreenWidth());
        const float sh = static_cast<float>(GetScreenHeight());
        const float wheel = GetMouseWheelMove();
        camToastT = std::max(0.f, camToastT - dt);
        const bool inTestRobot = (screen == Scr::Workshop && ws.tab == WorkshopState::Tab::TestRobot && ws.testActive);
        const bool liveArenaSim = (screen == Scr::Match || inTestRobot);
        const Rectangle testVpRect{18.f, 114.f, sw - 36.f, std::max(320.f, sh - 186.f)};
        std::vector<int> humanSlots;
        int primaryHumanSlot = -1;
        int aliveHumanCount = 0;
        if (!autoDrive && !headless) {
            for (size_t k = 0; k < slots.size(); ++k) {
                if (slots[k].loaded && ra2::input::isHumanSource(slots[k].inputSource)) {
                    humanSlots.push_back(static_cast<int>(k));
                    const bool alive = (k >= sim.size() || !sim[k].eliminated);
                    if (alive) {
                        if (primaryHumanSlot < 0) primaryHumanSlot = static_cast<int>(k);
                        ++aliveHumanCount;
                    }
                }
            }
        }
        if (primaryHumanSlot < 0 && !humanSlots.empty()) primaryHumanSlot = humanSlots[0];
        const bool playerControlled = !humanSlots.empty();
        const bool playerActive = (aliveHumanCount > 0);
        const bool overRumbleInspect = (screen == Scr::Match && rumbleInspectSlot >= 0 &&
                                        rumbleInspectRect.width > 0.f &&
                                        CheckCollisionPointRec(mouse, rumbleInspectRect));
        const bool overSpeedBtn = (screen == Scr::Match && hudMode >= 1 &&
                                   matchSpeedBtnRect.width > 0.f &&
                                   CheckCollisionPointRec(mouse, matchSpeedBtnRect));
        const bool overMatchHudBtn = overRumbleInspect || overSpeedBtn;
        if (screen == Scr::Match && !showControls && !showPauseMenu && !showOptions) {
            if (camMode == CamMode::Orbit) {
                dist = std::clamp(dist - wheel * (focus < 0 ? 0.75f : 0.25f), 0.8f, 60.f);
                if (IsMouseButtonDown(MOUSE_BUTTON_LEFT) && !overMatchHudBtn) {
                    Vector2 d = GetMouseDelta();
                    yaw -= d.x * 0.4f; pitch = std::clamp(pitch + d.y * 0.4f, -10.f, 89.f);
                    autoOrbit = false;
                }
            } else if (camMode == CamMode::Driver) {
                if (std::abs(wheel) > 1e-6f) {
                    driverCam.userZoomScale = std::clamp(driverCam.userZoomScale - wheel * 0.08f, 0.65f, 2.2f);
                }
                if (IsMouseButtonDown(MOUSE_BUTTON_LEFT) && !overMatchHudBtn) {
                    Vector2 d = GetMouseDelta();
                    driverCam.applyOrbitDrag(d.x, d.y);
                }
            } else if (camMode == CamMode::Helicopter) {
                if (std::abs(wheel) > 1e-6f) {
                    helicopterCam.altitudeScale = std::clamp(helicopterCam.altitudeScale - wheel * 0.08f, 0.55f, 1.8f);
                }
            }
        } else if (inTestRobot && !showOptions && !gUiInputBlocked) {
            camMode = CamMode::Orbit;
            focus = 0;
            const Rectangle obsExcludeRect{testVpRect.x + 8.f, testVpRect.y + 8.f, 116.f, 252.f};
            const bool overTestVp = CheckCollisionPointRec(mouse, testVpRect);
            const bool overObsPanel = CheckCollisionPointRec(mouse, obsExcludeRect);
            if (overTestVp && std::abs(wheel) > 1e-6f) {
                dist = std::clamp(dist - wheel * 0.35f, 1.2f, 22.f);
            }
            if (IsMouseButtonPressed(MOUSE_BUTTON_RIGHT) && overTestVp) ws.testDraggingCam = true;
            if (IsMouseButtonPressed(MOUSE_BUTTON_LEFT) && overTestVp && !overObsPanel) ws.testDraggingCam = true;
            if (!IsMouseButtonDown(MOUSE_BUTTON_RIGHT) && !IsMouseButtonDown(MOUSE_BUTTON_LEFT)) ws.testDraggingCam = false;
            if (ws.testDraggingCam) {
                const Vector2 d = GetMouseDelta();
                yaw -= d.x * 0.4f;
                pitch = std::clamp(pitch + d.y * 0.4f, -10.f, 89.f);
                autoOrbit = false;
            }
            if (IsKeyPressed(KEY_F2)) {
                dist = playerOrbitDist(0);
                camDistSmooth = dist;
                autoOrbit = false;
            }
        } else {
            ws.testDraggingCam = false;
        }
        auto isPlayerBoundKey = [&](int rk) -> bool {
            if (!playerControlled || rk == KEY_NULL) return false;
            for (int hs : humanSlots) {
                if (slots[hs].inputSource != ra2::input::InputSource::Keyboard) continue;
                for (const BotControl& ctl : slots[hs].bot.controls) {
                    for (int sc : ctl.keys) {
                        if (diToRaylib(sc) == rk) return true;
                    }
                }
            }
            return false;
        };
        auto debugKeyPressed = [&](int rk) -> bool {
            return IsKeyPressed(rk) && (hudMode >= 1 || !isPlayerBoundKey(rk));
        };
        if (showOptions) {
            if (IsKeyPressed(KEY_ESCAPE)) cancelOptions();
        } else if (screen == Scr::Match) {
            bool gpStartPressed = false;
            bool gpBackPressed = false;
            bool gpBPressed = false;
            for (int hs : humanSlots) {
                const int gi = ra2::input::gamepadIndex(slots[hs].inputSource);
                if (gi < 0 || gi >= 4 || !gpConnected[gi]) continue;
                if (curGamepads[gi].btnStart && !prevGamepads[gi].btnStart) gpStartPressed = true;
                if (curGamepads[gi].btnBack && !prevGamepads[gi].btnBack) gpBackPressed = true;
                if (curGamepads[gi].btnB && !prevGamepads[gi].btnB) gpBPressed = true;
            }
            const bool matchModalOpen = (showControls || showPauseMenu);
            if (!playerControlled || matchOver) showControls = false;
            if ((IsKeyPressed(KEY_F1) || gpBackPressed) && playerControlled && !matchOver && !showPauseMenu)
                showControls = !showControls;
            if (showControls && gpBPressed) showControls = false;
            if (!matchModalOpen) {
                if (IsKeyPressed(KEY_H)) hudMode = (hudMode + 1) % 3;
                if (debugKeyPressed(KEY_M)) showMeshes = !showMeshes;
                if (IsKeyPressed(KEY_F8) && camMode == CamMode::Orbit) {
                    autoOrbit = !autoOrbit;
                    showCamToast(autoOrbit ? "Auto-Rotate: ON" : "Auto-Rotate: OFF");
                }
                if (debugKeyPressed(KEY_C)) showChassis = !showChassis;
                if (debugKeyPressed(KEY_P)) {
                    if (physics) {
                        shutdownArenaScript();
                        motorAudio.destroyAll(audio);
                        crowdAudio.destroyAll(audio);
                        announcerQueue.clear();
                        audio.stopAnnouncer();
                        audio.stopClip("sounds\\match_countdown.wav");
                        audio.stopClip("sounds\\match_countdown_high.wav");
                        matchPhase = MatchPhase::Fighting;
                        physics.reset();
                    } else if (matchType == MatchType::Annihilator) {
            startAnnihilatorTournament();
        } else startDrop();
                }
                if (debugKeyPressed(KEY_MINUS) || debugKeyPressed(KEY_KP_SUBTRACT) || debugKeyPressed(KEY_LEFT_BRACKET))
                    timeScaleIdx = std::max(0, timeScaleIdx - 1);
                if (debugKeyPressed(KEY_EQUAL) || debugKeyPressed(KEY_KP_ADD) || debugKeyPressed(KEY_RIGHT_BRACKET))
                    timeScaleIdx = std::min(5, timeScaleIdx + 1);
                if (debugKeyPressed(KEY_BACKSPACE) || debugKeyPressed(KEY_BACKSLASH))
                    timeScaleIdx = 2;
                if (IsKeyPressed(KEY_F9)) {
                    splitMode = ra2::split::cycleSplitScreenMode(splitMode, 1);
                    ra2Cfg.splitScreen = ra2::split::splitScreenModeConfigName(splitMode);
                    if (humanSlots.size() >= 2) {
                        showCamToast(TextFormat("Split-Screen: %s", ra2::split::splitScreenModeLabel(splitMode)));
                    } else {
                        showCamToast(TextFormat("Split-Screen: %s (needs 2+ players)", ra2::split::splitScreenModeLabel(splitMode)));
                    }
                }
                const bool splitMatchNow = (splitMode != ra2::split::SplitScreenMode::Off &&
                                            humanSlots.size() >= 2 &&
                                            matchPhase != MatchPhase::Intro &&
                                            shot.empty() && !overviewShot && benchSecs <= 0.f);
                if (IsKeyPressed(KEY_F2)) {
                    if (splitMatchNow) {
                        splitCamStyle = ra2::split::SplitCamStyle::Orbit;
                        showCamToast("Split-Screen Camera: Orbit");
                    } else if (aliveHumanCount == 1 && primaryHumanSlot >= 0) {
                        applyFocus(primaryHumanSlot);
                        dist = playerOrbitDist(primaryHumanSlot);
                        camDistSmooth = dist;
                        showCamToast("Orbit Camera (Player)");
                    } else {
                        applyFocus(-2);
                        showCamToast(aliveHumanCount >= 2 ? "Orbit Camera (All Players)" : "Orbit Camera (All Competitors)");
                    }
                }
                if (IsKeyPressed(KEY_F3) && !arena.staticCams.empty()) {
                    if (camMode != CamMode::Static) { camMode = CamMode::Static; staticCamIdx = 0; }
                    else staticCamIdx = (staticCamIdx + 1) % static_cast<int>(arena.staticCams.size());
                    autoOrbit = false;
                    showCamToast(TextFormat("Static Camera (%d/%zu)", staticCamIdx + 1, arena.staticCams.size()));
                }
                if (IsKeyPressed(KEY_F4) && !arena.watchCams.empty()) {
                    if (camMode != CamMode::Watch) { camMode = CamMode::Watch; watchCamIdx = 0; }
                    else watchCamIdx = (watchCamIdx + 1) % static_cast<int>(arena.watchCams.size());
                    watchInit = false;
                    autoOrbit = false;
                    showCamToast(TextFormat("Watch Camera (%d/%zu)", watchCamIdx + 1, arena.watchCams.size()));
                }
                if (IsKeyPressed(KEY_F5)) {
                    if (splitMatchNow) {
                        splitCamStyle = ra2::split::SplitCamStyle::Driver;
                        for (int v = 0; v < 4; ++v) splitDriverCams[v].resetView();
                        showCamToast("Split-Screen Camera: Driver");
                    } else if (camMode != CamMode::Driver) {
                        const int initSlot = (focus >= 0 && focus < static_cast<int>(slots.size()) && slots[focus].loaded)
                                                 ? focus
                                                 : (playerActive && primaryHumanSlot >= 0 ? primaryHumanSlot : -1);
                        camMode = CamMode::Driver;
                        driverCam.resetView();
                        driverCam.setTarget(initSlot);
                        autoOrbit = false;
                        showCamToast("Driver Camera");
                    } else {
                        driverCam.resetView();
                        driverCam.initialized = false;
                        showCamToast("Driver Camera (Reset)");
                    }
                }
                if (IsKeyPressed(KEY_F6)) {
                    if (camMode != CamMode::Cinematic) {
                        camMode = CamMode::Cinematic;
                        autoOrbit = false;
                        if (cinematicCam.hasShot) cinematicCam.requestManualCut();
                    } else {
                        cinematicCam.requestManualCut();
                    }
                    showCamToast("Cinematic Camera");
                }
                if (IsKeyPressed(KEY_F7)) {
                    if (camMode != CamMode::Helicopter) {
                        camMode = CamMode::Helicopter;
                        autoOrbit = false;
                        helicopterCam.reset();
                        showCamToast("Helicopter Camera");
                    } else {
                        helicopterCam.nextPass();
                        showCamToast("Helicopter Camera (New Focus)");
                    }
                }
                if (IsKeyPressed(KEY_F10)) {
                    camMode = CamMode::Free;
                    autoOrbit = false;
                    freeMouselook = true;
                    freeCam.initFromPose({lastCamPos.x, lastCamPos.y, lastCamPos.z},
                                         {lastCamTarget.x, lastCamTarget.y, lastCamTarget.z});
                    showCamToast("Free Camera: Mouselook ON (LMB: toggle, Wheel: fly)");
                }
                if (debugKeyPressed(KEY_ZERO)) applyFocus(-1);
                const int maxKeySlots = std::min(9, static_cast<int>(slots.size()));
                for (int i = 0; i < maxKeySlots; ++i) {
                    if (debugKeyPressed(KEY_ONE + i) && slots[i].loaded) {
                        if (camMode == CamMode::Driver) { driverCam.setTarget(i); focus = i; }
                        else if (camMode == CamMode::Helicopter) { helicopterCam.setTarget(i); focus = i; }
                        else applyFocus(i);
                    }
                }
                if (debugKeyPressed(KEY_N) && !slots.empty()) {
                    for (size_t step = 1; step <= slots.size(); ++step) {
                        const int cand = (std::max(focus, -1) + static_cast<int>(step)) % static_cast<int>(slots.size());
                        if (slots[cand].loaded) {
                            if (camMode == CamMode::Driver) { driverCam.setTarget(cand); focus = cand; }
                            else if (camMode == CamMode::Helicopter) { helicopterCam.setTarget(cand); focus = cand; }
                            else applyFocus(cand);
                            break;
                        }
                    }
                }
            }
            if (IsKeyPressed(KEY_ESCAPE) || gpStartPressed) {
                if (showControls) showControls = false;
                else showPauseMenu = !showPauseMenu;
            }
        } else {
            autoOrbit = false;
            showControls = false;
            showPauseMenu = false;
            if (screen == Scr::Setup && IsKeyPressed(KEY_ESCAPE)) {
                if (pick != PickMode::None) {
                    if (!botSearchQuery.empty()) {
                        botSearchQuery.clear();
                        botScroll = 0.f;
                    } else {
                        closeBotPicker();
                    }
                } else if (setupTab == SetupTab::Arena && !arenaSearchQuery.empty()) {
                    arenaSearchQuery.clear();
                    arenaScroll = 0.f;
                } else if (setupTab == SetupTab::Arena && activeTextInputId == kArenaSearchInputId) {
                    activeTextInputId = -1;
                } else {
                    if (activeTextInputId == kArenaSearchInputId) activeTextInputId = -1;
                    beginMenuTransition([&]() { screen = Scr::Main; });
                }
            } else if (screen == Scr::TeamSelect && IsKeyPressed(KEY_ESCAPE)) {
                if (teamModal != TeamModalMode::None) { teamModal = TeamModalMode::None; activeTextInputId = -1; }
                else beginMenuTransition([&]() { screen = Scr::Main; });
            } else if (screen == Scr::TeamHQ && IsKeyPressed(KEY_ESCAPE)) {
                if (teamModal != TeamModalMode::None) { teamModal = TeamModalMode::None; activeTextInputId = -1; }
                else beginMenuTransition([&]() { screen = Scr::TeamSelect; });
            } else if (screen == Scr::Workshop && IsKeyPressed(KEY_ESCAPE)) {
                if (!showOptions) {
                    if (ws.confirmClearCompsModal) {
                        ws.confirmClearCompsModal = false;
                    } else if (ws.confirmAutoWireModal) {
                        ws.confirmAutoWireModal = false;
                    } else if (ws.paintExportModalOpen) {
                        ws.paintExportModalOpen = false;
                        if (activeTextInputId == 75) activeTextInputId = -1;
                    } else if (ws.paintImportModalOpen) {
                        ws.paintImportModalOpen = false;
                    } else if (ws.wireConnModalOpen) {
                        if (ws.wireConnDropOpen >= 0) ws.wireConnDropOpen = -1;
                        else ws.wireConnModalOpen = false;
                    } else if (ws.wireCtrlModalOpen) {
                        if (ws.wireCtrlCaptureSlot >= 0) {
                            ws.wireCtrlCaptureSlot = -1;
                        } else {
                            ws.wireCtrlModalOpen = false;
                            activeTextInputId = -1;
                        }
                    } else if (ws.tab == WorkshopState::Tab::PaintShop && ws.paintEffectDropOpen) {
                        ws.paintEffectDropOpen = false;
                    } else if (ws.tab == WorkshopState::Tab::Components && ws.gizmoActiveAxis != WorkshopState::GizmoAxis::None) {
                        ws.gizmoActiveAxis = WorkshopState::GizmoAxis::None;
                        ws.gizmoPreview = {};
                        ws.compEditSyncedIdx = -1;
                    } else if (ws.tab == WorkshopState::Tab::Components &&
                               activeTextInputId >= 76 && activeTextInputId <= 79) {
                        activeTextInputId = -1;
                        ws.compEditSyncedIdx = -1;
                    } else if (ws.tab == WorkshopState::Tab::Components && ws.compStyleDropdownOpen) {
                        ws.compStyleDropdownOpen = false;
                        ws.compStyleScrollDrag = false;
                        ws.compStripDragging = false;
                    } else if (ws.tab == WorkshopState::Tab::Components && ws.placingActive) {
                        ws.placingActive = false;
                        ws.placeHasCandidate = false;
                    } else if (ws.tab == WorkshopState::Tab::Chassis &&
                               (ws.chassisSub == WorkshopState::ChassisSub::Structure1 ||
                                ws.chassisSub == WorkshopState::ChassisSub::Structure2) &&
                               (activeTextInputId == 73 || activeTextInputId == 74)) {
                        activeTextInputId = -1;
                        ws.sdCoordError.clear();
                        const auto& poly = (ws.chassisSub == WorkshopState::ChassisSub::Structure2) ? ws.sdTop : ws.sdBottom;
                        if (ws.sdSelVert >= 0 && ws.sdSelVert < static_cast<int>(poly.size())) {
                            ws.sdEditX = TextFormat("%.0f", poly[ws.sdSelVert].x);
                            ws.sdEditZ = TextFormat("%.0f", poly[ws.sdSelVert].y);
                        } else {
                            ws.sdEditX.clear();
                            ws.sdEditZ.clear();
                        }
                    } else if (ws.tab == WorkshopState::Tab::Chassis && ws.chassisSub != WorkshopState::ChassisSub::Main) {
                        ws.chassisSub = WorkshopState::ChassisSub::Main;
                    } else {
                        beginMenuTransition([&]() {
                            if (ws.testActive) exitTestRobot();
                            activeTextInputId = -1;
                            saveWorkshopOverviewIfDirty();
                            refreshHqSlotViews();
                            screen = Scr::TeamHQ;
                        });
                    }
                }
            }
        }
        const bool matchPaused = (showControls || showPauseMenu || showOptions);
        applyFramePacing(ra2Cfg.vsync, !liveArenaSim || matchPaused || (!headless && !IsWindowFocused()));
        const bool freeCamActive = (screen == Scr::Match && camMode == CamMode::Free &&
                                    !matchPaused && !matchOver && IsWindowFocused());
        bool freeCamToggledThisFrame = false;
        const bool freeCamHudClick = (!freeMouselook && overMatchHudBtn);
        if (freeCamActive && matchPhase != MatchPhase::Intro && !freeCamHudClick &&
            IsMouseButtonPressed(MOUSE_BUTTON_LEFT)) {
            freeMouselook = !freeMouselook;
            freeCamToggledThisFrame = true;
            showCamToast(freeMouselook ? "Free Camera: Mouselook ON" : "Free Camera: Mouselook OFF");
        }
        const bool wantFreeCursorLock = freeCamActive && freeMouselook;
        syncFreeCursor(wantFreeCursorLock);
        if (freeCamActive) {
            Vector2 md{0.f, 0.f};
            if (wantFreeCursorLock) {
                if (freeCursorSkipFrames > 0) --freeCursorSkipFrames;
                else md = GetMouseDelta();
            }
            const bool fastFly = IsKeyDown(KEY_LEFT_SHIFT) || IsKeyDown(KEY_RIGHT_SHIFT);
            freeCam.applyInput(md.x, md.y, wheel, fastFly);
        }
        const bool winnerOrbit = (screen == Scr::Match && matchOver && focus == -2 && winnerSlot >= 0);
        if ((autoOrbit || winnerOrbit) && !matchPaused) yaw += dt * 25.f;

        if (physics && !liveArenaSim && !dropShot) {
            shutdownArenaScript();
            stopAllCheatbotAudio();
            motorAudio.destroyAll(audio);
            crowdAudio.destroyAll(audio);
            announcerQueue.clear();
            audio.stopAnnouncer();
            beginAnnounceDelay = -1.f;
            matchPhase = MatchPhase::Fighting;
            rumbleInspectSlot = -1;
            rumbleInspectRect = {0.f, 0.f, 0.f, 0.f};
            matchSpeedBtnRect = {0.f, 0.f, 0.f, 0.f};
            physics.reset();
        }
        if (physics && !matchPaused) {
            setCrashStage("match_tick");
            const float simDt = std::min(dt, 0.1f) * kTimeScales[timeScaleIdx];
            if (screen == Scr::Match && matchPhase == MatchPhase::Intro) {
                const float uiDt = std::min(dt, 0.1f);
                introTimer += uiDt;
                yaw += uiDt * 16.f;
                for (size_t k = 0; k < sim.size(); ++k) {
                    if (!sim[k].drives.empty()) applyDrive(static_cast<int>(k), kZeroSignals);
                }
                physics->advance(simDt);
                const float rem = introDuration - introTimer;
                if (!musicPreviewActive && audio.isEnabled() && rem < 0.8f && audio.isMusicPlaying()) {
                    const float u = std::clamp(rem / 0.8f, 0.f, 1.f);
                    audio.setMusicVolume(0.45f * (u * u));
                }
                const bool skipIntro = (introTimer > 0.25f) &&
                                       (IsKeyPressed(KEY_SPACE) || IsKeyPressed(KEY_ENTER) ||
                                        (!gUiInputBlocked && IsMouseButtonPressed(MOUSE_BUTTON_LEFT)));
                const bool voiceDone = (introTimer >= 3.2f && !announcerQueue.isBusy() && !audio.isAnnouncerPlaying());
                if (skipIntro || introTimer >= introDuration || voiceDone) {
                    beginMatchCountdown(true);
                }
            } else if (screen == Scr::Match && matchPhase == MatchPhase::Countdown) {
                const float uiDt = std::min(dt, 0.1f);
                for (size_t k = 0; k < sim.size(); ++k) {
                    if (!sim[k].drives.empty()) applyDrive(static_cast<int>(k), kZeroSignals);
                }
                physics->advance(simDt);
                countdownRem -= uiDt;
                const int sec = static_cast<int>(std::ceil(countdownRem));
                if (sec >= 1 && sec <= 3 && sec != countdownLastSec) {
                    countdownLastSec = sec;
                    if (audio.isEnabled()) {
                        const char* cdClip = "sounds\\match_countdown.wav";
                        if (ra2::audio::isLongSingleCountdownClip(audio.clipDurationSec(cdClip)))
                            audio.play2DNoOverlap(cdClip, 0.78f, 1.0f);
                        else
                            audio.play2D(cdClip, 0.78f, 1.0f);
                    }
                }
                if (countdownRem <= 0.f) {
                    matchPhase = MatchPhase::Fighting;
                    countdownRem = 0.f;
                    beginAnnounceDelay = 1.0f;
                    if (arenaScript.isLoaded()) arenaScript.activate(true);
                    if (audio.isEnabled()) {
                        audio.play2D("sounds\\match_countdown_high.wav", 0.88f, 1.0f);
                    }
                }
            } else {
                if (beginAnnounceDelay >= 0.f) {
                    if (screen != Scr::Match || matchOver) {
                        beginAnnounceDelay = -1.f;
                    } else {
                        beginAnnounceDelay -= std::min(dt, 0.1f);
                        if (beginAnnounceDelay <= 0.f) {
                            beginAnnounceDelay = -1.f;
                            if (audio.isEnabled()) {
                                announcerQueue.enqueue(pickAudioVariant(ra2::audio::beginLines()),
                                                       ra2::audio::AnnouncerPriority::High, 0.92f, 4.0f, true);
                            }
                        }
                    }
                }
                stepDtAcc += simDt;
                const bool doSimStep = physics->willStep(simDt);
                if (liveArenaSim && screen == Scr::Match) {
                    for (size_t k = 0; k < sim.size(); ++k) {
                        if (sim[k].eliminated) sim[k].elimAge += dt;
                    }
                }
                if (!headless && liveArenaSim) {
                    for (size_t k = 0; k < slots.size() && k < sim.size(); ++k) {
                        if (!slots[k].loaded || sim[k].eliminated || (matchOver && static_cast<int>(k) != winnerSlot)) continue;
                        if (inTestRobot && k == 0) {
                            pollPlayerSwitchInputs(0, true);
                        } else if (!autoDrive && ra2::input::isHumanSource(slots[k].inputSource)) {
                            pollPlayerSwitchInputs(static_cast<int>(k), false);
                        }
                    }
                }
                if (doSimStep && liveArenaSim) {
                    if (inTestRobot) {
                        stepAiBatch(stepDtAcc, true);
                    } else if (autoDrive) {
                        for (size_t k = 0; k < sim.size(); ++k) {
                            if (sim[k].drives.empty()) continue;
                            if (sim[k].eliminated || (matchOver && static_cast<int>(k) != winnerSlot)) {
                                applyDrive(static_cast<int>(k), kZeroSignals);
                            } else {
                                applyDrive(static_cast<int>(k), autoSignals(static_cast<int>(k)));
                            }
                        }
                    } else {
                        stepAiBatch(stepDtAcc, true);
                    }
                }
                const auto tPhys0 = benchProf.enabled ? std::chrono::steady_clock::now() : std::chrono::steady_clock::time_point{};
                const int maxPhysSteps = (!headless) ? 6 : 16;
                const int physStepsRan = physics->advance(simDt, maxPhysSteps);
                const auto tCfx0 = benchProf.enabled ? std::chrono::steady_clock::now() : std::chrono::steady_clock::time_point{};
                if (benchProf.enabled) {
                    benchProf.curPhysMs += benchDeltaMs(tPhys0, tCfx0);
                    benchProf.curPhysSteps += physStepsRan;
                }
                if (doSimStep) {
                    processCombatImpacts();
                    if (liveArenaSim && matchPhase == MatchPhase::Fighting) {
                        stepCheatbotActuators(stepDtAcc, true, matchPaused, kTimeScales[timeScaleIdx]);
                    }
                }
                if (!headless) {
                    if (!slots.empty()) {
                        constexpr int kMaxDeformUploadsPerFrame = 8;
                        int defUploaded = 0;
                        const size_t nSl = slots.size();
                        for (size_t off = 0; off < nSl && defUploaded < kMaxDeformUploadsPerFrame; ++off) {
                            const size_t idx = (deformFlushCursor + off) % nSl;
                            if (slots[idx].loaded && slots[idx].chassisDeform.dirty) {
                                flushChassisMesh(slots[idx]);
                                ++defUploaded;
                                deformFlushCursor = (idx + 1) % nSl;
                            }
                        }
                        constexpr int kMaxDecalUploadsPerFrame = 10;
                        int uploaded = 0;
                        for (size_t off = 0; off < nSl && uploaded < kMaxDecalUploadsPerFrame; ++off) {
                            const size_t idx = (decalFlushCursor + off) % nSl;
                            if (slots[idx].loaded && slots[idx].chassisDecals.dirty) {
                                flushChassisDecalTex(slots[idx]);
                                ++uploaded;
                                decalFlushCursor = (idx + 1) % nSl;
                            }
                        }
                    }
                    particles.step(simDt, arena.hasFloorY ? arena.floorY : -1e9f);
                    dmgPopups.step(simDt);
                    electricArcs.step(simDt);
                    if (!headless && ra2Cfg.graphicEffects && arenaScript.isLoaded()) {
                        const auto& emitters = arenaScript.emitters();
                        if (!emitters.empty()) {
                            arenaEmitterAcc = std::min(arenaEmitterAcc + simDt, 0.12f);
                            while (arenaEmitterAcc >= 0.018f) {
                                arenaEmitterAcc -= 0.018f;
                                for (const auto& em : emitters) {
                                    if (!em.emitting) continue;
                                    const auto pos = ra2::script::ra2PointToPhys(em.pos);
                                    const auto vel = ra2::script::ra2PointToPhys(em.vel);
                                    particles.emitFlameJet(pos.x, pos.y, pos.z, vel.x, vel.y, vel.z,
                                                           std::fabs(em.variance.x), std::fabs(em.variance.y), std::fabs(em.variance.z));
                                }
                            }
                        } else {
                            arenaEmitterAcc = 0.f;
                        }
                    }
                    smokeEmitAcc = std::min(smokeEmitAcc + simDt, 0.25f);
                    while (smokeEmitAcc >= 0.125f) {
                        smokeEmitAcc -= 0.125f;
                        ++smokeTickIdx;
                        if (!ra2Cfg.graphicEffects) continue;
                        for (size_t k = 0; k < sim.size(); ++k) {
                            if (k >= slots.size() || !slots[k].loaded || !sim[k].visible ||
                                sim[k].dropBody == ra2::sim::kInvalidBody)
                                continue;
                            const auto cp = physics->position(sim[k].dropBody);
                            if (cp.y <= arena.deathY + 0.1f) continue;
                            const auto lv = physics->linearVelocity(sim[k].dropBody);
                            if (sim[k].combat.destroyed && sim[k].elimAge < 25.f && ((smokeTickIdx + k) & 1u) == 0u) {
                                particles.emitSmokePuff(cp.x, cp.y, cp.z, lv.x, lv.y, lv.z, true);
                            }
                            for (size_t ci = 0; ci < sim[k].combat.comps.size(); ++ci) {
                                const auto& cc = sim[k].combat.comps[ci];
                                if (cc.smoking && cc.detachState == 0) {
                                    const Vec3 wp = compWorldPos(static_cast<int>(k), static_cast<int>(ci));
                                    particles.emitSmokePuff(wp.x, wp.y, wp.z, lv.x, lv.y, lv.z, false);
                                }
                            }
                        }
                    }
                }
                if (doSimStep) {
                    logBurstTransitions();
                    logPistonTransitions();
                    pollWeaponFireAudio();
                }
                const auto tRules0 = benchProf.enabled ? std::chrono::steady_clock::now() : std::chrono::steady_clock::time_point{};
                if (benchProf.enabled) benchProf.curCombatFxMs += benchDeltaMs(tCfx0, tRules0);
                if (doSimStep) {
                    pollZones();
                    if (screen == Scr::Match && matchPhase == MatchPhase::Fighting && arenaScript.isLoaded()) {
                        arenaScript.step(stepDtAcc);
                        drainScriptEffects();
                        if (!matchOver && physics) {
                            const auto& emitters = arenaScript.emitters();
                            if (!emitters.empty()) {
                                flameDmgAcc = std::min(flameDmgAcc + stepDtAcc, 0.5f);
                                while (flameDmgAcc >= 0.25f) {
                                    flameDmgAcc -= 0.25f;
                                    for (const auto& em : emitters) {
                                        if (!em.emitting) continue;
                                        const auto pos = ra2::script::ra2PointToPhys(em.pos);
                                        const auto vel = ra2::script::ra2PointToPhys(em.vel);
                                        const ra2::sim::V3 tip{pos.x + vel.x, pos.y + vel.y, pos.z + vel.z};
                                        const auto hit = physics->raycastBots(pos, tip, /*ignoreStatic*/ true);
                                        if (hit.botSlot < 0 || hit.botSlot >= static_cast<int>(sim.size())) continue;
                                        auto& st = sim[hit.botSlot];
                                        if (st.combat.comps.empty()) continue;
                                        const bool wasElim = st.eliminated;
                                        // Apply flame damage directly to chassis (index 0) so internal components
                                        // receive spill damage just like Electric Arena, with allowFracture=false.
                                        const auto res = ra2::combat::applyDamageToBot(
                                            st.combat, 0, 25.f, {hit.point.x, hit.point.y, hit.point.z},
                                            [&](int cidx) { return compWorldPos(hit.botSlot, cidx); },
                                            /*allowFracture*/ false);
                                        if (res.appliedDmg > 0.f) {
                                            syncBotCombatDegradation(hit.botSlot);
                                            if (!headless && !wasElim && ra2Cfg.statusMessages) {
                                                dmgPopups.addHit(hit.botSlot, hit.point.x, hit.point.y, hit.point.z,
                                                                 res.appliedDmg, res.critTriggered, false, true);
                                            }
                                            if (!wasElim && res.destroyedNow) {
                                                markBotEliminated(static_cast<size_t>(hit.botSlot), ElimReason::Destroyed);
                                            }
                                        }
                                    }
                                }
                            } else {
                                flameDmgAcc = 0.f;
                            }
                        }
                    }
                    if (inTestRobot) {
                        matchElapsed += stepDtAcc;
                    }
                    if (screen == Scr::Match && !matchOver) {
                        stepMatchRules(stepDtAcc);
                        if (matchOver && !matchEndAnnounced && !headless && audio.isEnabled()) {
                            matchEndAnnounced = true;
                            announcerQueue.enqueue(pickAudioVariant(ra2::audio::endLines()),
                                                   ra2::audio::AnnouncerPriority::Critical, 0.92f, 5.0f, true);
                        }
                    }
                    stepDtAcc = 0.f;
                }
                if (inTestRobot && !sim.empty()) sim[0].combat.stepHudBlinks(simDt, sim[0].eliminated);
                if (benchProf.enabled) benchProf.curRulesMs += benchDeltaMs(tRules0, std::chrono::steady_clock::now());
            }
        }
        if (screen == Scr::Match && matchType == MatchType::Annihilator && annih.active &&
            annih.roundOver && !annih.tournamentOver && !showPauseMenu && !showOptions) {
            annih.nextRoundCountdown -= std::min(dt, 0.1f);
            if (annih.nextRoundCountdown <= 0.f) {
                advanceAnnihilatorRound();
            }
        }
        const auto tPose0 = benchProf.enabled ? std::chrono::steady_clock::now() : std::chrono::steady_clock::time_point{};
        auto fillCamBotsScratch = [&]() {
            camBotsScratch.resize(slots.size());
            for (size_t k = 0; k < slots.size(); ++k) {
                ra2::cam::BotKinematics& bk = camBotsScratch[k];
                bk = {};
                bk.slot = static_cast<int>(k);
                bk.loaded = slots[k].loaded;
                bk.boundRadius = std::max(0.5f, slots[k].boundRadius);
                bk.nfx = -std::sin(slots[k].yaw);
                bk.nfz = -std::cos(slots[k].yaw);
                bk.pos = {slots[k].target.x, slots[k].target.y, slots[k].target.z};
                if (k < sim.size()) {
                    bk.eliminated = sim[k].eliminated;
                    bk.immobile = (sim[k].immobileT > kImmobileGrace);
                    if (sim[k].nfx != 0.f || sim[k].nfz != 0.f) {
                        bk.nfx = sim[k].nfx;
                        bk.nfz = sim[k].nfz;
                    }
                    if (physics && sim[k].dropBody != ra2::sim::kInvalidBody) {
                        const auto p = physics->position(sim[k].dropBody);
                        const auto q = physics->orientation(sim[k].dropBody);
                        const auto v = physics->linearVelocity(sim[k].dropBody);
                        bk.pos = {p.x, p.y, p.z};
                        bk.vel = {v.x, v.y, v.z};
                        bk.qx = q.x; bk.qy = q.y; bk.qz = q.z; bk.qw = q.w;
                    }
                }
            }
        };
        auto arenaCamRaycast = [&](ra2::cam::Vec3 origin, ra2::cam::Vec3 dir, float maxDist) -> float {
            if (!liveArenaSim || arena.camTris.empty()) return maxDist;
            const Vector3 o{origin.x, origin.y, origin.z};
            const Vector3 d{dir.x, dir.y, dir.z};
            float hitDist = raycastCamMeshes(arena, o, d, maxDist);
            const Vector3 upAxis = (std::abs(d.y) > 0.95f) ? Vector3{0.f, 0.f, 1.f} : Vector3{0.f, 1.f, 0.f};
            Vector3 right{d.y * upAxis.z - d.z * upAxis.y, d.z * upAxis.x - d.x * upAxis.z, d.x * upAxis.y - d.y * upAxis.x};
            const float rl = std::sqrt(right.x * right.x + right.y * right.y + right.z * right.z);
            if (rl > 1e-5f) { right.x /= rl; right.y /= rl; right.z /= rl; }
            const Vector3 camUp{
                d.y * right.z - d.z * right.y,
                d.z * right.x - d.x * right.z,
                d.x * right.y - d.y * right.x};
            for (const Vector3& off : {
                    Vector3{ 0.18f * right.x,  0.18f * right.y,  0.18f * right.z},
                    Vector3{-0.18f * right.x, -0.18f * right.y, -0.18f * right.z},
                    Vector3{ 0.18f * camUp.x,  0.18f * camUp.y,  0.18f * camUp.z},
                    Vector3{-0.18f * camUp.x, -0.18f * camUp.y, -0.18f * camUp.z}}) {
                hitDist = std::min(hitDist, raycastCamMeshes(arena, {o.x + off.x, o.y + off.y, o.z + off.z}, d, maxDist));
            }
            return hitDist;
        };

        const bool splitActiveEligible = (screen == Scr::Match && !headless &&
                                          splitMode != ra2::split::SplitScreenMode::Off &&
                                          humanSlots.size() >= 2 &&
                                          matchPhase != MatchPhase::Intro &&
                                          shot.empty() && !overviewShot && benchSecs <= 0.f);
        const std::vector<ra2::split::ViewportRect> splitVps = splitActiveEligible
            ? ra2::split::computeSplitViewports(splitMode, static_cast<int>(sw), static_cast<int>(sh), humanSlots)
            : std::vector<ra2::split::ViewportRect>{};
        const bool splitActive = !splitVps.empty();

        Camera3D cam{};
        cam.projection = CAMERA_PERSPECTIVE;
        if (!splitActive && liveArenaSim && camMode == CamMode::Static &&
            staticCamIdx >= 0 && staticCamIdx < static_cast<int>(arena.staticCams.size())) {
            const auto& sc = arena.staticCams[staticCamIdx];
            cam.position = {sc.pos.x, sc.pos.y, sc.pos.z};
            const float cp = std::cos(sc.pitch), sp = std::sin(sc.pitch);
            const float cy = std::cos(sc.yaw), sy = std::sin(sc.yaw);
            const Vector3 fwd{cp * sy, -sp, -cp * cy};
            cam.target = {cam.position.x + fwd.x, cam.position.y + fwd.y, cam.position.z + fwd.z};
            cam.up = {sp * sy, cp, -sp * cy};
            cam.fovy = sc.fovDeg;
        } else if (!splitActive && liveArenaSim && camMode == CamMode::Watch &&
                   watchCamIdx >= 0 && watchCamIdx < static_cast<int>(arena.watchCams.size())) {
            const auto& wc = arena.watchCams[watchCamIdx];
            cam.position = {wc.pos.x, wc.pos.y, wc.pos.z};
            std::vector<Vector3>& pts = camPtsScratch;
            auto collectBots = [&](bool aliveOnly, bool onArenaOnly) {
                pts.clear();
                for (size_t k = 0; k < slots.size(); ++k) {
                    if (!slots[k].loaded) continue;
                    if (aliveOnly && k < sim.size() && sim[k].eliminated) continue;
                    Vector3 p = slots[k].target;
                    if (physics && k < sim.size() && sim[k].dropBody != ra2::sim::kInvalidBody) {
                        const auto c = physics->position(sim[k].dropBody);
                        p = {c.x, c.y, c.z};
                    }
                    if (onArenaOnly && p.y < arena.deathY + 0.5f) continue;
                    p.y = std::max(p.y, arena.deathY + 0.5f);
                    pts.push_back(p);
                }
            };
            collectBots(true, true);
            if (pts.empty()) collectBots(true, false);
            if (pts.empty()) collectBots(false, false);
            Vector3 desiredTarget = overviewTarget;
            if (!pts.empty()) {
                desiredTarget = {0, 0, 0};
                for (const Vector3& pt : pts) {
                    desiredTarget.x += pt.x;
                    desiredTarget.y += pt.y;
                    desiredTarget.z += pt.z;
                }
                desiredTarget.x /= pts.size(); desiredTarget.y /= pts.size(); desiredTarget.z /= pts.size();
            }
            const bool snap = !watchInit || !shot.empty();
            const float ta = snap ? 1.f : (1.f - std::exp(-6.f * dt));
            watchTarget = snap ? desiredTarget : Vector3{
                watchTarget.x + (desiredTarget.x - watchTarget.x) * ta,
                watchTarget.y + (desiredTarget.y - watchTarget.y) * ta,
                watchTarget.z + (desiredTarget.z - watchTarget.z) * ta};
            const float dx = watchTarget.x - cam.position.x;
            const float dy = watchTarget.y - cam.position.y;
            const float dz = watchTarget.z - cam.position.z;
            const float d = std::max(1e-3f, std::sqrt(dx * dx + dy * dy + dz * dz));
            const float tRange = (std::abs(wc.dFar - wc.dNear) > 1e-4f)
                ? std::clamp((d - wc.dNear) / (wc.dFar - wc.dNear), 0.f, 1.f)
                : 0.f;
            const float baseFov = wc.fovNearDeg + (wc.fovFarDeg - wc.fovNearDeg) * tRange;
            const Vector3 dir{dx / d, dy / d, dz / d};
            float maxAng = 0.f;
            for (const Vector3& pt : pts) {
                const float bx = pt.x - cam.position.x;
                const float by = pt.y - cam.position.y;
                const float bz = pt.z - cam.position.z;
                const float bd = std::max(1e-3f, std::sqrt(bx * bx + by * by + bz * bz));
                const float dot = std::clamp((bx * dir.x + by * dir.y + bz * dir.z) / bd, -1.f, 1.f);
                maxAng = std::max(maxAng, std::acos(dot));
            }
            const float wantFov = std::clamp(std::max(baseFov, maxAng * 2.f * RAD2DEG + 12.f), 15.f, 95.f);
            const float fa = snap ? 1.f : (1.f - std::exp(-5.f * dt));
            watchFovSmooth = snap ? wantFov : (watchFovSmooth + (wantFov - watchFovSmooth) * fa);
            cam.target = watchTarget;
            cam.fovy = watchFovSmooth;
            cam.up = (std::abs(dir.y) > 0.995f) ? Vector3{0, 0, -1} : Vector3{0, 1, 0};
            watchInit = true;
        } else if (!splitActive && liveArenaSim && camMode == CamMode::Driver) {
            fillCamBotsScratch();
            const auto pose = driverCam.update(camBotsScratch, playerControlled, focus, matchPaused ? 0.f : dt,
                                               arena.hasFloorY, arena.floorY, arenaCamRaycast);
            cam.position = {pose.pos.x, pose.pos.y, pose.pos.z};
            cam.target = {pose.target.x, pose.target.y, pose.target.z};
            cam.up = {pose.up.x, pose.up.y, pose.up.z};
            cam.fovy = pose.fovy;
        } else if (!splitActive && liveArenaSim && camMode == CamMode::Cinematic) {
            fillCamBotsScratch();
            const float cinDt = matchPaused ? 0.f : (dt * kTimeScales[timeScaleIdx]);
            const auto pose = cinematicCam.update(
                camBotsScratch, matchElapsed, cinDt, arena.hasFloorY, arena.floorY, arena.deathY,
                {overviewTarget.x, overviewTarget.y, overviewTarget.z}, arenaCamRaycast);
            cam.position = {pose.pos.x, pose.pos.y, pose.pos.z};
            cam.target = {pose.target.x, pose.target.y, pose.target.z};
            cam.up = {pose.up.x, pose.up.y, pose.up.z};
            cam.fovy = pose.fovy;
        } else if (!splitActive && liveArenaSim && camMode == CamMode::Helicopter) {
            fillCamBotsScratch();
            const float heliDt = matchPaused ? 0.f : (dt * kTimeScales[timeScaleIdx]);
            const auto pose = helicopterCam.update(
                camBotsScratch, heliDt, arena.hasFloorY, arena.floorY, arena.deathY,
                {overviewTarget.x, overviewTarget.y, overviewTarget.z}, overviewDist, arenaCamRaycast);
            cam.position = {pose.pos.x, pose.pos.y, pose.pos.z};
            cam.target = {pose.target.x, pose.target.y, pose.target.z};
            cam.up = {pose.up.x, pose.up.y, pose.up.z};
            cam.fovy = pose.fovy;
        } else if (!splitActive && liveArenaSim && camMode == CamMode::Free) {
            const auto pose = freeCam.pose();
            cam.position = {pose.pos.x, pose.pos.y, pose.pos.z};
            cam.target = {pose.target.x, pose.target.y, pose.target.z};
            cam.up = {pose.up.x, pose.up.y, pose.up.z};
            cam.fovy = pose.fovy;
        } else {
            const int effFocus = splitActive ? -2 : focus;
            Vector3 target = (effFocus >= 0 && effFocus < static_cast<int>(slots.size()) && slots[effFocus].loaded) ? slots[effFocus].target : overviewTarget;
            if (physics && effFocus >= 0 && effFocus < static_cast<int>(sim.size()) && sim[effFocus].dropBody != ra2::sim::kInvalidBody) {
                const auto c = physics->position(sim[effFocus].dropBody);
                target = {c.x, c.y, c.z};
            }
            bool snapOrbitDist = false;
            if (effFocus == -2) {
                std::vector<Vector3>& pts = camPtsScratch;
                auto collectOrbit = [&](bool inPlayOnly) {
                    pts.clear();
                    for (size_t k = 0; k < slots.size(); ++k) {
                        if (!slots[k].loaded || (k < sim.size() && sim[k].eliminated)) continue;
                        Vector3 p = slots[k].target;
                        if (physics && k < sim.size() && sim[k].dropBody != ra2::sim::kInvalidBody) {
                            const auto c = physics->position(sim[k].dropBody);
                            p = {c.x, c.y, c.z};
                        }
                        if (inPlayOnly && p.y < arena.deathY + 0.5f) continue;
                        p.y = std::max(p.y, arena.deathY + 0.5f);
                        pts.push_back(p);
                    }
                };
                if (matchOver && winnerSlot >= 0 && winnerSlot < static_cast<int>(slots.size()) && slots[winnerSlot].loaded) {
                    Vector3 p = slots[winnerSlot].target;
                    if (physics && winnerSlot < static_cast<int>(sim.size()) && sim[winnerSlot].dropBody != ra2::sim::kInvalidBody) {
                        const auto c = physics->position(sim[winnerSlot].dropBody);
                        p = {c.x, c.y, c.z};
                    }
                    p.y = std::max(p.y, arena.deathY + 0.5f);
                    const float want = std::clamp(slots[winnerSlot].boundRadius * 3.0f, 4.5f, 12.f);
                    const float a = frameInit ? std::min(1.f, dt * 3.5f) : 1.f;
                    if (!frameInit) snapOrbitDist = true;
                    frameTarget = frameInit ? Vector3{frameTarget.x + (p.x - frameTarget.x) * a,
                                                      frameTarget.y + (p.y - frameTarget.y) * a,
                                                      frameTarget.z + (p.z - frameTarget.z) * a} : p;
                    dist += (want - dist) * a;
                    if (snapOrbitDist) camDistSmooth = dist;
                    frameInit = true;
                } else {
                    collectOrbit(true);
                    if (pts.empty()) collectOrbit(false);
                    if (!pts.empty()) {
                        std::vector<ra2::cam::Vec3> orbitPts;
                        orbitPts.reserve(pts.size());
                        for (const Vector3& pt : pts) orbitPts.push_back({pt.x, pt.y, pt.z});
                        const auto fr = ra2::cam::computeOrbitFrame(orbitPts, overviewDist);
                        if (fr.valid) {
                            const Vector3 c{fr.target.x, fr.target.y, fr.target.z};
                            const float a = frameInit ? std::min(1.f, dt * 3.f) : 1.f;
                            if (!frameInit) snapOrbitDist = true;
                            frameTarget = frameInit ? Vector3{frameTarget.x + (c.x - frameTarget.x) * a,
                                                              frameTarget.y + (c.y - frameTarget.y) * a,
                                                              frameTarget.z + (c.z - frameTarget.z) * a} : c;
                            dist += (fr.dist - dist) * a;
                            if (snapOrbitDist) camDistSmooth = dist;
                            frameInit = true;
                        }
                    }
                }
                target = frameTarget;
            } else {
                frameInit = false;
            }
            const float shift = liveArenaSim ? 0.f : dist * 0.3f;
            float yr = yaw * DEG2RAD, pr = pitch * DEG2RAD;
            Vector3 camTarget = {target.x - std::cos(yr) * shift, target.y, target.z + std::sin(yr) * shift};
            const Vector3 rayDir{std::cos(pr) * std::sin(yr), std::sin(pr), std::cos(pr) * std::cos(yr)};
            const bool useSpringArm = liveArenaSim && !arena.camTris.empty() &&
                                      (focus != -2 || arena.hasExplicitCamBlockers || arena.isEnclosedArena);
            if (useSpringArm) {
                const Vector3 camRight{std::cos(yr), 0.f, -std::sin(yr)};
                const Vector3 camUp{
                    rayDir.y * camRight.z - rayDir.z * camRight.y,
                    rayDir.z * camRight.x - rayDir.x * camRight.z,
                    rayDir.x * camRight.y - rayDir.y * camRight.x};
                float rayY = camTarget.y + (focus >= 0 ? 0.15f : (focus == -2 ? 0.35f : 0.f));
                const Vector3 rayOrigin{camTarget.x, rayY, camTarget.z};
                const bool ignoreFlat = (focus == -2);
                float hitDist = raycastCamMeshes(arena, rayOrigin, rayDir, dist, ignoreFlat);
                for (const Vector3& off : {
                        Vector3{ 0.18f * camRight.x,  0.18f * camRight.y,  0.18f * camRight.z},
                        Vector3{-0.18f * camRight.x, -0.18f * camRight.y, -0.18f * camRight.z},
                        Vector3{ 0.18f * camUp.x,     0.18f * camUp.y,     0.18f * camUp.z},
                        Vector3{-0.18f * camUp.x,    -0.18f * camUp.y,    -0.18f * camUp.z}}) {
                    const Vector3 o{rayOrigin.x + off.x, rayOrigin.y + off.y, rayOrigin.z + off.z};
                    hitDist = std::min(hitDist, raycastCamMeshes(arena, o, rayDir, dist, ignoreFlat));
                }
                const float targetDist = (hitDist < dist) ? std::max(0.8f, hitDist - 0.35f) : dist;
                if (!shot.empty() || snapOrbitDist) camDistSmooth = targetDist;
                else {
                    const float rate = (targetDist < camDistSmooth) ? 10.f : 4.5f;
                    camDistSmooth += (targetDist - camDistSmooth) * (1.f - std::exp(-rate * dt));
                }
            } else {
                camDistSmooth = dist;
            }
            cam.target = camTarget;
            cam.position = {camTarget.x + rayDir.x * camDistSmooth, camTarget.y + rayDir.y * camDistSmooth,
                            camTarget.z + rayDir.z * camDistSmooth};
            cam.up = {0, 1, 0};
            cam.fovy = 45;
        }
        lastCamPos = cam.position;
        lastCamTarget = cam.target;

        const float renderAlpha = (!headless && physics) ? physics->interpAlpha() : 1.f;
        auto bodyPose = [&](ra2::sim::BodyId body, float* mf) {
            ra2::sim::V3 p{};
            ra2::sim::Quat4 q{};
            physics->interpolatedPose(body, renderAlpha, p, q);
            const float xx = q.x * q.x, yy = q.y * q.y, zz = q.z * q.z;
            const float t[16] = {1 - 2 * (yy + zz), 2 * (q.x * q.y + q.z * q.w), 2 * (q.x * q.z - q.y * q.w), 0,
                                 2 * (q.x * q.y - q.z * q.w), 1 - 2 * (xx + zz), 2 * (q.y * q.z + q.x * q.w), 0,
                                 2 * (q.x * q.z + q.y * q.w), 2 * (q.y * q.z - q.x * q.w), 1 - 2 * (xx + yy), 0,
                                 p.x, p.y, p.z, 1};
            std::copy(t, t + 16, mf);
        };
        struct Frustum {
            Vector3 pos{}, fwd{}, right{}, up{};
            float tanHalfH = 1.f, tanHalfV = 1.f, invCosH = 1.414f, invCosV = 1.414f;
            bool visible(Vector3 p, float r) const {
                const float dx = p.x - pos.x, dy = p.y - pos.y, dz = p.z - pos.z;
                const float z = dx * fwd.x + dy * fwd.y + dz * fwd.z;
                if (z + r < 0.01f || z - r > 1000.f) return false;
                const float x = dx * right.x + dy * right.y + dz * right.z;
                if (std::abs(x) > z * tanHalfH + r * invCosH) return false;
                const float y = dx * up.x + dy * up.y + dz * up.z;
                if (std::abs(y) > z * tanHalfV + r * invCosV) return false;
                return true;
            }
        } frustum;
        int frameDrawCalls = 0, frameCulledBots = 0;
        auto updateFrustumForCam = [&](const Camera3D& activeCam, float vpAspect) {
            auto norm3 = [](Vector3 v) {
                const float l = std::sqrt(v.x * v.x + v.y * v.y + v.z * v.z);
                return l > 1e-6f ? Vector3{v.x / l, v.y / l, v.z / l} : Vector3{0, 0, -1};
            };
            auto cross3 = [](Vector3 a, Vector3 b) {
                return Vector3{a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x};
            };
            frustum.pos = activeCam.position;
            frustum.fwd = norm3({activeCam.target.x - activeCam.position.x,
                                 activeCam.target.y - activeCam.position.y,
                                 activeCam.target.z - activeCam.position.z});
            frustum.right = norm3(cross3(frustum.fwd, activeCam.up));
            frustum.up = cross3(frustum.right, frustum.fwd);
            frustum.tanHalfV = std::tan(activeCam.fovy * 0.5f * DEG2RAD);
            frustum.tanHalfH = frustum.tanHalfV * vpAspect;
            frustum.invCosV = std::sqrt(1.f + frustum.tanHalfV * frustum.tanHalfV);
            frustum.invCosH = std::sqrt(1.f + frustum.tanHalfH * frustum.tanHalfH);
        };
        if (liveArenaSim) {
            const float aspect = inTestRobot
                ? (testVpRect.width / std::max(1.f, testVpRect.height))
                : (sw / std::max(1.f, sh));
            updateFrustumForCam(cam, aspect);
            if (physics) {
                for (size_t i = 0; i < slots.size() && i < sim.size(); ++i) {
                    auto& st = sim[i];
                    if (!slots[i].loaded || st.dropBody == ra2::sim::kInvalidBody) { st.visible = false; continue; }
                    if (splitActive) {
                        st.visible = true;
                    } else {
                        const auto dp = physics->position(st.dropBody);
                        st.visible = frustum.visible({dp.x, dp.y, dp.z}, slots[i].boundRadius);
                        if (!st.visible) { ++frameCulledBots; continue; }
                    }
                    for (size_t b = 0; b < st.simBodies.size(); ++b) {
                        if (st.simBodies[b] != ra2::sim::kInvalidBody) {
                            bodyPose(st.simBodies[b], st.bodyMatrices[b].data());
                            st.bodyValid[b] = true;
                        } else {
                            st.bodyValid[b] = false;
                        }
                    }
                }
            }
        }
        if (benchProf.enabled) benchProf.curPoseCullMs += benchDeltaMs(tPose0, std::chrono::steady_clock::now());
        int curEv = -1, curLm = -1, curVc = -1, curTwoSided = -1;
        float curAlphaCut = -1.f;
        auto setPartUniforms = [&](const GpuPart& g) {
            const int ev = g.useEnvMap ? 1 : 0;
            const int lm = g.useLightmap ? 1 : 0;
            const int vc = g.useVertexColor ? 1 : 0;
            const int ts = g.twoSided ? 1 : 0;
            const float ac = g.alphaCutout ? 0.45f : 0.01f;
            if (ev != curEv) { SetShaderValue(shader, envLoc, &ev, SHADER_UNIFORM_INT); curEv = ev; }
            if (lm != curLm) { SetShaderValue(shader, lmLoc, &lm, SHADER_UNIFORM_INT); curLm = lm; }
            if (vc != curVc) { SetShaderValue(shader, vcLoc, &vc, SHADER_UNIFORM_INT); curVc = vc; }
            if (ac != curAlphaCut && alphaCutLoc >= 0) {
                SetShaderValue(shader, alphaCutLoc, &ac, SHADER_UNIFORM_FLOAT);
                curAlphaCut = ac;
            }
            if (ts != curTwoSided) {
                if (ts) rlDisableBackfaceCulling();
                else { rlEnableBackfaceCulling(); rlSetCullFace(RL_CULL_FACE_BACK); }
                curTwoSided = ts;
            }
        };
        auto drawModelWithSteerRoll = [&](const GpuPart& g, int gi, int slotIdx, Color tint) {
            if (slotIdx >= 0 && physics && slotIdx < static_cast<int>(sim.size())) {
                const auto& st = sim[slotIdx];
                const int rIdx = (gi >= 0 && gi < static_cast<int>(st.partSteerRoll.size())) ? st.partSteerRoll[gi] : -1;
                if (rIdx >= 0 && rIdx < static_cast<int>(st.steerRolls.size())) {
                    const auto& sr = st.steerRolls[rIdx];
                    const float rollDeg = physics->wheelRollAngle(sr.wheel) * (180.f / 3.14159265f);
                    const float px = slots[slotIdx].origin0.x + sr.pivot.x;
                    const float py = slots[slotIdx].origin0.y + sr.pivot.y;
                    const float pz = slots[slotIdx].origin0.z + sr.pivot.z;
                    rlPushMatrix();
                    rlTranslatef(px, py, pz);
                    rlRotatef(rollDeg, sr.axis.x, sr.axis.y, sr.axis.z);
                    rlTranslatef(-px, -py, -pz);
                    DrawModelEx(g.model, {0, 0, 0}, {0, 1, 0}, 0.f, {1, 1, -1}, tint);
                    rlPopMatrix();
                    ++frameDrawCalls;
                    return;
                }
            }
            DrawModelEx(g.model, {0, 0, 0}, {0, 1, 0}, 0.f, {1, 1, -1}, tint);
            ++frameDrawCalls;
        };
        auto drawPartIdx = [&](const GpuPart& g, int gi, int slotIdx, Color tint) {
            bool pushed = false;
            if (slotIdx < 0 && physics && g.arenaDynBodyIdx >= 0 &&
                g.arenaDynBodyIdx < static_cast<int>(arenaDynBodies.size()) &&
                arenaDynBodies[g.arenaDynBodyIdx] != ra2::sim::kInvalidBody &&
                g.arenaDynBodyIdx < static_cast<int>(arenaDynMats.size()) &&
                g.arenaDynBodyIdx < static_cast<int>(arena.dynBodies.size())) {
                const auto& d = arena.dynBodies[g.arenaDynBodyIdx];
                rlPushMatrix();
                rlMultMatrixf(arenaDynMats[g.arenaDynBodyIdx].data());
                rlTranslatef(-d.origin0.x, -d.origin0.y, -d.origin0.z);
                pushed = true;
            } else if (slotIdx >= 0 && physics && slotIdx < static_cast<int>(sim.size())) {
                const auto& st = sim[slotIdx];
                const int bIdx = (gi >= 0 && gi < static_cast<int>(st.partBodyIdx.size())) ? st.partBodyIdx[gi] : 0;
                if (bIdx >= 0 && bIdx < static_cast<int>(st.bodyValid.size()) && st.bodyValid[bIdx]) {
                    rlPushMatrix();
                    rlMultMatrixf(st.bodyMatrices[bIdx].data());
                    rlTranslatef(-slots[slotIdx].origin0.x, -slots[slotIdx].origin0.y, -slots[slotIdx].origin0.z);
                    pushed = true;
                } else {
                    const ra2::sim::BodyId body = bodyFor(slotIdx, g);
                    if (body != ra2::sim::kInvalidBody) {
                        float mf[16];
                        bodyPose(body, mf);
                        rlPushMatrix();
                        rlMultMatrixf(mf);
                        rlTranslatef(-slots[slotIdx].origin0.x, -slots[slotIdx].origin0.y, -slots[slotIdx].origin0.z);
                        pushed = true;
                    }
                }
            }
            drawModelWithSteerRoll(g, gi, slotIdx, tint);
            if (pushed) rlPopMatrix();
        };
        auto drawList = [&](const std::vector<GpuPart>& list, bool translucent, bool filterChassis, int slotIdx = -1) {
            for (int gi = 0; gi < static_cast<int>(list.size()); ++gi) {
                if (slotIdx >= 0 && slotIdx < static_cast<int>(sim.size()) &&
                    gi < static_cast<int>(sim[slotIdx].partBodyIdx.size()) &&
                    sim[slotIdx].partBodyIdx[gi] < 0)
                    continue;
                const GpuPart& g = list[gi];
                if (g.translucent == translucent && !g.isCannonBall && (g.kind == 0 || showMeshes) &&
                    (!filterChassis || ((showChassis || !g.isChassis) && (!showChassis || !g.isInternalHidden)))) {
                    setPartUniforms(g);
                    drawPartIdx(g, gi, slotIdx, WHITE);
                }
            }
        };

        const auto tAud0 = benchProf.enabled ? std::chrono::steady_clock::now() : std::chrono::steady_clock::time_point{};
        audio.setListener(
            {cam.position.x, cam.position.y, cam.position.z},
            {cam.target.x - cam.position.x, cam.target.y - cam.position.y, cam.target.z - cam.position.z},
            {cam.up.x, cam.up.y, cam.up.z});
        motorAudio.update(dt, kTimeScales[timeScaleIdx], audio, physics.get(), sim,
                          liveArenaSim && matchPhase == MatchPhase::Fighting, matchPaused);
        if (!liveArenaSim || matchPaused || matchPhase != MatchPhase::Fighting) {
            stopAllCheatbotAudio();
        }
        arenaScriptHost.updateLoops(screen == Scr::Match && matchPhase == MatchPhase::Fighting,
                                    matchOver, matchPaused, kTimeScales[timeScaleIdx], dt);
        crowdAudio.update(dt, audio,
                          physics != nullptr && screen == Scr::Match && !matchPaused && matchPhase == MatchPhase::Fighting,
                          matchOver);
        if (audio.isEnabled() && !matchPaused) {
            const auto act = announcerQueue.step(std::min(dt, 0.1f), audio.isAnnouncerPlaying());
            if (act.stopCurrent) audio.stopAnnouncer();
            if (!act.playClip.empty()) audio.playAnnouncer(act.playClip, act.volume);
        }
        if (musicPreviewActive) {
            if (!showOptions || optionsTab != 1 || draftCfg.musicMuted) {
                stopMusicPreview();
            } else if (dragMusVol) {
                audio.setMusicVolume(kMusicPreviewBaseVol);
            } else {
                musicPreviewT -= dt;
                if (musicPreviewT <= 0.f) {
                    stopMusicPreview();
                } else if (musicPreviewT < kMusicPreviewFadeSecs) {
                    const float u = std::clamp(musicPreviewT / kMusicPreviewFadeSecs, 0.f, 1.f);
                    audio.setMusicVolume(kMusicPreviewBaseVol * (u * u));
                } else {
                    audio.setMusicVolume(kMusicPreviewBaseVol);
                }
            }
        } else if (!headless && audio.isEnabled()) {
            const bool isMenuScr = (screen == Scr::Main || screen == Scr::Setup ||
                                    screen == Scr::TeamSelect || screen == Scr::TeamHQ ||
                                    (screen == Scr::Workshop && !inTestRobot));
            const bool wantMenuMusic = isMenuScr && !(showOptions && optionsTab == 1) && !ra2Cfg.musicMuted;
            const bool wantMatchEndMusic = (screen == Scr::Match && matchOver && !arenaScriptHost.isMusicLoopFading() &&
                                            !(showOptions && optionsTab == 1) && !ra2Cfg.musicMuted);
            if (screen != Scr::Match || !matchOver) matchEndMusicFailed = false;
            if (wantMenuMusic) {
                static const std::string kMainUi = "Main UI";
                static const std::string kTeamHq = "Team HQ";
                static const std::string kWorkshop = "Workshop";
                const std::string desired =
                    (screen == Scr::Workshop && hasWorkshopMusic) ? kWorkshop
                    : ((screen == Scr::TeamSelect || screen == Scr::TeamHQ || screen == Scr::Workshop) &&
                       hasTeamHqMusic) ? kTeamHq
                    : kMainUi;
                if (!audio.isMusicFolderActive(desired)) {
                    audio.playMusicFolder(desired, 0.42f);
                }
            } else if (wantMatchEndMusic) {
                static const std::string kMatchEndKey = "sounds/intro_music/hopp_club.wav";
                if (audio.currentMusicKey() != kMatchEndKey || !audio.isMusicPlaying()) {
                    if (!matchEndMusicFailed && !audio.playMusic(ra2::audio::matchEndMusicTrack(), 0.45f, true)) {
                        matchEndMusicFailed = true;
                    }
                }
            } else if (!(screen == Scr::Match && matchPhase == MatchPhase::Intro && !ra2Cfg.musicMuted)) {
                if (!audio.currentMusicKey().empty()) audio.stopMusic();
            }
        }
        audio.update(dt);
        if (benchProf.enabled) benchProf.curAudioMs += benchDeltaMs(tAud0, std::chrono::steady_clock::now());

        bool arenaDynMatsUpdated = false;
        auto updateArenaDynMatsOnce = [&]() {
            if (arenaDynMatsUpdated) return;
            arenaDynMatsUpdated = true;
            if (physics && !arenaDynBodies.empty()) {
                arenaDynMats.resize(arenaDynBodies.size());
                for (size_t di = 0; di < arenaDynBodies.size(); ++di) {
                    if (arenaDynBodies[di] != ra2::sim::kInvalidBody)
                        bodyPose(arenaDynBodies[di], arenaDynMats[di].data());
                }
            }
        };
        auto renderLiveArena3D = [&](const Camera3D& activeCam, float vpAspectOverride = -1.f) {
            const auto tOp0 = benchProf.enabled ? std::chrono::steady_clock::now() : std::chrono::steady_clock::time_point{};
            updateArenaDynMatsOnce();
            if (vpAspectOverride > 0.f) {
                updateFrustumForCam(activeCam, vpAspectOverride);
                if (physics) {
                    for (size_t i = 0; i < slots.size() && i < sim.size(); ++i) {
                        auto& st = sim[i];
                        if (!slots[i].loaded || st.dropBody == ra2::sim::kInvalidBody) { st.visible = false; continue; }
                        const auto dp = physics->position(st.dropBody);
                        st.visible = frustum.visible({dp.x, dp.y, dp.z}, slots[i].boundRadius);
                        if (!st.visible) ++frameCulledBots;
                    }
                }
            }
            ClearBackground(Color{28, 32, 40, 255});
            BeginMode3D(activeCam);
            rlEnableBackfaceCulling();
            rlSetCullFace(RL_CULL_FACE_BACK);
            curEv = curLm = curVc = -1;
            curAlphaCut = -1.f;
            curTwoSided = 0;
            if (arena.gpu.empty()) DrawGrid(20, 0.25f);
            if (!ghostShot) {
                if (!showMeshes && !arena.opaqueOrder.empty()) {
                    for (int gi : arena.opaqueOrder) {
                        const GpuPart& g = arena.gpu[gi];
                        setPartUniforms(g);
                        drawPartIdx(g, gi, -1, WHITE);
                    }
                } else {
                    drawList(arena.gpu, false, false);
                }
                for (const auto& sx : scriptXtras) drawList(sx.gpu, false, false);
            }
            if (physics && !showMeshes && showChassis) {
                opaqueQueue.clear();
                auto matFromColMajor = [](const float m[16]) -> Matrix {
                    return Matrix{
                        m[0], m[4], m[8],  m[12],
                        m[1], m[5], m[9],  m[13],
                        m[2], m[6], m[10], m[14],
                        m[3], m[7], m[11], m[15]
                    };
                };
                for (size_t i = 0; i < slots.size() && i < sim.size(); ++i) {
                    if (!slots[i].loaded) continue;
                    const auto& st = sim[i];
                    if (!st.visible) continue;
                    const Slot& s = slots[i];
                    for (size_t b = 0; b < st.opaqueByBody.size(); ++b) {
                        if (!st.bodyValid[b] || st.opaqueByBody[b].empty()) continue;
                        const Matrix bodyMat = matFromColMajor(st.bodyMatrices[b].data());
                        if (b < st.opaqueBatches.size()) {
                            for (const auto& batch : st.opaqueBatches[b]) {
                                opaqueQueue.push_back({batch.sortKey, &batch.mesh, bodyMat, batch.texId, batch.lmTexId,
                                                       WHITE, batch.useEnvMap, batch.useLightmap, true,
                                                       batch.twoSided, batch.alphaCutout});
                            }
                        }
                        if (b < st.opaqueUnmergedByBody.size()) {
                            for (int gi : st.opaqueUnmergedByBody[b]) {
                                if (gi < 0 || gi >= static_cast<int>(s.gpu.size())) continue;
                                if (gi < static_cast<int>(st.partBodyIdx.size()) && st.partBodyIdx[gi] != static_cast<int>(b)) continue;
                                const GpuPart& g = s.gpu[gi];
                                if (g.model.meshCount <= 0) continue;
                                Matrix m = MatrixMultiply(g.model.transform, MatrixScale(1.f, 1.f, -1.f));
                                const int rIdx = (gi < static_cast<int>(st.partSteerRoll.size())) ? st.partSteerRoll[gi] : -1;
                                if (rIdx >= 0 && rIdx < static_cast<int>(st.steerRolls.size())) {
                                    const auto& sr = st.steerRolls[rIdx];
                                    const float rollRad = physics->wheelRollAngle(sr.wheel);
                                    const float px = s.origin0.x + sr.pivot.x;
                                    const float py = s.origin0.y + sr.pivot.y;
                                    const float pz = s.origin0.z + sr.pivot.z;
                                    m = MatrixMultiply(m, MatrixTranslate(-px, -py, -pz));
                                    m = MatrixMultiply(m, MatrixRotate({sr.axis.x, sr.axis.y, sr.axis.z}, rollRad));
                                    m = MatrixMultiply(m, MatrixTranslate(px, py, pz));
                                }
                                m = MatrixMultiply(m, MatrixTranslate(-s.origin0.x, -s.origin0.y, -s.origin0.z));
                                m = MatrixMultiply(m, bodyMat);
                                const unsigned int texId = g.model.materialCount > 0
                                                               ? g.model.materials[0].maps[MATERIAL_MAP_DIFFUSE].texture.id
                                                               : 0u;
                                const unsigned int lmTexId = (g.useLightmap && g.model.materialCount > 0)
                                                                 ? g.model.materials[0].maps[MATERIAL_MAP_OCCLUSION].texture.id
                                                                 : 0u;
                                const Color dc = g.model.materialCount > 0
                                                     ? g.model.materials[0].maps[MATERIAL_MAP_DIFFUSE].color
                                                     : WHITE;
                                opaqueQueue.push_back({packOpaqueSortKey(g.twoSided, g.useEnvMap, g.useLightmap, g.alphaCutout, texId, lmTexId),
                                                       &g.model.meshes[0], m, texId, lmTexId, dc,
                                                       g.useEnvMap, g.useLightmap, g.useVertexColor,
                                                       g.twoSided, g.alphaCutout});
                            }
                        }
                    }
                }
                if (!opaqueQueue.empty()) {
                    frameDrawCalls += submitOpaqueQueue(opaqueShader, opVpLoc, opEnvLoc, opLmLoc, opVcLoc, opAlphaCutLoc, opaqueQueue);
                    curEv = curLm = curVc = curTwoSided = -1;
                    curAlphaCut = -1.f;
                }
            } else {
                for (size_t i = 0; i < slots.size(); ++i) {
                    if (!slots[i].loaded) continue;
                    if (physics && i < sim.size()) {
                        if (!sim[i].visible) continue;
                    } else if (!frustum.visible(slots[i].target, slots[i].boundRadius)) {
                        ++frameCulledBots;
                        continue;
                    }
                    drawList(slots[i].gpu, false, true, static_cast<int>(i));
                }
            }
            if (physics) {
                for (size_t i = 0; i < slots.size() && i < sim.size(); ++i) {
                    if (!slots[i].loaded) continue;
                    for (const auto& cs : sim[i].cannons) {
                        if (cs.projBody == ra2::sim::kInvalidBody) continue;
                        const auto bp = physics->position(cs.projBody);
                        if (!frustum.visible({bp.x, bp.y, bp.z}, 0.5f)) continue;
                        float bMf[16];
                        bodyPose(cs.projBody, bMf);
                        if (cs.ballGpuIdx >= 0 && cs.ballGpuIdx < static_cast<int>(slots[i].gpu.size())) {
                            const GpuPart& bg = slots[i].gpu[cs.ballGpuIdx];
                            setPartUniforms(bg);
                            rlPushMatrix();
                            rlMultMatrixf(bMf);
                            rlTranslatef(-bg.drawCenter.x, -bg.drawCenter.y, -bg.drawCenter.z);
                            DrawModelEx(bg.model, {0, 0, 0}, {0, 1, 0}, 0.f, {1, 1, -1}, WHITE);
                            rlPopMatrix();
                            ++frameDrawCalls;
                        } else {
                            DrawSphere({bp.x, bp.y, bp.z}, 0.24f, Color{40, 44, 52, 255});
                        }
                    }
                }
                for (const DebrisBody& db : debrisBodies) {
                    if (db.body == ra2::sim::kInvalidBody) continue;
                    const auto dp = physics->position(db.body);
                    if (!frustum.visible({dp.x, dp.y, dp.z}, db.boundRadius)) continue;
                    float dMf[16];
                    bodyPose(db.body, dMf);
                    for (const DebrisPartRef& pr : db.parts) {
                        if (pr.slotIdx < 0 || pr.slotIdx >= static_cast<int>(slots.size())) continue;
                        const auto& sGpu = slots[pr.slotIdx].gpu;
                        if (pr.gpuIdx < 0 || pr.gpuIdx >= static_cast<int>(sGpu.size())) continue;
                        const GpuPart& g = sGpu[pr.gpuIdx];
                        if (g.translucent || (g.kind != 0 && !showMeshes) || (!showChassis && g.isChassis)) continue;
                        setPartUniforms(g);
                        rlPushMatrix();
                        rlMultMatrixf(dMf);
                        rlMultMatrixf(pr.relMat.data());
                        DrawModelEx(g.model, {0, 0, 0}, {0, 1, 0}, 0.f, {1, 1, -1}, WHITE);
                        rlPopMatrix();
                        ++frameDrawCalls;
                    }
                }
            }
            const auto tTr0 = benchProf.enabled ? std::chrono::steady_clock::now() : std::chrono::steady_clock::time_point{};
            if (benchProf.enabled) benchProf.curDrawOpaqueMs += benchDeltaMs(tOp0, tTr0);
            BeginBlendMode(BLEND_ALPHA);
            rlDisableDepthMask();
            if (ghostShot) {
                for (int gi = 0; gi < static_cast<int>(arena.gpu.size()); ++gi) {
                    const GpuPart& g = arena.gpu[gi];
                    if (g.translucent || (g.kind != 0 && !showMeshes)) continue;
                    setPartUniforms(g);
                    drawPartIdx(g, gi, -1, Color{255, 255, 255, 60});
                }
            }
            if (showMeshes) {
                for (size_t idx = 0; idx < arena.zones.size(); ++idx) {
                    const int gIdx = arena.zones[idx].gpuIdx;
                    if (gIdx < 0 || gIdx >= static_cast<int>(arena.gpu.size())) continue;
                    GpuPart& gpPart = arena.gpu[gIdx];
                    if (gpPart.model.materialCount <= 0) continue;
                    const bool occ = physics && idx < arenaZoneIds.size() && physics->isZoneOccupied(arenaZoneIds[idx]);
                    gpPart.model.materials[0].maps[MATERIAL_MAP_DIFFUSE].color = occ ? Color{40, 255, 80, 155} : Color{255, 150, 0, 90};
                }
                for (size_t s = 0; s < slots.size(); ++s) {
                    for (size_t idx = 0; idx < slots[s].zones.size(); ++idx) {
                        const int gIdx = slots[s].zones[idx].gpuIdx;
                        if (gIdx < 0 || gIdx >= static_cast<int>(slots[s].gpu.size())) continue;
                        GpuPart& gpPart = slots[s].gpu[gIdx];
                        if (gpPart.model.materialCount <= 0) continue;
                        const bool occ = physics && s < sim.size() && idx < sim[s].botZoneIds.size() &&
                                         physics->isZoneOccupied(sim[s].botZoneIds[idx]);
                        gpPart.model.materials[0].maps[MATERIAL_MAP_DIFFUSE].color = occ ? Color{40, 255, 80, 155} : Color{255, 150, 0, 90};
                    }
                }
            }
            transScratch.clear();
            for (const GpuPart& g : arena.gpu) if (g.translucent && (g.kind == 0 || showMeshes)) transScratch.push_back({&g, -1, -1, -1});
            for (const auto& sx : scriptXtras)
                for (const GpuPart& g : sx.gpu)
                    if (g.translucent && (g.kind == 0 || showMeshes)) transScratch.push_back({&g, -1, -1, -1});
            for (size_t i = 0; i < slots.size(); ++i) {
                if (!slots[i].loaded) continue;
                if (physics && i < sim.size() && !sim[i].visible) continue;
                for (int gi = 0; gi < static_cast<int>(slots[i].gpu.size()); ++gi) {
                    if (i < sim.size() && gi < static_cast<int>(sim[i].partBodyIdx.size()) && sim[i].partBodyIdx[gi] < 0) continue;
                    const GpuPart& g = slots[i].gpu[gi];
                    if (g.translucent && !g.isCannonBall && (g.kind == 0 || showMeshes) && (showChassis || !g.isChassis) &&
                        (!showChassis || !g.isInternalHidden))
                        transScratch.push_back({&g, static_cast<int>(i), -1, -1});
                }
            }
            if (physics) {
                for (size_t di = 0; di < debrisBodies.size(); ++di) {
                    const DebrisBody& db = debrisBodies[di];
                    if (db.body == ra2::sim::kInvalidBody) continue;
                    const auto dp = physics->position(db.body);
                    if (!frustum.visible({dp.x, dp.y, dp.z}, db.boundRadius)) continue;
                    for (size_t pi = 0; pi < db.parts.size(); ++pi) {
                        const DebrisPartRef& pr = db.parts[pi];
                        if (pr.slotIdx < 0 || pr.slotIdx >= static_cast<int>(slots.size())) continue;
                        const auto& sGpu = slots[pr.slotIdx].gpu;
                        if (pr.gpuIdx < 0 || pr.gpuIdx >= static_cast<int>(sGpu.size())) continue;
                        const GpuPart& g = sGpu[pr.gpuIdx];
                        if (!g.translucent || (g.kind != 0 && !showMeshes) || (!showChassis && g.isChassis)) continue;
                        transScratch.push_back({&g, pr.slotIdx, static_cast<int>(di), static_cast<int>(pi)});
                    }
                }
            }
            auto worldCenter = [&](const TransRenderItem& item) -> Vec3 {
                const GpuPart* p = item.g;
                const int si = item.slotIdx;
                Vec3 c = p->drawCenter;
                if (item.debrisIdx >= 0 && physics) {
                    const DebrisBody& db = debrisBodies[item.debrisIdx];
                    const DebrisPartRef& pr = db.parts[item.debrisPartIdx];
                    float dMf[16];
                    bodyPose(db.body, dMf);
                    const float* R = pr.relMat.data();
                    const float lx = R[0] * c.x + R[4] * c.y + R[8]  * c.z + R[12];
                    const float ly = R[1] * c.x + R[5] * c.y + R[9]  * c.z + R[13];
                    const float lz = R[2] * c.x + R[6] * c.y + R[10] * c.z + R[14];
                    return {
                        dMf[0] * lx + dMf[4] * ly + dMf[8]  * lz + dMf[12],
                        dMf[1] * lx + dMf[5] * ly + dMf[9]  * lz + dMf[13],
                        dMf[2] * lx + dMf[6] * ly + dMf[10] * lz + dMf[14]
                    };
                }
                if (si >= 0 && physics && si < static_cast<int>(sim.size())) {
                    const auto& st = sim[si];
                    const int gi = static_cast<int>(p - slots[si].gpu.data());
                    const int bIdx = (gi >= 0 && gi < static_cast<int>(st.partBodyIdx.size())) ? st.partBodyIdx[gi] : -1;
                    const float* M = nullptr;
                    float mf[16];
                    if (bIdx >= 0 && bIdx < static_cast<int>(st.bodyValid.size()) && st.bodyValid[bIdx]) {
                        M = st.bodyMatrices[bIdx].data();
                    } else {
                        const ra2::sim::BodyId body = bodyFor(si, *p);
                        if (body != ra2::sim::kInvalidBody) {
                            bodyPose(body, mf);
                            M = mf;
                        }
                    }
                    if (M) {
                        const float lx = c.x - slots[si].origin0.x;
                        const float ly = c.y - slots[si].origin0.y;
                        const float lz = c.z - slots[si].origin0.z;
                        return {
                            M[0] * lx + M[4] * ly + M[8]  * lz + M[12],
                            M[1] * lx + M[5] * ly + M[9]  * lz + M[13],
                            M[2] * lx + M[6] * ly + M[10] * lz + M[14]
                        };
                    }
                } else if (si < 0 && physics && p->arenaDynBodyIdx >= 0 &&
                           p->arenaDynBodyIdx < static_cast<int>(arenaDynBodies.size()) &&
                           arenaDynBodies[p->arenaDynBodyIdx] != ra2::sim::kInvalidBody &&
                           p->arenaDynBodyIdx < static_cast<int>(arenaDynMats.size()) &&
                           p->arenaDynBodyIdx < static_cast<int>(arena.dynBodies.size())) {
                    const float* M = arenaDynMats[p->arenaDynBodyIdx].data();
                    const auto& d = arena.dynBodies[p->arenaDynBodyIdx];
                    const float lx = c.x - d.origin0.x;
                    const float ly = c.y - d.origin0.y;
                    const float lz = c.z - d.origin0.z;
                    return {
                        M[0] * lx + M[4] * ly + M[8]  * lz + M[12],
                        M[1] * lx + M[5] * ly + M[9]  * lz + M[13],
                        M[2] * lx + M[6] * ly + M[10] * lz + M[14]
                    };
                }
                return c;
            };
            for (auto& it : transScratch) {
                const Vec3 wc = worldCenter(it);
                const float dx = wc.x - activeCam.position.x;
                const float dy = wc.y - activeCam.position.y;
                const float dz = wc.z - activeCam.position.z;
                it.camDistSq = dx * dx + dy * dy + dz * dz;
            }
            std::sort(transScratch.begin(), transScratch.end(), [](const TransRenderItem& a, const TransRenderItem& b) {
                return a.camDistSq > b.camDistSq;
            });
            bool inAdditive = false;
            for (const auto& item : transScratch) {
                if (item.debrisIdx >= 0 && physics) {
                    if (inAdditive) { EndBlendMode(); BeginBlendMode(BLEND_ALPHA); inAdditive = false; }
                    const DebrisBody& db = debrisBodies[item.debrisIdx];
                    const DebrisPartRef& pr = db.parts[item.debrisPartIdx];
                    float dMf[16];
                    bodyPose(db.body, dMf);
                    setPartUniforms(*item.g);
                    rlPushMatrix();
                    rlMultMatrixf(dMf);
                    rlMultMatrixf(pr.relMat.data());
                    DrawModelEx(item.g->model, {0, 0, 0}, {0, 1, 0}, 0.f, {1, 1, -1}, WHITE);
                    rlPopMatrix();
                    ++frameDrawCalls;
                } else {
                    const int gi = (item.slotIdx >= 0) ? static_cast<int>(item.g - slots[item.slotIdx].gpu.data()) : -1;
                    setPartUniforms(*item.g);
                    if (item.g->additive != inAdditive) {
                        EndBlendMode();
                        BeginBlendMode(item.g->additive ? BLEND_ADDITIVE : BLEND_ALPHA);
                        inAdditive = item.g->additive;
                    }
                    drawPartIdx(*item.g, gi, item.slotIdx, WHITE);
                }
            }
            if (inAdditive) {
                EndBlendMode();
                BeginBlendMode(BLEND_ALPHA);
            }
            if (!headless && ra2Cfg.graphicEffects &&
                (particles.count() > 0 || electricArcs.count() > 0 ||
                 (arenaScript.isLoaded() && !arenaScript.lightnings().empty()))) {
                const Vector3 cDiff{activeCam.target.x - activeCam.position.x, activeCam.target.y - activeCam.position.y, activeCam.target.z - activeCam.position.z};
                const float cLen = std::max(1e-5f, std::sqrt(cDiff.x * cDiff.x + cDiff.y * cDiff.y + cDiff.z * cDiff.z));
                const Vec3 camFwd{cDiff.x / cLen, cDiff.y / cLen, cDiff.z / cLen};
                const Vec3 cRight{
                    camFwd.y * activeCam.up.z - camFwd.z * activeCam.up.y,
                    camFwd.z * activeCam.up.x - camFwd.x * activeCam.up.z,
                    camFwd.x * activeCam.up.y - camFwd.y * activeCam.up.x
                };
                const float rLen = std::max(1e-5f, std::sqrt(cRight.x * cRight.x + cRight.y * cRight.y + cRight.z * cRight.z));
                const Vec3 camRight{cRight.x / rLen, cRight.y / rLen, cRight.z / rLen};
                const Vec3 camUp{
                    camRight.y * camFwd.z - camRight.z * camFwd.y,
                    camRight.z * camFwd.x - camRight.x * camFwd.z,
                    camRight.x * camFwd.y - camRight.y * camFwd.x
                };
                const auto& plist = particles.particles();
                auto drawParticlePass = [&](bool additivePass) {
                    for (size_t ti = 0; ti < static_cast<size_t>(ra2fx::ParticleTex::Count); ++ti) {
                        if (texParticles[ti].id == 0) continue;
                        bool any = false;
                        for (const auto& p : plist) {
                            if (p.additive == additivePass && static_cast<size_t>(p.tex) == ti) { any = true; break; }
                        }
                        if (!any) continue;
                        rlSetTexture(texParticles[ti].id);
                        rlBegin(RL_QUADS);
                        for (const auto& p : plist) {
                            if (p.additive != additivePass || static_cast<size_t>(p.tex) != ti) continue;
                            const float t = std::clamp(p.age / std::max(1e-4f, p.life), 0.f, 1.f);
                            const float sz = p.size0 + (p.size1 - p.size0) * t;
                            if (sz <= 1e-4f || !frustum.visible({p.x, p.y, p.z}, sz * 2.5f)) continue;
                            const std::uint8_t alpha = static_cast<std::uint8_t>(std::clamp(p.a0 * (1.f - t), 0.f, 255.f));
                            if (alpha == 0) continue;

                            Vec3 rx, ry;
                            const float speed = std::sqrt(p.vx * p.vx + p.vy * p.vy + p.vz * p.vz);
                            if (p.streak && speed > 0.5f) {
                                const Vec3 dir{p.vx / speed, p.vy / speed, p.vz / speed};
                                Vec3 side{
                                    dir.y * camFwd.z - dir.z * camFwd.y,
                                    dir.z * camFwd.x - dir.x * camFwd.z,
                                    dir.x * camFwd.y - dir.y * camFwd.x
                                };
                                const float sl = std::sqrt(side.x * side.x + side.y * side.y + side.z * side.z);
                                if (sl > 1e-4f) {
                                    side = {side.x / sl, side.y / sl, side.z / sl};
                                    const float lenMul = 1.f + std::min(speed, 14.f) * 0.18f;
                                    rx = {side.x * (sz * 0.45f), side.y * (sz * 0.45f), side.z * (sz * 0.45f)};
                                    ry = {dir.x * (sz * lenMul), dir.y * (sz * lenMul), dir.z * (sz * lenMul)};
                                } else {
                                    rx = {camRight.x * sz, camRight.y * sz, camRight.z * sz};
                                    ry = {camUp.x * sz, camUp.y * sz, camUp.z * sz};
                                }
                            } else {
                                const float c = std::cos(p.rot), s = std::sin(p.rot);
                                rx = {(camRight.x * c + camUp.x * s) * sz,
                                      (camRight.y * c + camUp.y * s) * sz,
                                      (camRight.z * c + camUp.z * s) * sz};
                                ry = {(-camRight.x * s + camUp.x * c) * sz,
                                      (-camRight.y * s + camUp.y * c) * sz,
                                      (-camRight.z * s + camUp.z * c) * sz};
                            }

                            if (p.tex == ra2fx::ParticleTex::Fire) {
                                // Smooth yellow-white -> orange -> deep red flame ramp over normalized lifetime.
                                const std::uint8_t fg = static_cast<std::uint8_t>(std::clamp(p.g * (1.f - 0.72f * t), 0.f, 255.f));
                                const std::uint8_t fb = static_cast<std::uint8_t>(std::clamp(p.b * (1.f - 0.92f * t), 0.f, 255.f));
                                rlColor4ub(p.r, fg, fb, alpha);
                            } else {
                                rlColor4ub(p.r, p.g, p.b, alpha);
                            }
                            rlTexCoord2f(0.f, 1.f); rlVertex3f(p.x - rx.x - ry.x, p.y - rx.y - ry.y, p.z - rx.z - ry.z);
                            rlTexCoord2f(1.f, 1.f); rlVertex3f(p.x + rx.x - ry.x, p.y + rx.y - ry.y, p.z + rx.z - ry.z);
                            rlTexCoord2f(1.f, 0.f); rlVertex3f(p.x + rx.x + ry.x, p.y + rx.y + ry.y, p.z + rx.z + ry.z);
                            rlTexCoord2f(0.f, 0.f); rlVertex3f(p.x - rx.x + ry.x, p.y - rx.y + ry.y, p.z - rx.z + ry.z);
                        }
                        rlEnd();
                        rlSetTexture(0);
                        ++frameDrawCalls;
                    }
                };
                drawParticlePass(false);
                EndBlendMode();
                BeginBlendMode(BLEND_ADDITIVE);
                drawParticlePass(true);
                bool hasLiveLightning = false;
                if (arenaScript.isLoaded()) {
                    for (const auto& l : arenaScript.lightnings()) {
                        if (l.visible) { hasLiveLightning = true; break; }
                    }
                }
                if (!electricArcs.arcs.empty() || hasLiveLightning) {
                    rlSetTexture(rlGetTextureIdDefault());
                    rlBegin(RL_QUADS);
                    float arcPts[(ra2fx::ElectricArcPool::kSegments + 1) * 3];
                    auto drawWorldLightning = [&](Vec3 p0, Vec3 p1, float jitterAmp, std::uint32_t seed,
                                                  float env, float baseGlowW, float baseCoreW) {
                        const float span = std::sqrt((p1.x - p0.x) * (p1.x - p0.x) +
                                                     (p1.y - p0.y) * (p1.y - p0.y) +
                                                     (p1.z - p0.z) * (p1.z - p0.z));
                        if (span <= 1e-4f) return;
                        const float midX = 0.5f * (p0.x + p1.x);
                        const float midY = 0.5f * (p0.y + p1.y);
                        const float midZ = 0.5f * (p0.z + p1.z);
                        if (!frustum.visible({midX, midY, midZ}, 0.5f * span + 0.5f)) return;
                        ra2fx::ElectricArcPool::buildPolyline(
                            p0.x, p0.y, p0.z, p1.x, p1.y, p1.z,
                            jitterAmp, seed, ra2fx::ElectricArcPool::kSegments, arcPts);
                        const std::uint8_t glowA = static_cast<std::uint8_t>(std::clamp(env * 135.f, 0.f, 255.f));
                        const std::uint8_t coreA = static_cast<std::uint8_t>(std::clamp(env * 255.f, 0.f, 255.f));
                        if (glowA == 0 && coreA == 0) return;
                        const float camDist = std::sqrt((midX - activeCam.position.x) * (midX - activeCam.position.x) +
                                                        (midY - activeCam.position.y) * (midY - activeCam.position.y) +
                                                        (midZ - activeCam.position.z) * (midZ - activeCam.position.z));
                        const float distScale = std::clamp(camDist * 0.045f, 1.0f, 3.0f);
                        auto emitRibbonPass = [&](float halfW, std::uint8_t r, std::uint8_t g, std::uint8_t b, std::uint8_t a) {
                            if (a == 0) return;
                            rlColor4ub(r, g, b, a);
                            for (int sIdx = 0; sIdx < ra2fx::ElectricArcPool::kSegments; ++sIdx) {
                                const float ax = arcPts[sIdx * 3 + 0], ay = arcPts[sIdx * 3 + 1], az = arcPts[sIdx * 3 + 2];
                                const float bx = arcPts[(sIdx + 1) * 3 + 0], by = arcPts[(sIdx + 1) * 3 + 1], bz = arcPts[(sIdx + 1) * 3 + 2];
                                const float sx = bx - ax, sy = by - ay, sz = bz - az;
                                float px = sy * camFwd.z - sz * camFwd.y;
                                float py = sz * camFwd.x - sx * camFwd.z;
                                float pz = sx * camFwd.y - sy * camFwd.x;
                                const float pl = std::sqrt(px * px + py * py + pz * pz);
                                if (pl > 1e-5f) {
                                    const float sc = halfW / pl;
                                    px *= sc; py *= sc; pz *= sc;
                                } else {
                                    px = camRight.x * halfW; py = camRight.y * halfW; pz = camRight.z * halfW;
                                }
                                rlTexCoord2f(0.f, 0.f); rlVertex3f(ax - px, ay - py, az - pz);
                                rlTexCoord2f(1.f, 0.f); rlVertex3f(ax + px, ay + py, az + pz);
                                rlTexCoord2f(1.f, 1.f); rlVertex3f(bx + px, by + py, bz + pz);
                                rlTexCoord2f(0.f, 1.f); rlVertex3f(bx - px, by - py, bz - pz);
                            }
                        };
                        emitRibbonPass(baseGlowW * distScale, 60, 165, 255, glowA);
                        emitRibbonPass(baseCoreW * distScale, 235, 250, 255, coreA);
                    };
                    if (hasLiveLightning) {
                        const std::uint32_t frameBucket = static_cast<std::uint32_t>(matchElapsed * 25.f);
                        for (const auto& l : arenaScript.lightnings()) {
                            if (!l.visible) continue;
                            const auto sPhys = ra2::script::ra2PointToPhys(l.start);
                            const auto ePhys = ra2::script::ra2PointToPhys(l.end);
                            const std::uint32_t seed = (static_cast<std::uint32_t>(l.id + 1) * 0x9e3779b9u) ^ (frameBucket * 0x85ebca6bu);
                            const float flicker = 0.72f + 0.28f * (static_cast<float>(seed & 255u) / 255.f);
                            drawWorldLightning({sPhys.x, sPhys.y, sPhys.z}, {ePhys.x, ePhys.y, ePhys.z},
                                               0.22f, seed, flicker, 0.085f, 0.028f);
                        }
                    }
                    for (const auto& arc : electricArcs.arcs) {
                        Vec3 p0{arc.ax, arc.ay, arc.az}, p1{arc.bx, arc.by, arc.bz};
                        Vec3 bow{0.f, 0.f, 0.f};
                        if (arc.botSlot >= 0) {
                            if (!physics || arc.botSlot >= static_cast<int>(slots.size()) ||
                                arc.botSlot >= static_cast<int>(sim.size()) ||
                                !slots[arc.botSlot].loaded || !sim[arc.botSlot].visible ||
                                sim[arc.botSlot].dropBody == ra2::sim::kInvalidBody)
                                continue;
                            const auto org = physics->origin(sim[arc.botSlot].dropBody);
                            const auto com = physics->position(sim[arc.botSlot].dropBody);
                            const auto q = physics->orientation(sim[arc.botSlot].dropBody);
                            const float q4[4] = {q.x, q.y, q.z, q.w};
                            const auto& s = slots[arc.botSlot];
                            auto joltToWorld = [&](Vec3 jl) -> Vec3 {
                                const Vec3 wr = ra2::combat::rotateByQuat(q4, jl);
                                return {org.x + wr.x, org.y + wr.y, org.z + wr.z};
                            };
                            const auto& cv = s.chassisDeform.curVerts;
                            if (arc.vertA >= 0 && arc.vertB >= 0 &&
                                static_cast<size_t>(arc.vertA) < cv.size() &&
                                static_cast<size_t>(arc.vertB) < cv.size()) {
                                const Vec3 ra = transformPt(s.chassisRot, cv[arc.vertA]);
                                const Vec3 rb = transformPt(s.chassisRot, cv[arc.vertB]);
                                p0 = joltToWorld({ra.x, ra.y, -ra.z});
                                p1 = joltToWorld({rb.x, rb.y, -rb.z});
                            } else {
                                p0 = joltToWorld(p0);
                                p1 = joltToWorld(p1);
                            }
                            auto pushOut = [&](Vec3& pt) {
                                const float ox = pt.x - com.x, oy = pt.y - com.y, oz = pt.z - com.z;
                                const float ol = std::sqrt(ox * ox + oy * oy + oz * oz);
                                if (ol > 1e-4f) {
                                    const float sc = 0.10f / ol;
                                    pt.x += ox * sc;
                                    pt.y += oy * sc + 0.04f;
                                    pt.z += oz * sc;
                                } else {
                                    pt.y += 0.12f;
                                }
                            };
                            pushOut(p0);
                            pushOut(p1);
                            const float mx = 0.5f * (p0.x + p1.x) - com.x;
                            const float my = 0.5f * (p0.y + p1.y) - com.y + 0.35f;
                            const float mz = 0.5f * (p0.z + p1.z) - com.z;
                            const float ml = std::sqrt(mx * mx + my * my + mz * mz);
                            if (ml > 1e-4f) {
                                const float bs = 0.24f / ml;
                                bow = {mx * bs, my * bs, mz * bs};
                            }
                        }
                        const float span = std::sqrt((p1.x - p0.x) * (p1.x - p0.x) +
                                                     (p1.y - p0.y) * (p1.y - p0.y) +
                                                     (p1.z - p0.z) * (p1.z - p0.z));
                        if (span <= 1e-4f) continue;
                        const float midX = 0.5f * (p0.x + p1.x);
                        const float midY = 0.5f * (p0.y + p1.y);
                        const float midZ = 0.5f * (p0.z + p1.z);
                        if (!frustum.visible({midX, midY, midZ}, 0.5f * span + 0.5f))
                            continue;

                        ra2fx::ElectricArcPool::buildPolyline(
                            p0.x, p0.y, p0.z, p1.x, p1.y, p1.z,
                            arc.jitterAmp, arc.seed, ra2fx::ElectricArcPool::kSegments, arcPts,
                            bow.x, bow.y, bow.z);

                        const float frac = std::clamp(arc.age / std::max(1e-4f, arc.life), 0.f, 1.f);
                        const float tailFade = std::clamp((1.f - frac) / 0.35f, 0.f, 1.f);
                        const float flicker = 0.75f + 0.25f * (static_cast<float>(arc.seed & 255u) / 255.f);
                        const float env = tailFade * flicker;
                        const std::uint8_t glowA = static_cast<std::uint8_t>(std::clamp(env * 125.f, 0.f, 255.f));
                        const std::uint8_t coreA = static_cast<std::uint8_t>(std::clamp(env * 255.f, 0.f, 255.f));
                        if (glowA == 0 && coreA == 0) continue;

                        const float camDist = std::sqrt((midX - activeCam.position.x) * (midX - activeCam.position.x) +
                                                        (midY - activeCam.position.y) * (midY - activeCam.position.y) +
                                                        (midZ - activeCam.position.z) * (midZ - activeCam.position.z));
                        const float distScale = std::clamp(camDist * 0.045f, 1.0f, 3.0f);

                        auto emitRibbonPass = [&](float halfW, std::uint8_t r, std::uint8_t g, std::uint8_t b, std::uint8_t a) {
                            if (a == 0) return;
                            rlColor4ub(r, g, b, a);
                            for (int sIdx = 0; sIdx < ra2fx::ElectricArcPool::kSegments; ++sIdx) {
                                const float ax = arcPts[sIdx * 3 + 0], ay = arcPts[sIdx * 3 + 1], az = arcPts[sIdx * 3 + 2];
                                const float bx = arcPts[(sIdx + 1) * 3 + 0], by = arcPts[(sIdx + 1) * 3 + 1], bz = arcPts[(sIdx + 1) * 3 + 2];
                                const float sx = bx - ax, sy = by - ay, sz = bz - az;
                                float px = sy * camFwd.z - sz * camFwd.y;
                                float py = sz * camFwd.x - sx * camFwd.z;
                                float pz = sx * camFwd.y - sy * camFwd.x;
                                const float pl = std::sqrt(px * px + py * py + pz * pz);
                                if (pl > 1e-5f) {
                                    const float sc = halfW / pl;
                                    px *= sc; py *= sc; pz *= sc;
                                } else {
                                    px = camRight.x * halfW; py = camRight.y * halfW; pz = camRight.z * halfW;
                                }
                                rlTexCoord2f(0.f, 0.f); rlVertex3f(ax - px, ay - py, az - pz);
                                rlTexCoord2f(1.f, 0.f); rlVertex3f(ax + px, ay + py, az + pz);
                                rlTexCoord2f(1.f, 1.f); rlVertex3f(bx + px, by + py, bz + pz);
                                rlTexCoord2f(0.f, 1.f); rlVertex3f(bx - px, by - py, bz - pz);
                            }
                        };
                        emitRibbonPass(0.065f * distScale, 60, 165, 255, glowA);
                        emitRibbonPass(0.022f * distScale, 235, 250, 255, coreA);
                    }
                    rlEnd();
                    rlSetTexture(0);
                    ++frameDrawCalls;
                }
            }
            EndBlendMode();
            rlEnableBackfaceCulling();
            rlSetCullFace(RL_CULL_FACE_BACK);
            rlEnableDepthMask();
            if ((showMeshes || std::getenv("RA2_DBGNAV")) && !arenaNavGrid.empty()) {
                for (int ni = 0; ni < static_cast<int>(arenaNavGrid.nodes.size()); ++ni) {
                    const auto& a = arenaNavGrid.nodes[ni];
                    if (!a.reachable) continue;
                    const Color col = a.hazard ? RED : (arenaNavGrid.nodeDynPenalty(ni) > 0.f ? ORANGE : a.sloped ? SKYBLUE : (a.clearance == 0 ? YELLOW : GREEN));
                    for (int d = 0; d < 4; ++d) {
                        const int nb = a.nbr[d];
                        if (nb < 0) continue;
                        const auto& b = arenaNavGrid.nodes[nb];
                        DrawLine3D({a.x, a.y + 0.08f, a.z}, {b.x, b.y + 0.08f, b.z}, col);
                    }
                }
            }
            EndMode3D();
            if (benchProf.enabled) {
                benchProf.curDrawTransMs += benchDeltaMs(tTr0, std::chrono::steady_clock::now());
                benchProf.curTransItems = static_cast<int>(transScratch.size());
            }
        };

        auto drawDamagePopupsForCam = [&](const Camera3D& activeCam, float vpW, float vpH) {
            if (headless || !ra2Cfg.statusMessages || dmgPopups.popups.empty()) return;
            const bool isRumbleScale = (matchType == MatchType::Rumble || slots.size() > 8);
            const Vector3 cDiff{activeCam.target.x - activeCam.position.x,
                                activeCam.target.y - activeCam.position.y,
                                activeCam.target.z - activeCam.position.z};
            const float cLen = std::max(1e-5f, std::sqrt(cDiff.x * cDiff.x + cDiff.y * cDiff.y + cDiff.z * cDiff.z));
            const Vec3 camFwd{cDiff.x / cLen, cDiff.y / cLen, cDiff.z / cLen};
            for (const auto& dp : dmgPopups.popups) {
                const float fwdDot = (dp.x - activeCam.position.x) * camFwd.x +
                                     (dp.y - activeCam.position.y) * camFwd.y +
                                     (dp.z - activeCam.position.z) * camFwd.z;
                if (fwdDot <= 0.2f) continue;
                const Vector2 sp = GetWorldToScreenEx({dp.x, dp.y, dp.z}, activeCam,
                                                      static_cast<int>(vpW), static_cast<int>(vpH));
                if (sp.x < -40.f || sp.x > vpW + 40.f || sp.y < -40.f || sp.y > vpH + 40.f) continue;

                if (dp.fromArena && dp.amount <= ra2::combat::kMinDamageThreshold) continue;
                const float t = std::clamp(dp.age / std::max(1e-4f, dp.life), 0.f, 1.f);
                float fade = (t < 0.55f) ? 1.f : std::clamp((1.f - t) / 0.45f, 0.f, 1.f);
                if (isRumbleScale && !dp.fromArena) {
                    fade *= std::clamp(0.12f + 0.88f * ((dp.amount - 10.f) / 490.f), 0.12f, 1.0f);
                }
                const unsigned char a = static_cast<unsigned char>(fade * 255.f);
                const unsigned char oa = static_cast<unsigned char>(fade * 220.f);
                if (a == 0) continue;

                const int val = static_cast<int>(std::round(dp.amount));
                const char* txt = dp.isCrit ? TextFormat("%d!", val) : TextFormat("%d", val);
                const int fs = dp.isCrit ? 24 : ((dp.amount >= 100.f || dp.isBreak) ? 22 : 18);
                const Color col = dp.fromArena
                                ? (dp.isCrit ? Color{255, 45, 40, a} : Color{255, 70, 60, a})
                                : (dp.isCrit || dp.amount >= 100.f || dp.isBreak
                                       ? Color{110, 255, 125, a}
                                       : Color{80, 235, 100, a});
                const int tx = static_cast<int>(sp.x) - MeasureText(txt, fs) / 2;
                const int ty = static_cast<int>(sp.y) - fs / 2;
                const Color outCol{0, 0, 0, oa};
                DrawText(txt, tx - 1, ty, fs, outCol);
                DrawText(txt, tx + 1, ty, fs, outCol);
                DrawText(txt, tx, ty - 1, fs, outCol);
                DrawText(txt, tx, ty + 1, fs, outCol);
                DrawText(txt, tx, ty, fs, col);
            }
        };
        auto computeSplitViewportCam = [&](int vpIdx, const ra2::split::ViewportRect& vp) -> Camera3D {
            if (vp.isOverview || vp.botSlot < 0 || vp.botSlot >= static_cast<int>(slots.size()) ||
                !slots[vp.botSlot].loaded || (vp.botSlot < static_cast<int>(sim.size()) && sim[vp.botSlot].eliminated)) {
                return cam;
            }
            if (splitCamStyle == ra2::split::SplitCamStyle::Driver && vpIdx >= 0 && vpIdx < 4) {
                splitDriverCams[vpIdx].targetSlot = vp.botSlot;
                const auto pose = splitDriverCams[vpIdx].update(
                    camBotsScratch, true, vp.botSlot, matchPaused ? 0.f : dt,
                    arena.hasFloorY, arena.floorY, arenaCamRaycast);
                Camera3D c{};
                c.projection = CAMERA_PERSPECTIVE;
                c.position = {pose.pos.x, pose.pos.y, pose.pos.z};
                c.target = {pose.target.x, pose.target.y, pose.target.z};
                c.up = {pose.up.x, pose.up.y, pose.up.z};
                c.fovy = pose.fovy;
                return c;
            }
            Vector3 tgt = slots[vp.botSlot].target;
            if (physics && vp.botSlot < static_cast<int>(sim.size()) && sim[vp.botSlot].dropBody != ra2::sim::kInvalidBody) {
                const auto p = physics->position(sim[vp.botSlot].dropBody);
                tgt = {p.x, p.y, p.z};
            }
            const float yr = yaw * DEG2RAD, pr = pitch * DEG2RAD;
            const Vector3 rayDir{std::cos(pr) * std::sin(yr), std::sin(pr), std::cos(pr) * std::cos(yr)};
            const float wantDist = playerOrbitDist(vp.botSlot);
            float effDist = wantDist;
            if (!arena.camTris.empty()) {
                const float hitDist = raycastCamMeshes(arena, {tgt.x, tgt.y + 0.15f, tgt.z}, rayDir, wantDist, false);
                const float clamped = (hitDist < wantDist) ? std::max(0.8f, hitDist - 0.35f) : wantDist;
                if (vpIdx >= 0 && vpIdx < 4) {
                    const float rate = (clamped < splitOrbitDistSmooth[vpIdx]) ? 10.f : 4.5f;
                    splitOrbitDistSmooth[vpIdx] += (clamped - splitOrbitDistSmooth[vpIdx]) * (1.f - std::exp(-rate * dt));
                    effDist = splitOrbitDistSmooth[vpIdx];
                } else {
                    effDist = clamped;
                }
            }
            Camera3D c{};
            c.projection = CAMERA_PERSPECTIVE;
            c.target = tgt;
            c.position = {tgt.x + rayDir.x * effDist, tgt.y + rayDir.y * effDist, tgt.z + rayDir.z * effDist};
            c.up = {0, 1, 0};
            c.fovy = 45.f;
            return c;
        };

        BeginDrawing();
        if (screen == Scr::Match) {
            if (!splitActive) {
                unloadSplitRts();
                renderLiveArena3D(cam);
                if (benchProf.enabled) {
                    benchHudT0 = std::chrono::steady_clock::now();
                    benchHudStarted = true;
                }
                drawDamagePopupsForCam(cam, sw, sh);
            } else {
                fillCamBotsScratch();
                updateArenaDynMatsOnce();
                for (int v = 0; v < static_cast<int>(splitVps.size()) && v < 4; ++v) {
                    const auto& vp = splitVps[v];
                    if (!splitRts[v].id || splitRtW[v] != vp.w || splitRtH[v] != vp.h) {
                        if (splitRts[v].id) UnloadRenderTexture(splitRts[v]);
                        splitRts[v] = LoadRenderTexture(vp.w, vp.h);
                        splitRtW[v] = vp.w;
                        splitRtH[v] = vp.h;
                    }
                    const Camera3D vpCam = computeSplitViewportCam(v, vp);
                    BeginTextureMode(splitRts[v]);
                    renderLiveArena3D(vpCam, static_cast<float>(vp.w) / std::max(1.f, static_cast<float>(vp.h)));
                    drawDamagePopupsForCam(vpCam, static_cast<float>(vp.w), static_cast<float>(vp.h));
                    EndTextureMode();
                }
                if (benchProf.enabled) {
                    benchHudT0 = std::chrono::steady_clock::now();
                    benchHudStarted = true;
                }
                ClearBackground(BLACK);
                int loadedCountSplit = 0;
                for (const Slot& sl : slots) if (sl.loaded) ++loadedCountSplit;
                const bool showSplitMeters = (matchType != MatchType::Rumble && loadedCountSplit > 0 && loadedCountSplit <= 4);
                for (int v = 0; v < static_cast<int>(splitVps.size()) && v < 4; ++v) {
                    const auto& vp = splitVps[v];
                    const Rectangle dst{static_cast<float>(vp.x), static_cast<float>(vp.y),
                                        static_cast<float>(vp.w), static_cast<float>(vp.h)};
                    DrawTexturePro(splitRts[v].texture,
                                   {0.f, 0.f, static_cast<float>(vp.w), -static_cast<float>(vp.h)},
                                   dst, {0.f, 0.f}, 0.f, WHITE);
                    const Color borderCol = vp.isOverview ? Color{190, 165, 70, 235} : playerAccentColor(vp.botSlot);
                    DrawRectangleLinesEx(dst, 2.f, Color{14, 16, 20, 255});
                    DrawRectangle(vp.x, vp.y, vp.w, 3, borderCol);

                    if (!vp.isOverview && vp.botSlot >= 0 && vp.botSlot < static_cast<int>(slots.size()) &&
                        vp.botSlot < static_cast<int>(sim.size()) && slots[vp.botSlot].loaded) {
                        const bool isOut = sim[vp.botSlot].eliminated;
                        const char* pTag = isOut
                            ? TextFormat("P%d [%s] - ELIMINATED (SPECTATING)", vp.playerNum,
                                         ra2::input::inputSourceShortLabel(slots[vp.botSlot].inputSource))
                            : TextFormat("P%d [%s]  %s", vp.playerNum,
                                         ra2::input::inputSourceShortLabel(slots[vp.botSlot].inputSource),
                                         splitCamStyle == ra2::split::SplitCamStyle::Driver ? "DRIVER" : "ORBIT");
                        const int tw = MeasureText(pTag, 12);
                        const Rectangle pill{static_cast<float>(vp.x + 8), static_cast<float>(vp.y + 9),
                                             static_cast<float>(tw + 12), 18.f};
                        DrawRectangleRec(pill, Color{14, 18, 24, 215});
                        DrawRectangleLinesEx(pill, 1.f, isOut ? RED : borderCol);
                        DrawText(pTag, vp.x + 14, vp.y + 12, 12, isOut ? RED : borderCol);

                        if (showSplitMeters && texStatusMeter.id) {
                            const float smScale = std::clamp(vp.h / 420.f, 0.72f, 1.15f);
                            const float smW = statusLayout.width * smScale;
                            const auto pwr = physics ? physics->botPowerStatus(vp.botSlot)
                                                     : ra2::sim::PhysicsWorld::BotPowerStatus{};
                            const float eFrac = (pwr.hasBattery && pwr.elecMaxCharge > 0.f)
                                                    ? std::clamp(pwr.elecCharge / pwr.elecMaxCharge, 0.f, 1.f)
                                                    : 0.f;
                            const float aFrac = (pwr.hasAirTank && pwr.airMaxCharge > 0.f)
                                                    ? std::clamp(pwr.airCharge / pwr.airMaxCharge, 0.f, 1.f)
                                                    : 0.f;
                            const int cardPts = (matchType == MatchType::KingOfTheHill)
                                                    ? sim[vp.botSlot].kothPoints
                                                    : sim[vp.botSlot].combat.matchPoints();
                            const Texture2D& tagTex = elimTagFor(sim[vp.botSlot]);
                            drawStatusMeterCard(std::floor(vp.x + vp.w - smW - 8.f),
                                                std::floor(static_cast<float>(vp.y + 8)),
                                                smScale, slots[vp.botSlot].bot.name, TextFormat("%d", cardPts),
                                                eFrac, aFrac, &sim[vp.botSlot].combat, isOut, isOut ? &tagTex : nullptr);
                        }
                    } else {
                        const char* ovTag = "ARENA OVERVIEW";
                        const int tw = MeasureText(ovTag, 12);
                        const Rectangle pill{static_cast<float>(vp.x + 8), static_cast<float>(vp.y + 9),
                                             static_cast<float>(tw + 12), 18.f};
                        DrawRectangleRec(pill, Color{14, 18, 24, 215});
                        DrawRectangleLinesEx(pill, 1.f, GOLD);
                        DrawText(ovTag, vp.x + 14, vp.y + 12, 12, GOLD);
                    }
                }
            }
        } else {
            drawCementBg(texCement, sw, sh);
        }
        if (menuFadePhase == MenuFadePhase::Out) {
            menuFadeAlpha += dt / kMenuFadeDuration;
            if (menuFadeAlpha >= 1.f) {
                menuFadeAlpha = 1.f;
                auto act = std::move(menuFadeAction);
                menuFadeAction = nullptr;
                if (act) act();
                menuFadePhase = MenuFadePhase::In;
            }
        } else if (menuFadePhase == MenuFadePhase::In) {
            menuFadeAlpha -= dt / kMenuFadeDuration;
            if (menuFadeAlpha <= 0.f) {
                menuFadeAlpha = 0.f;
                menuFadePhase = MenuFadePhase::None;
            }
        }
        gUiInputBlocked = (showOptions || showPauseMenu || teamModal != TeamModalMode::None || menuFadePhase != MenuFadePhase::None);
        hqToastT = std::max(0.f, hqToastT - dt);

        if (screen == Scr::Main) {
            const float s = std::min(1.f, std::min((sw - 40.f) / 1160.f, (sh - 120.f) / 520.f));
            const float gx = (sw - 640.f * s) * 0.5f;
            const float gy = std::max(72.f, sh * 0.5f - 240.f * s);
            if (texLogo.id) {
                float lw = static_cast<float>(texLogo.width) * s;
                float lh = static_cast<float>(texLogo.height) * s;
                float ly = std::max(18.f, sh * 0.07f);
                if (texLogoIsCustom && texLogo.width > 0 && texLogo.height > 0) {
                    lw = std::min(static_cast<float>(texLogo.width), 560.f) * s;
                    lh = lw * (static_cast<float>(texLogo.height) / static_cast<float>(texLogo.width));
                    ly = std::clamp(gy + 52.f * s - lh, 14.f, std::max(14.f, sh * 0.07f + 24.f));
                }
                DrawTexturePro(texLogo, {0, 0, static_cast<float>(texLogo.width), static_cast<float>(texLogo.height)},
                               {(sw - lw) * 0.5f, ly, lw, lh}, {0, 0}, 0.f, WHITE);
            } else {
                const char* t = "ROBOT ARENA 2";
                drawTextOutlined(t, static_cast<int>((sw - MeasureText(t, 44)) * 0.5f), 44, 44, WHITE);
            }
            auto drawPartTex = [](Texture2D tx, float x, float y, float w, float h) {
                if (tx.id) DrawTexturePro(tx, {0, 0, static_cast<float>(tx.width), static_cast<float>(tx.height)},
                                          {x, y, w, h}, {0, 0}, 0.f, WHITE);
            };
            // Exact mainmenu.gib sawback grp hierarchy (stretched cleanly to window edges if wider than 1280).
            const float ulRight = gx + 18.f * s, llRight = gx + 140.f * s;
            const float urLeft = gx + 592.f * s, lrLeft = gx + 640.f * s;
            drawPartTex(texSide1, gx + 18.f * s,  gy + 152.f * s, 112.f * s, 84.f * s);
            drawPartTex(texSide2, gx + 512.f * s, gy + 165.f * s, 80.f * s,  64.f * s);
            drawPartTex(texSide3, gx + 512.f * s, gy + 255.f * s, 128.f * s, 128.f * s);
            drawPartTex(texBarLL, std::min(-4.f, gx - 200.f * s), gy + 320.f * s, std::max(340.f * s, llRight + 4.f), 64.f * s);
            drawPartTex(texBarUL, std::min(-4.f, gx - 322.f * s), gy + 145.f * s, std::max(340.f * s, ulRight + 4.f), 64.f * s);
            if (texMainCard.id) {
                drawPartTex(texMainCard, gx + 68.f * s, gy + 64.f * s, 512.f * s, 440.f * s);
            } else {
                DrawRectangleRec({gx + 118.f * s, gy + 114.f * s, 412.f * s, 340.f * s}, Color{85, 90, 98, 240});
            }
            drawPartTex(texBarUR, urLeft, gy + 158.f * s, std::max(240.f * s, sw + 4.f - urLeft), 64.f * s);
            drawPartTex(texBarLR, lrLeft, gy + 265.f * s, std::max(190.f * s, sw + 4.f - lrLeft), 48.f * s);
            const float bw = 167.f * s, bh = 28.f * s, bx = gx + 236.f * s;
            if (uiRa2Button({bx, gy + 190.f * s, bw, bh}, "EXHIBITION", false, true, static_cast<int>(18 * s))) {
                beginMenuTransition([&]() {
                    refreshExhibitionRosters();
                    screen = Scr::Setup; setupTab = SetupTab::GameSettings; closeBotPicker();
                });
            }
            if (uiRa2Button({bx, gy + 268.f * s, bw, bh}, "TEAM HQ", false, true, static_cast<int>(18 * s))) {
                beginMenuTransition([&]() {
                    ensureTeamHqInit();
                    teamModal = TeamModalMode::None;
                    activeTextInputId = -1;
                    screen = Scr::TeamSelect;
                });
            }
            uiRa2Button({bx, gy + 346.f * s, bw, bh}, "MULTIPLAYER", false, false, static_cast<int>(18 * s));
            const int bnav = drawBottomNav(sw, sh, texGear, "Options", true, "Credits", false, "Quit", true);
            if (bnav == 0) openOptions(false);
            if (bnav == 2) quit = true;
        } else if (screen == Scr::Setup) {
            const char* hdr = "EXHIBITION MATCH";
            drawTextOutlined(hdr, static_cast<int>((sw - MeasureText(hdr, 24)) * 0.5f), 28, 24, WHITE);
            const float marginX = 36.f, tabW = 144.f, topY = 82.f;
            const Rectangle box{marginX + tabW + 18.f, topY, sw - (marginX + tabW + 18.f) - marginX, sh - topY - 96.f};
            if (uiRa2Button({marginX, topY + 8.f, tabW, 28.f}, "Game Settings", setupTab == SetupTab::GameSettings, true, 16)) {
                setupTab = SetupTab::GameSettings; closeBotPicker();
            }
            if (uiRa2Button({marginX, topY + 46.f, tabW, 28.f}, "Arena", setupTab == SetupTab::Arena, true, 16)) {
                setupTab = SetupTab::Arena; closeBotPicker();
            }
            if (uiRa2Button({marginX, topY + 84.f, tabW, 28.f}, "Robots", setupTab == SetupTab::Robots, true, 16)) {
                setupTab = SetupTab::Robots; closeBotPicker();
            }
            DrawRectangleRec(box, Color{20, 22, 26, 130});
            DrawRectangleLinesEx(box, 1.f, Color{155, 160, 168, 255});
            if (setupTab != SetupTab::Arena && activeTextInputId == kArenaSearchInputId) {
                activeTextInputId = -1;
            }

            if (setupTab == SetupTab::GameSettings) {
                const float areaX = box.x + 22.f, areaW = box.width - 44.f, areaY = box.y + 18.f;
                const float cardsH = std::max(220.f, box.height * 0.62f);
                const float gapX = 12.f, gapY = 12.f;
                const float cw = (areaW - gapX * 3.f) / 4.f;
                const float ch = (cardsH - gapY) / 2.f;
                static constexpr MatchType kModes[7] = {
                    MatchType::Deathmatch, MatchType::BattleRoyal, MatchType::TeamMatch,
                    MatchType::Tabletop, MatchType::KingOfTheHill, MatchType::Rumble, MatchType::Annihilator
                };
                for (int i = 0; i < 7; ++i) {
                    const int col = i % 4, row = i / 4;
                    const Rectangle card{areaX + col * (cw + gapX), areaY + row * (ch + gapY), cw, ch};
                    const bool sel = (matchType == kModes[i]);
                    const bool hov = !gUiInputBlocked && CheckCollisionPointRec(mouse, card);
                    if (i < 5 && texModeCard[i].id) {
                        const Color tint = sel ? WHITE : hov ? Color{235, 235, 245, 215} : Color{255, 255, 255, 115};
                        DrawTexturePro(texModeCard[i], {0, 0, static_cast<float>(texModeCard[i].width), static_cast<float>(texModeCard[i].height)},
                                       card, {0, 0}, 0.f, tint);
                    } else if (i == 5) {
                        const Color bg = sel ? Color{78, 32, 32, 235} : hov ? Color{54, 42, 46, 220} : Color{32, 34, 40, 200};
                        DrawRectangleRec(card, bg);
                        DrawRectangle(static_cast<int>(card.x) + 4, static_cast<int>(card.y) + 4,
                                      static_cast<int>(card.width) - 8, static_cast<int>(card.height) - 8, Color{0, 0, 0, 70});
                        const char* rt = "RUMBLE";
                        const char* rs1 = "Unlimited robots!";
                        const char* rs2 = TextFormat("Up to %d spawns", maxRumbleSpawns);
                        const char* rs3 = "(No graphic yet)";
                        drawTextOutlined(rt, static_cast<int>(card.x + (card.width - MeasureText(rt, 22)) * 0.5f),
                                         static_cast<int>(card.y + card.height * 0.22f), 22, sel ? GOLD : ORANGE);
                        drawTextOutlined(rs1, static_cast<int>(card.x + (card.width - MeasureText(rs1, 12)) * 0.5f),
                                         static_cast<int>(card.y + card.height * 0.50f), 12, sel ? WHITE : LIGHTGRAY);
                        drawTextOutlined(rs2, static_cast<int>(card.x + (card.width - MeasureText(rs2, 12)) * 0.5f),
                                         static_cast<int>(card.y + card.height * 0.66f), 12, SKYBLUE);
                        drawTextOutlined(rs3, static_cast<int>(card.x + (card.width - MeasureText(rs3, 10)) * 0.5f),
                                         static_cast<int>(card.y + card.height * 0.81f), 10, GRAY);
                    } else {
                        const Color bg = sel ? Color{68, 28, 78, 235} : hov ? Color{48, 36, 56, 220} : Color{30, 28, 40, 200};
                        DrawRectangleRec(card, bg);
                        DrawRectangle(static_cast<int>(card.x) + 4, static_cast<int>(card.y) + 4,
                                      static_cast<int>(card.width) - 8, static_cast<int>(card.height) - 8, Color{0, 0, 0, 70});
                        const char* rt = "ANNIHILATOR";
                        const char* rs1 = "6 bots, 1 cut per round";
                        const char* rs2 = "6 -> 5 -> 4 -> 3 -> 2 -> 1";
                        const char* rs3 = "Damage resets each round";
                        drawTextOutlined(rt, static_cast<int>(card.x + (card.width - MeasureText(rt, 21)) * 0.5f),
                                         static_cast<int>(card.y + card.height * 0.22f), 21, sel ? GOLD : Color{230, 145, 255, 255});
                        drawTextOutlined(rs1, static_cast<int>(card.x + (card.width - MeasureText(rs1, 12)) * 0.5f),
                                         static_cast<int>(card.y + card.height * 0.50f), 12, sel ? WHITE : LIGHTGRAY);
                        drawTextOutlined(rs2, static_cast<int>(card.x + (card.width - MeasureText(rs2, 12)) * 0.5f),
                                         static_cast<int>(card.y + card.height * 0.66f), 12, SKYBLUE);
                        drawTextOutlined(rs3, static_cast<int>(card.x + (card.width - MeasureText(rs3, 11)) * 0.5f),
                                         static_cast<int>(card.y + card.height * 0.81f), 11, Color{190, 195, 205, 220});
                    }
                    DrawRectangleLinesEx(card, sel ? 2.f : 1.f, sel ? Color{190, 175, 255, 255} : Color{90, 94, 102, 220});
                    if (hov && IsMouseButtonPressed(MOUSE_BUTTON_LEFT)) applyMatchType(kModes[i]);
                }

                const float sep1Y = areaY + cardsH + 18.f;
                DrawLine(static_cast<int>(areaX), static_cast<int>(sep1Y), static_cast<int>(areaX + areaW), static_cast<int>(sep1Y), Color{160, 165, 172, 200});
                const float wY = sep1Y + 14.f;
                drawTextOutlined("Weight class:", static_cast<int>(areaX), static_cast<int>(wY + 3.f), 16, WHITE);
                const Rectangle modeBtn{areaX + 122.f, wY, 74.f, 24.f};
                if (uiRa2Button(modeBtn, useWeight7 ? "8-Tier" : "Stock", true, true, 12)) {
                    useWeight7 = !useWeight7;
                    weightFilter = -1;
                    refreshRandoms();
                }
                float px = modeBtn.x + modeBtn.width + 8.f;
                float curY = wY;
                const float maxPx = areaX + areaW;
                if (useWeight7) {
                    int counts[10] = {};
                    for (const BotEntry& b : aiBots) {
                        if (!allowCheatbot2 && b.usesCheatbot2) continue;
                        ++counts[0];
                        const int k = entryClassKey(b, true);
                        if (k >= 0 && k < static_cast<int>(ra2::WeightTier7::Count)) ++counts[k + 1];
                    }
                    static constexpr int kW7Vals[10] = {-1, 0, 1, 2, 3, 4, 5, 6, 7, 8};
                    static constexpr const char* kW7Labels[10] = {"All", "Ant", "Beetle", "Light", "Mid", "Cruiser", "Heavy", "Super", "Giga", "Open"};
                    const float rowStartX = modeBtn.x;
                    for (int wi = 0; wi < 10; ++wi) {
                        const int cnt = counts[wi];
                        const bool hasBots = (wi == 0 || cnt > 0);
                        const char* lbl = TextFormat("%s(%d)", kW7Labels[wi], cnt);
                        const float pw = static_cast<float>(MeasureText(lbl, 11)) + 10.f;
                        if (px + pw > maxPx && px > rowStartX) {
                            px = rowStartX;
                            curY += 28.f;
                        }
                        const Rectangle wr{px, curY, pw, 24.f};
                        const bool wSel = (weightFilter == kW7Vals[wi]);
                        if (uiRa2Button(wr, lbl, wSel, hasBots, 11)) {
                            weightFilter = kW7Vals[wi];
                            refreshRandoms();
                        }
                        px += pw + 3.f;
                    }
                } else {
                    static constexpr int kWVals[4] = {-1, 0, 1, 2};
                    static constexpr const char* kWNames[4] = {"ALL CLASSES", "LIGHTWEIGHT", "MIDDLEWEIGHT", "HEAVYWEIGHT"};
                    for (int wi = 0; wi < 4; ++wi) {
                        const Rectangle wr{px, wY, 94.f, 24.f};
                        const bool wSel = (weightFilter == kWVals[wi]);
                        const bool wHov = !gUiInputBlocked && CheckCollisionPointRec(mouse, wr);
                        if (texWeightBtn[wi].id) {
                            const Color wt = wSel ? WHITE : wHov ? Color{225, 225, 235, 210} : Color{180, 180, 188, 130};
                            DrawTexturePro(texWeightBtn[wi], {0, 0, static_cast<float>(texWeightBtn[wi].width), static_cast<float>(texWeightBtn[wi].height)},
                                           wr, {0, 0}, 0.f, wt);
                            if (wSel) DrawRectangleLinesEx(wr, 2.f, Color{200, 195, 255, 255});
                            if (wHov && IsMouseButtonPressed(MOUSE_BUTTON_LEFT)) { weightFilter = kWVals[wi]; refreshRandoms(); }
                        } else {
                            if (uiRa2Button(wr, kWNames[wi], wSel, true, 12)) { weightFilter = kWVals[wi]; refreshRandoms(); }
                        }
                        px += 100.f;
                    }
                }

                const float sep2Y = (curY > wY) ? (curY + 30.f) : (wY + 42.f);
                DrawLine(static_cast<int>(areaX), static_cast<int>(sep2Y), static_cast<int>(areaX + areaW), static_cast<int>(sep2Y), Color{160, 165, 172, 200});
                const float optY = sep2Y + ((curY > wY) ? 12.f : 18.f);
                drawTextOutlined("Match Time:", static_cast<int>(areaX), static_cast<int>(optY + 4.f), 16, WHITE);
                if (uiRa2Button({areaX + 122.f, optY, 26.f, 26.f}, "<", false, true, 15)) timeLimitIdx = (timeLimitIdx + 8) % 9;
                if (uiRa2Button({areaX + 150.f, optY, 108.f, 26.f}, kTimeLabels[timeLimitIdx], false, true, 15)) timeLimitIdx = (timeLimitIdx + 1) % 9;
                if (uiRa2Button({areaX + 260.f, optY, 26.f, 26.f}, ">", false, true, 15)) timeLimitIdx = (timeLimitIdx + 1) % 9;

                const float cbY = optY + 36.f;
                const bool prevCb = allowCheatbot2;
                uiCheckbox({areaX, cbY, 220.f, 22.f}, "Allow Cheatbot2",
                           allowCheatbot2, texChkOn, texChkOff, 16);
                if (allowCheatbot2 != prevCb) {
                    refreshRandoms();
                }

                if (matchType == MatchType::Annihilator) {
                    const float rx = areaX + 330.f;
                    drawTextOutlined("Round Time Limit (lowest score cut at 0:00)",
                                     static_cast<int>(rx), static_cast<int>(optY + 6.f), 14, SKYBLUE);
                    drawTextOutlined("Clearance Radius:", static_cast<int>(rx), static_cast<int>(optY + 38.f), 16, WHITE);
                    const Rectangle cRect{rx + 152.f, optY + 34.f, std::max(140.f, areaX + areaW - (rx + 230.f)), 26.f};
                    if (uiIntSlider(cRect, rumbleClearanceTenths, kMinRumbleClearanceTenths, kMaxRumbleClearanceTenths, activeSliderId, 5, texSlider)) {
                        rumbleClearanceRadius = rumbleClearanceTenths * 0.1f;
                        rebuildRumbleSpawns();
                        clampRumbleSlots();
                    }
                    drawTextOutlined(TextFormat("%.1fm", rumbleClearanceRadius),
                                     static_cast<int>(cRect.x + cRect.width + 10.f), static_cast<int>(optY + 38.f), 16, SKYBLUE);
                } else if (matchType == MatchType::KingOfTheHill) {
                    const float rx = areaX + 340.f;
                    drawTextOutlined("Point Limit:", static_cast<int>(rx), static_cast<int>(optY + 4.f), 16, WHITE);
                    if (uiRa2Button({rx + 106.f, optY, 26.f, 26.f}, "<", false, true, 15)) kothLimitIdx = (kothLimitIdx + 4) % 5;
                    if (uiRa2Button({rx + 134.f, optY, 118.f, 26.f}, kKothLabels[kothLimitIdx], false, true, 15)) kothLimitIdx = (kothLimitIdx + 1) % 5;
                    if (uiRa2Button({rx + 254.f, optY, 26.f, 26.f}, ">", false, true, 15)) kothLimitIdx = (kothLimitIdx + 1) % 5;
                } else if (matchType == MatchType::Rumble || matchType == MatchType::Tabletop) {
                    const float rx = areaX + 330.f;
                    drawTextOutlined("Amount of Robots:", static_cast<int>(rx), static_cast<int>(optY + 4.f), 16, WHITE);
                    const Rectangle sRect{rx + 152.f, optY, std::max(140.f, areaX + areaW - (rx + 230.f)), 26.f};
                    if (uiIntSlider(sRect, rumbleCount, 2, maxRumbleSpawns, activeSliderId, 1, texSlider)) {
                        applyMatchType(matchType, true);
                    }
                    drawTextOutlined(TextFormat("%d / %d", rumbleCount, maxRumbleSpawns),
                                     static_cast<int>(sRect.x + sRect.width + 10.f), static_cast<int>(optY + 4.f), 16, GOLD);

                    const float optY2 = optY + 34.f;
                    drawTextOutlined("Clearance Radius:", static_cast<int>(rx), static_cast<int>(optY2 + 4.f), 16, WHITE);
                    const Rectangle cRect{sRect.x, optY2, sRect.width, 26.f};
                    if (uiIntSlider(cRect, rumbleClearanceTenths, kMinRumbleClearanceTenths, kMaxRumbleClearanceTenths, activeSliderId, 3, texSlider)) {
                        rumbleClearanceRadius = rumbleClearanceTenths * 0.1f;
                        rebuildRumbleSpawns();
                        clampRumbleSlots();
                    }
                    drawTextOutlined(TextFormat("%.1fm", rumbleClearanceRadius),
                                     static_cast<int>(cRect.x + cRect.width + 10.f), static_cast<int>(optY2 + 4.f), 16, SKYBLUE);
                }
            } else if (setupTab == SetupTab::Arena) {
                const auto aIndices = filteredArenaIndices(matchType);
                int curArenaIdx = -1;
                for (int i = 0; i < static_cast<int>(arenaEntries.size()); ++i)
                    if (samePath(arenaEntries[i].path, arenaPath)) { curArenaIdx = i; break; }
                const float padX = 24.f, padY = 26.f;
                const float listW = std::clamp(box.width * 0.36f, 240.f, 360.f);
                const bool hasArenaQuery = !arenaSearchQuery.empty();
                drawTextOutlined("Search:", static_cast<int>(box.x + padX), static_cast<int>(box.y + padY + 6.f), 14, LIGHTGRAY);
                const float searchX = box.x + padX + 58.f;
                const float searchW = std::max(80.f, listW - 58.f - (hasArenaQuery ? 28.f : 0.f));
                if (uiTextInput({searchX, box.y + padY, searchW, 26.f}, arenaSearchQuery, activeTextInputId,
                                kArenaSearchInputId, 48, "Filter arenas...", false, WHITE, 15, !gUiInputBlocked)) {
                    arenaScroll = 0.f;
                }
                if (hasArenaQuery && uiRa2Button({box.x + padX + listW - 24.f, box.y + padY, 24.f, 26.f}, "X", false, true, 14)) {
                    arenaSearchQuery.clear();
                    arenaScroll = 0.f;
                    activeTextInputId = kArenaSearchInputId;
                }
                std::vector<int> shownIndices;
                shownIndices.reserve(aIndices.size());
                for (int idx : aIndices) {
                    if (ra2::matchesArenaSearch(arenaEntries[idx], arenaSearchQuery)) shownIndices.push_back(idx);
                }
                const float listH = std::max(180.f, box.height - 169.f);
                const Rectangle listRect{box.x + padX, box.y + padY + 34.f, listW, listH};
                const int clickedA = uiArenaList(listRect, arenaEntries, shownIndices, curArenaIdx, arenaScroll);
                if (clickedA >= 0) setArena(clickedA);
                if (shownIndices.empty() && hasArenaQuery) {
                    drawTextOutlined("No matching arenas", static_cast<int>(listRect.x) + 12, static_cast<int>(listRect.y) + 12, 15, GRAY);
                }

                const bool prevHaz = hazardsEnabled;
                uiCheckbox({listRect.x, listRect.y + listRect.height + 16.f, 180.f, 22.f}, "Hazards enabled",
                           hazardsEnabled, texChkOn, texChkOff, 16);
                if (hazardsEnabled != prevHaz) { buildArenaNavAndSpawns(); clampRumbleSlots(); }
                if (hasArenaQuery) {
                    const char* cntTxt = TextFormat("%zu / %zu", shownIndices.size(), aIndices.size());
                    drawTextOutlined(cntTxt, static_cast<int>(listRect.x + listRect.width) - MeasureText(cntTxt, 14),
                                     static_cast<int>(listRect.y + listRect.height + 20.f), 14, SKYBLUE);
                }
                drawTextOutlined(TextFormat("Spawns: %zu stock | %d rumble cap", arena.stockStartPoints.size(), maxRumbleSpawns),
                                 static_cast<int>(listRect.x), static_cast<int>(listRect.y + listRect.height + 46.f), 14, LIGHTGRAY);

                const float pvX = listRect.x + listW + 28.f;
                const float pvW = std::max(220.f, box.x + box.width - padX - pvX);
                const float pvH = std::min(box.height - padY * 2.f, pvW * 0.72f);
                const Rectangle pvRect{pvX, box.y + padY, pvW, pvH};
                DrawRectangleRec(pvRect, Color{10, 12, 16, 255});
                Texture2D pvTex = texSampleArena;
                std::string desc;
                if (curArenaIdx >= 0 && curArenaIdx < static_cast<int>(arenaEntries.size())) {
                    if (!arenaEntries[curArenaIdx].previewPath.empty()) {
                        Texture2D loadedPv = loadTex(arenaEntries[curArenaIdx].previewPath).tex;
                        if (loadedPv.id) pvTex = loadedPv;
                    }
                    desc = arenaEntries[curArenaIdx].description;
                }
                if (pvTex.id) {
                    DrawTexturePro(pvTex, {0, 0, static_cast<float>(pvTex.width), static_cast<float>(pvTex.height)},
                                   pvRect, {0, 0}, 0.f, WHITE);
                }
                if (!desc.empty()) {
                    const Rectangle scrim{pvRect.x, pvRect.y + pvRect.height - 66.f, pvRect.width, 66.f};
                    DrawRectangleRec(scrim, Color{0, 0, 0, 165});
                    drawWrappedText(desc, {scrim.x + 10.f, scrim.y + 8.f, scrim.width - 20.f, scrim.height - 12.f}, 14, WHITE);
                }
                DrawRectangleLinesEx(pvRect, 1.f, Color{130, 134, 142, 255});
            } else {
                const float padX = 18.f, topBarY = box.y + 12.f;
                const char* modeTitle =
                    matchType == MatchType::Deathmatch ? "DEATHMATCH (1 vs 1)" :
                    matchType == MatchType::BattleRoyal ? "BATTLE ROYAL (Up to 4)" :
                    matchType == MatchType::TeamMatch ? "TEAM MATCH (2 vs 2)" :
                    matchType == MatchType::Tabletop ? "TABLETOP RUMBLE" :
                    matchType == MatchType::KingOfTheHill ? "KING OF THE HILL" :
                    matchType == MatchType::Annihilator ? "ANNIHILATOR (6 Competitors - 5 Rounds)" : "RUMBLE (Unlimited)";
                drawTextOutlined(modeTitle, static_cast<int>(box.x + padX), static_cast<int>(topBarY + 4.f), 17, GOLD);
                {
                    int nGpConn = 0;
                    int firstGp = -1;
                    for (int g = 0; g < 4; ++g) {
                        if (gpConnected[g]) {
                            ++nGpConn;
                            if (firstGp < 0) firstGp = g;
                        }
                    }
                    if (nGpConn > 0 && matchType != MatchType::Rumble && matchType != MatchType::Tabletop) {
                        const float titleW = static_cast<float>(MeasureText(modeTitle, 17));
                        const float gpX = box.x + padX + titleW + 18.f;
                        const float maxGpW = (box.x + box.width - 242.f) - gpX;
                        if (maxGpW > 120.f) {
                            std::string gpTxt = (nGpConn == 1)
                                ? ("Pad: " + gpNames[firstGp])
                                : TextFormat("Pads: %d connected", nGpConn);
                            drawTextOutlined(fitText(gpTxt, static_cast<int>(maxGpW), 14).c_str(),
                                             static_cast<int>(gpX), static_cast<int>(topBarY + 6.f), 14, Color{110, 235, 130, 255});
                        }
                    } else if (nGpConn > 0 && (matchType == MatchType::Rumble || matchType == MatchType::Tabletop)) {
                        drawTextOutlined(TextFormat("Pads: %d", nGpConn),
                                         static_cast<int>(box.x + box.width - 302.f), static_cast<int>(topBarY + 6.f), 13, Color{110, 235, 130, 255});
                    }
                }
                if (matchType == MatchType::Rumble || matchType == MatchType::Tabletop) {
                    const Rectangle sr{box.x + 210.f, topBarY + 2.f, 180.f, 24.f};
                    if (uiIntSlider(sr, rumbleCount, 2, maxRumbleSpawns, activeSliderId, 2, texSlider)) {
                        applyMatchType(matchType, true);
                    }
                    drawTextOutlined(TextFormat("%d / %d bots", rumbleCount, maxRumbleSpawns),
                                     static_cast<int>(sr.x + sr.width + 10.f), static_cast<int>(topBarY + 5.f), 15, WHITE);
                    if (box.width >= 980.f) {
                        const float cxLbl = sr.x + sr.width + 108.f;
                        const float crX = cxLbl + 82.f;
                        const float crW = std::clamp((box.x + box.width - 238.f - 54.f) - crX, 90.f, 150.f);
                        drawTextOutlined("Clearance:", static_cast<int>(cxLbl), static_cast<int>(topBarY + 5.f), 15, WHITE);
                        const Rectangle cr{crX, topBarY + 2.f, crW, 24.f};
                        if (uiIntSlider(cr, rumbleClearanceTenths, kMinRumbleClearanceTenths, kMaxRumbleClearanceTenths, activeSliderId, 4, texSlider)) {
                            rumbleClearanceRadius = rumbleClearanceTenths * 0.1f;
                            rebuildRumbleSpawns();
                            clampRumbleSlots();
                        }
                        drawTextOutlined(TextFormat("%.1fm", rumbleClearanceRadius),
                                         static_cast<int>(cr.x + cr.width + 8.f), static_cast<int>(topBarY + 5.f), 15, SKYBLUE);
                    }
                }
                const bool pickerOpen = (pick == PickMode::Bot || pick == PickMode::Custom || pick == PickMode::Teams) &&
                                        pickSlot >= 0 && pickSlot < static_cast<int>(slots.size());
                if (uiRa2Button({box.x + box.width - 230.f, topBarY, 74.f, 26.f},
                                robotRosterGrid ? "List" : "Grid", false, !pickerOpen, 14)) {
                    robotRosterGrid = !robotRosterGrid;
                    robotListScroll = 0.f;
                }
                if (uiRa2Button({box.x + box.width - 148.f, topBarY, 130.f, 26.f}, "Randomize All", false, !aiBots.empty(), 14)) {
                    for (size_t i = 0; i < slots.size(); ++i) {
                        if (slots[i].mode != 0) { slots[i].mode = 1; slots[i].path.clear(); }
                    }
                    for (size_t i = 0; i < slots.size(); ++i) {
                        if (slots[i].mode == 1) reroll(static_cast<int>(i), true);
                    }
                }
                if (!pickerOpen && (activeTextInputId == kBotSearchInputId || botSearchAutoFocus)) {
                    if (activeTextInputId == kBotSearchInputId) activeTextInputId = -1;
                    botSearchAutoFocus = false;
                }
                const float listW = pickerOpen ? (box.width * 0.49f) : (box.width - padX * 2.f);
                const Rectangle sView{box.x + padX, topBarY + 36.f, listW, box.height - 56.f};
                const bool rosterGridActive = robotRosterGrid && !pickerOpen;
                float totalH = 0.f;
                const float cardGap = 10.f;
                const int rCols = std::max(2, static_cast<int>((sView.width - 14.f + cardGap) / 192.f));
                const float cardW = std::floor((sView.width - 14.f - cardGap * static_cast<float>(rCols - 1)) / static_cast<float>(rCols));
                const float cardH = 208.f;
                const float rowH = 72.f;
                if (rosterGridActive) {
                    const size_t rRows = (slots.size() + static_cast<size_t>(rCols) - 1) / static_cast<size_t>(rCols);
                    totalH = static_cast<float>(rRows) * (cardH + cardGap);
                } else {
                    totalH = static_cast<float>(slots.size()) * rowH;
                }
                if (CheckCollisionPointRec(mouse, sView))
                    robotListScroll = std::clamp(robotListScroll - wheel * 48.f, 0.f, std::max(0.f, totalH - sView.height));
                BeginScissorMode(static_cast<int>(sView.x), static_cast<int>(sView.y), static_cast<int>(sView.width), static_cast<int>(sView.height));
                if (rosterGridActive) {
                    for (size_t i = 0; i < slots.size(); ++i) {
                        const int col = static_cast<int>(i % static_cast<size_t>(rCols));
                        const int row = static_cast<int>(i / static_cast<size_t>(rCols));
                        const float ry = sView.y + static_cast<float>(row) * (cardH + cardGap) - robotListScroll;
                        if (ry + cardH < sView.y || ry > sView.y + sView.height) continue;
                        const Rectangle card{sView.x + static_cast<float>(col) * (cardW + cardGap), ry, cardW, cardH};
                        DrawRectangleRec(card, Color{28, 32, 40, 215});
                        DrawRectangleLinesEx(card, 1.f, Color{92, 98, 110, 230});
                        Slot& s = slots[i];
                        float hx = card.x + 8.f;
                        const char* slotHdr = TextFormat("#%zu", i + 1);
                        drawTextOutlined(slotHdr, static_cast<int>(hx), static_cast<int>(card.y + 6.f), 14, SKYBLUE);
                        hx += MeasureText(slotHdr, 14) + 8.f;
                        if (matchType == MatchType::TeamMatch) {
                            const Rectangle tBtn{hx, card.y + 4.f, 54.f, 18.f};
                            const bool t0 = (s.team == 0);
                            DrawRectangleRec(tBtn, t0 ? Color{40, 75, 165, 240} : Color{165, 45, 45, 240});
                            DrawRectangleLinesEx(tBtn, 1.f, WHITE);
                            const char* tl = t0 ? "BLUE" : "RED";
                            DrawText(tl, static_cast<int>(tBtn.x + (tBtn.width - MeasureText(tl, 11)) * 0.5f), static_cast<int>(tBtn.y + 4.f), 11, WHITE);
                            if (!gUiInputBlocked && CheckCollisionPointRec(mouse, tBtn) && CheckCollisionPointRec(mouse, sView) && IsMouseButtonPressed(MOUSE_BUTTON_LEFT))
                                s.team = 1 - s.team;
                            hx += 60.f;
                        }
                        if (i < 4) {
                            const Rectangle hBtn{card.x + card.width - 62.f, card.y + 4.f, 54.f, 18.f};
                            const bool inSView = CheckCollisionPointRec(mouse, sView);
                            const char* srcLbl = ra2::input::inputSourceShortLabel(s.inputSource);
                            const bool isHum = ra2::input::isHumanSource(s.inputSource);
                            const bool clickedL = uiRa2Button(hBtn, srcLbl, isHum, inSView, 11);
                            const bool clickedR = !gUiInputBlocked && inSView && CheckCollisionPointRec(mouse, hBtn) && IsMouseButtonPressed(MOUSE_BUTTON_RIGHT);
                            if (isHum) {
                                DrawRectangleLinesEx(hBtn, 1.5f, playerAccentColor(static_cast<int>(i)));
                            }
                            if (clickedL || clickedR) {
                                const int dir = clickedR ? -1 : 1;
                                const auto nextSrc = ra2::input::cycleInputSource(s.inputSource, dir, gpConnected);
                                assignSlotInputSource(static_cast<int>(i), nextSrc);
                                slot0Ai = slots[0].isAi;
                            }
                        }
                        const float tSz = std::min(112.f, cardW - 24.f);
                        drawBotThumbBox({card.x + std::floor((cardW - tSz) * 0.5f), card.y + 26.f, tSz, tSz},
                                        s.path, texNoBot, s.mode == 0 || s.path.empty());
                        std::string bName = (s.mode == 0 || s.path.empty())
                            ? "(empty)"
                            : (s.displayName.empty() ? fs::path(s.path).stem().string() : s.displayName);
                        if (s.mode == 1 && !s.path.empty()) bName = "Rnd: " + bName;
                        const std::string nFit = fitText(bName, static_cast<int>(cardW) - 12, 14);
                        const int nw = MeasureText(nFit.c_str(), 14);
                        drawTextOutlined(nFit.c_str(), static_cast<int>(card.x + (cardW - static_cast<float>(nw)) * 0.5f),
                                         static_cast<int>(card.y + 26.f + tSz + 4.f), 14, s.mode == 0 ? GRAY : RAYWHITE);
                        if (s.mode != 0 && !s.path.empty()) {
                            const char* badge = (useWeight7 && s.displayTier7 >= 0)
                                ? (s.displayMassKg > 0.f ? TextFormat("%s %.0fkg", weightTier7Short(s.displayTier7), s.displayMassKg) : weightTier7Short(s.displayTier7))
                                : className(s.displayCls);
                            const Color bc = (useWeight7 && s.displayTier7 >= 0) ? tier7Color(s.displayTier7) : classColor(s.displayCls);
                            const int bw = MeasureText(badge, 12);
                            drawTextOutlined(badge, static_cast<int>(card.x + (cardW - static_cast<float>(bw)) * 0.5f),
                                             static_cast<int>(card.y + 26.f + tSz + 21.f), 12, bc);
                        }
                        const bool canEmpty = (matchType == MatchType::BattleRoyal || matchType == MatchType::KingOfTheHill) && i >= 2;
                        const int nBtns = canEmpty ? 5 : 4;
                        const float bGap = 4.f;
                        const float bW = (cardW - 12.f - static_cast<float>(nBtns - 1) * bGap) / static_cast<float>(nBtns);
                        float bx2 = card.x + 6.f;
                        const float by2 = card.y + cardH - 28.f;
                        if (canEmpty) {
                            if (uiRa2Button({bx2, by2, bW, 22.f}, "X", s.mode == 0, CheckCollisionPointRec(mouse, sView), 11)) {
                                s.mode = 0; s.path.clear(); syncSlotMeta(static_cast<int>(i));
                            }
                            bx2 += bW + bGap;
                        }
                        if (uiRa2Button({bx2, by2, bW, 22.f}, "Rnd", s.mode == 1, CheckCollisionPointRec(mouse, sView) && !aiBots.empty(), 11)) {
                            s.mode = 1; reroll(static_cast<int>(i), true);
                        }
                        bx2 += bW + bGap;
                        if (uiRa2Button({bx2, by2, bW, 22.f}, "Pick", s.mode == 2 || (pick == PickMode::Bot && pickSlot == static_cast<int>(i)),
                                        CheckCollisionPointRec(mouse, sView), 11)) {
                            openBotPicker(PickMode::Bot, static_cast<int>(i));
                        }
                        bx2 += bW + bGap;
                        if (uiRa2Button({bx2, by2, bW, 22.f}, "Cst", s.mode == 3 || (pick == PickMode::Custom && pickSlot == static_cast<int>(i)),
                                        CheckCollisionPointRec(mouse, sView) && !customBots.empty(), 11)) {
                            rescanCustomBots();
                            openBotPicker(PickMode::Custom, static_cast<int>(i));
                        }
                        bx2 += bW + bGap;
                        if (uiRa2Button({bx2, by2, bW, 22.f}, "Tm", s.mode == 4 || (pick == PickMode::Teams && pickSlot == static_cast<int>(i)),
                                        CheckCollisionPointRec(mouse, sView) && !teamHqBots.empty(), 11)) {
                            refreshTeamHqBots();
                            openBotPicker(PickMode::Teams, static_cast<int>(i));
                        }
                    }
                } else {
                    for (size_t i = 0; i < slots.size(); ++i) {
                        const float ry = sView.y + i * rowH - robotListScroll;
                        if (ry + rowH < sView.y || ry > sView.y + sView.height) continue;
                        const Rectangle row{sView.x, ry, sView.width - 12.f, rowH - 6.f};
                        DrawRectangleRec(row, Color{28, 32, 40, 210});
                        DrawRectangleLinesEx(row, 1.f, Color{92, 98, 110, 230});
                        Slot& s = slots[i];
                        drawBotThumbBox({row.x + 6.f, row.y + 4.f, 58.f, 58.f}, s.path, texNoBot, s.mode == 0 || s.path.empty());
                        float infoX = row.x + 72.f;
                        const char* slotHdr = TextFormat("#%zu", i + 1);
                        drawTextOutlined(slotHdr, static_cast<int>(infoX), static_cast<int>(row.y + 8.f), 15, SKYBLUE);
                        infoX += MeasureText(slotHdr, 15) + 10.f;
                        if (matchType == MatchType::TeamMatch) {
                            const Rectangle tBtn{infoX, row.y + 6.f, 78.f, 20.f};
                            const bool t0 = (s.team == 0);
                            DrawRectangleRec(tBtn, t0 ? Color{40, 75, 165, 240} : Color{165, 45, 45, 240});
                            DrawRectangleLinesEx(tBtn, 1.f, WHITE);
                            const char* tl = t0 ? "TEAM BLUE" : "TEAM RED";
                            DrawText(tl, static_cast<int>(tBtn.x + (tBtn.width - MeasureText(tl, 11)) * 0.5f), static_cast<int>(tBtn.y + 5.f), 11, WHITE);
                            if (!gUiInputBlocked && CheckCollisionPointRec(mouse, tBtn) && CheckCollisionPointRec(mouse, sView) && IsMouseButtonPressed(MOUSE_BUTTON_LEFT))
                                s.team = 1 - s.team;
                            infoX += 86.f;
                        }
                        if (i < 4) {
                            const Rectangle hBtn{infoX, row.y + 6.f, 64.f, 20.f};
                            const bool inSView = CheckCollisionPointRec(mouse, sView);
                            const char* srcLbl = ra2::input::inputSourceShortLabel(s.inputSource);
                            const bool isHum = ra2::input::isHumanSource(s.inputSource);
                            const bool clickedL = uiRa2Button(hBtn, srcLbl, isHum, inSView, 12);
                            const bool clickedR = !gUiInputBlocked && inSView && CheckCollisionPointRec(mouse, hBtn) && IsMouseButtonPressed(MOUSE_BUTTON_RIGHT);
                            if (isHum) {
                                DrawRectangleLinesEx(hBtn, 1.5f, playerAccentColor(static_cast<int>(i)));
                            }
                            if (clickedL || clickedR) {
                                const int dir = clickedR ? -1 : 1;
                                const auto nextSrc = ra2::input::cycleInputSource(s.inputSource, dir, gpConnected);
                                assignSlotInputSource(static_cast<int>(i), nextSrc);
                                slot0Ai = slots[0].isAi;
                            }
                            infoX += 72.f;
                        }
                        std::string bInfo = (s.mode == 0 || s.path.empty())
                            ? "(empty)"
                            : (s.displayName.empty() ? fs::path(s.path).stem().string() : s.displayName) +
                                  (useWeight7 && s.displayTier7 >= 0
                                       ? (s.displayMassKg > 0.f
                                              ? std::string(TextFormat("  [%s %.0fkg]", weightTier7Short(s.displayTier7), s.displayMassKg))
                                              : std::string(TextFormat("  [%s]", weightTier7Name(s.displayTier7))))
                                       : std::string(TextFormat("  [%s]", className(s.displayCls))));
                        if (s.mode == 1 && !s.path.empty()) bInfo = "Random: " + bInfo;
                        drawTextOutlined(fitText(bInfo, static_cast<int>(row.x + row.width - infoX - 8.f), 15).c_str(),
                                         static_cast<int>(infoX), static_cast<int>(row.y + 8.f), 15, s.mode == 0 ? GRAY : RAYWHITE);

                        const bool canEmpty = (matchType == MatchType::BattleRoyal || matchType == MatchType::KingOfTheHill) && i >= 2;
                        const int nBtns = canEmpty ? 5 : 4;
                        const float btnGap = 6.f;
                        const float btnW = (row.width - 82.f - (nBtns - 1) * btnGap) / nBtns;
                        const int btnFs = (nBtns >= 5) ? 12 : 13;
                        float bx2 = row.x + 72.f;
                        const float by2 = row.y + 34.f;
                        if (canEmpty) {
                            if (uiRa2Button({bx2, by2, btnW, 24.f}, "Empty", s.mode == 0, CheckCollisionPointRec(mouse, sView), btnFs)) {
                                s.mode = 0; s.path.clear(); syncSlotMeta(static_cast<int>(i));
                            }
                            bx2 += btnW + btnGap;
                        }
                        if (uiRa2Button({bx2, by2, btnW, 24.f}, "Random", s.mode == 1, CheckCollisionPointRec(mouse, sView) && !aiBots.empty(), btnFs)) {
                            s.mode = 1; reroll(static_cast<int>(i), true);
                        }
                        bx2 += btnW + btnGap;
                        if (uiRa2Button({bx2, by2, btnW, 24.f}, "Choose...", s.mode == 2 || (pick == PickMode::Bot && pickSlot == static_cast<int>(i)),
                                        CheckCollisionPointRec(mouse, sView), btnFs)) {
                            openBotPicker(PickMode::Bot, static_cast<int>(i));
                        }
                        bx2 += btnW + btnGap;
                        if (uiRa2Button({bx2, by2, btnW, 24.f}, "Custom", s.mode == 3 || (pick == PickMode::Custom && pickSlot == static_cast<int>(i)),
                                        CheckCollisionPointRec(mouse, sView) && !customBots.empty(), btnFs)) {
                            rescanCustomBots();
                            openBotPicker(PickMode::Custom, static_cast<int>(i));
                        }
                        bx2 += btnW + btnGap;
                        if (uiRa2Button({bx2, by2, btnW, 24.f}, "Teams", s.mode == 4 || (pick == PickMode::Teams && pickSlot == static_cast<int>(i)),
                                        CheckCollisionPointRec(mouse, sView) && !teamHqBots.empty(), btnFs)) {
                            refreshTeamHqBots();
                            openBotPicker(PickMode::Teams, static_cast<int>(i));
                        }
                    }
                }
                EndScissorMode();
                const float maxSc = std::max(0.f, totalH - sView.height);
                if (maxSc > 0.f) {
                    const Rectangle track{sView.x + sView.width - 8.f, sView.y, 6.f, sView.height};
                    const float thumbH = std::max(28.f, track.height * sView.height / totalH);
                    const float thumbY = track.y + (track.height - thumbH) * (robotListScroll / maxSc);
                    DrawRectangleRec(track, Color{24, 26, 32, 255});
                    DrawRectangleRec({track.x, thumbY, track.width, thumbH}, Color{110, 125, 160, 255});
                }

                if (pickerOpen) {
                    const Rectangle pRect{box.x + box.width * 0.51f, topBarY + 36.f, box.width * 0.49f - padX, box.height - 56.f};
                    DrawRectangleRec(pRect, Color{18, 22, 28, 240});
                    DrawRectangleLinesEx(pRect, 1.f, Color{90, 105, 130, 255});
                    if (botSearchAutoFocus && !gUiInputBlocked && !IsMouseButtonPressed(MOUSE_BUTTON_LEFT)) {
                        activeTextInputId = kBotSearchInputId;
                        botSearchAutoFocus = false;
                    }
                    const bool hasQuery = !botSearchQuery.empty();
                    drawTextOutlined("Search:", static_cast<int>(pRect.x) + 10, static_cast<int>(pRect.y) + 36, 14, LIGHTGRAY);
                    const float searchX = pRect.x + 68.f;
                    const float searchW = std::max(60.f, pRect.width - 78.f - (hasQuery ? 28.f : 0.f));
                    if (uiTextInput({searchX, pRect.y + 30.f, searchW, 26.f}, botSearchQuery, activeTextInputId,
                                    kBotSearchInputId, 48, "Bot or team name...", false, WHITE, 15, !gUiInputBlocked)) {
                        botScroll = 0.f;
                    }
                    if (hasQuery && uiRa2Button({pRect.x + pRect.width - 34.f, pRect.y + 30.f, 24.f, 26.f}, "X", false, true, 14)) {
                        botSearchQuery.clear();
                        botScroll = 0.f;
                        botSearchAutoFocus = true;
                    }
                    if (uiRa2Button({pRect.x + pRect.width - 66.f, pRect.y + 4.f, 56.f, 22.f},
                                    botPickerGrid ? "List" : "Grid", false, true, 12)) {
                        botPickerGrid = !botPickerGrid;
                        botScroll = 0.f;
                    }
                    const Rectangle listRect{pRect.x + 1.f, pRect.y + 62.f, pRect.width - 2.f, std::max(10.f, pRect.height - 64.f)};
                    if (pick == PickMode::Bot) {
                        const auto fBots = filteredBots(aiBots, weightFilter, useWeight7, allowCheatbot2);
                        std::vector<BotEntry> shown;
                        shown.reserve(fBots.size());
                        for (const BotEntry& b : fBots) {
                            const TeamInfo* ti = gAi.team(b.team);
                            const std::string grp = ti ? ti->name : "Other";
                            if (matchesBotSearch(b, botSearchQuery, grp)) shown.push_back(b);
                        }
                        drawTextOutlined(TextFormat("Choose bot for #%d (%zu)", pickSlot + 1, shown.size()),
                                         static_cast<int>(pRect.x) + 10, static_cast<int>(pRect.y) + 8, 16, SKYBLUE);
                        int c = uiBotList(listRect, nullptr, shown, botScroll,
                                          slots[pickSlot].path, assets, weightFilter, useWeight7, nullptr, false, texNoBot, botPickerGrid);
                        if (c >= 0) {
                            slots[pickSlot].mode = 2; slots[pickSlot].path = shown[c].path; syncSlotMeta(pickSlot);
                            closeBotPicker();
                        }
                    } else if (pick == PickMode::Custom) {
                        const auto fCustom = filteredBots(customBots, weightFilter, useWeight7, allowCheatbot2);
                        std::vector<BotEntry> shown;
                        shown.reserve(fCustom.size());
                        for (const BotEntry& b : fCustom) {
                            const std::string grp = (b.team == -2) ? "OpenRA2 Designs" : "Robot Designs";
                            if (matchesBotSearch(b, botSearchQuery, grp)) shown.push_back(b);
                        }
                        auto customHdr = [](int t, std::string& outName, std::string& outMotto, Texture2D& outLogo) {
                            outName = (t == -2) ? "OpenRA2 Designs" : "Robot Designs";
                            outMotto = (t == -2) ? "Exported from OpenRobotArena2" : "Stock & mod Robot Designs";
                            outLogo = {};
                        };
                        drawTextOutlined(TextFormat("Custom designs for #%d (%zu)", pickSlot + 1, shown.size()),
                                         static_cast<int>(pRect.x) + 10, static_cast<int>(pRect.y) + 8, 16, SKYBLUE);
                        int c = uiBotList(listRect, nullptr, shown, botScroll,
                                          slots[pickSlot].path, assets, -1, useWeight7, customHdr, false, texNoBot, botPickerGrid);
                        if (c >= 0) {
                            slots[pickSlot].mode = 3; slots[pickSlot].path = shown[c].path; syncSlotMeta(pickSlot);
                            closeBotPicker();
                        }
                    } else if (pick == PickMode::Teams) {
                        const auto fTeams = filteredBots(teamHqBots, weightFilter, useWeight7, allowCheatbot2);
                        const auto& tms = teamHqStore.teams();
                        std::vector<BotEntry> shown;
                        shown.reserve(fTeams.size());
                        for (const BotEntry& b : fTeams) {
                            const std::string grp = (b.team >= 0 && b.team < static_cast<int>(tms.size())) ? tms[b.team].name : "Team HQ";
                            if (matchesBotSearch(b, botSearchQuery, grp)) shown.push_back(b);
                        }
                        auto teamHdr = [&](int t, std::string& outName, std::string& outMotto, Texture2D& outLogo) {
                            const auto& tmsH = teamHqStore.teams();
                            if (t >= 0 && t < static_cast<int>(tmsH.size())) {
                                outName = tmsH[t].name;
                                outMotto = tmsH[t].motto;
                                const std::string lp = teamHqStore.resolveLogoPath(tmsH[t].logoFile, assets);
                                outLogo = lp.empty() ? Texture2D{} : loadTex(lp).tex;
                            } else {
                                outName = "Team HQ";
                                outMotto.clear();
                                outLogo = {};
                            }
                        };
                        drawTextOutlined(TextFormat("Team HQ robots for #%d (%zu)", pickSlot + 1, shown.size()),
                                         static_cast<int>(pRect.x) + 10, static_cast<int>(pRect.y) + 8, 16, SKYBLUE);
                        int c = uiBotList(listRect, nullptr, shown, botScroll,
                                          slots[pickSlot].path, assets, -1, useWeight7, teamHdr, false, texNoBot, botPickerGrid);
                        if (c >= 0) {
                            slots[pickSlot].mode = 4; slots[pickSlot].path = shown[c].path; syncSlotMeta(pickSlot);
                            closeBotPicker();
                        }
                    }
                }
                refreshRandoms();
            }

            bool anyBot = false;
            for (const Slot& s : slots) if (s.mode != 0 && !s.path.empty()) { anyBot = true; break; }
            {
                const Rectangle splitBtn{sw - marginX - 286.f, sh - 80.f, 168.f, 28.f};
                const char* splitLbl = TextFormat("Split: %s", ra2::split::splitScreenModeLabel(splitMode));
                const bool sClickL = uiRa2Button(splitBtn, splitLbl, splitMode != ra2::split::SplitScreenMode::Off, true, 14);
                const bool sClickR = !gUiInputBlocked && CheckCollisionPointRec(mouse, splitBtn) && IsMouseButtonPressed(MOUSE_BUTTON_RIGHT);
                if (sClickL || sClickR) {
                    splitMode = ra2::split::cycleSplitScreenMode(splitMode, sClickR ? -1 : 1);
                    ra2Cfg.splitScreen = ra2::split::splitScreenModeConfigName(splitMode);
                    ra2::saveRA2ConfigFile(cfgPath, ra2Cfg);
                }
            }
            if (uiRa2Button({sw - marginX - 110.f, sh - 80.f, 110.f, 28.f}, "Start Game", false, anyBot, 16)) {
                clampRumbleSlots();
                if (matchType == MatchType::Annihilator) {
                    startAnnihilatorTournament();
                } else {
                    loadAllActiveSlots();
                    startDrop();
                }
                screen = Scr::Match; applyDefaultCamera(); closeBotPicker();
            }
            const int bnav = drawBottomNav(sw, sh, texGear, "Options", true, "Main Menu", true, "Help", false);
            if (bnav == 0) openOptions(false);
            if (bnav == 1) beginMenuTransition([&]() { screen = Scr::Main; closeBotPicker(); });
        } else if (screen == Scr::TeamSelect) {
            ensureTeamHqInit();
            const float hdrW = 360.f, hdrH = 68.f;
            const Rectangle hdrRect{(sw - hdrW) * 0.5f, std::max(44.f, sh * 0.14f), hdrW, hdrH};
            DrawRectangleRec(hdrRect, Color{28, 30, 34, 210});
            DrawRectangleLinesEx(hdrRect, 1.f, Color{155, 160, 168, 255});
            if (texTeamIcon.id) {
                DrawTexturePro(texTeamIcon, {0, 0, static_cast<float>(texTeamIcon.width), static_cast<float>(texTeamIcon.height)},
                               {hdrRect.x + 14.f, hdrRect.y + 8.f, 52.f, 52.f}, {0, 0}, 0.f, WHITE);
            }
            const char* tHdr = "SELECT YOUR ROBOTICS TEAM";
            drawTextOutlined(tHdr, static_cast<int>(hdrRect.x + 78.f), static_cast<int>(hdrRect.y + (hdrH - 18.f) * 0.5f), 18, WHITE);

            const float listW = std::clamp(sw * 0.34f, 380.f, 480.f);
            const float listY = hdrRect.y + hdrH + 34.f;
            const float listH = std::clamp(sh - listY - 122.f, 240.f, 440.f);
            const Rectangle listRect{(sw - listW) * 0.5f, listY, listW, listH};
            DrawRectangleRec(listRect, Color{16, 18, 22, 185});
            DrawRectangleLinesEx(listRect, 1.f, Color{160, 165, 174, 255});

            const auto& teams = teamHqStore.teams();
            const float rowH = 74.f;
            const float totalH = static_cast<float>(teams.size()) * rowH;
            if (!gUiInputBlocked && CheckCollisionPointRec(mouse, listRect)) {
                teamListScroll = std::clamp(teamListScroll - wheel * 48.f, 0.f, std::max(0.f, totalH - listRect.height));
            }
            BeginScissorMode(static_cast<int>(listRect.x) + 1, static_cast<int>(listRect.y) + 1,
                             static_cast<int>(listRect.width) - 2, static_cast<int>(listRect.height) - 2);
            for (int ti = 0; ti < static_cast<int>(teams.size()); ++ti) {
                const float ry = listRect.y + ti * rowH - teamListScroll;
                if (ry + rowH < listRect.y || ry > listRect.y + listRect.height) continue;
                const Rectangle row{listRect.x + 2.f, ry + 2.f, listRect.width - 14.f, rowH - 4.f};
                const bool sel = (ti == selectedTeamIdx);
                const bool hov = !gUiInputBlocked && CheckCollisionPointRec(mouse, row) && CheckCollisionPointRec(mouse, listRect);
                DrawRectangleRec(row, sel ? Color{18, 20, 34, 245} : (hov ? Color{34, 38, 48, 230} : Color{22, 24, 28, 225}));
                DrawRectangleLinesEx(row, sel ? 2.f : 1.f, sel ? Color{95, 108, 220, 255} : Color{82, 86, 94, 210});
                const std::string lp = teamHqStore.resolveLogoPath(teams[ti].logoFile, assets);
                if (!lp.empty()) {
                    Texture2D lt = loadTex(lp).tex;
                    if (lt.id) {
                        DrawTexturePro(lt, {0, 0, static_cast<float>(lt.width), static_cast<float>(lt.height)},
                                       {row.x + 6.f, row.y + 4.f, 62.f, 62.f}, {0, 0}, 0.f, WHITE);
                    }
                } else {
                    DrawRectangle(static_cast<int>(row.x + 6.f), static_cast<int>(row.y + 4.f), 62, 62, Color{36, 38, 44, 255});
                }
                const int tx = static_cast<int>(row.x + 80.f);
                const int tw = static_cast<int>(row.width - 90.f);
                drawTextOutlined(fitText(teams[ti].name, tw, 18).c_str(), tx, static_cast<int>(row.y + 12.f), 18, WHITE);
                if (!teams[ti].motto.empty()) {
                    drawTextOutlined(fitText(teams[ti].motto, tw, 14).c_str(), tx, static_cast<int>(row.y + 38.f), 14, LIGHTGRAY);
                }
                if (hov && IsMouseButtonPressed(MOUSE_BUTTON_LEFT)) {
                    const double now = GetTime();
                    playUiClick();
                    if (lastTeamClickIdx == ti && (now - lastTeamClickT) < 0.35) {
                        selectedTeamIdx = ti;
                        lastTeamClickIdx = -1;
                        beginMenuTransition([&]() {
                            refreshHqSlotViews();
                            hqSelectedSlot = 0;
                            screen = Scr::TeamHQ;
                        });
                    } else {
                        selectedTeamIdx = ti;
                        lastTeamClickIdx = ti;
                        lastTeamClickT = now;
                    }
                }
            }
            EndScissorMode();
            const float maxTs = std::max(0.f, totalH - listRect.height);
            if (maxTs > 0.f) {
                const Rectangle track{listRect.x + listRect.width - 9.f, listRect.y + 2.f, 6.f, listRect.height - 4.f};
                const float thumbH = std::max(26.f, track.height * listRect.height / totalH);
                const float thumbY = track.y + (track.height - thumbH) * (teamListScroll / maxTs);
                DrawRectangleRec(track, Color{24, 26, 32, 255});
                DrawRectangleRec({track.x, thumbY, track.width, thumbH}, Color{110, 120, 145, 255});
            }

            const float btnY = listRect.y + listRect.height + 16.f;
            if (uiRa2Button({listRect.x, btnY, 96.f, 26.f}, "New Team", false, true, 14)) {
                modalTeamName.clear();
                modalTeamMotto.clear();
                modalTeamLogo = teamLogos.empty() ? "orange_skull.bmp" : teamLogos[0].filename;
                modalLogoScroll = 0.f;
                activeTextInputId = 1;
                teamModal = TeamModalMode::NewTeam;
            }
            if (uiRa2Button({listRect.x + 106.f, btnY, 102.f, 26.f}, "Delete Team", false, !teams.empty(), 14)) {
                teamModal = TeamModalMode::DeleteTeam;
            }
            if (uiRa2Button({listRect.x + listRect.width - 92.f, btnY, 92.f, 26.f}, "Continue", false, !teams.empty(), 14)) {
                beginMenuTransition([&]() {
                    refreshHqSlotViews();
                    hqSelectedSlot = 0;
                    screen = Scr::TeamHQ;
                });
            }
            const int bnav = drawBottomNav(sw, sh, texGear, "Options", true, "Main Menu", true, "Help", false);
            if (bnav == 0) openOptions(false);
            if (bnav == 1) beginMenuTransition([&]() { screen = Scr::Main; teamModal = TeamModalMode::None; activeTextInputId = -1; });
        } else if (screen == Scr::TeamHQ) {
            ensureTeamHqInit();
            const auto& teams = teamHqStore.teams();
            if (teams.empty()) {
                screen = Scr::TeamSelect;
            } else {
                const auto& curTeam = teams[selectedTeamIdx];
                const float marginX = 36.f;
                const float logoSz = std::clamp(sw * 0.165f, 148.f, 184.f);
                const float leftX = marginX + 24.f;
                const float topY = 38.f;
                const Rectangle logoBox{leftX, topY, logoSz, logoSz};
                DrawRectangleRec(logoBox, Color{6, 8, 10, 255});
                const std::string curLogoPath = teamHqStore.resolveLogoPath(curTeam.logoFile, assets);
                if (!curLogoPath.empty()) {
                    Texture2D lt = loadTex(curLogoPath).tex;
                    if (lt.id) {
                        DrawTexturePro(lt, {0, 0, static_cast<float>(lt.width), static_cast<float>(lt.height)},
                                       logoBox, {0, 0}, 0.f, WHITE);
                    }
                }
                DrawRectangleLinesEx(logoBox, 1.f, Color{180, 184, 192, 255});

                const float rightX = logoBox.x + logoBox.width + 36.f;
                const float rightW = std::max(460.f, sw - rightX - marginX);
                const Rectangle hdrBox{rightX, topY, rightW, logoSz};
                DrawRectangleRec(hdrBox, Color{42, 44, 48, 145});
                DrawRectangleLinesEx(hdrBox, 1.f, Color{170, 174, 182, 240});
                drawTextOutlined("TEAM HQ", static_cast<int>(hdrBox.x + 12.f), static_cast<int>(hdrBox.y + 10.f), 14, LIGHTGRAY);
                if (uiRa2Button({hdrBox.x + hdrBox.width - 90.f, hdrBox.y + 6.f, 80.f, 22.f}, "Edit Team", false, true, 13)) {
                    modalTeamName = curTeam.name;
                    if (static_cast<int>(modalTeamName.size()) > ra2::kMaxTeamNameLen) modalTeamName.resize(ra2::kMaxTeamNameLen);
                    modalTeamMotto = curTeam.motto;
                    if (static_cast<int>(modalTeamMotto.size()) > ra2::kMaxTeamMottoLen) modalTeamMotto.resize(ra2::kMaxTeamMottoLen);
                    modalTeamLogo = curTeam.logoFile;
                    modalLogoScroll = 0.f;
                    activeTextInputId = 1;
                    teamModal = TeamModalMode::EditTeam;
                }
                drawTextOutlined(fitText(curTeam.name, static_cast<int>(hdrBox.width - 110.f), 26).c_str(),
                                 static_cast<int>(hdrBox.x + 12.f), static_cast<int>(hdrBox.y + 34.f), 26, WHITE);
                if (!curTeam.motto.empty()) {
                    drawWrappedText(curTeam.motto, {hdrBox.x + 12.f, hdrBox.y + 70.f, hdrBox.width - 24.f, 62.f}, 16, Color{225, 228, 234, 255});
                }
                DrawRectangle(static_cast<int>(hdrBox.x + 12.f), static_cast<int>(hdrBox.y + hdrBox.height - 28.f), 54, 18, Color{155, 28, 28, 235});
                DrawText("KILLS:", static_cast<int>(hdrBox.x + 17.f), static_cast<int>(hdrBox.y + hdrBox.height - 25.f), 12, WHITE);
                drawTextOutlined(TextFormat("%d", curTeam.kills), static_cast<int>(hdrBox.x + 74.f),
                                 static_cast<int>(hdrBox.y + hdrBox.height - 27.f), 16, WHITE);

                const float navW = 132.f;
                const float navX = logoBox.x + (logoBox.width - navW) * 0.5f;
                const float navY = logoBox.y + logoBox.height + 54.f;
                uiRa2Button({navX, navY, navW, 28.f}, "Robot Inventory", true, true, 14);
                uiRa2Button({navX, navY + 34.f, navW, 28.f}, "League Standings", false, false, 14);
                uiRa2Button({navX, navY + 68.f, navW, 28.f}, "Event Schedule", false, false, 14);
                uiRa2Button({navX, navY + 102.f, navW, 28.f}, "Team History", false, false, 14);
                if (uiRa2Button({navX - 6.f, sh - 108.f, navW + 12.f, 26.f}, "Select Different Team", false, true, 13)) {
                    beginMenuTransition([&]() { screen = Scr::TeamSelect; teamModal = TeamModalMode::None; });
                }

                const float invY = hdrBox.y + hdrBox.height + 28.f;
                const float invH = std::max(280.f, sh - invY - 76.f);
                const Rectangle invBox{rightX, invY, rightW, invH};
                DrawRectangleRec(invBox, Color{16, 18, 22, 230});
                DrawRectangleLinesEx(invBox, 1.f, Color{170, 174, 182, 240});

                const float footH = 44.f;
                const float gridH = std::max(210.f, invH - footH - 8.f);
                const float cellW = (rightW - 12.f) * 0.5f;
                const float cellH = gridH / 3.f;
                for (int s = 0; s < 6; ++s) {
                    const int col = s / 3;
                    const int row = s % 3;
                    const Rectangle cell{invBox.x + 6.f + col * cellW, invBox.y + 6.f + row * cellH, cellW - 4.f, cellH - 4.f};
                    const bool sel = (s == hqSelectedSlot);
                    const bool hov = !gUiInputBlocked && CheckCollisionPointRec(mouse, cell);
                    DrawRectangleRec(cell, sel ? Color{36, 40, 62, 240} : (hov ? Color{30, 32, 40, 235} : Color{20, 22, 26, 235}));
                    DrawRectangleLinesEx(cell, sel ? 2.f : 1.f, sel ? Color{140, 130, 235, 255} : Color{56, 60, 68, 220});

                    const float thSz = std::min(cell.height - 10.f, 118.f);
                    const Rectangle thRect{cell.x + 6.f, cell.y + (cell.height - thSz) * 0.5f, thSz, thSz};
                    const auto& sv = hqSlotViews[s];
                    if (sv.occupied && sv.thumbTex.id) {
                        DrawTexturePro(sv.thumbTex, {0, 0, static_cast<float>(sv.thumbTex.width), static_cast<float>(sv.thumbTex.height)},
                                       thRect, {0, 0}, 0.f, WHITE);
                    } else if (texNoBot.id) {
                        DrawTexturePro(texNoBot, {0, 0, static_cast<float>(texNoBot.width), static_cast<float>(texNoBot.height)},
                                       thRect, {0, 0}, 0.f, sv.occupied ? WHITE : Color{180, 180, 185, 210});
                    } else {
                        DrawRectangleRec(thRect, Color{10, 12, 14, 255});
                    }
                    DrawRectangleLinesEx(thRect, 1.f, Color{64, 68, 76, 220});

                    const int tx = static_cast<int>(thRect.x + thRect.width + 16.f);
                    const int tw = static_cast<int>(cell.x + cell.width - tx - 10.f);
                    if (sv.occupied) {
                        const std::string dispName = sv.name.empty() ? "Unnamed Robot" : sv.name;
                        drawTextOutlined(fitText(dispName, tw, 17).c_str(), tx, static_cast<int>(cell.y + cell.height * 0.28f), 17, WHITE);
                        const std::string clsLine = sv.hasChassisMesh
                            ? (useWeight7
                                   ? std::string(TextFormat("%s (%.1f kg)", weightTier7Name(sv.tier7), sv.massKg))
                                   : std::string(TextFormat("%s (%.1f kg)", stockWeightName(sv.stockClass), sv.massKg)))
                            : "Blank Robot (0.0 kg)";
                        DrawText(fitText(clsLine, tw, 14).c_str(), tx, static_cast<int>(cell.y + cell.height * 0.56f), 14,
                                 sv.hasChassisMesh ? Color{225, 72, 72, 255} : Color{170, 176, 186, 230});
                    } else {
                        DrawText("New Robot", tx, static_cast<int>(cell.y + cell.height * 0.34f), 16, Color{150, 155, 165, 235});
                    }
                    if (hov && IsMouseButtonPressed(MOUSE_BUTTON_LEFT)) {
                        const double now = GetTime();
                        playUiClick();
                        if (lastHqSlotClickIdx == s && (now - lastHqSlotClickT) < 0.35) {
                            hqSelectedSlot = s;
                            lastHqSlotClickIdx = -1;
                            if (teamHqStore.ensureBlankBotInSlot(selectedTeamIdx, hqSelectedSlot)) {
                                beginMenuTransition([&]() {
                                    refreshHqSlotViews();
                                    loadWorkshopBot(teamHqStore.botSlotPath(selectedTeamIdx, hqSelectedSlot).string(),
                                                    selectedTeamIdx, hqSelectedSlot);
                                    screen = Scr::Workshop;
                                });
                            }
                        } else {
                            hqSelectedSlot = s;
                            lastHqSlotClickIdx = s;
                            lastHqSlotClickT = now;
                        }
                    }
                }

                const bool slotOccupied = hqSlotViews[hqSelectedSlot].occupied;
                const float fby = invBox.y + invBox.height - footH + 8.f;
                if (uiRa2Button({invBox.x + 10.f, fby, 96.f, 28.f}, "Export Bot", false, slotOccupied, 14)) {
                    fs::path outP;
                    if (teamHqStore.exportBotFromSlot(selectedTeamIdx, hqSelectedSlot, exeDir / "OpenRA2_Designs", outP)) {
                        rescanCustomBots();
                        showHqToast("Exported: " + outP.filename().string());
                    } else {
                        showHqToast("Export failed");
                    }
                }
                if (uiRa2Button({invBox.x + 114.f, fby, 96.f, 28.f}, "Import Bot", false, true, 14)) {
                    scanImportCandidates();
                    teamModal = TeamModalMode::ImportBot;
                }
                if (uiRa2Button({invBox.x + 218.f, fby, 96.f, 28.f}, "Scrap Bot", false, slotOccupied, 14)) {
                    teamModal = TeamModalMode::ScrapBot;
                }
                if (uiRa2Button({invBox.x + invBox.width - 122.f, fby, 112.f, 28.f}, "WORKSHOP", false, true, 14)) {
                    if (teamHqStore.ensureBlankBotInSlot(selectedTeamIdx, hqSelectedSlot)) {
                        beginMenuTransition([&]() {
                            refreshHqSlotViews();
                            loadWorkshopBot(teamHqStore.botSlotPath(selectedTeamIdx, hqSelectedSlot).string(),
                                            selectedTeamIdx, hqSelectedSlot);
                            screen = Scr::Workshop;
                        });
                    }
                }
            }
            const int bnav = drawBottomNav(sw, sh, texGear, "Options", true, "Main Menu", true, "Help", false);
            if (bnav == 0) openOptions(false);
            if (bnav == 1) beginMenuTransition([&]() { screen = Scr::Main; teamModal = TeamModalMode::None; activeTextInputId = -1; });
        } else if (screen == Scr::Workshop) {
            if (ws.tab == WorkshopState::Tab::TestRobot || ws.testActive) stopWorkshopWiringAudio();
            const float wsAngleStep = ws.angleLock10 ? ra2::chassis::kAngleLockStepDeg : ra2::chassis::kFreeAngleStepDeg;
            const bool wsPrevBlocked = gUiInputBlocked;
            if (ws.confirmClearCompsModal || ws.confirmAutoWireModal || ws.wireCtrlModalOpen || ws.wireConnModalOpen ||
                ws.paintExportModalOpen || ws.paintImportModalOpen) gUiInputBlocked = true;
            if (uiRa2Button({24.f, 16.f, 108.f, 26.f}, "Back to HQ", false, true, 14)) {
                stopWorkshopWiringAudio();
                beginMenuTransition([&]() {
                    if (ws.testActive) exitTestRobot();
                    activeTextInputId = -1;
                    saveWorkshopOverviewIfDirty();
                    refreshHqSlotViews();
                    screen = Scr::TeamHQ;
                });
            }
            const char* wHdr = "ROBOT WORKSHOP";
            drawTextOutlined(wHdr, static_cast<int>((sw - MeasureText(wHdr, 24)) * 0.5f), 20, 24, WHITE);

            const float tabY = 76.f, tabH = 28.f;
            static constexpr const char* kWsTabs[6] = {"Overview", "Chassis", "Components", "Wiring", "Paint Shop", "Test Robot"};
            const float tabW = 104.f, tabGap = 6.f;
            const float tabsTotalW = tabW * 6.f + tabGap * 5.f;
            const float tabsStartX = (sw - tabsTotalW) * 0.5f;
            if (texCrossingWires.id) {
                const float tw = static_cast<float>(texCrossingWires.width);
                const float th = static_cast<float>(texCrossingWires.height);
                const float tileH = 32.f;
                const float tileW = std::max(1.f, tw * (tileH / std::max(1.f, th)));
                int tileIdx = 0;
                for (float x = 0.f; x < sw; x += tileW, ++tileIdx) {
                    const Rectangle src = (tileIdx % 2 == 0)
                        ? Rectangle{0.f, 0.f, tw, th}
                        : Rectangle{0.f, 0.f, -tw, th};
                    DrawTexturePro(texCrossingWires, src, {x, tabY - 2.f, tileW, tileH}, {0.f, 0.f}, 0.f, WHITE);
                }
            } else {
                DrawLine(static_cast<int>(tabsStartX - 180.f), static_cast<int>(tabY + tabH * 0.5f),
                         static_cast<int>(tabsStartX + tabsTotalW + 180.f), static_cast<int>(tabY + tabH * 0.5f),
                         Color{200, 45, 45, 220});
            }
            const bool wsHasControlBoard = ra2::wiring::botHasControlBoard(ws.loadedBot);
            if (ws.tab == WorkshopState::Tab::Wiring && (!ws.hasGeometry || !wsHasControlBoard)) {
                ws.tab = ws.hasGeometry ? WorkshopState::Tab::Components : WorkshopState::Tab::Chassis;
            }
            for (int ti = 0; ti < 6; ++ti) {
                const bool tabEnabled = (ti == 0 || ti == 1 || (ti == 2 && ws.hasGeometry) ||
                                         (ti == 3 && ws.hasGeometry && wsHasControlBoard) ||
                                         (ti == 4 && ws.hasGeometry) ||
                                         (ti == 5 && ws.hasGeometry));
                const bool tabSelected = (ti == 0 && ws.tab == WorkshopState::Tab::Overview) ||
                                         (ti == 1 && ws.tab == WorkshopState::Tab::Chassis) ||
                                         (ti == 2 && ws.tab == WorkshopState::Tab::Components) ||
                                         (ti == 3 && ws.tab == WorkshopState::Tab::Wiring) ||
                                         (ti == 4 && ws.tab == WorkshopState::Tab::PaintShop) ||
                                         (ti == 5 && ws.tab == WorkshopState::Tab::TestRobot);
                if (uiRa2Button({tabsStartX + ti * (tabW + tabGap), tabY, tabW, tabH}, kWsTabs[ti], tabSelected, tabEnabled, 14)) {
                    activeTextInputId = -1;
                    ws.chassisSub = WorkshopState::ChassisSub::Main;
                    ws.compStyleDropdownOpen = false;
                    ws.compStyleScroll = 0.f;
                    ws.compStyleScrollDrag = false;
                    ws.compStripDragging = false;
                    ws.placingActive = false;
                    ws.placeHasPos = false;
                    ws.placeSnapHostSlot = -1;
                    ws.placeHasCandidate = false;
                    ws.gizmoHoverAxis = WorkshopState::GizmoAxis::None;
                    ws.gizmoActiveAxis = WorkshopState::GizmoAxis::None;
                    ws.gizmoPreview = {};
                    ws.compEditSyncedIdx = -1;
                    ws.wireDragging = false;
                    ws.wireDragFromIdx = -1;
                    ws.wireHoverComp = -1;
                    ws.paintEffectDropOpen = false;
                    ws.paintHoverPanel = -1;
                    if (ws.paintPreviewActive) {
                        uploadPaintCanvasToGpu(ws.paintCanvas);
                        ws.paintPreviewActive = false;
                    }
                    if (ti == 5) {
                        ws.wirePreviewSwitch.clear();
                        ws.wirePreviewSignals.clear();
                        ws.wirePreviewPose.reset();
                        stopWorkshopWiringAudio();
                    }
                    if (ws.burstPreviewEnd) {
                        ws.burstPreviewEnd = false;
                        rebuildWorkshopGpuFromBot(false);
                    }
                    if (ti != 5 && ws.testActive) {
                        exitTestRobot();
                    }
                    if (ti == 0) ws.tab = WorkshopState::Tab::Overview;
                    else if (ti == 1) ws.tab = WorkshopState::Tab::Chassis;
                    else if (ti == 2) {
                        ws.tab = WorkshopState::Tab::Components;
                        // Auto-select first item in active category if nothing selected yet.
                        if (ws.compStripSel < 0) {
                            const auto items = catalog.catalogItemsForCategory(ws.compCat, ws.cheatbotUnlocked);
                            if (!items.empty()) {
                                ws.compStripSel = 0;
                                ws.compStyleIdx = 0;
                                loadComponentPreview(items[0].canonicalFile, false);
                            }
                        }
                    } else if (ti == 3) {
                        ws.tab = WorkshopState::Tab::Wiring;
                        if (ws.wireSelCtrl < 0 || ws.wireSelCtrl >= static_cast<int>(ws.loadedBot.controls.size())) {
                            ws.wireSelCtrl = ws.loadedBot.controls.empty() ? -1 : 0;
                        }
                    } else if (ti == 4) {
                        ws.tab = WorkshopState::Tab::PaintShop;
                        if (ws.paintPanels.uvPolys.empty() && ws.hasGeometry) {
                            initWorkshopPaintState(false);
                        }
                    } else if (ti == 5) {
                        ws.tab = WorkshopState::Tab::TestRobot;
                        if (!ws.testActive) {
                            enterTestRobot(ws.testObstacleIdx);
                        }
                    }
                }
            }

            const bool inStructureDesign = (ws.tab == WorkshopState::Tab::Chassis &&
                                            (ws.chassisSub == WorkshopState::ChassisSub::Structure1 ||
                                             ws.chassisSub == WorkshopState::ChassisSub::Structure2));
            const bool inComponentsTab = (ws.tab == WorkshopState::Tab::Components);
            const bool inWiringTab = (ws.tab == WorkshopState::Tab::Wiring);
            const bool inPaintShopTab = (ws.tab == WorkshopState::Tab::PaintShop);
            const bool inTestRobotTab = (ws.tab == WorkshopState::Tab::TestRobot);
            if (ws.paintStatusT > 0.f) {
                ws.paintStatusT = std::max(0.f, ws.paintStatusT - dt);
                if (ws.paintStatusT <= 0.f) ws.paintStatusMsg.clear();
            }
            if (ws.compAlertT > 0.f) {
                ws.compAlertT = std::max(0.f, ws.compAlertT - dt);
                if (ws.compAlertT <= 0.f) ws.compAlertMsg.clear();
            }

            if (inTestRobotTab) {
                const int targetRtW = std::max(64, static_cast<int>(testVpRect.width));
                const int targetRtH = std::max(64, static_cast<int>(testVpRect.height));
                if (!headless && (ws.testRt.id == 0 || ws.testRtW != targetRtW || ws.testRtH != targetRtH)) {
                    if (ws.testRt.id != 0) UnloadRenderTexture(ws.testRt);
                    ws.testRt = LoadRenderTexture(targetRtW, targetRtH);
                    ws.testRtW = targetRtW;
                    ws.testRtH = targetRtH;
                }
                if (!headless && ws.testRt.id != 0 && ws.testActive) {
                    BeginTextureMode(ws.testRt);
                    renderLiveArena3D(cam);
                    EndTextureMode();
                    DrawTexturePro(ws.testRt.texture,
                                   {0.f, 0.f, static_cast<float>(ws.testRt.texture.width), -static_cast<float>(ws.testRt.texture.height)},
                                   testVpRect, {0.f, 0.f}, 0.f, WHITE);
                } else {
                    DrawRectangleRec(testVpRect, Color{28, 32, 40, 255});
                }
                DrawRectangleLinesEx(testVpRect, 1.f, Color{18, 20, 24, 255});

                // Top-left Obstacles selector matching stock RA2 Test Robot screen.
                const float ox = testVpRect.x + 12.f;
                float oy = testVpRect.y + 12.f;
                drawTextOutlined("Obstacles:", static_cast<int>(ox), static_cast<int>(oy), 17, WHITE);
                oy += 26.f;
                for (int oi = 0; oi < 6; ++oi) {
                    if (uiRa2Button({ox, oy, 96.f, 24.f}, kTestObstacles[oi].label, ws.testObstacleIdx == oi, true, 14)) {
                        enterTestRobot(oi);
                    }
                    oy += 30.f;
                }
                oy += 10.f;
                if (uiRa2Button({ox, oy, 96.f, 24.f}, "RESET", false, true, 14)) {
                    enterTestRobot(ws.testObstacleIdx);
                }

                // Top-right status meter (POINTS: N/A), laid out from UI/common/statusmeters.gib.
                if (texStatusMeter.id) {
                    const float mScale = std::clamp(sh / 540.f, 1.15f, 1.45f);
                    const float mcW = statusLayout.width * mScale;
                    const float cx = std::floor(testVpRect.x + testVpRect.width - mcW - 12.f);
                    const float cy = std::floor(testVpRect.y + 10.f);
                    const auto pwr = physics ? physics->botPowerStatus(0)
                                             : ra2::sim::PhysicsWorld::BotPowerStatus{};
                    const float elecFrac = (pwr.hasBattery && pwr.elecMaxCharge > 0.f)
                                               ? std::clamp(pwr.elecCharge / pwr.elecMaxCharge, 0.f, 1.f)
                                               : 0.f;
                    const float airFrac = (pwr.hasAirTank && pwr.airMaxCharge > 0.f)
                                              ? std::clamp(pwr.airCharge / pwr.airMaxCharge, 0.f, 1.f)
                                              : 0.f;
                    drawStatusMeterCard(cx, cy, mScale, ws.name, "N/A", elecFrac, airFrac,
                                        sim.empty() ? nullptr : &sim[0].combat, false, nullptr);
                }

                // Subtle bottom-left camera hint (+ notice if no controls wired / gamepad active).
                const float hintY = testVpRect.y + testVpRect.height - 20.f;
                drawTextOutlined("Drag: Orbit  |  Wheel: Zoom",
                                 static_cast<int>(testVpRect.x + 12.f), static_cast<int>(hintY), 12, Color{220, 224, 232, 230});
                if (gpConnected[0]) {
                    drawTextOutlined("Gamepad 1 active (LS drive, RT/A/X weapons)",
                                     static_cast<int>(testVpRect.x + 190.f), static_cast<int>(hintY), 12, Color{110, 235, 130, 255});
                }
                if (ws.loadedBot.controls.empty()) {
                    drawTextOutlined("No controls wired - open the Wiring tab to bind keys.",
                                     static_cast<int>(testVpRect.x + 12.f), static_cast<int>(hintY - 18.f), 13, GOLD);
                }

                // Centered tip bar below the viewport.
                const char* tipTxt = "Drive your robot with your wired controls to test handling and weapons against obstacles.";
                const int tw = MeasureText(tipTxt, 15);
                const float tipX = (sw - tw - 28.f) * 0.5f;
                const float tipY = testVpRect.y + testVpRect.height + 10.f;
                if (texTipIcon.id) DrawTexture(texTipIcon, static_cast<int>(tipX), static_cast<int>(tipY), WHITE);
                else DrawText("[tip]", static_cast<int>(tipX), static_cast<int>(tipY), 13, SKYBLUE);
                drawTextOutlined(tipTxt, static_cast<int>(tipX + 26.f), static_cast<int>(tipY + 1.f), 15, Color{145, 155, 255, 255});
            } else {
            const float vpX = 24.f, vpY = 128.f;
            const float vpW = std::clamp(sw * 0.49f, 460.f, 700.f);
            const float vpH = std::max(320.f, sh - vpY - 88.f);
            const Rectangle vpRect{vpX, vpY, vpW, vpH};

            auto makeWorkshopCam = [&]() -> Camera3D {
                const float yRad = ws.yaw * DEG2RAD;
                const float pRad = ws.pitch * DEG2RAD;
                const float cp = std::cos(pRad);
                Camera3D wcam{};
                wcam.target = ws.center;
                wcam.position = {
                    ws.center.x + ws.dist * cp * std::sin(yRad),
                    ws.center.y + ws.dist * std::sin(pRad),
                    ws.center.z + ws.dist * cp * std::cos(yRad)
                };
                wcam.up = {0.f, 1.f, 0.f};
                wcam.fovy = 42.f;
                wcam.projection = CAMERA_PERSPECTIVE;
                return wcam;
            };

            auto drawPartAtRa2World = [&](const GpuPart& g, const ra2::Mat4& ra2World, Color tint) {
                const auto& W = ra2World.m;
                float glMat[16] = {
                    W[0][0], W[0][1], W[0][2], 0.f,
                    W[1][0], W[1][1], W[1][2], 0.f,
                    W[2][0], W[2][1], W[2][2], 0.f,
                    W[3][0], W[3][1], W[3][2], 1.f,
                };
                rlPushMatrix();
                rlScalef(1.f, 1.f, -1.f);
                rlMultMatrixf(glMat);
                DrawModel(g.model, {0.f, 0.f, 0.f}, 1.f, tint);
                rlPopMatrix();
            };

            auto drawObbWireframe = [&](const ra2::placer::Obb& obb, Color col) {
                auto toRl = [](Vec3 p) -> Vector3 { return {p.x, p.y, -p.z}; };
                Vector3 c[8];
                int idx = 0;
                for (int sx : {-1, 1}) {
                    for (int sy : {-1, 1}) {
                        for (int sz : {-1, 1}) {
                            const float px = obb.center.x
                                + obb.axes[0].x * obb.halfExtents.x * sx
                                + obb.axes[1].x * obb.halfExtents.y * sy
                                + obb.axes[2].x * obb.halfExtents.z * sz;
                            const float py = obb.center.y
                                + obb.axes[0].y * obb.halfExtents.x * sx
                                + obb.axes[1].y * obb.halfExtents.y * sy
                                + obb.axes[2].y * obb.halfExtents.z * sz;
                            const float pz = obb.center.z
                                + obb.axes[0].z * obb.halfExtents.x * sx
                                + obb.axes[1].z * obb.halfExtents.y * sy
                                + obb.axes[2].z * obb.halfExtents.z * sz;
                            c[idx++] = toRl({px, py, pz});
                        }
                    }
                }
                static constexpr int kEdges[12][2] = {
                    {0,1},{0,2},{1,3},{2,3},
                    {4,5},{4,6},{5,7},{6,7},
                    {0,4},{1,5},{2,6},{3,7}
                };
                for (const auto& e : kEdges) DrawLine3D(c[e[0]], c[e[1]], col);
            };

            // Precompute compatible host AP slots when actively placing in Components tab.
            auto syncCompTransformFields = [&]() {
                if (ws.selPlacedComp >= 1 && ws.selPlacedComp < static_cast<int>(ws.loadedBot.components.size())) {
                    const BotComponent& sc = ws.loadedBot.components[static_cast<size_t>(ws.selPlacedComp)];
                    ws.compEditX = TextFormat("%.3f", sc.pos.x);
                    ws.compEditY = TextFormat("%.3f", sc.height);
                    ws.compEditZ = TextFormat("%.3f", sc.pos.z);
                    const float deg = std::fmod(sc.angle * (180.f / PI), 360.f);
                    ws.compEditAng = TextFormat("%.0f", deg < 0.f ? deg + 360.f : deg);
                    ws.compEditSyncedIdx = ws.selPlacedComp;
                } else {
                    ws.compEditX.clear();
                    ws.compEditY.clear();
                    ws.compEditZ.clear();
                    ws.compEditAng.clear();
                    ws.compEditSyncedIdx = -1;
                }
            };
            if (inComponentsTab && !ws.placingActive && ws.selPlacedComp >= 1 &&
                ws.selPlacedComp < static_cast<int>(ws.loadedBot.components.size())) {
                ws.gizmoFrame = ra2::placer::computeComponentGizmoFrame(ws.loadedBot, ws.assembled, ws.selPlacedComp);
                if (ws.gizmoActiveAxis == WorkshopState::GizmoAxis::None &&
                    ws.compEditSyncedIdx != ws.selPlacedComp &&
                    !(activeTextInputId >= 76 && activeTextInputId <= 79)) {
                    syncCompTransformFields();
                }
            } else {
                ws.gizmoFrame = {};
                ws.gizmoHoverAxis = WorkshopState::GizmoAxis::None;
                if (ws.gizmoActiveAxis != WorkshopState::GizmoAxis::None) {
                    ws.gizmoActiveAxis = WorkshopState::GizmoAxis::None;
                    ws.gizmoPreview = {};
                }
                if (ws.compEditSyncedIdx != -1) syncCompTransformFields();
            }
            const bool gizmoDragging = (inComponentsTab && ws.gizmoActiveAxis != WorkshopState::GizmoAxis::None);
            std::unordered_set<int> gizmoSubtreeSet;
            if (gizmoDragging) {
                for (int si : ws.gizmoPreview.subtreeIndices) gizmoSubtreeSet.insert(si);
            }
            const float gizmoLen = std::clamp(ws.dist * 0.16f, 0.22f, 0.70f);
            const float gizmoRad = gizmoLen * 0.78f;
            auto gizmoLiveOrigin = [&]() -> Vec3 {
                if (gizmoDragging && ws.gizmoFrame.canTranslate && !ws.gizmoPreview.subtreeIndices.empty()) {
                    return {ws.gizmoPreview.appliedPosXZ.x, ws.gizmoPreview.appliedHeightM, ws.gizmoPreview.appliedPosXZ.z};
                }
                return ws.gizmoFrame.origin;
            };
            auto makePerpBasis = [](Vec3 ax, Vec3& outU, Vec3& outV) {
                const float l = std::sqrt(ax.x * ax.x + ax.y * ax.y + ax.z * ax.z);
                if (l > 1e-6f) ax = {ax.x / l, ax.y / l, ax.z / l};
                else ax = {0.f, 1.f, 0.f};
                const Vec3 ref = (std::fabs(ax.y) < 0.9f) ? Vec3{0.f, 1.f, 0.f} : Vec3{1.f, 0.f, 0.f};
                outU = {ax.y * ref.z - ax.z * ref.y, ax.z * ref.x - ax.x * ref.z, ax.x * ref.y - ax.y * ref.x};
                const float ul = std::sqrt(outU.x * outU.x + outU.y * outU.y + outU.z * outU.z);
                if (ul > 1e-6f) outU = {outU.x / ul, outU.y / ul, outU.z / ul};
                else outU = {1.f, 0.f, 0.f};
                outV = {ax.y * outU.z - ax.z * outU.y, ax.z * outU.x - ax.x * outU.z, ax.x * outU.y - ax.y * outU.x};
            };

            const bool inChassis2d = (ws.tab == WorkshopState::Tab::Chassis &&
                                      (ws.chassisSub == WorkshopState::ChassisSub::Structure1 ||
                                       ws.chassisSub == WorkshopState::ChassisSub::Structure2));
            const bool allowLivePreviewActuation = (ws.hasGeometry && !ws.testActive && !inChassis2d);
            std::vector<ra2::Mat4> wireBodyDelta, wireMovingDelta;
            std::vector<std::vector<ra2::Mat4>> wireHubDelta;
            if (allowLivePreviewActuation) {
                ws.wirePreviewSignals.clear();
                const bool wsCtrlHeld = IsKeyDown(KEY_LEFT_CONTROL) || IsKeyDown(KEY_RIGHT_CONTROL);
                auto isWorkshopKeyBusy = [&](int rk) -> bool {
                    if (inComponentsTab && ws.placingActive) {
                        if (rk == KEY_Q || rk == KEY_E || rk == KEY_R || rk == KEY_F ||
                            rk == KEY_LEFT || rk == KEY_RIGHT || rk == KEY_UP || rk == KEY_DOWN) return true;
                    }
                    if (inPaintShopTab && ws.paintEffect == ra2::paint::PaintEffect::Decals) {
                        if (rk == KEY_Q || rk == KEY_E) return true;
                    }
                    return false;
                };
                if (!gUiInputBlocked && !ws.wireCtrlModalOpen && !ws.wireConnModalOpen &&
                    !ws.paintExportModalOpen && !ws.paintImportModalOpen &&
                    activeTextInputId < 0 && !wsCtrlHeld) {
                    for (const BotControl& c : ws.loadedBot.controls) {
                        const int key = ra2::wiring::controlSignalKey(c.kind[0], c.kind[1]);
                        if (c.kind[2] == ra2::wiring::kCtrlSwitch) {
                            if (!c.keys.empty() && c.keys[0] > 0) {
                                const int rk = diToRaylib(c.keys[0]);
                                if (rk != KEY_NULL && !isWorkshopKeyBusy(rk) && IsKeyPressed(rk)) {
                                    ws.wirePreviewSwitch[key] = !ws.wirePreviewSwitch[key];
                                }
                            }
                            ws.wirePreviewSignals[key] = ws.wirePreviewSwitch[key] ? 1.f : 0.f;
                        } else if (c.kind[2] == ra2::wiring::kCtrlAnalog) {
                            const int rp = c.keys.size() > 0 && c.keys[0] > 0 ? diToRaylib(c.keys[0]) : KEY_NULL;
                            const int rn = c.keys.size() > 1 && c.keys[1] > 0 ? diToRaylib(c.keys[1]) : KEY_NULL;
                            const bool pDown = rp != KEY_NULL && !isWorkshopKeyBusy(rp) && IsKeyDown(rp);
                            const bool nDown = rn != KEY_NULL && !isWorkshopKeyBusy(rn) && IsKeyDown(rn);
                            ws.wirePreviewSignals[key] = (pDown ? 1.f : 0.f) - (nDown ? 1.f : 0.f);
                        } else {
                            const int rb = !c.keys.empty() && c.keys[0] > 0 ? diToRaylib(c.keys[0]) : KEY_NULL;
                            const bool bDown = rb != KEY_NULL && !isWorkshopKeyBusy(rb) && IsKeyDown(rb);
                            ws.wirePreviewSignals[key] = bDown ? 1.f : 0.f;
                        }
                    }
                }
                ws.wirePreviewPose.step(ws.loadedBot, ws.assembled, catalog, ws.wirePreviewSignals, dt);
                ws.wirePreviewPose.computePartDeltas(ws.loadedBot, ws.assembled, catalog,
                                                     wireBodyDelta, wireMovingDelta, wireHubDelta);
                // Live motor loops & burst-fire SFX matching in-game audio (no power drain / collisions).
                if (!headless && audio.isEnabled() && audio.effectiveSfxGain() > 1e-4f &&
                    !gUiInputBlocked && !ws.wireCtrlModalOpen && !ws.wireConnModalOpen &&
                    !ws.paintExportModalOpen && !ws.paintImportModalOpen && !showOptions) {
                    for (size_t ci = 1; ci < ws.loadedBot.components.size(); ++ci) {
                        if (ci < ws.wirePreviewPose.justFired.size() && ws.wirePreviewPose.justFired[ci]) {
                            const ComponentStats* fst = catalog.statsFor(ws.loadedBot.components[ci].file);
                            if (fst && !fst->fireSound.empty()) {
                                audio.play2D(fst->fireSound, 0.78f, 0.98f, ra2::audio::AudioBus::Sfx);
                            }
                        }
                    }
                    struct WireGrp {
                        bool isWeapon = false;
                        std::string clip;
                        float omega = 0.f;
                        bool commanded = false;
                        float ratedGain = 14.f;
                        float ratedSpeed = 24.f;
                    };
                    std::vector<WireGrp> groups;
                    for (size_t ci = 1; ci < ws.loadedBot.components.size(); ++ci) {
                        const BotComponent& bc = ws.loadedBot.components[ci];
                        if (bc.type != "SpinMotor" && bc.type != "ServoMotor" && bc.type != "Steering") continue;
                        const ComponentStats* mst = catalog.statsFor(bc.file);
                        if (!mst || mst->motorSound.empty()) continue;
                        const bool isWpn = (bc.type != "Steering") &&
                                           !(ci < ws.wirePreviewPose.isWheelDrive.size() && ws.wirePreviewPose.isWheelDrive[ci]);
                        const float omega = (bc.type == "Steering")
                            ? ((ci < ws.wirePreviewPose.rollVel.size()) ? std::fabs(ws.wirePreviewPose.rollVel[ci]) : 0.f)
                            : ((ci < ws.wirePreviewPose.angVel.size()) ? std::fabs(ws.wirePreviewPose.angVel[ci]) : 0.f);
                        const bool cmd = (ci < ws.wirePreviewPose.commandedThrottle.size() &&
                                          ws.wirePreviewPose.commandedThrottle[ci] > 0.05f);
                        const float rg = (mst->gain > 0.f) ? mst->gain : 14.f;
                        float ratedSpd = 28.f;
                        if (bc.type != "Steering") {
                            const float rawSpd = (mst->speed > 0.f) ? mst->speed : (bc.type == "ServoMotor" ? 8.f : 24.f);
                            const bool isLim = (ci < ws.wirePreviewPose.hingeLimited.size() && ws.wirePreviewPose.hingeLimited[ci]);
                            ratedSpd = (!isWpn || bc.type == "ServoMotor" || isLim)
                                ? rawSpd
                                : ra2::sim::ra2EffectiveSpinSpeed(rawSpd);
                        }
                        WireGrp* grp = nullptr;
                        for (WireGrp& g : groups) {
                            if (g.isWeapon == isWpn && g.clip == mst->motorSound) { grp = &g; break; }
                        }
                        if (!grp) {
                            groups.push_back({isWpn, mst->motorSound, omega, cmd, rg, ratedSpd});
                        } else {
                            grp->commanded = grp->commanded || cmd;
                            const float curRatio = omega / std::max(1.f, ratedSpd);
                            const float grpRatio = grp->omega / std::max(1.f, grp->ratedSpeed);
                            if (curRatio >= grpRatio) {
                                grp->omega = omega;
                                grp->ratedSpeed = ratedSpd;
                                grp->ratedGain = std::max(grp->ratedGain, rg);
                            }
                        }
                    }
                    std::vector<bool> matched(ws.wireMotorVoices.size(), false);
                    const float cdt = std::clamp(dt, 0.001f, 0.1f);
                    const float alpha = 1.f - std::exp(-cdt / 0.055f);
                    for (const WireGrp& grp : groups) {
                        const ra2::audio::MotorAudioParams mp =
                            ra2::audio::computeMotorAudio(grp.omega, 1.0f, grp.commanded, grp.isWeapon, grp.ratedGain, grp.ratedSpeed);
                        if (!mp.active) continue;
                        int vi = -1;
                        for (size_t i = 0; i < ws.wireMotorVoices.size(); ++i) {
                            if (!matched[i] && ws.wireMotorVoices[i].isWeapon == grp.isWeapon &&
                                ws.wireMotorVoices[i].clip == grp.clip) {
                                vi = static_cast<int>(i);
                                break;
                            }
                        }
                        if (vi < 0) {
                            const auto lid = audio.createLoop(grp.clip, 0.f, ra2::audio::AudioBus::Sfx);
                            if (lid == ra2::audio::AudioEngine::kInvalidLoop) continue;
                            ws.wireMotorVoices.push_back({grp.isWeapon, grp.clip, lid, mp.volume, mp.pitch});
                            matched.push_back(true);
                            audio.setLoopState(lid, true, mp.volume, mp.pitch, 0.5f);
                        } else {
                            matched[static_cast<size_t>(vi)] = true;
                            auto& v = ws.wireMotorVoices[static_cast<size_t>(vi)];
                            v.curVol += (mp.volume - v.curVol) * alpha;
                            v.curPitch += (mp.pitch - v.curPitch) * alpha;
                            audio.setLoopState(v.loopId, true, v.curVol, v.curPitch, 0.5f);
                        }
                    }
                    for (size_t i = 0; i < ws.wireMotorVoices.size(); ) {
                        if (i < matched.size() && matched[i]) { ++i; continue; }
                        auto& v = ws.wireMotorVoices[i];
                        v.curVol += (0.f - v.curVol) * alpha;
                        if (v.curVol < 0.01f) {
                            if (v.loopId != ra2::audio::AudioEngine::kInvalidLoop) audio.destroyLoop(v.loopId);
                            ws.wireMotorVoices.erase(ws.wireMotorVoices.begin() + static_cast<ptrdiff_t>(i));
                            if (i < matched.size()) matched.erase(matched.begin() + static_cast<ptrdiff_t>(i));
                        } else {
                            audio.setLoopState(v.loopId, true, v.curVol, v.curPitch, 0.5f);
                            ++i;
                        }
                    }
                } else {
                    stopWorkshopWiringAudio();
                }
            } else {
                ws.wirePreviewSwitch.clear();
                ws.wirePreviewSignals.clear();
                ws.wirePreviewPose.reset();
                stopWorkshopWiringAudio();
            }
            const ra2::AssembledBot wsLiveAssembled = allowLivePreviewActuation
                ? ra2::wiring::buildLivePreviewAssembled(ws.loadedBot, ws.assembled, catalog,
                                                         wireBodyDelta, wireMovingDelta, wireHubDelta)
                : ws.assembled;

            std::vector<ra2::placer::HostAttachSlot> wsHostSlots;
            std::uint32_t wsChildMountFlags = ra2::placer::kAttachNone;
            if (inComponentsTab && ws.placingActive && ws.compPreviewModel) {
                for (const auto& ap : ws.compPreviewAps) {
                    if (ap.id == ws.compSelectedMountId) { wsChildMountFlags = ap.flags; break; }
                }
                wsHostSlots = ra2::placer::findCompatibleHostSlots(ws.loadedBot, wsLiveAssembled, wsChildMountFlags, ws.componentFreedom);
            }

            auto renderWorkshopScene = [&](RenderTexture2D& rt, int rtW, int rtH, bool drawGridAndArrow, bool compMode, bool useLivePose = true) {
                BeginTextureMode(rt);
                ClearBackground(Color{34, 36, 40, 255});
                if (ws.hasGeometry && !ws.gpu.empty()) {
                    const Camera3D wcam = makeWorkshopCam();
                    BeginMode3D(wcam);
                    if (drawGridAndArrow && !compMode) {
                        DrawGrid(12, 0.5f);
                    }
                    if (compMode && !ws.loadedBot.components.empty()) {
                        const BotComponent& ch = ws.loadedBot.components[0];
                        const float chH = ch.chassisHeight > 0.f ? ch.chassisHeight : ra2::chassis::kDefaultHeightM;
                        const size_t nb = ch.bottomPlate.size();
                        if (nb >= 3) {
                            std::vector<Vec3> botW(nb), topW(nb);
                            for (size_t i = 0; i < nb; ++i) {
                                botW[i] = ra2::chassis::bpToWorld(ch.bottomPlate[i], 0.f);
                                const BotPoint2 tp = (i < ch.topPlate.size()) ? ch.topPlate[i] : ch.bottomPlate[i];
                                topW[i] = ra2::chassis::bpToWorld(tp, chH);
                            }
                            rlDisableBackfaceCulling();
                            rlBegin(RL_TRIANGLES);
                            if (texBaseplateGrid.id) {
                                rlSetTexture(texBaseplateGrid.id);
                            } else {
                                rlSetTexture(rlGetTextureIdDefault());
                            }
                            const Color bpCol = texBaseplateGrid.id ? Color{255, 255, 255, 240} : Color{40, 122, 108, 220};
                            rlColor4ub(bpCol.r, bpCol.g, bpCol.b, bpCol.a);
                            const float uvScale = 1.f / 0.11f;
                            std::vector<int> idx(nb);
                            for (size_t i = 0; i < nb; ++i) idx[i] = static_cast<int>(i);
                            float signedA = 0.f;
                            for (size_t i = 0; i < nb; ++i) {
                                const auto& p = botW[i];
                                const auto& q = botW[(i + 1) % nb];
                                signedA += p.x * (-q.z) - q.x * (-p.z);
                            }
                            if (signedA < 0.f) std::reverse(idx.begin(), idx.end());
                            auto emitTri = [&](int a, int b, int c) {
                                for (int k : {a, b, c}) {
                                    const Vec3& p = botW[k];
                                    rlTexCoord2f(p.x * uvScale + 0.5f, p.z * uvScale + 0.5f);
                                    rlVertex3f(p.x, 0.002f, -p.z);
                                }
                            };
                            auto ptInTriXZ = [&](Vec3 p, Vec3 a, Vec3 b, Vec3 c) -> bool {
                                auto s = [](Vec3 p1, Vec3 p2, Vec3 p3) {
                                    return (p1.x - p3.x) * ((-p2.z) - (-p3.z)) - (p2.x - p3.x) * ((-p1.z) - (-p3.z));
                                };
                                float d1 = s(p, a, b), d2 = s(p, b, c), d3 = s(p, c, a);
                                return !((d1 < -1e-6f || d2 < -1e-6f || d3 < -1e-6f) && (d1 > 1e-6f || d2 > 1e-6f || d3 > 1e-6f));
                            };
                            int guard = 0;
                            while (idx.size() > 3 && guard++ < 64) {
                                bool clipped = false;
                                for (size_t i = 0; i < idx.size(); ++i) {
                                    const int ia = idx[(i + idx.size() - 1) % idx.size()];
                                    const int ib = idx[i];
                                    const int ic = idx[(i + 1) % idx.size()];
                                    const Vec3 &a = botW[ia], &b = botW[ib], &c = botW[ic];
                                    if ((b.x - a.x) * ((-c.z) - (-a.z)) - ((-b.z) - (-a.z)) * (c.x - a.x) <= 1e-7f) continue;
                                    bool inside = false;
                                    for (size_t j = 0; j < idx.size(); ++j) {
                                        if (j == i || j == (i + idx.size() - 1) % idx.size() || j == (i + 1) % idx.size()) continue;
                                        if (ptInTriXZ(botW[idx[j]], a, b, c)) { inside = true; break; }
                                    }
                                    if (inside) continue;
                                    emitTri(ia, ib, ic);
                                    idx.erase(idx.begin() + static_cast<ptrdiff_t>(i));
                                    clipped = true;
                                    break;
                                }
                                if (!clipped) break;
                            }
                            if (idx.size() == 3) emitTri(idx[0], idx[1], idx[2]);
                            rlEnd();
                            rlDrawRenderBatchActive();
                            rlSetTexture(0);
                            if (!texBaseplateGrid.id) {
                                for (float g = -1.1f; g <= 1.11f; g += 0.11f) {
                                    DrawLine3D({g, 0.004f, -1.1f}, {g, 0.004f, 1.1f}, Color{120, 210, 190, 90});
                                    DrawLine3D({-1.1f, 0.004f, g}, {1.1f, 0.004f, g}, Color{120, 210, 190, 90});
                                }
                            }
                            const Color wireCol{215, 222, 232, 200};
                            for (size_t i = 0; i < nb; ++i) {
                                const size_t j = (i + 1) % nb;
                                DrawLine3D({botW[i].x, botW[i].y, -botW[i].z}, {botW[j].x, botW[j].y, -botW[j].z}, wireCol);
                                DrawLine3D({topW[i].x, topW[i].y, -topW[i].z}, {topW[j].x, topW[j].y, -topW[j].z}, wireCol);
                                DrawLine3D({botW[i].x, botW[i].y, -botW[i].z}, {topW[i].x, topW[i].y, -topW[i].z}, wireCol);
                            }
                            rlEnableBackfaceCulling();
                        }
                    }
                    rlEnableBackfaceCulling();
                    rlSetCullFace(RL_CULL_FACE_BACK);
                    curEv = curLm = curVc = -1;
                    curAlphaCut = -1.f;
                    curTwoSided = 0;
                    for (const GpuPart& g : ws.gpu) {
                        if (g.kind != 0) continue;
                        if (compMode && g.isChassis) continue;
                        setPartUniforms(g);
                        const Color tint = (compMode && ws.selPlacedComp >= 1 && g.comp == ws.selPlacedComp)
                            ? Color{255, 240, 185, 255}
                            : WHITE;
                        if (gizmoDragging && g.comp >= 1 &&
                            gizmoSubtreeSet.count(g.comp) &&
                            g.comp < static_cast<int>(ws.gizmoPreview.partDeltas.size())) {
                            const Color pvTint = ws.gizmoPreview.valid
                                ? Color{190, 255, 200, 255}
                                : Color{255, 115, 115, 255};
                            drawPartAtRa2World(g, ws.gizmoPreview.partDeltas[static_cast<size_t>(g.comp)], pvTint);
                        } else if (useLivePose && allowLivePreviewActuation && g.comp >= 1 &&
                                   g.comp < static_cast<int>(wireBodyDelta.size())) {
                            const ra2::Mat4* pd = nullptr;
                            if (g.steerHub >= 0 && g.comp < static_cast<int>(wireHubDelta.size()) &&
                                g.steerHub < static_cast<int>(wireHubDelta[static_cast<size_t>(g.comp)].size())) {
                                pd = &wireHubDelta[static_cast<size_t>(g.comp)][static_cast<size_t>(g.steerHub)];
                            } else if (g.onAxle && g.comp < static_cast<int>(wireMovingDelta.size())) {
                                pd = &wireMovingDelta[static_cast<size_t>(g.comp)];
                            } else {
                                pd = &wireBodyDelta[static_cast<size_t>(g.comp)];
                            }
                            drawPartAtRa2World(g, *pd, tint);
                        } else {
                            DrawModelEx(g.model, {0.f, 0.f, 0.f}, {0.f, 1.f, 0.f}, 0.f, {1.f, 1.f, -1.f}, tint);
                        }
                    }
                    if (compMode && !ws.loadedBot.components.empty()) {
                        const BotComponent& ch = ws.loadedBot.components[0];
                        if (ch.hasMesh && !ch.mesh.indices.empty()) {
                            rlDisableBackfaceCulling();
                            rlDisableDepthMask();
                            rlSetTexture(rlGetTextureIdDefault());
                            rlBegin(RL_TRIANGLES);
                            rlColor4ub(210, 220, 232, 26);
                            for (size_t ti = 0; ti + 2 < ch.mesh.indices.size(); ti += 3) {
                                for (int c = 0; c < 3; ++c) {
                                    const Vec3& p = ch.mesh.points[ch.mesh.indices[ti + c]];
                                    rlVertex3f(p.x, p.y, -p.z);
                                }
                            }
                            rlEnd();
                            rlEnableDepthMask();
                            rlEnableBackfaceCulling();
                        }
                    }
                    if (compMode && ws.selPlacedComp >= 1 && !ws.placingActive) {
                        if (!gizmoDragging) {
                            const auto subIdx = ra2::placer::collectComponentSubtree(ws.loadedBot, ws.selPlacedComp);
                            for (size_t si = 0; si < subIdx.size(); ++si) {
                                const int cIdx = subIdx[si];
                                for (const PlacedPart& pp : wsLiveAssembled.parts) {
                                    if (pp.componentIndex != cIdx || !pp.model) continue;
                                    const ComponentStats* sst = catalog.statsFor(ws.loadedBot.components[pp.componentIndex].file);
                                    const auto obbs = ra2::placer::extractComponentObbs(*pp.model, pp.world, &pp, sst);
                                    const Color oCol = (si == 0) ? Color{130, 220, 255, 235} : Color{85, 195, 225, 130};
                                    for (const auto& o : obbs) drawObbWireframe(o, oCol);
                                    break;
                                }
                            }
                        }
                        if (inComponentsTab && ws.gizmoFrame.valid) {
                            auto toRl = [](Vec3 p) -> Vector3 { return {p.x, p.y, -p.z}; };
                            const Vec3 g0 = gizmoLiveOrigin();
                            const Vector3 r0 = toRl(g0);
                            const float shaftR = std::max(0.006f, gizmoLen * 0.022f);
                            const float tipLen = std::max(0.045f, gizmoLen * 0.22f);
                            const float tipR = shaftR * 2.7f;
                            auto isHi = [&](WorkshopState::GizmoAxis ax) {
                                return ws.gizmoActiveAxis == ax ||
                                       (ws.gizmoActiveAxis == WorkshopState::GizmoAxis::None && ws.gizmoHoverAxis == ax);
                            };
                            rlDrawRenderBatchActive();
                            rlDisableDepthTest();
                            if (ws.gizmoFrame.canTranslate) {
                                const auto drawArrow = [&](Vec3 axis, Color baseCol, WorkshopState::GizmoAxis id) {
                                    const Vec3 shaftEnd{g0.x + axis.x * (gizmoLen - tipLen),
                                                        g0.y + axis.y * (gizmoLen - tipLen),
                                                        g0.z + axis.z * (gizmoLen - tipLen)};
                                    const Vec3 tipEnd{g0.x + axis.x * gizmoLen,
                                                      g0.y + axis.y * gizmoLen,
                                                      g0.z + axis.z * gizmoLen};
                                    const Color col = isHi(id) ? YELLOW : baseCol;
                                    DrawCylinderEx(r0, toRl(shaftEnd), shaftR, shaftR, 8, col);
                                    DrawCylinderEx(toRl(shaftEnd), toRl(tipEnd), tipR, 0.001f, 10, col);
                                };
                                drawArrow({1.f, 0.f, 0.f}, Color{240, 70, 70, 255}, WorkshopState::GizmoAxis::MoveX);
                                drawArrow({0.f, 1.f, 0.f}, Color{70, 230, 85, 255}, WorkshopState::GizmoAxis::MoveY);
                                drawArrow({0.f, 0.f, 1.f}, Color{75, 135, 255, 255}, WorkshopState::GizmoAxis::MoveZ);

                                const float sq = gizmoLen * 0.32f;
                                const Vector3 c0 = r0;
                                const Vector3 c1 = toRl({g0.x + sq, g0.y, g0.z});
                                const Vector3 c2 = toRl({g0.x + sq, g0.y, g0.z + sq});
                                const Vector3 c3 = toRl({g0.x, g0.y, g0.z + sq});
                                const bool xzHi = isHi(WorkshopState::GizmoAxis::MoveXZ);
                                rlDisableBackfaceCulling();
                                rlSetTexture(rlGetTextureIdDefault());
                                rlBegin(RL_TRIANGLES);
                                rlColor4ub(xzHi ? 255 : 70, xzHi ? 240 : 210, xzHi ? 90 : 255, xzHi ? 165 : 85);
                                rlVertex3f(c0.x, c0.y, c0.z); rlVertex3f(c1.x, c1.y, c1.z); rlVertex3f(c2.x, c2.y, c2.z);
                                rlVertex3f(c0.x, c0.y, c0.z); rlVertex3f(c2.x, c2.y, c2.z); rlVertex3f(c3.x, c3.y, c3.z);
                                rlEnd();
                                rlEnableBackfaceCulling();
                                const Color qCol = xzHi ? YELLOW : Color{95, 225, 255, 255};
                                DrawLine3D(c0, c1, qCol); DrawLine3D(c1, c2, qCol);
                                DrawLine3D(c2, c3, qCol); DrawLine3D(c3, c0, qCol);
                            }
                            Vec3 ru, rv;
                            makePerpBasis(ws.gizmoFrame.rotAxis, ru, rv);
                            const Color rotCol = isHi(WorkshopState::GizmoAxis::Rotate) ? WHITE : Color{250, 215, 70, 255};
                            constexpr int kSegs = 48;
                            for (int si = 0; si < kSegs; ++si) {
                                const float a0 = (2.f * PI * si) / kSegs;
                                const float a1 = (2.f * PI * (si + 1)) / kSegs;
                                const Vec3 p0{g0.x + (ru.x * std::cos(a0) + rv.x * std::sin(a0)) * gizmoRad,
                                              g0.y + (ru.y * std::cos(a0) + rv.y * std::sin(a0)) * gizmoRad,
                                              g0.z + (ru.z * std::cos(a0) + rv.z * std::sin(a0)) * gizmoRad};
                                const Vec3 p1{g0.x + (ru.x * std::cos(a1) + rv.x * std::sin(a1)) * gizmoRad,
                                              g0.y + (ru.y * std::cos(a1) + rv.y * std::sin(a1)) * gizmoRad,
                                              g0.z + (ru.z * std::cos(a1) + rv.z * std::sin(a1)) * gizmoRad};
                                DrawLine3D(toRl(p0), toRl(p1), rotCol);
                            }
                            rlDrawRenderBatchActive();
                            rlEnableDepthTest();
                        }
                    }
                    auto drawAttachNormalArrow = [&](Vec3 wp, Vec3 wn, float startOff, float shaftLen, float tipLen,
                                                     Color shaftCol, Color tipCol) {
                        auto toRl = [](Vec3 p) -> Vector3 { return {p.x, p.y, -p.z}; };
                        const Vec3 p0{wp.x + wn.x * startOff, wp.y + wn.y * startOff, wp.z + wn.z * startOff};
                        const Vec3 p1{p0.x + wn.x * shaftLen, p0.y + wn.y * shaftLen, p0.z + wn.z * shaftLen};
                        const Vec3 p2{p1.x + wn.x * tipLen,   p1.y + wn.y * tipLen,   p1.z + wn.z * tipLen};
                        DrawCylinderEx(toRl(p0), toRl(p1), 0.0055f, 0.0055f, 6, shaftCol);
                        DrawCylinderEx(toRl(p1), toRl(p2), 0.0135f, 0.001f, 8, tipCol);
                    };
                    if (compMode && ws.placingActive) {
                        for (size_t si = 0; si < wsHostSlots.size(); ++si) {
                            const auto& sl = wsHostSlots[si];
                            const bool isSnap = (static_cast<int>(si) == ws.placeSnapHostSlot);
                            const float sz = isSnap ? 0.056f : 0.042f;
                            const Color c = isSnap ? YELLOW : Color{60, 235, 90, 230};
                            const Vector3 pos{sl.worldPos.x, sl.worldPos.y, -sl.worldPos.z};
                            DrawCube(pos, sz, sz, sz, c);
                            DrawCubeWires(pos, sz, sz, sz, isSnap ? ORANGE : Color{20, 90, 30, 255});
                            drawAttachNormalArrow(sl.worldPos, sl.worldNormal, sz * 0.5f, 0.048f, 0.024f,
                                                  isSnap ? YELLOW : Color{70, 240, 105, 225},
                                                  isSnap ? ORANGE : Color{170, 255, 185, 255});
                        }
                    }
                    if (compMode && ws.placingActive && (ws.mirrorX || ws.mirrorZ) && !ws.loadedBot.components.empty()) {
                        const Vec3 ctr = ra2::placer::computeChassisCenterXZ(ws.loadedBot);
                        float mnX = -0.8f, mxX = 0.8f, mnZ = -0.8f, mxZ = 0.8f;
                        const auto& bp = ws.loadedBot.components[0].bottomPlate;
                        if (bp.size() >= 3) {
                            mnX = 1e9f; mxX = -1e9f; mnZ = 1e9f; mxZ = -1e9f;
                            for (const BotPoint2& p : bp) {
                                const Vec3 w = ra2::chassis::bpToWorld(p, 0.f);
                                mnX = std::min(mnX, w.x); mxX = std::max(mxX, w.x);
                                mnZ = std::min(mnZ, w.z); mxZ = std::max(mxZ, w.z);
                            }
                        }
                        if (ws.mirrorX) {
                            DrawLine3D({ctr.x, 0.005f, -mnZ}, {ctr.x, 0.005f, -mxZ}, Color{90, 215, 255, 195});
                        }
                        if (ws.mirrorZ) {
                            DrawLine3D({mnX, 0.005f, -ctr.z}, {mxX, 0.005f, -ctr.z}, Color{255, 190, 85, 195});
                        }
                    }
                    if (compMode && ws.placingActive && ws.placeHasCandidate && !ws.compPreviewGpu.empty() && !ws.placeGroup.items.empty()) {
                        auto drawDropShadowAt = [&](const BotComponent& comp, const ra2::Mat4& worldTm) {
                            if (comp.parent > 0) return;
                            if (!ws.compPreviewModel) return;
                            auto isShadowHelper = [&](const GmfObject& obj) {
                                if (ws.compPreviewModel->isHiddenBodyCollisionMesh(obj)) return true;
                                std::string low = obj.name;
                                for (char& ch : low) ch = static_cast<char>(std::tolower(static_cast<unsigned char>(ch)));
                                return low.find("collision") != std::string::npos ||
                                       low.find("traction") != std::string::npos ||
                                       low.find("zone") != std::string::npos ||
                                       low.find("_sim") != std::string::npos ||
                                       low.rfind("h_", 0) == 0;
                            };
                            std::vector<Vector2> projPts;
                            float minY = 1e9f;
                            auto gatherPts = [&](bool filterHelpers) {
                                for (const GmfObject& o : ws.compPreviewModel->objects) {
                                    if (o.type != 2 || o.mesh.verts.empty()) continue;
                                    if (filterHelpers && isShadowHelper(o)) continue;
                                    const Mat4 ow = ws.compPreviewModel->resolveObjectTm(o) * worldTm;
                                    for (const Vec3& v : o.mesh.verts) {
                                        const Vec3 wp = transformPt(ow, v);
                                        minY = std::min(minY, wp.y);
                                        projPts.push_back({wp.x, -wp.z});
                                    }
                                }
                            };
                            gatherPts(true);
                            if (projPts.size() < 3) gatherPts(false);
                            if (projPts.size() < 3) return;
                            if (!ra2::placer::shouldDrawPlacementDropShadow(ws.loadedBot, comp, minY)) return;
                            std::sort(projPts.begin(), projPts.end(), [](Vector2 a, Vector2 b) {
                                return (a.x < b.x) || (a.x == b.x && a.y < b.y);
                            });
                            auto cross2 = [](Vector2 o, Vector2 a, Vector2 b) {
                                return (a.x - o.x) * (b.y - o.y) - (a.y - o.y) * (b.x - o.x);
                            };
                            std::vector<Vector2> hull;
                            hull.reserve(projPts.size() * 2);
                            for (const Vector2& p : projPts) {
                                while (hull.size() >= 2 && cross2(hull[hull.size() - 2], hull.back(), p) <= 0.f)
                                    hull.pop_back();
                                hull.push_back(p);
                            }
                            const size_t lowerSz = hull.size();
                            for (int i = static_cast<int>(projPts.size()) - 2; i >= 0; --i) {
                                const Vector2& p = projPts[static_cast<size_t>(i)];
                                while (hull.size() > lowerSz && cross2(hull[hull.size() - 2], hull.back(), p) <= 0.f)
                                    hull.pop_back();
                                hull.push_back(p);
                            }
                            if (hull.size() > 1) hull.pop_back();
                            if (hull.size() < 3) return;
                            Vector2 ctr{0.f, 0.f};
                            for (const Vector2& p : hull) { ctr.x += p.x; ctr.y += p.y; }
                            ctr.x /= static_cast<float>(hull.size());
                            ctr.y /= static_cast<float>(hull.size());
                            const float elev = std::max(0.f, minY);
                            const float penumbra = 0.018f + elev * 0.03f;
                            std::vector<Vector2> outer;
                            outer.reserve(hull.size());
                            for (const Vector2& p : hull) {
                                const float dx = p.x - ctr.x, dy = p.y - ctr.y;
                                const float len = std::hypot(dx, dy);
                                if (len > 1e-5f) outer.push_back({p.x + (dx / len) * penumbra, p.y + (dy / len) * penumbra});
                                else outer.push_back(p);
                            }
                            const unsigned char coreA = static_cast<unsigned char>(std::clamp(120.f - elev * 75.f, 45.f, 120.f));
                            const unsigned char penA = static_cast<unsigned char>(static_cast<float>(coreA) * 0.42f);
                            const float shY = 0.004f;
                            rlDisableBackfaceCulling();
                            rlDisableDepthMask();
                            rlBegin(RL_TRIANGLES);
                            rlSetTexture(rlGetTextureIdDefault());
                            for (size_t i = 0; i < hull.size(); ++i) {
                                const size_t j = (i + 1) % hull.size();
                                rlColor4ub(0, 0, 0, penA);
                                rlVertex3f(hull[i].x, shY, hull[i].y);
                                rlVertex3f(outer[i].x, shY, outer[i].y);
                                rlVertex3f(outer[j].x, shY, outer[j].y);
                                rlVertex3f(hull[i].x, shY, hull[i].y);
                                rlVertex3f(outer[j].x, shY, outer[j].y);
                                rlVertex3f(hull[j].x, shY, hull[j].y);
                            }
                            rlColor4ub(0, 0, 0, coreA);
                            for (size_t i = 1; i + 1 < hull.size(); ++i) {
                                rlVertex3f(hull[0].x, shY, hull[0].y);
                                rlVertex3f(hull[i].x, shY, hull[i].y);
                                rlVertex3f(hull[i + 1].x, shY, hull[i + 1].y);
                            }
                            rlEnd();
                            rlDrawRenderBatchActive();
                            rlEnableDepthMask();
                            rlEnableBackfaceCulling();
                        };

                        for (const auto& item : ws.placeGroup.items) {
                            drawDropShadowAt(item.comp, item.world);
                            if (ra2::placer::shouldDrawPlacementDropShadow(ws.loadedBot, item.comp, 0.f) &&
                                item.comp.height > 0.005f) {
                                const float gx = item.comp.pos.x;
                                const float gz = -item.comp.pos.z;
                                const Color gLine{115, 235, 210, 215};
                                DrawLine3D({gx, 0.005f, gz}, {gx, item.comp.height, gz}, gLine);
                                DrawLine3D({gx - 0.05f, 0.006f, gz}, {gx + 0.05f, 0.006f, gz}, gLine);
                                DrawLine3D({gx, 0.006f, gz - 0.05f}, {gx, 0.006f, gz + 0.05f}, gLine);
                            }
                        }
                        rlDisableDepthMask();
                        for (const auto& item : ws.placeGroup.items) {
                            const Color gTint = (item.validation.valid && ws.placeGroup.allValid)
                                ? Color{230, 255, 230, 200}
                                : (item.validation.valid ? Color{220, 235, 220, 175} : Color{255, 45, 45, 165});
                            for (const GpuPart& g : ws.compPreviewGpu) {
                                if (g.kind != 0) continue;
                                setPartUniforms(g);
                                drawPartAtRa2World(g, item.world, gTint);
                            }
                        }
                        rlEnableDepthMask();
                        if (ws.compPreviewModel) {
                            const ComponentStats* cst = catalog.statsFor(ws.compActiveFile);
                            for (const auto& item : ws.placeGroup.items) {
                                if (item.validation.valid) continue;
                                const auto obbs = ra2::placer::extractComponentObbs(
                                    *ws.compPreviewModel, item.world, nullptr, cst);
                                for (const auto& o : obbs) {
                                    if (!o.passthru && !o.isMotorAxle) drawObbWireframe(o, Color{255, 70, 70, 220});
                                }
                            }
                            const std::string candMaster = catalog.masterFor(ws.compActiveFile);
                            for (size_t itemIdx = 0; itemIdx < ws.placeGroup.items.size(); ++itemIdx) {
                                const auto& item = ws.placeGroup.items[itemIdx];
                                std::string candHingeHost;
                                ra2::Mat4 candHingeDelta;
                                if (item.comp.type == "BurstMotor" && !ws.compPreviewModel->hinges.empty()) {
                                    const auto& hg = ws.compPreviewModel->hinges[0];
                                    candHingeHost = hg.b2;
                                    candHingeDelta = ra2::computeBurstHingeDelta(*ws.compPreviewModel, hg, item.world, item.comp.burstStart);
                                }
                                const auto candAps = ra2::placer::computeCandidateAttachPoints(
                                    *ws.compPreviewModel, candMaster, item.world, item.comp.mount,
                                    candHingeHost, candHingeDelta, ws.componentFreedom);
                                for (const auto& ap : candAps) {
                                    const Vector3 pos{ap.worldPos.x, ap.worldPos.y, -ap.worldPos.z};
                                    if (!ap.isSelectedMount && ap.canHostChild) {
                                        constexpr float sz = 0.036f;
                                        DrawCube(pos, sz, sz, sz, Color{55, 220, 255, 235});
                                        DrawCubeWires(pos, sz, sz, sz, Color{10, 85, 120, 255});
                                        drawAttachNormalArrow(ap.worldPos, ap.worldNormal, sz * 0.5f, 0.056f, 0.028f,
                                                              Color{55, 220, 255, 240},
                                                              Color{175, 248, 255, 255});
                                    } else if (ap.isSelectedMount && (item.comp.parent == 0 || itemIdx > 0)) {
                                        constexpr float sz = 0.028f;
                                        DrawCube(pos, sz, sz, sz, YELLOW);
                                        DrawCubeWires(pos, sz, sz, sz, ORANGE);
                                    }
                                }
                            }
                        }
                    }
                    if (inWiringTab) {
                        auto partCenterRl = [&](int compIdx, Vector3& out) -> bool {
                            for (const PlacedPart& pp : ws.assembled.parts) {
                                if (pp.componentIndex != compIdx) continue;
                                out = {pp.world.m[3][0], pp.world.m[3][1], -pp.world.m[3][2]};
                                return true;
                            }
                            return false;
                        };
                        if (ws.wireSelCtrl >= 0 && ws.wireSelCtrl < static_cast<int>(ws.loadedBot.controls.size())) {
                            const BotControl& selC = ws.loadedBot.controls[static_cast<size_t>(ws.wireSelCtrl)];
                            Vector3 cbPos{0.f, 0.08f, 0.f};
                            for (size_t bi = 1; bi < ws.loadedBot.components.size(); ++bi) {
                                if (ws.loadedBot.components[bi].type == "ControlBoard") {
                                    partCenterRl(static_cast<int>(bi), cbPos);
                                    break;
                                }
                            }
                            const float chH = (!ws.loadedBot.components.empty() && ws.loadedBot.components[0].chassisHeight > 0.f)
                                ? ws.loadedBot.components[0].chassisHeight : ra2::chassis::kDefaultHeightM;
                            const Vector3 stemTop{cbPos.x, chH + 0.36f, cbPos.z};
                            rlDisableDepthTest();
                            DrawCylinderEx(cbPos, stemTop, 0.011f, 0.011f, 6, Color{40, 125, 255, 245});
                            const auto wired = ra2::wiring::wiredComponentsForControl(ws.loadedBot, selC.kind[0], selC.kind[1]);
                            for (int wci : wired) {
                                Vector3 cp{};
                                if (partCenterRl(wci, cp)) {
                                    DrawLine3D(cbPos, cp, Color{70, 175, 255, 255});
                                }
                                for (const PlacedPart& pp : ws.assembled.parts) {
                                    if (pp.componentIndex != wci || !pp.model) continue;
                                    const ComponentStats* sst = catalog.statsFor(ws.loadedBot.components[wci].file);
                                    const auto obbs = ra2::placer::extractComponentObbs(*pp.model, pp.world, &pp, sst);
                                    for (const auto& o : obbs) {
                                        if (!o.isMotorAxle) drawObbWireframe(o, Color{95, 225, 255, 240});
                                    }
                                    break;
                                }
                            }
                            rlEnableDepthTest();
                        }
                        if (ws.wireHoverComp >= 1 && ws.wireHoverComp < static_cast<int>(ws.loadedBot.components.size())) {
                            rlDisableDepthTest();
                            for (const PlacedPart& pp : ws.assembled.parts) {
                                if (pp.componentIndex != ws.wireHoverComp || !pp.model) continue;
                                const ComponentStats* sst = catalog.statsFor(ws.loadedBot.components[pp.componentIndex].file);
                                const auto obbs = ra2::placer::extractComponentObbs(*pp.model, pp.world, &pp, sst);
                                for (const auto& o : obbs) {
                                    if (!o.isMotorAxle) drawObbWireframe(o, Color{255, 235, 90, 245});
                                }
                                break;
                            }
                            rlEnableDepthTest();
                        }
                    }
                    rlEnableBackfaceCulling();
                    rlSetCullFace(RL_CULL_FACE_BACK);
                    if (inPaintShopTab && ws.paintEffect != ra2::paint::PaintEffect::Decals &&
                        ws.paintHoverPanel >= 0 && !ws.loadedBot.components.empty()) {
                        const BotComponent& ch = ws.loadedBot.components[0];
                        const auto& pts = ch.mesh.points;
                        const auto& nrms = ch.mesh.normals;
                        const auto& idx = ch.mesh.indices;
                        const Color hiCol{95, 225, 255, 235};
                        for (size_t ti = 0; ti < ws.paintPanels.triPanel.size(); ++ti) {
                            if (ws.paintPanels.triPanel[ti] != ws.paintHoverPanel) continue;
                            const size_t base = ti * 3u;
                            if (base + 2u >= idx.size()) continue;
                            const int iv[3] = {idx[base], idx[base + 1u], idx[base + 2u]};
                            if (iv[0] < 0 || iv[1] < 0 || iv[2] < 0 ||
                                static_cast<size_t>(iv[0]) >= pts.size() ||
                                static_cast<size_t>(iv[1]) >= pts.size() ||
                                static_cast<size_t>(iv[2]) >= pts.size()) continue;
                            Vector3 vp[3];
                            for (int k = 0; k < 3; ++k) {
                                const Vec3& p = pts[iv[k]];
                                const Vec3 n = (static_cast<size_t>(iv[k]) < nrms.size()) ? nrms[iv[k]] : Vec3{0.f, 1.f, 0.f};
                                vp[k] = {p.x + n.x * 0.004f, p.y + n.y * 0.004f, -(p.z + n.z * 0.004f)};
                            }
                            DrawLine3D(vp[0], vp[1], hiCol);
                            DrawLine3D(vp[1], vp[2], hiCol);
                            DrawLine3D(vp[2], vp[0], hiCol);
                        }
                    }
                    if (drawGridAndArrow && !compMode) {
                        const float axLen = std::max(1.2f, ws.radius * 1.45f);
                        const float fx = std::sin(ws.orientation);
                        const float fz = -std::cos(ws.orientation);
                        const Vector3 a0{ws.center.x, ws.center.y, ws.center.z};
                        const Vector3 a1{ws.center.x + fx * axLen, ws.center.y, ws.center.z + fz * axLen};
                        const float sx = -fz * 0.22f, sz = fx * 0.22f;
                        const Vector3 ahL{a1.x - fx * 0.35f + sx, a1.y, a1.z - fz * 0.35f + sz};
                        const Vector3 ahR{a1.x - fx * 0.35f - sx, a1.y, a1.z - fz * 0.35f - sz};
                        DrawLine3D(a0, a1, YELLOW);
                        DrawLine3D(a1, ahL, YELLOW);
                        DrawLine3D(a1, ahR, YELLOW);
                    }
                    EndMode3D();
                }
                EndTextureMode();
                (void)rtW; (void)rtH;
            };

            if (!inStructureDesign) {
                const int targetRtW = std::max(64, static_cast<int>(vpW));
                const int targetRtH = std::max(64, static_cast<int>(vpH));
                if (ws.viewportRt.id == 0 || ws.vpW != targetRtW || ws.vpH != targetRtH) {
                    if (ws.viewportRt.id != 0) UnloadRenderTexture(ws.viewportRt);
                    ws.viewportRt = LoadRenderTexture(targetRtW, targetRtH);
                    ws.vpW = targetRtW;
                    ws.vpH = targetRtH;
                }
                const bool mouseInVp = !gUiInputBlocked && CheckCollisionPointRec(mouse, vpRect);
                const Rectangle paintExpBtnRect{vpRect.x + 10.f, vpRect.y + vpRect.height - 34.f, 136.f, 24.f};
                const Rectangle paintImpBtnRect{paintExpBtnRect.x + paintExpBtnRect.width + 6.f, paintExpBtnRect.y, 136.f, 24.f};
                const bool overPaintVpBtn = inPaintShopTab &&
                    (CheckCollisionPointRec(mouse, paintExpBtnRect) || CheckCollisionPointRec(mouse, paintImpBtnRect));
                const bool shiftHeld = IsKeyDown(KEY_LEFT_SHIFT) || IsKeyDown(KEY_RIGHT_SHIFT);
                const bool ctrlHeld = IsKeyDown(KEY_LEFT_CONTROL) || IsKeyDown(KEY_RIGHT_CONTROL);
                // Pre-load active Paint Shop image asset for preview/click.
                auto activePaintEffectPath = [&]() -> std::string {
                    switch (ws.paintEffect) {
                        case ra2::paint::PaintEffect::TextureFill:
                            if (ws.paintTexSel >= 0 && ws.paintTexSel < static_cast<int>(paintLib.textureFills.size()))
                                return paintLib.textureFills[ws.paintTexSel].fullPath;
                            break;
                        case ra2::paint::PaintEffect::SurfaceLayers:
                            if (ws.paintSurfSel >= 0 && ws.paintSurfSel < static_cast<int>(paintLib.surfaceLayers.size()))
                                return paintLib.surfaceLayers[ws.paintSurfSel].fullPath;
                            break;
                        case ra2::paint::PaintEffect::EdgeLines:
                            if (ws.paintEdgeSel >= 0 && ws.paintEdgeSel < static_cast<int>(paintLib.edgeStyles.size()))
                                return paintLib.edgeStyles[ws.paintEdgeSel].tgaPath;
                            break;
                        case ra2::paint::PaintEffect::Decals:
                            if (ws.paintDecalSel >= 0 && ws.paintDecalSel < static_cast<int>(paintLib.decals.size()))
                                return paintLib.decals[ws.paintDecalSel].fullPath;
                            break;
                        default: break;
                    }
                    return {};
                };
                if (inPaintShopTab) {
                    const std::string pPath = activePaintEffectPath();
                    if (!pPath.empty()) loadPaintSelTexture(pPath);
                    if (ws.paintEffect == ra2::paint::PaintEffect::EdgeLines &&
                        ws.paintEdgeSel >= 0 && ws.paintEdgeSel < static_cast<int>(paintLib.edgeStyles.size())) {
                        loadPaintEdgePreview(paintLib.edgeStyles[ws.paintEdgeSel].previewPath);
                    }
                    if (!gUiInputBlocked && ctrlHeld && IsKeyPressed(KEY_Z) && activeTextInputId < 0 &&
                        !ws.paintUndoStack.empty()) {
                        ws.paintCanvas = std::move(ws.paintUndoStack.back());
                        ws.paintUndoStack.pop_back();
                        commitPaintCanvasToBot();
                        playUiClick();
                        showPaintStatus("Undid last paint action");
                    }
                }
                if (inPaintShopTab && ws.paintEffect == ra2::paint::PaintEffect::Decals &&
                    !gUiInputBlocked && activeTextInputId < 0) {
                    if (IsKeyPressed(KEY_Q)) ws.paintDecalAngleDeg = std::fmod(ws.paintDecalAngleDeg - 15.f + 360.f, 360.f);
                    if (IsKeyPressed(KEY_E)) ws.paintDecalAngleDeg = std::fmod(ws.paintDecalAngleDeg + 15.f, 360.f);
                }
                if (inComponentsTab && ws.placingActive) {
                    const Vector2 md = GetMouseDelta();
                    const float maxH = (ws.loadedBot.components.empty() || ws.loadedBot.components[0].chassisHeight <= 0.f)
                        ? ra2::chassis::kDefaultHeightM : ws.loadedBot.components[0].chassisHeight;
                    const float minPlaceH = ws.componentFreedom ? -1.5f : 0.f;
                    const float maxPlaceH = ws.componentFreedom ? 3.0f : maxH;
                    if (shiftHeld && !ctrlHeld) {
                        ws.placeAngleAccumDeg += -md.y * 0.75f;
                    } else if (ctrlHeld && ws.placeSnapHostSlot < 0) {
                        ws.placeHeightAccumM = std::clamp(ws.placeHeightAccumM - md.y * 0.003f, minPlaceH, maxPlaceH);
                    }
                    if (IsKeyPressed(KEY_Q) || IsKeyPressed(KEY_LEFT))
                        ws.placeAngleAccumDeg -= wsAngleStep;
                    if (IsKeyPressed(KEY_E) || IsKeyPressed(KEY_RIGHT))
                        ws.placeAngleAccumDeg += wsAngleStep;
                    if (IsKeyPressed(KEY_R) || IsKeyPressed(KEY_UP))
                        ws.placeHeightAccumM = std::clamp(ws.placeHeightAccumM + 0.05f, minPlaceH, maxPlaceH);
                    if (IsKeyPressed(KEY_F) || IsKeyPressed(KEY_DOWN))
                        ws.placeHeightAccumM = std::clamp(ws.placeHeightAccumM - 0.05f, minPlaceH, maxPlaceH);
                    if (mouseInVp && std::fabs(wheel) > 1e-4f) {
                        if (shiftHeld) {
                            ws.placeAngleAccumDeg += (wheel > 0.f ? wsAngleStep : -wsAngleStep);
                        } else if (ctrlHeld) {
                            ws.placeHeightAccumM = std::clamp(ws.placeHeightAccumM + (wheel > 0.f ? 0.05f : -0.05f), minPlaceH, maxPlaceH);
                        } else {
                            ws.dist = std::clamp(ws.dist - wheel * 0.45f, std::max(0.8f, ws.radius * 0.9f), std::max(8.f, ws.radius * 7.f));
                        }
                    }
                    ws.placeAngleDeg = ra2::chassis::snapAngleDeg(ws.placeAngleAccumDeg, wsAngleStep);
                    ws.placeAngleDeg = std::fmod(ws.placeAngleDeg, 360.f);
                    if (ws.placeAngleDeg < 0.f) ws.placeAngleDeg += 360.f;
                    ws.placeHeightM = std::clamp(std::round(ws.placeHeightAccumM / 0.025f) * 0.025f, minPlaceH, maxPlaceH);
                } else if (mouseInVp && !overPaintVpBtn && std::fabs(wheel) > 1e-4f) {
                    if (inPaintShopTab && ws.paintEffect == ra2::paint::PaintEffect::Decals && shiftHeld) {
                        ws.paintDecalAngleDeg = std::fmod(ws.paintDecalAngleDeg + (wheel > 0.f ? 15.f : -15.f) + 360.f, 360.f);
                    } else {
                        ws.dist = std::clamp(ws.dist - wheel * 0.45f, std::max(0.8f, ws.radius * 0.9f), std::max(8.f, ws.radius * 7.f));
                    }
                }

                // 3D Transform Gizmo hit-testing & drag handling (takes priority over camera orbit).
                auto distPtToSeg2D = [](Vector2 p, Vector2 a, Vector2 b) -> float {
                    const float dx = b.x - a.x, dy = b.y - a.y;
                    const float l2 = dx * dx + dy * dy;
                    if (l2 < 1e-3f) return std::hypot(p.x - a.x, p.y - a.y);
                    const float t = std::clamp(((p.x - a.x) * dx + (p.y - a.y) * dy) / l2, 0.f, 1.f);
                    return std::hypot(p.x - (a.x + t * dx), p.y - (a.y + t * dy));
                };
                auto closestAxisParam = [](Vec3 orig, Vec3 dir, Vec3 p0, Vec3 axis) -> float {
                    const Vec3 w0{p0.x - orig.x, p0.y - orig.y, p0.z - orig.z};
                    const float a = axis.x * axis.x + axis.y * axis.y + axis.z * axis.z;
                    const float b = axis.x * dir.x + axis.y * dir.y + axis.z * dir.z;
                    const float c = dir.x * dir.x + dir.y * dir.y + dir.z * dir.z;
                    const float d = axis.x * w0.x + axis.y * w0.y + axis.z * w0.z;
                    const float e = dir.x * w0.x + dir.y * w0.y + dir.z * w0.z;
                    const float denom = a * c - b * b;
                    if (std::fabs(denom) < 1e-4f) return 0.f;
                    return (b * e - c * d) / denom;
                };
                auto rayPlaneHitRa2 = [](Vec3 orig, Vec3 dir, Vec3 planePt, Vec3 planeN, Vec3& outHit) -> bool {
                    const float denom = dir.x * planeN.x + dir.y * planeN.y + dir.z * planeN.z;
                    if (std::fabs(denom) < 1e-4f) return false;
                    const float t = ((planePt.x - orig.x) * planeN.x +
                                     (planePt.y - orig.y) * planeN.y +
                                     (planePt.z - orig.z) * planeN.z) / denom;
                    if (t < 0.f || t > 50.f) return false;
                    outHit = {orig.x + dir.x * t, orig.y + dir.y * t, orig.z + dir.z * t};
                    return true;
                };
                if (inComponentsTab && !ws.placingActive && ws.selPlacedComp >= 1 && ws.gizmoFrame.valid &&
                    ws.gizmoActiveAxis == WorkshopState::GizmoAxis::None) {
                    ws.gizmoHoverAxis = WorkshopState::GizmoAxis::None;
                    if (mouseInVp && !ws.dragging && !ws.draggingRight) {
                        const Camera3D wcam = makeWorkshopCam();
                        const Vector2 lm{mouse.x - vpRect.x, mouse.y - vpRect.y};
                        const Vec3 g0 = ws.gizmoFrame.origin;
                        const Vector2 s0 = GetWorldToScreenEx({g0.x, g0.y, -g0.z}, wcam, targetRtW, targetRtH);
                        float bestD = 11.f;
                        if (ws.gizmoFrame.canTranslate) {
                            auto testArr = [&](Vec3 ax, WorkshopState::GizmoAxis id) {
                                const Vector2 s1 = GetWorldToScreenEx(
                                    {g0.x + ax.x * gizmoLen, g0.y + ax.y * gizmoLen, -(g0.z + ax.z * gizmoLen)},
                                    wcam, targetRtW, targetRtH);
                                const float d = distPtToSeg2D(lm, s0, s1);
                                if (d < bestD) { bestD = d; ws.gizmoHoverAxis = id; }
                            };
                            testArr({1.f, 0.f, 0.f}, WorkshopState::GizmoAxis::MoveX);
                            testArr({0.f, 1.f, 0.f}, WorkshopState::GizmoAxis::MoveY);
                            testArr({0.f, 0.f, 1.f}, WorkshopState::GizmoAxis::MoveZ);
                            if (ws.gizmoHoverAxis == WorkshopState::GizmoAxis::None) {
                                const float sq = gizmoLen * 0.32f;
                                const Vector2 q0 = s0;
                                const Vector2 q1 = GetWorldToScreenEx({g0.x + sq, g0.y, -g0.z}, wcam, targetRtW, targetRtH);
                                const Vector2 q2 = GetWorldToScreenEx({g0.x + sq, g0.y, -(g0.z + sq)}, wcam, targetRtW, targetRtH);
                                const Vector2 q3 = GetWorldToScreenEx({g0.x, g0.y, -(g0.z + sq)}, wcam, targetRtW, targetRtH);
                                auto ptInQuad = [&](Vector2 p) -> bool {
                                    const Vector2 v[4] = {q0, q1, q2, q3};
                                    bool inside = false;
                                    for (int i = 0, j = 3; i < 4; j = i++) {
                                        if (((v[i].y > p.y) != (v[j].y > p.y)) &&
                                            (p.x < (v[j].x - v[i].x) * (p.y - v[i].y) / ((v[j].y - v[i].y) + 1e-6f) + v[i].x))
                                            inside = !inside;
                                    }
                                    return inside;
                                };
                                if (ptInQuad(lm) || distPtToSeg2D(lm, q0, q2) < 9.f) {
                                    ws.gizmoHoverAxis = WorkshopState::GizmoAxis::MoveXZ;
                                }
                            }
                        }
                        if (ws.gizmoHoverAxis == WorkshopState::GizmoAxis::None) {
                            Vec3 ru, rv;
                            makePerpBasis(ws.gizmoFrame.rotAxis, ru, rv);
                            constexpr int kSegs = 48;
                            float bestR = 11.f;
                            for (int si = 0; si < kSegs; ++si) {
                                const float a0 = (2.f * PI * si) / kSegs;
                                const float a1 = (2.f * PI * (si + 1)) / kSegs;
                                const Vec3 p0{g0.x + (ru.x * std::cos(a0) + rv.x * std::sin(a0)) * gizmoRad,
                                              g0.y + (ru.y * std::cos(a0) + rv.y * std::sin(a0)) * gizmoRad,
                                              g0.z + (ru.z * std::cos(a0) + rv.z * std::sin(a0)) * gizmoRad};
                                const Vec3 p1{g0.x + (ru.x * std::cos(a1) + rv.x * std::sin(a1)) * gizmoRad,
                                              g0.y + (ru.y * std::cos(a1) + rv.y * std::sin(a1)) * gizmoRad,
                                              g0.z + (ru.z * std::cos(a1) + rv.z * std::sin(a1)) * gizmoRad};
                                const float d = distPtToSeg2D(lm,
                                    GetWorldToScreenEx({p0.x, p0.y, -p0.z}, wcam, targetRtW, targetRtH),
                                    GetWorldToScreenEx({p1.x, p1.y, -p1.z}, wcam, targetRtW, targetRtH));
                                if (d < bestR) { bestR = d; ws.gizmoHoverAxis = WorkshopState::GizmoAxis::Rotate; }
                            }
                        }
                    }
                }
                if (inComponentsTab && ws.gizmoActiveAxis != WorkshopState::GizmoAxis::None) {
                    if (IsMouseButtonPressed(MOUSE_BUTTON_RIGHT)) {
                        ws.gizmoActiveAxis = WorkshopState::GizmoAxis::None;
                        ws.gizmoPreview = {};
                        syncCompTransformFields();
                    } else if (ws.selPlacedComp >= 1 && ws.selPlacedComp < static_cast<int>(ws.loadedBot.components.size())) {
                        const Camera3D wcam = makeWorkshopCam();
                        const Ray ray = GetScreenToWorldRayEx({mouse.x - vpRect.x, mouse.y - vpRect.y}, wcam, targetRtW, targetRtH);
                        const Vec3 rOrig{ray.position.x, ray.position.y, -ray.position.z};
                        const Vec3 rDir{ray.direction.x, ray.direction.y, -ray.direction.z};
                        const Vec3 g0{ws.gizmoOrigPosXZ.x, ws.gizmoOrigHeight, ws.gizmoOrigPosXZ.z};
                        Vec3 np = ws.gizmoOrigPosXZ;
                        float nh = ws.gizmoOrigHeight;
                        float na = ws.gizmoOrigAngleDeg;
                        const float maxH = (ws.loadedBot.components.empty() || ws.loadedBot.components[0].chassisHeight <= 0.f)
                            ? ra2::chassis::kDefaultHeightM : ws.loadedBot.components[0].chassisHeight;
                        const float gridSnap = shiftHeld ? 0.05f : 0.005f;
                        auto snapG = [&](float v) { return std::round(v / gridSnap) * gridSnap; };
                        switch (ws.gizmoActiveAxis) {
                            case WorkshopState::GizmoAxis::MoveX: {
                                const float s = closestAxisParam(rOrig, rDir, g0, {1.f, 0.f, 0.f});
                                np.x = snapG(ws.gizmoOrigPosXZ.x + (s - ws.gizmoStartParam));
                                break;
                            }
                            case WorkshopState::GizmoAxis::MoveY: {
                                const float s = closestAxisParam(rOrig, rDir, g0, {0.f, 1.f, 0.f});
                                const float minGizH = ws.componentFreedom ? -1.5f : 0.f;
                                const float maxGizH = ws.componentFreedom ? 3.0f : maxH;
                                nh = std::clamp(snapG(ws.gizmoOrigHeight + (s - ws.gizmoStartParam)), minGizH, maxGizH);
                                break;
                            }
                            case WorkshopState::GizmoAxis::MoveZ: {
                                const float s = closestAxisParam(rOrig, rDir, g0, {0.f, 0.f, 1.f});
                                np.z = snapG(ws.gizmoOrigPosXZ.z + (s - ws.gizmoStartParam));
                                break;
                            }
                            case WorkshopState::GizmoAxis::MoveXZ: {
                                Vec3 hp;
                                if (rayPlaneHitRa2(rOrig, rDir, g0, {0.f, 1.f, 0.f}, hp)) {
                                    np.x = snapG(ws.gizmoOrigPosXZ.x + (hp.x - ws.gizmoStartPlanePt.x));
                                    np.z = snapG(ws.gizmoOrigPosXZ.z + (hp.z - ws.gizmoStartPlanePt.z));
                                }
                                break;
                            }
                            case WorkshopState::GizmoAxis::Rotate: {
                                const Vec3 ax = ws.gizmoFrame.rotAxis;
                                const float facing = std::fabs(rDir.x * ax.x + rDir.y * ax.y + rDir.z * ax.z);
                                Vec3 hp;
                                if (facing >= 0.12f && rayPlaneHitRa2(rOrig, rDir, ws.gizmoFrame.origin, ax, hp)) {
                                    const Vec3 v1{hp.x - ws.gizmoFrame.origin.x, hp.y - ws.gizmoFrame.origin.y, hp.z - ws.gizmoFrame.origin.z};
                                    const Vec3& v0 = ws.gizmoStartRotVec;
                                    const Vec3 cr{v0.y * v1.z - v0.z * v1.y, v0.z * v1.x - v0.x * v1.z, v0.x * v1.y - v0.y * v1.x};
                                    const float dAngle = std::atan2(cr.x * ax.x + cr.y * ax.y + cr.z * ax.z,
                                                                    v0.x * v1.x + v0.y * v1.y + v0.z * v1.z) * (180.f / PI);
                                    na = ws.gizmoOrigAngleDeg + dAngle;
                                } else {
                                    na = ws.gizmoOrigAngleDeg + (mouse.x - ws.gizmoStartMouseX) * 0.6f;
                                }
                                break;
                            }
                            default: break;
                        }
                        ws.gizmoPreview = ra2::placer::computeSubtreeTransformPreview(
                            ws.loadedBot, ws.assembled, ws.selPlacedComp, np, nh, na, catalog, wsAngleStep, ws.componentFreedom, &installMaxSphere);
                        ws.compEditX = TextFormat("%.3f", ws.gizmoPreview.appliedPosXZ.x);
                        ws.compEditY = TextFormat("%.3f", ws.gizmoPreview.appliedHeightM);
                        ws.compEditZ = TextFormat("%.3f", ws.gizmoPreview.appliedPosXZ.z);
                        ws.compEditAng = TextFormat("%.0f", ws.gizmoPreview.appliedAngleDeg);
                        if (!IsMouseButtonDown(MOUSE_BUTTON_LEFT)) {
                            if (ws.gizmoPreview.valid) {
                                BotComponent& rc = ws.loadedBot.components[static_cast<size_t>(ws.selPlacedComp)];
                                if (rc.parent <= 0) {
                                    rc.pos = {ws.gizmoPreview.appliedPosXZ.x, 0.f, ws.gizmoPreview.appliedPosXZ.z};
                                    rc.height = ws.gizmoPreview.appliedHeightM;
                                }
                                rc.angle = ws.gizmoPreview.appliedAngleDeg * (PI / 180.f);
                                rebuildWorkshopGpuFromBot(false);
                                if (!ra2::saveBotComponentsFile(ws.botPath, ws.loadedBot, ws.stockClass)) {
                                    showCompAlert("Failed to save transformed component.");
                                } else {
                                    refreshHqSlotViews();
                                }
                                playWorkshopSfx("sounds\\point_plotted.wav");
                            } else {
                                showCompAlert(ws.gizmoPreview.alert.empty() ? "Cannot move superstructure here." : ws.gizmoPreview.alert);
                            }
                            ws.gizmoActiveAxis = WorkshopState::GizmoAxis::None;
                            ws.gizmoPreview = {};
                            syncCompTransformFields();
                        }
                    }
                }

                if (mouseInVp && !overPaintVpBtn && !(inPaintShopTab && ws.paintEffectDropOpen)) {
                    if (IsMouseButtonPressed(MOUSE_BUTTON_RIGHT)) {
                        ws.draggingRight = true;
                        ws.pressPos = mouse;
                        ws.pressMoved = false;
                    }
                    if (IsMouseButtonPressed(MOUSE_BUTTON_LEFT) && !(inComponentsTab && ws.placingActive)) {
                        if (inComponentsTab && !ws.placingActive && ws.gizmoHoverAxis != WorkshopState::GizmoAxis::None &&
                            ws.selPlacedComp >= 1 && ws.gizmoFrame.valid) {
                            const Camera3D wcam = makeWorkshopCam();
                            const Ray ray = GetScreenToWorldRayEx({mouse.x - vpRect.x, mouse.y - vpRect.y}, wcam, targetRtW, targetRtH);
                            const Vec3 rOrig{ray.position.x, ray.position.y, -ray.position.z};
                            const Vec3 rDir{ray.direction.x, ray.direction.y, -ray.direction.z};
                            const BotComponent& rc = ws.loadedBot.components[static_cast<size_t>(ws.selPlacedComp)];
                            ws.gizmoActiveAxis = ws.gizmoHoverAxis;
                            ws.gizmoOrigPosXZ = {rc.pos.x, 0.f, rc.pos.z};
                            ws.gizmoOrigHeight = rc.height;
                            ws.gizmoOrigAngleDeg = rc.angle * (180.f / PI);
                            ws.gizmoStartMouseX = mouse.x;
                            const Vec3 g0 = ws.gizmoFrame.origin;
                            if (ws.gizmoActiveAxis == WorkshopState::GizmoAxis::MoveX)
                                ws.gizmoStartParam = closestAxisParam(rOrig, rDir, g0, {1.f, 0.f, 0.f});
                            else if (ws.gizmoActiveAxis == WorkshopState::GizmoAxis::MoveY)
                                ws.gizmoStartParam = closestAxisParam(rOrig, rDir, g0, {0.f, 1.f, 0.f});
                            else if (ws.gizmoActiveAxis == WorkshopState::GizmoAxis::MoveZ)
                                ws.gizmoStartParam = closestAxisParam(rOrig, rDir, g0, {0.f, 0.f, 1.f});
                            else if (ws.gizmoActiveAxis == WorkshopState::GizmoAxis::MoveXZ)
                                rayPlaneHitRa2(rOrig, rDir, g0, {0.f, 1.f, 0.f}, ws.gizmoStartPlanePt);
                            else if (ws.gizmoActiveAxis == WorkshopState::GizmoAxis::Rotate) {
                                Vec3 hp;
                                if (rayPlaneHitRa2(rOrig, rDir, g0, ws.gizmoFrame.rotAxis, hp)) {
                                    ws.gizmoStartRotVec = {hp.x - g0.x, hp.y - g0.y, hp.z - g0.z};
                                } else {
                                    ws.gizmoStartRotVec = {1.f, 0.f, 0.f};
                                }
                            }
                            ws.gizmoPreview = ra2::placer::computeSubtreeTransformPreview(
                                ws.loadedBot, ws.assembled, ws.selPlacedComp,
                                ws.gizmoOrigPosXZ, ws.gizmoOrigHeight, ws.gizmoOrigAngleDeg, catalog, wsAngleStep, ws.componentFreedom, &installMaxSphere);
                            activeTextInputId = -1;
                        } else {
                            ws.dragging = true;
                            ws.pressPos = mouse;
                            ws.pressMoved = false;
                        }
                    }
                }
                if (ws.draggingRight) {
                    if (std::hypot(mouse.x - ws.pressPos.x, mouse.y - ws.pressPos.y) > 4.f) ws.pressMoved = true;
                    if (!IsMouseButtonDown(MOUSE_BUTTON_RIGHT)) {
                        if (inComponentsTab && ws.placingActive && !ws.pressMoved) {
                            ws.placingActive = false;
                            ws.placeHasCandidate = false;
                        }
                        ws.draggingRight = false;
                    } else if (ws.hasGeometry) {
                        const Vector2 md = GetMouseDelta();
                        ws.yaw -= md.x * 0.45f;
                        ws.pitch = std::clamp(ws.pitch + md.y * 0.40f, -65.f, 80.f);
                    }
                }
                if (ws.dragging) {
                    if (std::hypot(mouse.x - ws.pressPos.x, mouse.y - ws.pressPos.y) > 4.f) ws.pressMoved = true;
                    if (!IsMouseButtonDown(MOUSE_BUTTON_LEFT)) {
                        if (inComponentsTab && !ws.placingActive && !ws.pressMoved && mouseInVp && ws.hasGeometry) {
                            const Camera3D wcam = makeWorkshopCam();
                            const Ray ray = GetScreenToWorldRayEx({mouse.x - vpRect.x, mouse.y - vpRect.y}, wcam, targetRtW, targetRtH);
                            const Vec3 rOrig{ray.position.x, ray.position.y, -ray.position.z};
                            const Vec3 rDir{ray.direction.x, ray.direction.y, -ray.direction.z};
                            int bestComp = -1;
                            float bestT = 1e9f;
                            for (const PlacedPart& pp : wsLiveAssembled.parts) {
                                if (pp.componentIndex < 1 || !pp.model) continue;
                                const ComponentStats* pst = catalog.statsFor(ws.loadedBot.components[pp.componentIndex].file);
                                const auto obbs = ra2::placer::extractComponentObbs(*pp.model, pp.world, &pp, pst);
                                for (const auto& o : obbs) {
                                    float t = 0.f;
                                    if (ra2::placer::rayIntersectsObb(rOrig, rDir, o, t) && t < bestT) {
                                        bestT = t;
                                        bestComp = pp.componentIndex;
                                    }
                                }
                            }
                            if (bestComp != ws.selPlacedComp) {
                                const bool wasEndPreview = ws.burstPreviewEnd;
                                ws.selPlacedComp = bestComp;
                                ws.burstPreviewEnd = false;
                                if (wasEndPreview) rebuildWorkshopGpuFromBot(false);
                            }
                            if (bestComp >= 1) playUiClick();
                        } else if (inWiringTab && !ws.pressMoved && mouseInVp && ws.hasGeometry) {
                            if (ws.wireHoverComp >= 1 && ws.wireSelCtrl >= 0 &&
                                ws.wireSelCtrl < static_cast<int>(ws.loadedBot.controls.size())) {
                                const BotControl& selC = ws.loadedBot.controls[static_cast<size_t>(ws.wireSelCtrl)];
                                ws.wireConnModalOpen = true;
                                ws.wireConnCompIdx = ws.wireHoverComp;
                                ws.wireConnCtrlIdx = ws.wireSelCtrl;
                                ws.wireConnAct0 = ra2::wiring::getLinkAction(ws.loadedBot, ws.wireHoverComp, selC.kind[0], selC.kind[1], 0);
                                ws.wireConnAct1 = ra2::wiring::getLinkAction(ws.loadedBot, ws.wireHoverComp, selC.kind[0], selC.kind[1], 1);
                                ws.wireConnDropOpen = -1;
                                playUiClick();
                            }
                        } else if (inPaintShopTab && !ws.pressMoved && mouseInVp && !overPaintVpBtn &&
                                   !ws.paintEffectDropOpen && ws.hasGeometry && !ws.loadedBot.components.empty()) {
                            const Camera3D wcam = makeWorkshopCam();
                            const Ray ray = GetScreenToWorldRayEx({mouse.x - vpRect.x, mouse.y - vpRect.y}, wcam, targetRtW, targetRtH);
                            const Vec3 rOrig{ray.position.x, ray.position.y, -ray.position.z};
                            const Vec3 rDir{ray.direction.x, ray.direction.y, -ray.direction.z};
                            const auto hit = ra2::paint::raycastChassisMesh(ws.loadedBot.components[0], ws.paintPanels, rOrig, rDir);
                            if (hit.hit && hit.panelIdx >= 0) {
                                bool applied = false;
                                switch (ws.paintEffect) {
                                    case ra2::paint::PaintEffect::ColorFill: {
                                        const auto col = ra2::paint::sampleColorPicker(
                                            colorPickerCpu.empty() ? nullptr : &colorPickerCpu,
                                            ws.paintHueU, ws.paintSatV, ws.paintLum);
                                        pushPaintUndo();
                                        ra2::paint::applyColorFillPanel(ws.paintCanvas, ws.paintPanels, hit.panelIdx, col);
                                        applied = true;
                                        break;
                                    }
                                    case ra2::paint::PaintEffect::TextureFill:
                                        if (!ws.paintSelCpu.empty()) {
                                            pushPaintUndo();
                                            ra2::paint::applyTextureFillPanel(ws.paintCanvas, ws.paintPanels, hit.panelIdx, ws.paintSelCpu);
                                            applied = true;
                                        }
                                        break;
                                    case ra2::paint::PaintEffect::SurfaceLayers:
                                        if (!ws.paintSelCpu.empty()) {
                                            pushPaintUndo();
                                            ra2::paint::applySurfaceLayerPanel(ws.paintCanvas, ws.paintPanels, hit.panelIdx, ws.paintSelCpu);
                                            applied = true;
                                        }
                                        break;
                                    case ra2::paint::PaintEffect::EdgeLines:
                                        if (!ws.paintSelCpu.empty() && ws.paintEdgeSel >= 0 &&
                                            ws.paintEdgeSel < static_cast<int>(paintLib.edgeStyles.size())) {
                                            pushPaintUndo();
                                            ra2::paint::applyEdgeLinePanel(ws.paintCanvas, ws.paintPanels, hit.panelIdx,
                                                                           paintLib.edgeStyles[ws.paintEdgeSel], ws.paintSelCpu);
                                            applied = true;
                                        }
                                        break;
                                    case ra2::paint::PaintEffect::Decals:
                                        if (!ws.paintSelCpu.empty()) {
                                            pushPaintUndo();
                                            ra2::paint::applyDecal(ws.paintCanvas, ws.paintPanels, hit.panelIdx,
                                                                   hit.u * ra2::paint::kChassisTexSize,
                                                                   hit.v * ra2::paint::kChassisTexSize,
                                                                   ws.paintDecalSize, ws.paintSelCpu,
                                                                   ws.paintDecalAngleDeg * DEG2RAD);
                                            applied = true;
                                        }
                                        break;
                                }
                                if (applied) {
                                    commitPaintCanvasToBot();
                                    playUiClick();
                                }
                            }
                        }
                        ws.dragging = false;
                    } else if (ws.pressMoved && ws.hasGeometry) {
                        const Vector2 md = GetMouseDelta();
                        ws.yaw -= md.x * 0.45f;
                        ws.pitch = std::clamp(ws.pitch + md.y * 0.40f, -65.f, 80.f);
                    }
                }

                ws.placeHasCandidate = false;
                if (inComponentsTab && ws.placingActive && ws.compPreviewModel) {
                    const Camera3D wcam = makeWorkshopCam();
                    const Vector2 localM{mouse.x - vpRect.x, mouse.y - vpRect.y};
                    // Only update XZ / host snap when neither Shift (rotate) nor Ctrl (height) is held.
                    if (!shiftHeld && !ctrlHeld && mouseInVp) {
                        const Ray hostRay = GetScreenToWorldRayEx(localM, wcam, targetRtW, targetRtH);
                        auto rayBoxHit = [](const Ray& r, Vector3 center, float half) -> float {
                            float tmin = 0.f, tmax = 1e9f;
                            const float o[3] = {r.position.x, r.position.y, r.position.z};
                            const float d[3] = {r.direction.x, r.direction.y, r.direction.z};
                            const float c[3] = {center.x, center.y, center.z};
                            for (int a = 0; a < 3; ++a) {
                                const float mn = c[a] - half, mx = c[a] + half;
                                if (std::fabs(d[a]) < 1e-6f) {
                                    if (o[a] < mn || o[a] > mx) return -1.f;
                                } else {
                                    float t1 = (mn - o[a]) / d[a], t2 = (mx - o[a]) / d[a];
                                    if (t1 > t2) std::swap(t1, t2);
                                    tmin = std::max(tmin, t1);
                                    tmax = std::min(tmax, t2);
                                    if (tmin > tmax) return -1.f;
                                }
                            }
                            return (tmin >= 0.f) ? tmin : -1.f;
                        };
                        int bestSlot = -1;
                        float bestRayT = 1e9f;
                        for (size_t si = 0; si < wsHostSlots.size(); ++si) {
                            const Vector3 wp{wsHostSlots[si].worldPos.x, wsHostSlots[si].worldPos.y, -wsHostSlots[si].worldPos.z};
                            const float hitT = rayBoxHit(hostRay, wp, 0.042f);
                            if (hitT >= 0.f && hitT < bestRayT) {
                                bestRayT = hitT;
                                bestSlot = static_cast<int>(si);
                            }
                        }
                        if (bestSlot < 0) {
                            float bestPx = 32.f;
                            float bestDepth = 1e9f;
                            for (size_t si = 0; si < wsHostSlots.size(); ++si) {
                                const Vector3 wp{wsHostSlots[si].worldPos.x, wsHostSlots[si].worldPos.y, -wsHostSlots[si].worldPos.z};
                                const Vector2 sp = GetWorldToScreenEx(wp, wcam, targetRtW, targetRtH);
                                const float d = std::hypot(localM.x - sp.x, localM.y - sp.y);
                                const float depth = Vector3Distance(wcam.position, wp);
                                if (d < bestPx || (std::fabs(d - bestPx) < 1e-2f && depth < bestDepth)) {
                                    bestPx = d;
                                    bestDepth = depth;
                                    bestSlot = static_cast<int>(si);
                                }
                            }
                        }
                        if (bestSlot >= 0) {
                            ws.placeSnapHostSlot = bestSlot;
                        } else {
                            ws.placeSnapHostSlot = -1;
                            if (std::fabs(hostRay.direction.y) > 1e-4f) {
                                const float t = (ws.placeHeightM - hostRay.position.y) / hostRay.direction.y;
                                if (t > 0.f && t < 20.f) {
                                    const float hx = hostRay.position.x + hostRay.direction.x * t;
                                    const float hz = hostRay.position.z + hostRay.direction.z * t;
                                    ws.placePosXZ = {hx, 0.f, -hz};
                                    ws.placeHasPos = true;
                                }
                            }
                        }
                    }
                    const ComponentStats* cst = catalog.statsFor(ws.compActiveFile);
                    const std::string compType = (cst && !cst->base.empty()) ? cst->base : std::string("Component");
                    if (ws.placeSnapHostSlot >= 0 && ws.placeSnapHostSlot < static_cast<int>(wsHostSlots.size())) {
                        const auto& sl = wsHostSlots[ws.placeSnapHostSlot];
                        ws.placeCandidate = ra2::placer::makeAttachedPlacement(
                            compType, ws.compActiveFile, sl.parentComp, sl.parentMount, ws.compSelectedMountId, ws.placeAngleDeg, wsAngleStep);
                        ws.placeHasCandidate = true;
                    } else if (ws.placeHasPos) {
                        ws.placeCandidate = ra2::placer::makeChassisPlacement(
                            compType, ws.compActiveFile, ws.compSelectedMountId,
                            ws.placePosXZ, ws.placeHeightM, ws.placeAngleDeg, wsAngleStep);
                        ws.placeHasCandidate = true;
                    }
                    if (ws.placeHasCandidate) {
                        ws.placeGroup = ra2::placer::buildAndValidateMirroredPlacement(
                            ws.loadedBot, wsLiveAssembled, ws.placeCandidate, *ws.compPreviewModel, catalog,
                            ws.mirrorX, ws.mirrorZ, wsAngleStep, ws.componentFreedom, &installMaxSphere);
                        ws.placeCandidateWorld = ws.placeGroup.items.empty()
                            ? ra2::Mat4{}
                            : ws.placeGroup.items[0].world;
                        ws.placeValidation = {ws.placeGroup.allValid, ws.placeGroup.alert};
                    } else {
                        ws.placeGroup = {};
                    }
                } else {
                    ws.placeSnapHostSlot = -1;
                }

                // Hover ray-picking for wireable components in Wiring tab.
                if (inWiringTab && mouseInVp && !ws.wireDragging && !ws.dragging && !ws.draggingRight && ws.hasGeometry) {
                    const Camera3D wcam = makeWorkshopCam();
                    const Ray ray = GetScreenToWorldRayEx({mouse.x - vpRect.x, mouse.y - vpRect.y}, wcam, targetRtW, targetRtH);
                    const Vec3 rOrig{ray.position.x, ray.position.y, -ray.position.z};
                    const Vec3 rDir{ray.direction.x, ray.direction.y, -ray.direction.z};
                    int bestComp = -1;
                    float bestT = 1e9f;
                    for (const PlacedPart& pp : wsLiveAssembled.parts) {
                        if (pp.componentIndex < 1 || pp.componentIndex >= static_cast<int>(ws.loadedBot.components.size()) || !pp.model) continue;
                        const BotComponent& bc = ws.loadedBot.components[static_cast<size_t>(pp.componentIndex)];
                        if (!ra2::wiring::isWireableComponentType(bc.type)) continue;
                        const ComponentStats* pst = catalog.statsFor(bc.file);
                        const auto obbs = ra2::placer::extractComponentObbs(*pp.model, pp.world, &pp, pst);
                        for (const auto& o : obbs) {
                            float t = 0.f;
                            if (ra2::placer::rayIntersectsObb(rOrig, rDir, o, t) && t < bestT) {
                                bestT = t;
                                bestComp = pp.componentIndex;
                            }
                        }
                    }
                    ws.wireHoverComp = bestComp;
                } else if (!inWiringTab) {
                    ws.wireHoverComp = -1;
                }

                // Paint Shop hover raycast & live Decal preview.
                if (inPaintShopTab && mouseInVp && !overPaintVpBtn && !ws.dragging && !ws.draggingRight &&
                    !ws.paintEffectDropOpen && ws.hasGeometry && !ws.loadedBot.components.empty()) {
                    const Camera3D wcam = makeWorkshopCam();
                    const Ray ray = GetScreenToWorldRayEx({mouse.x - vpRect.x, mouse.y - vpRect.y}, wcam, targetRtW, targetRtH);
                    const Vec3 rOrig{ray.position.x, ray.position.y, -ray.position.z};
                    const Vec3 rDir{ray.direction.x, ray.direction.y, -ray.direction.z};
                    const auto hit = ra2::paint::raycastChassisMesh(ws.loadedBot.components[0], ws.paintPanels, rOrig, rDir);
                    if (ws.paintEffect == ra2::paint::PaintEffect::Decals) {
                        ws.paintHoverPanel = -1;
                        if (hit.hit && hit.panelIdx >= 0 && !ws.paintSelCpu.empty() && !ws.paintCanvas.empty()) {
                            ws.paintPreviewCanvas = ws.paintCanvas;
                            ra2::paint::applyDecal(ws.paintPreviewCanvas, ws.paintPanels, hit.panelIdx,
                                                   hit.u * ra2::paint::kChassisTexSize,
                                                   hit.v * ra2::paint::kChassisTexSize,
                                                   ws.paintDecalSize, ws.paintSelCpu,
                                                   ws.paintDecalAngleDeg * DEG2RAD);
                            uploadPaintCanvasToGpu(ws.paintPreviewCanvas);
                            ws.paintPreviewActive = true;
                        } else if (ws.paintPreviewActive) {
                            uploadPaintCanvasToGpu(ws.paintCanvas);
                            ws.paintPreviewActive = false;
                        }
                    } else {
                        if (ws.paintPreviewActive) {
                            uploadPaintCanvasToGpu(ws.paintCanvas);
                            ws.paintPreviewActive = false;
                        }
                        ws.paintHoverPanel = hit.hit ? hit.panelIdx : -1;
                    }
                } else {
                    ws.paintHoverPanel = -1;
                    if (ws.paintPreviewActive) {
                        uploadPaintCanvasToGpu(ws.paintCanvas);
                        ws.paintPreviewActive = false;
                    }
                }

                renderWorkshopScene(ws.viewportRt, ws.vpW, ws.vpH, !inPaintShopTab, inComponentsTab || inWiringTab);
                DrawTextureRec(ws.viewportRt.texture,
                               {0.f, 0.f, static_cast<float>(ws.vpW), -static_cast<float>(ws.vpH)},
                               {vpRect.x, vpRect.y}, WHITE);
                DrawRectangleLinesEx(vpRect, 1.f, Color{155, 160, 168, 240});

                if (inPaintShopTab) {
                    if (uiRa2Button(paintExpBtnRect, "Export Paint Template", false, ws.hasGeometry, 12)) {
                        ws.paintEffectDropOpen = false;
                        ws.paintExportName = ws.name.empty() ? "My Robot texture" : (ws.name + " texture");
                        ws.paintExportCurrent = false;
                        ws.paintExportModalOpen = true;
                        activeTextInputId = 75;
                    }
                    if (uiRa2Button(paintImpBtnRect, "Import Custom Paint", false, ws.hasGeometry, 12)) {
                        ws.paintEffectDropOpen = false;
                        ws.paintCustomList = ra2::paint::scanCustomTextures(exeDir / "OpenRA2_CustomTextures", assets);
                        ws.paintImportSel = 0;
                        ws.paintImportScroll = 0.f;
                        ws.paintImportPrevPath.clear();
                        if (ws.paintImportPrevTex.id) { UnloadTexture(ws.paintImportPrevTex); ws.paintImportPrevTex = {}; }
                        if (!ws.paintCustomList.empty()) loadPaintImportPreview(ws.paintCustomList[0].fullPath);
                        ws.paintImportModalOpen = true;
                    }
                    if (texMouseZr.id) {
                        DrawTexture(texMouseZr, static_cast<int>(vpRect.x + vpRect.width - texMouseZr.width - 8.f),
                                    static_cast<int>(vpRect.y + vpRect.height - texMouseZr.height - 4.f), WHITE);
                    }
                }

                if (inWiringTab) {
                    // Floating selected-control badge projected above the blue ControlBoard stem.
                    if (ws.wireSelCtrl >= 0 && ws.wireSelCtrl < static_cast<int>(ws.loadedBot.controls.size())) {
                        const BotControl& selC = ws.loadedBot.controls[static_cast<size_t>(ws.wireSelCtrl)];
                        Vector3 cbPos{0.f, 0.08f, 0.f};
                        for (size_t bi = 1; bi < ws.loadedBot.components.size(); ++bi) {
                            if (ws.loadedBot.components[bi].type == "ControlBoard") {
                                for (const PlacedPart& pp : ws.assembled.parts) {
                                    if (pp.componentIndex == static_cast<int>(bi)) {
                                        cbPos = {pp.world.m[3][0], pp.world.m[3][1], -pp.world.m[3][2]};
                                        break;
                                    }
                                }
                                break;
                            }
                        }
                        const float chH = (!ws.loadedBot.components.empty() && ws.loadedBot.components[0].chassisHeight > 0.f)
                            ? ws.loadedBot.components[0].chassisHeight : ra2::chassis::kDefaultHeightM;
                        const Vector2 sp = GetWorldToScreenEx({cbPos.x, chH + 0.42f, cbPos.z}, makeWorkshopCam(), targetRtW, targetRtH);
                        const float bx = std::clamp(vpRect.x + sp.x - 24.f, vpRect.x + 8.f, vpRect.x + vpRect.width - 56.f);
                        const float by = std::clamp(vpRect.y + sp.y - 26.f, vpRect.y + 8.f, vpRect.y + vpRect.height - 52.f);
                        const Texture2D iconTex = (selC.kind[2] == ra2::wiring::kCtrlSwitch) ? texCtrlIconSwitch.tex
                                                : (selC.kind[2] == ra2::wiring::kCtrlButton) ? texCtrlIconButton.tex
                                                                                             : texCtrlIconAnalog.tex;
                        const char* kindLbl = (selC.kind[2] == ra2::wiring::kCtrlSwitch) ? "SWITCH"
                                            : (selC.kind[2] == ra2::wiring::kCtrlButton) ? "BUTTON" : "ANALOG";
                        if (iconTex.id) {
                            DrawTexturePro(iconTex, {0, 0, static_cast<float>(iconTex.width), static_cast<float>(iconTex.height)},
                                           {bx + 8.f, by, 32.f, 28.f}, {0, 0}, 0.f, WHITE);
                        } else {
                            DrawRectangleRec({bx + 8.f, by, 32.f, 28.f}, Color{230, 230, 235, 240});
                        }
                        const int kw = MeasureText(kindLbl, 10);
                        drawTextOutlined(kindLbl, static_cast<int>(bx + 24.f - kw * 0.5f), static_cast<int>(by + 30.f), 10, WHITE);
                    }
                    if (ws.wireHoverComp >= 1 && ws.wireHoverComp < static_cast<int>(ws.loadedBot.components.size())) {
                        const BotComponent& hc = ws.loadedBot.components[static_cast<size_t>(ws.wireHoverComp)];
                        const ComponentStats* hst = catalog.statsFor(hc.file);
                        std::string tip = (hst && !hst->displayName.empty()) ? hst->displayName : hc.type;
                        if (ws.wireSelCtrl >= 0 && ws.wireSelCtrl < static_cast<int>(ws.loadedBot.controls.size())) {
                            const BotControl& selC = ws.loadedBot.controls[static_cast<size_t>(ws.wireSelCtrl)];
                            const std::string a0 = ra2::wiring::getLinkAction(ws.loadedBot, ws.wireHoverComp, selC.kind[0], selC.kind[1], 0);
                            const std::string a1 = ra2::wiring::getLinkAction(ws.loadedBot, ws.wireHoverComp, selC.kind[0], selC.kind[1], 1);
                            if (!a0.empty() || !a1.empty()) {
                                tip += " [";
                                if (!a0.empty()) tip += a0;
                                if (!a0.empty() && !a1.empty()) tip += " / ";
                                if (!a1.empty()) tip += a1;
                                tip += "]";
                            }
                        }
                        const int tw = MeasureText(tip.c_str(), 12);
                        const Rectangle tt{std::clamp(mouse.x + 12.f, vpRect.x + 4.f, vpRect.x + vpRect.width - tw - 16.f),
                                           std::max(vpRect.y + 4.f, mouse.y - 24.f),
                                           static_cast<float>(tw + 12), 20.f};
                        DrawRectangleRec(tt, Color{18, 22, 28, 238});
                        DrawRectangleLinesEx(tt, 1.f, Color{95, 225, 255, 230});
                        DrawText(tip.c_str(), static_cast<int>(tt.x + 6.f), static_cast<int>(tt.y + 4.f), 12, WHITE);
                    }
                    if (texMouseZr.id) {
                        DrawTexture(texMouseZr, static_cast<int>(vpRect.x + vpRect.width - texMouseZr.width - 8.f),
                                    static_cast<int>(vpRect.y + vpRect.height - texMouseZr.height - 4.f), WHITE);
                    }
                }

                if (inComponentsTab) {
                    if (gizmoDragging && !ws.gizmoPreview.subtreeIndices.empty()) {
                        const char* modeLbl =
                            ws.gizmoActiveAxis == WorkshopState::GizmoAxis::MoveX ? "Move X" :
                            ws.gizmoActiveAxis == WorkshopState::GizmoAxis::MoveY ? "Move Y" :
                            ws.gizmoActiveAxis == WorkshopState::GizmoAxis::MoveZ ? "Move Z" :
                            ws.gizmoActiveAxis == WorkshopState::GizmoAxis::MoveXZ ? "Move XZ" : "Rotate";
                        const char* gHud = TextFormat("%s  |  X=%+.3f  Y=%.3f  Z=%+.3f  Ang=%.0f deg  [%zu parts]  (Shift: 0.05m grid, RMB: cancel)",
                            modeLbl, ws.gizmoPreview.appliedPosXZ.x, ws.gizmoPreview.appliedHeightM,
                            ws.gizmoPreview.appliedPosXZ.z, ws.gizmoPreview.appliedAngleDeg,
                            ws.gizmoPreview.subtreeIndices.size());
                        const int gw = MeasureText(gHud, 12) + 16;
                        const Rectangle gRec{vpRect.x + 8.f, vpRect.y + 8.f, static_cast<float>(std::min<int>(gw, static_cast<int>(vpRect.width - 16.f))), 22.f};
                        DrawRectangleRec(gRec, Color{14, 18, 24, 225});
                        DrawRectangleLinesEx(gRec, 1.f, ws.gizmoPreview.valid ? Color{95, 235, 130, 235} : Color{255, 95, 95, 235});
                        DrawText(fitText(gHud, static_cast<int>(gRec.width - 12.f), 12).c_str(),
                                 static_cast<int>(gRec.x + 7.f), static_cast<int>(gRec.y + 5.f), 12,
                                 ws.gizmoPreview.valid ? Color{195, 255, 205, 255} : Color{255, 165, 165, 255});
                    }
                    const char* clsStr = ws.hasGeometry
                        ? (useWeight7 ? weightTier7Name(ra2::classifyMass7(ws.weightKg)) : stockWeightName(ws.stockClass))
                        : "Lightweight";
                    const Rectangle wtBar{vpRect.x + 8.f, vpRect.y + vpRect.height - 54.f, 260.f, 22.f};
                    DrawRectangleRec(wtBar, Color{14, 16, 20, 215});
                    DrawText(TextFormat("Weight: %.1f   Classification: %s", ws.weightKg, clsStr),
                             static_cast<int>(wtBar.x + 8.f), static_cast<int>(wtBar.y + 4.f), 13, Color{185, 205, 255, 255});

                    const bool canRemove = (ws.selPlacedComp >= 1 && !ws.placingActive);
                    const Rectangle rmBtn{vpRect.x + (vpRect.width - 56.f) * 0.5f, vpRect.y + vpRect.height - 40.f, 56.f, 34.f};
                    const bool rmHov = !gUiInputBlocked && canRemove && CheckCollisionPointRec(mouse, rmBtn);
                    if (texRemoveBtn.id) {
                        DrawTexturePro(texRemoveBtn,
                                       {0, 0, static_cast<float>(texRemoveBtn.width), static_cast<float>(texRemoveBtn.height)},
                                       rmBtn, {0, 0}, 0.f,
                                       canRemove ? (rmHov ? Color{255, 255, 255, 255} : Color{230, 230, 235, 245})
                                                 : Color{130, 130, 135, 110});
                    } else {
                        DrawRectangleRec(rmBtn, canRemove ? (rmHov ? Color{145, 70, 70, 240} : Color{110, 50, 50, 230}) : Color{50, 50, 55, 150});
                        DrawRectangleLinesEx(rmBtn, 1.f, canRemove ? WHITE : GRAY);
                        DrawText("REMOVE", static_cast<int>(rmBtn.x + 12.f), static_cast<int>(rmBtn.y + 8.f), 12, canRemove ? WHITE : GRAY);
                    }
                    const bool delPressed = canRemove && (IsKeyPressed(KEY_DELETE) || IsKeyPressed(KEY_BACKSPACE));
                    if ((rmHov && IsMouseButtonPressed(MOUSE_BUTTON_LEFT)) || delPressed) {
                        const int removedCnt = ra2::placer::removeComponentSubtree(ws.loadedBot, ws.selPlacedComp);
                        if (removedCnt > 0) {
                            playWorkshopSfx("sounds\\cmp_removal.wav");
                            ws.selPlacedComp = -1;
                            rebuildWorkshopGpuFromBot(false);
                            if (!ra2::saveBotComponentsFile(ws.botPath, ws.loadedBot, ws.stockClass)) {
                                showCompAlert("Failed to save component removal.");
                            } else {
                                refreshHqSlotViews();
                            }
                        }
                    }

                    if (ws.placingActive && ws.placeHasCandidate && mouseInVp && IsMouseButtonPressed(MOUSE_BUTTON_LEFT)) {
                        if (ws.placeGroup.allValid && !ws.placeGroup.items.empty()) {
                            for (const auto& item : ws.placeGroup.items) {
                                ws.loadedBot.components.push_back(item.comp);
                            }
                            const ComponentStats* cst = catalog.statsFor(ws.compActiveFile);
                            if (cst && !cst->attachSound.empty() && gUiAudio && gUiAudio->isEnabled() && gUiAudio->effectiveSfxGain() > 1e-4f) {
                                gUiAudio->play2D(cst->attachSound, 0.70f, 1.0f, ra2::audio::AudioBus::Sfx);
                            } else {
                                playUiClick();
                            }
                            ws.placingActive = false;
                            ws.placeHasCandidate = false;
                            ws.placeHasPos = false;
                            ws.placeSnapHostSlot = -1;
                            ws.placeGroup = {};
                            ws.selPlacedComp = -1;
                            rebuildWorkshopGpuFromBot(false, false);
                            if (!ra2::saveBotComponentsFile(ws.botPath, ws.loadedBot, ws.stockClass)) {
                                showCompAlert("Failed to save robot components.");
                            } else {
                                refreshHqSlotViews();
                            }
                        } else {
                            showCompAlert(ws.placeGroup.alert);
                        }
                    }

                    if (ws.placingActive) {
                        const char* mirStr = (ws.mirrorX && ws.mirrorZ) ? "  Mirror: X+Z"
                                           : ws.mirrorX                 ? "  Mirror: X"
                                           : ws.mirrorZ                 ? "  Mirror: Z"
                                                                        : "";
                        const char* frStr = ws.componentFreedom ? "  [FREEDOM]" : "";
                        const char* hudTxt = TextFormat("Angle: %.0f deg (%.0f step)  Height: %.2fm%s%s",
                                                        ws.placeAngleDeg, wsAngleStep, ws.placeHeightM, mirStr, frStr);
                        const float hudW = std::max(368.f, static_cast<float>(MeasureText(hudTxt, 11) + 18));
                        const Rectangle pHud{vpRect.x + 10.f, vpRect.y + 10.f, hudW, 26.f};
                        DrawRectangleRec(pHud, Color{16, 20, 26, 210});
                        DrawRectangleLinesEx(pHud, 1.f, ws.placeValidation.valid ? Color{120, 210, 140, 210} : Color{235, 90, 90, 220});
                        DrawText(hudTxt, static_cast<int>(pHud.x + 8.f), static_cast<int>(pHud.y + 7.f), 11, WHITE);
                    }
                    if (texShiftRotate.id) {
                        DrawTexture(texShiftRotate, static_cast<int>(vpRect.x + 8.f),
                                    static_cast<int>(vpRect.y + vpRect.height - texShiftRotate.height - 4.f), WHITE);
                    }
                    if (texMouseAzr.id) {
                        DrawTexture(texMouseAzr, static_cast<int>(vpRect.x + vpRect.width - texMouseAzr.width - 8.f),
                                    static_cast<int>(vpRect.y + vpRect.height - texMouseAzr.height - 6.f), WHITE);
                    }
                } else if (texMouseZr.id) {
                    DrawTexture(texMouseZr, static_cast<int>(vpRect.x + vpRect.width - texMouseZr.width - 8.f),
                                static_cast<int>(vpRect.y + vpRect.height - texMouseZr.height - 6.f), WHITE);
                } else {
                    DrawText("WHEEL-ZOOM  LMB-ROTATE", static_cast<int>(vpRect.x + vpRect.width - 170.f),
                             static_cast<int>(vpRect.y + vpRect.height - 20.f), 11, Color{160, 225, 160, 220});
                }
            }

            if (inStructureDesign) {
                const bool isStep2 = (ws.chassisSub == WorkshopState::ChassisSub::Structure2);
                const float bpSide = std::min(vpRect.width, vpRect.height);
                const Rectangle bpOuter{vpRect.x + (vpRect.width - bpSide) * 0.5f, vpRect.y, bpSide, bpSide};
                if (texBlueprint.id) {
                    DrawTexturePro(texBlueprint,
                                   {0, 0, static_cast<float>(texBlueprint.width), static_cast<float>(texBlueprint.height)},
                                   bpOuter, {0, 0}, 0.f, WHITE);
                } else {
                    DrawRectangleRec(bpOuter, Color{38, 52, 70, 255});
                }
                DrawRectangleLinesEx(bpOuter, 1.f, Color{185, 198, 214, 230});

                const float bpPad = 14.f;
                const Rectangle bpGrid{bpOuter.x + bpPad, bpOuter.y + bpPad, bpOuter.width - 2.f * bpPad, bpOuter.height - 2.f * bpPad};
                auto bpToScr = [&](const ra2::BotPoint2& p) -> Vector2 {
                    return {
                        bpGrid.x + (p.x / 1000.f) * bpGrid.width,
                        bpGrid.y + (p.y / 1000.f) * bpGrid.height
                    };
                };
                auto scrToBp = [&](Vector2 s) -> ra2::BotPoint2 {
                    float bx = std::clamp(((s.x - bpGrid.x) / bpGrid.width) * 1000.f, 0.f, 1000.f);
                    float by = std::clamp(((s.y - bpGrid.y) / bpGrid.height) * 1000.f, 0.f, 1000.f);
                    if (ws.sdSnap) {
                        bx = ra2::chassis::snapBp(bx);
                        by = ra2::chassis::snapBp(by);
                    } else {
                        bx = std::round(bx);
                        by = std::round(by);
                    }
                    return {bx, by};
                };

                // Draw crisp 20x20 grid (10 major squares of 100 units, 20 minor cells of 50 units).
                for (int gi = 0; gi <= 20; ++gi) {
                    const bool major = (gi % 2 == 0);
                    const float t = static_cast<float>(gi) / 20.f;
                    const Color gc = major ? Color{175, 192, 210, 120} : Color{140, 158, 178, 55};
                    const float gx = bpGrid.x + t * bpGrid.width;
                    const float gy = bpGrid.y + t * bpGrid.height;
                    DrawLine(static_cast<int>(gx), static_cast<int>(bpGrid.y), static_cast<int>(gx), static_cast<int>(bpGrid.y + bpGrid.height), gc);
                    DrawLine(static_cast<int>(bpGrid.x), static_cast<int>(gy), static_cast<int>(bpGrid.x + bpGrid.width), static_cast<int>(gy), gc);
                }

                // Interaction on Blueprint canvas.
                const bool inBp = !gUiInputBlocked && CheckCollisionPointRec(mouse, bpOuter);
                auto& activePoly = isStep2 ? ws.sdTop : ws.sdBottom;
                auto syncSdCoordFieldsFrom = [&](const std::vector<ra2::BotPoint2>& poly) {
                    if (poly.empty()) {
                        ws.sdSelVert = -1;
                        ws.sdEditX.clear();
                        ws.sdEditZ.clear();
                        return;
                    }
                    if (ws.sdSelVert < 0 || ws.sdSelVert >= static_cast<int>(poly.size())) {
                        ws.sdSelVert = 0;
                    }
                    ws.sdEditX = TextFormat("%.0f", poly[ws.sdSelVert].x);
                    ws.sdEditZ = TextFormat("%.0f", poly[ws.sdSelVert].y);
                };
                auto syncSdCoordFields = [&]() { syncSdCoordFieldsFrom(activePoly); };
                if (activePoly.empty()) {
                    if (ws.sdSelVert != -1 || !ws.sdEditX.empty() || !ws.sdEditZ.empty()) {
                        syncSdCoordFields();
                    }
                } else if (ws.sdSelVert < 0 || ws.sdSelVert >= static_cast<int>(activePoly.size())) {
                    syncSdCoordFields();
                } else if (activeTextInputId != 73 && activeTextInputId != 74 &&
                           ws.sdEditX.empty() && ws.sdEditZ.empty()) {
                    syncSdCoordFields();
                }
                int hoverVert = -1;
                if (!activePoly.empty()) {
                    float bestD = 13.f;
                    for (int vi = 0; vi < static_cast<int>(activePoly.size()); ++vi) {
                        const Vector2 sv = bpToScr(activePoly[vi]);
                        const float d = std::hypot(mouse.x - sv.x, mouse.y - sv.y);
                        if (d < bestD) { bestD = d; hoverVert = vi; }
                    }
                }

                std::string sdAlertMsg;
                bool sdShowPreviewPt = false;
                bool sdPreviewPtValid = true;
                ra2::BotPoint2 sdPreviewPtBp{};
                bool sdDrawPreviewEdge = false;
                bool sdShowCloseTarget = false;
                bool sdCloseTargetValid = true;

                auto drawTargetPoint = [](Vector2 p, Color col) {
                    DrawCircleLines(static_cast<int>(p.x), static_cast<int>(p.y), 6.5f, col);
                    DrawCircleLines(static_cast<int>(p.x), static_cast<int>(p.y), 5.5f, col);
                    DrawCircle(static_cast<int>(p.x), static_cast<int>(p.y), 2.f, col);
                };

                if (inBp && !isStep2 && !ws.sdClosed) {
                    const bool closeHover = (ws.sdBottom.size() >= 3) &&
                        (std::hypot(mouse.x - bpToScr(ws.sdBottom[0]).x, mouse.y - bpToScr(ws.sdBottom[0]).y) < 14.f);
                    const auto curBp = scrToBp(mouse);
                    std::string reason;
                    if (closeHover) {
                        sdShowCloseTarget = true;
                        sdCloseTargetValid = ra2::chassis::canCloseFreeformOutline(ws.sdBottom, &reason);
                        if (!sdCloseTargetValid) sdAlertMsg = reason;
                        sdDrawPreviewEdge = true;
                        sdPreviewPtBp = ws.sdBottom[0];
                        sdPreviewPtValid = sdCloseTargetValid;
                    } else {
                        sdShowPreviewPt = true;
                        sdPreviewPtBp = curBp;
                        sdPreviewPtValid = ra2::chassis::canPlaceFreeformPoint(ws.sdBottom, curBp, &reason);
                        if (!sdPreviewPtValid) sdAlertMsg = reason;
                        sdDrawPreviewEdge = !ws.sdBottom.empty();
                    }

                    if (IsMouseButtonPressed(MOUSE_BUTTON_LEFT)) {
                        ws.sdTool = WorkshopState::OutlineTool::Freeform;
                        if (closeHover) {
                            if (sdCloseTargetValid) {
                                ws.sdClosed = true;
                                ws.sdTop = ws.sdBottom;
                                ws.sdPreviewDirty = true;
                                ws.sdCoordError.clear();
                                activeTextInputId = -1;
                                syncSdCoordFields();
                                playWorkshopSfx("sounds\\point_plotted.wav");
                            }
                        } else if (sdPreviewPtValid) {
                            ws.sdBottom.push_back(curBp);
                            ws.sdSelVert = static_cast<int>(ws.sdBottom.size()) - 1;
                            ws.sdCoordError.clear();
                            activeTextInputId = -1;
                            syncSdCoordFields();
                            playWorkshopSfx("sounds\\point_plotted.wav");
                        }
                    } else if (IsMouseButtonPressed(MOUSE_BUTTON_RIGHT) && hoverVert >= 0) {
                        ws.sdBottom.erase(ws.sdBottom.begin() + hoverVert);
                        ws.sdCoordError.clear();
                        activeTextInputId = -1;
                        syncSdCoordFields();
                        playUiClick();
                    }
                } else if (ws.sdClosed) {
                    const bool shiftHeld = IsKeyDown(KEY_LEFT_SHIFT) || IsKeyDown(KEY_RIGHT_SHIFT);
                    int hoverEdge = -1;
                    if (inBp && !isStep2 && hoverVert < 0 && ws.sdDragVert < 0) {
                        float bestEd = 14.f;
                        const int n = static_cast<int>(ws.sdBottom.size());
                        for (int ei = 0; ei < n; ++ei) {
                            const Vector2 a = bpToScr(ws.sdBottom[ei]);
                            const Vector2 b = bpToScr(ws.sdBottom[(ei + 1) % n]);
                            const float dx = b.x - a.x, dy = b.y - a.y;
                            const float l2 = dx * dx + dy * dy;
                            if (l2 < 1e-3f) continue;
                            const float t = std::clamp(((mouse.x - a.x) * dx + (mouse.y - a.y) * dy) / l2, 0.f, 1.f);
                            const float d = std::hypot(mouse.x - (a.x + t * dx), mouse.y - (a.y + t * dy));
                            if (d < bestEd) { bestEd = d; hoverEdge = ei; }
                        }
                        if (shiftHeld && hoverEdge >= 0) {
                            const auto pt = scrToBp(mouse);
                            std::vector<ra2::BotPoint2> trialB = ws.sdBottom;
                            std::vector<ra2::BotPoint2> trialT = ws.sdTop;
                            trialB.insert(trialB.begin() + hoverEdge + 1, pt);
                            if (trialT.size() == ws.sdBottom.size())
                                trialT.insert(trialT.begin() + hoverEdge + 1, pt);
                            else
                                trialT = trialB;
                            std::string insReason;
                            const bool insOk = ra2::chassis::validateOutlinePair(trialB, trialT, &insReason);
                            sdShowPreviewPt = true;
                            sdPreviewPtBp = pt;
                            sdPreviewPtValid = insOk;
                            if (!insOk) sdAlertMsg = insReason;
                        }
                    }

                    if (inBp && IsMouseButtonPressed(MOUSE_BUTTON_LEFT)) {
                        if (hoverVert >= 0) {
                            ws.sdDragVert = hoverVert;
                            ws.sdSelVert = hoverVert;
                            ws.sdCoordError.clear();
                            activeTextInputId = -1;
                            syncSdCoordFields();
                            if (!isStep2) ws.sdTool = WorkshopState::OutlineTool::Freeform;
                        } else if (!isStep2 && (shiftHeld || (GetTime() - ws.sdLastEdgeClickT) < 0.35)) {
                            if (hoverEdge >= 0) {
                                const auto pt = scrToBp(mouse);
                                std::vector<ra2::BotPoint2> trialB = ws.sdBottom;
                                std::vector<ra2::BotPoint2> trialT = ws.sdTop;
                                trialB.insert(trialB.begin() + hoverEdge + 1, pt);
                                if (trialT.size() == ws.sdBottom.size())
                                    trialT.insert(trialT.begin() + hoverEdge + 1, pt);
                                else
                                    trialT = trialB;
                                std::string insReason;
                                if (ra2::chassis::validateOutlinePair(trialB, trialT, &insReason)) {
                                    ws.sdBottom = std::move(trialB);
                                    ws.sdTop = std::move(trialT);
                                    ws.sdSelVert = hoverEdge + 1;
                                    ws.sdCoordError.clear();
                                    activeTextInputId = -1;
                                    syncSdCoordFields();
                                    ws.sdTool = WorkshopState::OutlineTool::Freeform;
                                    ws.sdPreviewDirty = true;
                                    playWorkshopSfx("sounds\\point_plotted.wav");
                                } else {
                                    sdShowPreviewPt = true;
                                    sdPreviewPtBp = pt;
                                    sdPreviewPtValid = false;
                                    sdAlertMsg = insReason;
                                }
                            }
                            ws.sdLastEdgeClickT = -10.0;
                        } else if (!isStep2) {
                            ws.sdLastEdgeClickT = GetTime();
                        }
                    } else if (inBp && !isStep2 && IsMouseButtonPressed(MOUSE_BUTTON_RIGHT) && hoverVert >= 0) {
                        if (ws.sdBottom.size() > 3) {
                            std::vector<ra2::BotPoint2> trialB = ws.sdBottom;
                            std::vector<ra2::BotPoint2> trialT = ws.sdTop;
                            trialB.erase(trialB.begin() + hoverVert);
                            if (trialT.size() == ws.sdBottom.size() && hoverVert < static_cast<int>(trialT.size()))
                                trialT.erase(trialT.begin() + hoverVert);
                            else
                                trialT = trialB;
                            std::string delReason;
                            if (ra2::chassis::validateOutlinePair(trialB, trialT, &delReason)) {
                                ws.sdBottom = std::move(trialB);
                                ws.sdTop = std::move(trialT);
                                ws.sdCoordError.clear();
                                activeTextInputId = -1;
                                syncSdCoordFields();
                                ws.sdTool = WorkshopState::OutlineTool::Freeform;
                                ws.sdPreviewDirty = true;
                                playUiClick();
                            } else {
                                sdAlertMsg = delReason;
                            }
                        } else {
                            // Dropping below 3 points re-opens the outline so editing can continue cleanly.
                            ws.sdBottom.erase(ws.sdBottom.begin() + hoverVert);
                            ws.sdTop.clear();
                            ws.sdClosed = false;
                            ws.sdDragVert = -1;
                            ws.sdCoordError.clear();
                            activeTextInputId = -1;
                            syncSdCoordFields();
                            ws.sdTool = WorkshopState::OutlineTool::Freeform;
                            ws.sdPreviewDirty = true;
                            playUiClick();
                        }
                    }
                    if (ws.sdDragVert >= 0) {
                        if (!IsMouseButtonDown(MOUSE_BUTTON_LEFT)) {
                            ws.sdDragVert = -1;
                        } else if (ws.sdDragVert < static_cast<int>(activePoly.size())) {
                            const auto np = scrToBp(mouse);
                            bool blocked = false;
                            std::string dragReason;
                            if (isStep2) {
                                const auto clamped = ra2::chassis::clampDragPoint(
                                    ws.sdTop, ws.sdDragVert, np, ws.sdSnap, &ws.sdBottom, blocked, &dragReason);
                                ws.sdTop[ws.sdDragVert] = clamped;
                                if (blocked) {
                                    sdShowPreviewPt = true;
                                    sdPreviewPtBp = np;
                                    sdPreviewPtValid = false;
                                    sdAlertMsg = dragReason;
                                }
                            } else {
                                std::vector<ra2::BotPoint2> newTop;
                                const auto clamped = ra2::chassis::clampDragBasePoint(
                                    ws.sdBottom, ws.sdTop, ws.sdDragVert, np, ws.sdSnap, newTop, blocked, &dragReason);
                                ws.sdBottom[ws.sdDragVert] = clamped;
                                ws.sdTop = std::move(newTop);
                                if (blocked) {
                                    sdShowPreviewPt = true;
                                    sdPreviewPtBp = np;
                                    sdPreviewPtValid = false;
                                    sdAlertMsg = dragReason;
                                }
                            }
                            ws.sdSelVert = ws.sdDragVert;
                            ws.sdCoordError.clear();
                            syncSdCoordFields();
                            ws.sdPreviewDirty = true;
                        }
                    }
                }

                // Draw baseplate outline (muted under Step 2, bright under Step 1).
                if (ws.sdBottom.size() >= 2) {
                    const Color edgeCol = isStep2 ? Color{120, 145, 175, 150} : Color{240, 245, 255, 245};
                    const size_t n = ws.sdBottom.size();
                    for (size_t i = 0; i + (ws.sdClosed ? 0 : 1) < n; ++i) {
                        const Vector2 a = bpToScr(ws.sdBottom[i]);
                        const Vector2 b = bpToScr(ws.sdBottom[(i + 1) % n]);
                        DrawLineEx(a, b, isStep2 ? 1.5f : 2.f, edgeCol);
                    }
                }
                // Rubber-band line while drawing Step 1 freeform.
                if (sdDrawPreviewEdge && !ws.sdBottom.empty()) {
                    const Vector2 lastS = bpToScr(ws.sdBottom.back());
                    const Vector2 curS = bpToScr(sdPreviewPtBp);
                    DrawLineEx(lastS, curS, 1.5f,
                               sdPreviewPtValid ? Color{190, 220, 255, 210} : Color{235, 90, 90, 210});
                }
                // Draw editable topplate outline on Step 2.
                if (isStep2 && ws.sdClosed && ws.sdTop.size() >= 3) {
                    const size_t n = ws.sdTop.size();
                    for (size_t i = 0; i < n; ++i) {
                        const Vector2 a = bpToScr(ws.sdTop[i]);
                        const Vector2 b = bpToScr(ws.sdTop[(i + 1) % n]);
                        DrawLineEx(a, b, 2.f, WHITE);
                    }
                }
                // Draw vertex handles for the active polygon.
                for (int vi = 0; vi < static_cast<int>(activePoly.size()); ++vi) {
                    const Vector2 sv = bpToScr(activePoly[vi]);
                    const bool isCloseTarget = sdShowCloseTarget && vi == 0;
                    const bool isSel = (vi == ws.sdSelVert);
                    const bool hi = (vi == hoverVert || vi == ws.sdDragVert || isCloseTarget);
                    const Color vc = isCloseTarget ? (sdCloseTargetValid ? GREEN : RED) : (hi ? YELLOW : WHITE);
                    if (isSel) {
                        DrawCircleLines(static_cast<int>(sv.x), static_cast<int>(sv.y), 9.5f, Color{95, 225, 255, 255});
                        DrawCircleLines(static_cast<int>(sv.x), static_cast<int>(sv.y), 10.5f, Color{95, 225, 255, 160});
                    }
                    DrawCircleLines(static_cast<int>(sv.x), static_cast<int>(sv.y), hi ? 7.f : 5.5f, vc);
                    DrawCircle(static_cast<int>(sv.x), static_cast<int>(sv.y), 2.f, vc);
                    const char* idxLbl = TextFormat("%d", vi + 1);
                    const int lx = static_cast<int>(sv.x + 9.f);
                    const int ly = static_cast<int>(sv.y - 13.f);
                    DrawText(idxLbl, lx + 1, ly + 1, 10, Color{0, 0, 0, 210});
                    DrawText(idxLbl, lx, ly, 10, isSel ? Color{95, 225, 255, 255} : Color{220, 232, 245, 220});
                }
                // Draw green/red placement or blocked-drag preview point (matching stock RA2 Images 2 & 3).
                if (sdShowPreviewPt) {
                    drawTargetPoint(bpToScr(sdPreviewPtBp), sdPreviewPtValid ? GREEN : RED);
                }
                // Top-left blueprint coordinate HUD pill.
                {
                    char hudBuf[96];
                    const int focusVert = (ws.sdDragVert >= 0 && ws.sdDragVert < static_cast<int>(activePoly.size()))
                        ? ws.sdDragVert
                        : ((hoverVert >= 0 && hoverVert < static_cast<int>(activePoly.size())) ? hoverVert : -1);
                    if (focusVert >= 0) {
                        const auto& fp = activePoly[focusVert];
                        const ra2::Vec3 fw = ra2::chassis::bpToWorld(fp, 0.f);
                        std::snprintf(hudBuf, sizeof(hudBuf), "Pt #%d: X=%.0f  Z=%.0f  (%+.2fm, %+.2fm)",
                                      focusVert + 1, fp.x, fp.y, fw.x, fw.z);
                    } else if (sdShowPreviewPt) {
                        const ra2::Vec3 fw = ra2::chassis::bpToWorld(sdPreviewPtBp, 0.f);
                        std::snprintf(hudBuf, sizeof(hudBuf), "Cursor: X=%.0f  Z=%.0f  (%+.2fm, %+.2fm)",
                                      sdPreviewPtBp.x, sdPreviewPtBp.y, fw.x, fw.z);
                    } else if (ws.sdSelVert >= 0 && ws.sdSelVert < static_cast<int>(activePoly.size())) {
                        const auto& sp = activePoly[ws.sdSelVert];
                        const ra2::Vec3 fw = ra2::chassis::bpToWorld(sp, 0.f);
                        std::snprintf(hudBuf, sizeof(hudBuf), "Pt #%d: X=%.0f  Z=%.0f  (%+.2fm, %+.2fm)",
                                      ws.sdSelVert + 1, sp.x, sp.y, fw.x, fw.z);
                    } else {
                        std::snprintf(hudBuf, sizeof(hudBuf), "X: 0-1000  Z: 0-1000");
                    }
                    const int hudW = MeasureText(hudBuf, 12) + 14;
                    const Rectangle hudRec{bpOuter.x + 8.f, bpOuter.y + 8.f, static_cast<float>(hudW), 22.f};
                    DrawRectangleRec(hudRec, Color{14, 20, 28, 215});
                    DrawRectangleLinesEx(hudRec, 1.f, Color{95, 165, 200, 190});
                    DrawText(hudBuf, static_cast<int>(hudRec.x + 7.f), static_cast<int>(hudRec.y + 5.f), 12,
                             Color{205, 238, 255, 255});
                }

                // Validation state for Step 2 / Finished buttons.
                std::string valReason;
                const bool baseValid = ws.sdClosed && ra2::chassis::validateOutline(ws.sdBottom, &valReason);
                const bool topValid = isStep2 ? (ws.sdClosed && ra2::chassis::validateOutlinePair(ws.sdBottom, ws.sdTop, &valReason)) : baseValid;
                const bool canAdvance = baseValid && topValid;

                // Bottom tip / alert bar for Structure Design.
                const std::string& activeAlert = !sdAlertMsg.empty()
                    ? sdAlertMsg
                    : (!ws.sdCoordError.empty() ? ws.sdCoordError : ((ws.sdClosed && !canAdvance) ? valReason : std::string{}));
                const char* barText = !activeAlert.empty()
                    ? activeAlert.c_str()
                    : (isStep2 ? "Click and drag points to adjust the sides of your chassis"
                               : (ws.sdClosed ? "Click and drag points to adjust your baseplate (Right-click point to delete)"
                                              : "Click on the blueprint to draw your baseplate outline (Right-click point to delete)"));
                const int stw = MeasureText(barText, 15);
                const float stipX = (sw - stw - 28.f) * 0.5f;
                const float stipY = vpRect.y + vpRect.height + 10.f;
                if (!activeAlert.empty()) {
                    if (texAlertIcon.id) DrawTexture(texAlertIcon, static_cast<int>(stipX), static_cast<int>(stipY), WHITE);
                    else DrawText("(!)", static_cast<int>(stipX), static_cast<int>(stipY), 14, YELLOW);
                    drawTextOutlined(barText, static_cast<int>(stipX + 26.f), static_cast<int>(stipY + 1.f), 15, Color{245, 225, 95, 255});
                } else {
                    if (texTipIcon.id) DrawTexture(texTipIcon, static_cast<int>(stipX), static_cast<int>(stipY), WHITE);
                    else DrawText("[tip]", static_cast<int>(stipX), static_cast<int>(stipY), 13, SKYBLUE);
                    drawTextOutlined(barText, static_cast<int>(stipX + 26.f), static_cast<int>(stipY + 1.f), 15, Color{145, 155, 255, 255});
                }

                // Right panel for Structure Design.
                const float rx = bpOuter.x + bpOuter.width + 38.f;
                const float panelW = std::max(320.f, sw - rx - 28.f);
                auto parseStrictInt = [](const std::string& s, int& outVal) -> bool {
                    size_t a = 0;
                    while (a < s.size() && (s[a] == ' ' || s[a] == '\t')) ++a;
                    size_t b = s.size();
                    while (b > a && (s[b - 1] == ' ' || s[b - 1] == '\t')) --b;
                    if (a == b) return false;
                    size_t i = a;
                    if (s[i] == '-') {
                        ++i;
                        if (i == b) return false;
                    }
                    for (size_t k = i; k < b; ++k) {
                        if (s[k] < '0' || s[k] > '9') return false;
                    }
                    try {
                        size_t used = 0;
                        const int v = std::stoi(s.substr(a, b - a), &used);
                        if (used != b - a) return false;
                        outVal = v;
                        return true;
                    } catch (...) {
                        return false;
                    }
                };
                auto drawCoordEditorCard = [&](float cardY) {
                    const float cardW = std::clamp(panelW - 8.f, 300.f, 390.f);
                    const Rectangle card{rx, cardY, cardW, 66.f};
                    DrawRectangleRec(card, Color{24, 27, 32, 225});
                    DrawRectangleLinesEx(card, 1.f, Color{96, 108, 126, 220});
                    const int nPts = static_cast<int>(activePoly.size());
                    const bool hasVert = (nPts > 0 && ws.sdSelVert >= 0 && ws.sdSelVert < nPts);

                    // Row 1: Point selector + world-meter readout.
                    const float r1Y = card.y + 6.f;
                    drawTextOutlined("Point", static_cast<int>(card.x + 8.f), static_cast<int>(r1Y + 4.f), 13, WHITE);
                    if (uiRa2Button({card.x + 50.f, r1Y, 22.f, 20.f}, "<", false, nPts > 0, 12)) {
                        ws.sdSelVert = (ws.sdSelVert - 1 + nPts) % nPts;
                        ws.sdCoordError.clear();
                        activeTextInputId = -1;
                        syncSdCoordFields();
                    }
                    const char* idxTxt = hasVert ? TextFormat("%d/%d", ws.sdSelVert + 1, nPts) : "-/-";
                    const int itw = MeasureText(idxTxt, 13);
                    DrawText(idxTxt, static_cast<int>(card.x + 74.f + (42.f - itw) * 0.5f), static_cast<int>(r1Y + 4.f), 13,
                             Color{225, 232, 240, 255});
                    if (uiRa2Button({card.x + 118.f, r1Y, 22.f, 20.f}, ">", false, nPts > 0, 12)) {
                        ws.sdSelVert = (ws.sdSelVert + 1) % nPts;
                        ws.sdCoordError.clear();
                        activeTextInputId = -1;
                        syncSdCoordFields();
                    }
                    if (hasVert) {
                        const ra2::Vec3 fw = ra2::chassis::bpToWorld(activePoly[ws.sdSelVert], 0.f);
                        DrawText(TextFormat("(%+.2fm, %+.2fm)", fw.x, fw.z),
                                 static_cast<int>(card.x + 148.f), static_cast<int>(r1Y + 4.f), 12, SKYBLUE);
                    } else {
                        DrawText("(no points)", static_cast<int>(card.x + 148.f), static_cast<int>(r1Y + 4.f), 12, GRAY);
                    }

                    // Row 2: X / Z numeric inputs + Apply button.
                    const float r2Y = card.y + 34.f;
                    const bool coordEnter = !gUiInputBlocked && hasVert &&
                        (activeTextInputId == 73 || activeTextInputId == 74) &&
                        (IsKeyPressed(KEY_ENTER) || IsKeyPressed(KEY_KP_ENTER));
                    drawTextOutlined("X:", static_cast<int>(card.x + 8.f), static_cast<int>(r2Y + 5.f), 13, WHITE);
                    uiTextInput({card.x + 26.f, r2Y, 64.f, 24.f}, ws.sdEditX, activeTextInputId, 73, 4, "0-1000",
                                false, WHITE, 13, !gUiInputBlocked && hasVert);
                    drawTextOutlined("Z:", static_cast<int>(card.x + 98.f), static_cast<int>(r2Y + 5.f), 13, WHITE);
                    uiTextInput({card.x + 116.f, r2Y, 64.f, 24.f}, ws.sdEditZ, activeTextInputId, 74, 4, "0-1000",
                                false, WHITE, 13, !gUiInputBlocked && hasVert);
                    const bool applyClicked = uiRa2Button({card.x + 190.f, r2Y, 64.f, 24.f}, "Apply", false, hasVert, 13);
                    if (hasVert && (applyClicked || coordEnter)) {
                        int xi = 0, zi = 0;
                        if (!parseStrictInt(ws.sdEditX, xi) || !parseStrictInt(ws.sdEditZ, zi)) {
                            ws.sdCoordError = "Enter integer coordinates (0-1000)";
                        } else {
                            std::string err;
                            if (ra2::chassis::trySetOutlinePoint(
                                    ws.sdBottom, ws.sdTop, ws.sdClosed, isStep2, ws.sdSelVert,
                                    {static_cast<float>(xi), static_cast<float>(zi)}, &err)) {
                                if (!isStep2) ws.sdTool = WorkshopState::OutlineTool::Freeform;
                                ws.sdPreviewDirty = true;
                                ws.sdCoordError.clear();
                                activeTextInputId = -1;
                                playWorkshopSfx("sounds\\point_plotted.wav");
                                syncSdCoordFields();
                            } else {
                                ws.sdCoordError = err;
                            }
                        }
                    }
                };
                if (!isStep2) {
                    drawTextOutlined("Draw Baseplate Outline", static_cast<int>(rx), static_cast<int>(vpY + 10.f), 18, WHITE);
                    drawWrappedText("On the blueprint, draw the top-down outline of the baseplate of your chassis. Click the Step 2 button to edit the outline of the robot topplate.",
                                    {rx, vpY + 34.f, panelW, 44.f}, 13, Color{230, 232, 236, 255});

                    const float radY = vpY + 132.f;
                    if (uiRadio({rx + 28.f, radY, 160.f, 22.f}, "Draw Freeform",
                                ws.sdTool == WorkshopState::OutlineTool::Freeform, texRadioOn, texRadioOff, 14)) {
                        ws.sdTool = WorkshopState::OutlineTool::Freeform;
                    }
                    DrawLine(static_cast<int>(rx + 24.f), static_cast<int>(radY + 30.f),
                             static_cast<int>(rx + panelW - 12.f), static_cast<int>(radY + 30.f), Color{205, 208, 214, 190});

                    const float cirY = radY + 42.f;
                    if (uiRadio({rx + 28.f, cirY, 120.f, 22.f}, "Circle",
                                ws.sdTool == WorkshopState::OutlineTool::Circle, texRadioOn, texRadioOff, 14)) {
                        ws.sdTool = WorkshopState::OutlineTool::Circle;
                        ws.sdBottom = ra2::chassis::makeCircleOutline(ws.sdCircleRadius);
                        ws.sdTop = ws.sdBottom;
                        ws.sdClosed = true;
                        ws.sdPreviewDirty = true;
                        ws.sdCoordError.clear();
                        activeTextInputId = -1;
                        syncSdCoordFields();
                    }
                    DrawText("Radius:", static_cast<int>(rx + 122.f), static_cast<int>(cirY - 8.f), 12, WHITE);
                    float cr01 = std::clamp((ws.sdCircleRadius - ra2::chassis::kMinCircleRadiusBp) /
                                            (ra2::chassis::kMaxCircleRadiusBp - ra2::chassis::kMinCircleRadiusBp), 0.f, 1.f);
                    bool crRel = false;
                    if (uiHorizSlider({rx + 122.f, cirY + 6.f, std::max(140.f, panelW - 190.f), 26.f}, cr01, ws.sdDragRadius, crRel, texSlider)) {
                        ws.sdTool = WorkshopState::OutlineTool::Circle;
                        ws.sdCircleRadius = ra2::chassis::kMinCircleRadiusBp +
                            cr01 * (ra2::chassis::kMaxCircleRadiusBp - ra2::chassis::kMinCircleRadiusBp);
                        ws.sdBottom = ra2::chassis::makeCircleOutline(ws.sdCircleRadius);
                        ws.sdTop = ws.sdBottom;
                        ws.sdClosed = true;
                        ws.sdPreviewDirty = true;
                        ws.sdCoordError.clear();
                        activeTextInputId = -1;
                        syncSdCoordFields();
                    }
                    DrawLine(static_cast<int>(rx + 24.f), static_cast<int>(cirY + 42.f),
                             static_cast<int>(rx + panelW - 12.f), static_cast<int>(cirY + 42.f), Color{205, 208, 214, 190});

                    const float recY = cirY + 56.f;
                    if (uiRadio({rx + 28.f, recY, 120.f, 22.f}, "Rectangle",
                                ws.sdTool == WorkshopState::OutlineTool::Rectangle, texRadioOn, texRadioOff, 14)) {
                        ws.sdTool = WorkshopState::OutlineTool::Rectangle;
                        ws.sdBottom = ra2::chassis::makeRectangleOutline(ws.sdRectLength, ws.sdRectWidth);
                        ws.sdTop = ws.sdBottom;
                        ws.sdClosed = true;
                        ws.sdPreviewDirty = true;
                        ws.sdCoordError.clear();
                        activeTextInputId = -1;
                        syncSdCoordFields();
                    }
                    DrawText("Length:", static_cast<int>(rx + 122.f), static_cast<int>(recY - 8.f), 12, WHITE);
                    float rl01 = std::clamp((ws.sdRectLength - ra2::chassis::kMinSpanBp) /
                                            (ra2::chassis::kMaxSpanBp - ra2::chassis::kMinSpanBp), 0.f, 1.f);
                    bool rlRel = false;
                    if (uiHorizSlider({rx + 122.f, recY + 6.f, std::max(140.f, panelW - 190.f), 26.f}, rl01, ws.sdDragLen, rlRel, texSlider)) {
                        ws.sdTool = WorkshopState::OutlineTool::Rectangle;
                        ws.sdRectLength = ra2::chassis::kMinSpanBp +
                            rl01 * (ra2::chassis::kMaxSpanBp - ra2::chassis::kMinSpanBp);
                        ws.sdBottom = ra2::chassis::makeRectangleOutline(ws.sdRectLength, ws.sdRectWidth);
                        ws.sdTop = ws.sdBottom;
                        ws.sdClosed = true;
                        ws.sdPreviewDirty = true;
                        ws.sdCoordError.clear();
                        activeTextInputId = -1;
                        syncSdCoordFields();
                    }
                    DrawText("Width:", static_cast<int>(rx + 122.f), static_cast<int>(recY + 38.f), 12, WHITE);
                    float rw01 = std::clamp((ws.sdRectWidth - ra2::chassis::kMinSpanBp) /
                                            (ra2::chassis::kMaxSpanBp - ra2::chassis::kMinSpanBp), 0.f, 1.f);
                    bool rwRel = false;
                    if (uiHorizSlider({rx + 122.f, recY + 52.f, std::max(140.f, panelW - 190.f), 26.f}, rw01, ws.sdDragWid, rwRel, texSlider)) {
                        ws.sdTool = WorkshopState::OutlineTool::Rectangle;
                        ws.sdRectWidth = ra2::chassis::kMinSpanBp +
                            rw01 * (ra2::chassis::kMaxSpanBp - ra2::chassis::kMinSpanBp);
                        ws.sdBottom = ra2::chassis::makeRectangleOutline(ws.sdRectLength, ws.sdRectWidth);
                        ws.sdTop = ws.sdBottom;
                        ws.sdClosed = true;
                        ws.sdPreviewDirty = true;
                        ws.sdCoordError.clear();
                        activeTextInputId = -1;
                        syncSdCoordFields();
                    }

                    if (ws.sdClosed && !baseValid && !valReason.empty()) {
                        drawTextOutlined(valReason.c_str(), static_cast<int>(rx), static_cast<int>(vpRect.y + vpRect.height - 148.f), 14, ORANGE);
                    }
                    drawCoordEditorCard(vpRect.y + vpRect.height - 126.f);
                    if (uiRa2Button({rx, vpRect.y + vpRect.height - 54.f, 96.f, 24.f}, "Clear Outline", false, !ws.sdBottom.empty(), 13)) {
                        ws.sdBottom.clear();
                        ws.sdTop.clear();
                        ws.sdClosed = false;
                        ws.sdDragVert = -1;
                        ws.sdTool = WorkshopState::OutlineTool::Freeform;
                        ws.sdPreviewDirty = true;
                        ws.sdCoordError.clear();
                        activeTextInputId = -1;
                        syncSdCoordFields();
                    }
                    {
                        const int ptCount = static_cast<int>(ws.sdBottom.size());
                        char ptBuf[32];
                        std::snprintf(ptBuf, sizeof(ptBuf), "Points: %d / %d", ptCount, ra2::chassis::kMaxOutlineVerts);
                        const Color ptCol = (ptCount >= ra2::chassis::kMaxOutlineVerts) ? ORANGE : Color{215, 220, 228, 255};
                        drawTextOutlined(ptBuf, static_cast<int>(rx + 108.f), static_cast<int>(vpRect.y + vpRect.height - 48.f), 13, ptCol);
                    }
                } else {
                    drawTextOutlined("Adjust Top Outline", static_cast<int>(rx), static_cast<int>(vpY + 10.f), 18, WHITE);
                    drawWrappedText("Your baseplate has been extruded into three dimensions. You can adjust the top of your robot by selecting and dragging the corner points.",
                                    {rx, vpY + 34.f, panelW, 44.f}, 13, Color{230, 232, 236, 255});

                    if (ws.sdPreviewDirty) rebuildStructurePreviewGpu();

                    const float p3W = std::max(240.f, panelW - 76.f);
                    const float p3H = std::clamp(vpRect.height - 232.f, 160.f, 290.f);
                    const Rectangle p3Rect{rx, vpY + 86.f, p3W, p3H};
                    const int rtW = std::max(64, static_cast<int>(p3W));
                    const int rtH = std::max(64, static_cast<int>(p3H));
                    if (ws.sdPreviewRt.id == 0 || ws.sdRtW != rtW || ws.sdRtH != rtH) {
                        if (ws.sdPreviewRt.id != 0) UnloadRenderTexture(ws.sdPreviewRt);
                        ws.sdPreviewRt = LoadRenderTexture(rtW, rtH);
                        ws.sdRtW = rtW;
                        ws.sdRtH = rtH;
                    }
                    if (!gUiInputBlocked && CheckCollisionPointRec(mouse, p3Rect)) {
                        if (IsMouseButtonPressed(MOUSE_BUTTON_LEFT) || IsMouseButtonPressed(MOUSE_BUTTON_RIGHT))
                            ws.sdDraggingCam = true;
                        if (std::fabs(wheel) > 1e-4f) {
                            ws.sdDist = std::clamp(ws.sdDist - wheel * 0.35f, std::max(0.6f, ws.sdRadius * 1.1f), std::max(5.f, ws.sdRadius * 7.f));
                        }
                    }
                    if (ws.sdDraggingCam && !IsMouseButtonDown(MOUSE_BUTTON_LEFT) && !IsMouseButtonDown(MOUSE_BUTTON_RIGHT))
                        ws.sdDraggingCam = false;
                    if (ws.sdDraggingCam) {
                        const Vector2 md = GetMouseDelta();
                        ws.sdYaw -= md.x * 0.45f;
                        ws.sdPitch = std::clamp(ws.sdPitch + md.y * 0.40f, -65.f, 80.f);
                    }
                    BeginTextureMode(ws.sdPreviewRt);
                    ClearBackground(Color{16, 17, 19, 255});
                    if (!ws.sdPreviewGpu.empty()) {
                        const float yr = ws.sdYaw * DEG2RAD, pr = ws.sdPitch * DEG2RAD;
                        const float cp = std::cos(pr);
                        Camera3D scam{};
                        scam.target = ws.sdCenter;
                        scam.position = {
                            ws.sdCenter.x + ws.sdDist * cp * std::sin(yr),
                            ws.sdCenter.y + ws.sdDist * std::sin(pr),
                            ws.sdCenter.z + ws.sdDist * cp * std::cos(yr)
                        };
                        scam.up = {0.f, 1.f, 0.f};
                        scam.fovy = 42.f;
                        scam.projection = CAMERA_PERSPECTIVE;
                        BeginMode3D(scam);
                        rlEnableBackfaceCulling();
                        rlSetCullFace(RL_CULL_FACE_BACK);
                        curEv = curLm = curVc = -1;
                        curAlphaCut = -1.f;
                        curTwoSided = 0;
                        for (const GpuPart& g : ws.sdPreviewGpu) {
                            setPartUniforms(g);
                            DrawModelEx(g.model, {0.f, 0.f, 0.f}, {0.f, 1.f, 0.f}, 0.f, {1.f, 1.f, -1.f}, WHITE);
                        }
                        EndMode3D();
                    }
                    EndTextureMode();
                    DrawTextureRec(ws.sdPreviewRt.texture,
                                   {0.f, 0.f, static_cast<float>(ws.sdRtW), -static_cast<float>(ws.sdRtH)},
                                   {p3Rect.x, p3Rect.y}, WHITE);
                    DrawRectangleLinesEx(p3Rect, 1.f, Color{155, 160, 168, 230});
                    if (texMouseZr.id) {
                        DrawTexture(texMouseZr, static_cast<int>(p3Rect.x + p3Rect.width - texMouseZr.width - 8.f),
                                    static_cast<int>(p3Rect.y + p3Rect.height - texMouseZr.height - 6.f), WHITE);
                    }

                    // Vertical Height slider (bottom = tinybot 0.338182m, top = giantbot 1.32m).
                    const float hsX = p3Rect.x + p3Rect.width + 26.f;
                    const float hsY = p3Rect.y + 34.f;
                    const float hsH = std::max(100.f, p3H * 0.45f);
                    drawTextOutlined("Height:", static_cast<int>(hsX - 18.f), static_cast<int>(p3Rect.y + 8.f), 14, WHITE);
                    const Rectangle hsHit{hsX - 12.f, hsY, 28.f, hsH};
                    if (!gUiInputBlocked && IsMouseButtonPressed(MOUSE_BUTTON_LEFT) && CheckCollisionPointRec(mouse, hsHit)) {
                        ws.sdDragHeight = true;
                    }
                    if (ws.sdDragHeight && !IsMouseButtonDown(MOUSE_BUTTON_LEFT)) ws.sdDragHeight = false;
                    if (ws.sdDragHeight) {
                        const float tFromTop = std::clamp((mouse.y - hsY) / hsH, 0.f, 1.f);
                        const float h01 = 1.f - tFromTop;
                        const float nh = ra2::chassis::kMinHeightM + h01 * (ra2::chassis::kMaxHeightM - ra2::chassis::kMinHeightM);
                        if (std::fabs(nh - ws.sdHeightM) > 1e-4f) {
                            ws.sdHeightM = nh;
                            ws.sdPreviewDirty = true;
                        }
                    }
                    DrawRectangleRec({hsX, hsY, 5.f, hsH}, Color{16, 18, 20, 255});
                    const float h01 = std::clamp((ws.sdHeightM - ra2::chassis::kMinHeightM) /
                                                 (ra2::chassis::kMaxHeightM - ra2::chassis::kMinHeightM), 0.f, 1.f);
                    const float ky = hsY + (1.f - h01) * hsH;
                    if (texSliderV.id) {
                        DrawTexturePro(texSliderV, {0, 0, static_cast<float>(texSliderV.width), static_cast<float>(texSliderV.height)},
                                       {hsX - 10.f, ky - 7.f, 25.f, 14.f}, {0, 0}, 0.f, WHITE);
                    } else {
                        DrawRectangleRec({hsX - 9.f, ky - 6.f, 23.f, 12.f}, Color{160, 164, 172, 255});
                        DrawRectangleLinesEx({hsX - 9.f, ky - 6.f, 23.f, 12.f}, 1.f, BLACK);
                    }
                    DrawText(TextFormat("%.2fm", ws.sdHeightM), static_cast<int>(hsX - 16.f), static_cast<int>(hsY + hsH + 10.f), 12, SKYBLUE);

                    if (!topValid && !valReason.empty()) {
                        drawTextOutlined(valReason.c_str(), static_cast<int>(rx), static_cast<int>(vpRect.y + vpRect.height - 54.f), 14, ORANGE);
                    }
                    drawCoordEditorCard(vpRect.y + vpRect.height - 126.f);
                }

                // Shared footer: Snap to grid + Step 1 / Step 2 + Finished.
                uiCheckbox({rx, vpRect.y + vpRect.height - 24.f, 130.f, 22.f}, "Snap to grid",
                           ws.sdSnap, texSnapOn.id ? texSnapOn : texChkOn, texSnapOff.id ? texSnapOff : texChkOff, 14);

                const float stepX = sw - 122.f;
                const float stepY = vpRect.y + vpRect.height - 54.f;
                drawTextOutlined("Step:", static_cast<int>(stepX - 42.f), static_cast<int>(stepY + 4.f), 14, WHITE);
                if (uiRa2Button({stepX, stepY, 26.f, 24.f}, "1", !isStep2, true, 13)) {
                    ws.chassisSub = WorkshopState::ChassisSub::Structure1;
                    ws.sdCoordError.clear();
                    if (activeTextInputId == 73 || activeTextInputId == 74) activeTextInputId = -1;
                    syncSdCoordFieldsFrom(ws.sdBottom);
                }
                if (uiRa2Button({stepX + 30.f, stepY, 26.f, 24.f}, "2", isStep2, baseValid, 13)) {
                    ws.sdPreviewDirty = true;
                    ws.chassisSub = WorkshopState::ChassisSub::Structure2;
                    ws.sdCoordError.clear();
                    if (activeTextInputId == 73 || activeTextInputId == 74) activeTextInputId = -1;
                    syncSdCoordFieldsFrom(ws.sdTop);
                }
                if (uiRa2Button({stepX - 8.f, stepY + 30.f, 76.f, 26.f}, "Finished", false, canAdvance, 14)) {
                    commitStructureDesign();
                }
            } else {
                if (!ws.hasGeometry) {
                    const char* tipTxt = (ws.tab == WorkshopState::Tab::Chassis)
                        ? "Click the Structure Design button to build a chassis"
                        : "Click the Chassis button to start your robot";
                    const int tw = MeasureText(tipTxt, 15);
                    const float tipX = (sw - tw - 28.f) * 0.5f;
                    const float tipY = vpRect.y + vpRect.height + 10.f;
                    if (texTipIcon.id) DrawTexture(texTipIcon, static_cast<int>(tipX), static_cast<int>(tipY), WHITE);
                    else DrawText("[tip]", static_cast<int>(tipX), static_cast<int>(tipY), 13, SKYBLUE);
                    drawTextOutlined(tipTxt, static_cast<int>(tipX + 26.f), static_cast<int>(tipY + 1.f), 15, Color{145, 155, 255, 255});
                }

                const float rx = vpRect.x + vpRect.width + 42.f;
                const float rw = std::clamp(sw - rx - 48.f, 250.f, 480.f);
                if (ws.tab == WorkshopState::Tab::Overview) {
                    drawTextOutlined("Robot Name:", static_cast<int>(rx), static_cast<int>(vpY + 4.f), 16, WHITE);
                    if (static_cast<int>(ws.name.size()) > ra2::kMaxBotNameLen) ws.name.resize(ra2::kMaxBotNameLen);
                    if (activeTextInputId != 10) ws.nameBeforeEdit = ws.name;
                    if (uiTextInput({rx, vpY + 28.f, 210.f, 28.f}, ws.name, activeTextInputId, 10, ra2::kMaxBotNameLen,
                                    "Enter Bot Name", false, Color{245, 185, 45, 255}, 15, !gUiInputBlocked)) {
                        std::string lowName = ws.name;
                        for (char& ch : lowName) ch = static_cast<char>(std::tolower(static_cast<unsigned char>(ch)));
                        if (lowName == "cheatbot2") {
                            ws.cheatbotUnlocked = true;
                            ws.cheatFlashT = 0.65f;
                            const int laughIdx = 1 + (static_cast<int>(nextAudioRand01() * 6.f) % 6);
                            const std::string laughClip = "sounds\\announcers\\Misc_SinisterLaugh" + std::to_string(laughIdx) + ".wav";
                            if (audio.isEnabled()) {
                                audio.play2D(laughClip, 0.90f, 1.0f, ra2::audio::AudioBus::Sfx);
                            }
                            ws.name = ws.nameBeforeEdit;
                            activeTextInputId = -1;
                        } else if (lowName == "component freedom") {
                            ws.componentFreedomUnlocked = true;
                            ws.componentFreedom = true;
                            ws.cheatFlashT = 0.65f;
                            if (audio.isEnabled()) {
                                audio.play2D("sounds\\announcers\\Intro_PowerIsAtYourFingertips.wav", 0.90f, 1.0f, ra2::audio::AudioBus::Sfx);
                            }
                            ws.name = ws.nameBeforeEdit;
                            activeTextInputId = -1;
                        } else {
                            ws.dirty = true;
                        }
                    }
                    {
                        const char* bc = TextFormat("%zu/%d", ws.name.size(), ra2::kMaxBotNameLen);
                        DrawText(bc, static_cast<int>(rx + 218.f), static_cast<int>(vpY + 36.f), 12,
                                 static_cast<int>(ws.name.size()) >= ra2::kMaxBotNameLen ? GOLD : LIGHTGRAY);
                    }
                    const Rectangle wtBar{rx, vpY + 68.f, std::max(240.f, std::min(340.f, rw)), 26.f};
                    DrawRectangleRec(wtBar, Color{34, 36, 40, 210});
                    DrawRectangleLinesEx(wtBar, 1.f, Color{80, 84, 92, 220});
                    const char* clsStr = ws.hasGeometry
                        ? (useWeight7 ? weightTier7Name(ra2::classifyMass7(ws.weightKg)) : stockWeightName(ws.stockClass))
                        : "Lightweight";
                    DrawText(TextFormat("Weight: %.1f", ws.weightKg), static_cast<int>(wtBar.x + 8.f), static_cast<int>(wtBar.y + 6.f), 14, SKYBLUE);
                    DrawText(TextFormat("Classification: %s", clsStr), static_cast<int>(wtBar.x + 116.f), static_cast<int>(wtBar.y + 6.f), 14, Color{150, 185, 255, 255});

                    drawTextOutlined("Forward heading:", static_cast<int>(rx), static_cast<int>(vpY + 110.f), 15, Color{220, 222, 228, 255});
                    float h01 = std::clamp(ws.orientation / (2.f * PI), 0.f, 1.f);
                    static bool sDragHeading = false;
                    bool hRel = false;
                    const float hsW = std::max(120.f, std::min(220.f, rw - 190.f));
                    if (uiHorizSlider({rx + 124.f, vpY + 104.f, hsW, 28.f}, h01, sDragHeading, hRel, texSlider)) {
                        ws.orientation = ra2::chassis::snapHeadingRad(h01 * 2.f * PI, wsAngleStep);
                        ws.loadedBot.orientation = ws.orientation;
                        ws.dirty = true;
                    }
                    {
                        const int degDisp = (static_cast<int>(std::lround(ws.orientation * (180.f / PI))) % 360 + 360) % 360;
                        drawTextOutlined(TextFormat("%d deg", degDisp),
                                         static_cast<int>(rx + 132.f + hsW),
                                         static_cast<int>(vpY + 110.f), 14, SKYBLUE);
                    }
                    uiCheckbox({rx, vpY + 140.f, 220.f, 22.f}, "Snap angle (10 deg)",
                               ws.angleLock10, texChkOn, texChkOff, 14);

                    const float snapY = vpRect.y + vpRect.height - 138.f;
                    const Rectangle snapBox{rx, snapY, 272.f, 134.f};
                    DrawRectangleRec(snapBox, Color{160, 164, 170, 35});
                    DrawRectangleLinesEx(snapBox, 1.f, Color{185, 190, 198, 220});
                    const Rectangle snapPreview{snapBox.x + 10.f, snapBox.y + 10.f, 114.f, 114.f};
                    DrawRectangleRec(snapPreview, Color{36, 38, 42, 255});
                    if (ws.thumbTex.id) {
                        DrawTexturePro(ws.thumbTex, {0, 0, static_cast<float>(ws.thumbTex.width), static_cast<float>(ws.thumbTex.height)},
                                       snapPreview, {0, 0}, 0.f, WHITE);
                    } else {
                        const char* np = "No Robot Preview";
                        DrawText(np, static_cast<int>(snapPreview.x + (snapPreview.width - MeasureText(np, 12)) * 0.5f),
                                 static_cast<int>(snapPreview.y + snapPreview.height * 0.45f), 12, Color{170, 174, 182, 220});
                    }
                    DrawRectangleLinesEx(snapPreview, 1.f, Color{120, 124, 132, 230});
                    if (uiRa2Button({snapBox.x + 136.f, snapBox.y + 14.f, 112.f, 26.f}, "Snapshot", false, ws.hasGeometry, 14)) {
                        RenderTexture2D srt = LoadRenderTexture(128, 128);
                        renderWorkshopScene(srt, 128, 128, false, false, false);
                        Image img = LoadImageFromTexture(srt.texture);
                        ImageFlipVertical(&img);
                        ImageFormat(&img, PIXELFORMAT_UNCOMPRESSED_R8G8B8A8);
                        if (img.data && img.width == 128 && img.height == 128) {
                            ws.thumbTga = ra2::encodeTga32TopDown(128, 128, static_cast<const uint8_t*>(img.data));
                            if (ws.thumbTex.id) { UnloadTexture(ws.thumbTex); ws.thumbTex = {}; }
                            ws.thumbTex = textureFromTga(ws.thumbTga, true);
                            ws.dirty = true;
                            playWorkshopSfx("sounds\\snapshot.wav");
                            showHqToast("Snapshot captured");
                        }
                        UnloadImage(img);
                        UnloadRenderTexture(srt);
                    }
                    drawWrappedText("Pose your bot and click the button above to take a snapshot used as your bot preview.",
                                    {snapBox.x + 136.f, snapBox.y + 50.f, 126.f, 76.f}, 12, LIGHTGRAY);
                } else if (ws.tab == WorkshopState::Tab::Components) {
                    const float cpX = vpRect.x + vpRect.width + 26.f;
                    const float cpW = std::max(380.f, sw - cpX - 24.f);
                    static constexpr const char* kCatNames[6] = {"Power", "Extenders", "Mechanics", "Wheels", "Weapons", "Extras"};

                    const float catGap = 2.f;
                    const float catBtnW = (cpW - catGap * 5.f) / 6.f;
                    const float catLabelH = 18.f;
                    const float catIconH = 44.f;
                    const Rectangle catBox{cpX, vpY, cpW, catLabelH + catIconH + 4.f};
                    DrawRectangleRec(catBox, Color{24, 26, 30, 235});
                    DrawRectangleLinesEx(catBox, 1.f, Color{165, 170, 178, 220});
                    for (int ci = 0; ci < 6; ++ci) {
                        const float bx = cpX + ci * (catBtnW + catGap);
                        const Rectangle br{bx, vpY, catBtnW, catLabelH + catIconH + 4.f};
                        const bool sel = (ws.compCat == ci + 1);
                        const bool hov = !gUiInputBlocked && CheckCollisionPointRec(mouse, br);
                        const UiTexBg& catIcon = sel ? texCompCatS[ci] : texCompCatN[ci];
                        const float bodyH = catIconH + 4.f;
                        DrawRectangleRec({bx, vpY, catBtnW, catLabelH}, Color{52, 54, 58, 240});
                        const int lw = MeasureText(kCatNames[ci], 11);
                        DrawText(kCatNames[ci], static_cast<int>(bx + (catBtnW - lw) * 0.5f), static_cast<int>(vpY + 4.f), 11,
                                 sel ? WHITE : Color{215, 218, 224, 255});
                        DrawLine(static_cast<int>(bx), static_cast<int>(vpY + catLabelH),
                                 static_cast<int>(bx + catBtnW), static_cast<int>(vpY + catLabelH), Color{28, 30, 34, 235});
                        DrawRectangleRec({bx, vpY + catLabelH, catBtnW, bodyH}, catIcon.bg);
                        if (catIcon.tex.id) {
                            const float sc = std::min(1.f, std::min((catBtnW - 6.f) / std::max(1.f, static_cast<float>(catIcon.tex.width)),
                                                                    (bodyH - 4.f) / std::max(1.f, static_cast<float>(catIcon.tex.height))));
                            const float iw = static_cast<float>(catIcon.tex.width) * sc;
                            const float ih = static_cast<float>(catIcon.tex.height) * sc;
                            DrawTexturePro(catIcon.tex, {0, 0, static_cast<float>(catIcon.tex.width), static_cast<float>(catIcon.tex.height)},
                                           {bx + (catBtnW - iw) * 0.5f, vpY + catLabelH + (bodyH - ih) * 0.5f, iw, ih},
                                           {0, 0}, 0.f, WHITE);
                        }
                        if (hov && !sel) {
                            DrawRectangleRec(br, Color{255, 255, 255, 24});
                        }
                        DrawRectangleLinesEx(br, 1.f, sel ? Color{185, 175, 240, 255} : Color{32, 34, 38, 220});
                        if (hov && IsMouseButtonPressed(MOUSE_BUTTON_LEFT)) {
                            playUiClick();
                            ws.compCat = ci + 1;
                            ws.compStripScroll = 0.f;
                            ws.compStripDragging = false;
                            ws.compStripSel = -1;
                            ws.compStyleIdx = 0;
                            ws.compStyleDropdownOpen = false;
                            ws.compStyleScroll = 0.f;
                            ws.compStyleScrollDrag = false;
                            ws.compStripDragging = false;
                            ws.placingActive = false;
                            ws.placeHasPos = false;
                            ws.placeSnapHostSlot = -1;
                            ws.placeHasCandidate = false;
                            if (ws.burstPreviewEnd) {
                                ws.burstPreviewEnd = false;
                                rebuildWorkshopGpuFromBot(false);
                            }
                            ws.selPlacedComp = -1;
                        }
                    }

                    const auto catItems = catalog.catalogItemsForCategory(ws.compCat, ws.cheatbotUnlocked);
                    const float stripY = catBox.y + catBox.height + 2.f;
                    const float stripH = 74.f;
                    const float stripCardW = 84.f;
                    const float stripCardH = 66.f;
                    const float cardGap = 2.f;
                    const Rectangle stripRect{cpX, stripY, cpW, stripH};
                    DrawRectangleRec(stripRect, Color{24, 26, 30, 220});
                    DrawRectangleLinesEx(stripRect, 1.f, Color{135, 140, 148, 220});

                    const float contentW = static_cast<float>(catItems.size()) * (stripCardW + cardGap) + cardGap;
                    const float maxScroll = std::max(0.f, contentW - (cpW - 8.f));
                    if (!gUiInputBlocked && CheckCollisionPointRec(mouse, stripRect) && std::fabs(wheel) > 1e-4f) {
                        ws.compStripScroll = std::clamp(ws.compStripScroll - wheel * 52.f, 0.f, maxScroll);
                    }
                    ws.compStripScroll = std::clamp(ws.compStripScroll, 0.f, maxScroll);

                    std::string hoverTooltip;
                    BeginScissorMode(static_cast<int>(stripRect.x + 2.f), static_cast<int>(stripRect.y + 2.f),
                                     static_cast<int>(stripRect.width - 4.f), static_cast<int>(stripRect.height - 4.f));
                    for (int ii = 0; ii < static_cast<int>(catItems.size()); ++ii) {
                        const auto& it = catItems[ii];
                        const float ix = stripRect.x + cardGap + ii * (stripCardW + cardGap) - ws.compStripScroll;
                        const Rectangle card{ix, stripRect.y + 4.f, stripCardW, stripCardH};
                        if (card.x + card.width < stripRect.x || card.x > stripRect.x + stripRect.width) continue;
                        const bool isSel = (ws.compStripSel == ii && ws.selPlacedComp < 1);
                        const bool hov = !gUiInputBlocked && CheckCollisionPointRec(mouse, stripRect) && CheckCollisionPointRec(mouse, card);
                        const Color tileTint = isSel ? WHITE : (hov ? Color{205, 207, 216, 255} : Color{150, 150, 154, 255});
                        DrawRectangleRec(card, tileTint);
                        const Texture2D pvTex = getCompPreviewIcon(it.stats->previewImage);
                        if (pvTex.id) {
                            const float innerW = card.width - 2.f;
                            const float innerH = card.height - 2.f;
                            const float sc = std::min(innerW / std::max(1.f, static_cast<float>(pvTex.width)),
                                                      innerH / std::max(1.f, static_cast<float>(pvTex.height)));
                            const float pw = static_cast<float>(pvTex.width) * sc;
                            const float ph = static_cast<float>(pvTex.height) * sc;
                            DrawTexturePro(pvTex, {0, 0, static_cast<float>(pvTex.width), static_cast<float>(pvTex.height)},
                                           {card.x + 1.f + (innerW - pw) * 0.5f, card.y + 1.f + (innerH - ph) * 0.5f, pw, ph},
                                           {0, 0}, 0.f, tileTint);
                        } else {
                            DrawText(fitText(it.stats->displayName, static_cast<int>(card.width - 6.f), 10).c_str(),
                                     static_cast<int>(card.x + 4.f), static_cast<int>(card.y + 26.f), 10,
                                     isSel ? BLACK : Color{25, 25, 28, 255});
                        }
                        DrawRectangleLinesEx(card, isSel ? 2.f : 1.f, isSel ? Color{140, 125, 245, 255} : Color{36, 38, 42, 235});
                        if (hov) {
                            hoverTooltip = it.stats->displayName;
                            if (IsMouseButtonPressed(MOUSE_BUTTON_LEFT)) {
                                playUiClick();
                                ws.compStripSel = ii;
                                ws.compStyleIdx = 0;
                                ws.compStyleDropdownOpen = false;
                                ws.compStyleScroll = 0.f;
                                ws.compStyleScrollDrag = false;
                                ws.compStripDragging = false;
                                ws.placingActive = false;
                                ws.placeHasCandidate = false;
                                ws.selPlacedComp = -1;
                                ws.gizmoHoverAxis = WorkshopState::GizmoAxis::None;
                                ws.gizmoActiveAxis = WorkshopState::GizmoAxis::None;
                                ws.gizmoPreview = {};
                                ws.compEditSyncedIdx = -1;
                                loadComponentPreview(it.canonicalFile, false);
                            }
                        }
                    }
                    EndScissorMode();

                    const float sbY = stripRect.y + stripRect.height + 2.f;
                    const Rectangle sbTrack{cpX + 18.f, sbY, cpW - 36.f, 12.f};
                    DrawRectangleRec(sbTrack, Color{22, 24, 28, 220});
                    DrawRectangleLinesEx(sbTrack, 1.f, Color{105, 110, 118, 210});
                    if (uiRa2Button({cpX, sbY, 17.f, 12.f}, "<", false, ws.compStripScroll > 0.f, 10)) {
                        ws.compStripScroll = std::max(0.f, ws.compStripScroll - 120.f);
                    }
                    if (uiRa2Button({cpX + cpW - 17.f, sbY, 17.f, 12.f}, ">", false, ws.compStripScroll < maxScroll, 10)) {
                        ws.compStripScroll = std::min(maxScroll, ws.compStripScroll + 120.f);
                    }
                    if (maxScroll > 1.f) {
                        const float ratio = std::clamp((cpW - 8.f) / contentW, 0.12f, 1.f);
                        const float thumbW = sbTrack.width * ratio;
                        const float span = std::max(1.f, sbTrack.width - thumbW);
                        float thumbX = sbTrack.x + (ws.compStripScroll / maxScroll) * span;
                        const Rectangle thumbRect{thumbX, sbTrack.y + 1.f, thumbW, sbTrack.height - 2.f};
                        const bool thumbHov = !gUiInputBlocked && CheckCollisionPointRec(mouse, thumbRect);
                        const bool trackHov = !gUiInputBlocked && CheckCollisionPointRec(mouse, sbTrack);
                        if (IsMouseButtonPressed(MOUSE_BUTTON_LEFT)) {
                            if (thumbHov) {
                                ws.compStripDragging = true;
                                ws.compStripDragOffX = mouse.x - thumbX;
                            } else if (trackHov) {
                                ws.compStripDragging = true;
                                ws.compStripDragOffX = thumbW * 0.5f;
                            }
                        }
                        if (ws.compStripDragging) {
                            if (!IsMouseButtonDown(MOUSE_BUTTON_LEFT)) {
                                ws.compStripDragging = false;
                            } else {
                                const float t01 = std::clamp((mouse.x - ws.compStripDragOffX - sbTrack.x) / span, 0.f, 1.f);
                                ws.compStripScroll = t01 * maxScroll;
                            }
                        }
                        thumbX = sbTrack.x + (ws.compStripScroll / maxScroll) * span;
                        const Color tCol = (ws.compStripDragging || thumbHov)
                            ? Color{175, 182, 198, 250}
                            : Color{135, 140, 150, 235};
                        DrawRectangleRec({thumbX, sbTrack.y + 1.f, thumbW, sbTrack.height - 2.f}, tCol);
                    } else {
                        ws.compStripDragging = false;
                    }
                    if (!hoverTooltip.empty()) {
                        const int tw = MeasureText(hoverTooltip.c_str(), 12);
                        const Rectangle tt{std::min(sw - tw - 16.f, mouse.x + 10.f), mouse.y - 24.f, static_cast<float>(tw + 12), 20.f};
                        DrawRectangleRec(tt, Color{18, 20, 24, 235});
                        DrawRectangleLinesEx(tt, 1.f, Color{160, 165, 175, 220});
                        DrawText(hoverTooltip.c_str(), static_cast<int>(tt.x + 6.f), static_cast<int>(tt.y + 4.f), 12, WHITE);
                    }

                    uiCheckbox({cpX, sbY + 18.f, 162.f, 20.f}, "Snap angle (10 deg)",
                               ws.angleLock10, texChkOn, texChkOff, 13);
                    uiCheckbox({cpX + 172.f, sbY + 18.f, 84.f, 20.f}, "Mirror X",
                               ws.mirrorX, texChkOn, texChkOff, 13);
                    uiCheckbox({cpX + 262.f, sbY + 18.f, 84.f, 20.f}, "Mirror Z",
                               ws.mirrorZ, texChkOn, texChkOff, 13);
                    DrawText(ws.angleLock10 ? "10 deg" : "1 deg",
                             static_cast<int>(cpX + cpW - 46.f), static_cast<int>(sbY + 21.f), 12,
                             ws.angleLock10 ? SKYBLUE : Color{150, 235, 165, 255});
                    uiCheckbox({cpX, sbY + 40.f, 185.f, 20.f}, "Component Freedom",
                               ws.componentFreedom, texChkOn, texChkOff, 13);
                    if (ws.componentFreedom) {
                        DrawText(fitText("Free attach / no collisions / Rule of 7 / 800kg off",
                                         static_cast<int>(cpW - 198.f), 12).c_str(),
                                 static_cast<int>(cpX + 194.f), static_cast<int>(sbY + 43.f), 12, GOLD);
                    }

                    const float cardY = sbY + 64.f;
                    const float cardH = std::max(210.f, vpRect.y + vpRect.height - cardY - 6.f);
                    const Rectangle inspCard{cpX, cardY, cpW, cardH};
                    const bool showAdjust = (ws.selPlacedComp >= 1 && ws.selPlacedComp < static_cast<int>(ws.loadedBot.components.size()) && !ws.placingActive);
                    const bool showCatalog = (!showAdjust && ws.compStripSel >= 0 && ws.compStripSel < static_cast<int>(catItems.size()));

                    Rectangle ddBtnRect{};
                    bool hasDropdown = false;
                    std::vector<ra2::StyleOption> ddOpts;

                    if (showAdjust) {
                        BotComponent& pc = ws.loadedBot.components[ws.selPlacedComp];
                        const ComponentStats* pst = catalog.statsFor(pc.file);
                        const std::string pName = (pst && !pst->displayName.empty()) ? pst->displayName : pc.file;
                        float pMass = 0.f;
                        const std::string relGmf = catalog.modelFor(pc.file);
                        if (!relGmf.empty()) {
                            const std::string master = (pst && !pst->masterBody.empty()) ? pst->masterBody : catalog.masterFor(pc.file);
                            pMass = componentMassCached((fs::path(assets) / "Components" / relGmf).string(),
                                                        master, pst ? pst->massOverride : 0.f, wsGmfMassCache);
                        }

                        DrawRectangleRec(inspCard, Color{140, 144, 150, 38});
                        DrawRectangleLinesEx(inspCard, 1.f, Color{205, 210, 218, 225});
                        const Rectangle hdrBar{inspCard.x, inspCard.y, inspCard.width, 32.f};
                        DrawRectangleRec(hdrBar, Color{34, 36, 40, 210});
                        drawTextOutlined(pName.c_str(), static_cast<int>(hdrBar.x + 12.f), static_cast<int>(hdrBar.y + 7.f), 17, Color{255, 178, 102, 255});
                        const char* wTxt = TextFormat("%.1f kg", pMass);
                        drawTextOutlined(wTxt, static_cast<int>(hdrBar.x + hdrBar.width - MeasureText(wTxt, 15) - 12.f),
                                         static_cast<int>(hdrBar.y + 8.f), 15, Color{150, 175, 255, 255});

                        auto drawTransformEditor = [&](float startY, bool compact) {
                            const bool canMove = (pc.parent <= 0);
                            const int nSub = ws.gizmoFrame.valid ? ws.gizmoFrame.subtreeCount : 1;
                            const float lx = inspCard.x + 14.f;
                            const float lw = inspCard.width - 28.f;
                            if (!compact && startY > inspCard.y + 42.f) {
                                DrawLine(static_cast<int>(lx), static_cast<int>(startY - 6.f),
                                         static_cast<int>(lx + lw), static_cast<int>(startY - 6.f), Color{150, 158, 172, 110});
                            }
                            const char* hdr = canMove ? "Baseplate Anchor Transform" : "Attached Component Rotation";
                            const char* sub = canMove
                                ? TextFormat("Moves %d %s", nSub, nSub == 1 ? "part" : "parts")
                                : TextFormat("Rotates %d %s", nSub, nSub == 1 ? "part" : "parts");
                            drawTextOutlined(hdr, static_cast<int>(lx), static_cast<int>(startY), 13, Color{150, 220, 255, 255});
                            DrawText(sub, static_cast<int>(lx + lw - MeasureText(sub, 11)), static_cast<int>(startY + 2.f), 11, LIGHTGRAY);

                            const bool tfEnter = !gUiInputBlocked &&
                                (activeTextInputId >= 76 && activeTextInputId <= 79) &&
                                (IsKeyPressed(KEY_ENTER) || IsKeyPressed(KEY_KP_ENTER));

                            const float rowY = startY + (compact ? 18.f : 22.f);
                            const float boxW = std::clamp((lw - 134.f) * 0.25f, 52.f, 76.f);
                            float cx = lx;
                            DrawText("X:", static_cast<int>(cx), static_cast<int>(rowY + 5.f), 12, canMove ? Color{255, 120, 120, 255} : GRAY);
                            uiTextInput({cx + 16.f, rowY, boxW, 22.f}, ws.compEditX, activeTextInputId, 76, 8, "0.000",
                                        false, WHITE, 12, !gUiInputBlocked && canMove);
                            cx += 16.f + boxW + 8.f;
                            DrawText("Y:", static_cast<int>(cx), static_cast<int>(rowY + 5.f), 12, canMove ? Color{120, 240, 130, 255} : GRAY);
                            uiTextInput({cx + 16.f, rowY, boxW, 22.f}, ws.compEditY, activeTextInputId, 77, 8, "0.000",
                                        false, WHITE, 12, !gUiInputBlocked && canMove);
                            cx += 16.f + boxW + 8.f;
                            DrawText("Z:", static_cast<int>(cx), static_cast<int>(rowY + 5.f), 12, canMove ? Color{120, 175, 255, 255} : GRAY);
                            uiTextInput({cx + 16.f, rowY, boxW, 22.f}, ws.compEditZ, activeTextInputId, 78, 8, "0.000",
                                        false, WHITE, 12, !gUiInputBlocked && canMove);
                            cx += 16.f + boxW + 8.f;
                            DrawText("A:", static_cast<int>(cx), static_cast<int>(rowY + 5.f), 12, Color{255, 225, 110, 255});
                            uiTextInput({cx + 16.f, rowY, std::min(boxW, 56.f), 22.f}, ws.compEditAng, activeTextInputId, 79, 6, "0",
                                        false, WHITE, 12, !gUiInputBlocked);
                            const float apW = 54.f;
                            const bool applyClick = uiRa2Button({lx + lw - apW, rowY, apW, 22.f}, "Apply", false, true, 12);
                            if (applyClick || tfEnter) {
                                auto parseStrictFloat = [](const std::string& s, float& outV) -> bool {
                                    size_t a = 0;
                                    while (a < s.size() && (s[a] == ' ' || s[a] == '\t')) ++a;
                                    size_t b = s.size();
                                    while (b > a && (s[b - 1] == ' ' || s[b - 1] == '\t')) --b;
                                    if (a == b) return false;
                                    const std::string subS = s.substr(a, b - a);
                                    char* endP = nullptr;
                                    const float v = std::strtof(subS.c_str(), &endP);
                                    if (!endP || endP != subS.c_str() + subS.size() || !std::isfinite(v)) return false;
                                    outV = v;
                                    return true;
                                };
                                float nx = pc.pos.x, ny = pc.height, nz = pc.pos.z, na = pc.angle * (180.f / PI);
                                bool parsedOk = parseStrictFloat(ws.compEditAng, na);
                                if (canMove) {
                                    parsedOk = parsedOk && parseStrictFloat(ws.compEditX, nx) &&
                                               parseStrictFloat(ws.compEditY, ny) && parseStrictFloat(ws.compEditZ, nz);
                                }
                                if (!parsedOk) {
                                    showCompAlert("Enter valid numeric coordinates and angle.");
                                } else {
                                    std::string err;
                                    if (ra2::placer::tryTransformComponentSubtree(
                                            ws.loadedBot, ws.assembled, ws.selPlacedComp,
                                            {nx, 0.f, nz}, ny, na, catalog, wsAngleStep, &err, ws.componentFreedom, &installMaxSphere)) {
                                        rebuildWorkshopGpuFromBot(false);
                                        if (!ra2::saveBotComponentsFile(ws.botPath, ws.loadedBot, ws.stockClass)) {
                                            showCompAlert("Failed to save transformed component.");
                                        } else {
                                            refreshHqSlotViews();
                                        }
                                        activeTextInputId = -1;
                                        syncCompTransformFields();
                                        playWorkshopSfx("sounds\\point_plotted.wav");
                                    } else {
                                        showCompAlert(err.empty() ? "Cannot move superstructure here." : err);
                                    }
                                }
                            }
                            if (!compact) {
                                DrawText("Drag 3D viewport gizmos: Arrows/Square = move, Ring = rotate (Shift: 0.05m grid)",
                                         static_cast<int>(lx), static_cast<int>(rowY + 28.f), 10, Color{195, 205, 220, 220});
                            }
                        };

                        if (pc.type == "BurstMotor") {
                            float startDeg = ra2::placer::clampBurstStartDeg(pc.burstStart * (180.f / PI), wsAngleStep);
                            float endDeg = ra2::placer::clampBurstEndDeg(pc.burstEnd * (180.f / PI), wsAngleStep);
                            float s01 = std::clamp((startDeg - ra2::placer::kMinBurstStartDeg) /
                                                   (ra2::placer::kMaxBurstStartDeg - ra2::placer::kMinBurstStartDeg), 0.f, 1.f);
                            float e01 = std::clamp((endDeg + ra2::placer::kMaxBurstArcDeg) /
                                                   (2.f * ra2::placer::kMaxBurstArcDeg), 0.f, 1.f);
                            bool sRel = false, eRel = false;
                            drawTextOutlined(TextFormat("Range of motion start: %.0f deg", startDeg),
                                             static_cast<int>(inspCard.x + 14.f), static_cast<int>(inspCard.y + 40.f), 13, WHITE);
                            if (uiHorizSlider({inspCard.x + 14.f, inspCard.y + 58.f, inspCard.width - 40.f, 22.f}, s01, ws.dragBurstStart, sRel, texSlider)) {
                                const float deg = ra2::placer::clampBurstStartDeg(
                                    ra2::placer::kMinBurstStartDeg + s01 * (ra2::placer::kMaxBurstStartDeg - ra2::placer::kMinBurstStartDeg), wsAngleStep);
                                pc.burstStart = deg * (PI / 180.f);
                                pc.hasBurstLimits = true;
                                ws.burstPreviewEnd = false;
                                rebuildWorkshopGpuFromBot(false);
                            }
                            drawTextOutlined(TextFormat("Range of motion end: %+.0f deg (max +/-%.0f deg)", endDeg, ra2::placer::kMaxBurstArcDeg),
                                             static_cast<int>(inspCard.x + 14.f), static_cast<int>(inspCard.y + 88.f), 13, WHITE);
                            if (uiHorizSlider({inspCard.x + 14.f, inspCard.y + 106.f, inspCard.width - 40.f, 22.f}, e01, ws.dragBurstEnd, eRel, texSlider)) {
                                const float deg = ra2::placer::clampBurstEndDeg(
                                    -ra2::placer::kMaxBurstArcDeg + e01 * (2.f * ra2::placer::kMaxBurstArcDeg), wsAngleStep);
                                pc.burstEnd = deg * (PI / 180.f);
                                pc.hasBurstLimits = true;
                                ws.burstPreviewEnd = true;
                                rebuildWorkshopGpuFromBot(false);
                            }
                            if (sRel || eRel) {
                                ra2::saveBotComponentsFile(ws.botPath, ws.loadedBot, ws.stockClass);
                            }
                            drawTransformEditor(inspCard.y + 142.f, true);
                        } else if (pc.type == "SmartZone") {
                            drawTextOutlined("Enter a name for this zone:",
                                             static_cast<int>(inspCard.x + 14.f), static_cast<int>(inspCard.y + 44.f), 14, WHITE);
                            const bool chg = uiTextInput({inspCard.x + 14.f, inspCard.y + 66.f, std::min(300.f, inspCard.width - 28.f), 26.f},
                                                         pc.smartZoneName, activeTextInputId, 42, 32,
                                                         "unnamed zone", false, Color{255, 210, 120, 255}, 14, !gUiInputBlocked);
                            if (chg) {
                                ra2::saveBotComponentsFile(ws.botPath, ws.loadedBot, ws.stockClass);
                            }
                            drawTransformEditor(inspCard.y + 114.f, false);
                        } else {
                            drawTransformEditor(inspCard.y + 48.f, false);
                        }
                    } else if (showCatalog) {
                        const auto& baseItem = catItems[ws.compStripSel];
                        const ComponentStats* activeSt = catalog.statsFor(ws.compActiveFile);
                        if (!activeSt) activeSt = baseItem.stats;
                        ddOpts = baseItem.stats->styleOptions;
                        hasDropdown = (ddOpts.size() > 1);

                        DrawRectangleRec(inspCard, Color{140, 144, 150, 38});
                        DrawRectangleLinesEx(inspCard, 1.f, Color{205, 210, 218, 225});
                        const Rectangle hdrBar{inspCard.x, inspCard.y, inspCard.width, 32.f};
                        DrawRectangleRec(hdrBar, Color{34, 36, 40, 210});
                        drawTextOutlined(activeSt->displayName.c_str(), static_cast<int>(hdrBar.x + 12.f), static_cast<int>(hdrBar.y + 7.f), 17, Color{255, 178, 102, 255});
                        const char* wTxt = TextFormat("%.1f kg", ws.compPreviewMassKg);
                        drawTextOutlined(wTxt, static_cast<int>(hdrBar.x + hdrBar.width - MeasureText(wTxt, 15) - 12.f),
                                         static_cast<int>(hdrBar.y + 8.f), 15, Color{150, 175, 255, 255});

                        const float pvSz = std::min(cardH - 56.f, cpW * 0.44f);
                        const Rectangle pvRect{inspCard.x + 16.f, inspCard.y + 44.f, pvSz, pvSz};
                        const int prtW = std::max(64, static_cast<int>(pvSz));
                        const int prtH = std::max(64, static_cast<int>(pvSz));
                        if (ws.compPreviewRt.id == 0 || ws.cpRtW != prtW || ws.cpRtH != prtH) {
                            if (ws.compPreviewRt.id != 0) UnloadRenderTexture(ws.compPreviewRt);
                            ws.compPreviewRt = LoadRenderTexture(prtW, prtH);
                            ws.cpRtW = prtW;
                            ws.cpRtH = prtH;
                        }
                        const Rectangle attachRect{pvRect.x + 8.f, pvRect.y + pvRect.height - 40.f, 56.f, 34.f};
                        const bool pvHover = !gUiInputBlocked && !ws.compStyleDropdownOpen &&
                                             CheckCollisionPointRec(mouse, pvRect) && !CheckCollisionPointRec(mouse, attachRect);

                        auto makeCompPreviewCam = [&]() -> Camera3D {
                            const float yr = ws.cpYaw * DEG2RAD, pr = ws.cpPitch * DEG2RAD;
                            const float cp = std::cos(pr);
                            Camera3D c{};
                            c.target = ws.cpCenter;
                            c.position = {
                                ws.cpCenter.x + ws.cpDist * cp * std::sin(yr),
                                ws.cpCenter.y + ws.cpDist * std::sin(pr),
                                ws.cpCenter.z + ws.cpDist * cp * std::cos(yr)
                            };
                            c.up = {0.f, 1.f, 0.f};
                            c.fovy = 40.f;
                            c.projection = CAMERA_PERSPECTIVE;
                            return c;
                        };
                        std::vector<ra2::placer::AttachPointInfo> selectablePreviewAps;
                        if (!ws.compPreviewAps.empty()) {
                            for (const auto& ap : ws.compPreviewAps) {
                                if (ra2::placer::isSelectableChildMount(ap.flags, ws.componentFreedom)) {
                                    selectablePreviewAps.push_back(ap);
                                }
                            }
                            if (selectablePreviewAps.empty()) selectablePreviewAps = ws.compPreviewAps;
                            bool selFound = false;
                            for (const auto& ap : selectablePreviewAps) {
                                if (ap.id == ws.compSelectedMountId) { selFound = true; break; }
                            }
                            if (!selFound) ws.compSelectedMountId = selectablePreviewAps.front().id;
                        }
                        if (pvHover) {
                            const bool lmbPressed = IsMouseButtonPressed(MOUSE_BUTTON_LEFT);
                            const bool rmbPressed = IsMouseButtonPressed(MOUSE_BUTTON_RIGHT);
                            if (lmbPressed || rmbPressed) {
                                ws.cpDragging = true;
                                ws.cpPressLeft = lmbPressed;
                                ws.cpPressPos = mouse;
                                ws.cpPressMoved = false;
                            }
                            if (std::fabs(wheel) > 1e-4f) {
                                ws.cpDist = std::clamp(ws.cpDist - wheel * 0.16f, std::max(0.25f, ws.cpRadius * 1.2f), std::max(2.5f, ws.cpRadius * 6.5f));
                            }
                        }
                        if (ws.cpDragging) {
                            const float dragThresh = ws.cpPressLeft ? 9.f : 4.f;
                            if (std::hypot(mouse.x - ws.cpPressPos.x, mouse.y - ws.cpPressPos.y) > dragThresh) ws.cpPressMoved = true;
                            if (!IsMouseButtonDown(MOUSE_BUTTON_LEFT) && !IsMouseButtonDown(MOUSE_BUTTON_RIGHT)) {
                                if (ws.cpPressLeft && !ws.cpPressMoved && !selectablePreviewAps.empty()) {
                                    const Camera3D ccam = makeCompPreviewCam();
                                    const Vector2 lm{
                                        std::clamp(mouse.x - pvRect.x, 0.f, static_cast<float>(prtW)),
                                        std::clamp(mouse.y - pvRect.y, 0.f, static_cast<float>(prtH))};
                                    const Ray ray = GetScreenToWorldRayEx(lm, ccam, prtW, prtH);
                                    auto rayBoxHit = [](const Ray& r, Vector3 center, float half) -> float {
                                        float tmin = 0.f, tmax = 1e9f;
                                        const float o[3] = {r.position.x, r.position.y, r.position.z};
                                        const float d[3] = {r.direction.x, r.direction.y, r.direction.z};
                                        const float c[3] = {center.x, center.y, center.z};
                                        for (int a = 0; a < 3; ++a) {
                                            const float mn = c[a] - half, mx = c[a] + half;
                                            if (std::fabs(d[a]) < 1e-6f) {
                                                if (o[a] < mn || o[a] > mx) return -1.f;
                                            } else {
                                                float t1 = (mn - o[a]) / d[a], t2 = (mx - o[a]) / d[a];
                                                if (t1 > t2) std::swap(t1, t2);
                                                tmin = std::max(tmin, t1);
                                                tmax = std::min(tmax, t2);
                                                if (tmin > tmax) return -1.f;
                                            }
                                        }
                                        return (tmin >= 0.f) ? tmin : -1.f;
                                    };
                                    int bestId = -1;
                                    float bestT = 1e9f;
                                    for (const auto& ap : selectablePreviewAps) {
                                        const bool sel = (ap.id == ws.compSelectedMountId);
                                        const float sz = sel ? 0.052f : 0.038f;
                                        const float half = std::max(0.032f, sz * 0.75f);
                                        const Vector3 wp{ap.localPos.x, ap.localPos.y, -ap.localPos.z};
                                        const float hitT = rayBoxHit(ray, wp, half);
                                        if (hitT >= 0.f && hitT < bestT) {
                                            bestT = hitT;
                                            bestId = ap.id;
                                        }
                                    }
                                    if (bestId < 0) {
                                        float bestD = 28.f;
                                        float bestDepth = 1e9f;
                                        for (const auto& ap : selectablePreviewAps) {
                                            const Vector3 wp{ap.localPos.x, ap.localPos.y, -ap.localPos.z};
                                            const Vector2 sp = GetWorldToScreenEx(wp, ccam, prtW, prtH);
                                            const float d = std::hypot(lm.x - sp.x, lm.y - sp.y);
                                            const float depth = Vector3Distance(ccam.position, wp);
                                            if (d < bestD || (std::fabs(d - bestD) < 1e-2f && depth < bestDepth)) {
                                                bestD = d;
                                                bestDepth = depth;
                                                bestId = ap.id;
                                            }
                                        }
                                    }
                                    if (bestId >= 0) {
                                        ws.compSelectedMountId = bestId;
                                        playUiClick();
                                    }
                                }
                                ws.cpDragging = false;
                            } else if (ws.cpPressMoved) {
                                const Vector2 md = GetMouseDelta();
                                ws.cpYaw -= md.x * 0.60f;
                                ws.cpPitch = std::clamp(ws.cpPitch + md.y * 0.50f, -75.f, 75.f);
                            }
                        }

                        BeginTextureMode(ws.compPreviewRt);
                        ClearBackground(Color{16, 17, 20, 255});
                        if (!ws.compPreviewGpu.empty()) {
                            const Camera3D ccam = makeCompPreviewCam();
                            BeginMode3D(ccam);
                            rlEnableBackfaceCulling();
                            rlSetCullFace(RL_CULL_FACE_BACK);
                            curEv = curLm = curVc = -1;
                            curAlphaCut = -1.f;
                            curTwoSided = 0;
                            for (const GpuPart& g : ws.compPreviewGpu) {
                                if (g.kind != 0) continue;
                                setPartUniforms(g);
                                DrawModelEx(g.model, {0.f, 0.f, 0.f}, {0.f, 1.f, 0.f}, 0.f, {1.f, 1.f, -1.f}, WHITE);
                            }
                            for (const auto& ap : selectablePreviewAps) {
                                const bool sel = (ap.id == ws.compSelectedMountId);
                                const float sz = sel ? 0.052f : 0.038f;
                                const Vector3 pos{ap.localPos.x, ap.localPos.y, -ap.localPos.z};
                                DrawCube(pos, sz, sz, sz, sel ? YELLOW : Color{50, 225, 70, 220});
                                DrawCubeWires(pos, sz, sz, sz, sel ? ORANGE : Color{16, 80, 24, 255});
                            }
                            EndMode3D();
                        }
                        EndTextureMode();
                        DrawTextureRec(ws.compPreviewRt.texture,
                                       {0.f, 0.f, static_cast<float>(ws.cpRtW), -static_cast<float>(ws.cpRtH)},
                                       {pvRect.x, pvRect.y}, WHITE);
                        DrawRectangleLinesEx(pvRect, 1.f, Color{150, 155, 165, 225});

                        const bool atHov = !gUiInputBlocked && !ws.compStyleDropdownOpen &&
                                           ws.compPreviewModel != nullptr && CheckCollisionPointRec(mouse, attachRect);
                        if (texAttachBtn.id) {
                            DrawTexturePro(texAttachBtn,
                                           {0, 0, static_cast<float>(texAttachBtn.width), static_cast<float>(texAttachBtn.height)},
                                           attachRect, {0, 0}, 0.f,
                                           ws.compPreviewModel ? (atHov ? WHITE : Color{230, 230, 240, 245}) : Color{120, 120, 125, 120});
                        } else {
                            DrawRectangleRec(attachRect, atHov ? Color{110, 95, 200, 245} : Color{82, 70, 155, 235});
                            DrawRectangleLinesEx(attachRect, 1.f, WHITE);
                            DrawText("ATTACH", static_cast<int>(attachRect.x + 10.f), static_cast<int>(attachRect.y + 8.f), 11, WHITE);
                        }
                        if (atHov && IsMouseButtonPressed(MOUSE_BUTTON_LEFT)) {
                            playUiClick();
                            ws.placingActive = true;
                            ws.placeAngleDeg = 0.f;
                            ws.placeAngleAccumDeg = 0.f;
                            ws.placeHeightM = 0.f;
                            ws.placeHeightAccumM = 0.f;
                            ws.placeHasPos = false;
                            ws.placeSnapHostSlot = -1;
                            ws.placeHasCandidate = false;
                            ws.selPlacedComp = -1;
                            ws.gizmoHoverAxis = WorkshopState::GizmoAxis::None;
                            ws.gizmoActiveAxis = WorkshopState::GizmoAxis::None;
                            ws.gizmoPreview = {};
                            ws.compEditSyncedIdx = -1;
                        }

                        const float dX = pvRect.x + pvRect.width + 18.f;
                        const float dW = std::max(120.f, inspCard.x + inspCard.width - dX - 16.f);
                        float descY = inspCard.y + 58.f;
                        if (hasDropdown) {
                            DrawText(TextFormat("Component options (%zu):", ddOpts.size()),
                                     static_cast<int>(dX), static_cast<int>(inspCard.y + 44.f), 13, Color{225, 228, 234, 255});
                            ddBtnRect = {dX, inspCard.y + 64.f, std::min(190.f, dW), 24.f};
                            const int curIdx = std::clamp(ws.compStyleIdx, 0, static_cast<int>(ddOpts.size()) - 1);
                            DrawRectangleRec(ddBtnRect, Color{30, 32, 36, 245});
                            DrawRectangleLinesEx(ddBtnRect, 1.f, Color{185, 190, 200, 230});
                            DrawText(fitText(ddOpts[curIdx].label, static_cast<int>(ddBtnRect.width - 26.f), 13).c_str(),
                                     static_cast<int>(ddBtnRect.x + 8.f), static_cast<int>(ddBtnRect.y + 5.f), 13, WHITE);
                            if (texDownArrow.id) {
                                DrawTexture(texDownArrow, static_cast<int>(ddBtnRect.x + ddBtnRect.width - 18.f),
                                            static_cast<int>(ddBtnRect.y + 4.f), WHITE);
                            } else {
                                DrawText("v", static_cast<int>(ddBtnRect.x + ddBtnRect.width - 14.f),
                                         static_cast<int>(ddBtnRect.y + 5.f), 13, LIGHTGRAY);
                            }
                            if (!gUiInputBlocked && CheckCollisionPointRec(mouse, ddBtnRect) && IsMouseButtonPressed(MOUSE_BUTTON_LEFT)) {
                                playUiClick();
                                ws.compStyleDropdownOpen = !ws.compStyleDropdownOpen;
                                ws.compStyleScrollDrag = false;
                                if (ws.compStyleDropdownOpen) {
                                    ws.compStyleScroll = std::max(0.f, static_cast<float>(ws.compStyleIdx - 2) * 22.f);
                                }
                            }
                            descY = ddBtnRect.y + ddBtnRect.height + 16.f;
                        }
                        if (!activeSt->description.empty() && activeSt->description != "undefined") {
                            drawWrappedText(activeSt->description,
                                            {dX, descY, dW, std::max(40.f, inspCard.y + inspCard.height - descY - 12.f)},
                                            13, Color{230, 232, 238, 255});
                        }

                        if (hasDropdown && ws.compStyleDropdownOpen) {
                            const float itemH = 22.f;
                            const float totalH = itemH * static_cast<float>(ddOpts.size());
                            const float availBelow = sh - (ddBtnRect.y + ddBtnRect.height) - 10.f;
                            const float availAbove = ddBtnRect.y - 10.f;
                            const bool openBelow = (availBelow >= std::min(totalH, 180.f) || availBelow >= availAbove);
                            const float maxH = std::max(88.f, openBelow ? availBelow : availAbove);
                            const bool needScroll = (totalH > maxH + 1.f);
                            const float listH = needScroll ? maxH : totalH;
                            const float listY = openBelow ? (ddBtnRect.y + ddBtnRect.height) : (ddBtnRect.y - listH);
                            const Rectangle listRect{ddBtnRect.x, listY, ddBtnRect.width, listH};
                            const float maxScroll = std::max(0.f, totalH - listH);

                            if (!needScroll || !IsMouseButtonDown(MOUSE_BUTTON_LEFT)) ws.compStyleScrollDrag = false;
                            if (needScroll && CheckCollisionPointRec(mouse, listRect) && std::fabs(wheel) > 1e-4f) {
                                ws.compStyleScroll = std::clamp(ws.compStyleScroll - wheel * itemH * 3.f, 0.f, maxScroll);
                            }

                            DrawRectangleRec(listRect, Color{24, 26, 30, 252});
                            DrawRectangleLinesEx(listRect, 1.f, Color{190, 195, 205, 240});

                            const float sbW = needScroll ? 12.f : 0.f;
                            const Rectangle contentRect{listRect.x + 1.f, listRect.y + 1.f,
                                                        listRect.width - sbW - 2.f, listRect.height - 2.f};
                            if (needScroll && maxScroll > 0.f) {
                                const Rectangle sbTrack{listRect.x + listRect.width - 10.f, listRect.y + 2.f,
                                                        8.f, listRect.height - 4.f};
                                const float thumbH = std::max(24.f, sbTrack.height * (listH / totalH));
                                const float thumbSpan = std::max(1.f, sbTrack.height - thumbH);
                                ws.compStyleScroll = std::clamp(ws.compStyleScroll, 0.f, maxScroll);
                                const float thumbY = sbTrack.y + thumbSpan * (ws.compStyleScroll / maxScroll);
                                const Rectangle sbThumb{sbTrack.x, thumbY, sbTrack.width, thumbH};
                                if (IsMouseButtonPressed(MOUSE_BUTTON_LEFT)) {
                                    if (CheckCollisionPointRec(mouse, sbThumb)) {
                                        ws.compStyleScrollDrag = true;
                                        ws.compStyleScrollDragOffY = mouse.y - thumbY;
                                    } else if (CheckCollisionPointRec(mouse, sbTrack)) {
                                        const float frac = std::clamp((mouse.y - sbTrack.y - thumbH * 0.5f) / thumbSpan, 0.f, 1.f);
                                        ws.compStyleScroll = frac * maxScroll;
                                    }
                                }
                                if (ws.compStyleScrollDrag && IsMouseButtonDown(MOUSE_BUTTON_LEFT)) {
                                    const float frac = std::clamp((mouse.y - ws.compStyleScrollDragOffY - sbTrack.y) / thumbSpan, 0.f, 1.f);
                                    ws.compStyleScroll = frac * maxScroll;
                                }
                                DrawRectangleRec(sbTrack, Color{38, 40, 48, 240});
                                DrawRectangleRec(sbThumb, ws.compStyleScrollDrag ? Color{165, 160, 235, 255} : Color{125, 128, 142, 245});
                            }
                            ws.compStyleScroll = std::clamp(ws.compStyleScroll, 0.f, maxScroll);

                            const int firstIdx = std::max(0, static_cast<int>(ws.compStyleScroll / itemH));
                            const int lastIdx = std::min(static_cast<int>(ddOpts.size()),
                                                         static_cast<int>((ws.compStyleScroll + listH) / itemH) + 2);
                            BeginScissorMode(static_cast<int>(contentRect.x), static_cast<int>(contentRect.y),
                                             std::max(1, static_cast<int>(contentRect.width)),
                                             std::max(1, static_cast<int>(contentRect.height)));
                            for (int oi = firstIdx; oi < lastIdx; ++oi) {
                                const Rectangle row{contentRect.x, listRect.y + oi * itemH - ws.compStyleScroll,
                                                    contentRect.width, itemH};
                                const bool sel = (oi == ws.compStyleIdx);
                                const bool hov = !ws.compStyleScrollDrag &&
                                                 CheckCollisionPointRec(mouse, contentRect) &&
                                                 CheckCollisionPointRec(mouse, row);
                                if (sel || hov) {
                                    DrawRectangleRec(row, sel ? Color{92, 82, 168, 245} : Color{60, 64, 78, 245});
                                }
                                DrawText(fitText(ddOpts[oi].label, static_cast<int>(row.width - 12.f), 13).c_str(),
                                         static_cast<int>(row.x + 8.f), static_cast<int>(row.y + 4.f), 13, WHITE);
                                if (hov && IsMouseButtonPressed(MOUSE_BUTTON_LEFT)) {
                                    playUiClick();
                                    ws.compStyleIdx = oi;
                                    ws.compStyleDropdownOpen = false;
                                    ws.compStyleScrollDrag = false;
                                    ws.compStripDragging = false;
                                    loadComponentPreview(ddOpts[oi].canonicalFile, true);
                                }
                            }
                            EndScissorMode();
                            if (IsMouseButtonPressed(MOUSE_BUTTON_LEFT) &&
                                !CheckCollisionPointRec(mouse, ddBtnRect) &&
                                !CheckCollisionPointRec(mouse, listRect)) {
                                ws.compStyleDropdownOpen = false;
                                ws.compStyleScrollDrag = false;
                                ws.compStripDragging = false;
                            }
                        }
                    }

                    bool hasControlBoard = false;
                    for (const BotComponent& bc : ws.loadedBot.components) {
                        if (bc.type == "ControlBoard") { hasControlBoard = true; break; }
                    }
                    std::string compAlert;
                    if (ws.placingActive && ws.placeHasCandidate && !ws.placeValidation.valid) {
                        compAlert = ws.placeValidation.alert;
                    } else if (!ws.compAlertMsg.empty()) {
                        compAlert = ws.compAlertMsg;
                    }
                    const char* compTip = !compAlert.empty()
                        ? compAlert.c_str()
                        : (!hasControlBoard
                            ? "Click the Control Board (under Power) to add it first"
                            : (ws.placingActive
                                ? TextFormat("Click inside chassis or green box to place. Hold Shift+Mouse: rotate %.0f deg, Ctrl+Mouse: height, RMB: cancel.", wsAngleStep)
                                : (ws.compPreviewAps.size() > 1 && showCatalog
                                    ? "Click a green box to change the component's attachment point. Then click the Attach button to place a component."
                                    : (showAdjust
                                        ? "Click REMOVE or press Delete to remove the selected component."
                                        : "Click the Attach button to place a component."))));
                    const int ctw = MeasureText(compTip, 15);
                    const float ctipX = (sw - ctw - 28.f) * 0.5f;
                    const float ctipY = vpRect.y + vpRect.height + 10.f;
                    if (!compAlert.empty()) {
                        if (texAlertIcon.id) DrawTexture(texAlertIcon, static_cast<int>(ctipX), static_cast<int>(ctipY), WHITE);
                        else DrawText("(!)", static_cast<int>(ctipX), static_cast<int>(ctipY), 14, YELLOW);
                        drawTextOutlined(compTip, static_cast<int>(ctipX + 26.f), static_cast<int>(ctipY + 1.f), 15, Color{245, 225, 95, 255});
                    } else {
                        if (texTipIcon.id) DrawTexture(texTipIcon, static_cast<int>(ctipX), static_cast<int>(ctipY), WHITE);
                        else DrawText("[tip]", static_cast<int>(ctipX), static_cast<int>(ctipY), 13, SKYBLUE);
                        drawTextOutlined(compTip, static_cast<int>(ctipX + 26.f), static_cast<int>(ctipY + 1.f), 15, Color{145, 155, 255, 255});
                    }
                } else if (ws.tab == WorkshopState::Tab::Wiring) {
                    const float wpX = vpRect.x + vpRect.width + 24.f;
                    const float wpW = std::max(380.f, sw - wpX - 24.f);
                    const float wpY = vpY;

                    // Top palette bar (SWITCH, BUTTON, ANALOG).
                    struct PalDef { int type; const char* label; const UiTexBg* icon; const Texture2D* fullTex; };
                    const PalDef kPal[3] = {
                        {ra2::wiring::kCtrlSwitch, "SWITCH", &texCtrlIconSwitch, &texCtrlSwitch},
                        {ra2::wiring::kCtrlButton, "BUTTON", &texCtrlIconButton, &texCtrlButton},
                        {ra2::wiring::kCtrlAnalog, "ANALOG", &texCtrlIconAnalog, &texCtrlAnalog},
                    };
                    const float palBtnW = 36.f, palBtnH = 30.f, palGap = 6.f;
                    for (int pi = 0; pi < 3; ++pi) {
                        const float px = wpX + pi * (palBtnW + palGap);
                        const Rectangle pr{px, wpY, palBtnW, palBtnH};
                        const bool hov = !gUiInputBlocked && CheckCollisionPointRec(mouse, pr);
                        DrawRectangleRec(pr, kPal[pi].icon->bg);
                        if (kPal[pi].icon->tex.id) {
                            DrawTexturePro(kPal[pi].icon->tex,
                                           {0, 0, static_cast<float>(kPal[pi].icon->tex.width), static_cast<float>(kPal[pi].icon->tex.height)},
                                           {pr.x + 2.f, pr.y + 1.f, pr.width - 4.f, pr.height - 2.f}, {0, 0}, 0.f, WHITE);
                        } else if (kPal[pi].fullTex->id) {
                            DrawTexturePro(*kPal[pi].fullTex,
                                           {0, 0, static_cast<float>(kPal[pi].fullTex->width), static_cast<float>(kPal[pi].fullTex->height)},
                                           pr, {0, 0}, 0.f, WHITE);
                        }
                        if (hov) DrawRectangleRec(pr, Color{255, 255, 255, 36});
                        DrawRectangleLinesEx(pr, 1.f, hov ? Color{190, 175, 255, 255} : Color{32, 34, 38, 230});
                        const int lw = MeasureText(kPal[pi].label, 9);
                        drawTextOutlined(kPal[pi].label, static_cast<int>(px + (palBtnW - lw) * 0.5f), static_cast<int>(wpY + palBtnH + 2.f), 9, LIGHTGRAY);
                        if (hov && IsMouseButtonPressed(MOUSE_BUTTON_LEFT)) {
                            ws.wireDragging = true;
                            ws.wireDragCtrlType = kPal[pi].type;
                            ws.wireDragFromIdx = -1;
                            ws.wireDragStartPos = mouse;
                        }
                    }
                    const char* palInstr = "Click and drag controls onto the grid below to build your robot controller.";
                    drawWrappedText(palInstr, {wpX + 132.f, wpY + 4.f, std::max(160.f, wpW - 134.f), 34.f}, 12, Color{225, 228, 234, 255});

                    // 3x3 Controller graphic (wiring_controller.tga).
                    const float btnRowH = 34.f;
                    const float availCtrlY = wpY + palBtnH + 16.f;
                    const float availCtrlH = std::max(240.f, (vpRect.y + vpRect.height) - availCtrlY - btnRowH);
                    const float ctrlAspect = (texCtrlBg.id && texCtrlBg.height > 0)
                        ? static_cast<float>(texCtrlBg.width) / static_cast<float>(texCtrlBg.height)
                        : 1.0f;
                    float ctrlW = wpW;
                    float ctrlH = ctrlW / ctrlAspect;
                    if (ctrlH > availCtrlH) {
                        ctrlH = availCtrlH;
                        ctrlW = ctrlH * ctrlAspect;
                    }
                    const Rectangle ctrlRect{wpX + (wpW - ctrlW) * 0.5f, availCtrlY + (availCtrlH - ctrlH) * 0.5f, ctrlW, ctrlH};
                    if (texCtrlBg.id) {
                        DrawTexturePro(texCtrlBg, {0, 0, static_cast<float>(texCtrlBg.width), static_cast<float>(texCtrlBg.height)},
                                       ctrlRect, {0, 0}, 0.f, WHITE);
                    } else {
                        DrawRectangleRec(ctrlRect, Color{135, 135, 135, 240});
                        DrawRectangleLinesEx(ctrlRect, 3.f, BLACK);
                    }

                    const float gx = ctrlRect.x + ctrlRect.width * 0.064f;
                    const float gy = ctrlRect.y + ctrlRect.height * 0.243f;
                    const float gw = ctrlRect.width * 0.880f;
                    const float gh = ctrlRect.height * 0.700f;
                    const float cellW = gw / static_cast<float>(ra2::wiring::kGridCols);
                    const float cellH = gh / static_cast<float>(ra2::wiring::kGridRows);

                    int hovCol = -1, hovRow = -1;
                    for (int row = 0; row < ra2::wiring::kGridRows; ++row) {
                        for (int col = 0; col < ra2::wiring::kGridCols; ++col) {
                            const Rectangle cr{gx + col * cellW, gy + row * cellH, cellW, cellH};
                            if (!gUiInputBlocked && CheckCollisionPointRec(mouse, cr)) {
                                hovCol = col;
                                hovRow = row;
                            }
                            DrawRectangleLinesEx(cr, 1.f, Color{102, 102, 102, 220});
                            const int ci = ra2::wiring::findControlAtCell(ws.loadedBot, col, row);
                            if (ci >= 0) {
                                const BotControl& bc = ws.loadedBot.controls[static_cast<size_t>(ci)];
                                const Texture2D& icon = (bc.kind[2] == ra2::wiring::kCtrlSwitch) ? texCtrlSwitch
                                                      : (bc.kind[2] == ra2::wiring::kCtrlButton) ? texCtrlButton : texCtrlAnalog;
                                const float maxIw = cellW * 0.72f, maxIh = cellH * 0.56f;
                                if (icon.id) {
                                    const float sc = std::min(maxIw / std::max(1.f, static_cast<float>(icon.width)),
                                                              maxIh / std::max(1.f, static_cast<float>(icon.height)));
                                    const float iw = icon.width * sc, ih = icon.height * sc;
                                    DrawTexturePro(icon, {0, 0, static_cast<float>(icon.width), static_cast<float>(icon.height)},
                                                   {cr.x + (cellW - iw) * 0.5f, cr.y + 4.f + (maxIh - ih) * 0.5f, iw, ih},
                                                   {0, 0}, 0.f, WHITE);
                                }
                                const std::string cname = fitText(bc.name, static_cast<int>(cellW - 6.f), 11);
                                const int nw = MeasureText(cname.c_str(), 11);
                                DrawText(cname.c_str(), static_cast<int>(cr.x + (cellW - nw) * 0.5f),
                                         static_cast<int>(cr.y + cellH * 0.63f), 11, Color{18, 18, 22, 255});

                                std::string kStr;
                                if (bc.kind[2] == ra2::wiring::kCtrlAnalog) {
                                    const char* k0 = bc.keys.size() > 0 ? diKeyName(bc.keys[0]) : "";
                                    const char* k1 = bc.keys.size() > 1 ? diKeyName(bc.keys[1]) : "";
                                    if (k0[0] && k1[0]) kStr = std::string(k0) + " - " + k1;
                                    else if (k0[0]) kStr = k0;
                                    else if (k1[0]) kStr = k1;
                                } else if (!bc.keys.empty() && bc.keys[0] > 0) {
                                    kStr = diKeyName(bc.keys[0]);
                                }
                                const float barY = cr.y + cellH - 18.f;
                                const auto sigIt = ws.wirePreviewSignals.find(ra2::wiring::controlSignalKey(col, row));
                                const bool ctrlActive = (sigIt != ws.wirePreviewSignals.end() && std::fabs(sigIt->second) > 0.1f);
                                DrawRectangleRec({cr.x + 2.f, barY, cellW - 4.f, 16.f}, Color{24, 24, 24, 245});
                                if (ctrlActive) {
                                    DrawCircle(static_cast<int>(cr.x + cr.width - 10.f), static_cast<int>(cr.y + 10.f), 4.5f,
                                               Color{85, 245, 120, 255});
                                    DrawCircleLines(static_cast<int>(cr.x + cr.width - 10.f), static_cast<int>(cr.y + 10.f), 4.5f,
                                                    Color{20, 60, 28, 255});
                                }
                                if (!kStr.empty()) {
                                    const std::string kfit = fitText(kStr, static_cast<int>(cellW - 8.f), 10);
                                    const int kw = MeasureText(kfit.c_str(), 10);
                                    DrawText(kfit.c_str(), static_cast<int>(cr.x + (cellW - kw) * 0.5f),
                                             static_cast<int>(barY) + 3, 10,
                                             ctrlActive ? Color{110, 255, 130, 255} : Color{255, 118, 68, 255});
                                }
                                if (ci == ws.wireSelCtrl) {
                                    DrawRectangleLinesEx(cr, 2.f, Color{140, 120, 245, 255});
                                }
                                // Click unselected -> select; click selected -> edit; drag -> move to empty cell.
                                if (!gUiInputBlocked && !ws.wireDragging && hovCol == col && hovRow == row &&
                                    IsMouseButtonPressed(MOUSE_BUTTON_LEFT)) {
                                    ws.wireDragging = true;
                                    ws.wireDragCtrlType = bc.kind[2];
                                    ws.wireDragFromIdx = ci;
                                    ws.wireDragStartPos = mouse;
                                }
                            }
                            if (ws.wireDragging && hovCol == col && hovRow == row) {
                                const bool occupied = (ci >= 0 && ci != ws.wireDragFromIdx);
                                DrawRectangleLinesEx(cr, 2.f, occupied ? Color{245, 80, 80, 255} : Color{140, 120, 245, 255});
                            }
                        }
                    }

                    // Drag release handling (palette drop, move between cells, or click to select/edit).
                    if (ws.wireDragging) {
                        const bool moved = (std::hypot(mouse.x - ws.wireDragStartPos.x, mouse.y - ws.wireDragStartPos.y) > 6.f);
                        if (!IsMouseButtonDown(MOUSE_BUTTON_LEFT)) {
                            if (ws.wireDragFromIdx < 0) {
                                if (hovCol >= 0 && hovRow >= 0 && ra2::wiring::findControlAtCell(ws.loadedBot, hovCol, hovRow) < 0) {
                                    ws.wireCtrlModalOpen = true;
                                    ws.wireCtrlModalIsNew = true;
                                    ws.wireCtrlModalIdx = -1;
                                    ws.wireCtrlModalCol = hovCol;
                                    ws.wireCtrlModalRow = hovRow;
                                    ws.wireCtrlModalType = ws.wireDragCtrlType;
                                    ws.wireCtrlModalName = ra2::wiring::defaultControlName(ws.wireDragCtrlType);
                                    ws.wireCtrlModalKey0 = 0;
                                    ws.wireCtrlModalKey1 = 0;
                                    ws.wireCtrlCaptureSlot = -1;
                                    activeTextInputId = 71;
                                    playUiClick();
                                }
                            } else if (ws.wireDragFromIdx >= 0 && ws.wireDragFromIdx < static_cast<int>(ws.loadedBot.controls.size())) {
                                if (moved && hovCol >= 0 && hovRow >= 0 &&
                                    ra2::wiring::findControlAtCell(ws.loadedBot, hovCol, hovRow) < 0) {
                                    const int oldCol = ws.loadedBot.controls[static_cast<size_t>(ws.wireDragFromIdx)].kind[0];
                                    const int oldRow = ws.loadedBot.controls[static_cast<size_t>(ws.wireDragFromIdx)].kind[1];
                                    if (ra2::wiring::moveControlToCell(ws.loadedBot, ws.wireDragFromIdx, hovCol, hovRow)) {
                                        const int oldKey = ra2::wiring::controlSignalKey(oldCol, oldRow);
                                        const int newKey = ra2::wiring::controlSignalKey(hovCol, hovRow);
                                        if (auto sit = ws.wirePreviewSwitch.find(oldKey); sit != ws.wirePreviewSwitch.end()) {
                                            const bool v = sit->second;
                                            ws.wirePreviewSwitch.erase(sit);
                                            ws.wirePreviewSwitch[newKey] = v;
                                        }
                                        ws.wireSelCtrl = ws.wireDragFromIdx;
                                        ra2::saveBotWiringFile(ws.botPath, ws.loadedBot);
                                        playUiClick();
                                    }
                                } else if (!moved) {
                                    if (ws.wireSelCtrl == ws.wireDragFromIdx) {
                                        const BotControl& c = ws.loadedBot.controls[static_cast<size_t>(ws.wireDragFromIdx)];
                                        ws.wireCtrlModalOpen = true;
                                        ws.wireCtrlModalIsNew = false;
                                        ws.wireCtrlModalIdx = ws.wireDragFromIdx;
                                        ws.wireCtrlModalCol = c.kind[0];
                                        ws.wireCtrlModalRow = c.kind[1];
                                        ws.wireCtrlModalType = c.kind[2];
                                        ws.wireCtrlModalName = c.name;
                                        ws.wireCtrlModalKey0 = c.keys.size() > 0 ? c.keys[0] : 0;
                                        ws.wireCtrlModalKey1 = c.keys.size() > 1 ? c.keys[1] : 0;
                                        ws.wireCtrlCaptureSlot = -1;
                                        activeTextInputId = 71;
                                        playUiClick();
                                    } else {
                                        ws.wireSelCtrl = ws.wireDragFromIdx;
                                        playUiClick();
                                    }
                                }
                            }
                            ws.wireDragging = false;
                            ws.wireDragFromIdx = -1;
                        }
                    }

                    // Bottom-left Auto-Wire, bottom-right Edit Control & Delete Control buttons.
                    const bool canEditCtrl = (ws.wireSelCtrl >= 0 && ws.wireSelCtrl < static_cast<int>(ws.loadedBot.controls.size()));
                    const float abY = vpRect.y + vpRect.height - 28.f;
                    if (uiRa2Button({wpX, abY, 96.f, 24.f}, "Auto-Wire", false, true, 13)) {
                        if (ws.loadedBot.controls.empty() && ws.loadedBot.links.empty()) {
                            stopWorkshopWiringAudio();
                            ws.wirePreviewSwitch.clear();
                            ws.wirePreviewSignals.clear();
                            ws.wirePreviewPose.reset();
                            ws.wireDragging = false;
                            ws.wireDragFromIdx = -1;
                            ws.wireCtrlModalOpen = false;
                            ws.wireConnModalOpen = false;
                            ws.loadedBot.orientation = ws.orientation;
                            const auto res = ra2::wiring::autoWireBot(ws.loadedBot, ws.assembled, catalog);
                            ws.wireSelCtrl = ws.loadedBot.controls.empty() ? -1 : 0;
                            if (res.controlsCreated == 0) {
                                showCompAlert("No wireable components found on this robot.");
                            } else if (!ra2::saveBotWiringFile(ws.botPath, ws.loadedBot)) {
                                showCompAlert("Failed to save auto-wired controls.");
                            } else {
                                playWorkshopSfx("sounds\\point_plotted.wav");
                            }
                        } else {
                            ws.confirmAutoWireModal = true;
                            playUiClick();
                        }
                    }
                    if (uiRa2Button({wpX + wpW - 216.f, abY, 102.f, 24.f}, "Edit Control", false, canEditCtrl, 13)) {
                        const BotControl& c = ws.loadedBot.controls[static_cast<size_t>(ws.wireSelCtrl)];
                        ws.wireCtrlModalOpen = true;
                        ws.wireCtrlModalIsNew = false;
                        ws.wireCtrlModalIdx = ws.wireSelCtrl;
                        ws.wireCtrlModalCol = c.kind[0];
                        ws.wireCtrlModalRow = c.kind[1];
                        ws.wireCtrlModalType = c.kind[2];
                        ws.wireCtrlModalName = c.name;
                        ws.wireCtrlModalKey0 = c.keys.size() > 0 ? c.keys[0] : 0;
                        ws.wireCtrlModalKey1 = c.keys.size() > 1 ? c.keys[1] : 0;
                        ws.wireCtrlCaptureSlot = -1;
                        activeTextInputId = 71;
                    }
                    const bool delCtrlKey = !gUiInputBlocked && canEditCtrl && IsKeyPressed(KEY_DELETE);
                    if (uiRa2Button({wpX + wpW - 108.f, abY, 108.f, 24.f}, "Delete Control", false, canEditCtrl, 13) || delCtrlKey) {
                        const int delKey = ra2::wiring::controlSignalKey(
                            ws.loadedBot.controls[static_cast<size_t>(ws.wireSelCtrl)].kind[0],
                            ws.loadedBot.controls[static_cast<size_t>(ws.wireSelCtrl)].kind[1]);
                        ws.wirePreviewSwitch.erase(delKey);
                        ra2::wiring::removeControl(ws.loadedBot, ws.wireSelCtrl);
                        if (ws.loadedBot.controls.empty()) ws.wireSelCtrl = -1;
                        else if (ws.wireSelCtrl >= static_cast<int>(ws.loadedBot.controls.size()))
                            ws.wireSelCtrl = static_cast<int>(ws.loadedBot.controls.size()) - 1;
                        playWorkshopSfx("sounds\\cmp_removal.wav");
                        if (!ra2::saveBotWiringFile(ws.botPath, ws.loadedBot)) {
                            showCompAlert("Failed to save wiring changes.");
                        }
                    }

                    // Floating drag ghost under cursor.
                    if (ws.wireDragging && (ws.wireDragFromIdx < 0 ||
                        std::hypot(mouse.x - ws.wireDragStartPos.x, mouse.y - ws.wireDragStartPos.y) > 6.f)) {
                        const Texture2D& gTex = (ws.wireDragCtrlType == ra2::wiring::kCtrlSwitch) ? texCtrlSwitch
                                              : (ws.wireDragCtrlType == ra2::wiring::kCtrlButton) ? texCtrlButton : texCtrlAnalog;
                        if (gTex.id) {
                            DrawTexturePro(gTex, {0, 0, static_cast<float>(gTex.width), static_cast<float>(gTex.height)},
                                           {mouse.x - 30.f, mouse.y - 20.f, 60.f, 40.f}, {0, 0}, 0.f, Color{255, 255, 255, 220});
                        }
                    }

                    const char* wireTip = ws.loadedBot.controls.empty()
                        ? "Drag a Switch, Button, or Analog control onto the grid, then click a motor to wire it."
                        : "Click a motor on your robot to wire it to the selected control, or click the selected control again to edit it.";
                    const int wtw = MeasureText(wireTip, 15);
                    const float wtipX = (sw - wtw - 28.f) * 0.5f;
                    const float wtipY = vpRect.y + vpRect.height + 10.f;
                    if (texTipIcon.id) DrawTexture(texTipIcon, static_cast<int>(wtipX), static_cast<int>(wtipY), WHITE);
                    else DrawText("[tip]", static_cast<int>(wtipX), static_cast<int>(wtipY), 13, SKYBLUE);
                    drawTextOutlined(wireTip, static_cast<int>(wtipX + 26.f), static_cast<int>(wtipY + 1.f), 15, Color{145, 155, 255, 255});
                } else if (ws.tab == WorkshopState::Tab::PaintShop) {
                    const float psX = vpRect.x + vpRect.width + 28.f;
                    const float psW = std::max(360.f, sw - psX - 28.f);
                    const float psY = vpY;

                    drawTextOutlined("Chassis Appearance", static_cast<int>(psX), static_cast<int>(psY + 2.f), 18, WHITE);
                    drawTextOutlined("Select an effect from the dropdown menu, and apply it to your chassis to customize its appearance.",
                                     static_cast<int>(psX), static_cast<int>(psY + 24.f), 12, Color{225, 228, 234, 255});

                    // Effect dropdown bar.
                    const Rectangle effBar{psX, psY + 46.f, psW, 24.f};
                    DrawRectangleRec(effBar, Color{32, 34, 38, 235});
                    DrawRectangleLinesEx(effBar, 1.f, Color{20, 22, 26, 255});
                    drawTextOutlined("Effect:", static_cast<int>(effBar.x + 8.f), static_cast<int>(effBar.y + 5.f), 13, WHITE);
                    static constexpr const char* kEffectNames[5] = {
                        "Color Fill", "Texture Fill", "Surface Layers", "Edge Lines", "Decals"
                    };
                    const Rectangle ddBtn{effBar.x + 62.f, effBar.y + 2.f, 180.f, 20.f};
                    const bool ddHov = !gUiInputBlocked && CheckCollisionPointRec(mouse, ddBtn);
                    DrawRectangleRec(ddBtn, Color{18, 20, 24, 250});
                    DrawRectangleLinesEx(ddBtn, 1.f, ddHov ? Color{190, 175, 255, 255} : Color{135, 140, 150, 220});
                    DrawText(kEffectNames[static_cast<int>(ws.paintEffect)],
                             static_cast<int>(ddBtn.x + 8.f), static_cast<int>(ddBtn.y + 4.f), 12, Color{125, 235, 130, 255});
                    if (texDownArrow.id) {
                        DrawTexture(texDownArrow, static_cast<int>(ddBtn.x + ddBtn.width - 18.f), static_cast<int>(ddBtn.y + 2.f), WHITE);
                    } else {
                        DrawText("v", static_cast<int>(ddBtn.x + ddBtn.width - 14.f), static_cast<int>(ddBtn.y + 3.f), 12, LIGHTGRAY);
                    }
                    if (ddHov && IsMouseButtonPressed(MOUSE_BUTTON_LEFT)) {
                        playUiClick();
                        ws.paintEffectDropOpen = !ws.paintEffectDropOpen;
                    }

                    // Framed effect settings card.
                    const Rectangle card{psX, effBar.y + effBar.height + 10.f, psW, std::max(260.f, vpRect.height - 130.f)};
                    DrawRectangleRec(card, Color{140, 142, 146, 175});
                    DrawRectangleLinesEx(card, 1.f, Color{34, 36, 40, 240});
                    DrawLine(static_cast<int>(card.x + 12.f), static_cast<int>(card.y + card.height - 64.f),
                             static_cast<int>(card.x + card.width - 12.f), static_cast<int>(card.y + card.height - 64.f),
                             Color{78, 80, 86, 220});

                    const bool cardBlocked = gUiInputBlocked || ws.paintEffectDropOpen;
                    const float footY = card.y + card.height - 54.f;
                    const float entireW = 144.f;
                    const Rectangle entireBtn{card.x + card.width - entireW - 18.f, footY + 12.f, entireW, 24.f};

                    auto drawPaintList = [&](Rectangle lr, int count, int& selIdx, float& scroll, auto getLabel) {
                        DrawRectangleRec(lr, Color{84, 86, 90, 220});
                        DrawRectangleLinesEx(lr, 1.f, Color{42, 44, 48, 235});
                        const float rowH = 19.f;
                        const float contentH = static_cast<float>(count) * rowH;
                        const float maxScroll = std::max(0.f, contentH - lr.height + 4.f);
                        if (!cardBlocked && CheckCollisionPointRec(mouse, lr) && std::fabs(wheel) > 1e-4f) {
                            scroll = std::clamp(scroll - wheel * rowH * 2.5f, 0.f, maxScroll);
                        }
                        scroll = std::clamp(scroll, 0.f, maxScroll);
                        const bool hasBar = (maxScroll > 1.f);
                        const float listInnerW = lr.width - (hasBar ? 14.f : 4.f);
                        BeginScissorMode(static_cast<int>(lr.x) + 1, static_cast<int>(lr.y) + 1,
                                         std::max(1, static_cast<int>(lr.width) - 2), std::max(1, static_cast<int>(lr.height) - 2));
                        if (count == 0) {
                            DrawText("No items found", static_cast<int>(lr.x + 10.f), static_cast<int>(lr.y + 10.f), 12, LIGHTGRAY);
                        } else {
                            for (int i = 0; i < count; ++i) {
                                const float ry = lr.y + 2.f + i * rowH - scroll;
                                if (ry + rowH < lr.y || ry > lr.y + lr.height) continue;
                                const Rectangle rr{lr.x + 2.f, ry, listInnerW, rowH};
                                const bool sel = (i == selIdx);
                                const bool hov = !cardBlocked && CheckCollisionPointRec(mouse, lr) && CheckCollisionPointRec(mouse, rr);
                                if (sel || hov) {
                                    DrawRectangleRec(rr, sel ? Color{102, 92, 182, 240} : Color{118, 120, 126, 200});
                                }
                                DrawText(fitText(getLabel(i), static_cast<int>(rr.width - 10.f), 12).c_str(),
                                         static_cast<int>(rr.x + 6.f), static_cast<int>(rr.y + 3.f), 12, WHITE);
                                if (hov && IsMouseButtonPressed(MOUSE_BUTTON_LEFT)) {
                                    selIdx = i;
                                    playUiClick();
                                }
                            }
                        }
                        EndScissorMode();
                        if (hasBar) {
                            const float bx = lr.x + lr.width - 11.f;
                            DrawRectangleRec({bx, lr.y + 2.f, 9.f, lr.height - 4.f}, Color{46, 48, 52, 220});
                            const float th = std::max(18.f, (lr.height - 4.f) * (lr.height / contentH));
                            const float ty = lr.y + 2.f + (lr.height - 4.f - th) * (scroll / maxScroll);
                            DrawRectangleRec({bx + 1.f, ty, 7.f, th}, Color{165, 168, 178, 240});
                        }
                    };

                    auto drawPreviewBox = [&](Rectangle pr, Texture2D tex, const char* label, bool overTrans,
                                              float contentScale = 1.f, float contentRotDeg = 0.f) {
                        DrawRectangleRec(pr, overTrans ? Color{96, 98, 102, 255} : Color{40, 42, 46, 255});
                        if (overTrans && texTransPattern.id) {
                            // Stock surfacelayer.gib uses _Tiling false (UV 0..1) so trans_pattern.bmp renders as a single 2x2 quad;
                            // soften alpha over mid-grey so subtle semi-transparent surface layers stay easy to read.
                            DrawTexturePro(texTransPattern,
                                           {0.f, 0.f, static_cast<float>(texTransPattern.width), static_cast<float>(texTransPattern.height)},
                                           pr, {0, 0}, 0.f, Color{255, 255, 255, 115});
                        }
                        if (tex.id) {
                            const float sc = std::max(0.05f, contentScale);
                            const float dw = pr.width * sc;
                            const float dh = pr.height * sc;
                            BeginScissorMode(static_cast<int>(pr.x), static_cast<int>(pr.y),
                                             std::max(1, static_cast<int>(pr.width)), std::max(1, static_cast<int>(pr.height)));
                            DrawTexturePro(tex, {0, 0, static_cast<float>(tex.width), static_cast<float>(tex.height)},
                                           {pr.x + pr.width * 0.5f, pr.y + pr.height * 0.5f, dw, dh},
                                           {dw * 0.5f, dh * 0.5f}, contentRotDeg, WHITE);
                            EndScissorMode();
                        }
                        DrawRectangleLinesEx(pr, 1.f, Color{34, 36, 40, 240});
                        const int lw = MeasureText(label, 12);
                        drawTextOutlined(label, static_cast<int>(pr.x + (pr.width - lw) * 0.5f),
                                         static_cast<int>(pr.y + pr.height + 6.f), 12, WHITE);
                    };

                    if (ws.paintEffect == ra2::paint::PaintEffect::ColorFill) {
                        const auto selRgb = ra2::paint::sampleColorPicker(
                            colorPickerCpu.empty() ? nullptr : &colorPickerCpu,
                            ws.paintHueU, ws.paintSatV, ws.paintLum);
                        const Rectangle swRect{card.x + 56.f, card.y + 78.f, 64.f, 64.f};
                        DrawRectangleRec(swRect, Color{selRgb.r, selRgb.g, selRgb.b, 255});
                        DrawRectangleLinesEx(swRect, 1.f, Color{24, 26, 30, 255});
                        drawTextOutlined("Selected Color", static_cast<int>(swRect.x - 10.f),
                                         static_cast<int>(swRect.y + swRect.height + 6.f), 12, WHITE);

                        const float pickSize = std::clamp(card.width - 210.f, 180.f, 256.f);
                        const float pickH = std::min(pickSize * 0.78f, card.height - 134.f);
                        const Rectangle pickRect{card.x + card.width - pickSize - 26.f, card.y + 20.f, pickSize, pickH};
                        if (texColorPicker.id) {
                            DrawTexturePro(texColorPicker,
                                           {0, 0, static_cast<float>(texColorPicker.width), static_cast<float>(texColorPicker.height)},
                                           pickRect, {0, 0}, 0.f, WHITE);
                        } else {
                            DrawRectangleGradientH(static_cast<int>(pickRect.x), static_cast<int>(pickRect.y),
                                                   static_cast<int>(pickRect.width), static_cast<int>(pickRect.height), RED, BLUE);
                        }
                        DrawRectangleLinesEx(pickRect, 1.f, Color{28, 30, 34, 245});
                        if (!cardBlocked && IsMouseButtonPressed(MOUSE_BUTTON_LEFT) && CheckCollisionPointRec(mouse, pickRect)) {
                            ws.paintDraggingColor = true;
                        }
                        if (ws.paintDraggingColor && !IsMouseButtonDown(MOUSE_BUTTON_LEFT)) ws.paintDraggingColor = false;
                        if (ws.paintDraggingColor) {
                            ws.paintHueU = std::clamp((mouse.x - pickRect.x) / pickRect.width, 0.f, 1.f);
                            ws.paintSatV = std::clamp((mouse.y - pickRect.y) / pickRect.height, 0.f, 1.f);
                        }
                        const float tx = pickRect.x + ws.paintHueU * pickRect.width;
                        const float ty = pickRect.y + ws.paintSatV * pickRect.height;
                        if (texColorTarget.id) {
                            DrawTexture(texColorTarget, static_cast<int>(tx - texColorTarget.width * 0.5f),
                                        static_cast<int>(ty - texColorTarget.height * 0.5f), WHITE);
                        } else {
                            DrawCircleLines(static_cast<int>(tx), static_cast<int>(ty), 5.f, BLACK);
                            DrawCircleLines(static_cast<int>(tx), static_cast<int>(ty), 4.f, WHITE);
                        }

                        // Shade / Tint luminance bar.
                        const Rectangle lumRect{pickRect.x, pickRect.y + pickRect.height + 16.f, pickRect.width, 12.f};
                        const Rectangle lumHit{lumRect.x - 4.f, lumRect.y - 6.f, lumRect.width + 8.f, 24.f};
                        if (texColorLum.id) {
                            DrawTexturePro(texColorLum,
                                           {0, 0, static_cast<float>(texColorLum.width), static_cast<float>(texColorLum.height)},
                                           lumRect, {0, 0}, 0.f, WHITE);
                        } else {
                            DrawRectangleGradientH(static_cast<int>(lumRect.x), static_cast<int>(lumRect.y),
                                                   static_cast<int>(lumRect.width), static_cast<int>(lumRect.height), BLACK, WHITE);
                        }
                        DrawRectangleLinesEx(lumRect, 1.f, Color{30, 32, 36, 230});
                        if (!cardBlocked && IsMouseButtonPressed(MOUSE_BUTTON_LEFT) && CheckCollisionPointRec(mouse, lumHit)) {
                            ws.paintDraggingLum = true;
                        }
                        if (ws.paintDraggingLum && !IsMouseButtonDown(MOUSE_BUTTON_LEFT)) ws.paintDraggingLum = false;
                        if (ws.paintDraggingLum) {
                            ws.paintLum = std::clamp((mouse.x - lumRect.x) / lumRect.width, 0.f, 1.f);
                        }
                        const float lkx = lumRect.x + ws.paintLum * lumRect.width;
                        if (texSliderMini.id) {
                            DrawTexturePro(texSliderMini,
                                           {0, 0, static_cast<float>(texSliderMini.width), static_cast<float>(texSliderMini.height)},
                                           {lkx - 6.f, lumRect.y - 6.f, 12.f, 24.f}, {0, 0}, 0.f, WHITE);
                        } else {
                            DrawRectangleRec({lkx - 4.f, lumRect.y - 5.f, 8.f, 22.f}, Color{190, 194, 202, 255});
                            DrawRectangleLinesEx({lkx - 4.f, lumRect.y - 5.f, 8.f, 22.f}, 1.f, BLACK);
                        }
                        DrawText("Shade", static_cast<int>(lumRect.x), static_cast<int>(lumRect.y + 18.f), 11, WHITE);
                        DrawText("Tint", static_cast<int>(lumRect.x + lumRect.width - 24.f), static_cast<int>(lumRect.y + 18.f), 11, WHITE);

                        DrawText("Click a panel on your chassis to paint it with this color.",
                                 static_cast<int>(card.x + 14.f), static_cast<int>(footY + 6.f), 12, Color{24, 26, 30, 255});
                        if (!cardBlocked && uiRa2Button(entireBtn, "Paint Entire Chassis", false, ws.hasGeometry, 12)) {
                            pushPaintUndo();
                            ra2::paint::applyColorFillAll(ws.paintCanvas, ws.paintPanels, selRgb);
                            commitPaintCanvasToBot();
                        }
                    } else if (ws.paintEffect == ra2::paint::PaintEffect::TextureFill ||
                               ws.paintEffect == ra2::paint::PaintEffect::SurfaceLayers ||
                               ws.paintEffect == ra2::paint::PaintEffect::EdgeLines ||
                               ws.paintEffect == ra2::paint::PaintEffect::Decals) {
                        const Rectangle listRect{card.x + 18.f, card.y + 22.f, std::max(170.f, card.width - 178.f), std::max(140.f, card.height - 108.f)};
                        const Rectangle pvRect{listRect.x + listRect.width + 24.f, listRect.y + 6.f, 112.f, 112.f};
                        if (ws.paintEffect == ra2::paint::PaintEffect::TextureFill) {
                            const int prev = ws.paintTexSel;
                            drawPaintList(listRect, static_cast<int>(paintLib.textureFills.size()), ws.paintTexSel, ws.paintListScroll,
                                          [&](int i) { return paintLib.textureFills[i].name; });
                            if (ws.paintTexSel != prev && ws.paintTexSel >= 0 && ws.paintTexSel < static_cast<int>(paintLib.textureFills.size()))
                                loadPaintSelTexture(paintLib.textureFills[ws.paintTexSel].fullPath);
                            drawPreviewBox(pvRect, ws.paintSelTex, "Selected Texture", false);
                            DrawText("Click a panel on your chassis to paint it with this texture.",
                                     static_cast<int>(card.x + 14.f), static_cast<int>(footY + 6.f), 12, Color{24, 26, 30, 255});
                            if (!cardBlocked && uiRa2Button(entireBtn, "Paint Entire Chassis", false, ws.hasGeometry && !ws.paintSelCpu.empty(), 12)) {
                                pushPaintUndo();
                                ra2::paint::applyTextureFillAll(ws.paintCanvas, ws.paintPanels, ws.paintSelCpu);
                                commitPaintCanvasToBot();
                            }
                        } else if (ws.paintEffect == ra2::paint::PaintEffect::SurfaceLayers) {
                            const int prev = ws.paintSurfSel;
                            drawPaintList(listRect, static_cast<int>(paintLib.surfaceLayers.size()), ws.paintSurfSel, ws.paintListScroll,
                                          [&](int i) { return paintLib.surfaceLayers[i].name; });
                            if (ws.paintSurfSel != prev && ws.paintSurfSel >= 0 && ws.paintSurfSel < static_cast<int>(paintLib.surfaceLayers.size()))
                                loadPaintSelTexture(paintLib.surfaceLayers[ws.paintSurfSel].fullPath);
                            drawPreviewBox(pvRect, ws.paintSelTex, "Selected Texture", true);
                            DrawText("Click a panel on your chassis to add this texture layer.",
                                     static_cast<int>(card.x + 14.f), static_cast<int>(footY + 6.f), 12, Color{24, 26, 30, 255});
                            if (!cardBlocked && uiRa2Button(entireBtn, "Paint Entire Chassis", false, ws.hasGeometry && !ws.paintSelCpu.empty(), 12)) {
                                pushPaintUndo();
                                ra2::paint::applySurfaceLayerAll(ws.paintCanvas, ws.paintPanels, ws.paintSelCpu);
                                commitPaintCanvasToBot();
                            }
                        } else if (ws.paintEffect == ra2::paint::PaintEffect::EdgeLines) {
                            const int prev = ws.paintEdgeSel;
                            drawPaintList(listRect, static_cast<int>(paintLib.edgeStyles.size()), ws.paintEdgeSel, ws.paintListScroll,
                                          [&](int i) { return paintLib.edgeStyles[i].name; });
                            if (ws.paintEdgeSel != prev && ws.paintEdgeSel >= 0 && ws.paintEdgeSel < static_cast<int>(paintLib.edgeStyles.size())) {
                                loadPaintSelTexture(paintLib.edgeStyles[ws.paintEdgeSel].tgaPath);
                                loadPaintEdgePreview(paintLib.edgeStyles[ws.paintEdgeSel].previewPath);
                            }
                            drawPreviewBox(pvRect, ws.paintEdgePrevTex.id ? ws.paintEdgePrevTex : ws.paintSelTex, "Preview", false);
                            DrawText("Click a panel on your chassis to apply this edge style.",
                                     static_cast<int>(card.x + 14.f), static_cast<int>(footY + 6.f), 12, Color{24, 26, 30, 255});
                            if (!cardBlocked && uiRa2Button(entireBtn, "Edge Entire Chassis", false,
                                                            ws.hasGeometry && !ws.paintSelCpu.empty() && !paintLib.edgeStyles.empty(), 12)) {
                                pushPaintUndo();
                                ra2::paint::applyEdgeLineAll(ws.paintCanvas, ws.paintPanels,
                                                             paintLib.edgeStyles[ws.paintEdgeSel], ws.paintSelCpu);
                                commitPaintCanvasToBot();
                            }
                        } else {
                            const int prev = ws.paintDecalSel;
                            drawPaintList(listRect, static_cast<int>(paintLib.decals.size()), ws.paintDecalSel, ws.paintListScroll,
                                          [&](int i) { return paintLib.decals[i].name; });
                            if (ws.paintDecalSel != prev && ws.paintDecalSel >= 0 && ws.paintDecalSel < static_cast<int>(paintLib.decals.size()))
                                loadPaintSelTexture(paintLib.decals[ws.paintDecalSel].fullPath);
                            const float decalPrevScale = (0.25f + std::clamp(ws.paintDecalSize, 0.f, 1.f) * 1.25f) / 1.5f;
                            drawPreviewBox(pvRect, ws.paintSelTex, "Selected Decal", true, decalPrevScale, ws.paintDecalAngleDeg);
                            DrawText("Position the decal with your mouse and click to apply it. (Q/E or Shift+Wheel: rotate)",
                                     static_cast<int>(card.x + 14.f), static_cast<int>(footY + 4.f), 12, Color{24, 26, 30, 255});
                            DrawText("Size:", static_cast<int>(card.x + card.width - 148.f), static_cast<int>(footY + 18.f), 12, WHITE);
                            const Rectangle szRect{card.x + card.width - 148.f, footY + 34.f, 128.f, 6.f};
                            const Rectangle szHit{szRect.x - 4.f, szRect.y - 8.f, szRect.width + 8.f, 22.f};
                            DrawRectangleRec(szRect, Color{22, 24, 28, 255});
                            if (!cardBlocked && IsMouseButtonPressed(MOUSE_BUTTON_LEFT) && CheckCollisionPointRec(mouse, szHit)) {
                                ws.paintDraggingDecalSize = true;
                            }
                            if (ws.paintDraggingDecalSize && !IsMouseButtonDown(MOUSE_BUTTON_LEFT)) ws.paintDraggingDecalSize = false;
                            if (ws.paintDraggingDecalSize) {
                                ws.paintDecalSize = std::clamp((mouse.x - szRect.x) / szRect.width, 0.f, 1.f);
                            }
                            const float skx = szRect.x + ws.paintDecalSize * szRect.width;
                            if (texSliderMini.id) {
                                DrawTexturePro(texSliderMini,
                                               {0, 0, static_cast<float>(texSliderMini.width), static_cast<float>(texSliderMini.height)},
                                               {skx - 6.f, szRect.y - 9.f, 12.f, 24.f}, {0, 0}, 0.f, WHITE);
                            } else {
                                DrawRectangleRec({skx - 4.f, szRect.y - 7.f, 8.f, 20.f}, Color{190, 194, 202, 255});
                                DrawRectangleLinesEx({skx - 4.f, szRect.y - 7.f, 8.f, 20.f}, 1.f, BLACK);
                            }
                        }
                    }

                    // Bottom-right Undo button.
                    if (!cardBlocked && uiRa2Button({card.x + card.width - 68.f, card.y + card.height + 10.f, 62.f, 24.f},
                                                    "Undo", false, !ws.paintUndoStack.empty(), 13)) {
                        ws.paintCanvas = std::move(ws.paintUndoStack.back());
                        ws.paintUndoStack.pop_back();
                        commitPaintCanvasToBot();
                        showPaintStatus("Undid last paint action");
                    }

                    // Bottom tip / status bar.
                    const char* psTip = !ws.paintStatusMsg.empty()
                        ? ws.paintStatusMsg.c_str()
                        : ((ws.paintEffect == ra2::paint::PaintEffect::Decals)
                            ? TextFormat("Hover over the chassis to preview your decal (angle %.0f deg). Left-click to stamp.", ws.paintDecalAngleDeg)
                            : "Select an effect and click a chassis panel, or use the entire-chassis button.");
                    const int ptw = MeasureText(psTip, 15);
                    const float ptipX = (sw - ptw - 28.f) * 0.5f;
                    const float ptipY = vpRect.y + vpRect.height + 10.f;
                    if (texTipIcon.id) DrawTexture(texTipIcon, static_cast<int>(ptipX), static_cast<int>(ptipY), WHITE);
                    else DrawText("[tip]", static_cast<int>(ptipX), static_cast<int>(ptipY), 13, SKYBLUE);
                    drawTextOutlined(psTip, static_cast<int>(ptipX + 26.f), static_cast<int>(ptipY + 1.f), 15, Color{145, 155, 255, 255});

                    // Effect dropdown popup (drawn on top of card).
                    if (ws.paintEffectDropOpen) {
                        const float rowH = 22.f;
                        const Rectangle listR{ddBtn.x, ddBtn.y + ddBtn.height, ddBtn.width, rowH * 5.f};
                        DrawRectangleRec(listR, Color{20, 22, 26, 252});
                        DrawRectangleLinesEx(listR, 1.f, Color{190, 195, 205, 240});
                        bool picked = false;
                        for (int ei = 0; ei < 5; ++ei) {
                            const Rectangle row{listR.x, listR.y + ei * rowH, listR.width, rowH};
                            const bool sel = (static_cast<int>(ws.paintEffect) == ei);
                            const bool hov = CheckCollisionPointRec(mouse, row);
                            if (sel || hov) DrawRectangleRec(row, sel ? Color{92, 82, 168, 245} : Color{58, 62, 76, 245});
                            DrawText(kEffectNames[ei], static_cast<int>(row.x + 8.f), static_cast<int>(row.y + 4.f), 12,
                                     sel ? Color{125, 235, 130, 255} : WHITE);
                            if (hov && IsMouseButtonPressed(MOUSE_BUTTON_LEFT)) {
                                playUiClick();
                                ws.paintEffect = static_cast<ra2::paint::PaintEffect>(ei);
                                ws.paintListScroll = 0.f;
                                ws.paintEffectDropOpen = false;
                                ws.paintHoverPanel = -1;
                                if (ws.paintPreviewActive) {
                                    uploadPaintCanvasToGpu(ws.paintCanvas);
                                    ws.paintPreviewActive = false;
                                }
                                picked = true;
                            }
                        }
                        if (!picked && IsMouseButtonPressed(MOUSE_BUTTON_LEFT) &&
                            !CheckCollisionPointRec(mouse, ddBtn) && !CheckCollisionPointRec(mouse, listR)) {
                            ws.paintEffectDropOpen = false;
                        }
                    }
                } else {
                    const float panelW = std::max(300.f, sw - rx - 32.f);
                    auto drawIconBtn = [&](Rectangle r, Texture2D texN, Texture2D texS, const char* fallbackLbl, bool enabled) -> bool {
                        const bool hov = !gUiInputBlocked && enabled && CheckCollisionPointRec(mouse, r);
                        if (texN.id) {
                            const Texture2D tex = (hov && texS.id) ? texS : texN;
                            DrawTexturePro(tex, {0, 0, static_cast<float>(tex.width), static_cast<float>(tex.height)},
                                           r, {0, 0}, 0.f, enabled ? WHITE : Color{175, 175, 180, 125});
                            if (hov && IsMouseButtonPressed(MOUSE_BUTTON_LEFT)) {
                                playUiClick();
                                return true;
                            }
                            return false;
                        }
                        return uiRa2Button(r, fallbackLbl, false, enabled, 14);
                    };
                    if (ws.chassisSub == WorkshopState::ChassisSub::Main) {
                        drawTextOutlined("Chassis", static_cast<int>(rx), static_cast<int>(vpY + 14.f), 22, WHITE);
                        drawWrappedText("The chassis is a very important part of your robot. It defines the overall shape of your bot, protects your interior components, and looks pretty cool, too.",
                                        {rx, vpY + 44.f, panelW, 56.f}, 14, Color{230, 232, 236, 255});

                        const float btnW = 148.f, btnH = 31.f;
                        if (drawIconBtn({rx, vpY + 114.f, btnW, btnH}, texChStructure, texChStructureS, "Structure Design", true)) {
                            if (ws.loadedBot.components.size() > 1) {
                                ws.confirmClearCompsModal = true;
                            } else {
                                openStructureDesign();
                            }
                        }
                        drawTextOutlined(ws.hasGeometry ? "Edit chassis shape" : "Build a new chassis shape",
                                         static_cast<int>(rx + 8.f), static_cast<int>(vpY + 150.f), 13, Color{225, 228, 232, 255});

                        DrawLine(static_cast<int>(rx), static_cast<int>(vpY + 178.f),
                                 static_cast<int>(rx + panelW), static_cast<int>(vpY + 178.f), Color{195, 198, 204, 210});

                        if (drawIconBtn({rx, vpY + 194.f, btnW, btnH}, texChArmor, texChArmorS, "Armor", ws.hasGeometry)) {
                            ws.armorScroll = 0.f;
                            ws.chassisSub = WorkshopState::ChassisSub::Armor;
                        }
                        drawTextOutlined("Select a construction material",
                                         static_cast<int>(rx + 8.f), static_cast<int>(vpY + 228.f), 13,
                                         ws.hasGeometry ? Color{225, 228, 232, 255} : Color{210, 212, 216, 220});
                    } else {
                        drawTextOutlined("Chassis Armor", static_cast<int>(rx), static_cast<int>(vpY + 10.f), 20, WHITE);
                        const int estHp = static_cast<int>(std::floor(ws.armorStrength * ws.chassisSurfaceArea));
                        const float listW = panelW;
                        const Rectangle sumBar{rx, vpY + 38.f, listW, 26.f};
                        DrawRectangleRec(sumBar, Color{34, 36, 40, 215});
                        DrawRectangleLinesEx(sumBar, 1.f, Color{90, 94, 102, 220});
                        DrawText(TextFormat("Weight: %.1f kg   Chassis HP: %d", ws.weightKg, estHp),
                                 static_cast<int>(sumBar.x + 10.f), static_cast<int>(sumBar.y + 6.f), 14, SKYBLUE);

                        const float listY = vpY + 72.f;
                        const float bottomReserve = 88.f;
                        const float maxListH = std::max(140.f, vpH - 72.f - bottomReserve);
                        const float cardH = 68.f, cardPitch = 76.f;
                        const float totalListH = armorDefs.empty() ? 0.f
                                               : (static_cast<float>(armorDefs.size()) * cardPitch - (cardPitch - cardH));
                        const bool needScroll = (totalListH > maxListH + 1.f);
                        const float listH = needScroll ? maxListH : totalListH;
                        const Rectangle listRect{rx, listY, listW, listH};
                        const float maxScroll = std::max(0.f, totalListH - listH);

                        static bool sArmorScrollDrag = false;
                        static float sArmorScrollDragOffY = 0.f;
                        if (!needScroll || !IsMouseButtonDown(MOUSE_BUTTON_LEFT)) sArmorScrollDrag = false;
                        if (!gUiInputBlocked && needScroll && CheckCollisionPointRec(mouse, listRect)) {
                            const float mw = GetMouseWheelMove();
                            if (std::fabs(mw) > 1e-4f) ws.armorScroll -= mw * 56.f;
                        }
                        if (needScroll && maxScroll > 0.f) {
                            const Rectangle sbTrack{listRect.x + listRect.width - 10.f, listRect.y, 8.f, listRect.height};
                            const float thumbH = std::max(26.f, sbTrack.height * (listH / totalListH));
                            const float thumbSpan = std::max(1.f, sbTrack.height - thumbH);
                            const float thumbY = sbTrack.y + thumbSpan * std::clamp(ws.armorScroll / maxScroll, 0.f, 1.f);
                            const Rectangle sbThumb{sbTrack.x, thumbY, sbTrack.width, thumbH};
                            if (!gUiInputBlocked && IsMouseButtonPressed(MOUSE_BUTTON_LEFT)) {
                                if (CheckCollisionPointRec(mouse, sbThumb)) {
                                    sArmorScrollDrag = true;
                                    sArmorScrollDragOffY = mouse.y - thumbY;
                                } else if (CheckCollisionPointRec(mouse, sbTrack)) {
                                    const float frac = std::clamp((mouse.y - sbTrack.y - thumbH * 0.5f) / thumbSpan, 0.f, 1.f);
                                    ws.armorScroll = frac * maxScroll;
                                }
                            }
                            if (sArmorScrollDrag && IsMouseButtonDown(MOUSE_BUTTON_LEFT)) {
                                const float frac = std::clamp((mouse.y - sArmorScrollDragOffY - sbTrack.y) / thumbSpan, 0.f, 1.f);
                                ws.armorScroll = frac * maxScroll;
                            }
                        }
                        ws.armorScroll = std::clamp(ws.armorScroll, 0.f, maxScroll);

                        BeginScissorMode(static_cast<int>(listRect.x), static_cast<int>(listRect.y),
                                         static_cast<int>(listRect.width), static_cast<int>(listRect.height));
                        for (size_t ai = 0; ai < armorDefs.size(); ++ai) {
                            const auto& ac = armorDefs[ai];
                            const float cy = listY + static_cast<float>(ai) * cardPitch - ws.armorScroll;
                            if (cy + cardH < listY || cy > listY + listH) continue;
                            const Rectangle card{rx, cy, listW - (needScroll ? 14.f : 0.f), cardH};
                            const bool sel = (ws.armorId == ac.id &&
                                              std::fabs(ws.armorWeight - ac.weight) < 0.05f &&
                                              std::fabs(ws.armorStrength - ac.strength) < 1.f);
                            const bool hov = !gUiInputBlocked && !sArmorScrollDrag &&
                                             CheckCollisionPointRec(mouse, listRect) &&
                                             CheckCollisionPointRec(mouse, card);
                            DrawRectangleRec(card, sel ? Color{44, 48, 86, 240} : (hov ? Color{50, 54, 62, 230} : Color{28, 30, 36, 220}));
                            DrawRectangleLinesEx(card, sel ? 2.f : 1.f, sel ? Color{155, 145, 255, 255} : Color{110, 114, 122, 220});
                            const Texture2D iconTex = (ai < armorDefIcons.size() && armorDefIcons[ai].id)
                                                          ? armorDefIcons[ai]
                                                          : texArmorImg[std::clamp(ac.id, 0, 3)];
                            if (iconTex.id) {
                                DrawTexturePro(iconTex,
                                               {0, 0, static_cast<float>(iconTex.width), static_cast<float>(iconTex.height)},
                                               {card.x + 8.f, card.y + 8.f, 52.f, 52.f}, {0, 0}, 0.f, WHITE);
                            }
                            const bool fracWt = std::fabs(ac.weight - std::round(ac.weight)) > 0.05f;
                            const char* statTxt = fracWt
                                ? TextFormat("%.1f kg/m2  |  %.0f str", ac.weight, ac.strength)
                                : TextFormat("%.0f kg/m2  |  %.0f str", ac.weight, ac.strength);
                            const int statW = MeasureText(statTxt, 13);
                            const int nameMaxW = std::max(60, static_cast<int>(card.width) - 86 - statW);
                            drawTextOutlined(fitText(ac.name, nameMaxW, 16).c_str(),
                                             static_cast<int>(card.x + 70.f), static_cast<int>(card.y + 9.f), 16, sel ? GOLD : WHITE);
                            DrawText(statTxt,
                                     static_cast<int>(card.x + card.width - 10.f - statW), static_cast<int>(card.y + 11.f), 13, SKYBLUE);
                            drawWrappedText(ac.description,
                                            {card.x + 70.f, card.y + 32.f, card.width - 78.f, 32.f},
                                            12, LIGHTGRAY);
                            if (hov && IsMouseButtonPressed(MOUSE_BUTTON_LEFT)) {
                                const float newWeight = ws.nonChassisMassKg + ac.weight * ws.chassisSurfaceArea;
                                if (!ws.componentFreedom &&
                                    newWeight > ra2::placer::kMaxRobotMassKg + 1e-3f &&
                                    newWeight > ws.weightKg + 1e-3f) {
                                    playUiClick();
                                    showCompAlert(ra2::placer::kOverweightAlertMsg);
                                } else {
                                    playUiClick();
                                    ws.armorId = ac.id;
                                    ws.armorWeight = ac.weight;
                                    ws.armorStrength = ac.strength;
                                    ws.weightKg = newWeight;
                                    ws.stockClass = (ws.weightKg < 249.f) ? 0 : (ws.weightKg < 399.f) ? 1 : 2;
                                    if (!ws.loadedBot.components.empty() && ws.loadedBot.components[0].type == "Chassis") {
                                        ws.loadedBot.components[0].armorId = ac.id;
                                        ws.loadedBot.components[0].armorWeight = ac.weight;
                                        ws.loadedBot.components[0].armorStrength = ac.strength;
                                    }
                                    if (ws.applyArmorAppearance && !ws.loadedBot.components.empty() &&
                                        ws.loadedBot.components[0].type == "Chassis") {
                                        static constexpr const char* kArmorTexRel[4] = {
                                            "armor/plastic_tex.bmp",
                                            "armor/aluminum_tex.bmp",
                                            "armor/steel_tex.bmp",
                                            "armor/titanium_tex.bmp",
                                        };
                                        if (ac.id >= 0 && ac.id < 4) {
                                            std::string p;
                                            if (ac.id == 0) {
                                                // Retail RA2 uses Texture Library\red_plastic.bmp (deep red), not UI\armor\plastic_tex.bmp (orange).
                                                std::error_code tec;
                                                const fs::path redPlastic = fs::path(assets) / "Texture Library" / "red_plastic.bmp";
                                                if (fs::is_regular_file(redPlastic, tec)) p = redPlastic.string();
                                            }
                                            if (p.empty()) p = findUiFile(exeDir, assets, kArmorTexRel[ac.id]);
                                            if (!p.empty()) {
                                                std::vector<uint8_t> skinTga = ra2::chassis::loadBmpToChassisSkinTga(p);
                                                if (!skinTga.empty()) {
                                                    ws.loadedBot.components[0].chassisTga = std::move(skinTga);
                                                    ws.chassisSkinDirty = true;
                                                    rebuildWorkshopGpuFromBot(false);
                                                    initWorkshopPaintState(false);
                                                }
                                            }
                                        }
                                    }
                                    ws.dirty = true;
                                    ws.armorDirty = true;
                                }
                            }
                        }
                        EndScissorMode();
                        if (needScroll && maxScroll > 0.f) {
                            const Rectangle sbTrack{listRect.x + listRect.width - 10.f, listRect.y, 8.f, listRect.height};
                            const float thumbH = std::max(26.f, sbTrack.height * (listH / totalListH));
                            const float thumbSpan = std::max(1.f, sbTrack.height - thumbH);
                            const float thumbY = sbTrack.y + thumbSpan * std::clamp(ws.armorScroll / maxScroll, 0.f, 1.f);
                            DrawRectangleRec(sbTrack, Color{22, 24, 30, 220});
                            DrawRectangleRec({sbTrack.x, thumbY, sbTrack.width, thumbH},
                                             sArmorScrollDrag ? Color{155, 145, 255, 255} : Color{115, 122, 145, 240});
                        }
                        uiCheckbox({rx, listY + listH + 12.f, panelW, 22.f},
                                   "When selecting armor, apply default chassis appearance.",
                                   ws.applyArmorAppearance, texChkOn, texChkOff, 14);
                        if (uiRa2Button({rx, listY + listH + 46.f, 118.f, 28.f}, "Finished", false, true, 15)) {
                            saveWorkshopOverviewIfDirty();
                            refreshHqSlotViews();
                            ws.chassisSub = WorkshopState::ChassisSub::Main;
                        }
                    }
                }
            }
            }

            if (ws.compAlertT > 0.f && !ws.compAlertMsg.empty() &&
                (ws.tab == WorkshopState::Tab::Components || ws.tab == WorkshopState::Tab::Chassis)) {
                const float fadeA = std::clamp(ws.compAlertT / 0.5f, 0.f, 1.f);
                const unsigned char alpha = static_cast<unsigned char>(std::lround(235.f * fadeA));
                const unsigned char txtA = static_cast<unsigned char>(std::lround(255.f * fadeA));
                const int mtw = MeasureText(ws.compAlertMsg.c_str(), 15);
                const float pw = std::max(280.f, static_cast<float>(mtw + 54));
                const float ph = 36.f;
                const Rectangle toast{(sw - pw) * 0.5f, sh - 108.f, pw, ph};
                DrawRectangleRec(toast, Color{24, 22, 20, alpha});
                DrawRectangleLinesEx(toast, 1.5f, Color{245, 205, 80, alpha});
                if (texAlertIcon.id) {
                    DrawTexture(texAlertIcon, static_cast<int>(toast.x + 12.f), static_cast<int>(toast.y + 8.f), Color{255, 255, 255, txtA});
                } else {
                    DrawText("(!)", static_cast<int>(toast.x + 12.f), static_cast<int>(toast.y + 10.f), 15, Color{255, 215, 70, txtA});
                }
                DrawText(ws.compAlertMsg.c_str(), static_cast<int>(toast.x + 38.f), static_cast<int>(toast.y + 10.f), 15, Color{255, 232, 120, txtA});
            }

            const int bnav = drawBottomNav(sw, sh, texGear, "Options", true, "Main Menu", true, "Help", false);
            if (bnav == 0) openOptions(false);
            if (bnav == 1) {
                beginMenuTransition([&]() {
                    if (ws.testActive) exitTestRobot();
                    activeTextInputId = -1;
                    saveWorkshopOverviewIfDirty();
                    screen = Scr::Main;
                });
            }
            gUiInputBlocked = wsPrevBlocked;
            if (ws.confirmClearCompsModal) {
                DrawRectangle(0, 0, static_cast<int>(sw), static_cast<int>(sh), Color{0, 0, 0, 125});
                const float dw = 340.f, dh = 186.f;
                const Rectangle dlg{(sw - dw) * 0.5f, (sh - dh) * 0.5f, dw, dh};
                DrawRectangleRec(dlg, Color{58, 60, 62, 250});
                if (texMetalDots.id) {
                    DrawTexturePro(texMetalDots,
                                   {0, 0, dw * 0.5f, dh * 0.5f},
                                   dlg, {0, 0}, 0.f, Color{255, 255, 255, 55});
                }
                const Rectangle hdr{dlg.x, dlg.y, dlg.width, 32.f};
                DrawRectangleRec(hdr, Color{42, 44, 46, 240});
                DrawRectangleLinesEx(dlg, 1.f, Color{18, 20, 22, 255});
                const char* title = "Clear Components";
                drawTextOutlined(title, static_cast<int>(hdr.x + (hdr.width - MeasureText(title, 18)) * 0.5f),
                                 static_cast<int>(hdr.y + 7.f), 18, Color{255, 172, 48, 255});
                drawWrappedText("Continuing will clear all of the components and wiring on this robot.",
                                {dlg.x + 18.f, dlg.y + 52.f, dlg.width - 36.f, 44.f}, 15, WHITE);
                drawTextOutlined("Do you want to continue?",
                                 static_cast<int>(dlg.x + 18.f), static_cast<int>(dlg.y + 96.f), 15, WHITE);
                if (uiRa2Button({dlg.x + dlg.width * 0.5f - 74.f, dlg.y + dlg.height - 40.f, 68.f, 24.f}, "Yes", false, true, 14)) {
                    if (ws.loadedBot.components.size() > 1) {
                        ws.loadedBot.components.resize(1);
                    }
                    ws.loadedBot.controls.clear();
                    ws.loadedBot.links.clear();
                    ws.wireSelCtrl = -1;
                    ws.wireHoverComp = -1;
                    ws.wireDragging = false;
                    ws.wireCtrlModalOpen = false;
                    ws.wireConnModalOpen = false;
                    ws.wirePreviewSwitch.clear();
                    ws.wirePreviewSignals.clear();
                    ws.wirePreviewPose.reset();
                    stopWorkshopWiringAudio();
                    ws.selPlacedComp = -1;
                    ws.burstPreviewEnd = false;
                    ws.placingActive = false;
                    ws.placeHasPos = false;
                    ws.placeSnapHostSlot = -1;
                    ws.placeHasCandidate = false;
                    rebuildWorkshopGpuFromBot(false);
                    ra2::saveBotComponentsFile(ws.botPath, ws.loadedBot, ws.stockClass);
                    refreshHqSlotViews();
                    ws.confirmClearCompsModal = false;
                    openStructureDesign();
                }
                if (uiRa2Button({dlg.x + dlg.width * 0.5f + 6.f, dlg.y + dlg.height - 40.f, 68.f, 24.f}, "No", false, true, 14)) {
                    ws.confirmClearCompsModal = false;
                }
            }
            if (ws.confirmAutoWireModal) {
                DrawRectangle(0, 0, static_cast<int>(sw), static_cast<int>(sh), Color{0, 0, 0, 125});
                const float dw = 360.f, dh = 190.f;
                const Rectangle dlg{(sw - dw) * 0.5f, (sh - dh) * 0.5f, dw, dh};
                DrawRectangleRec(dlg, Color{58, 60, 62, 250});
                if (texMetalDots.id) {
                    DrawTexturePro(texMetalDots,
                                   {0, 0, dw * 0.5f, dh * 0.5f},
                                   dlg, {0, 0}, 0.f, Color{255, 255, 255, 55});
                }
                const Rectangle hdr{dlg.x, dlg.y, dlg.width, 32.f};
                DrawRectangleRec(hdr, Color{42, 44, 46, 240});
                DrawRectangleLinesEx(dlg, 1.f, Color{18, 20, 22, 255});
                const char* title = "Auto-Wire";
                drawTextOutlined(title, static_cast<int>(hdr.x + (hdr.width - MeasureText(title, 18)) * 0.5f),
                                 static_cast<int>(hdr.y + 7.f), 18, Color{255, 172, 48, 255});
                drawWrappedText("Auto-Wiring your bot will remove all previously configured wiring. Do you wish to continue?",
                                {dlg.x + 18.f, dlg.y + 52.f, dlg.width - 36.f, 72.f}, 15, WHITE);
                if (uiRa2Button({dlg.x + dlg.width * 0.5f - 74.f, dlg.y + dlg.height - 40.f, 68.f, 24.f}, "Yes", false, true, 14)) {
                    stopWorkshopWiringAudio();
                    ws.wirePreviewSwitch.clear();
                    ws.wirePreviewSignals.clear();
                    ws.wirePreviewPose.reset();
                    ws.wireDragging = false;
                    ws.wireDragFromIdx = -1;
                    ws.wireCtrlModalOpen = false;
                    ws.wireConnModalOpen = false;
                    ws.loadedBot.orientation = ws.orientation;
                    const auto res = ra2::wiring::autoWireBot(ws.loadedBot, ws.assembled, catalog);
                    ws.wireSelCtrl = ws.loadedBot.controls.empty() ? -1 : 0;
                    if (res.controlsCreated == 0) {
                        showCompAlert("No wireable components found on this robot.");
                    } else if (!ra2::saveBotWiringFile(ws.botPath, ws.loadedBot)) {
                        showCompAlert("Failed to save auto-wired controls.");
                    } else {
                        playWorkshopSfx("sounds\\point_plotted.wav");
                    }
                    ws.confirmAutoWireModal = false;
                }
                if (uiRa2Button({dlg.x + dlg.width * 0.5f + 6.f, dlg.y + dlg.height - 40.f, 68.f, 24.f}, "No", false, true, 14)) {
                    ws.confirmAutoWireModal = false;
                }
            }
            if (ws.wireCtrlModalOpen) {
                DrawRectangle(0, 0, static_cast<int>(sw), static_cast<int>(sh), Color{0, 0, 0, 120});
                const float dw = 460.f, dh = 286.f;
                const Rectangle dlg{(sw - dw) * 0.5f, (sh - dh) * 0.5f, dw, dh};
                drawTiledDialogBg(texDialogPat, dlg);

                const bool isAnalog = (ws.wireCtrlModalType == ra2::wiring::kCtrlAnalog);
                const bool isSwitch = (ws.wireCtrlModalType == ra2::wiring::kCtrlSwitch);
                const char* mTitle = isSwitch ? "Switch Control" : (isAnalog ? "Analog Control" : "Button Control");
                const char* mDesc = isSwitch
                    ? "A switch toggles between ON and OFF each time the input is activated."
                    : (isAnalog ? "Analog controls have variable input ranging from -100 to +100."
                                : "A button control is ON while the input is pressed and OFF when released.");
                const Texture2D& mIcon = isSwitch ? texCtrlSwitch : (isAnalog ? texCtrlAnalog : texCtrlButton);

                const Rectangle topL{dlg.x + 12.f, dlg.y + 12.f, 212.f, 96.f};
                const Rectangle topR{dlg.x + 230.f, dlg.y + 12.f, 218.f, 96.f};
                const Rectangle botB{dlg.x + 12.f, dlg.y + 114.f, 436.f, 126.f};
                for (const Rectangle& card : {topL, topR, botB}) {
                    DrawRectangleRec(card, Color{88, 90, 94, 215});
                    DrawRectangleLinesEx(card, 1.f, Color{36, 38, 42, 235});
                }
                drawTextOutlined(mTitle, static_cast<int>(topL.x + 10.f), static_cast<int>(topL.y + 8.f), 16, Color{150, 165, 255, 255});
                if (mIcon.id) {
                    DrawTexturePro(mIcon, {0, 0, static_cast<float>(mIcon.width), static_cast<float>(mIcon.height)},
                                   {topL.x + 10.f, topL.y + 34.f, 66.f, 44.f}, {0, 0}, 0.f, WHITE);
                }
                drawWrappedText(mDesc, {topL.x + 84.f, topL.y + 32.f, topL.width - 92.f, 58.f}, 11, WHITE);

                drawWrappedText("Give this control a name to help you remember what it does.",
                                {topR.x + 10.f, topR.y + 12.f, topR.width - 20.f, 32.f}, 12, WHITE);
                DrawText("Control Name:", static_cast<int>(topR.x + 10.f), static_cast<int>(topR.y + 56.f), 12, WHITE);
                uiTextInput({topR.x + 98.f, topR.y + 50.f, topR.width - 108.f, 24.f},
                            ws.wireCtrlModalName, activeTextInputId, 71, ra2::wiring::kMaxCtrlNameLen,
                            "Control name", false, SKYBLUE, 12, ws.wireCtrlCaptureSlot < 0);

                if (texGamepad.id) {
                    DrawTexturePro(texGamepad, {0, 0, static_cast<float>(texGamepad.width), static_cast<float>(texGamepad.height)},
                                   {botB.x + 12.f, botB.y + 8.f, 40.f, 26.f}, {0, 0}, 0.f, WHITE);
                }
                drawTextOutlined("Set Control Input", static_cast<int>(botB.x + 60.f), static_cast<int>(botB.y + 13.f), 15, WHITE);
                if (texKeyboard.id) {
                    DrawTexturePro(texKeyboard, {0, 0, static_cast<float>(texKeyboard.width), static_cast<float>(texKeyboard.height)},
                                   {botB.x + 206.f, botB.y + 7.f, 44.f, 28.f}, {0, 0}, 0.f, WHITE);
                }

                auto drawKeyBox = [&](Rectangle kr, int slot, int& dikVal) {
                    const bool cap = (ws.wireCtrlCaptureSlot == slot);
                    const bool hov = CheckCollisionPointRec(mouse, kr);
                    DrawRectangleRec(kr, cap ? Color{68, 56, 120, 255} : Color{22, 24, 28, 250});
                    DrawRectangleLinesEx(kr, cap ? 2.f : 1.f, cap ? YELLOW : (hov ? Color{190, 175, 255, 255} : Color{130, 134, 140, 220}));
                    const char* lbl = cap ? "<Press key>" : (dikVal > 0 ? diKeyName(dikVal) : "");
                    DrawText(lbl, static_cast<int>(kr.x + 8.f), static_cast<int>(kr.y + 5.f), 12, cap ? YELLOW : Color{255, 138, 86, 255});
                    if (hov && IsMouseButtonPressed(MOUSE_BUTTON_LEFT)) {
                        activeTextInputId = -1;
                        ws.wireCtrlCaptureSlot = cap ? -1 : slot;
                        playUiClick();
                    }
                };
                if (ws.wireCtrlCaptureSlot == 0 || ws.wireCtrlCaptureSlot == 1) {
                    int& targetKey = (ws.wireCtrlCaptureSlot == 0) ? ws.wireCtrlModalKey0 : ws.wireCtrlModalKey1;
                    if (IsKeyPressed(KEY_BACKSPACE) || IsKeyPressed(KEY_DELETE)) {
                        targetKey = 0;
                        ws.wireCtrlCaptureSlot = -1;
                    } else {
                        const int captured = capturePressedDiKey();
                        if (captured > 0) {
                            targetKey = captured;
                            ws.wireCtrlCaptureSlot = -1;
                            playUiClick();
                        }
                    }
                }
                if (isAnalog) {
                    DrawText("Note: Keyboard input forces analog control to full positive or full negative.",
                             static_cast<int>(botB.x + 14.f), static_cast<int>(botB.y + 44.f), 10, Color{220, 222, 228, 230});
                    DrawText("Positive Axis:", static_cast<int>(botB.x + 14.f), static_cast<int>(botB.y + 74.f), 12, WHITE);
                    drawKeyBox({botB.x + 106.f, botB.y + 68.f, 96.f, 24.f}, 0, ws.wireCtrlModalKey0);
                    DrawText("Negative Axis:", static_cast<int>(botB.x + 218.f), static_cast<int>(botB.y + 74.f), 12, WHITE);
                    drawKeyBox({botB.x + 314.f, botB.y + 68.f, 96.f, 24.f}, 1, ws.wireCtrlModalKey1);
                } else {
                    DrawText(isSwitch ? "Switch on/off:" : "Button on/off:",
                             static_cast<int>(botB.x + 24.f), static_cast<int>(botB.y + 72.f), 12, WHITE);
                    drawKeyBox({botB.x + 124.f, botB.y + 66.f, 120.f, 24.f}, 0, ws.wireCtrlModalKey0);
                }

                if (uiRa2Button({dlg.x + dlg.width * 0.5f - 82.f, dlg.y + dlg.height - 36.f, 76.f, 24.f}, "OK", false, true, 14)) {
                    const std::vector<int> keys = isAnalog
                        ? std::vector<int>{ws.wireCtrlModalKey0, ws.wireCtrlModalKey1}
                        : std::vector<int>{ws.wireCtrlModalKey0};
                    if (ws.wireCtrlModalIsNew) {
                        const int ni = ra2::wiring::addControl(ws.loadedBot, ws.wireCtrlModalCol, ws.wireCtrlModalRow,
                                                               ws.wireCtrlModalType, ws.wireCtrlModalName, keys);
                        if (ni >= 0) ws.wireSelCtrl = ni;
                    } else {
                        ra2::wiring::updateControl(ws.loadedBot, ws.wireCtrlModalIdx, ws.wireCtrlModalName, keys);
                        ws.wireSelCtrl = ws.wireCtrlModalIdx;
                    }
                    if (!ra2::saveBotWiringFile(ws.botPath, ws.loadedBot)) {
                        showCompAlert("Failed to save wiring control.");
                    }
                    ws.wireCtrlModalOpen = false;
                    ws.wireCtrlCaptureSlot = -1;
                    activeTextInputId = -1;
                }
                if (uiRa2Button({dlg.x + dlg.width * 0.5f + 6.f, dlg.y + dlg.height - 36.f, 76.f, 24.f}, "Cancel", false, true, 14)) {
                    ws.wireCtrlModalOpen = false;
                    ws.wireCtrlCaptureSlot = -1;
                    activeTextInputId = -1;
                }
            }
            if (ws.wireConnModalOpen) {
                const bool validConn = (ws.wireConnCompIdx >= 1 &&
                                        ws.wireConnCompIdx < static_cast<int>(ws.loadedBot.components.size()) &&
                                        ws.wireConnCtrlIdx >= 0 &&
                                        ws.wireConnCtrlIdx < static_cast<int>(ws.loadedBot.controls.size()));
                if (!validConn) {
                    ws.wireConnModalOpen = false;
                } else {
                    DrawRectangle(0, 0, static_cast<int>(sw), static_cast<int>(sh), Color{0, 0, 0, 120});
                    const float dw = 430.f, dh = 290.f;
                    const Rectangle dlg{(sw - dw) * 0.5f, (sh - dh) * 0.5f, dw, dh};
                    drawTiledDialogBg(texDialogPat, dlg);

                    const BotComponent& mc = ws.loadedBot.components[static_cast<size_t>(ws.wireConnCompIdx)];
                    const BotControl& mctrl = ws.loadedBot.controls[static_cast<size_t>(ws.wireConnCtrlIdx)];
                    const ComponentStats* mst = catalog.statsFor(mc.file);
                    const bool isAnalog = (mctrl.kind[2] == ra2::wiring::kCtrlAnalog);
                    const bool isSwitch = (mctrl.kind[2] == ra2::wiring::kCtrlSwitch);

                    const Rectangle topCard{dlg.x + 12.f, dlg.y + 12.f, dw - 24.f, 84.f};
                    DrawRectangleRec(topCard, Color{62, 64, 68, 225});
                    DrawRectangleLinesEx(topCard, 1.f, Color{36, 38, 42, 235});
                    const Rectangle pvBox{topCard.x + 8.f, topCard.y + 8.f, 92.f, 68.f};
                    DrawRectangleRec(pvBox, WHITE);
                    const Texture2D pvTex = mst ? getCompPreviewIcon(mst->previewImage) : Texture2D{};
                    if (pvTex.id) {
                        DrawTexturePro(pvTex, {0, 0, static_cast<float>(pvTex.width), static_cast<float>(pvTex.height)},
                                       {pvBox.x + 2.f, pvBox.y + 2.f, pvBox.width - 4.f, pvBox.height - 4.f}, {0, 0}, 0.f, WHITE);
                    }
                    DrawRectangleLinesEx(pvBox, 1.f, Color{40, 42, 46, 230});
                    const std::string cDisp = (mst && !mst->displayName.empty()) ? mst->displayName : mc.type;
                    drawTextOutlined(cDisp.c_str(), static_cast<int>(pvBox.x + pvBox.width + 12.f), static_cast<int>(topCard.y + 12.f), 16, WHITE);
                    drawWrappedText("You'll need to decide how this control will affect the component you have wired it to.",
                                    {pvBox.x + pvBox.width + 12.f, topCard.y + 34.f, topCard.width - pvBox.width - 28.f, 44.f},
                                    11, Color{225, 228, 234, 255});

                    const Texture2D& cIcon = isSwitch ? texCtrlSwitch : (isAnalog ? texCtrlAnalog : texCtrlButton);
                    const Rectangle cBox{dlg.x + 30.f, dlg.y + 144.f, 66.f, 44.f};
                    if (cIcon.id) {
                        DrawTexturePro(cIcon, {0, 0, static_cast<float>(cIcon.width), static_cast<float>(cIcon.height)},
                                       cBox, {0, 0}, 0.f, WHITE);
                    }
                    const char* inpLbl = isSwitch ? "Switch Input" : (isAnalog ? "Analog Input" : "Button Input");
                    drawTextOutlined(inpLbl, static_cast<int>(cBox.x - 4.f), static_cast<int>(cBox.y + cBox.height + 10.f), 13, WHITE);

                    const Rectangle actBox{dlg.x + 172.f, dlg.y + 108.f, 246.f, 132.f};
                    DrawRectangleRec(actBox, Color{56, 58, 62, 230});
                    DrawRectangleLinesEx(actBox, 1.f, Color{130, 134, 140, 220});
                    // Connecting red & black wires.
                    DrawLineBezier({cBox.x + cBox.width, cBox.y + 18.f}, {actBox.x, actBox.y + 52.f}, 2.5f, Color{225, 45, 45, 255});
                    DrawLineBezier({cBox.x + cBox.width, cBox.y + 26.f}, {actBox.x, actBox.y + 62.f}, 2.5f, Color{20, 20, 24, 255});

                    std::vector<std::string> opts = {"<none>"};
                    for (const std::string& a : ra2::wiring::validActionsFor(mc.type, mctrl.kind[2])) {
                        opts.push_back(a);
                    }
                    auto drawDropHdr = [&](Rectangle dr, const std::string& curVal, int slot) {
                        const bool hov = (ws.wireConnDropOpen < 0) && CheckCollisionPointRec(mouse, dr);
                        DrawRectangleRec(dr, Color{26, 28, 32, 250});
                        DrawRectangleLinesEx(dr, 1.f, hov ? Color{190, 175, 255, 255} : Color{145, 150, 160, 220});
                        const char* disp = curVal.empty() ? "<none>" : curVal.c_str();
                        DrawText(fitText(disp, static_cast<int>(dr.width - 26.f), 12).c_str(),
                                 static_cast<int>(dr.x + 8.f), static_cast<int>(dr.y + 6.f), 12, WHITE);
                        if (texDownArrow.id) {
                            DrawTexture(texDownArrow, static_cast<int>(dr.x + dr.width - 18.f), static_cast<int>(dr.y + 4.f), WHITE);
                        } else {
                            DrawText("v", static_cast<int>(dr.x + dr.width - 14.f), static_cast<int>(dr.y + 5.f), 12, LIGHTGRAY);
                        }
                        if (hov && IsMouseButtonPressed(MOUSE_BUTTON_LEFT)) {
                            playUiClick();
                            ws.wireConnDropOpen = slot;
                        }
                    };

                    const char* k0Name = mctrl.keys.size() > 0 ? diKeyName(mctrl.keys[0]) : "";
                    const char* k1Name = mctrl.keys.size() > 1 ? diKeyName(mctrl.keys[1]) : "";
                    const Rectangle dd0{actBox.x + 12.f, actBox.y + 30.f, actBox.width - 24.f, 24.f};
                    const Rectangle dd1{actBox.x + 12.f, actBox.y + 88.f, actBox.width - 24.f, 24.f};
                    if (isAnalog) {
                        DrawText(TextFormat("Positive Axis:   %s", k0Name), static_cast<int>(actBox.x + 12.f), static_cast<int>(actBox.y + 12.f), 12, WHITE);
                        drawDropHdr(dd0, ws.wireConnAct0, 0);
                        DrawText(TextFormat("Negative Axis:   %s", k1Name), static_cast<int>(actBox.x + 12.f), static_cast<int>(actBox.y + 70.f), 12, WHITE);
                        drawDropHdr(dd1, ws.wireConnAct1, 1);
                    } else {
                        DrawText(TextFormat("%s   %s", isSwitch ? "Switch On:" : "Button On:", k0Name),
                                 static_cast<int>(actBox.x + 12.f), static_cast<int>(actBox.y + 12.f), 12, WHITE);
                        drawDropHdr(dd0, ws.wireConnAct0, 0);
                    }

                    const bool prevConnBlk = gUiInputBlocked;
                    if (ws.wireConnDropOpen >= 0) gUiInputBlocked = true;
                    if (uiRa2Button({dlg.x + dlg.width * 0.5f - 82.f, dlg.y + dlg.height - 36.f, 76.f, 24.f}, "OK", false, true, 14)) {
                        ra2::wiring::setComponentControlLinks(
                            ws.loadedBot, ws.wireConnCompIdx, mctrl.kind[0], mctrl.kind[1],
                            ws.wireConnAct0, isAnalog ? ws.wireConnAct1 : std::string{});
                        if (!ra2::saveBotWiringFile(ws.botPath, ws.loadedBot)) {
                            showCompAlert("Failed to save wiring connection.");
                        }
                        ws.wireConnModalOpen = false;
                        ws.wireConnDropOpen = -1;
                    }
                    if (uiRa2Button({dlg.x + dlg.width * 0.5f + 6.f, dlg.y + dlg.height - 36.f, 76.f, 24.f}, "Cancel", false, true, 14)) {
                        ws.wireConnModalOpen = false;
                        ws.wireConnDropOpen = -1;
                    }
                    gUiInputBlocked = prevConnBlk;

                    if (ws.wireConnDropOpen == 0 || ws.wireConnDropOpen == 1) {
                        const Rectangle& anchor = (ws.wireConnDropOpen == 0) ? dd0 : dd1;
                        std::string& curAct = (ws.wireConnDropOpen == 0) ? ws.wireConnAct0 : ws.wireConnAct1;
                        const float rowH = 22.f;
                        const Rectangle listRect{anchor.x, anchor.y + anchor.height, anchor.width, rowH * static_cast<float>(opts.size())};
                        DrawRectangleRec(listRect, Color{20, 22, 26, 252});
                        DrawRectangleLinesEx(listRect, 1.f, Color{190, 195, 205, 240});
                        bool picked = false;
                        for (size_t oi = 0; oi < opts.size(); ++oi) {
                            const Rectangle row{listRect.x, listRect.y + oi * rowH, listRect.width, rowH};
                            const bool sel = (oi == 0 ? curAct.empty() : curAct == opts[oi]);
                            const bool hov = CheckCollisionPointRec(mouse, row);
                            if (sel || hov) DrawRectangleRec(row, sel ? Color{92, 82, 168, 245} : Color{56, 60, 74, 245});
                            DrawText(opts[oi].c_str(), static_cast<int>(row.x + 8.f), static_cast<int>(row.y + 4.f), 12, WHITE);
                            if (hov && IsMouseButtonPressed(MOUSE_BUTTON_LEFT)) {
                                playUiClick();
                                curAct = (oi == 0) ? std::string{} : opts[oi];
                                ws.wireConnDropOpen = -1;
                                picked = true;
                            }
                        }
                        if (!picked && IsMouseButtonPressed(MOUSE_BUTTON_LEFT) &&
                            !CheckCollisionPointRec(mouse, anchor) &&
                            !CheckCollisionPointRec(mouse, listRect)) {
                            ws.wireConnDropOpen = -1;
                        }
                    }
                }
            }
            if (ws.paintExportModalOpen) {
                DrawRectangle(0, 0, static_cast<int>(sw), static_cast<int>(sh), Color{0, 0, 0, 125});
                const float dw = 460.f, dh = 268.f;
                const Rectangle dlg{(sw - dw) * 0.5f, (sh - dh) * 0.5f, dw, dh};
                drawTiledDialogBg(texDialogPat, dlg);
                DrawRectangleRec({dlg.x, dlg.y, dlg.width, 30.f}, Color{42, 44, 48, 240});
                const char* title = "Export Paint Template";
                drawTextOutlined(title, static_cast<int>(dlg.x + (dlg.width - MeasureText(title, 18)) * 0.5f),
                                 static_cast<int>(dlg.y + 6.f), 18, Color{255, 172, 48, 255});
                drawWrappedText("By exporting a template, you can paint your own custom robot chassis in a graphics program. To apply it to your robot, click Import Custom Paint and choose your file.",
                                {dlg.x + 18.f, dlg.y + 42.f, dlg.width - 36.f, 54.f}, 12, Color{230, 232, 238, 255});
                DrawText("Exported file name:", static_cast<int>(dlg.x + 18.f), static_cast<int>(dlg.y + 108.f), 13, WHITE);
                uiTextInput({dlg.x + 18.f, dlg.y + 128.f, dlg.width - 36.f, 26.f},
                            ws.paintExportName, activeTextInputId, 75, 60, "My Robot texture", false, SKYBLUE, 13, true);
                uiCheckbox({dlg.x + 18.f, dlg.y + 166.f, dlg.width - 36.f, 22.f},
                           "Export the current chassis texture instead of a template",
                           ws.paintExportCurrent, texChkOn, texChkOff, 13);
                DrawText("Note: Saved as a 24-bit BMP in OpenRA2_CustomTextures.",
                         static_cast<int>(dlg.x + 18.f), static_cast<int>(dlg.y + 196.f), 11, LIGHTGRAY);

                auto sanitizeStem = [](const std::string& raw) -> std::string {
                    std::string out;
                    out.reserve(raw.size());
                    for (char c : raw) {
                        if (c == '/' || c == '\\' || c == ':' || c == '*' || c == '?' ||
                            c == '"' || c == '<' || c == '>' || c == '|' || c == '\r' || c == '\n') {
                            out.push_back('_');
                        } else {
                            out.push_back(c);
                        }
                    }
                    while (!out.empty() && (out.front() == ' ' || out.front() == '\t')) out.erase(out.begin());
                    while (!out.empty() && (out.back() == ' ' || out.back() == '\t' || out.back() == '.')) out.pop_back();
                    if (out.empty()) out = "custom_template";
                    std::string low = out;
                    for (char& c : low) c = static_cast<char>(std::tolower(static_cast<unsigned char>(c)));
                    if (low.size() < 4 || low.substr(low.size() - 4) != ".bmp") out += ".bmp";
                    return out;
                };
                if (uiRa2Button({dlg.x + dlg.width * 0.5f - 82.f, dlg.y + dlg.height - 38.f, 76.f, 24.f}, "OK", false, true, 14)) {
                    const fs::path outDir = exeDir / "OpenRA2_CustomTextures";
                    const fs::path outPath = outDir / sanitizeStem(ws.paintExportName);
                    const ra2::paint::RgbaImage* curPtr = ws.paintExportCurrent ? &ws.paintCanvas : nullptr;
                    if (ra2::paint::exportPaintTemplate(outPath.string(), ws.paintPanels, curPtr)) {
                        showPaintStatus("Exported: " + outPath.filename().string());
                    } else {
                        showPaintStatus("Failed to export paint template");
                    }
                    ws.paintExportModalOpen = false;
                    if (activeTextInputId == 75) activeTextInputId = -1;
                }
                if (uiRa2Button({dlg.x + dlg.width * 0.5f + 6.f, dlg.y + dlg.height - 38.f, 76.f, 24.f}, "Cancel", false, true, 14)) {
                    ws.paintExportModalOpen = false;
                    if (activeTextInputId == 75) activeTextInputId = -1;
                }
            }
            if (ws.paintImportModalOpen) {
                DrawRectangle(0, 0, static_cast<int>(sw), static_cast<int>(sh), Color{0, 0, 0, 125});
                const float dw = 480.f, dh = 290.f;
                const Rectangle dlg{(sw - dw) * 0.5f, (sh - dh) * 0.5f, dw, dh};
                drawTiledDialogBg(texDialogPat, dlg);
                DrawRectangleRec({dlg.x, dlg.y, dlg.width, 30.f}, Color{42, 44, 48, 240});
                const char* title = "Import Custom Paint Job";
                drawTextOutlined(title, static_cast<int>(dlg.x + (dlg.width - MeasureText(title, 18)) * 0.5f),
                                 static_cast<int>(dlg.y + 6.f), 18, Color{255, 172, 48, 255});
                DrawText("Note: Importing a custom paint graphic will replace your current chassis appearance.",
                         static_cast<int>(dlg.x + 18.f), static_cast<int>(dlg.y + 40.f), 11, Color{225, 228, 234, 255});

                const Rectangle lr{dlg.x + 18.f, dlg.y + 64.f, 304.f, 168.f};
                DrawRectangleRec(lr, Color{64, 66, 70, 230});
                DrawRectangleLinesEx(lr, 1.f, Color{34, 36, 40, 240});
                const int cnt = static_cast<int>(ws.paintCustomList.size());
                const float rowH = 20.f;
                const float maxSc = std::max(0.f, static_cast<float>(cnt) * rowH - lr.height + 4.f);
                if (CheckCollisionPointRec(mouse, lr) && std::fabs(wheel) > 1e-4f) {
                    ws.paintImportScroll = std::clamp(ws.paintImportScroll - wheel * rowH * 2.5f, 0.f, maxSc);
                }
                ws.paintImportScroll = std::clamp(ws.paintImportScroll, 0.f, maxSc);
                BeginScissorMode(static_cast<int>(lr.x) + 1, static_cast<int>(lr.y) + 1,
                                 std::max(1, static_cast<int>(lr.width) - 2), std::max(1, static_cast<int>(lr.height) - 2));
                if (cnt == 0) {
                    DrawText("No .bmp/.tga files found in OpenRA2_CustomTextures",
                             static_cast<int>(lr.x + 8.f), static_cast<int>(lr.y + 10.f), 11, LIGHTGRAY);
                } else {
                    for (int i = 0; i < cnt; ++i) {
                        const float ry = lr.y + 2.f + i * rowH - ws.paintImportScroll;
                        if (ry + rowH < lr.y || ry > lr.y + lr.height) continue;
                        const Rectangle rr{lr.x + 2.f, ry, lr.width - 4.f, rowH};
                        const bool sel = (i == ws.paintImportSel);
                        const bool hov = CheckCollisionPointRec(mouse, lr) && CheckCollisionPointRec(mouse, rr);
                        if (sel || hov) DrawRectangleRec(rr, sel ? Color{102, 92, 182, 240} : Color{112, 114, 120, 200});
                        DrawText(fitText(ws.paintCustomList[i].name, static_cast<int>(rr.width - 10.f), 12).c_str(),
                                 static_cast<int>(rr.x + 6.f), static_cast<int>(rr.y + 4.f), 12, WHITE);
                        if (hov && IsMouseButtonPressed(MOUSE_BUTTON_LEFT)) {
                            ws.paintImportSel = i;
                            loadPaintImportPreview(ws.paintCustomList[i].fullPath);
                            playUiClick();
                        }
                    }
                }
                EndScissorMode();

                const Rectangle pv{lr.x + lr.width + 20.f, lr.y + 16.f, 112.f, 112.f};
                DrawRectangleRec(pv, Color{34, 36, 40, 255});
                if (ws.paintImportPrevTex.id) {
                    DrawTexturePro(ws.paintImportPrevTex,
                                   {0, 0, static_cast<float>(ws.paintImportPrevTex.width), static_cast<float>(ws.paintImportPrevTex.height)},
                                   pv, {0, 0}, 0.f, WHITE);
                }
                DrawRectangleLinesEx(pv, 1.f, Color{34, 36, 40, 240});
                DrawText("Preview", static_cast<int>(pv.x + 34.f), static_cast<int>(pv.y + pv.height + 6.f), 12, WHITE);

                const bool canImport = (ws.paintImportSel >= 0 && ws.paintImportSel < cnt);
                if (uiRa2Button({dlg.x + dlg.width * 0.5f - 82.f, dlg.y + dlg.height - 38.f, 76.f, 24.f}, "OK", false, canImport, 14)) {
                    ra2::paint::RgbaImage imp;
                    if (ra2::paint::importCustomPaint(ws.paintCustomList[ws.paintImportSel].fullPath, imp)) {
                        pushPaintUndo();
                        ws.paintCanvas = std::move(imp);
                        commitPaintCanvasToBot();
                        showPaintStatus("Imported: " + ws.paintCustomList[ws.paintImportSel].name);
                    } else {
                        showPaintStatus("Failed to import custom paint image");
                    }
                    ws.paintImportModalOpen = false;
                }
                if (uiRa2Button({dlg.x + dlg.width * 0.5f + 6.f, dlg.y + dlg.height - 38.f, 76.f, 24.f}, "Cancel", false, true, 14)) {
                    ws.paintImportModalOpen = false;
                }
            }
        } else {
            lastZoneMsgT = std::max(0.f, lastZoneMsgT - dt);
            const int lim = kTimeLimits[timeLimitIdx];
            const int dispSecs = lim > 0
                ? (timeUp ? 0 : std::max(0, static_cast<int>(std::ceil(lim - matchElapsed))))
                : static_cast<int>(matchElapsed);
            const char* tStr = TextFormat("Time: %d:%02d", dispSecs / 60, dispSecs % 60);
            const int tFs = 16;
            const int tw = MeasureText(tStr, tFs);
            const int boxW = tw + 24, boxH = 22;
            const int boxX = static_cast<int>((sw - boxW) * 0.5f), boxY = static_cast<int>(sh) - boxH - 4;
            DrawRectangle(boxX, boxY, boxW, boxH, Color{0, 0, 0, 140});
            Color tCol = (lim > 0 && dispSecs <= 10) ? RED : WHITE;
            DrawText(tStr, boxX + (boxW - tw) / 2, boxY + (boxH - tFs) / 2, tFs, tCol);

            int loadedBotCount = 0;
            for (const Slot& sl : slots) if (sl.loaded) ++loadedBotCount;
            const bool showCornerMeters = (matchType != MatchType::Rumble && loadedBotCount > 0 && loadedBotCount <= 4);
            const bool allowRumbleInspect =
                (matchType == MatchType::Rumble || matchType == MatchType::Tabletop ||
                 (!showCornerMeters && loadedBotCount > 4));
            if (!allowRumbleInspect || rumbleInspectSlot < 0 ||
                rumbleInspectSlot >= static_cast<int>(slots.size()) ||
                rumbleInspectSlot >= static_cast<int>(sim.size()) ||
                !slots[rumbleInspectSlot].loaded) {
                rumbleInspectSlot = -1;
                rumbleInspectRect = {0.f, 0.f, 0.f, 0.f};
            }
            if (!headless && !matchPaused && !gUiInputBlocked && matchPhase != MatchPhase::Intro &&
                physics && allowRumbleInspect && IsMouseButtonPressed(MOUSE_BUTTON_RIGHT)) {
                const Vector2 pickPt = wantFreeCursorLock ? Vector2{sw * 0.5f, sh * 0.5f} : mouse;
                const Ray ray = GetScreenToWorldRay(pickPt, cam);
                const ra2::sim::V3 rFrom{ray.position.x, ray.position.y, ray.position.z};
                const ra2::sim::V3 rTo{ray.position.x + ray.direction.x * 250.f,
                                       ray.position.y + ray.direction.y * 250.f,
                                       ray.position.z + ray.direction.z * 250.f};
                auto hit = physics->raycastBots(rFrom, rTo, /*ignoreStatic*/ false);
                if (hit.botSlot < 0) {
                    hit = physics->raycastBots(rFrom, rTo, /*ignoreStatic*/ true);
                }
                int picked = (hit.botSlot >= 0 && hit.botSlot < static_cast<int>(slots.size()) &&
                              slots[hit.botSlot].loaded)
                                 ? hit.botSlot
                                 : -1;
                if (picked < 0) {
                    const Vector3 fwd = Vector3Normalize(Vector3Subtract(cam.target, cam.position));
                    std::vector<ra2::RumblePickCandidate> cands;
                    cands.reserve(slots.size());
                    for (size_t k = 0; k < slots.size() && k < sim.size(); ++k) {
                        if (!slots[k].loaded || sim[k].dropBody == ra2::sim::kInvalidBody) continue;
                        const auto p = physics->position(sim[k].dropBody);
                        const Vector3 rel{p.x - cam.position.x, p.y - cam.position.y, p.z - cam.position.z};
                        const float depth = rel.x * fwd.x + rel.y * fwd.y + rel.z * fwd.z;
                        if (depth <= 0.05f) continue;
                        const Vector2 sp = GetWorldToScreen({p.x, p.y, p.z}, cam);
                        cands.push_back({static_cast<int>(k), sp.x, sp.y, depth});
                    }
                    picked = ra2::pickRumbleBotScreenFallback(pickPt.x, pickPt.y, cands, 30.f);
                }
                rumbleInspectSlot = picked;
                if (rumbleInspectSlot < 0) rumbleInspectRect = {0.f, 0.f, 0.f, 0.f};
            }
            const float mScale = std::clamp(sh / 520.f, 1.15f, 1.5f);
            const float mcW = statusLayout.width * mScale, mcH = statusLayout.height * mScale;
            const float mcPadX = std::max(8.f, sw * 0.01f), mcPadY = std::max(8.f, sh * 0.02f);
            if (showCornerMeters && texStatusMeter.id && !splitActive) {
                const Vector2 corners[4] = {
                    {mcPadX, mcPadY},
                    {sw - mcPadX - mcW, mcPadY},
                    {mcPadX, sh - mcPadY - mcH},
                    {sw - mcPadX - mcW, sh - mcPadY - mcH},
                };
                int cardIdx = 0;
                for (size_t k = 0; k < slots.size() && k < sim.size() && cardIdx < 4; ++k) {
                    if (!slots[k].loaded) continue;
                    const float cx = std::floor(corners[cardIdx].x), cy = std::floor(corners[cardIdx].y);
                    ++cardIdx;
                    const bool isOut = sim[k].eliminated;
                    const auto pwr = physics ? physics->botPowerStatus(static_cast<int>(k))
                                             : ra2::sim::PhysicsWorld::BotPowerStatus{};
                    const float elecFrac = (pwr.hasBattery && pwr.elecMaxCharge > 0.f)
                                               ? std::clamp(pwr.elecCharge / pwr.elecMaxCharge, 0.f, 1.f)
                                               : 0.f;
                    const float airFrac = (pwr.hasAirTank && pwr.airMaxCharge > 0.f)
                                              ? std::clamp(pwr.airCharge / pwr.airMaxCharge, 0.f, 1.f)
                                              : 0.f;
                    const int cardPts = (matchType == MatchType::KingOfTheHill) ? sim[k].kothPoints : sim[k].combat.matchPoints();
                    const Texture2D& tagTex = elimTagFor(sim[k]);
                    drawStatusMeterCard(cx, cy, mScale, slots[k].bot.name, TextFormat("%d", cardPts),
                                        elecFrac, airFrac, &sim[k].combat, isOut, isOut ? &tagTex : nullptr);
                    if (ra2::input::isHumanSource(slots[k].inputSource)) {
                        const Color pCol = playerAccentColor(static_cast<int>(k));
                        const char* pTag = TextFormat("P%zu %s", k + 1, ra2::input::inputSourceShortLabel(slots[k].inputSource));
                        const int tw = MeasureText(pTag, 11);
                        const float pillW = static_cast<float>(tw + 10);
                        const float pillH = 16.f;
                        const bool isTopCorner = (cardIdx <= 2);
                        const float pillX = (cardIdx == 1 || cardIdx == 3) ? cx : (cx + mcW - pillW);
                        const float pillY = isTopCorner ? (cy + mcH + 2.f) : (cy - pillH - 2.f);
                        DrawRectangleRec({pillX, pillY, pillW, pillH}, Color{16, 20, 26, 225});
                        DrawRectangleLinesEx({pillX, pillY, pillW, pillH}, 1.f, pCol);
                        DrawText(pTag, static_cast<int>(pillX + 5.f), static_cast<int>(pillY + 2.f), 11, pCol);
                    }
                }
            }
            int hudY = showCornerMeters ? static_cast<int>(mcPadY + mcH + 8.f) : 10;
            if (matchType == MatchType::KingOfTheHill) {
                const char* stxt = kothContested ? "KING ZONE: CONTESTED (PAUSED)"
                                 : (kothSoleKing >= 0 && kothSoleKing < static_cast<int>(slots.size()))
                                 ? TextFormat("KING: %s (+10/s)", slots[kothSoleKing].bot.name.c_str())
                                 : "KING ZONE: UNCLAIMED";
                drawTextOutlined(stxt, 12, hudY, 17, kothContested ? ORANGE : (kothSoleKing >= 0 ? LIME : LIGHTGRAY));
                hudY += 22;
                for (size_t k = 0; k < slots.size() && k < sim.size(); ++k) {
                    if (!slots[k].loaded) continue;
                    drawTextOutlined(TextFormat("[%zu] %s: %d pts%s", k + 1, slots[k].bot.name.c_str(), sim[k].kothPoints,
                                                sim[k].eliminated ? " (OUT)" : ""),
                                     12, hudY, 15, static_cast<int>(k) == kothSoleKing ? GOLD : RAYWHITE);
                    hudY += 18;
                }
            } else if (matchType == MatchType::TeamMatch) {
                int a0 = 0, a1 = 0;
                for (size_t k = 0; k < slots.size() && k < sim.size(); ++k)
                    if (slots[k].loaded && !sim[k].eliminated) { if (slots[k].team == 0) ++a0; else ++a1; }
                drawTextOutlined(TextFormat("BLUE: %d alive   |   RED: %d alive", a0, a1), 12, hudY, 17, SKYBLUE);
                hudY += 22;
            } else if (matchType == MatchType::Annihilator && annih.active) {
                int alive = 0, loaded = 0;
                for (size_t k = 0; k < slots.size() && k < sim.size(); ++k)
                    if (slots[k].loaded && annih.isActive(static_cast<int>(k))) { ++loaded; if (!sim[k].eliminated) ++alive; }
                const char* aHdr = annih.isFinalRound()
                    ? TextFormat("ANNIHILATOR - FINAL (%d BOTS)", alive)
                    : TextFormat("ANNIHILATOR - ROUND %d / %d (%d BOTS)", annih.round, annih.totalRounds(), loaded);
                drawTextOutlined(aHdr, 12, hudY, 17, Color{230, 145, 255, 255});
                hudY += 22;
                std::vector<std::pair<int, size_t>> active;
                active.reserve(slots.size());
                for (size_t k = 0; k < slots.size() && k < sim.size(); ++k) {
                    if (!slots[k].loaded || !annih.isActive(static_cast<int>(k))) continue;
                    active.emplace_back(sim[k].combat.matchPoints(), k);
                }
                std::sort(active.begin(), active.end(), [](const auto& a, const auto& b) {
                    if (a.first != b.first) return a.first > b.first;
                    return a.second < b.second;
                });
                for (size_t r = 0; r < active.size(); ++r) {
                    const size_t k = active[r].second;
                    const bool isLowest = (lim > 0 && active.size() > 1 && r + 1 == active.size());
                    const std::string& nm = !slots[k].bot.name.empty() ? slots[k].bot.name : slots[k].displayName;
                    drawTextOutlined(TextFormat("%zu. %s - %d pts%s", r + 1, nm.c_str(), active[r].first,
                                                sim[k].eliminated ? " (OUT)" : (isLowest ? " [CUT ZONE]" : "")),
                                     14, hudY, 14, sim[k].eliminated ? RED : (isLowest ? ORANGE : (r == 0 ? GOLD : RAYWHITE)));
                    hudY += 17;
                }
                for (const auto& rec : annih.elimHistory) {
                    drawTextOutlined(TextFormat("OUT R%d: %s (%s)", rec.round, rec.name.c_str(), rec.reason.c_str()),
                                     14, hudY, 13, Color{170, 175, 185, 220});
                    hudY += 16;
                }
            } else if (matchType == MatchType::Rumble || slots.size() > 4) {
                int alive = 0, loaded = 0;
                for (size_t k = 0; k < slots.size() && k < sim.size(); ++k)
                    if (slots[k].loaded) { ++loaded; if (!sim[k].eliminated) ++alive; }
                drawTextOutlined(TextFormat("%s - ALIVE: %d / %d", matchType == MatchType::Tabletop ? "TABLETOP" : "RUMBLE", alive, loaded),
                                 12, hudY, 17, GOLD);
                hudY += 22;
                for (size_t ri = recentElims.size(); ri > 0; --ri) {
                    const bool newest = (ri == recentElims.size());
                    drawTextOutlined(TextFormat("OUT: %s", recentElims[ri - 1].c_str()), 14, hudY, 14,
                                     newest ? RAYWHITE : Color{185, 190, 200, 220});
                    hudY += 17;
                }
                if (matchType == MatchType::Rumble) {
                    std::vector<std::pair<int, size_t>> active;
                    active.reserve(slots.size());
                    int highPts = -1;
                    size_t highSlot = slots.size();
                    for (size_t k = 0; k < slots.size() && k < sim.size(); ++k) {
                        if (!slots[k].loaded) continue;
                        const int pts = sim[k].combat.matchPoints();
                        if (!sim[k].eliminated) active.emplace_back(pts, k);
                        if (highSlot >= slots.size() || pts > highPts ||
                            (pts == highPts && !sim[k].eliminated && sim[highSlot].eliminated)) {
                            highPts = pts;
                            highSlot = k;
                        }
                    }
                    const size_t nTop = std::min<size_t>(5, active.size());
                    if (nTop > 0) {
                        std::partial_sort(active.begin(), active.begin() + static_cast<std::ptrdiff_t>(nTop), active.end(),
                                          [](const auto& a, const auto& b) {
                                              if (a.first != b.first) return a.first > b.first;
                                              return a.second < b.second;
                                          });
                        hudY += 4;
                        drawTextOutlined("TOP 5 ACTIVE:", 12, hudY, 14, SKYBLUE);
                        hudY += 17;
                        for (size_t r = 0; r < nTop; ++r) {
                            const size_t k = active[r].second;
                            const std::string& nm = !slots[k].bot.name.empty() ? slots[k].bot.name : slots[k].displayName;
                            drawTextOutlined(TextFormat("%zu. %s - %d pts", r + 1, nm.c_str(), active[r].first),
                                             14, hudY, 14, r == 0 ? GOLD : RAYWHITE);
                            hudY += 17;
                        }
                    }
                    if (highSlot < slots.size()) {
                        const std::string& hsName = !slots[highSlot].bot.name.empty()
                                                        ? slots[highSlot].bot.name
                                                        : slots[highSlot].displayName;
                        hudY += 2;
                        drawTextOutlined(TextFormat("HIGH SCORE: %s - %d pts%s", hsName.c_str(), highPts,
                                                    sim[highSlot].eliminated ? " (OUT)" : ""),
                                         12, hudY, 14, sim[highSlot].eliminated ? ORANGE : LIME);
                        hudY += 18;
                    }
                }
                if (allowRumbleInspect) {
                    drawTextOutlined("Right-click a bot to inspect", 12, hudY, 13, Color{175, 185, 200, 210});
                    hudY += 17;
                }
            }
            matchSpeedBtnRect = {0.f, 0.f, 0.f, 0.f};
            if (hudMode >= 1) {
                if (slots.size() <= 4 && !showCornerMeters) {
                    std::string who;
                    for (size_t i = 0; i < slots.size(); ++i)
                        if (slots[i].loaded) who += TextFormat("[%zu] %s   ", i + 1, slots[i].bot.name.c_str());
                    if (!who.empty()) {
                        drawTextOutlined(who.c_str(), 12, hudY, 17, RAYWHITE);
                        hudY += 22;
                    }
                }
                const float speedBtnY = (showCornerMeters && loadedBotCount >= 2) ? (mcPadY + mcH + 8.f) : 10.f;
                matchSpeedBtnRect = {sw - 140.f, speedBtnY, 128.f, 28.f};
                const bool prevHudBlocked = gUiInputBlocked;
                if (freeCursorLocked || freeCamToggledThisFrame) gUiInputBlocked = true;
                if (uiButton(matchSpeedBtnRect, TextFormat("Speed: %s", kTimeScaleLabels[timeScaleIdx]), timeScaleIdx != 2, true, 15)) {
                    timeScaleIdx = (timeScaleIdx + 1) % 6;
                }
                gUiInputBlocked = prevHudBlocked;
                if (camMode == CamMode::Static && staticCamIdx >= 0 && staticCamIdx < static_cast<int>(arena.staticCams.size())) {
                    drawTextOutlined(TextFormat("Static: %s (%d/%zu)", arena.staticCams[staticCamIdx].name.c_str(),
                                                staticCamIdx + 1, arena.staticCams.size()), 12, hudY, 16, SKYBLUE);
                    hudY += 22;
                } else if (camMode == CamMode::Watch && watchCamIdx >= 0 && watchCamIdx < static_cast<int>(arena.watchCams.size())) {
                    drawTextOutlined(TextFormat("Watch: %s (%d/%zu)", arena.watchCams[watchCamIdx].name.c_str(),
                                                watchCamIdx + 1, arena.watchCams.size()), 12, hudY, 16, SKYBLUE);
                    hudY += 22;
                } else if (camMode == CamMode::Driver) {
                    const char* drvName = (driverCam.targetSlot >= 0 && driverCam.targetSlot < static_cast<int>(slots.size()) &&
                                           slots[driverCam.targetSlot].loaded)
                                              ? slots[driverCam.targetSlot].bot.name.c_str()
                                              : "None";
                    drawTextOutlined(TextFormat("Driver: %s  (LMB: orbit, Wheel: zoom, F5: reset, 1-9/N: switch bot)", drvName), 12, hudY, 16, SKYBLUE);
                    hudY += 22;
                } else if (camMode == CamMode::Cinematic) {
                    const char* cinName = (cinematicCam.focusPrimary >= 0 &&
                                           cinematicCam.focusPrimary < static_cast<int>(slots.size()) &&
                                           slots[cinematicCam.focusPrimary].loaded)
                                              ? slots[cinematicCam.focusPrimary].bot.name.c_str()
                                              : "Arena";
                    drawTextOutlined(TextFormat("Cinematic: %s [%s]  (F6: smash cut)", cinName, cinematicCam.shotKindName()), 12, hudY, 16, SKYBLUE);
                    hudY += 22;
                } else if (camMode == CamMode::Helicopter) {
                    const bool hP = helicopterCam.focusPrimary >= 0 &&
                                    helicopterCam.focusPrimary < static_cast<int>(slots.size()) &&
                                    slots[helicopterCam.focusPrimary].loaded;
                    const bool hS = helicopterCam.focusPaired &&
                                    helicopterCam.focusSecondary >= 0 &&
                                    helicopterCam.focusSecondary < static_cast<int>(slots.size()) &&
                                    slots[helicopterCam.focusSecondary].loaded;
                    if (hP && hS) {
                        drawTextOutlined(
                            TextFormat("Helicopter: %s vs %s  (F7: new focus, 1-9/N: bot, Wheel: altitude)",
                                       slots[helicopterCam.focusPrimary].bot.name.c_str(),
                                       slots[helicopterCam.focusSecondary].bot.name.c_str()),
                            12, hudY, 16, SKYBLUE);
                    } else if (hP) {
                        drawTextOutlined(
                            TextFormat("Helicopter: %s  (F7: new focus, 1-9/N: bot, Wheel: altitude)",
                                       slots[helicopterCam.focusPrimary].bot.name.c_str()),
                            12, hudY, 16, SKYBLUE);
                    } else {
                        drawTextOutlined("Helicopter: Arena  (F7: new pass, Wheel: altitude)", 12, hudY, 16, SKYBLUE);
                    }
                    hudY += 22;
                } else if (camMode == CamMode::Free) {
                    drawTextOutlined(
                        freeMouselook
                            ? "Free Camera: Mouselook ON (LMB: disable) | Wheel: fly fwd/back (Shift: fast) | F2-F7 exit"
                            : "Free Camera: Mouselook OFF (LMB: enable) | Wheel: fly fwd/back (Shift: fast) | F2-F7 exit",
                        12, hudY, 16, SKYBLUE);
                    hudY += 22;
                }
                if (hudMode == 1) {
                    drawTextOutlined("F2: orbit  F3: static  F4: watch  F5: driver  F6: cinematic  F7: heli  F8: auto  F10: free  0/1-9/N: focus  Esc: pause  H: HUD", 12, hudY, 15, LIGHTGRAY);
                    hudY += 22;
                } else {
                    const char* simInfo = physics
                        ? TextFormat("%d FPS | %s | bodies: %d | zones: %zu", GetFPS(), kTimeScaleLabels[timeScaleIdx], physics->bodyCount(), arena.zones.size())
                        : TextFormat("%d FPS | physics paused", GetFPS());
                    drawTextOutlined(simInfo, 12, hudY, 16, GREEN);
                    hudY += 22;
                    drawTextOutlined("Camera: LMB orbit | Wheel zoom/fly | 0 overview | 1-9/N focus | F2 orbit | F3 static | F4 watch | F5 driver | F6 cin | F7 heli | F8 auto | F10 free", 12, hudY, 15, LIGHTGRAY);
                    hudY += 20;
                    drawTextOutlined("Sim: P start/reset physics  |  - / + slower/faster speed  |  Backspace reset 1x speed  |  Esc return to setup", 12, hudY, 15, LIGHTGRAY);
                    hudY += 20;
                    drawTextOutlined("Debug: M toggle collision & smartzone meshes  |  C toggle chassis (paused)  |  H cycle HUD (off/concise/verbose)", 12, hudY, 15, LIGHTGRAY);
                    hudY += 22;
                }
            }
            if (showMeshes) {
                if (physics) {
                    std::string activeStr;
                    for (size_t idx = 0; idx < arena.zones.size() && idx < arenaZoneIds.size(); ++idx) {
                        if (physics->isZoneOccupied(arenaZoneIds[idx])) {
                            if (!activeStr.empty()) activeStr += ", ";
                            activeStr += arena.zones[idx].name;
                        }
                    }
                    for (size_t s = 0; s < slots.size() && s < sim.size(); ++s) {
                        for (size_t idx = 0; idx < slots[s].zones.size() && idx < sim[s].botZoneIds.size(); ++idx) {
                            if (physics->isZoneOccupied(sim[s].botZoneIds[idx])) {
                                if (!activeStr.empty()) activeStr += ", ";
                                activeStr += slots[s].bot.name + ":" + slots[s].zones[idx].name;
                            }
                        }
                    }
                    if (!activeStr.empty()) {
                        drawTextOutlined(TextFormat("ACTIVE ZONES: %s", activeStr.c_str()), 12, hudY, 16, LIME);
                        hudY += 22;
                    }
                }
                if (lastZoneMsgT > 0.f && !lastZoneMsg.empty()) {
                    drawTextOutlined(lastZoneMsg.c_str(), 12, hudY, 16, GOLD);
                }
            }
            if (showControls && playerControlled && !matchOver && humanSlots.size() == 1) {
                const int hSlot = humanSlots[0];
                const auto src = slots[hSlot].inputSource;
                const bool isGp = ra2::input::isGamepadSource(src);
                const auto& ctrls = slots[hSlot].bot.controls;
                const float ctrlS = std::clamp(sh * 0.44f, 260.f, 380.f);
                const float headerH = 22.f, footerH = isGp ? 148.f : 132.f;
                const float totalH = headerH + ctrlS + 4.f + footerH;
                const float txX = std::floor((sw - ctrlS) * 0.5f);
                const float baseY = std::floor((sh - totalH) * 0.5f);
                const float txY = baseY + headerH;

                DrawRectangleRec({txX, baseY, ctrlS, headerH - 2.f}, Color{0, 0, 0, 150});
                const char* hdrLbl = TextFormat("Robot Controls [%s]:", ra2::input::inputSourceShortLabel(src));
                DrawText(hdrLbl, static_cast<int>(txX) + 6, static_cast<int>(baseY) + 4, 13, Color{205, 205, 205, 255});
                const std::string bName = fitText(slots[hSlot].bot.name, static_cast<int>(ctrlS * 0.46f), 13);
                const int bW = MeasureText(bName.c_str(), 13);
                DrawText(bName.c_str(), static_cast<int>(txX + ctrlS) - bW - 6, static_cast<int>(baseY) + 4, 13, WHITE);

                if (texCtrlBg.id) {
                    DrawTexturePro(texCtrlBg, {0, 0, static_cast<float>(texCtrlBg.width), static_cast<float>(texCtrlBg.height)},
                                 {txX, txY, ctrlS, ctrlS}, {0, 0}, 0.f, WHITE);
                } else {
                    DrawRectangleRec({txX, txY, ctrlS, ctrlS}, Color{135, 135, 135, 240});
                    DrawRectangleLinesEx({txX, txY, ctrlS, ctrlS}, 3.f, BLACK);
                }

                const float gridX = txX + ctrlS * 0.064f;
                const float gridY = txY + ctrlS * 0.243f;
                const float gridW = ctrlS * 0.880f;
                const float gridH = ctrlS * 0.700f;
                const int nCtrls = static_cast<int>(ctrls.size());
                const int cols = (nCtrls > 9) ? 4 : 3;
                const int rows = (nCtrls > cols * 3) ? ((nCtrls + cols - 1) / cols) : 3;
                const float cellW = gridW / static_cast<float>(cols);
                const float cellH = gridH / static_cast<float>(rows);

                for (int r = 0; r < rows; ++r) {
                    for (int c = 0; c < cols; ++c) {
                        const float cx = gridX + c * cellW;
                        const float cy = gridY + r * cellH;
                        DrawRectangleLinesEx({cx, cy, cellW, cellH}, 1.f, Color{102, 102, 102, 220});
                        const int idx = r * cols + c;
                        if (idx >= nCtrls) continue;
                        const BotControl& bc = ctrls[idx];
                        const Texture2D& icon = (bc.kind[2] == 2) ? texCtrlSwitch
                                              : (bc.kind[2] == 4) ? texCtrlButton : texCtrlAnalog;
                        if (icon.id) {
                            const float maxIw = cellW * 0.66f, maxIh = cellH * 0.52f;
                            const float sc = std::min(maxIw / static_cast<float>(icon.width), maxIh / static_cast<float>(icon.height));
                            const float iw = icon.width * sc, ih = icon.height * sc;
                            DrawTexturePro(icon, {0, 0, static_cast<float>(icon.width), static_cast<float>(icon.height)},
                                         {cx + (cellW - iw) * 0.5f, cy + 2.f + (maxIh - ih) * 0.5f, iw, ih}, {0, 0}, 0.f, WHITE);
                        }
                        const std::string cname = fitText(bc.name, static_cast<int>(cellW - 4.f), 11);
                        const int nw = MeasureText(cname.c_str(), 11);
                        DrawText(cname.c_str(), static_cast<int>(cx + (cellW - nw) * 0.5f),
                                 static_cast<int>(cy + cellH * 0.57f), 11, Color{15, 15, 15, 255});

                        std::string kStr;
                        if (isGp && hSlot < static_cast<int>(sim.size())) {
                            if (const auto* gb = sim[hSlot].gamepadMap.findByControlIndex(idx)) {
                                kStr = gb->label;
                            }
                        } else if (bc.keys.size() >= 2) {
                            kStr = std::string(diKeyName(bc.keys[0])) + " - " + diKeyName(bc.keys[1]);
                        } else if (!bc.keys.empty()) {
                            kStr = diKeyName(bc.keys[0]);
                        }
                        const float barY = cy + cellH - 17.f;
                        DrawRectangleRec({cx + 2.f, barY, cellW - 4.f, 15.f}, Color{24, 24, 24, 245});
                        const std::string kfit = fitText(kStr, static_cast<int>(cellW - 6.f), 11);
                        const int kw = MeasureText(kfit.c_str(), 11);
                        DrawText(kfit.c_str(), static_cast<int>(cx + (cellW - kw) * 0.5f),
                                 static_cast<int>(barY) + 2, 11, isGp ? Color{110, 225, 255, 255} : Color{255, 128, 76, 255});
                    }
                }

                const float fy = txY + ctrlS + 4.f;
                const float fw = std::max(ctrlS * 0.92f, 270.f);
                const float fx = txX + (ctrlS - fw) * 0.5f;
                DrawRectangleRec({fx, fy, fw, footerH}, Color{0, 0, 0, 175});
                static const char* const kFooterLines[8] = {
                    "F1 = Toggle bot controls reminder",
                    "F2 = Orbit Camera (player / all)",
                    "F3 = Cycle static cameras",
                    "F4 = Cycle watch cameras",
                    "F5 = Driver Camera (chase behind bot)",
                    "F6 = Cinematic Camera (hit smash-cuts)",
                    "F7 = Toggle Orbit Auto-Rotate",
                    "F10 = Free Camera (LMB toggle look, wheel fly)",
                };
                for (int li = 0; li < 8; ++li)
                    DrawText(kFooterLines[li], static_cast<int>(fx) + 12, static_cast<int>(fy) + 7 + li * 15, 13, WHITE);
                if (isGp) {
                    DrawText("Start = Pause   |   Back = Close Controls",
                             static_cast<int>(fx) + 12, static_cast<int>(fy) + 7 + 8 * 15, 13, Color{110, 225, 255, 255});
                }
            } else if (showControls && playerControlled && !matchOver && humanSlots.size() >= 2) {
                const int nHum = std::min(4, static_cast<int>(humanSlots.size()));
                const int gCols = 2;
                const int gRows = (nHum + 1) / 2;
                const float cardW = std::clamp(sw * 0.34f, 280.f, 410.f);
                const float cardH = std::clamp((sh * 0.62f) / static_cast<float>(gRows), 190.f, 280.f);
                const float gap = 14.f;
                const float panelW = gCols * cardW + (gCols - 1) * gap + 24.f;
                const float panelH = gRows * cardH + (gRows - 1) * gap + 64.f;
                const float px = std::floor((sw - panelW) * 0.5f);
                const float py = std::floor((sh - panelH) * 0.5f);
                DrawRectangleRec({px, py, panelW, panelH}, Color{12, 16, 22, 235});
                DrawRectangleLinesEx({px, py, panelW, panelH}, 2.f, Color{110, 125, 150, 240});
                const char* mpTitle = "MULTIPLAYER CONTROLS";
                drawTextOutlined(mpTitle, static_cast<int>(px + (panelW - MeasureText(mpTitle, 18)) * 0.5f),
                                 static_cast<int>(py + 10.f), 18, GOLD);
                for (int hi = 0; hi < nHum; ++hi) {
                    const int hs = humanSlots[hi];
                    const int col = hi % gCols;
                    const int row = hi / gCols;
                    const float cx = px + 12.f + col * (cardW + gap);
                    const float cy = py + 38.f + row * (cardH + gap);
                    const Color pCol = playerAccentColor(hs);
                    const auto src = slots[hs].inputSource;
                    const bool isGp = ra2::input::isGamepadSource(src);
                    DrawRectangleRec({cx, cy, cardW, cardH}, Color{24, 28, 36, 240});
                    DrawRectangleLinesEx({cx, cy, cardW, cardH}, 1.5f, pCol);
                    const std::string hdr = fitText(
                        TextFormat("P%d [%s] - %s", hs + 1, ra2::input::inputSourceShortLabel(src), slots[hs].bot.name.c_str()),
                        static_cast<int>(cardW - 16.f), 14);
                    DrawRectangleRec({cx + 1.f, cy + 1.f, cardW - 2.f, 24.f}, Color{14, 18, 26, 245});
                    drawTextOutlined(hdr.c_str(), static_cast<int>(cx + 8.f), static_cast<int>(cy + 6.f), 14, pCol);
                    const auto& ctrls = slots[hs].bot.controls;
                    int rowY = static_cast<int>(cy + 32.f);
                    const int maxRows = std::max(1, static_cast<int>((cardH - 38.f) / 18.f));
                    for (int ci = 0; ci < static_cast<int>(ctrls.size()) && ci < maxRows; ++ci) {
                        const BotControl& bc = ctrls[ci];
                        std::string kStr;
                        if (isGp && hs < static_cast<int>(sim.size())) {
                            if (const auto* gb = sim[hs].gamepadMap.findByControlIndex(ci)) kStr = gb->label;
                        } else if (bc.keys.size() >= 2) {
                            kStr = std::string(diKeyName(bc.keys[0])) + " - " + diKeyName(bc.keys[1]);
                        } else if (!bc.keys.empty()) {
                            kStr = diKeyName(bc.keys[0]);
                        }
                        const std::string cFit = fitText(bc.name, static_cast<int>(cardW * 0.56f), 13);
                        DrawText(cFit.c_str(), static_cast<int>(cx + 10.f), rowY, 13, RAYWHITE);
                        const std::string kFit = fitText(kStr, static_cast<int>(cardW * 0.36f), 13);
                        const int kw = MeasureText(kFit.c_str(), 13);
                        DrawText(kFit.c_str(), static_cast<int>(cx + cardW - 10.f) - kw, rowY, 13,
                                 isGp ? Color{110, 225, 255, 255} : Color{255, 128, 76, 255});
                        rowY += 18;
                    }
                }
                const char* mpFoot = "F1 / Back = Close   |   F9 = Split-Screen   |   F2/F5 = Camera   |   ESC / Start = Pause";
                DrawText(mpFoot, static_cast<int>(px + (panelW - MeasureText(mpFoot, 13)) * 0.5f),
                         static_cast<int>(py + panelH - 20.f), 13, LIGHTGRAY);
            }
            if (matchOver && matchType == MatchType::Annihilator && annih.active && annih.roundOver && !annih.tournamentOver) {
                const float mw = 540.f, mh = 215.f;
                Rectangle box{sw * 0.5f - mw * 0.5f, sh * 0.5f - mh * 0.5f, mw, mh};
                DrawRectangleRec(box, Color{14, 18, 24, 238});
                DrawRectangleLinesEx(box, 2.f, Color{230, 145, 255, 255});
                const char* hdr = TextFormat("ROUND %d COMPLETE", annih.round);
                drawTextOutlined(hdr, static_cast<int>(box.x + (mw - MeasureText(hdr, 26)) * 0.5f), static_cast<int>(box.y) + 16, 26, GOLD);
                const char* elimTxt = TextFormat("ELIMINATED: %s (%s - %d pts)",
                                                 annih.lastElimName.c_str(), annih.lastElimReason.c_str(), annih.lastElimPoints);
                drawTextOutlined(elimTxt, static_cast<int>(box.x + (mw - MeasureText(elimTxt, 18)) * 0.5f), static_cast<int>(box.y) + 56, 18, ORANGE);
                const int remCount = annih.activeCount();
                const char* advTxt = (remCount <= 2)
                    ? "FINAL ROUND NEXT: 2 COMPETITORS!"
                    : TextFormat("%d COMPETITORS ADVANCE  (Damage Reset)", remCount);
                drawTextOutlined(advTxt, static_cast<int>(box.x + (mw - MeasureText(advTxt, 17)) * 0.5f), static_cast<int>(box.y) + 84, 17, SKYBLUE);
                const char* cdTxt = TextFormat("Next round in %d...", std::max(1, static_cast<int>(std::ceil(annih.nextRoundCountdown))));
                drawTextOutlined(cdTxt, static_cast<int>(box.x + (mw - MeasureText(cdTxt, 15)) * 0.5f), static_cast<int>(box.y) + 112, 15, LIGHTGRAY);
                if (uiRa2Button({box.x + 24.f, box.y + 150.f, 156.f, 38.f}, "NEXT ROUND", false, true, 16)) {
                    advanceAnnihilatorRound();
                }
                if (uiRa2Button({box.x + 196.f, box.y + 150.f, 152.f, 38.f}, "SETUP", false, true, 16)) {
                    beginMenuTransition([&]() {
                        shutdownArenaScript(); motorAudio.destroyAll(audio); crowdAudio.destroyAll(audio);
                        announcerQueue.clear(); audio.stopAnnouncer(); audio.stopAllClips(); matchPhase = MatchPhase::Fighting;
                        annih.clear(); refreshExhibitionRosters();
                        screen = Scr::Setup; closeBotPicker(); applyFocus(-1); autoOrbit = false; pitch = 28.f;
                        matchOver = false; timeUp = false; winnerSlot = -1; winnerTeam = -1;
                    });
                }
                if (uiRa2Button({box.x + 364.f, box.y + 150.f, 152.f, 38.f}, "MAIN MENU", false, true, 16)) {
                    beginMenuTransition([&]() {
                        shutdownArenaScript(); motorAudio.destroyAll(audio); crowdAudio.destroyAll(audio);
                        announcerQueue.clear(); audio.stopAnnouncer(); audio.stopAllClips(); matchPhase = MatchPhase::Fighting;
                        annih.clear();
                        screen = Scr::Main; closeBotPicker(); applyFocus(-1); autoOrbit = false; pitch = 28.f;
                        matchOver = false; timeUp = false; winnerSlot = -1; winnerTeam = -1;
                    });
                }
            } else if (matchOver && matchType == MatchType::Annihilator && annih.active && annih.tournamentOver) {
                const float mw = 540.f, mh = 290.f;
                Rectangle box{sw * 0.5f - mw * 0.5f, sh * 0.5f - mh * 0.5f, mw, mh};
                DrawRectangleRec(box, Color{14, 18, 24, 240});
                DrawRectangleLinesEx(box, 2.f, GOLD);
                const char* hdr = "ANNIHILATOR CHAMPION!";
                drawTextOutlined(hdr, static_cast<int>(box.x + (mw - MeasureText(hdr, 26)) * 0.5f), static_cast<int>(box.y) + 16, 26, GOLD);
                const char* winTxt = (winnerSlot >= 0 && winnerSlot < static_cast<int>(slots.size()))
                    ? TextFormat("CHAMPION: %s (Slot %d)", slots[winnerSlot].bot.name.c_str(), winnerSlot + 1)
                    : "DRAW - NO SURVIVORS";
                drawTextOutlined(winTxt, static_cast<int>(box.x + (mw - MeasureText(winTxt, 20)) * 0.5f), static_cast<int>(box.y) + 52, 20, LIME);
                int ly = static_cast<int>(box.y) + 86;
                for (int ri = static_cast<int>(annih.elimHistory.size()) - 1; ri >= 0; --ri) {
                    const auto& rec = annih.elimHistory[ri];
                    const int place = annih.initialCount - rec.round + 1;
                    const char* row = TextFormat("#%d  %s  (R%d: %s)", place, rec.name.c_str(), rec.round, rec.reason.c_str());
                    drawTextOutlined(row, static_cast<int>(box.x + (mw - MeasureText(row, 15)) * 0.5f), ly, 15, RAYWHITE);
                    ly += 20;
                }
                if (uiRa2Button({box.x + 24.f, box.y + mh - 58.f, 156.f, 38.f}, "REMATCH", false, true, 16)) {
                    startAnnihilatorTournament();
                }
                if (uiRa2Button({box.x + 196.f, box.y + mh - 58.f, 152.f, 38.f}, "SETUP", false, true, 16)) {
                    beginMenuTransition([&]() {
                        shutdownArenaScript(); motorAudio.destroyAll(audio); crowdAudio.destroyAll(audio);
                        announcerQueue.clear(); audio.stopAnnouncer(); audio.stopAllClips(); matchPhase = MatchPhase::Fighting;
                        annih.clear(); refreshExhibitionRosters();
                        screen = Scr::Setup; closeBotPicker(); applyFocus(-1); autoOrbit = false; pitch = 28.f;
                        matchOver = false; timeUp = false; winnerSlot = -1; winnerTeam = -1;
                    });
                }
                if (uiRa2Button({box.x + 364.f, box.y + mh - 58.f, 152.f, 38.f}, "MAIN MENU", false, true, 16)) {
                    beginMenuTransition([&]() {
                        shutdownArenaScript(); motorAudio.destroyAll(audio); crowdAudio.destroyAll(audio);
                        announcerQueue.clear(); audio.stopAnnouncer(); audio.stopAllClips(); matchPhase = MatchPhase::Fighting;
                        annih.clear();
                        screen = Scr::Main; closeBotPicker(); applyFocus(-1); autoOrbit = false; pitch = 28.f;
                        matchOver = false; timeUp = false; winnerSlot = -1; winnerTeam = -1;
                    });
                }
            } else if (matchOver) {
                const float mw = 520.f, mh = 180.f;
                Rectangle box{sw * 0.5f - mw * 0.5f, sh * 0.5f - mh * 0.5f, mw, mh};
                DrawRectangleRec(box, Color{14, 18, 24, 235});
                DrawRectangleLinesEx(box, 2.f, GOLD);
                const char* hdr = "MATCH OVER";
                const int hw = MeasureText(hdr, 28);
                drawTextOutlined(hdr, static_cast<int>(box.x + (mw - hw) * 0.5f), static_cast<int>(box.y) + 18, 28, GOLD);
                const char* winTxt =
                    (matchType == MatchType::TeamMatch && winnerTeam >= 0)
                        ? TextFormat("TEAM %d (%s) WINS!", winnerTeam + 1, winnerTeam == 0 ? "BLUE" : "RED")
                    : (matchType == MatchType::KingOfTheHill && winnerSlot >= 0)
                        ? TextFormat("KING: %s (Slot %d) - %d pts", slots[winnerSlot].bot.name.c_str(), winnerSlot + 1, sim[winnerSlot].kothPoints)
                    : (winnerSlot >= 0 && timeUp)
                        ? TextFormat("WINNER: %s (Slot %d) - %d pts", slots[winnerSlot].bot.name.c_str(), winnerSlot + 1, sim[winnerSlot].combat.matchPoints())
                    : (winnerSlot >= 0)
                        ? TextFormat("WINNER: %s (Slot %d)", slots[winnerSlot].bot.name.c_str(), winnerSlot + 1)
                        : (timeUp ? "TIME UP - DRAW" : "DRAW - NO SURVIVORS");
                const int ww = MeasureText(winTxt, 20);
                drawTextOutlined(winTxt, static_cast<int>(box.x + (mw - ww) * 0.5f), static_cast<int>(box.y) + 60, 20, RAYWHITE);
                if (uiRa2Button({box.x + 24.f, box.y + 114.f, 146.f, 38.f}, "REMATCH", false, true, 16)) {
                    startDrop();
                }
                if (uiRa2Button({box.x + 186.f, box.y + 114.f, 152.f, 38.f}, "SETUP", false, true, 16)) {
                    beginMenuTransition([&]() {
                        shutdownArenaScript(); motorAudio.destroyAll(audio); crowdAudio.destroyAll(audio);
                        announcerQueue.clear(); audio.stopAnnouncer(); audio.stopAllClips(); matchPhase = MatchPhase::Fighting;
                        refreshExhibitionRosters();
                        screen = Scr::Setup; closeBotPicker(); applyFocus(-1); autoOrbit = false; pitch = 28.f;
                        matchOver = false; timeUp = false; winnerSlot = -1; winnerTeam = -1;
                    });
                }
                if (uiRa2Button({box.x + 354.f, box.y + 114.f, 142.f, 38.f}, "MAIN MENU", false, true, 16)) {
                    beginMenuTransition([&]() {
                        shutdownArenaScript(); motorAudio.destroyAll(audio); crowdAudio.destroyAll(audio);
                        announcerQueue.clear(); audio.stopAnnouncer(); audio.stopAllClips(); matchPhase = MatchPhase::Fighting;
                        screen = Scr::Main; closeBotPicker(); applyFocus(-1); autoOrbit = false; pitch = 28.f;
                        matchOver = false; timeUp = false; winnerSlot = -1; winnerTeam = -1;
                    });
                }
            }
            if (camMode == CamMode::Free && !matchPaused && !matchOver && matchPhase != MatchPhase::Intro) {
                const char* freeTxt = freeMouselook
                    ? "FREE CAMERA  |  LMB: disable mouselook  |  Wheel: fly fwd/back (Shift: fast)  |  F2-F6: exit  |  Esc: pause"
                    : "FREE CAMERA (Mouselook OFF)  |  LMB: enable mouselook  |  Wheel: fly fwd/back (Shift: fast)  |  F2-F6: exit  |  Esc: pause";
                const int fw = MeasureText(freeTxt, 14);
                DrawRectangle(static_cast<int>((sw - (fw + 20)) * 0.5f), static_cast<int>(sh) - 52, fw + 20, 22, Color{0, 0, 0, 145});
                drawTextOutlined(freeTxt, static_cast<int>((sw - fw) * 0.5f), static_cast<int>(sh) - 48, 14, SKYBLUE);
            }
            if (camToastT > 0.f && !camToastText.empty() && matchPhase != MatchPhase::Intro) {
                const float alpha = std::clamp(camToastT / 0.45f, 0.f, 1.f);
                const unsigned char aByte = static_cast<unsigned char>(alpha * 240.f);
                const int twToast = MeasureText(camToastText.c_str(), 16);
                const int tx = static_cast<int>((sw - (twToast + 24)) * 0.5f);
                DrawRectangle(tx, 10, twToast + 24, 26, Color{10, 14, 20, static_cast<unsigned char>(alpha * 175.f)});
                DrawRectangleLines(tx, 10, twToast + 24, 26, Color{110, 180, 255, aByte});
                DrawText(camToastText.c_str(), tx + 12, 15, 16, Color{235, 245, 255, aByte});
            }
            if (matchPhase == MatchPhase::Intro && !showPauseMenu && !showOptions) {
                std::string aTitle = fs::path(arenaPath).stem().string();
                for (const ArenaEntry& ae : arenaEntries) {
                    if (samePath(ae.path, arenaPath)) { aTitle = ae.name; break; }
                }
                const int twTitle = MeasureText(aTitle.c_str(), 24);
                DrawRectangle(static_cast<int>((sw - (twTitle + 48)) * 0.5f), 22, twTitle + 48, 38, Color{0, 0, 0, 155});
                DrawRectangleLines(static_cast<int>((sw - (twTitle + 48)) * 0.5f), 22, twTitle + 48, 38, BLACK);
                drawTextOutlined(aTitle.c_str(), static_cast<int>((sw - twTitle) * 0.5f), 29, 24, GOLD);
                const char* skipTxt = "Press SPACE or CLICK to skip intro";
                const int swTxt = MeasureText(skipTxt, 15);
                drawTextOutlined(skipTxt, static_cast<int>((sw - swTxt) * 0.5f), static_cast<int>(sh) - 56, 15, LIGHTGRAY);
            } else if (matchPhase == MatchPhase::Countdown && !showControls && !showPauseMenu && !showOptions) {
                const float cw = 290.f, ch = 132.f;
                const float cx = std::floor((sw - cw) * 0.5f), cy = std::floor(sh * 0.32f);
                DrawRectangleRec({cx, cy, cw, ch}, Color{0, 0, 0, 155});
                DrawRectangleLinesEx({cx, cy, cw, ch}, 1.f, BLACK);
                const char* topTxt = "COMPETITORS READY!";
                const int topW = MeasureText(topTxt, 20);
                drawTextOutlined(topTxt, static_cast<int>(cx + (cw - topW) * 0.5f), static_cast<int>(cy + 10.f), 20, WHITE);
                const char* subTxt = "MATCH BEGINS IN...";
                const int subW = MeasureText(subTxt, 16);
                drawTextOutlined(subTxt, static_cast<int>(cx + (cw - subW) * 0.5f), static_cast<int>(cy + 36.f), 16, WHITE);
                const float bw = 76.f, bh = 48.f;
                const float bx = cx + (cw - bw) * 0.5f, by = cy + 68.f;
                DrawRectangleRec({bx, by, bw, bh}, BLACK);
                DrawRectangleLinesEx({bx, by, bw, bh}, 2.f, Color{175, 175, 175, 255});
                const int sec = std::clamp(static_cast<int>(std::ceil(countdownRem)), 1, 3);
                const char* dTxt = TextFormat("%d", sec);
                const int dw = MeasureText(dTxt, 32);
                DrawText(dTxt, static_cast<int>(bx + (bw - dw) * 0.5f), static_cast<int>(by + (bh - 32.f) * 0.5f), 32, Color{20, 255, 85, 255});
            }
            if (allowRumbleInspect && rumbleInspectSlot >= 0 &&
                rumbleInspectSlot < static_cast<int>(slots.size()) &&
                rumbleInspectSlot < static_cast<int>(sim.size()) &&
                slots[rumbleInspectSlot].loaded) {
                const int ik = rumbleInspectSlot;
                const auto& islot = slots[ik];
                const auto& isim = sim[ik];
                const std::string& iName = !islot.bot.name.empty() ? islot.bot.name : islot.displayName;
                const bool isOut = isim.eliminated;
                const auto pwr = physics ? physics->botPowerStatus(ik)
                                         : ra2::sim::PhysicsWorld::BotPowerStatus{};
                const float elecFrac = (pwr.hasBattery && pwr.elecMaxCharge > 0.f)
                                           ? std::clamp(pwr.elecCharge / pwr.elecMaxCharge, 0.f, 1.f)
                                           : 0.f;
                const float airFrac = (pwr.hasAirTank && pwr.airMaxCharge > 0.f)
                                          ? std::clamp(pwr.airCharge / pwr.airMaxCharge, 0.f, 1.f)
                                          : 0.f;
                const int cardPts = isim.combat.matchPoints();

                const float panelW = std::max(246.f, mcW);
                const float cardX = std::floor(sw - panelW - 12.f);
                const float cardY = std::floor(hudMode >= 1 ? 46.f : 10.f);
                float infoY = cardY;
                if (texStatusMeter.id) {
                    const Texture2D& tagTex = elimTagFor(isim);
                    drawStatusMeterCard(cardX + std::floor((panelW - mcW) * 0.5f), cardY, mScale,
                                        iName, TextFormat("%d", cardPts),
                                        elecFrac, airFrac, &isim.combat, isOut, isOut ? &tagTex : nullptr);
                    infoY = cardY + mcH + 6.f;
                }
                const float panelH = 154.f;
                const Rectangle panelRect{cardX, infoY, panelW, panelH};
                rumbleInspectRect = {cardX, cardY, panelW, (infoY - cardY) + panelH};

                DrawRectangleRec(panelRect, Color{10, 14, 22, 205});
                DrawRectangleLinesEx(panelRect, 1.f, GOLD);

                const int padX = static_cast<int>(cardX) + 10;
                int ry = static_cast<int>(infoY) + 8;

                // Header row: full bot name + close [X] button
                const bool prevInspectBlocked = gUiInputBlocked;
                if (freeCursorLocked || freeCamToggledThisFrame) gUiInputBlocked = true;
                const std::string hdrName = fitText(iName, static_cast<int>(panelW) - 42, 16);
                drawTextOutlined(hdrName.c_str(), padX, ry + 2, 16, GOLD);
                if (uiButton({cardX + panelW - 28.f, infoY + 6.f, 22.f, 20.f}, "X", false, true, 12)) {
                    rumbleInspectSlot = -1;
                    rumbleInspectRect = {0.f, 0.f, 0.f, 0.f};
                }
                gUiInputBlocked = prevInspectBlocked;
                ry += 25;

                // Subheader: Slot # + control type + mass / weight tier
                float massKg = islot.displayMassKg;
                if (massKg <= 0.f && physics) {
                    for (ra2::sim::BodyId bid : isim.simBodies) {
                        if (bid != ra2::sim::kInvalidBody) massKg += physics->ra2Mass(bid);
                    }
                }
                const int tier7 = (islot.displayTier7 >= 0) ? islot.displayTier7 : ra2::classifyMass7(massKg);
                const char* ctrlLbl = ra2::input::inputSourceLabel(islot.inputSource);
                const char* subTxt = (massKg > 0.f)
                    ? TextFormat("Slot #%d  |  %s  |  %.1f kg - %s", ik + 1, ctrlLbl, massKg, ra2::weightTier7Name(tier7))
                    : TextFormat("Slot #%d  |  %s", ik + 1, ctrlLbl);
                drawTextOutlined(fitText(subTxt, static_cast<int>(panelW) - 20, 12).c_str(), padX, ry, 12, LIGHTGRAY);
                ry += 17;

                // Live status
                if (isOut) {
                    const char* outTxt = (isim.elimReason == ElimReason::Destroyed) ? "OUT (DESTROYED)"
                                       : (isim.elimReason == ElimReason::RingOut)   ? "OUT (RING OUT)"
                                                                                    : "OUT (IMMOBILE)";
                    drawTextOutlined(TextFormat("Status: %s", outTxt), padX, ry, 13, RED);
                } else if (isim.immobileT > kImmobileGrace) {
                    const int remSec = std::max(0, static_cast<int>(std::ceil(kImmobileGrace + kImmobileCountdown - isim.immobileT)));
                    drawTextOutlined(TextFormat("Status: IMMOBILE (%ds)", remSec), padX, ry, 13, ORANGE);
                } else {
                    drawTextOutlined("Status: ACTIVE", padX, ry, 13, LIME);
                }
                ry += 18;

                // Chassis HP & critical hits
                const float curHp = std::max(0.f, isim.combat.chassisHp());
                const float maxHp = std::max(1.f, isim.combat.chassisMaxHp());
                const int hpPct = static_cast<int>(std::round(std::clamp(curHp / maxHp, 0.f, 1.f) * 100.f));
                drawTextOutlined(TextFormat("Chassis: %.0f/%.0f (%d%%)  |  Crits: %d/3",
                                            curHp, maxHp, hpPct, isim.combat.critHits),
                                 padX, ry, 13, RAYWHITE);
                ry += 17;

                // Intact attached parts
                const ra2::IntactPartsCount partsCnt = ra2::countIntactComponents(isim.combat);
                drawTextOutlined(TextFormat("Parts: %d/%d attached", partsCnt.intact, partsCnt.total),
                                 padX, ry, 13, RAYWHITE);
                ry += 17;

                // Score & rank among loaded bots
                std::vector<int> rScores(slots.size(), 0);
                std::vector<bool> rElim(slots.size(), false);
                std::vector<bool> rLoaded(slots.size(), false);
                for (size_t k = 0; k < slots.size() && k < sim.size(); ++k) {
                    rLoaded[k] = slots[k].loaded;
                    rScores[k] = sim[k].combat.matchPoints();
                    rElim[k] = sim[k].eliminated;
                }
                const ra2::RumbleRankInfo rInfo = ra2::computeRumbleBotRank(ik, rScores, rElim, rLoaded);
                drawTextOutlined(TextFormat("Score: %d pts  (#%d / %d)", cardPts, rInfo.rank, rInfo.total),
                                 padX, ry, 13, GOLD);
                ry += 22;

                // Action buttons
                const float btnW = (panelW - 26.f) * 0.5f;
                const float btnY = infoY + panelH - 30.f;
                const bool prevBtnBlocked = gUiInputBlocked;
                if (freeCursorLocked || freeCamToggledThisFrame) gUiInputBlocked = true;
                if (uiButton({cardX + 10.f, btnY, btnW, 22.f}, "Follow Bot", focus == ik, true, 13)) {
                    if (camMode == CamMode::Driver) {
                        driverCam.setTarget(ik);
                        focus = ik;
                    } else if (camMode == CamMode::Helicopter) {
                        helicopterCam.setTarget(ik);
                        focus = ik;
                    } else {
                        camMode = CamMode::Orbit;
                        applyFocus(ik);
                    }
                    syncFreeCursor(false);
                    showCamToast(TextFormat("Following: %s", iName.c_str()));
                }
                if (uiButton({cardX + 16.f + btnW, btnY, btnW, 22.f}, "Close", false, true, 13)) {
                    rumbleInspectSlot = -1;
                    rumbleInspectRect = {0.f, 0.f, 0.f, 0.f};
                }
                gUiInputBlocked = prevBtnBlocked;
            }
            if (physics)
                for (size_t k = 0; k < sim.size(); ++k) {
                    const auto& st = sim[k];
                    if (st.dropBody == ra2::sim::kInvalidBody) continue;
                    const bool warn = !st.eliminated && st.immobileT > kImmobileGrace;
                    const bool showElim = st.eliminated && st.elimAge < 5.f;
                    if (!warn && !showElim) continue;
                    const Texture2D& tex = st.eliminated ? elimTagFor(st) : texWarn;
                    if (!tex.id) continue;
                    const auto bp = physics->position(st.dropBody);
                    const Vector2 sp = GetWorldToScreen({bp.x, std::max(bp.y, arena.deathY) + 0.9f, bp.z}, cam);
                    if (warn) {
                        const float dw = immobLayout.width;
                        const float dh = immobLayout.height;
                        const float x = std::floor(sp.x - dw * 0.5f);
                        const float y = std::floor(sp.y - dh);
                        DrawTexturePro(tex,
                                       {0.f, 0.f, static_cast<float>(tex.width), static_cast<float>(tex.height)},
                                       {x, y, dw, dh}, {0.f, 0.f}, 0.f, WHITE);
                        const int secs = std::max(0, static_cast<int>(std::ceil(kImmobileGrace + kImmobileCountdown - st.immobileT)));
                        const char* txt = TextFormat("%d", secs);
                        const int fs = std::max(10, static_cast<int>(std::round(immobLayout.textH)));
                        const int tw = MeasureText(txt, fs);
                        const float tx = (immobLayout.textAlign == 18)
                                             ? (x + immobLayout.textX + (immobLayout.textW - tw) * 0.5f)
                                             : (x + immobLayout.textX);
                        const float ty = y + immobLayout.textY + std::max(0.f, (immobLayout.textH - fs) * 0.5f);
                        DrawText(txt, static_cast<int>(tx), static_cast<int>(ty), fs, WHITE);
                    } else {
                        const float x = std::floor(sp.x - tex.width / 2.f), y = std::floor(sp.y - tex.height);
                        DrawTexture(tex, static_cast<int>(x), static_cast<int>(y), WHITE);
                    }
                }
            // Floating gold name pill over the currently inspected Rumble bot.
            if (allowRumbleInspect && physics && rumbleInspectSlot >= 0 &&
                rumbleInspectSlot < static_cast<int>(slots.size()) &&
                rumbleInspectSlot < static_cast<int>(sim.size()) &&
                slots[rumbleInspectSlot].loaded &&
                sim[rumbleInspectSlot].dropBody != ra2::sim::kInvalidBody) {
                const int ik = rumbleInspectSlot;
                const auto bp = physics->position(sim[ik].dropBody);
                const Vector3 camFwd = Vector3Normalize(Vector3Subtract(cam.target, cam.position));
                const float depth = (bp.x - cam.position.x) * camFwd.x +
                                    (bp.y - cam.position.y) * camFwd.y +
                                    (bp.z - cam.position.z) * camFwd.z;
                if (depth > 0.1f) {
                    const Vector2 sp = GetWorldToScreen({bp.x, std::max(bp.y, arena.deathY) + 1.05f, bp.z}, cam);
                    const std::string& pName = !slots[ik].bot.name.empty() ? slots[ik].bot.name : slots[ik].displayName;
                    const int pFs = 13;
                    const int pTw = MeasureText(pName.c_str(), pFs);
                    const float pillW = static_cast<float>(pTw + 14);
                    const float pillH = 20.f;
                    const float px = std::floor(sp.x - pillW * 0.5f);
                    const float py = std::floor(sp.y - pillH - 6.f);
                    DrawRectangleRec({px, py, pillW, pillH}, Color{10, 14, 22, 200});
                    DrawRectangleLinesEx({px, py, pillW, pillH}, 1.f, GOLD);
                    DrawTriangle({sp.x - 5.f, py + pillH},
                                 {sp.x, py + pillH + 6.f},
                                 {sp.x + 5.f, py + pillH}, GOLD);
                    DrawText(pName.c_str(), static_cast<int>(px + 7.f), static_cast<int>(py + 4.f), pFs, GOLD);
                }
            }
        }
        gUiInputBlocked = false;
        if (screen == Scr::Match && showPauseMenu && !showOptions) {
            DrawRectangle(0, 0, static_cast<int>(sw), static_cast<int>(sh), Color{0, 0, 0, 95});
            const float pw = 240.f, ph = 264.f;
            const float px = std::floor((sw - pw) * 0.5f), py = std::floor((sh - ph) * 0.5f);
            drawTiledDialogBg(texDialogPat, {px, py, pw, ph});
            drawTextOutlined("Press F1 during match to see", static_cast<int>(px) + 18, static_cast<int>(py) + 14, 15, WHITE);
            drawTextOutlined("robot controls reminder.", static_cast<int>(px) + 18, static_cast<int>(py) + 32, 15, WHITE);
            const float bx = px + 30.f, bw = 180.f, bh = 32.f;
            if (uiRa2Button({bx, py + 62.f, bw, bh}, "Resume Game", false, true, 16)) {
                showPauseMenu = false;
            }
            if (uiRa2Button({bx, py + 104.f, bw, bh}, "End Match", false, true, 16)) {
                beginMenuTransition([&]() {
                    showPauseMenu = false;
                    shutdownArenaScript();
                    motorAudio.destroyAll(audio);
                    crowdAudio.destroyAll(audio);
                    announcerQueue.clear();
                    audio.stopAnnouncer();
                    audio.stopAllClips();
                    annih.clear();
                    matchPhase = MatchPhase::Fighting;
                    matchOver = false; timeUp = false; winnerSlot = -1; winnerTeam = -1;
                    physics.reset();
                    refreshExhibitionRosters();
                    screen = Scr::Setup;
                    applyFocus(-1);
                    autoOrbit = false;
                    pitch = 28.f;
                });
            }
            if (uiRa2Button({bx, py + 146.f, bw, bh}, "Options", false, true, 16)) {
                openOptions(true);
            }
            const int divY = static_cast<int>(py + 193.f);
            DrawLine(static_cast<int>(px) + 12, divY, static_cast<int>(px + pw) - 12, divY, Color{18, 20, 24, 230});
            DrawLine(static_cast<int>(px) + 12, divY + 1, static_cast<int>(px + pw) - 12, divY + 1, Color{110, 114, 122, 110});
            if (uiRa2Button({bx, py + 208.f, bw, bh}, "Quit", false, true, 16)) {
                quit = true;
            }
        }
        if (showOptions) {
            DrawRectangle(0, 0, static_cast<int>(sw), static_cast<int>(sh), Color{0, 0, 0, 115});
            const float dw = 520.f, dh = 444.f;
            const float dx = std::floor((sw - dw) * 0.5f), dy = std::floor((sh - dh) * 0.5f);
            drawTiledDialogBg(texDialogPat, {dx, dy, dw, dh});
            if (texWashers.id) DrawTexture(texWashers, static_cast<int>(dx + 12.f), static_cast<int>(dy + 8.f), WHITE);
            if (texBolt.id) {
                DrawTexturePro(texBolt, {0, 0, static_cast<float>(texBolt.width), static_cast<float>(texBolt.height)},
                               {dx + 22.f, dy + 32.f, 24.f, 24.f}, {0, 0}, 0.f, WHITE);
            }
            if (texGear.id) DrawTexture(texGear, static_cast<int>(dx + 28.f), static_cast<int>(dy + 72.f), WHITE);

            DrawRectangleRec({dx + 78.f, dy + 18.f, dw - 94.f, 34.f}, Color{18, 20, 22, 230});
            drawTextOutlined("OPTIONS", static_cast<int>(dx + 88.f), static_cast<int>(dy + 25.f), 20, WHITE);

            auto drawOptTab = [&](Rectangle r, const char* lbl, bool sel, Texture2D tOn, Texture2D tOff) -> bool {
                const bool hov = CheckCollisionPointRec(mouse, r);
                Texture2D tx = sel ? tOn : tOff;
                if (tx.id) {
                    DrawTexturePro(tx, {0, 0, static_cast<float>(tx.width), static_cast<float>(tx.height)},
                                   r, {0, 0}, 0.f, hov ? Color{255, 255, 255, 255} : Color{238, 238, 242, 255});
                    DrawRectangleLinesEx(r, 1.f, sel ? Color{195, 185, 255, 255} : Color{26, 28, 32, 255});
                    if (hov && IsMouseButtonPressed(MOUSE_BUTTON_LEFT)) {
                        playUiClick();
                        return true;
                    }
                    return false;
                }
                return uiRa2Button(r, lbl, sel, true, 16);
            };
            if (drawOptTab({dx + 214.f, dy + 14.f, 100.f, 40.f}, "Video", optionsTab == 0, texOptVidOn, texOptVidOff)) {
                optionsTab = 0; optScreenDrop = optCamDrop = optFpsDrop = optSplitDrop = false;
                stopMusicPreview();
                if (screen != Scr::Match || optionsFromPause) audio.stopAnnouncer();
            }
            if (drawOptTab({dx + 324.f, dy + 14.f, 100.f, 40.f}, "Audio", optionsTab == 1, texOptAudOn, texOptAudOff)) {
                optionsTab = 1; optScreenDrop = optCamDrop = optFpsDrop = optSplitDrop = false;
            }

            const float cx = dx + 92.f, rx = dx + 276.f;
            const Rectangle screenDropRec{rx, dy + 90.f, 198.f, 26.f};
            const Rectangle camDropRec{rx, dy + 232.f, 198.f, 26.f};
            const Rectangle fpsDropRec{rx, dy + 316.f, 198.f, 26.f};
            const Rectangle splitDropRec{rx, dy + 356.f, 198.f, 26.f};
            if (optionsTab == 0) {
                drawTextOutlined("Screen Type", static_cast<int>(cx), static_cast<int>(dy + 94.f), 16, WHITE);
                if (uiDropdownButton(screenDropRec, draftCfg.borderless ? "Borderless" : "Windowed", texDownArrow, optScreenDrop)) {
                    optScreenDrop = !optScreenDrop;
                    optCamDrop = false;
                    optFpsDrop = false;
                    optSplitDrop = false;
                }

                const bool prevBlock = gUiInputBlocked;
                gUiInputBlocked = (optScreenDrop || optCamDrop || optFpsDrop || optSplitDrop);
                drawTextOutlined("Effects", static_cast<int>(cx), static_cast<int>(dy + 144.f), 16, WHITE);
                if (uiRadio({rx, dy + 140.f, 70.f, 26.f}, "Off", !draftCfg.graphicEffects, texRadioOn, texRadioOff, 16))
                    draftCfg.graphicEffects = false;
                if (uiRadio({rx + 96.f, dy + 140.f, 70.f, 26.f}, "On", draftCfg.graphicEffects, texRadioOn, texRadioOff, 16))
                    draftCfg.graphicEffects = true;

                drawTextOutlined("Status Messages", static_cast<int>(cx), static_cast<int>(dy + 188.f), 16, WHITE);
                if (uiRadio({rx, dy + 184.f, 70.f, 26.f}, "Off", !draftCfg.statusMessages, texRadioOn, texRadioOff, 16))
                    draftCfg.statusMessages = false;
                if (uiRadio({rx + 96.f, dy + 184.f, 70.f, 26.f}, "On", draftCfg.statusMessages, texRadioOn, texRadioOff, 16))
                    draftCfg.statusMessages = true;
                gUiInputBlocked = prevBlock;

                drawTextOutlined("Default Camera Type", static_cast<int>(cx), static_cast<int>(dy + 236.f), 16, WHITE);
                if (uiDropdownButton(camDropRec, draftCfg.defaultCamera.c_str(), texDownArrow, optCamDrop)) {
                    optCamDrop = !optCamDrop;
                    optScreenDrop = false;
                    optFpsDrop = false;
                    optSplitDrop = false;
                }

                const bool prevVsBlock = gUiInputBlocked;
                gUiInputBlocked = (optScreenDrop || optCamDrop || optFpsDrop || optSplitDrop);
                drawTextOutlined("VSync", static_cast<int>(cx), static_cast<int>(dy + 280.f), 16, WHITE);
                if (uiRadio({rx, dy + 276.f, 70.f, 26.f}, "Off", !draftCfg.vsync, texRadioOn, texRadioOff, 16))
                    draftCfg.vsync = false;
                if (uiRadio({rx + 96.f, dy + 276.f, 70.f, 26.f}, "On", draftCfg.vsync, texRadioOn, texRadioOff, 16))
                    draftCfg.vsync = true;
                gUiInputBlocked = prevVsBlock;

                const bool prevFpsBlock = gUiInputBlocked;
                gUiInputBlocked = (optScreenDrop || optCamDrop || optSplitDrop);
                drawTextOutlined("Frame Cap", static_cast<int>(cx), static_cast<int>(dy + 320.f), 16, WHITE);
                const char* fpsLabel = (draftCfg.frameCap <= 0)
                    ? "Uncapped"
                    : TextFormat("%d FPS", ra2::RA2Config::normalizeFrameCap(draftCfg.frameCap));
                if (uiDropdownButton(fpsDropRec, fpsLabel, texDownArrow, optFpsDrop)) {
                    optFpsDrop = !optFpsDrop;
                    optScreenDrop = false;
                    optCamDrop = false;
                    optSplitDrop = false;
                }
                gUiInputBlocked = prevFpsBlock;

                const bool prevSplitBlock = gUiInputBlocked;
                gUiInputBlocked = (optScreenDrop || optCamDrop || optFpsDrop);
                drawTextOutlined("Split Screen", static_cast<int>(cx), static_cast<int>(dy + 360.f), 16, WHITE);
                const char* splitOptLbl = ra2::split::splitScreenModeLabel(ra2::split::parseSplitScreenMode(draftCfg.splitScreen));
                if (uiDropdownButton(splitDropRec, splitOptLbl, texDownArrow, optSplitDrop)) {
                    optSplitDrop = !optSplitDrop;
                    optScreenDrop = false;
                    optCamDrop = false;
                    optFpsDrop = false;
                }
                gUiInputBlocked = prevSplitBlock;
            } else {
                drawTextOutlined("Volume:", static_cast<int>(rx - 14.f), static_cast<int>(dy + 66.f), 15, WHITE);

                bool sfxOn = !draftCfg.soundMuted;
                uiCheckbox({cx, dy + 90.f, 155.f, 24.f}, "Sound Effects", sfxOn, texChkOn, texChkOff, 16, false);
                if (sfxOn != !draftCfg.soundMuted) {
                    draftCfg.soundMuted = !sfxOn;
                    applyAudioConfig(draftCfg);
                    if (!draftCfg.soundMuted) playUiClick();
                }
                float sfxU = ra2::RA2Config::dbToSlider01(draftCfg.soundVolumeDb);
                bool sfxRel = false;
                if (uiHorizSlider({rx - 14.f, dy + 88.f, 224.f, 28.f}, sfxU, dragSfxVol, sfxRel, texSlider)) {
                    draftCfg.soundVolumeDb = ra2::RA2Config::slider01ToDb(sfxU);
                    applyAudioConfig(draftCfg);
                }
                if (sfxRel) {
                    playUiClick();
                }

                bool musOn = !draftCfg.musicMuted;
                uiCheckbox({cx, dy + 130.f, 155.f, 24.f}, "Music", musOn, texChkOn, texChkOff, 16);
                if (musOn != !draftCfg.musicMuted) {
                    draftCfg.musicMuted = !musOn;
                    applyAudioConfig(draftCfg);
                    if (draftCfg.musicMuted) stopMusicPreview();
                }
                float musU = ra2::RA2Config::dbToSlider01(draftCfg.musicVolumeDb);
                bool musRel = false;
                if (uiHorizSlider({rx - 14.f, dy + 128.f, 224.f, 28.f}, musU, dragMusVol, musRel, texSlider)) {
                    draftCfg.musicVolumeDb = ra2::RA2Config::slider01ToDb(musU);
                    applyAudioConfig(draftCfg);
                }
                if ((dragMusVol || musRel) && !draftCfg.musicMuted && audio.isEnabled()) {
                    if (audio.playMusic("sounds\\droneloop.wav", kMusicPreviewBaseVol, true)) {
                        musicPreviewActive = true;
                        musicPreviewT = kMusicPreviewHoldSecs + kMusicPreviewFadeSecs;
                    }
                }

                bool crdOn = !draftCfg.crowdMuted;
                uiCheckbox({cx, dy + 170.f, 155.f, 24.f}, "Crowd Noise", crdOn, texChkOn, texChkOff, 16);
                if (crdOn != !draftCfg.crowdMuted) {
                    draftCfg.crowdMuted = !crdOn;
                    applyAudioConfig(draftCfg);
                }
                float crdU = ra2::RA2Config::dbToSlider01(draftCfg.crowdVolumeDb);
                bool crdRel = false;
                if (uiHorizSlider({rx - 14.f, dy + 168.f, 224.f, 28.f}, crdU, dragCrowdVol, crdRel, texSlider)) {
                    draftCfg.crowdVolumeDb = ra2::RA2Config::slider01ToDb(crdU);
                    applyAudioConfig(draftCfg);
                }
                if (crdRel && audio.isEnabled()) {
                    audio.play2D("sounds\\crowd\\med_burstcheer.wav", 0.45f, 1.0f, ra2::audio::AudioBus::Crowd);
                }

                bool annOn = !draftCfg.announcerMuted;
                uiCheckbox({cx, dy + 210.f, 155.f, 24.f}, "Announcer", annOn, texChkOn, texChkOff, 16);
                if (annOn != !draftCfg.announcerMuted) {
                    draftCfg.announcerMuted = !annOn;
                    applyAudioConfig(draftCfg);
                    if (draftCfg.announcerMuted) audio.stopAnnouncer();
                }
                float annU = ra2::RA2Config::dbToSlider01(draftCfg.announcerVolumeDb);
                bool annRel = false;
                if (uiHorizSlider({rx - 14.f, dy + 208.f, 224.f, 28.f}, annU, dragAnnVol, annRel, texSlider)) {
                    draftCfg.announcerVolumeDb = ra2::RA2Config::slider01ToDb(annU);
                    applyAudioConfig(draftCfg);
                }
                if (annRel && !draftCfg.announcerMuted && audio.isEnabled()) {
                    audio.playAnnouncer(pickAudioVariant(ra2::audio::readyLines()), 0.90f);
                }

                drawTextOutlined("Arena Introductions", static_cast<int>(cx), static_cast<int>(dy + 260.f), 16, WHITE);
                if (uiRadio({rx, dy + 256.f, 70.f, 26.f}, "Off", !draftCfg.arenaIntros, texRadioOn, texRadioOff, 16))
                    draftCfg.arenaIntros = false;
                if (uiRadio({rx + 96.f, dy + 256.f, 70.f, 26.f}, "On", draftCfg.arenaIntros, texRadioOn, texRadioOff, 16))
                    draftCfg.arenaIntros = true;
            }

            const bool prevBtnBlock = gUiInputBlocked;
            gUiInputBlocked = (optionsTab == 0 && (optScreenDrop || optCamDrop || optFpsDrop || optSplitDrop));
            if (uiRa2Button({dx + dw - 214.f, dy + dh - 44.f, 96.f, 28.f}, "OK", false, true, 16)) {
                commitOptions();
            }
            if (uiRa2Button({dx + dw - 108.f, dy + dh - 44.f, 96.f, 28.f}, "Cancel", false, true, 16)) {
                cancelOptions();
            }
            gUiInputBlocked = prevBtnBlock;

            if (optionsTab == 0 && optScreenDrop) {
                const Rectangle listRec{screenDropRec.x, screenDropRec.y + screenDropRec.height, screenDropRec.width, 52.f};
                DrawRectangleRec(listRec, Color{10, 12, 16, 252});
                DrawRectangleLinesEx(listRec, 1.f, Color{180, 185, 195, 255});
                static constexpr const char* kScrOpts[2] = {"Windowed", "Borderless"};
                for (int oi = 0; oi < 2; ++oi) {
                    const Rectangle itemRec{listRec.x + 1.f, listRec.y + oi * 25.f + 1.f, listRec.width - 2.f, 24.f};
                    const bool hov = CheckCollisionPointRec(mouse, itemRec);
                    const bool sel = (draftCfg.borderless == (oi == 1));
                    if (hov || sel) DrawRectangleRec(itemRec, hov ? Color{85, 72, 155, 245} : Color{42, 46, 70, 240});
                    DrawText(kScrOpts[oi], static_cast<int>(itemRec.x) + 8, static_cast<int>(itemRec.y) + 4, 15, WHITE);
                    if (hov && IsMouseButtonPressed(MOUSE_BUTTON_LEFT)) {
                        draftCfg.borderless = (oi == 1);
                        optScreenDrop = false;
                        playUiClick();
                    }
                }
            } else if (optionsTab == 0 && optCamDrop) {
                const Rectangle listRec{camDropRec.x, camDropRec.y + camDropRec.height, camDropRec.width, 152.f};
                DrawRectangleRec(listRec, Color{10, 12, 16, 252});
                DrawRectangleLinesEx(listRec, 1.f, Color{180, 185, 195, 255});
                static constexpr const char* kCamOpts[6] = {"orbit", "static", "watch", "driver", "cinematic", "helicopter"};
                for (int ci = 0; ci < 6; ++ci) {
                    const Rectangle itemRec{listRec.x + 1.f, listRec.y + ci * 25.f + 1.f, listRec.width - 2.f, 24.f};
                    const bool hov = CheckCollisionPointRec(mouse, itemRec);
                    const bool sel = (draftCfg.defaultCamera == kCamOpts[ci]);
                    if (hov || sel) DrawRectangleRec(itemRec, hov ? Color{85, 72, 155, 245} : Color{42, 46, 70, 240});
                    DrawText(kCamOpts[ci], static_cast<int>(itemRec.x) + 8, static_cast<int>(itemRec.y) + 4, 15, WHITE);
                    if (hov && IsMouseButtonPressed(MOUSE_BUTTON_LEFT)) {
                        draftCfg.defaultCamera = kCamOpts[ci];
                        optCamDrop = false;
                        playUiClick();
                    }
                }
            } else if (optionsTab == 0 && optFpsDrop) {
                static constexpr int kFpsVals[7] = {0, 60, 120, 144, 240, 360, 480};
                static constexpr const char* kFpsOpts[7] = {"Uncapped", "60 FPS", "120 FPS", "144 FPS", "240 FPS", "360 FPS", "480 FPS"};
                const Rectangle listRec{fpsDropRec.x, fpsDropRec.y + fpsDropRec.height, fpsDropRec.width, 7.f * 25.f + 2.f};
                DrawRectangleRec(listRec, Color{10, 12, 16, 252});
                DrawRectangleLinesEx(listRec, 1.f, Color{180, 185, 195, 255});
                for (int fi = 0; fi < 7; ++fi) {
                    const Rectangle itemRec{listRec.x + 1.f, listRec.y + fi * 25.f + 1.f, listRec.width - 2.f, 24.f};
                    const bool hov = CheckCollisionPointRec(mouse, itemRec);
                    const bool sel = (ra2::RA2Config::normalizeFrameCap(draftCfg.frameCap) == kFpsVals[fi]);
                    if (hov || sel) DrawRectangleRec(itemRec, hov ? Color{85, 72, 155, 245} : Color{42, 46, 70, 240});
                    DrawText(kFpsOpts[fi], static_cast<int>(itemRec.x) + 8, static_cast<int>(itemRec.y) + 4, 15, WHITE);
                    if (hov && IsMouseButtonPressed(MOUSE_BUTTON_LEFT)) {
                        draftCfg.frameCap = kFpsVals[fi];
                        optFpsDrop = false;
                        playUiClick();
                    }
                }
            } else if (optionsTab == 0 && optSplitDrop) {
                static constexpr const char* kSplitVals[3] = {"off", "horizontal", "vertical"};
                static constexpr const char* kSplitOpts[3] = {"Off", "Horizontal", "Vertical"};
                const Rectangle listRec{splitDropRec.x, splitDropRec.y + splitDropRec.height, splitDropRec.width, 3.f * 25.f + 2.f};
                DrawRectangleRec(listRec, Color{10, 12, 16, 252});
                DrawRectangleLinesEx(listRec, 1.f, Color{180, 185, 195, 255});
                for (int si = 0; si < 3; ++si) {
                    const Rectangle itemRec{listRec.x + 1.f, listRec.y + si * 25.f + 1.f, listRec.width - 2.f, 24.f};
                    const bool hov = CheckCollisionPointRec(mouse, itemRec);
                    const bool sel = (ra2::RA2Config::normalizeSplitScreenName(draftCfg.splitScreen) == kSplitVals[si]);
                    if (hov || sel) DrawRectangleRec(itemRec, hov ? Color{85, 72, 155, 245} : Color{42, 46, 70, 240});
                    DrawText(kSplitOpts[si], static_cast<int>(itemRec.x) + 8, static_cast<int>(itemRec.y) + 4, 15, WHITE);
                    if (hov && IsMouseButtonPressed(MOUSE_BUTTON_LEFT)) {
                        draftCfg.splitScreen = kSplitVals[si];
                        optSplitDrop = false;
                        playUiClick();
                    }
                }
            }
        }
        // --- Milestone 6: Team HQ Modals (New/Edit Team, Delete Team, Scrap Bot, Import Bot) ---
        if (!showOptions && teamModal != TeamModalMode::None) {
            DrawRectangle(0, 0, static_cast<int>(sw), static_cast<int>(sh), Color{0, 0, 0, 150});
            const bool modalInputOk = true;
            const bool prevBlocked = gUiInputBlocked;
            gUiInputBlocked = false;
            if (teamModal == TeamModalMode::NewTeam || teamModal == TeamModalMode::EditTeam) {
                const bool isEdit = (teamModal == TeamModalMode::EditTeam);
                const float dw = 560.f, dh = 360.f;
                const Rectangle dlg{(sw - dw) * 0.5f, (sh - dh) * 0.5f, dw, dh};
                drawTiledDialogBg(texMetalDots.id ? texMetalDots : texDialogPat, dlg);
                DrawRectangle(static_cast<int>(dlg.x) + 1, static_cast<int>(dlg.y) + 1,
                              static_cast<int>(dw) - 2, 34, Color{48, 50, 56, 235});
                DrawLine(static_cast<int>(dlg.x) + 1, static_cast<int>(dlg.y) + 35,
                         static_cast<int>(dlg.x + dw) - 1, static_cast<int>(dlg.y) + 35, Color{155, 160, 168, 220});
                const char* mTitle = isEdit ? "Edit Robotics Team" : "New Robotics Team";
                drawTextOutlined(mTitle, static_cast<int>(dlg.x + (dw - MeasureText(mTitle, 20)) * 0.5f),
                                 static_cast<int>(dlg.y + 8.f), 20, WHITE);

                drawTextOutlined("Team Name:", static_cast<int>(dlg.x + 36.f), static_cast<int>(dlg.y + 62.f), 15, WHITE);
                uiTextInput({dlg.x + 146.f, dlg.y + 54.f, 356.f, 32.f}, modalTeamName, activeTextInputId, 1, ra2::kMaxTeamNameLen,
                            "", false, WHITE, 16, modalInputOk);
                {
                    const char* nc = TextFormat("%zu/%d", modalTeamName.size(), ra2::kMaxTeamNameLen);
                    DrawText(nc, static_cast<int>(dlg.x + 506.f), static_cast<int>(dlg.y + 64.f), 12,
                             static_cast<int>(modalTeamName.size()) >= ra2::kMaxTeamNameLen ? GOLD : LIGHTGRAY);
                }

                drawTextOutlined("Team Motto:", static_cast<int>(dlg.x + 36.f), static_cast<int>(dlg.y + 106.f), 15, WHITE);
                uiTextInput({dlg.x + 146.f, dlg.y + 98.f, 356.f, 58.f}, modalTeamMotto, activeTextInputId, 2, ra2::kMaxTeamMottoLen,
                            "", true, WHITE, 15, modalInputOk);
                {
                    const char* mc = TextFormat("%zu/%d", modalTeamMotto.size(), ra2::kMaxTeamMottoLen);
                    DrawText(mc, static_cast<int>(dlg.x + 506.f), static_cast<int>(dlg.y + 140.f), 12,
                             static_cast<int>(modalTeamMotto.size()) >= ra2::kMaxTeamMottoLen ? GOLD : LIGHTGRAY);
                }

                drawTextOutlined("Logo:", static_cast<int>(dlg.x + 36.f), static_cast<int>(dlg.y + 180.f), 15, WHITE);
                const Rectangle lRect{dlg.x + 110.f, dlg.y + 174.f, 240.f, 126.f};
                DrawRectangleRec(lRect, Color{6, 8, 10, 252});
                DrawRectangleLinesEx(lRect, 1.f, Color{165, 170, 178, 240});
                const float lRowH = 22.f;
                const float lTotalH = static_cast<float>(teamLogos.size()) * lRowH;
                if (CheckCollisionPointRec(mouse, lRect)) {
                    modalLogoScroll = std::clamp(modalLogoScroll - wheel * 36.f, 0.f, std::max(0.f, lTotalH - lRect.height + 4.f));
                }
                BeginScissorMode(static_cast<int>(lRect.x) + 1, static_cast<int>(lRect.y) + 1,
                                 static_cast<int>(lRect.width) - 14, static_cast<int>(lRect.height) - 2);
                for (int li = 0; li < static_cast<int>(teamLogos.size()); ++li) {
                    const float ly = lRect.y + 2.f + li * lRowH - modalLogoScroll;
                    if (ly + lRowH < lRect.y || ly > lRect.y + lRect.height) continue;
                    const Rectangle lr{lRect.x + 2.f, ly, lRect.width - 16.f, lRowH - 1.f};
                    const bool sel = (teamLogos[li].filename == modalTeamLogo);
                    const bool hov = CheckCollisionPointRec(mouse, lr) && CheckCollisionPointRec(mouse, lRect);
                    if (sel) DrawRectangleRec(lr, Color{48, 52, 168, 255});
                    else if (hov) DrawRectangleRec(lr, Color{38, 42, 72, 220});
                    DrawText(fitText(teamLogos[li].filename, static_cast<int>(lr.width) - 8, 14).c_str(),
                             static_cast<int>(lr.x + 4.f), static_cast<int>(lr.y + 4.f), 14, WHITE);
                    if (hov && IsMouseButtonPressed(MOUSE_BUTTON_LEFT)) {
                        modalTeamLogo = teamLogos[li].filename;
                        playUiClick();
                    }
                }
                EndScissorMode();
                const float maxLs = std::max(0.f, lTotalH - lRect.height + 4.f);
                if (maxLs > 0.f) {
                    const Rectangle trk{lRect.x + lRect.width - 11.f, lRect.y + 2.f, 8.f, lRect.height - 4.f};
                    const float th = std::max(24.f, trk.height * lRect.height / lTotalH);
                    const float ty = trk.y + (trk.height - th) * (modalLogoScroll / maxLs);
                    DrawRectangleRec(trk, Color{24, 26, 32, 255});
                    DrawRectangleRec({trk.x, ty, trk.width, th}, Color{130, 138, 156, 255});
                }

                const Rectangle lpBox{lRect.x + lRect.width + 32.f, lRect.y, 126.f, 126.f};
                DrawRectangleRec(lpBox, Color{6, 8, 10, 255});
                const std::string prevPath = teamHqStore.resolveLogoPath(modalTeamLogo, assets);
                if (!prevPath.empty()) {
                    Texture2D pt = loadTex(prevPath).tex;
                    if (pt.id) {
                        DrawTexturePro(pt, {0, 0, static_cast<float>(pt.width), static_cast<float>(pt.height)},
                                       lpBox, {0, 0}, 0.f, WHITE);
                    }
                }
                DrawRectangleLinesEx(lpBox, 1.f, Color{185, 190, 198, 255});

                if (uiRa2Button({dlg.x + dw - 210.f, dlg.y + dh - 40.f, 92.f, 26.f}, "OK", false, true, 15)) {
                    if (isEdit) {
                        teamHqStore.editTeam(selectedTeamIdx, modalTeamName, modalTeamMotto, modalTeamLogo);
                        showHqToast("Team updated");
                    } else {
                        selectedTeamIdx = teamHqStore.createTeam(modalTeamName, modalTeamMotto, modalTeamLogo);
                        showHqToast("Team created");
                    }
                    teamModal = TeamModalMode::None;
                    activeTextInputId = -1;
                }
                if (uiRa2Button({dlg.x + dw - 108.f, dlg.y + dh - 40.f, 92.f, 26.f}, "Cancel", false, true, 15)) {
                    teamModal = TeamModalMode::None;
                    activeTextInputId = -1;
                }
            } else if (teamModal == TeamModalMode::DeleteTeam || teamModal == TeamModalMode::ScrapBot) {
                const bool isDelTeam = (teamModal == TeamModalMode::DeleteTeam);
                const float dw = 420.f, dh = 166.f;
                const Rectangle dlg{(sw - dw) * 0.5f, (sh - dh) * 0.5f, dw, dh};
                drawTiledDialogBg(texMetalDots.id ? texMetalDots : texDialogPat, dlg);
                const char* mTitle = isDelTeam ? "Delete Robotics Team?" : "Scrap Robot?";
                drawTextOutlined(mTitle, static_cast<int>(dlg.x + (dw - MeasureText(mTitle, 20)) * 0.5f),
                                 static_cast<int>(dlg.y + 18.f), 20, GOLD);
                const std::string body = isDelTeam
                    ? (selectedTeamIdx >= 0 && selectedTeamIdx < static_cast<int>(teamHqStore.teams().size())
                           ? ("Delete team \"" + teamHqStore.teams()[selectedTeamIdx].name + "\" and all of its bots?")
                           : "Delete selected team?")
                    : ("Remove \"" + (hqSlotViews[hqSelectedSlot].name.empty() ? std::string("this robot") : hqSlotViews[hqSelectedSlot].name) +
                       "\" from slot " + std::to_string(hqSelectedSlot + 1) + "?");
                drawWrappedText(body, {dlg.x + 26.f, dlg.y + 56.f, dw - 52.f, 52.f}, 15, WHITE);
                if (uiRa2Button({dlg.x + dw - 210.f, dlg.y + dh - 42.f, 92.f, 28.f}, isDelTeam ? "Delete" : "Scrap", false, true, 15)) {
                    if (isDelTeam) {
                        teamHqStore.deleteTeam(selectedTeamIdx);
                        if (selectedTeamIdx >= static_cast<int>(teamHqStore.teams().size()))
                            selectedTeamIdx = std::max(0, static_cast<int>(teamHqStore.teams().size()) - 1);
                        showHqToast("Team deleted");
                    } else {
                        teamHqStore.scrapBotSlot(selectedTeamIdx, hqSelectedSlot);
                        refreshHqSlotViews();
                        showHqToast("Robot scrapped");
                    }
                    teamModal = TeamModalMode::None;
                }
                if (uiRa2Button({dlg.x + dw - 108.f, dlg.y + dh - 42.f, 92.f, 28.f}, "Cancel", false, true, 15)) {
                    teamModal = TeamModalMode::None;
                }
            } else if (teamModal == TeamModalMode::ImportBot) {
                const float dw = 588.f, dh = 408.f;
                const Rectangle dlg{(sw - dw) * 0.5f, (sh - dh) * 0.5f, dw, dh};
                drawTiledDialogBg(texMetalDots.id ? texMetalDots : texDialogPat, dlg);
                const char* mTitle = "Import Robot (.bot)";
                drawTextOutlined(mTitle, static_cast<int>(dlg.x + (dw - MeasureText(mTitle, 20)) * 0.5f),
                                 static_cast<int>(dlg.y + 12.f), 20, WHITE);
                const Rectangle lRect{dlg.x + 20.f, dlg.y + 46.f, 344.f, dh - 102.f};
                DrawRectangleRec(lRect, Color{6, 8, 12, 252});
                DrawRectangleLinesEx(lRect, 1.f, Color{155, 160, 168, 240});
                const float rH = 26.f;
                const float totH = static_cast<float>(importCandidates.size()) * rH;
                if (CheckCollisionPointRec(mouse, lRect)) {
                    importListScroll = std::clamp(importListScroll - wheel * 48.f, 0.f, std::max(0.f, totH - lRect.height + 6.f));
                }
                bool doImportNow = false;
                BeginScissorMode(static_cast<int>(lRect.x) + 1, static_cast<int>(lRect.y) + 1,
                                 static_cast<int>(lRect.width) - 14, static_cast<int>(lRect.height) - 2);
                if (importCandidates.empty()) {
                    DrawText("No .bot files in Robot Designs.", static_cast<int>(lRect.x + 12.f), static_cast<int>(lRect.y + 12.f), 14, LIGHTGRAY);
                }
                for (int ii = 0; ii < static_cast<int>(importCandidates.size()); ++ii) {
                    const float iy = lRect.y + 3.f + ii * rH - importListScroll;
                    if (iy + rH < lRect.y || iy > lRect.y + lRect.height) continue;
                    const Rectangle ir{lRect.x + 2.f, iy, lRect.width - 16.f, rH - 2.f};
                    const bool sel = (ii == importSelIdx);
                    const bool hov = CheckCollisionPointRec(mouse, ir) && CheckCollisionPointRec(mouse, lRect);
                    if (sel) DrawRectangleRec(ir, Color{48, 52, 168, 255});
                    else if (hov) DrawRectangleRec(ir, Color{38, 42, 72, 220});
                    const auto& cand = importCandidates[ii];
                    const bool isExp = (cand.source == "Exported");
                    const int srcW = isExp ? (MeasureText(cand.source.c_str(), 11) + 10) : 0;
                    const int maxRowW = static_cast<int>(ir.width) - srcW - 12;
                    if (cand.showFileSuffix) {
                        const std::string suffix = " (" + cand.fileName + ")";
                        const int maxLabelW = std::max(60, maxRowW / 2);
                        const std::string lbl = fitText(cand.label, maxLabelW, 14);
                        const int lblW = MeasureText(lbl.c_str(), 14);
                        DrawText(lbl.c_str(), static_cast<int>(ir.x + 6.f), static_cast<int>(ir.y + 5.f), 14, WHITE);
                        const int remW = maxRowW - lblW;
                        if (remW > 30) {
                            DrawText(fitText(suffix, remW, 12).c_str(),
                                     static_cast<int>(ir.x + 6.f) + lblW, static_cast<int>(ir.y + 6.f), 12,
                                     Color{150, 165, 188, 255});
                        }
                    } else {
                        DrawText(fitText(cand.label, maxRowW, 14).c_str(),
                                 static_cast<int>(ir.x + 6.f), static_cast<int>(ir.y + 5.f), 14, WHITE);
                    }
                    if (isExp) {
                        DrawText(cand.source.c_str(), static_cast<int>(ir.x + ir.width - srcW), static_cast<int>(ir.y + 6.f), 11, SKYBLUE);
                    }
                    if (hov && IsMouseButtonPressed(MOUSE_BUTTON_LEFT)) {
                        const double now = GetTime();
                        playUiClick();
                        if (lastImportClickIdx == ii && (now - lastImportClickT) < 0.35) {
                            importSelIdx = ii;
                            doImportNow = true;
                            lastImportClickIdx = -1;
                        } else {
                            importSelIdx = ii;
                            refreshImportPreview();
                            lastImportClickIdx = ii;
                            lastImportClickT = now;
                        }
                    }
                }
                EndScissorMode();
                const float maxIs = std::max(0.f, totH - lRect.height + 6.f);
                if (maxIs > 0.f) {
                    const Rectangle trk{lRect.x + lRect.width - 11.f, lRect.y + 2.f, 8.f, lRect.height - 4.f};
                    const float th = std::max(26.f, trk.height * lRect.height / totH);
                    const float ty = trk.y + (trk.height - th) * (importListScroll / maxIs);
                    DrawRectangleRec(trk, Color{24, 26, 32, 255});
                    DrawRectangleRec({trk.x, ty, trk.width, th}, Color{130, 138, 156, 255});
                }

                const float pvX = lRect.x + lRect.width + 20.f;
                const float pvSz = 184.f;
                const Rectangle pvBox{pvX, lRect.y, pvSz, pvSz};
                DrawRectangleRec(pvBox, Color{36, 38, 42, 255});
                if (importPreviewTex.id) {
                    DrawTexturePro(importPreviewTex,
                                   {0, 0, static_cast<float>(importPreviewTex.width), static_cast<float>(importPreviewTex.height)},
                                   pvBox, {0, 0}, 0.f, WHITE);
                } else {
                    const char* np = "No Robot Preview";
                    DrawText(np, static_cast<int>(pvBox.x + (pvBox.width - MeasureText(np, 14)) * 0.5f),
                             static_cast<int>(pvBox.y + pvBox.height * 0.46f), 14, Color{170, 174, 182, 225});
                }
                DrawRectangleLinesEx(pvBox, 1.f, Color{155, 160, 168, 240});
                if (importSelIdx >= 0 && importSelIdx < static_cast<int>(importCandidates.size())) {
                    const auto& selC = importCandidates[importSelIdx];
                    drawWrappedText(importPreviewName.empty() ? selC.label : importPreviewName,
                                    {pvX, pvBox.y + pvSz + 10.f, pvSz, 44.f}, 15, WHITE);
                    if (importPreviewCls >= 0) {
                        DrawText(stockWeightName(importPreviewCls), static_cast<int>(pvX), static_cast<int>(pvBox.y + pvSz + 54.f), 13, Color{225, 92, 92, 255});
                    }
                    DrawText(fitText(fs::path(selC.path).filename().string(), static_cast<int>(pvSz), 12).c_str(),
                             static_cast<int>(pvX), static_cast<int>(pvBox.y + pvSz + 74.f), 12, LIGHTGRAY);
                }

                const bool canImport = (importSelIdx >= 0 && importSelIdx < static_cast<int>(importCandidates.size()));
                if (doImportNow || uiRa2Button({dlg.x + dw - 210.f, dlg.y + dh - 42.f, 92.f, 28.f}, "Import", false, canImport, 15)) {
                    if (canImport && teamHqStore.importBotToSlot(selectedTeamIdx, hqSelectedSlot, importCandidates[importSelIdx].path)) {
                        refreshHqSlotViews();
                        showHqToast("Imported: " + importCandidates[importSelIdx].label);
                    } else if (canImport) {
                        showHqToast("Import failed");
                    }
                    clearImportPreview();
                    teamModal = TeamModalMode::None;
                }
                if (uiRa2Button({dlg.x + dw - 108.f, dlg.y + dh - 42.f, 92.f, 28.f}, "Cancel", false, true, 15)) {
                    clearImportPreview();
                    teamModal = TeamModalMode::None;
                }
            }
            gUiInputBlocked = prevBlocked;
        }
        if (hqToastT > 0.f && !hqToastText.empty()) {
            const float a01 = std::min(1.f, hqToastT * 2.f);
            const unsigned char a = static_cast<unsigned char>(a01 * 240.f);
            const int tw = MeasureText(hqToastText.c_str(), 15);
            const Rectangle tb{(sw - tw - 28.f) * 0.5f, sh - 82.f, static_cast<float>(tw + 28), 28.f};
            DrawRectangleRec(tb, Color{18, 22, 30, a});
            DrawRectangleLinesEx(tb, 1.f, Color{140, 190, 255, a});
            DrawText(hqToastText.c_str(), static_cast<int>(tb.x + 14.f), static_cast<int>(tb.y + 6.f), 15, Color{255, 255, 255, a});
        }
        if (ws.cheatFlashT > 0.f) {
            ws.cheatFlashT = std::max(0.f, ws.cheatFlashT - dt);
            const float fa = std::clamp(ws.cheatFlashT / 0.65f, 0.f, 1.f);
            DrawRectangle(0, 0, static_cast<int>(sw), static_cast<int>(sh),
                          Color{255, 255, 255, static_cast<unsigned char>(fa * fa * 255.f)});
        }
        if (menuFadeAlpha > 0.001f) {
            const unsigned char fa = static_cast<unsigned char>(std::clamp(menuFadeAlpha, 0.f, 1.f) * 255.f);
            DrawRectangle(0, 0, static_cast<int>(sw), static_cast<int>(sh), Color{0, 0, 0, fa});
        }
        EndDrawing();
        const double frameWallMs = benchProf.enabled
                                       ? benchDeltaMs(frameWallT0, std::chrono::steady_clock::now())
                                       : static_cast<double>(dt) * 1000.0;
        if (benchProf.enabled && benchHudStarted) {
            benchProf.curHudSwapMs += benchDeltaMs(benchHudT0, std::chrono::steady_clock::now());
        }

        if (benchSecs > 0.f && screen == Scr::Match) {
            if (benchFrames > 0) {
                const double ms = frameWallMs;
                benchElapsed += ms * 0.001;
                if (ms < benchMinMs) benchMinMs = ms;
                if (ms > benchMaxMs) benchMaxMs = ms;
                benchDrawCallsSum += static_cast<std::uint64_t>(frameDrawCalls);
                benchCulledBotsSum += static_cast<std::uint64_t>(frameCulledBots);
                benchProf.commitCur(ms);
            }
            ++benchFrames;
            if (benchElapsed >= static_cast<double>(benchSecs) && benchFrames > 1) {
                const int counted = benchFrames - 1;
                const double invN = 1.0 / static_cast<double>(counted);
                const double avgFps = static_cast<double>(counted) / benchElapsed;
                const double avgMs = (benchElapsed * 1000.0) * invN;
                std::vector<double> sorted = benchProf.frameMsSamples;
                std::sort(sorted.begin(), sorted.end());
                auto pct = [&](double q) {
                    if (sorted.empty()) return 0.0;
                    const size_t idx = std::min(sorted.size() - 1, static_cast<size_t>(std::llround(q * (sorted.size() - 1))));
                    return sorted[idx];
                };
                const size_t worstCnt = std::max<size_t>(1, sorted.size() / 100);
                double worstSum = 0.0;
                for (size_t i = sorted.size() - worstCnt; i < sorted.size(); ++i) worstSum += sorted[i];
                const double low1Fps = (worstSum > 0.0) ? (static_cast<double>(worstCnt) * 1000.0 / worstSum) : 0.0;
                int loadedBots = 0;
                size_t totalBodies = 0;
                for (size_t i = 0; i < slots.size(); ++i) {
                    if (slots[i].loaded) ++loadedBots;
                    if (i < sim.size()) totalBodies += sim[i].simBodies.size();
                }
                const double avgAiSnap = benchProf.sumAiSnapMs * invN;
                const double avgAiThink = benchProf.sumAiThinkMs * invN;
                const double avgAiDrive = benchProf.sumAiDriveMs * invN;
                const double avgPhys = benchProf.sumPhysMs * invN;
                const double avgCfx = benchProf.sumCombatFxMs * invN;
                const double avgRules = benchProf.sumRulesMs * invN;
                const double avgPose = benchProf.sumPoseCullMs * invN;
                const double avgAud = benchProf.sumAudioMs * invN;
                const double avgOpq = benchProf.sumDrawOpaqueMs * invN;
                const double avgTr = benchProf.sumDrawTransMs * invN;
                const double avgHud = benchProf.sumHudSwapMs * invN;
                const double measuredSum = avgAiSnap + avgAiThink + avgAiDrive + avgPhys + avgCfx +
                                           avgRules + avgPose + avgAud + avgOpq + avgTr + avgHud;
                const double avgOther = avgMs - measuredSum;
                const double denom = std::max(0.001, avgMs);
                std::ostringstream rep;
                rep << std::fixed;
                rep.precision(2);
                rep << "[BENCH] arena=" << arenaPath
                    << " loadedBots=" << loadedBots << "/" << slots.size()
                    << " totalBodies=" << totalBodies
                    << " frames=" << counted
                    << " wall=" << benchElapsed << "s"
                    << " avgFps=" << avgFps
                    << " low1Fps=" << low1Fps
                    << " avgMs=" << avgMs
                    << " p50Ms=" << pct(0.50)
                    << " p95Ms=" << pct(0.95)
                    << " p99Ms=" << pct(0.99)
                    << " minMs=" << benchMinMs
                    << " maxMs=" << benchMaxMs
                    << " avgPhysSteps=" << (static_cast<double>(benchProf.sumPhysSteps) * invN)
                    << " avgDrawCalls=" << (benchDrawCallsSum / counted)
                    << " avgCulled=" << (benchCulledBotsSum / counted)
                    << " avgTransItems=" << (benchProf.sumTransItems / counted) << "\n";
                rep << "[BENCH_LOAD] loadBotsMs=" << benchProf.loadBotsMs
                    << " startDropMs=" << benchProf.startDropMs << "\n";
                auto addRow = [&](const char* name, double msVal) {
                    rep << "  " << name << ": " << msVal << " ms (" << (msVal * 100.0 / denom) << "%)\n";
                };
                rep << "[BENCH_PHASES]\n";
                addRow("ai_snap    ", avgAiSnap);
                addRow("ai_think   ", avgAiThink);
                addRow("ai_drive   ", avgAiDrive);
                addRow("physics    ", avgPhys);
                addRow("combat_fx  ", avgCfx);
                addRow("rules      ", avgRules);
                addRow("pose_cull  ", avgPose);
                addRow("audio      ", avgAud);
                addRow("draw_opaque", avgOpq);
                addRow("draw_trans ", avgTr);
                addRow("hud_swap   ", avgHud);
                addRow("other_wait ", avgOther);
                const std::string repStr = rep.str();
                std::fprintf(stderr, "%s", repStr.c_str());
                if (!benchOutPath.empty()) {
                    std::ofstream bf(benchOutPath);
                    if (bf) bf << repStr;
                }
                break;
            }
        }
        if (!shot.empty() && ++frame == 4) {
            if (std::getenv("RA2_DBG") && !slots.empty()) for (GpuPart& g : slots[0].gpu) {
                Vector3 p{g.model.transform.m12, g.model.transform.m13, -g.model.transform.m14};
                Vector2 s = GetWorldToScreen(p, cam);
                std::fprintf(stderr, "SCR (%.2f %.2f %.2f) -> %.0f %.0f vc=%d\n", p.x, p.y, p.z, s.x, s.y, g.model.meshes[0].vertexCount);
            }
            Image img = LoadImageFromScreen();
            ExportImage(img, shot.c_str());
            UnloadImage(img);
            break;
        }
    }
    syncFreeCursor(false);
    clearScriptXtras();
    saveWorkshopOverviewIfDirty();
    clearWorkshopGpu();
    if (ws.viewportRt.id) { UnloadRenderTexture(ws.viewportRt); ws.viewportRt = {}; }
    if (ws.testRt.id) { UnloadRenderTexture(ws.testRt); ws.testRt = {}; ws.testRtW = ws.testRtH = 0; }
    unloadSplitRts();
    stopWorkshopWiringAudio();
    if (ws.sdPreviewRt.id) { UnloadRenderTexture(ws.sdPreviewRt); ws.sdPreviewRt = {}; }
    if (ws.compPreviewRt.id) { UnloadRenderTexture(ws.compPreviewRt); ws.compPreviewRt = {}; }
    for (auto& [k, t] : compPreviewIconCache) {
        if (t.id) UnloadTexture(t);
    }
    for (size_t i = 0; i < armorDefIcons.size(); ++i) {
        if (i < armorDefIconOwned.size() && armorDefIconOwned[i] && armorDefIcons[i].id) {
            UnloadTexture(armorDefIcons[i]);
        }
    }
    armorDefIcons.clear();
    armorDefIconOwned.clear();
    compPreviewIconCache.clear();
    unloadHqSlotThumbs();
    for (auto& [k, t] : gBotThumbs) {
        if (t.id) UnloadTexture(t);
    }
    gBotThumbs.clear();
    sim.clear();
    clearImportPreview();
    gUiAudio = nullptr;
    audio.shutdown();
    CloseWindow();
    return 0;
    } catch (const std::exception& e) {
        reportCaughtException(typeid(e).name(), e.what());
        return 1;
    } catch (...) {
        reportCaughtException("unknown", "non-std::exception");
        return 1;
    }
}
