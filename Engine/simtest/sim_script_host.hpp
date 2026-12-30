#pragma once
// ArenaScriptHost adapter binding PocketPy arena scripts to PhysicsWorld, AudioEngine, and BotSimState.
#include <filesystem>
#include <memory>
#include <string>
#include <unordered_map>
#include <utility>
#include <vector>

#include "audio/audio_engine.hpp"
#include "game/arena_script.hpp"
#include "sim/physics_world.hpp"
#include "scene_types.hpp"
#include "sim_types.hpp"

struct PendingScriptDmg { int bot = -1, comp = 0; float amt = 0.f; ra2::sim::V3 hit{}; };
struct PendingScriptZap { int bot = -1, arcs = 10; float dur = 3.f; };
struct PendingScriptXtraOp {
    bool isAdd = true;
    std::string tag;
    std::string gmfRelPath;
    std::string materialName;
    std::string soundRelPath;
};
struct ScriptXtraEntry {
    std::string tagLower;
    std::vector<GpuPart> gpu;
};

struct SimArenaScriptHost final : ra2::script::ArenaScriptHost {
    std::unique_ptr<ra2::sim::PhysicsWorld>& physics;
    ArenaScene& arena;
    std::vector<ra2::sim::PhysicsWorld::ZoneId>& arenaZoneIds;
    std::vector<ra2::sim::BodyId>& arenaDynBodies;
    std::vector<ra2::sim::BodyId>& arenaStaticSubBodies;
    ra2::sim::BodyId& arenaStaticBody;
    std::vector<BotSimState>& sim;
    std::vector<Slot>& slots;
    ra2::audio::AudioEngine& audio;
    const std::string& assets;
    const std::filesystem::path& exeDir;
    const MatchType& matchType;
    const bool& matchOver;
    const bool& showControls;
    const bool& showPauseMenu;
    const bool& showOptions;
    const float& matchElapsed;

    std::unordered_map<std::string, ra2::sim::PhysicsWorld::ConstraintId> hingeCache;
    std::vector<std::string> soundTags;
    struct ScriptSfxEntry {
        std::string path;
        bool threeD = false;
        ra2::sim::V3 pos{};
        ra2::audio::AudioEngine::LoopId loopId = ra2::audio::AudioEngine::kInvalidLoop;
        bool active = false;
        float baseGain = 0.55f;
        float fadeMult = 1.0f;
    };
    std::vector<ScriptSfxEntry> scriptSounds;
    bool musicFadingOut = false;
    std::vector<PendingScriptDmg> pendingDmg;
    std::vector<PendingScriptZap> pendingZaps;
    std::vector<PendingScriptXtraOp> pendingXtraOps;
    std::vector<std::pair<int, int>> pendingPts;
    std::vector<int> pendingElims;

    SimArenaScriptHost(std::unique_ptr<ra2::sim::PhysicsWorld>& ph, ArenaScene& ar,
                       std::vector<ra2::sim::PhysicsWorld::ZoneId>& az,
                       std::vector<ra2::sim::BodyId>& ad, std::vector<ra2::sim::BodyId>& asub,
                       ra2::sim::BodyId& asb,
                       std::vector<BotSimState>& sm,
                       std::vector<Slot>& sl, ra2::audio::AudioEngine& au,
                       const std::string& as, const std::filesystem::path& ex, const MatchType& mt,
                       const bool& mo, const bool& sc, const bool& spm, const bool& so,
                       const float& me)
        : physics(ph), arena(ar), arenaZoneIds(az), arenaDynBodies(ad), arenaStaticSubBodies(asub),
          arenaStaticBody(asb), sim(sm), slots(sl),
          audio(au), assets(as), exeDir(ex), matchType(mt), matchOver(mo), showControls(sc),
          showPauseMenu(spm), showOptions(so), matchElapsed(me) {}

    static std::string lowStr(std::string s);
    std::vector<std::string> moduleSearchRoots() const override {
        std::vector<std::string> roots;
        if (!assets.empty()) roots.push_back(assets);
        std::error_code ec;
        for (const std::filesystem::path& cand : {exeDir, exeDir.parent_path(), exeDir.parent_path().parent_path(),
                                     std::filesystem::path(assets).parent_path() / "Robot Arena 2 Decompiled"}) {
            if (!cand.empty() && std::filesystem::is_directory(cand / "Arenas", ec)) {
                const std::string cs = cand.string();
                if (std::find(roots.begin(), roots.end(), cs) == roots.end()) roots.push_back(cs);
            }
        }
        return roots;
    }
    std::string resolveAssetPath(const std::string& relPath) const override;
    ra2::sim::BodyId findArenaBody(const std::string& name) const override;
    void setBodyPinned(ra2::sim::BodyId body, bool pinned) override;
    void setBodyActive(ra2::sim::BodyId body, bool active) override;
    void setBodySubMaterial(ra2::sim::BodyId body, const ra2::sim::PhysicsWorld::ArenaSubMaterial& mat) override;
    int registerSoundTag(const std::string& relPath) override;
    ra2::sim::PhysicsWorld::ConstraintId getOrCreateArenaHinge(const std::string& hingeName) override;
    ra2::sim::PhysicsWorld::ConstraintId createArenaPrismatic(
        const std::string& b1, const std::string& b2,
        ra2::sim::V3 physAxis, float loLimit, float hiLimit, float initOffset) override {
        if (!physics) return -1;
        const ra2::sim::BodyId ba = findArenaBody(b1);
        const ra2::sim::BodyId bb = findArenaBody(b2);
        if (bb == ra2::sim::kInvalidBody || ba == bb) return -1;
        const auto cid = physics->addArenaPrismatic(ba, bb, physAxis, loLimit, hiLimit, initOffset);
        if (cid >= 0 && ba == ra2::sim::kInvalidBody && !b1.empty() &&
            arenaStaticBody != ra2::sim::kInvalidBody) {
            physics->disableBodyPairCollision(arenaStaticBody, bb);
        }
        return cid;
    }
    void setHingePower(ra2::sim::PhysicsWorld::ConstraintId c, float v, float g) override;
    void setHingeDirection(ra2::sim::PhysicsWorld::ConstraintId c, int d) override;
    void setHingeLock(ra2::sim::PhysicsWorld::ConstraintId c, bool l) override;
    void setHingeAutoLocks(ra2::sim::PhysicsWorld::ConstraintId c, bool mn, bool mx) override;
    void setHingeLimits(ra2::sim::PhysicsWorld::ConstraintId c, float lo, float hi) override;
    void applyHingeTorque(ra2::sim::PhysicsWorld::ConstraintId c, float t) override;
    void setPrismaticPower(ra2::sim::PhysicsWorld::ConstraintId c, float v, float g) override;
    void setPrismaticDirection(ra2::sim::PhysicsWorld::ConstraintId c, int d) override;
    void setPrismaticLock(ra2::sim::PhysicsWorld::ConstraintId c, bool l) override;
    void setPrismaticAutoLock(ra2::sim::PhysicsWorld::ConstraintId c, bool a) override;
    void applyPrismaticForce(ra2::sim::PhysicsWorld::ConstraintId c, float f) override;
    void registerZoneCallback(const std::string& zoneName, int callbackId) override;
    void addArenaXtra(const std::string& tag, const std::string& gmfRelPath,
                      const std::string& materialName, const std::string& soundRelPath) override {
        pendingXtraOps.push_back({true, tag, gmfRelPath, materialName, soundRelPath});
    }
    void removeArenaXtra(const std::string& tag) override;
    std::vector<int> getRobotsInZone(const std::string& zoneName) const override {
        if (!physics) return {};
        const std::string ln = lowStr(zoneName);
        std::vector<int> res;
        for (size_t i = 0; i < arena.zones.size() && i < arenaZoneIds.size(); ++i) {
            if (lowStr(arena.zones[i].name) != ln) continue;
            for (int grp : physics->zoneOccupants(arenaZoneIds[i])) {
                if (grp >= 0 && grp < static_cast<int>(sim.size())) {
                    const int oneBased = grp + 1;
                    if (std::find(res.begin(), res.end(), oneBased) == res.end()) res.push_back(oneBased);
                }
            }
        }
        return res;
    }
    std::vector<int> getActivePlayers() const override {
        std::vector<int> res;
        for (size_t i = 0; i < slots.size(); ++i) {
            if (slots[i].loaded) res.push_back(static_cast<int>(i));
        }
        return res;
    }
    bool isMatchOver() const override { return matchOver; }
    bool isMatchPaused() const override { return showControls || showPauseMenu || showOptions; }
    bool isEliminated(int botIdx) const override;
    bool isDefeated(int botIdx) const override { return isEliminated(botIdx); }
    void eliminatePlayer(int botIdx) override;
    void addPoints(int botIdx, int pts) override;
    ra2::sim::V3 getBotLocationPhys(int botIdx) const override;
    float getBotHeadingRad(int botIdx) const override;
    float getBotWeightKg(int botIdx) const override;
    float getBotCompHealthRatio(int botIdx, int compIdx) const override;
    std::string getGameTypeName() const override;
    float getTimeElapsedSec() const override { return matchElapsed; }
    void applyBotDamage(int botIdx, int compIdx, float amount, ra2::sim::V3 physHitPt) override;
    void applyBotForce(int botIdx, ra2::sim::V3 physForce) override;
    void applyBotZap(int botIdx, int arcCount, float durationSec) override;
    bool raycastBots(ra2::sim::V3 physFrom, ra2::sim::V3 physTo,
                     int& outBotIdx, int& outCompIdx, ra2::sim::V3& outPhysPt) const override {
        if (!physics) return false;
        const auto hit = physics->raycastBots(physFrom, physTo);
        if (hit.botSlot < 0) return false;
        outBotIdx = hit.botSlot;
        outCompIdx = hit.compIndex;
        outPhysPt = hit.point;
        return true;
    }
    int createSound(const std::string& relPath, bool threeD, ra2::sim::V3 physPos) override;
    void playSound(int handle) override;
    void loopSound(int handle) override;
    void stopSound(int handle) override;
    void removeSound(int handle) override;
    void fadeInSound(int handle, int volMb, int ms) override;
    void fadeOutSound(int handle, int ms) override;
    void setSoundVolume(int handle, int volMb, int ms) override;
    void updateLoops(bool activeMatch, bool matchOver, bool paused, float timeScale, float dt);
    bool isMusicLoopFading() const { return musicFadingOut; }
    void destroyAll();
};
