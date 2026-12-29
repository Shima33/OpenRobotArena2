#pragma once

#include <memory>
#include <string>
#include <vector>

#include "sim/physics_world.hpp"

namespace ra2::script {

struct ScriptVec3 {
    float x = 0.f, y = 0.f, z = 0.f;  // RA2 right-handed world space (Engine physics/draw uses +x, +y, -z)
};

inline ra2::sim::V3 ra2PointToPhys(ScriptVec3 p) { return {p.x, p.y, -p.z}; }
inline ScriptVec3 physPointToRa2(ra2::sim::V3 p) { return {p.x, p.y, -p.z}; }
// RA2 Havok 1 hinge positive angles/directions follow the left-hand rule around `a`. Combining `-a` with the
// Z-mirror reflection S = diag(1, 1, -1) (axial det(S)*S = diag(-1, -1, 1)) maps a hinge axis into right-handed Jolt as (+x, +y, -z).
inline ra2::sim::V3 ra2AxisToPhys(ScriptVec3 a) { return {a.x, a.y, -a.z}; }

struct ScriptEmitterState {
    int id = 0;
    ScriptVec3 pos{};
    ScriptVec3 vel{};
    ScriptVec3 variance{};
    bool emitting = false;
};

struct ScriptLightningState {
    int id = 0;
    ScriptVec3 start{};
    ScriptVec3 end{};
    bool visible = false;
};

/// Host interface implemented by headless smoke tests and simtest/main.cpp.
/// Coordinates passed across this boundary are in Physics/Draw space unless noted (`ScriptVec3`).
struct ArenaScriptHost {
    virtual ~ArenaScriptHost() = default;

    /// Resolve a relative asset path (e.g. "Arenas/Hazards.py") preferring selected/custom assets over stock fallback.
    virtual std::string resolveAssetPath(const std::string& relPath) const = 0;

    /// Optional extra module search roots (e.g. custom Arenas folder, stock Arenas folder).
    virtual std::vector<std::string> moduleSearchRoots() const = 0;

    // Arena bodies & joints
    virtual ra2::sim::BodyId findArenaBody(const std::string& name) const = 0;
    virtual void setBodyPinned(ra2::sim::BodyId body, bool pinned) = 0;
    virtual void setBodyActive(ra2::sim::BodyId body, bool active) = 0;
    virtual void setBodySubMaterial(ra2::sim::BodyId body, const ra2::sim::PhysicsWorld::ArenaSubMaterial& mat) = 0;
    virtual void setStaticSubMaterial(const ra2::sim::PhysicsWorld::ArenaSubMaterial& mat) { (void)mat; }
    virtual int registerSoundTag(const std::string& relSoundPath) = 0;

    virtual ra2::sim::PhysicsWorld::ConstraintId getOrCreateArenaHinge(const std::string& hingeName) = 0;
    virtual ra2::sim::PhysicsWorld::ConstraintId createArenaPrismatic(
        const std::string& b1, const std::string& b2,
        ra2::sim::V3 physAxis, float loLimit, float hiLimit, float initOffset) = 0;

    // Hinge & Prismatic joint controls
    virtual void setHingePower(ra2::sim::PhysicsWorld::ConstraintId c, float maxVel, float gain) = 0;
    virtual void setHingeDirection(ra2::sim::PhysicsWorld::ConstraintId c, int dir) = 0;
    virtual void setHingeLock(ra2::sim::PhysicsWorld::ConstraintId c, bool lock) = 0;
    virtual void setHingeAutoLocks(ra2::sim::PhysicsWorld::ConstraintId c, bool lockMin, bool lockMax) = 0;
    virtual void setHingeLimits(ra2::sim::PhysicsWorld::ConstraintId c, float loRad, float hiRad) = 0;
    virtual void applyHingeTorque(ra2::sim::PhysicsWorld::ConstraintId c, float torque) = 0;

    virtual void setPrismaticPower(ra2::sim::PhysicsWorld::ConstraintId c, float maxVel, float gain) = 0;
    virtual void setPrismaticDirection(ra2::sim::PhysicsWorld::ConstraintId c, int dir) = 0;
    virtual void setPrismaticLock(ra2::sim::PhysicsWorld::ConstraintId c, bool lock) = 0;
    virtual void setPrismaticAutoLock(ra2::sim::PhysicsWorld::ConstraintId c, bool autoLock) = 0;
    virtual void applyPrismaticForce(ra2::sim::PhysicsWorld::ConstraintId c, float force) = 0;

    // Trigger zones (occupants are returned as 1-based robot IDs matching RA2 GetRobotsInPhantom / ZoneEvent).
    virtual void registerZoneCallback(const std::string& zoneName, int callbackId) = 0;
    virtual std::vector<int> getRobotsInZone(const std::string& zoneName) const = 0;

    // Extra dynamic/visual sub-models added by arena scripts (`AddXtra` / `AddXtraSound` / `RemoveXtra`).
    virtual void addArenaXtra(const std::string& tag, const std::string& gmfRelPath,
                              const std::string& materialName, const std::string& soundRelPath) {
        (void)tag; (void)gmfRelPath; (void)materialName; (void)soundRelPath;
    }
    virtual void removeArenaXtra(const std::string& tag) { (void)tag; }

    // Bot queries & hazard effects (0-based botIdx).
    virtual std::vector<int> getActivePlayers() const = 0;
    virtual bool isMatchOver() const = 0;
    virtual bool isMatchPaused() const = 0;
    virtual bool isEliminated(int botIdx) const = 0;
    virtual bool isDefeated(int botIdx) const = 0;
    virtual void eliminatePlayer(int botIdx) = 0;
    virtual void addPoints(int botIdx, int pts) = 0;
    virtual ra2::sim::V3 getBotLocationPhys(int botIdx) const = 0;
    virtual float getBotHeadingRad(int botIdx) const = 0;
    virtual float getBotWeightKg(int botIdx) const = 0;
    virtual float getBotCompHealthRatio(int botIdx, int compIdx) const = 0;
    virtual std::string getGameTypeName() const = 0;
    virtual float getTimeElapsedSec() const = 0;

    virtual void applyBotDamage(int botIdx, int compIdx, float amount, ra2::sim::V3 physHitPt) = 0;
    virtual void applyBotForce(int botIdx, ra2::sim::V3 physForce) = 0;
    virtual void applyBotZap(int botIdx, int arcCount, float durationSec) = 0;
    virtual bool raycastBots(ra2::sim::V3 physFrom, ra2::sim::V3 physTo,
                             int& outBotIdx, int& outCompIdx, ra2::sim::V3& outPhysPt) const = 0;

    // Script audio hooks
    virtual int createSound(const std::string& relPath, bool threeD, ra2::sim::V3 physPos) = 0;
    virtual void playSound(int handle) = 0;
    virtual void loopSound(int handle) = 0;
    virtual void stopSound(int handle) = 0;
    virtual void removeSound(int handle) = 0;
    virtual void fadeInSound(int handle, int volMb, int ms) = 0;
    virtual void fadeOutSound(int handle, int ms) = 0;
    virtual void setSoundVolume(int handle, int volMb, int ms) = 0;
};

/// Normalize Python 2 arena script source for PocketPy (Python 3 subset).
std::string preprocessPy2To3(const std::string& source);

/// Resolve which top-level Arenas/<module>.py defines the given arena GMF path.
std::string findArenaScriptModule(const std::string& arenaGmfPath,
                                  const std::vector<std::string>& searchRoots);

/// Embedded PocketPy runtime driving one active arena script per match.
class ArenaScriptRuntime {
public:
    ArenaScriptRuntime();
    ~ArenaScriptRuntime();

    ArenaScriptRuntime(const ArenaScriptRuntime&) = delete;
    ArenaScriptRuntime& operator=(const ArenaScriptRuntime&) = delete;

    /// Load & instantiate an arena script module (e.g. "box" from Arenas/box.py).
    /// Returns false if module load/instantiation failed (diagnostic available via lastError()).
    bool loadModule(ArenaScriptHost* host, const std::string& moduleName, bool hazardsEnabled);

    /// Shut down VM & release Python arena instance cleanly.
    void shutdown();

    bool isLoaded() const;
    const std::string& moduleName() const;
    const std::string& lastError() const;

    /// Call `Activate(on)` (typically `true` when fighting starts, `false` when ending).
    bool activate(bool on);

    /// Forward trigger zone event (`direction`: 1=enter, 0=exit, `robotOneBased`: 1..N).
    bool sendZoneEvent(int direction, int callbackId, int robotOneBased, bool hitChassis);

    /// Advance accumulated tick timer and invoke Python `Tick()` every `tickInterval` (default 0.25s).
    bool step(float dtSec);

    /// Force a single immediate `Tick()` call (useful in unit tests).
    bool tickNow();

    int tickCount() const;
    const std::vector<ScriptEmitterState>& emitters() const;
    const std::vector<ScriptLightningState>& lightnings() const;

private:
    struct Impl;
    std::unique_ptr<Impl> m_;
};

}  // namespace ra2::script
