#pragma once
// Shared simulation state types extracted from simtest/main.cpp.
#include <array>
#include <cstdint>
#include <map>
#include <memory>
#include <string>
#include <vector>

#include "raylib.h"
#include "audio/audio_engine.hpp"
#include "game/combat.hpp"
#include "game/input_router.hpp"
#include "sim/physics_world.hpp"
#include "bot_ai.hpp"
#include "scene_types.hpp"

enum class MatchType { Deathmatch, BattleRoyal, TeamMatch, Tabletop, KingOfTheHill, Rumble, Annihilator };
enum class ElimReason { None, Immobile, RingOut, Destroyed };
enum class MatchPhase { Intro, Countdown, Fighting };

struct Drive {
    ra2::sim::PhysicsWorld::ConstraintId hinge = -1;
    ra2::sim::PhysicsWorld::WheelId wheel = -1;
    ra2::sim::PhysicsWorld::BurstId burst = -1;
    ra2::sim::PhysicsWorld::ConstraintId slider = -1;
    ra2::sim::PhysicsWorld::PistonId piston = -1;
    int comp;
    float speed, gain;
    bool freewheel;
    float stroke = 0.f;
    bool isSteering = false;
    int bodyIdx = -1;
    bool detached = false;
    int parentBodyIdx = 0;
    bool isServo = false;
    bool hingeLimited = false;
    bool hingeLocked = false;
    std::string motorSound;
    std::string fireSound;
    float lastThrottle = 0.f;
    std::vector<int> wheelComps;
    ra2::sim::PhysicsWorld::BurstState lastBurstState = ra2::sim::PhysicsWorld::BurstState::Idle;
    ra2::sim::PhysicsWorld::BurstState lastPistonState = ra2::sim::PhysicsWorld::BurstState::Idle;
    ra2::sim::PhysicsWorld::BurstState lastAudioBurstState = ra2::sim::PhysicsWorld::BurstState::Idle;
    ra2::sim::PhysicsWorld::BurstState lastAudioPistonState = ra2::sim::PhysicsWorld::BurstState::Idle;
    struct CompiledLink {
        int sigIdx = -1;
        float sign = 1.f;
        std::uint8_t pairId = 0;
        std::uint8_t role = 0;  // 0:pos(CW/Ext) 1:neg(CCW/Ret) 2:fire 3:fwd 4:back 5:steerLeft 6:steerRight
    };
    std::vector<CompiledLink> compiledLinks;
    int numPairs = 0;
};
struct BotSimState {
    ra2::sim::BodyId dropBody = ra2::sim::kInvalidBody;
    std::vector<ra2::sim::BodyId> simBodies;
    std::vector<int> axleIdx, bodyOfComp;
    std::map<std::pair<int, int>, int> axleMountBody;
    std::map<std::pair<int, int>, int> steerBodyIdx, steerMountBody;
    struct SteerVisualRoll {
        ra2::sim::PhysicsWorld::WheelId wheel = -1;
        int steerComp = -1;
        ra2::sim::V3 pivot{}, axis{};
    };
    std::vector<SteerVisualRoll> steerRolls;
    std::vector<int> partSteerRoll;
    std::vector<Drive> drives;
    std::unique_ptr<botai::Brain> brain;
    std::string spinTrigger = "Spin";
    std::string whipZone;
    bool isPoker = false;
    std::vector<std::string> pokerTriggers;
    int pokerTrigIdx = 0;
    float pokerCooldown = 0.f;
    bool isJudge = false;
    int judgeMotorComp = -1;
    int judgeDriveIdx = -1;
    float judgeTargetJoltAngle = 0.f;
    float judgeTolerance = 3.1415927f / 8.f;
    int judgeReloadDelay = 4;
    int judgeReloadTime = 0;
    float judgeTickAcc = 0.f;
    float judgeHammerCmd = 0.f;
    bool judgeFirePulse = false;
    int judgeTrigIdx = 0;
    float judgeBetaForce = 0.f;
    std::vector<int> judgeHammerCtrlIdxs;
    std::vector<int> judgeFireCtrlIdxs;
    std::vector<int> judgeZoneIdxs;
    bool invertReverseSpin = false;
    std::vector<int> ctrlAlwaysOnIdxs;
    bool isTurret = false;
    bool turretRequiresZone = false;
    int turretDriveIdx = -1;
    float turretServoRange = 14.f;
    float turretDelta = 0.2f;
    float turretServoNose = 1.0f;
    bool turretMayFire = true;
    float turretAxisYSign = 1.f;
    float turretCmdSign = 1.f;
    std::vector<int> turretServoCtrlIdxs, turretFireCtrlIdxs, turretZoneIdxs;
    std::vector<ra2::sim::PhysicsWorld::ZoneId> botZoneIds;
    float immobileT = 0.f, immobileR = 0.f, turned = 0.f;
    bool invertible = false;
    Vector3 anchor{};
    bool anchorSet = false;
    bool eliminated = false;
    float elimAge = 0.f;
    ElimReason elimReason = ElimReason::None;
    std::vector<int> writeOff;
    int kothPoints = 0;
    ra2::combat::BotCombatState combat;
    std::vector<int> hullBodyIdx;
    float minChildMass = 1.f;
    std::vector<float> minBodyMass;
    bool prevWhipping = false;
    float prevTurn = 0.f;
    bool prevInZone = false;
    float lastImpactSfxT = -1.f;
    float lastChassisSfxT = -1.f;
    float lastBumpSfxT = -1.f;
    int lastImmobileBeepSec = -1;
    // Precomputed AI & control bindings (zero per-tick heap allocations / string scans)
    bool aiInitialized = false;
    bool hasAiDrive = false;
    float nfx = 0.f, nfz = -1.f;
    float driveSign = 1.f, steerSign = 1.f;
    int sigSize = 65;
    std::vector<int> ctrlFwdIdxs, ctrlTurnIdxs, ctrlFireIdxs, ctrlSpinIdxs, ctrlSrimechIdxs, ctrlWhipIdxs;
    bool isGrabber = false;
    std::string grabZone;
    float grabOpenVal = 1.0f;
    float grabCloseVal = -1.0f;
    std::vector<int> ctrlGrabIdxs;
    struct AiZoneRuleState {
        std::vector<int> zoneIdxs;
        std::vector<int> ctrlIdxs;
        float reloadSecs = 0.f;
        float cooldown = 0.f;
        int rrIdx = 0;
    };
    std::vector<AiZoneRuleState> aiZoneRules;
    struct AiFireLink {
        int comp = -1;
        int idx = -1;
        int trigOrder = -1;
        bool hasMatchingZone = false;
        bool isSrimechOnly = false;
        std::vector<int> zoneIdxs;
    };
    std::vector<AiFireLink> aiFireLinks;
    std::vector<float> cmdSignals;
    std::map<int, bool> switchStates;
    ra2::input::GamepadBotMap gamepadMap;
    std::uint32_t aiRngState = 1u;
    // Precomputed render grouping & per-frame body transforms (M3/M4-safe: parts stay independent)
    std::vector<int> partBodyIdx;
    std::vector<std::vector<int>> opaqueByBody;
    struct OpaqueBodyBatch {
        Mesh mesh{};
        unsigned int texId = 0;
        unsigned int lmTexId = 0;
        bool useEnvMap = false;
        bool useLightmap = false;
        bool useVertexColor = true;
        bool twoSided = false;
        bool alphaCutout = false;
        std::uint64_t sortKey = 0;
        OpaqueBodyBatch() = default;
        OpaqueBodyBatch(const OpaqueBodyBatch&) = delete;
        OpaqueBodyBatch& operator=(const OpaqueBodyBatch&) = delete;
        OpaqueBodyBatch(OpaqueBodyBatch&& o) noexcept
            : mesh(o.mesh), texId(o.texId), lmTexId(o.lmTexId),
              useEnvMap(o.useEnvMap), useLightmap(o.useLightmap),
              useVertexColor(o.useVertexColor), twoSided(o.twoSided),
              alphaCutout(o.alphaCutout), sortKey(o.sortKey) {
            o.mesh = {};
        }
        OpaqueBodyBatch& operator=(OpaqueBodyBatch&& o) noexcept {
            if (this != &o) {
                if (mesh.vaoId != 0) UnloadMesh(mesh);
                mesh = o.mesh;
                texId = o.texId;
                lmTexId = o.lmTexId;
                useEnvMap = o.useEnvMap;
                useLightmap = o.useLightmap;
                useVertexColor = o.useVertexColor;
                twoSided = o.twoSided;
                alphaCutout = o.alphaCutout;
                sortKey = o.sortKey;
                o.mesh = {};
            }
            return *this;
        }
        ~OpaqueBodyBatch() {
            if (mesh.vaoId != 0) UnloadMesh(mesh);
        }
    };
    std::vector<std::vector<OpaqueBodyBatch>> opaqueBatches;
    std::vector<std::vector<int>> opaqueUnmergedByBody;
    std::vector<std::array<float, 16>> bodyMatrices;
    std::vector<bool> bodyValid;
    bool visible = true;
    // Cheatbot2 runtime actuator states (Cannon, Flamethrower, Hovercraft, Magnet)
    struct CannonState {
        int comp = -1;
        int bodyIdx = 0;
        int ballGpuIdx = -1;
        ra2::sim::V3 localMuzzle{};
        ra2::sim::V3 localDir{0.f, 0.f, 1.f};
        float airRate = 100.f;
        std::string fireSound;
        std::vector<Drive::CompiledLink> compiledLinks;
        ra2::sim::BodyId projBody = ra2::sim::kInvalidBody;
        float projAge = 0.f;
        float cooldown = 0.f;
        float airDrainT = 0.f;
        bool fireCmd = false;
        bool prevFire = false;
        bool detached = false;
    };
    struct FlamerState {
        int comp = -1;
        int bodyIdx = 0;
        ra2::sim::V3 localNozzle{};
        ra2::sim::V3 localDir{0.f, 0.f, 1.f};
        float airRate = 100.f;
        float elecRate = 100.f;
        std::string fireSound;
        std::vector<Drive::CompiledLink> compiledLinks;
        float cmdMag = 0.f;
        float emitAcc = 0.f;
        float dmgAcc = 0.f;
        ra2::audio::AudioEngine::LoopId loopId = ra2::audio::AudioEngine::kInvalidLoop;
        bool detached = false;
    };
    struct HoverState {
        int comp = -1;
        int bodyIdx = 0;
        ra2::sim::PhysicsWorld::HovercraftId hoverId = -1;
        std::string fireSound;
        std::vector<Drive::CompiledLink> compiledLinks;
        ra2::sim::V3 localFwd{0.f, 0.f, 1.f};
        float fwd = 0.f;
        float turn = 0.f;
        ra2::audio::AudioEngine::LoopId loopId = ra2::audio::AudioEngine::kInvalidLoop;
        bool detached = false;
    };
    struct MagnetState {
        int comp = -1;
        int bodyIdx = 0;
        ra2::sim::V3 localPos{};
        ra2::sim::V3 localAxis{0.f, 0.f, 1.f};
        ra2::sim::PhysicsWorld::MagnetId magnetId = -1;
        std::string fireSound;
        std::vector<Drive::CompiledLink> compiledLinks;
        float strength = 0.f;
        float sparkAcc = 0.f;
        ra2::audio::AudioEngine::LoopId loopId = ra2::audio::AudioEngine::kInvalidLoop;
        bool detached = false;
    };
    std::vector<CannonState> cannons;
    std::vector<FlamerState> flamers;
    std::vector<HoverState> hovers;
    std::vector<MagnetState> magnets;
    bool hasAnyCheatbotActuator() const {
        return !cannons.empty() || !flamers.empty() || !hovers.empty() || !magnets.empty();
    }
};

struct DebrisPartRef {
    int slotIdx = -1;
    int gpuIdx = -1;
    std::array<float, 16> relMat{};
};
struct DebrisBody {
    ra2::sim::BodyId body = ra2::sim::kInvalidBody;
    float boundRadius = 1.0f;
    std::vector<DebrisPartRef> parts;
};

struct BotSnap {
    float px = 0.f, py = 0.f, pz = 0.f;
    float vx = 0.f, vy = 0.f, vz = 0.f;
    float wx = 0.f, wy = 0.f, wz = 0.f;
    float qx = 0.f, qy = 0.f, qz = 0.f, qw = 1.f;
    float immobileT = 0.f;
    float radius = 1.0f;
    bool valid = false, eliminated = false, isHuman = false;
    int team = 0;
};

struct TransRenderItem {
    const GpuPart* g = nullptr;
    int slotIdx = -1;
    int debrisIdx = -1;
    int debrisPartIdx = -1;
    float camDistSq = 0.f;
};

struct OpaqueDrawCmd {
    std::uint64_t sortKey = 0;
    const Mesh* mesh = nullptr;
    Matrix matModel{};
    unsigned int texId = 0;
    unsigned int lmTexId = 0;
    Color diffuse = WHITE;
    bool useEnvMap = false;
    bool useLightmap = false;
    bool useVertexColor = false;
    bool twoSided = false;
    bool alphaCutout = false;
};
