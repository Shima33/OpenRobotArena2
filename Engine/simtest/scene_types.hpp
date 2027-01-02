#pragma once
// Shared scene, GPU part, arena, bot, and slot types + loader declarations extracted from simtest/main.cpp.
#include <array>
#include <cstdint>
#include <filesystem>
#include <map>
#include <set>
#include <string>
#include <unordered_map>
#include <vector>

#include "raylib.h"
#include "formats/bot.hpp"
#include "formats/gmf.hpp"
#include "game/ai_data.hpp"
#include "game/combat.hpp"
#include "game/input_router.hpp"
#include "game/weight_class.hpp"
#include "scene/bot_assembly.hpp"
#include "sim/physics_world.hpp"
#include "chassis_decals.hpp"
#include "chassis_deform.hpp"

extern const char* const kVs;
extern const char* const kOpaqueVs;
extern const char* const kFs;

struct GpuPart {
    Model model{};
    Texture2D tex{};
    bool ownsTex = false;
    bool isChassis = false;
    bool isInternalHidden = false;
    bool isCannonBall = false;
    bool translucent = false;
    bool additive = false;
    bool alphaCutout = false;
    bool useEnvMap = false;
    bool useLightmap = false;
    bool useVertexColor = false;
    bool twoSided = false;
    ra2::Vec3 drawCenter{};
    int kind = 0;  // 0 visual, 1 smartzone, 2 wheel grip zone, 3 collision mesh; non-visual kinds only draw in "show meshes" mode
    int comp = 0;          // owning bot component (bots only)
    bool onAxle = false;   // belongs to the moving part of a hinged component (e.g. a motor's axle)
    int steerHub = -1;     // CarSteering hub index (0/1) when component is a Steering unit
    std::string name;
    int zoneIdx = -1;
    int arenaDynBodyIdx = -1;
};

// A convex collision hull of a bot, tagged with what it belongs to so it can be assigned to a physics body.
struct SimHull : ra2::sim::PhysicsWorld::HullPart {
    int comp = 0;
    bool onAxle = false;
    bool isChassis = false;
    int steerHub = -1;
};


bool ieqName(const std::string& a, const std::string& b);
bool isLockedGmfHinge(const ra2::GmfHinge& hg);
bool isWheelInternalHinge(const ra2::GmfHinge& hg, const std::string& contactMesh);
struct AxleDef {
    int comp = 0;
    ra2::sim::V3 point{}, axis{};
    float speed = 0, gain = 0, grip = 1, resistance = 0.2f;
    bool isWheel = false;
    bool freewheel = false;  // a released spin motor coasts instead of holding position (servos hold)
    bool isServo = false;
    bool isBurst = false;
    bool hingeLimited = false;
    bool hingeLocked = false;
    float hingeMinLimit = -3.1415927f;
    float hingeMaxLimit = 3.1415927f;
    float hingeFriction = 0.f;
    bool noWheelSpin = false;
    float wheelAxisSign = 1.f;
    float burstSweep = 0.f;  // signed Jolt target angle (rad) from rest pose 0
    float burstForce = 0.f, burstSpeed = 0.f, burstGain = 0.f;
    bool isSlider = false;
    bool isBurstPiston = false;
    bool isServoPiston = false;
    bool isInvertedThruster = false;
    float stroke = 0.f;      // positive linear stroke (m) along `axis`
    float slideDamp = 0.f;
    bool isSteering = false;
    int steerHub = -1;
    int mountId = -1;
    ra2::sim::V3 steerAxis{0, 1, 0};
    float elecRate = 0.f;
    float airRate = 0.f;
    std::string motorSound;
    std::string fireSound;
    std::vector<int> axleMountIds;  // parentMount IDs on `comp` hosted on the moving axle/shaft body
    std::vector<std::vector<float>> gripHulls;  // wheel kind==2 (contact/traction) hulls in body-local Jolt coords
    bool isAxleMount(int mid) const {
        return std::find(axleMountIds.begin(), axleMountIds.end(), mid) != axleMountIds.end();
    }
};

struct BotZoneDef {
    std::string name;
    int comp = 0;
    std::vector<float> xyz;  // body-local points (draw/physics space, z negated)
    int gpuIdx = -1;
};
// MagicMobility supplies all wheel traction/lateral grip, so driven wheel rigid-body friction stays
// near-zero (sqrt(0.01 * 0.5) ~= 0.07 combined vs 0.274 previously) to avoid a parasitic static
// Coulomb friction wall when fixed-axle tank-drive tires slide sideways during turns.
constexpr float kRolledWheelFriction = 0.01f;
// Stock RA2 HingeController::SetPower (0x004810e0, _DAT_006a69f8 = 40.0f):
// SpinMotor torque limit = gain * 40.0 N*m (40 / 70 of default torqueScale = 70).
constexpr float kMotorPowerFrac = 40.f / 70.f;

// DirectInput scancode (as stored in .bot control bindings) -> raylib key.

int diToRaylib(int sc);
int capturePressedDiKey();
const char* diKeyName(int sc);
Matrix toRaylib(const ra2::Mat4& m);
Mesh newMesh(int triangles);
std::string findTexture(const std::string& bitmap, const std::string& modelDir, const std::string& assets);

struct CachedTex {
    Texture2D tex{};
    bool hasAlpha = false;
    bool hasAnyAlpha = false;
};


extern std::map<std::string, CachedTex> gTextures;
Texture2D textureFromTga(const std::vector<uint8_t>& d, bool forceOpaque, bool* outHasAlpha = nullptr, bool* outAnyAlpha = nullptr);
CachedTex loadTex(const std::string& path);

struct BotEntry {
    std::string path;
    std::string label;
    std::string name;
    int cls = -1;     // stock weight class: 0 light, 1 middle, 2 heavy
    int team = -1;    // stock AI team index, -1 if outside the stock layout
    int bot = -1;
    float massKg = 0.f;
    int tier7 = -1;   // extended mass classification (0..8)
    bool usesCheatbot2 = false;
};


extern ra2::AiData gAi;
extern std::map<int, Texture2D> gLogos;
extern std::unordered_map<std::string, Texture2D> gBotThumbs;

Texture2D logoFor(int team, const std::string& assets);
Texture2D botThumbFor(const std::string& path);
void invalidateBotThumb(const std::string& path);
void drawBotThumbBox(Rectangle r, const std::string& path, Texture2D fallbackTex, bool emptySlot = false);

int readBotClass(const std::filesystem::path& p);
int classOf(const std::string& path);
const char* className(int c);
Color classColor(int c);
Color tier7Color(int t);
int entryClassKey(const BotEntry& b, bool useWeight7);

struct GmfRootMassEntry {
    std::vector<std::pair<std::string, float>> roots;
    float fallbackBodySum = 0.f;
};
GmfRootMassEntry buildGmfRootMassEntry(const ra2::GmfModel& m);
int debugKind(const ra2::GmfModel& model, const ra2::GmfObject& o, const std::string& lname,
              bool arena = false, const std::string& contactMesh = {});
float componentMassCached(const std::string& fullGmfPath, const std::string& masterName,
                          float massOverride, std::map<std::string, GmfRootMassEntry>& cache);
bool isCheatbot2Component(const ra2::ComponentStats* st);
float computeBotMassKg(const std::filesystem::path& botPath, const ra2::ComponentCatalog& catalog, const std::string& assets,
                       std::map<std::string, GmfRootMassEntry>& gmfMassCache, bool* outUsesCheatbot2 = nullptr);
std::string readBotName(const std::filesystem::path& p);
std::vector<BotEntry> scanBotDir(const std::filesystem::path& aiDir, const std::string& assets,
                                 const ra2::ComponentCatalog* catalog = nullptr,
                                 std::unordered_map<std::string, ra2::BotMetaCacheEntry>* metaCache = nullptr,
                                 bool* cacheDirty = nullptr, bool recursive = false);
std::vector<BotEntry> scanAiBots(const std::string& assets, const char* sub = "AI",
                                 const ra2::ComponentCatalog* catalog = nullptr,
                                 std::unordered_map<std::string, ra2::BotMetaCacheEntry>* metaCache = nullptr,
                                 bool* cacheDirty = nullptr);
std::vector<BotEntry> scanArenas(const std::string& arenaPath, const std::string& assets);

void drawTextOutlined(const char* text, int x, int y, int fontSize, Color color);
void unloadGpuParts(std::vector<GpuPart>& gpu);
ra2::Vec3 transformPt(const ra2::Mat4& m, const ra2::Vec3& v);

struct CamTri { ra2::Vec3 a, b, c; bool twoSided = false; };
struct CamMesh { ra2::Vec3 lo, hi; size_t first = 0, count = 0; std::string name; };

void uploadGmfModel(const ra2::GmfModel& model, const std::string& modelDir, const std::string& assets,
                    Shader shader, const ra2::Mat4& worldTm, std::vector<GpuPart>& gpu,
                    float* minY, const ra2::PlacedPart* part,
                    std::vector<float>* colVerts, std::vector<std::uint32_t>* colIdx,
                    std::vector<SimHull>* hulls, bool hullFromVisual,
                    std::vector<CamTri>* camTris, std::vector<CamMesh>* camMeshes,
                    const std::string& extraMovingBody = {},
                    const std::vector<ra2::Mat4>* arenaSpawns = nullptr,
                    const std::string& attachingMesh = {},
                    const std::string& contactMesh = {},
                    std::vector<float>* staticOnlyColVerts = nullptr,
                    std::vector<std::uint32_t>* staticOnlyColIdx = nullptr,
                    const std::set<std::string>* dynBodyNamesLower = nullptr,
                    bool ignoreSelfHinge = false,
                    bool flipHingeMovingBody = false,
                    const std::vector<ra2::GmfVisualInstance>* arenaVisuals = nullptr,
                    const std::vector<int>* arenaBodyToDynIdx = nullptr);

struct ArenaScene {
    struct ArenaZoneDef {
        std::string name;
        int callbackId = -1;
        std::vector<float> xyz;
        int gpuIdx = -1;
    };
    struct StaticCamDef {
        std::string name;
        ra2::Vec3 pos;          // draw space (x, y, -z_ra2)
        float pitch = 0.f; // RA2 pitch (rad, + = look down)
        float yaw = 0.f;   // RA2 yaw (rad)
        float fovDeg = 45.f;
    };
    struct WatchCamDef {
        std::string name;
        ra2::Vec3 pos;          // draw space (x, y, -z_ra2)
        float dNear = 2.f, dFar = 30.f;
        float fovNearDeg = 60.f, fovFarDeg = 30.f;
    };
    struct ArenaDynBodyDef {
        std::string name;
        std::string dispproxy;
        ra2::Mat4 gmfTm{};
        ra2::sim::V3 origin0{};
        float mass = 400.f;
        float friction = 0.4f;
        float restitution = 0.3f;
        bool noCollision = false;
        bool inactive = false;
        bool allowSleeping = false;
        bool hasPivot = false;
        ra2::sim::V3 worldPivot{};
        float dashpotStiffness = 0.f;
        float dashpotDampingRatio = 0.45f;
        std::string obstacleSoundPath;
        std::vector<ra2::sim::PhysicsWorld::HullPart> hulls;
    };
    struct ArenaStaticSubBodyDef {
        std::string name;
        std::vector<float> verts;
        std::vector<std::uint32_t> idx;
    };
    std::string sourcePath;
    std::vector<GpuPart> gpu;
    std::vector<ra2::Mat4> startPoints;
    std::vector<float> startFloorY;
    std::vector<bool> startHasFloor;
    std::vector<ra2::Mat4> stockStartPoints;
    std::vector<float> stockStartFloorY;
    std::vector<bool> stockStartHasFloor;
    std::vector<float> colVerts;           // collision proxies as a triangle soup, in draw space
    std::vector<std::uint32_t> colIdx;
    size_t finiteColVertCount = 0;         // prefix of colVerts excluding synthetic +-200m infinite plane quads
    std::vector<float> staticOnlyColVerts; // static arena subset excluding dynamic arena platforms (e.g. FlexTop)
    std::vector<std::uint32_t> staticOnlyColIdx;
    std::vector<ArenaDynBodyDef> dynBodies;
    std::vector<ArenaStaticSubBodyDef> staticSubBodies;
    std::vector<ra2::GmfHinge> hinges;
    std::vector<ra2::GmfDisabledPair> disabledPairs;
    std::vector<CamTri> camTris;           // opaque visual arena triangles for spring-arm camera raycasting
    std::vector<CamMesh> camMeshes;
    std::vector<ArenaZoneDef> zones;
    std::vector<StaticCamDef> staticCams;
    std::vector<WatchCamDef> watchCams;
    float deathY = -10.f;
    float floorY = 0.f;
    bool hasFloorY = false;
    bool hasExplicitDeathY = false;
    bool hasExplicitCamBlockers = false;
    bool isEnclosedArena = false;
    std::vector<int> opaqueOrder;
};


float raycastCamMeshes(const ArenaScene& arena, Vector3 origin, Vector3 dir, float maxDist,
                       bool ignoreFlatSteps = false);

bool loadArenaScene(const std::string& arenaPath, const std::string& assets, Shader shader, ArenaScene& out);
bool appendArenaObstacleGmf(const std::string& obstaclePath, const std::string& soundPath,
                            const std::string& assets, Shader shader, ArenaScene& out);

struct CompCombatGeom {
    ra2::Vec3 localPos{};
    std::vector<ra2::Vec3> edgeNormals;
};


bool loadBotScene(const std::string& botPath, const ra2::ComponentCatalog& catalog, const std::string& assets,
                  Shader shader, const ArenaScene& arena, int spawnIdx,
                  std::vector<GpuPart>& gpu, ra2::Bot& outBot, float& outChassisHeight, Vector3& outTarget,
                  Vector3& outHalf, float& outYaw, std::vector<SimHull>& outHulls,
                  Vector3& outOrigin, std::vector<AxleDef>& outAxles,
                  std::vector<BotZoneDef>& outZones,
                  std::vector<CompCombatGeom>* outCombatGeom = nullptr,
                  ra2fx::ChassisDeform* outChassisDeform = nullptr,
                  int* outChassisGpuIdx = nullptr,
                  ra2::Mat4* outChassisInvRot = nullptr,
                  ra2::Mat4* outChassisRot = nullptr,
                  ra2fx::ChassisDecals* outChassisDecals = nullptr);

struct Slot {
    int mode = 0;  // 0 empty, 1 random AI bot, 2 chosen bot, 3 custom bot
    std::string path;
    std::string displayName;
    int displayCls = -1;
    int displayTier7 = -1;
    float displayMassKg = 0.f;
    int team = 0;
    bool isAi = true;
    ra2::input::InputSource inputSource = ra2::input::InputSource::AI;
    void setInputSource(ra2::input::InputSource src) {
        inputSource = src;
        isAi = !ra2::input::isHumanSource(src);
    }
    int spawn = 0;
    std::vector<GpuPart> gpu;
    ra2::Bot bot;
    float chassisHeight = 0.5f;
    Vector3 target{0, 0.25f, 0};
    Vector3 half{0.3f, 0.15f, 0.3f};  // chassis bounding half-extents, for the physics drop test
    float yaw = 0.f;
    std::vector<SimHull> hulls;  // body-local convex hulls (draw space)
    std::vector<AxleDef> axles;
    std::vector<BotZoneDef> zones;
    std::vector<CompCombatGeom> compCombatGeom;
    ra2fx::ChassisDeform chassisDeform;
    ra2fx::ChassisDecals chassisDecals;
    int chassisGpuIdx = -1;
    ra2::Mat4 chassisInvRot{};
    ra2::Mat4 chassisRot{};
    Vector3 origin0{0, 0, 0};                             // spawn origin in draw space
    float boundRadius = 1.8f;
    float bodyRadiusXZ = 1.0f;
    bool loaded = false;
};
