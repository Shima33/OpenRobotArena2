#pragma once

#include <cstdint>
#include <string>
#include <vector>

#include "core/math.hpp"
#include "formats/bot.hpp"
#include "formats/gmf.hpp"
#include "game/chassis_builder.hpp"
#include "scene/bot_assembly.hpp"

namespace ra2::placer {

enum AttachFlag : std::uint32_t {
    kAttachNone     = 0,
    kAttachBaseF    = 1u << 0,
    kAttachGenericM = 1u << 1,
    kAttachGenericF = 1u << 2,
    kAttachAxleM    = 1u << 3,
    kAttachAxleF    = 1u << 4,
};

struct AttachPointInfo {
    int id = 0;
    std::uint32_t flags = kAttachNone;
    Vec3 localPos{};
    Vec3 localNormal{0.f, 0.f, 1.f};
    Mat4 tm{};
    std::string host;
};

struct HostAttachSlot {
    int parentComp = -1;
    int parentMount = 0;
    Vec3 worldPos{};
    Vec3 worldNormal{0.f, 0.f, 1.f};
    std::uint32_t flags = kAttachNone;
};

struct CandidateAttachPoint {
    int id = 0;
    std::uint32_t flags = kAttachNone;
    Vec3 worldPos{};
    Vec3 worldNormal{0.f, 0.f, 1.f};
    bool isSelectedMount = false;
    bool canHostChild = false;
};

struct Obb {
    Vec3 center{};
    Vec3 axes[3] = {{1, 0, 0}, {0, 1, 0}, {0, 0, 1}};
    Vec3 halfExtents{};
    bool passthru = false;
    bool isMotorAxle = false;
};

struct PlacementValidation {
    bool valid = true;
    std::string alert;
};

inline constexpr float kBaseplateQuat[4] = {0.70710678f, 0.f, 0.f, 0.70710678f};
inline constexpr float kMinBurstStartDeg = 0.f;
inline constexpr float kMaxBurstStartDeg = 360.f;
inline constexpr float kMaxBurstArcDeg   = 180.f;
inline constexpr int   kMaxChainDepth    = 7;
inline constexpr float kMaxRobotMassKg   = 800.f;
inline constexpr const char* kOverweightAlertMsg = "Total mass of robot cannot exceed 800kgs";
inline constexpr const char* kMaxSphereAlertMsg = "Component extends outside the maximum robot size envelope.";

struct MaxSphereBounds {
    bool valid = false;
    Vec3 minPt{-1.514f, 0.023f, -1.920f};
    Vec3 maxPt{ 1.819f, 3.007f,  1.825f};
    float halfExtentXZ = 1.873f;
    float boundingRadiusXZ = 2.507f;
};

MaxSphereBounds loadMaxSphereBounds(const std::string& assetsDir);
int defaultRumbleClearanceTenthsFromMaxSphere(const MaxSphereBounds& ms);

int componentChainDepth(const Bot& bot, int compIdx);

float clampBurstStartDeg(float deg, float stepDeg = ra2::chassis::kAngleLockStepDeg);
float clampBurstEndDeg(float deg, float stepDeg = ra2::chassis::kAngleLockStepDeg);

std::uint32_t parseAttachFlags(const std::string& attachKind);
bool canAttachToChassis(std::uint32_t childFlags, bool componentFreedom = false);
bool attachPointsCompatible(std::uint32_t parentFlags, std::uint32_t childFlags, bool componentFreedom = false);
bool isSelectableChildMount(std::uint32_t flags, bool componentFreedom = false);

std::vector<AttachPointInfo> listAttachPoints(const GmfModel& model);
std::vector<AttachPointInfo> listSelectableAttachPoints(const GmfModel& model, bool componentFreedom = false);
int defaultMountId(const GmfModel& model, bool componentFreedom = false);

BotComponent makeChassisPlacement(const std::string& type,
                                  const std::string& canonicalFile,
                                  int mountId,
                                  Vec3 posXZ,
                                  float heightM,
                                  float angleDeg,
                                  float angleStepDeg = ra2::chassis::kAngleLockStepDeg);

BotComponent makeAttachedPlacement(const std::string& type,
                                   const std::string& canonicalFile,
                                   int parentCompIdx,
                                   int parentMountId,
                                   int mountId,
                                   float angleDeg,
                                   float angleStepDeg = ra2::chassis::kAngleLockStepDeg);

Mat4 computeCandidateWorld(const Bot& bot,
                           const AssembledBot& assembled,
                           const BotComponent& candidate,
                           const GmfModel& candModel,
                           const ComponentCatalog& catalog);

bool isAttachPointOccupied(const Bot& bot, int compIdx, int attachId);

std::vector<HostAttachSlot> findCompatibleHostSlots(const Bot& bot,
                                                    const AssembledBot& assembled,
                                                    std::uint32_t childMountFlags,
                                                    bool componentFreedom = false);

std::vector<CandidateAttachPoint> computeCandidateAttachPoints(
    const GmfModel& candModel,
    const std::string& masterName,
    const Mat4& candWorld,
    int selectedMountId,
    const std::string& hingeHost = {},
    const Mat4& hingeDelta = Mat4{},
    bool componentFreedom = false);

std::vector<Obb> extractComponentObbs(const GmfModel& model,
                                      const Mat4& world,
                                      const PlacedPart* placedPart,
                                      const ComponentStats* stats);

bool rayIntersectsObb(const Vec3& rayOrig, const Vec3& rayDir, const Obb& obb, float& outT);

PlacementValidation validateComponentPlacement(const Bot& bot,
                                               const AssembledBot& assembled,
                                               const BotComponent& candidate,
                                               const GmfModel& candModel,
                                               const ComponentCatalog& catalog,
                                               bool componentFreedom = false,
                                               const MaxSphereBounds* maxSphere = nullptr);

struct MirroredPlacementItem {
    BotComponent comp;
    Mat4 world{};
    PlacementValidation validation{};
};

struct MirroredPlacementGroup {
    std::vector<MirroredPlacementItem> items;
    bool allValid = false;
    std::string alert;
};

Vec3 computeChassisCenterXZ(const Bot& bot);

MirroredPlacementGroup buildAndValidateMirroredPlacement(
    const Bot& bot,
    const AssembledBot& assembled,
    const BotComponent& primary,
    const GmfModel& candModel,
    const ComponentCatalog& catalog,
    bool mirrorX,
    bool mirrorZ,
    float angleStepDeg = ra2::chassis::kAngleLockStepDeg,
    bool componentFreedom = false,
    const MaxSphereBounds* maxSphere = nullptr);

int removeComponentSubtree(Bot& bot, int compIdx);

std::vector<int> collectComponentSubtree(const Bot& bot, int rootCompIdx);

struct ComponentGizmoFrame {
    bool valid = false;
    bool canTranslate = false;
    Vec3 origin{};
    Vec3 rotAxis{0.f, 1.f, 0.f};
    int subtreeCount = 1;
};

ComponentGizmoFrame computeComponentGizmoFrame(const Bot& bot,
                                               const AssembledBot& assembled,
                                               int compIdx,
                                               const ComponentCatalog* catalog = nullptr);

struct SubtreeTransformPreview {
    bool valid = false;
    std::string alert;
    std::vector<int> subtreeIndices;
    std::vector<Mat4> partDeltas;
    Vec3 appliedPosXZ{};
    float appliedHeightM = 0.f;
    float appliedAngleDeg = 0.f;
};

SubtreeTransformPreview computeSubtreeTransformPreview(
    const Bot& bot,
    const AssembledBot& origAssembled,
    int rootCompIdx,
    Vec3 newPosXZ,
    float newHeightM,
    float newAngleDeg,
    const ComponentCatalog& catalog,
    float angleStepDeg = ra2::chassis::kAngleLockStepDeg,
    bool componentFreedom = false,
    const MaxSphereBounds* maxSphere = nullptr);

bool tryTransformComponentSubtree(Bot& bot,
                                  const AssembledBot& origAssembled,
                                  int rootCompIdx,
                                  Vec3 newPosXZ,
                                  float newHeightM,
                                  float newAngleDeg,
                                  const ComponentCatalog& catalog,
                                  float angleStepDeg = ra2::chassis::kAngleLockStepDeg,
                                  std::string* outReason = nullptr,
                                  bool componentFreedom = false,
                                  const MaxSphereBounds* maxSphere = nullptr);

float computeGmfComponentMassKg(const GmfModel& model, const ComponentStats* stats);
float computeBotTotalMassKg(const Bot& bot,
                            const AssembledBot& assembled,
                            const ComponentCatalog& catalog);
bool shouldDrawPlacementDropShadow(const Bot& bot,
                                   const BotComponent& candidate,
                                   float minWorldY = 0.f);

}  // namespace ra2::placer
