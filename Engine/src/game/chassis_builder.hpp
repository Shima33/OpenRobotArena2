#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <string>
#include <string_view>
#include <vector>

#include "formats/bot.hpp"

namespace ra2::chassis {

// Calibration verified from stock tinybot (Team3/Bot4.bot) and giantbot (Team3/Bot5.bot).
// Strictly enforced in the Workshop Structure Design builder — never when loading roster .bot files.
inline constexpr float kBpMin = 0.f;
inline constexpr float kBpMax = 1000.f;
inline constexpr float kBpCenter = 500.f;
inline constexpr float kBpSnap = 50.f;
inline constexpr float kBpToMeters = 0.0022f;

inline constexpr float kMinSpanBp = 100.f;
inline constexpr float kMaxSpanBp = 1000.f;
inline constexpr float kMinCircleRadiusBp = 200.f;
inline constexpr float kMaxCircleRadiusBp = 500.f;
inline constexpr float kMinHeightM = 0.338182f;
inline constexpr float kMaxHeightM = 1.32f;
inline constexpr float kDefaultHeightM = 0.55f;

inline constexpr int kMinCircleSegments = 8;
inline constexpr int kMaxCircleSegments = 15;
inline constexpr int kMaxOutlineVerts = 15;
inline constexpr float kMinPointClearanceBp = 100.f;
inline constexpr float kMaxSideEdgeBendDeg = 30.f;
inline constexpr float kAngleLockStepDeg = 10.f;
inline constexpr float kFreeAngleStepDeg = 1.f;
inline constexpr float kMinOutlineAreaBp2 = 4000.f;

inline Vec3 bpToWorld(const BotPoint2& p, float yM) {
    return {(p.x - kBpCenter) * kBpToMeters, yM, (kBpCenter - p.y) * kBpToMeters};
}

inline float snapBp(float v) {
    return std::clamp(std::round(v / kBpSnap) * kBpSnap, kBpMin, kBpMax);
}

inline float snapAngleDeg(float deg, float stepDeg = kAngleLockStepDeg) {
    if (stepDeg <= 0.f) return deg;
    return std::round(deg / stepDeg) * stepDeg;
}

inline float snapHeadingRad(float rad, float stepDeg = kAngleLockStepDeg) {
    constexpr float kPi = 3.14159265358979323846f;
    float deg = rad * (180.f / kPi);
    deg = std::clamp(snapAngleDeg(deg, stepDeg), 0.f, 360.f);
    return deg * (kPi / 180.f);
}

std::vector<BotPoint2> makeRectangleOutline(float lengthBp, float widthBp);
std::vector<BotPoint2> makeCircleOutline(float radiusBp, int segments = 0);

bool validateOutline(const std::vector<BotPoint2>& pts, std::string* outReason = nullptr);
bool validateOutlinePair(const std::vector<BotPoint2>& bottomBp,
                         const std::vector<BotPoint2>& topBp,
                         std::string* outReason = nullptr);
bool canPlaceFreeformPoint(const std::vector<BotPoint2>& pts,
                           const BotPoint2& cand,
                           std::string* outReason = nullptr);
bool canCloseFreeformOutline(const std::vector<BotPoint2>& pts,
                             std::string* outReason = nullptr);
BotPoint2 clampDragPoint(const std::vector<BotPoint2>& poly,
                         int vertIdx,
                         const BotPoint2& target,
                         bool snap,
                         const std::vector<BotPoint2>* pairedBottomForStep2,
                         bool& outBlocked,
                         std::string* outReason = nullptr);
BotPoint2 clampDragBasePoint(const std::vector<BotPoint2>& bottomBp,
                             const std::vector<BotPoint2>& topBp,
                             int vertIdx,
                             const BotPoint2& target,
                             bool snap,
                             std::vector<BotPoint2>& outTopBp,
                             bool& outBlocked,
                             std::string* outReason = nullptr);
bool trySetOutlinePoint(std::vector<BotPoint2>& bottomBp,
                        std::vector<BotPoint2>& topBp,
                        bool closed,
                        bool isStep2,
                        int vertIdx,
                        const BotPoint2& target,
                        std::string* outReason = nullptr);
void normalizeWindingPair(std::vector<BotPoint2>& bottomBp, std::vector<BotPoint2>& topBp);

struct BuiltChassis {
    std::vector<BotPoint2> bottomBp;
    std::vector<BotPoint2> topBp;
    float heightM = kDefaultHeightM;
    BotMesh mesh;
    float surfaceArea = 0.f;
    std::vector<std::vector<BotPoint2>> uvPolys;
    std::vector<std::array<int, 5>> uvRects;
    std::vector<std::array<int, 4>> faceGroups;
    std::vector<std::vector<int>> cornerGroups;
};

bool buildChassisGeometry(const std::vector<BotPoint2>& bottomBp,
                          const std::vector<BotPoint2>& topBp,
                          float heightM,
                          BuiltChassis& out,
                          std::string* outError = nullptr);

struct ArmorDefinition {
    std::string name;
    std::string description;
    std::string iconRel;      // normalized forward slashes, relative to UI/ (e.g. "botlab/armor_plastic10.tga")
    int id = 1;               // 0=Plastic, 1=Aluminum, 2=Steel, 3=Titanium
    float weight = 12.f;      // kg/m^2
    float extra0 = 0.f;
    float extra1 = 0.f;
    float strength = 100.f;   // HP/m^2 written to .bot tuple[3]
};

std::vector<ArmorDefinition> defaultArmorDefinitions();
std::vector<ArmorDefinition> parseArmorDefinitions(std::string_view text);
std::vector<ArmorDefinition> loadArmorDefinitions(const std::string& assetsRoot);

std::vector<uint8_t> makeDefaultWhiteChassisSkinTga();
std::vector<uint8_t> loadBmpToChassisSkinTga(const std::string& bmpPath);

}  // namespace ra2::chassis
