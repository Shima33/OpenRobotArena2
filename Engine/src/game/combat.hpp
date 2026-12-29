#pragma once

#include <algorithm>
#include <functional>
#include <vector>

#include "scene/bot_assembly.hpp"

namespace ra2::combat {

// Ghidra-verified constants (Robot Arena 2.exe)
constexpr float kMinDamageThreshold = 10.0f;         // FUN_00417330 (_DAT_006a83b0)
constexpr float kChassisCritDamageThreshold = 40.0f; // 0x0044f370 -> FUN_004df120 (_DAT_006a69f8)
constexpr int kChassisDestroyCritHits = 3;           // FUN_004df120 -> FUN_00417cc0
constexpr float kInternalSpillRadius = 1.0f;         // FUN_004e2540
constexpr float kTrafficBlinkYellowPeriod = 0.4f;    // FUN_004b3640 (0x3ecccccd)
constexpr float kTrafficBlinkRedPeriod = 0.2f;       // FUN_004b3640 (0x3e4ccccd)
// External component fracture tuning: stock RA2 (FUN_0045f2b0) checks curHp <= 0.0f and dmg > fracture.
// Tuned ~25% easier (<= 25% remaining HP post-hit and dmg > 0.75 * fracture) while keeping match points unchanged.
constexpr float kFractureHpRatio = 0.25f;
constexpr float kFractureDmgMult = 0.75f;

// Ghidra-verified FUN_0045fa90: degrades component performance linearly from 1.0 at full HP to 0.5 at <= 0 HP.
inline float scaleByHp(float curHp, float maxHp) {
    if (curHp <= 0.f) return 0.5f;
    return 0.5f + 0.5f * std::clamp(curHp / std::max(1.f, maxHp), 0.f, 1.f);
}

struct CompCombatState {
    bool isChassis = false;
    int mountZone = 0;  // 0 = chassis, 1 = internal (parent <= 0), 2 = external (parent > 0)
    float maxHp = 400.f;
    float curHp = 400.f;
    float fracture = 0.f;
    bool damageable = true;
    MaterialKind material = MaterialKind::Metal;
    float damageScale = 0.1f;
    float piercing = 0.f;
    float concussion = 1.f;
    bool normalBothSides = true;
    std::string decalFile;
    float decalSx = 0.f, decalSy = 0.f;
    std::vector<std::string> damageSounds;
    std::vector<Vec3> bodyEdgeNormals;  // unit edge normals in body-local physics space
    Vec3 bodyLocalPos{};                // component origin offset in body-local physics space
    int detachState = 0;                // 0 = attached (reserved for Phase 4 detachment)
    bool smoking = false;               // true once <= 50% HP while attached (FUN_0048e0d0 / FUN_004f6dd0)

    float hpScale() const { return detachState != 0 ? 0.f : scaleByHp(curHp, maxHp); }
};

struct BotCombatState {
    std::vector<CompCombatState> comps;
    int critHits = 0;  // 0, 1 (yellow), 2 (red), >=3 (destroyed)
    bool destroyed = false;
    float matchPointsAccum = 0.f;
    float trafficBlinkT = 0.f;
    float alertBlinkT = 0.f;
    bool alertVisible = true;

    float chassisHp() const { return comps.empty() ? 0.f : comps[0].curHp; }
    float chassisMaxHp() const { return comps.empty() ? 100.f : comps[0].maxHp; }
    float armorFrac() const { return std::clamp(chassisHp() / std::max(1.f, chassisMaxHp()), 0.f, 1.f); }
    int matchPoints() const { return static_cast<int>(matchPointsAccum); }
    bool showArmorAlert(bool eliminated) const {
        return !eliminated && armorFrac() < 0.5f && alertVisible;
    }
    void stepHudBlinks(float dt, bool eliminated) {
        if (eliminated || dt <= 0.f) return;
        trafficBlinkT += dt;
        const float af = armorFrac();
        if (af >= 0.5f) {
            alertVisible = true;
            alertBlinkT = 0.f;
            return;
        }
        const float period = std::max(0.1f, alertVisible ? (af * 0.5f) : (af * 2.0f));
        alertBlinkT += dt;
        while (alertBlinkT >= period) {
            alertBlinkT -= period;
            alertVisible = !alertVisible;
        }
    }
    float compHpScale(int compIdx) const {
        if (compIdx < 0 || compIdx >= static_cast<int>(comps.size())) return 1.f;
        return comps[compIdx].hpScale();
    }
};

struct AttackerSpec {
    MaterialKind material = MaterialKind::Metal;
    float damageScale = 0.1f;
    float piercing = 0.f;
    float concussion = 1.f;
    bool normalBothSides = true;
    const std::vector<Vec3>* bodyEdgeNormals = nullptr;

    static AttackerSpec arenium() {
        AttackerSpec a;
        a.material = MaterialKind::Arenium;
        a.damageScale = 0.5f;
        a.piercing = 0.f;
        a.concussion = 1.f;
        a.normalBothSides = true;
        a.bodyEdgeNormals = nullptr;
        return a;
    }

    static AttackerSpec fromComp(const CompCombatState& c) {
        AttackerSpec a;
        a.material = c.material;
        a.damageScale = c.damageScale;
        a.piercing = c.piercing;
        a.concussion = c.concussion;
        a.normalBothSides = c.normalBothSides;
        a.bodyEdgeNormals = c.bodyEdgeNormals.empty() ? nullptr : &c.bodyEdgeNormals;
        return a;
    }
};

struct DamageResult {
    float appliedDmg = 0.f;
    bool critTriggered = false;
    bool destroyedNow = false;
    int internalSpillHits = 0;
    int fracturedComp = -1;
};

// Rotates a vector by unit quaternion q = {x, y, z, w}.
Vec3 rotateByQuat(const float q[4], Vec3 v);
// Rotates a vector by the inverse/conjugate of unit quaternion q = {x, y, z, w}.
Vec3 rotateByQuatInv(const float q[4], Vec3 v);

// Evaluates FUN_00489470 + Weapon::vt[6] (0x005032f0) unidirectional impact damage.
float computeImpactDamage(const AttackerSpec& atk, MaterialKind targetMat,
                          float closingSpeed, float impulseJ,
                          Vec3 worldNormalAtkToTarget, const float atkBodyQuat[4]);

// Evaluates FUN_00417330 (>= 10.0f gate) + Chassis::TakeDamage (0x0044f370, spill & critHits)
// or Component::TakeDamage (FUN_0045f2b0, 5-condition fracture, damageability gate & clamped HP).
DamageResult applyDamageToBot(BotCombatState& targetBot, int targetCompIdx, float dmg,
                              Vec3 impactWorldPos, const std::function<Vec3(int)>& compWorldPosFn,
                              bool allowFracture = true);

// Marks `rootCompIdx` (detachState=1) and all attached descendants (detachState=2), clears their
// `smoking` flag, and returns all detached component indices (root first). Returns empty if already detached.
std::vector<int> detachSubtree(const Bot& bot, BotCombatState& state, int rootCompIdx);

}  // namespace ra2::combat
