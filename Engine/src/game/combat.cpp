#include "game/combat.hpp"

#include <cmath>

namespace ra2::combat {

Vec3 rotateByQuat(const float q[4], Vec3 v) {
    const float qx = q[0], qy = q[1], qz = q[2], qw = q[3];
    // t = 2 * cross(q.xyz, v)
    const float tx = 2.f * (qy * v.z - qz * v.y);
    const float ty = 2.f * (qz * v.x - qx * v.z);
    const float tz = 2.f * (qx * v.y - qy * v.x);
    return {
        v.x + qw * tx + (qy * tz - qz * ty),
        v.y + qw * ty + (qz * tx - qx * tz),
        v.z + qw * tz + (qx * ty - qy * tx),
    };
}

Vec3 rotateByQuatInv(const float q[4], Vec3 v) {
    const float qInv[4] = {-q[0], -q[1], -q[2], q[3]};
    return rotateByQuat(qInv, v);
}

float computeImpactDamage(const AttackerSpec& atk, MaterialKind targetMat,
                          float closingSpeed, float impulseJ,
                          Vec3 worldNormalAtkToTarget, const float atkBodyQuat[4]) {
    if (targetMat == MaterialKind::Arenium) return 0.f;
    if (atk.material == MaterialKind::Arenium && targetMat == MaterialKind::Rubber) return 0.f;

    float baseDmg = (10.f * atk.piercing * closingSpeed + atk.concussion * impulseJ) * atk.damageScale;
    if (baseDmg <= 0.f) return 0.f;

    if (atk.bodyEdgeNormals && !atk.bodyEdgeNormals->empty()) {
        Vec3 localN = rotateByQuatInv(atkBodyQuat, worldNormalAtkToTarget);
        const float len = std::sqrt(localN.x * localN.x + localN.y * localN.y + localN.z * localN.z);
        if (len > 1e-6f) {
            localN = {localN.x / len, localN.y / len, localN.z / len};
        }
        float dotSum = 0.f;
        for (const Vec3& en : *atk.bodyEdgeNormals) {
            const float d = localN.x * en.x + localN.y * en.y + localN.z * en.z;
            dotSum += atk.normalBothSides ? std::fabs(d) : std::max(0.f, d);
        }
        baseDmg *= std::min(dotSum, 1.0f);
    }
    return baseDmg;
}

DamageResult applyDamageToBot(BotCombatState& targetBot, int targetCompIdx, float dmg,
                              Vec3 impactWorldPos, const std::function<Vec3(int)>& compWorldPosFn,
                              bool allowFracture) {
    DamageResult res{};
    if (dmg < kMinDamageThreshold || targetBot.comps.empty()) {
        return res;
    }
    if (targetCompIdx < 0 || targetCompIdx >= static_cast<int>(targetBot.comps.size())) {
        targetCompIdx = 0;
    }

    CompCombatState& comp = targetBot.comps[targetCompIdx];
    if (comp.isChassis) {
        // Internal component spill damage uses pre-subtraction chassis HP fraction (0x0044f370 -> FUN_004e2540).
        const float spillDmg = std::max(0.f, (1.0f - comp.curHp / std::max(1.0f, comp.maxHp)) * dmg);
        if (spillDmg > 0.f && compWorldPosFn) {
            for (int i = 0; i < static_cast<int>(targetBot.comps.size()); ++i) {
                CompCombatState& ic = targetBot.comps[i];
                if (ic.mountZone != 1 || !ic.damageable || ic.isChassis) continue;
                const Vec3 cp = compWorldPosFn(i);
                const float dx = cp.x - impactWorldPos.x;
                const float dy = cp.y - impactWorldPos.y;
                const float dz = cp.z - impactWorldPos.z;
                const float dist = std::sqrt(dx * dx + dy * dy + dz * dz);
                if (dist < kInternalSpillRadius) {
                    const float compDmg = (1.0f - dist) * spillDmg;
                    const float sub = std::min(compDmg, std::max(0.f, ic.curHp));
                    ic.curHp -= sub;
                    if (ic.detachState == 0 && ic.maxHp > 0.f && (ic.curHp / ic.maxHp) <= 0.5f) {
                        ic.smoking = true;
                    }
                    if (sub > 0.f) ++res.internalSpillHits;
                }
            }
        }

        // Chassis HP is unclamped (can go negative); hits > 40 while <= 0 trigger critHits (1, 2, 3 -> destroyed).
        comp.curHp -= dmg;
        if (!targetBot.destroyed && comp.curHp <= 0.0f && dmg > kChassisCritDamageThreshold) {
            ++targetBot.critHits;
            targetBot.trafficBlinkT = 0.f;
            res.critTriggered = true;
            if (targetBot.critHits >= kChassisDestroyCritHits) {
                targetBot.destroyed = true;
                res.destroyedNow = true;
            }
        }
        res.appliedDmg = dmg;
        return res;
    }

    // Detached components are deactivated and cannot be damaged further.
    if (comp.detachState != 0) {
        return res;
    }
    // Non-chassis component damageability gate (FUN_0045f2b0) + clamped subtraction.
    if (comp.mountZone <= 1 && !comp.damageable) {
        return res;
    }
    // Retail FUN_0045f2b0 checks pre-subtraction curHp <= 0.0f and dmg > fracture before subtracting damage.
    if (allowFracture && comp.mountZone > 1 && comp.fracture > 0.f &&
        comp.curHp <= comp.maxHp * kFractureHpRatio &&
        dmg > comp.fracture * kFractureDmgMult) {
        res.fracturedComp = targetCompIdx;
    }
    const float applied = std::min(dmg, std::max(0.f, comp.curHp));
    comp.curHp -= applied;
    if (comp.detachState == 0 && comp.maxHp > 0.f && (comp.curHp / comp.maxHp) <= 0.5f) {
        comp.smoking = true;
    }
    res.appliedDmg = applied;
    return res;
}

std::vector<int> detachSubtree(const Bot& bot, BotCombatState& state, int rootCompIdx) {
    std::vector<int> out;
    const int n = static_cast<int>(std::min(bot.components.size(), state.comps.size()));
    if (rootCompIdx <= 0 || rootCompIdx >= n) return out;
    if (state.comps[rootCompIdx].isChassis || state.comps[rootCompIdx].detachState != 0) return out;

    out.push_back(rootCompIdx);
    state.comps[rootCompIdx].detachState = 1;
    state.comps[rootCompIdx].smoking = false;
    for (size_t qi = 0; qi < out.size(); ++qi) {
        const int cur = out[qi];
        for (int i = 0; i < n; ++i) {
            if (bot.components[i].parent == cur && state.comps[i].detachState == 0 && !state.comps[i].isChassis) {
                state.comps[i].detachState = 2;
                state.comps[i].smoking = false;
                out.push_back(i);
            }
        }
    }
    return out;
}

}  // namespace ra2::combat
