#pragma once
// Pure C++20 camera math and action directors for Driver (F5), Cinematic (F6), and Free (F10) modes.
// Zero raylib or OS dependencies so all camera math can be unit-tested in ra2_jolt_smoke.
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <functional>
#include <vector>

namespace ra2::cam {

struct Vec3 {
    float x = 0.f;
    float y = 0.f;
    float z = 0.f;
};

struct CamPose {
    Vec3 pos{};
    Vec3 target{};
    Vec3 up{0.f, 1.f, 0.f};
    float fovy = 45.f;
};

struct BotKinematics {
    int slot = -1;
    Vec3 pos{};
    Vec3 vel{};
    float qx = 0.f;
    float qy = 0.f;
    float qz = 0.f;
    float qw = 1.f;
    float nfx = 0.f;
    float nfz = -1.f;
    float boundRadius = 1.f;
    bool loaded = false;
    bool eliminated = false;
    bool immobile = false;
};

using RaycastClearanceFn = std::function<float(Vec3 origin, Vec3 dir, float maxDist)>;

inline constexpr float kPi = 3.14159265358979323846f;
inline constexpr float kDegToRad = kPi / 180.f;
inline constexpr float kRadToDeg = 180.f / kPi;

inline Vec3 normalize3(Vec3 v, Vec3 fallback = {0.f, 0.f, -1.f}) {
    const float l = std::sqrt(v.x * v.x + v.y * v.y + v.z * v.z);
    if (l <= 1e-6f) return fallback;
    return {v.x / l, v.y / l, v.z / l};
}

inline Vec3 cross3(Vec3 a, Vec3 b) {
    return {a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x};
}

inline bool rotateHorizontalForward(float nfx, float nfz, float qx, float qy, float qz, float qw,
                                    float& outX, float& outZ) {
    // Rotate body-local horizontal nose vector (nfx, 0, nfz) by q = (qx, qy, qz, qw).
    const float tx = 2.f * (qy * nfz);
    const float ty = 2.f * (qz * nfx - qx * nfz);
    const float tz = 2.f * (-qy * nfx);
    const float wx = nfx + qw * tx + (qy * tz - qz * ty);
    const float wz = nfz + qw * tz + (qx * ty - qy * tx);
    const float wl = std::hypot(wx, wz);
    if (wl < 0.15f) return false;
    outX = wx / wl;
    outZ = wz / wl;
    return true;
}

struct DriverCameraState {
    int targetSlot = -1;
    float fwdX = 0.f;
    float fwdZ = -1.f;
    bool initialized = false;
    float userZoomScale = 1.f;
    float userYawOffsetDeg = 0.f;
    float userPitchOffsetDeg = 0.f;
    float distSmooth = 3.4f;
    float elimHoldT = 0.f;

    void resetView() {
        userZoomScale = 1.f;
        userYawOffsetDeg = 0.f;
        userPitchOffsetDeg = 0.f;
    }

    void reset() {
        targetSlot = -1;
        fwdX = 0.f;
        fwdZ = -1.f;
        initialized = false;
        resetView();
        distSmooth = 3.4f;
        elimHoldT = 0.f;
    }

    void applyOrbitDrag(float mouseDeltaX, float mouseDeltaY) {
        userYawOffsetDeg -= mouseDeltaX * 0.4f;
        while (userYawOffsetDeg > 180.f) userYawOffsetDeg -= 360.f;
        while (userYawOffsetDeg <= -180.f) userYawOffsetDeg += 360.f;
        userPitchOffsetDeg = std::clamp(userPitchOffsetDeg + mouseDeltaY * 0.4f, -18.f, 65.f);
    }

    void setTarget(int slot) {
        targetSlot = slot;
        initialized = false;
        elimHoldT = 0.f;
    }

    int resolveTarget(const std::vector<BotKinematics>& bots, bool playerControlled, int fallbackFocus, float dt) {
        auto isLoaded = [&](int s) -> bool {
            return s >= 0 && s < static_cast<int>(bots.size()) && bots[s].loaded;
        };
        auto firstPreferred = [&]() -> int {
            if (isLoaded(fallbackFocus)) return fallbackFocus;
            if (playerControlled && isLoaded(0) && !bots[0].eliminated) return 0;
            for (int i = 0; i < static_cast<int>(bots.size()); ++i) {
                if (bots[i].loaded && !bots[i].eliminated) return i;
            }
            for (int i = 0; i < static_cast<int>(bots.size()); ++i) {
                if (bots[i].loaded) return i;
            }
            return -1;
        };

        if (isLoaded(targetSlot)) {
            if (!bots[targetSlot].eliminated) {
                elimHoldT = 0.f;
                return targetSlot;
            }
            elimHoldT += std::max(0.f, dt);
            if (elimHoldT >= 1.5f) {
                for (int i = 0; i < static_cast<int>(bots.size()); ++i) {
                    if (bots[i].loaded && !bots[i].eliminated) {
                        targetSlot = i;
                        initialized = false;
                        elimHoldT = 0.f;
                        return targetSlot;
                    }
                }
            }
            return targetSlot;
        }

        targetSlot = firstPreferred();
        initialized = false;
        elimHoldT = 0.f;
        return targetSlot;
    }

    CamPose update(const std::vector<BotKinematics>& bots, bool playerControlled, int fallbackFocus, float dt,
                   bool hasFloorY, float floorY, const RaycastClearanceFn& raycast) {
        const float safeDt = std::clamp(dt, 0.f, 1.0f);
        const int slot = resolveTarget(bots, playerControlled, fallbackFocus, safeDt);
        if (slot < 0 || slot >= static_cast<int>(bots.size()) || !bots[slot].loaded) {
            const float y = hasFloorY ? floorY + 1.2f : 1.2f;
            return CamPose{{0.f, y, 4.0f}, {0.f, y - 0.5f, 0.f}, {0.f, 1.f, 0.f}, 52.f};
        }

        const BotKinematics& bot = bots[slot];
        float wantX = fwdX;
        float wantZ = fwdZ;
        const bool gotFwd = rotateHorizontalForward(bot.nfx, bot.nfz, bot.qx, bot.qy, bot.qz, bot.qw, wantX, wantZ);

        if (!initialized) {
            if (gotFwd) {
                fwdX = wantX;
                fwdZ = wantZ;
            } else {
                const float nl = std::hypot(bot.nfx, bot.nfz);
                fwdX = (nl > 1e-4f) ? (bot.nfx / nl) : 0.f;
                fwdZ = (nl > 1e-4f) ? (bot.nfz / nl) : -1.f;
            }
            initialized = true;
        } else if (gotFwd && safeDt > 0.f) {
            // Shortest-angle yaw damping keeps chase camera behind the bot even when flipped inverted.
            const float curAng = std::atan2(fwdX, fwdZ);
            const float dstAng = std::atan2(wantX, wantZ);
            float diff = dstAng - curAng;
            while (diff > kPi) diff -= 2.f * kPi;
            while (diff < -kPi) diff += 2.f * kPi;
            const float a = 1.f - std::exp(-6.5f * safeDt);
            const float nextAng = curAng + diff * a;
            fwdX = std::sin(nextAng);
            fwdZ = std::cos(nextAng);
        }

        const float r = std::clamp(bot.boundRadius, 0.7f, 1.8f);
        const float zoom = std::clamp(userZoomScale, 0.65f, 2.2f);
        const float backDist = std::clamp((2.15f + r * 1.15f) * zoom, 1.8f, 7.5f);
        const float height = std::clamp(0.82f + r * 0.36f, 0.95f, 1.75f);
        const float lookAhead = 1.55f + r * 0.45f;
        const float baseY = hasFloorY ? std::max(bot.pos.y, floorY + 0.15f) : bot.pos.y;

        const Vec3 origin{bot.pos.x, baseY + 0.45f, bot.pos.z};
        const float baseOffY = height - 0.45f;
        const float baseRadius = std::hypot(backDist, baseOffY);
        const float basePitch = std::atan2(baseOffY, backDist);
        const float baseYaw = std::atan2(-fwdX, -fwdZ);
        const float yawRad = baseYaw + userYawOffsetDeg * kDegToRad;
        const float pitchRad = std::clamp(basePitch + userPitchOffsetDeg * kDegToRad,
                                          -5.f * kDegToRad, 75.f * kDegToRad);

        const float aheadBlend = std::max(0.f, std::cos(userYawOffsetDeg * kDegToRad));
        const Vec3 target{bot.pos.x + fwdX * lookAhead * aheadBlend, baseY + 0.35f,
                          bot.pos.z + fwdZ * lookAhead * aheadBlend};
        const Vec3 desiredPos{
            origin.x + std::cos(pitchRad) * std::sin(yawRad) * baseRadius,
            origin.y + std::sin(pitchRad) * baseRadius,
            origin.z + std::cos(pitchRad) * std::cos(yawRad) * baseRadius};

        const Vec3 delta{desiredPos.x - origin.x, desiredPos.y - origin.y, desiredPos.z - origin.z};
        const float dWant = std::max(0.5f, std::sqrt(delta.x * delta.x + delta.y * delta.y + delta.z * delta.z));
        const Vec3 dir{delta.x / dWant, delta.y / dWant, delta.z / dWant};

        float targetDist = dWant;
        if (raycast) {
            const float hitDist = raycast(origin, dir, dWant);
            if (hitDist < dWant) targetDist = std::max(1.1f, hitDist - 0.30f);
        }
        if (safeDt <= 0.f) {
            distSmooth = targetDist;
        } else {
            const float rate = (targetDist < distSmooth) ? 12.f : 5.f;
            distSmooth += (targetDist - distSmooth) * (1.f - std::exp(-rate * safeDt));
        }

        Vec3 pos{origin.x + dir.x * distSmooth, origin.y + dir.y * distSmooth, origin.z + dir.z * distSmooth};
        if (hasFloorY) pos.y = std::max(pos.y, floorY + 0.28f);
        return CamPose{pos, target, {0.f, 1.f, 0.f}, 52.f};
    }
};

struct CinematicDirector {
    static constexpr float kMinBigHitDmg = 85.f;

    struct HitEvent {
        float time = 0.f;
        Vec3 pos{};
        int atkSlot = -1;
        int tgtSlot = -1;
        float weight = 0.f;
        bool isCrit = false;
        bool isFracture = false;
        bool isDestruction = false;
    };

    enum class ShotKind {
        LowSideHero,
        DutchLowCorner,
        TightCloseUp,
        LowChaseSweep,
        TwoShotClash,
        DollyTrack,
        CraneReveal,
        FlybyPass,
        RackPanBridge,
    };

    const char* shotKindName() const {
        switch (shotKind) {
        case ShotKind::LowSideHero: return "Low Hero";
        case ShotKind::DutchLowCorner: return "Dutch Corner";
        case ShotKind::TightCloseUp: return "Close-Up";
        case ShotKind::LowChaseSweep: return "Chase Sweep";
        case ShotKind::TwoShotClash: return "Two-Shot";
        case ShotKind::DollyTrack: return "Dolly Track";
        case ShotKind::CraneReveal: return "Crane Reveal";
        case ShotKind::FlybyPass: return "Flyby Pass";
        case ShotKind::RackPanBridge: return "Tracking Bridge";
        }
        return "Low Hero";
    }

    std::vector<HitEvent> events;
    float simTime = 0.f;
    float cutAge = 0.f;
    float shotDuration = 6.0f;
    float activePeakScore = 0.f;
    int focusPrimary = -1;
    int focusSecondary = -1;
    Vec3 anchorPos{};
    Vec3 smoothTarget{};
    bool hasShot = false;
    bool focusIsDestruction = false;
    ShotKind shotKind = ShotKind::LowSideHero;
    float shotAzimuth = 0.f;
    float shotDist = 2.6f;
    float shotHeight = 0.55f;
    float shotHeightRate = 0.f;
    float shotDriftRate = 0.f;
    float shotZoomRate = 0.f;
    float shotRollRad = 0.f;
    float shotRollRate = 0.f;
    float shotFov = 42.f;
    float distSmooth = 2.6f;
    float lostTargetT = 0.f;
    bool shotUsesRail = false;
    Vec3 dollyStartPos{};
    Vec3 dollyEndPos{};
    Vec3 dollyAnchor{};
    float dollyMaxDist = 7.8f;
    std::uint32_t rng = 0x51A7C0DEu;

    void reset() {
        events.clear();
        simTime = 0.f;
        cutAge = 0.f;
        shotDuration = 6.0f;
        activePeakScore = 0.f;
        focusPrimary = -1;
        focusSecondary = -1;
        anchorPos = {};
        smoothTarget = {};
        hasShot = false;
        focusIsDestruction = false;
        shotKind = ShotKind::LowSideHero;
        shotAzimuth = 0.f;
        shotDist = 2.6f;
        shotHeight = 0.55f;
        shotHeightRate = 0.f;
        shotDriftRate = 0.f;
        shotZoomRate = 0.f;
        shotRollRad = 0.f;
        shotRollRate = 0.f;
        shotFov = 42.f;
        distSmooth = 2.6f;
        lostTargetT = 0.f;
        shotUsesRail = false;
        dollyStartPos = {};
        dollyEndPos = {};
        dollyAnchor = {};
        dollyMaxDist = 7.8f;
    }

    float nextRand01() {
        rng = rng * 1664525u + 1013904223u;
        return static_cast<float>((rng >> 8) & 0x00FFFFFFu) / static_cast<float>(0x01000000u);
    }

    float randRange(float lo, float hi) { return lo + (hi - lo) * nextRand01(); }

    void onHit(float matchTime, Vec3 pos, int atkSlot, int tgtSlot, float appliedDmg, bool isCrit, bool isFracture) {
        if (tgtSlot < 0 && atkSlot < 0) return;
        if (!isCrit && !isFracture && appliedDmg < kMinBigHitDmg) return;
        float w = std::max(0.f, appliedDmg);
        if (isCrit) w = w * 2.4f + 160.f;
        if (isFracture) w = w * 1.8f + 120.f;
        if (w < 1.f) return;
        if (events.size() >= 32) events.erase(events.begin());
        events.push_back(HitEvent{matchTime, pos, atkSlot, tgtSlot, w, isCrit, isFracture, false});
    }

    void onElimination(float matchTime, Vec3 pos, int slot, bool isDestroyed = true) {
        if (!isDestroyed || slot < 0) return;
        if (events.size() >= 32) events.erase(events.begin());
        events.push_back(HitEvent{matchTime, pos, -1, slot, 360.f, true, false, true});
    }

    void requestManualCut() { cutAge = shotDuration + 1.0f; }

    CamPose update(const std::vector<BotKinematics>& bots, float matchTime, float dt, bool hasFloorY, float floorY,
                   float deathY, Vec3 overviewTarget, const RaycastClearanceFn& raycast) {
        const float safeDt = std::clamp(dt, 0.f, 1.0f);
        simTime = std::max(simTime, matchTime);
        cutAge += safeDt;

        // Prune stale combat events older than 8.5 seconds.
        events.erase(std::remove_if(events.begin(), events.end(),
                                    [&](const HitEvent& ev) { return (matchTime - ev.time) > 8.5f; }),
                     events.end());

        auto botOnArena = [&](int slot) -> bool {
            if (slot < 0 || slot >= static_cast<int>(bots.size())) return false;
            const auto& b = bots[slot];
            return b.loaded && b.pos.y >= (deathY + 0.2f);
        };
        auto botAliveOnArena = [&](int slot) -> bool {
            return botOnArena(slot) && !bots[slot].eliminated;
        };

        // Track whether the current shot's primary target left the arena or was immobilized/rung out.
        if (hasShot && focusPrimary >= 0 &&
            (!botOnArena(focusPrimary) || (!focusIsDestruction && bots[focusPrimary].eliminated))) {
            lostTargetT += safeDt;
        } else {
            lostTargetT = 0.f;
        }

        // Evaluate hottest recent big hit / crit / fracture / destruction.
        int bestEventIdx = -1;
        float bestEventScore = 0.f;
        for (int i = 0; i < static_cast<int>(events.size()); ++i) {
            const HitEvent& ev = events[i];
            const bool validTgt = botOnArena(ev.tgtSlot);
            const bool validAtk = botOnArena(ev.atkSlot);
            if (!validTgt && !validAtk) continue;
            const float age = std::max(0.f, matchTime - ev.time);
            const float decayed = ev.weight * std::exp(-0.30f * age);
            if (decayed > bestEventScore) {
                bestEventScore = decayed;
                bestEventIdx = i;
            }
        }

        const bool hasHotEvent = (bestEventIdx >= 0 && bestEventScore >= 65.f);
        bool doCut = !hasShot || (cutAge >= shotDuration) || (lostTargetT >= 1.6f);
        if (!doCut && hasHotEvent && cutAge >= 2.1f) {
            const HitEvent& ev = events[bestEventIdx];
            const float threshold = std::max(activePeakScore * 1.15f, 180.f);
            if (bestEventScore > threshold &&
                (ev.tgtSlot != focusPrimary || ev.weight >= 180.f || ev.isCrit || ev.isFracture || ev.isDestruction)) {
                doCut = true;
            }
        }

        auto findQuietPair = [&](int& outA, int& outB) {
            outA = -1;
            outB = -1;
            std::vector<int> active;
            for (int i = 0; i < static_cast<int>(bots.size()); ++i) {
                if (botAliveOnArena(i) && !bots[i].immobile) active.push_back(i);
            }
            if (active.empty()) {
                for (int i = 0; i < static_cast<int>(bots.size()); ++i) {
                    if (botAliveOnArena(i)) active.push_back(i);
                }
            }
            if (active.empty()) {
                for (int i = 0; i < static_cast<int>(bots.size()); ++i) {
                    if (botOnArena(i)) active.push_back(i);
                }
            }
            if (active.empty()) return;
            if (active.size() == 1) {
                outA = active[0];
                return;
            }

            float bestMetric = 1e9f;
            bool foundMoving = false;
            for (size_t i = 0; i < active.size(); ++i) {
                const auto& a = bots[active[i]];
                const float spdA = std::sqrt(a.vel.x * a.vel.x + a.vel.y * a.vel.y + a.vel.z * a.vel.z);
                for (size_t j = i + 1; j < active.size(); ++j) {
                    const auto& b = bots[active[j]];
                    const float spdB = std::sqrt(b.vel.x * b.vel.x + b.vel.y * b.vel.y + b.vel.z * b.vel.z);
                    const bool moving = (spdA > 0.3f || spdB > 0.3f);
                    if (foundMoving && !moving) continue;
                    const float d = std::hypot(a.pos.x - b.pos.x, a.pos.z - b.pos.z);
                    if ((!foundMoving && moving) || d < bestMetric) {
                        foundMoving = moving;
                        bestMetric = d;
                        outA = active[i];
                        outB = active[j];
                    }
                }
            }
        };

        auto targetCenterFor = [&](int pSlot, int sSlot, Vec3 fallback) -> Vec3 {
            const bool hasP = botOnArena(pSlot);
            const bool hasS = botOnArena(sSlot) && sSlot != pSlot;
            if (hasP && hasS) {
                const auto& bp = bots[pSlot];
                const auto& bs = bots[sSlot];
                const float sep = std::hypot(bp.pos.x - bs.pos.x, bp.pos.z - bs.pos.z);
                if (sep <= 7.0f) {
                    return {(bp.pos.x + bs.pos.x) * 0.5f, (bp.pos.y + bs.pos.y) * 0.5f, (bp.pos.z + bs.pos.z) * 0.5f};
                }
            }
            if (hasP) return bots[pSlot].pos;
            if (hasS) return bots[sSlot].pos;
            return fallback;
        };

        if (doCut) {
            if (hasHotEvent) {
                const HitEvent& ev = events[bestEventIdx];
                if (botOnArena(ev.tgtSlot)) {
                    focusPrimary = ev.tgtSlot;
                    focusSecondary = botOnArena(ev.atkSlot) ? ev.atkSlot : -1;
                } else {
                    focusPrimary = ev.atkSlot;
                    focusSecondary = -1;
                }
                anchorPos = ev.pos;
                activePeakScore = bestEventScore;
                focusIsDestruction = ev.isDestruction;
            } else {
                findQuietPair(focusPrimary, focusSecondary);
                anchorPos = (focusPrimary >= 0) ? bots[focusPrimary].pos : overviewTarget;
                activePeakScore = 40.f;
                focusIsDestruction = false;
            }

            float pairSep = 0.f;
            bool hasPair = false;
            if (botOnArena(focusPrimary) && botOnArena(focusSecondary) && focusPrimary != focusSecondary) {
                pairSep = std::hypot(bots[focusPrimary].pos.x - bots[focusSecondary].pos.x,
                                     bots[focusPrimary].pos.z - bots[focusSecondary].pos.z);
                hasPair = (pairSep <= 6.5f);
            }

            // Pick a shot archetype guaranteed to differ from the previous cut,
            // prominently featuring world-space rail moves.
            std::vector<ShotKind> pool;
            if (hasPair) {
                pool = {ShotKind::DollyTrack, ShotKind::CraneReveal, ShotKind::FlybyPass, ShotKind::RackPanBridge,
                        ShotKind::TwoShotClash, ShotKind::LowSideHero, ShotKind::DutchLowCorner,
                        ShotKind::TightCloseUp, ShotKind::LowChaseSweep};
            } else {
                pool = {ShotKind::DollyTrack, ShotKind::CraneReveal, ShotKind::FlybyPass,
                        ShotKind::LowSideHero, ShotKind::DutchLowCorner,
                        ShotKind::TightCloseUp, ShotKind::LowChaseSweep};
            }
            if (hasShot) {
                pool.erase(std::remove(pool.begin(), pool.end(), shotKind), pool.end());
            }
            const int pickIdx = std::clamp(static_cast<int>(nextRand01() * static_cast<float>(pool.size())), 0,
                                           static_cast<int>(pool.size()) - 1);
            shotKind = pool[pickIdx];

            float baseAz = randRange(0.f, 2.f * kPi);
            if (hasPair) {
                const float dx = bots[focusSecondary].pos.x - bots[focusPrimary].pos.x;
                const float dz = bots[focusSecondary].pos.z - bots[focusPrimary].pos.z;
                if (std::hypot(dx, dz) > 1e-3f) {
                    const float sideSign = (nextRand01() < 0.5f) ? 1.f : -1.f;
                    baseAz = std::atan2(dx, dz) + sideSign * (kPi * 0.5f + randRange(-0.28f, 0.28f));
                }
            } else if (botOnArena(focusPrimary)) {
                const auto& bp = bots[focusPrimary];
                float fx = 0.f, fz = -1.f;
                if (rotateHorizontalForward(bp.nfx, bp.nfz, bp.qx, bp.qy, bp.qz, bp.qw, fx, fz)) {
                    const float sideSign = (nextRand01() < 0.5f) ? 1.f : -1.f;
                    baseAz = std::atan2(fx, fz) + sideSign * randRange(0.55f, 1.35f);
                }
            }

            shotHeightRate = 0.f;
            shotDriftRate = 0.f;
            shotZoomRate = 0.f;
            shotRollRad = 0.f;
            shotRollRate = 0.f;
            shotUsesRail = false;
            dollyMaxDist = 7.8f;
            float railStartDist = 0.f;
            float railEndDist = 0.f;
            float railStartLat = 0.f;
            float railEndLat = 0.f;
            float railStartH = 0.f;
            float railEndH = 0.f;

            switch (shotKind) {
            case ShotKind::LowSideHero:
                shotDist = randRange(4.2f, 5.6f);
                shotHeight = randRange(0.55f, 1.05f);
                shotHeightRate = randRange(-0.10f, 0.14f);
                shotFov = 48.f;
                shotDriftRate = ((nextRand01() < 0.5f) ? -1.f : 1.f) * randRange(3.f, 6.f) * kDegToRad;
                if (nextRand01() < 0.5f) {
                    const float rollSign = (nextRand01() < 0.5f) ? -1.f : 1.f;
                    shotRollRad = rollSign * randRange(3.0f, 5.5f) * kDegToRad;
                    shotRollRate = rollSign * randRange(0.35f, 0.70f) * kDegToRad;
                }
                break;
            case ShotKind::DutchLowCorner: {
                shotDist = randRange(3.8f, 5.0f);
                shotHeight = randRange(0.42f, 0.78f);
                shotFov = 49.f;
                shotDriftRate = ((nextRand01() < 0.5f) ? -1.f : 1.f) * randRange(3.f, 5.f) * kDegToRad;
                const float rollSign = (nextRand01() < 0.5f) ? -1.f : 1.f;
                shotRollRad = rollSign * randRange(6.0f, 10.0f) * kDegToRad;
                shotRollRate = rollSign * randRange(0.8f, 1.5f) * kDegToRad;
                break;
            }
            case ShotKind::TightCloseUp:
                shotDist = randRange(3.4f, 4.4f);
                shotHeight = randRange(0.70f, 1.15f);
                shotFov = 46.f;
                shotDriftRate = ((nextRand01() < 0.5f) ? -1.f : 1.f) * randRange(2.f, 4.f) * kDegToRad;
                shotZoomRate = -0.18f;
                break;
            case ShotKind::LowChaseSweep: {
                shotDist = randRange(4.6f, 6.2f);
                shotHeight = randRange(0.75f, 1.25f);
                shotFov = 50.f;
                const float sweepSign = (nextRand01() < 0.5f) ? -1.f : 1.f;
                shotDriftRate = sweepSign * randRange(11.f, 16.f) * kDegToRad;
                shotRollRad = sweepSign * randRange(3.5f, 6.5f) * kDegToRad;
                shotRollRate = sweepSign * randRange(0.5f, 1.1f) * kDegToRad;
                break;
            }
            case ShotKind::TwoShotClash:
                shotDist = std::clamp(pairSep * 1.25f + 3.4f, 4.5f, 8.2f);
                shotHeight = randRange(1.05f, 1.65f);
                shotHeightRate = randRange(-0.10f, 0.14f);
                shotFov = 50.f;
                shotDriftRate = ((nextRand01() < 0.5f) ? -1.f : 1.f) * randRange(4.f, 7.f) * kDegToRad;
                break;
            case ShotKind::DollyTrack: {
                const float midDist = randRange(4.0f, 5.4f);
                const float depthDelta = randRange(-0.8f, 0.8f);
                const float halfSpan = randRange(2.4f, 3.6f);
                const float sideSign = (nextRand01() < 0.5f) ? -1.f : 1.f;
                railStartDist = std::max(2.6f, midDist - depthDelta * 0.5f);
                railEndDist = std::max(2.6f, midDist + depthDelta * 0.5f);
                railStartLat = -sideSign * halfSpan;
                railEndLat = sideSign * halfSpan;
                railStartH = randRange(0.65f, 1.25f);
                railEndH = std::clamp(railStartH + randRange(-0.20f, 0.35f), 0.42f, 2.2f);
                shotDist = midDist;
                shotHeight = railStartH;
                shotFov = 47.f;
                shotUsesRail = true;
                break;
            }
            case ShotKind::CraneReveal: {
                const float startDist = randRange(3.2f, 4.2f);
                const float endDist = startDist + randRange(1.4f, 2.4f);
                const float startH = randRange(0.50f, 0.85f);
                const float endH = startH + randRange(1.4f, 2.2f);
                const float arcSpan = randRange(1.4f, 2.4f);
                const float sideSign = (nextRand01() < 0.5f) ? -1.f : 1.f;
                railStartDist = startDist;
                railEndDist = endDist;
                railStartLat = -sideSign * (arcSpan * 0.5f);
                railEndLat = sideSign * (arcSpan * 0.5f);
                railStartH = startH;
                railEndH = endH;
                shotDist = startDist;
                shotHeight = startH;
                shotFov = 49.f;
                shotUsesRail = true;
                break;
            }
            case ShotKind::FlybyPass: {
                const float perpDist = randRange(2.8f, 3.8f);
                const float startLat = randRange(2.8f, 3.8f);
                const float endLat = randRange(2.8f, 3.8f);
                const float sideSign = (nextRand01() < 0.5f) ? -1.f : 1.f;
                railStartDist = perpDist + randRange(-0.35f, 0.35f);
                railEndDist = perpDist + randRange(-0.35f, 0.35f);
                railStartLat = sideSign * startLat;
                railEndLat = -sideSign * endLat;
                railStartH = randRange(0.75f, 1.35f);
                railEndH = randRange(0.95f, 1.75f);
                shotDist = std::hypot(railStartDist, railStartLat);
                shotHeight = railStartH;
                shotFov = 50.f;
                const float rollSign = (nextRand01() < 0.5f) ? -1.f : 1.f;
                shotRollRad = rollSign * randRange(2.5f, 5.0f) * kDegToRad;
                shotRollRate = -rollSign * randRange(0.4f, 0.9f) * kDegToRad;
                shotUsesRail = true;
                break;
            }
            case ShotKind::RackPanBridge: {
                const float perpDist = std::clamp(pairSep * 1.15f + 3.4f, 4.2f, 6.8f);
                const float halfSpan = std::clamp(std::max(pairSep * 0.5f + 1.1f, 2.2f), 2.2f, 4.4f);
                const float sideSign = (nextRand01() < 0.5f) ? -1.f : 1.f;
                railStartDist = perpDist;
                railEndDist = perpDist;
                railStartLat = -sideSign * halfSpan;
                railEndLat = sideSign * halfSpan;
                railStartH = randRange(0.85f, 1.45f);
                railEndH = std::clamp(railStartH + randRange(-0.15f, 0.30f), 0.65f, 2.2f);
                shotDist = perpDist;
                shotHeight = railStartH;
                shotFov = 48.f;
                shotUsesRail = true;
                dollyMaxDist = 8.2f;
                break;
            }
            }

            Vec3 snapTgt = targetCenterFor(focusPrimary, focusSecondary, anchorPos);
            if (hasFloorY) snapTgt.y = std::max(snapTgt.y, floorY + 0.25f);
            smoothTarget = snapTgt;

            auto buildRailEndpoints = [&](float candAz, Vec3& outStart, Vec3& outEnd) {
                const float radX = std::sin(candAz);
                const float radZ = std::cos(candAz);
                const float tanX = -radZ;
                const float tanZ = radX;
                outStart = {
                    snapTgt.x + radX * railStartDist + tanX * railStartLat,
                    snapTgt.y + railStartH,
                    snapTgt.z + radZ * railStartDist + tanZ * railStartLat,
                };
                outEnd = {
                    snapTgt.x + radX * railEndDist + tanX * railEndLat,
                    snapTgt.y + railEndH,
                    snapTgt.z + radZ * railEndDist + tanZ * railEndLat,
                };
                if (hasFloorY) {
                    outStart.y = std::max(outStart.y, floorY + 0.28f);
                    outEnd.y = std::max(outEnd.y, floorY + 0.28f);
                }
            };

            // Pick a wall-clear azimuth from 6 evenly spaced fallbacks around baseAz.
            static constexpr float kOffsetsDeg[6] = {0.f, 60.f, -60.f, 120.f, -120.f, 180.f};
            float chosenAz = baseAz;
            Vec3 chosenStart{};
            Vec3 chosenEnd{};
            if (shotUsesRail) {
                buildRailEndpoints(baseAz, chosenStart, chosenEnd);
                if (raycast) {
                    const Vec3 rayOrigin{snapTgt.x, snapTgt.y + 0.15f, snapTgt.z};
                    float bestRatio = -1.f;
                    auto clearanceRatio = [&](const Vec3& pt) -> float {
                        const Vec3 off{pt.x - rayOrigin.x, pt.y - rayOrigin.y, pt.z - rayOrigin.z};
                        const float rayMax = std::max(0.5f, std::sqrt(off.x * off.x + off.y * off.y + off.z * off.z));
                        const Vec3 dir{off.x / rayMax, off.y / rayMax, off.z / rayMax};
                        return raycast(rayOrigin, dir, rayMax) / rayMax;
                    };
                    for (float offDeg : kOffsetsDeg) {
                        const float candAz = baseAz + offDeg * kDegToRad;
                        Vec3 cStart{}, cEnd{};
                        buildRailEndpoints(candAz, cStart, cEnd);
                        const Vec3 cMid{(cStart.x + cEnd.x) * 0.5f, (cStart.y + cEnd.y) * 0.5f,
                                        (cStart.z + cEnd.z) * 0.5f};
                        const float minRatio =
                            std::min({clearanceRatio(cStart), clearanceRatio(cMid), clearanceRatio(cEnd)});
                        if (minRatio >= 0.78f) {
                            chosenAz = candAz;
                            chosenStart = cStart;
                            chosenEnd = cEnd;
                            bestRatio = minRatio;
                            break;
                        }
                        if (minRatio > bestRatio) {
                            bestRatio = minRatio;
                            chosenAz = candAz;
                            chosenStart = cStart;
                            chosenEnd = cEnd;
                        }
                    }
                }
                dollyStartPos = chosenStart;
                dollyEndPos = chosenEnd;
                dollyAnchor = snapTgt;
                const Vec3 sOff{chosenStart.x - snapTgt.x, chosenStart.y - snapTgt.y, chosenStart.z - snapTgt.z};
                shotDist = std::max(2.8f, std::hypot(sOff.x, sOff.z));
                distSmooth = std::max(0.5f, std::sqrt(sOff.x * sOff.x + sOff.y * sOff.y + sOff.z * sOff.z));
            } else {
                if (raycast) {
                    float bestClearance = -1.f;
                    for (float offDeg : kOffsetsDeg) {
                        const float candAz = baseAz + offDeg * kDegToRad;
                        const Vec3 probeOffset{std::sin(candAz) * shotDist, shotHeight, std::cos(candAz) * shotDist};
                        const Vec3 dir = normalize3(probeOffset, {0.f, 0.2f, 1.f});
                        const float rayMax = std::sqrt(probeOffset.x * probeOffset.x + probeOffset.y * probeOffset.y +
                                                       probeOffset.z * probeOffset.z);
                        const float hitDist = raycast({snapTgt.x, snapTgt.y + 0.15f, snapTgt.z}, dir, rayMax);
                        if (hitDist >= rayMax * 0.78f) {
                            chosenAz = candAz;
                            bestClearance = hitDist;
                            break;
                        }
                        if (hitDist > bestClearance) {
                            bestClearance = hitDist;
                            chosenAz = candAz;
                        }
                    }
                }
                distSmooth = shotDist;
            }
            shotAzimuth = chosenAz;
            cutAge = 0.f;
            shotDuration = randRange(4.8f, 8.0f);
            lostTargetT = 0.f;
            hasShot = true;
        } else {
            activePeakScore *= std::exp(-0.30f * safeDt);
        }

        // Update smooth target tracking within the active cut.
        Vec3 wantTgt = targetCenterFor(focusPrimary, focusSecondary, hasShot ? anchorPos : overviewTarget);
        if (hasFloorY) wantTgt.y = std::max(wantTgt.y, floorY + 0.25f);
        if (safeDt > 0.f) {
            const float ta = 1.f - std::exp(-12.f * safeDt);
            smoothTarget.x += (wantTgt.x - smoothTarget.x) * ta;
            smoothTarget.y += (wantTgt.y - smoothTarget.y) * ta;
            smoothTarget.z += (wantTgt.z - smoothTarget.z) * ta;
        } else {
            smoothTarget = wantTgt;
        }

        shotRollRad = std::clamp(shotRollRad + shotRollRate * safeDt, -12.f * kDegToRad, 12.f * kDegToRad);
        Vec3 rawOff{};
        if (shotUsesRail) {
            const float u = std::clamp(cutAge / std::max(1.0f, shotDuration), 0.f, 1.f);
            const float s = 0.18f * u + 0.82f * (u * u * (3.f - 2.f * u));
            Vec3 desiredPos{
                dollyStartPos.x + (dollyEndPos.x - dollyStartPos.x) * s,
                dollyStartPos.y + (dollyEndPos.y - dollyStartPos.y) * s,
                dollyStartPos.z + (dollyEndPos.z - dollyStartPos.z) * s,
            };
            desiredPos.x += (smoothTarget.x - dollyAnchor.x) * 0.35f;
            desiredPos.y += (smoothTarget.y - dollyAnchor.y) * 0.25f;
            desiredPos.z += (smoothTarget.z - dollyAnchor.z) * 0.35f;
            rawOff = {desiredPos.x - smoothTarget.x, desiredPos.y - smoothTarget.y, desiredPos.z - smoothTarget.z};
            const float hDist = std::hypot(rawOff.x, rawOff.z);
            if (hDist > dollyMaxDist && hDist > 1e-4f) {
                const float k = dollyMaxDist / hDist;
                rawOff.x *= k;
                rawOff.z *= k;
            }
        } else {
            shotAzimuth += shotDriftRate * safeDt;
            shotDist = std::clamp(shotDist + shotZoomRate * safeDt, 2.8f, 9.5f);
            shotHeight = std::clamp(shotHeight + shotHeightRate * safeDt, 0.38f, 2.8f);
            rawOff = {std::sin(shotAzimuth) * shotDist, shotHeight, std::cos(shotAzimuth) * shotDist};
        }
        const float rawLen = std::max(0.5f, std::sqrt(rawOff.x * rawOff.x + rawOff.y * rawOff.y + rawOff.z * rawOff.z));
        const Vec3 rayDir{rawOff.x / rawLen, rawOff.y / rawLen, rawOff.z / rawLen};

        float targetLen = rawLen;
        if (raycast) {
            const float hitDist = raycast({smoothTarget.x, smoothTarget.y + 0.15f, smoothTarget.z}, rayDir, rawLen);
            if (hitDist < rawLen) targetLen = std::max(1.1f, hitDist - 0.28f);
        }
        if (safeDt <= 0.f || doCut) {
            distSmooth = targetLen;
        } else {
            const float rate = (targetLen < distSmooth) ? 14.f : 5.f;
            distSmooth += (targetLen - distSmooth) * (1.f - std::exp(-rate * safeDt));
        }

        Vec3 camPos{smoothTarget.x + rayDir.x * distSmooth, smoothTarget.y + rayDir.y * distSmooth,
                    smoothTarget.z + rayDir.z * distSmooth};
        if (hasFloorY) camPos.y = std::max(camPos.y, floorY + 0.28f);

        Vec3 up{0.f, 1.f, 0.f};
        if (std::abs(shotRollRad) > 1e-4f) {
            const Vec3 fwd = normalize3({smoothTarget.x - camPos.x, smoothTarget.y - camPos.y, smoothTarget.z - camPos.z});
            const Vec3 right = normalize3(cross3(fwd, up), {1.f, 0.f, 0.f});
            const Vec3 trueUp = cross3(right, fwd);
            const float c = std::cos(shotRollRad);
            const float s = std::sin(shotRollRad);
            up = normalize3({trueUp.x * c + right.x * s, trueUp.y * c + right.y * s, trueUp.z * c + right.z * s},
                            {0.f, 1.f, 0.f});
        }

        return CamPose{camPos, smoothTarget, up, shotFov};
    }
};

struct FreeCameraState {
    Vec3 pos{0.f, 5.f, 10.f};
    float yawDeg = 0.f;
    float pitchDeg = -15.f;
    float fovy = 50.f;
    bool initialized = false;

    Vec3 forward() const {
        const float yr = yawDeg * kDegToRad;
        const float pr = pitchDeg * kDegToRad;
        return {std::cos(pr) * std::sin(yr), std::sin(pr), -std::cos(pr) * std::cos(yr)};
    }

    void initFromPose(Vec3 camPos, Vec3 camTarget) {
        pos = camPos;
        const Vec3 dir = normalize3({camTarget.x - camPos.x, camTarget.y - camPos.y, camTarget.z - camPos.z},
                                    {0.f, 0.f, -1.f});
        pitchDeg = std::clamp(std::asin(std::clamp(dir.y, -1.f, 1.f)) * kRadToDeg, -89.f, 89.f);
        yawDeg = std::atan2(dir.x, -dir.z) * kRadToDeg;
        initialized = true;
    }

    void applyInput(float mouseDeltaX, float mouseDeltaY, float wheelDelta, bool fastMod) {
        yawDeg += mouseDeltaX * 0.18f;
        pitchDeg = std::clamp(pitchDeg - mouseDeltaY * 0.18f, -89.f, 89.f);
        if (std::abs(wheelDelta) > 1e-6f) {
            const Vec3 fwd = forward();
            const float step = fastMod ? 4.5f : 1.5f;
            pos.x += fwd.x * wheelDelta * step;
            pos.y += fwd.y * wheelDelta * step;
            pos.z += fwd.z * wheelDelta * step;
        }
    }

    CamPose pose() const {
        const Vec3 fwd = forward();
        return CamPose{pos, {pos.x + fwd.x, pos.y + fwd.y, pos.z + fwd.z}, {0.f, 1.f, 0.f}, fovy};
    }
};

struct OrbitFrameResult {
    Vec3 target{};
    float dist = 8.f;
    bool valid = false;
};

// Computes F2 Orbit camera framing across active robots:
// - Uses AABB midpoint for small fights (<= 6 bots) so every active bot stays tightly framed.
// - Smoothly blends toward mean + high-percentile radius for large Rumbles so outliers don't zoom out to 60 m.
inline OrbitFrameResult computeOrbitFrame(const std::vector<Vec3>& pts, float overviewDist) {
    OrbitFrameResult out;
    if (pts.empty()) return out;

    const size_t n = pts.size();
    float minX = pts[0].x, maxX = pts[0].x;
    float minY = pts[0].y, maxY = pts[0].y;
    float minZ = pts[0].z, maxZ = pts[0].z;
    float sumX = 0.f, sumY = 0.f, sumZ = 0.f;
    for (const Vec3& p : pts) {
        minX = std::min(minX, p.x); maxX = std::max(maxX, p.x);
        minY = std::min(minY, p.y); maxY = std::max(maxY, p.y);
        minZ = std::min(minZ, p.z); maxZ = std::max(maxZ, p.z);
        sumX += p.x; sumY += p.y; sumZ += p.z;
    }

    const Vec3 mid{0.5f * (minX + maxX), 0.5f * (minY + maxY), 0.5f * (minZ + maxZ)};
    const float invN = 1.f / static_cast<float>(n);
    const Vec3 mean{sumX * invN, sumY * invN, sumZ * invN};
    const float tMean = (n <= 6) ? 0.f : std::clamp((static_cast<float>(n) - 6.f) / 18.f, 0.f, 0.75f);
    const Vec3 target{
        mid.x + (mean.x - mid.x) * tMean,
        mid.y + (mean.y - mid.y) * tMean,
        mid.z + (mean.z - mid.z) * tMean,
    };

    std::vector<float> dists;
    dists.reserve(n);
    for (const Vec3& p : pts) {
        const float horiz = std::hypot(p.x - target.x, p.z - target.z);
        const float vert = std::fabs(p.y - target.y) * 1.15f;
        dists.push_back(std::max(horiz, vert));
    }
    std::sort(dists.begin(), dists.end());

    float r = dists.back();
    if (n > 6) {
        const float pct = 1.0f - 0.20f * std::clamp((static_cast<float>(n) - 6.f) / 18.f, 0.f, 1.f);
        const size_t idx = std::min(
            dists.size() - 1,
            static_cast<size_t>(std::floor(pct * static_cast<float>(dists.size() - 1) + 0.5f)));
        r = dists[idx];
    }

    const float crowdT = std::clamp((static_cast<float>(n) - 6.f) / 26.f, 0.f, 1.f);
    const float mult = 2.05f - 0.40f * crowdT;
    const float pad = 2.0f - 0.4f * crowdT;
    const float safeOverview = std::max(overviewDist, 8.f);
    const float maxCap = (n <= 6)
        ? std::clamp(std::max(safeOverview * 1.45f, 28.f), 28.f, 40.f)
        : std::clamp(safeOverview * 1.12f, 18.f, 28.f);

    out.target = target;
    out.dist = std::clamp((r + pad) * mult, 7.5f, maxCap);
    out.valid = true;
    return out;
}

struct HelicopterCameraState {
    float phase = 0.f;
    float cruiseHeading = 0.35f;  // radians
    float altitudeScale = 1.f;
    Vec3 smoothTarget{};
    float distSmooth = 14.f;
    bool initialized = false;
    int focusPrimary = -1;
    int focusSecondary = -1;
    bool focusPaired = false;
    bool manualFocus = false;
    bool wantSwitchFocus = false;
    float focusAge = 0.f;
    float lostTargetT = 0.f;

    void reset() {
        phase = 0.f;
        cruiseHeading = 0.35f;
        altitudeScale = 1.f;
        smoothTarget = {};
        distSmooth = 14.f;
        initialized = false;
        focusPrimary = -1;
        focusSecondary = -1;
        focusPaired = false;
        manualFocus = false;
        wantSwitchFocus = false;
        focusAge = 0.f;
        lostTargetT = 0.f;
    }

    void setTarget(int slot) {
        focusPrimary = slot;
        focusSecondary = -1;
        focusPaired = false;
        manualFocus = (slot >= 0);
        wantSwitchFocus = false;
        focusAge = 0.f;
        lostTargetT = 0.f;
    }

    void nextPass() {
        cruiseHeading += 72.f * kDegToRad;
        phase += 3.5f;
        wantSwitchFocus = true;
        manualFocus = false;
        initialized = false;
    }

    CamPose update(const std::vector<BotKinematics>& bots, float dt, bool hasFloorY, float floorY,
                   float deathY, Vec3 overviewTarget, float overviewDist,
                   const RaycastClearanceFn& raycast) {
        (void)overviewDist;
        const float safeDt = std::clamp(dt, 0.f, 1.0f);
        phase += safeDt;
        cruiseHeading += 3.5f * kDegToRad * safeDt;
        focusAge += safeDt;

        auto botOnArena = [&](int slot) -> bool {
            return slot >= 0 && slot < static_cast<int>(bots.size()) &&
                   bots[slot].loaded && bots[slot].pos.y >= (deathY + 0.2f);
        };
        auto botAliveOnArena = [&](int slot) -> bool {
            return botOnArena(slot) && !bots[slot].eliminated;
        };

        if (focusPrimary >= 0 && !botAliveOnArena(focusPrimary)) {
            lostTargetT += safeDt;
        } else {
            lostTargetT = 0.f;
        }

        const bool needPick = !initialized || wantSwitchFocus || focusPrimary < 0 ||
                              !botOnArena(focusPrimary) || lostTargetT >= 1.6f ||
                              (!manualFocus && focusAge >= 14.0f);
        if (needPick) {
            std::vector<int> active;
            for (int i = 0; i < static_cast<int>(bots.size()); ++i) {
                if (botAliveOnArena(i) && !bots[i].immobile) active.push_back(i);
            }
            if (active.empty()) {
                for (int i = 0; i < static_cast<int>(bots.size()); ++i) {
                    if (botAliveOnArena(i)) active.push_back(i);
                }
            }
            if (active.empty()) {
                for (int i = 0; i < static_cast<int>(bots.size()); ++i) {
                    if (botOnArena(i)) active.push_back(i);
                }
            }
            if (active.empty()) {
                for (int i = 0; i < static_cast<int>(bots.size()); ++i) {
                    if (bots[i].loaded) active.push_back(i);
                }
            }

            const int prevPrimary = focusPrimary;
            if (active.empty()) {
                focusPrimary = -1;
                focusSecondary = -1;
                focusPaired = false;
            } else if (active.size() == 1) {
                focusPrimary = active[0];
                focusSecondary = -1;
                focusPaired = false;
            } else {
                auto pickBestPair = [&](bool excludePrev) -> bool {
                    float bestMetric = 1e9f;
                    bool foundMoving = false;
                    int bestA = -1, bestB = -1;
                    for (size_t i = 0; i < active.size(); ++i) {
                        const int ai = active[i];
                        if (excludePrev && ai == prevPrimary) continue;
                        const auto& a = bots[ai];
                        const float spdA = std::sqrt(a.vel.x * a.vel.x + a.vel.y * a.vel.y + a.vel.z * a.vel.z);
                        for (size_t j = i + 1; j < active.size(); ++j) {
                            const int bi = active[j];
                            if (excludePrev && bi == prevPrimary) continue;
                            const auto& b = bots[bi];
                            const float spdB = std::sqrt(b.vel.x * b.vel.x + b.vel.y * b.vel.y + b.vel.z * b.vel.z);
                            const bool moving = (spdA > 0.3f || spdB > 0.3f);
                            if (foundMoving && !moving) continue;
                            const float d = std::hypot(a.pos.x - b.pos.x, a.pos.z - b.pos.z);
                            if ((!foundMoving && moving) || d < bestMetric) {
                                foundMoving = moving;
                                bestMetric = d;
                                bestA = ai;
                                bestB = bi;
                            }
                        }
                    }
                    if (bestA < 0) return false;
                    focusPrimary = bestA;
                    focusSecondary = (bestMetric <= 7.5f) ? bestB : -1;
                    return true;
                };
                const bool preferNew = wantSwitchFocus && active.size() >= 3 && prevPrimary >= 0;
                if (!preferNew || !pickBestPair(true)) {
                    pickBestPair(false);
                }
            }
            wantSwitchFocus = false;
            focusAge = 0.f;
            lostTargetT = 0.f;
        }

        if (botOnArena(focusPrimary)) {
            bool validSec = botAliveOnArena(focusSecondary) && focusSecondary != focusPrimary;
            if (validSec) {
                const float curSep = std::hypot(bots[focusPrimary].pos.x - bots[focusSecondary].pos.x,
                                                bots[focusPrimary].pos.z - bots[focusSecondary].pos.z);
                if (curSep > 7.5f) validSec = false;
            }
            if (!validSec) {
                int bestSec = -1;
                float bestDist = 7.0f;
                const auto& bp = bots[focusPrimary];
                for (int i = 0; i < static_cast<int>(bots.size()); ++i) {
                    if (i == focusPrimary || !botAliveOnArena(i)) continue;
                    const float d = std::hypot(bp.pos.x - bots[i].pos.x, bp.pos.z - bots[i].pos.z);
                    if (d <= bestDist) {
                        bestDist = d;
                        bestSec = i;
                    }
                }
                focusSecondary = bestSec;
            }
        } else {
            focusSecondary = -1;
        }

        Vec3 wantTgt = overviewTarget;
        float pairSep = 0.f;
        if (botOnArena(focusPrimary) && botOnArena(focusSecondary) && focusSecondary != focusPrimary) {
            const auto& bp = bots[focusPrimary];
            const auto& bs = bots[focusSecondary];
            const float sep = std::hypot(bp.pos.x - bs.pos.x, bp.pos.z - bs.pos.z);
            if (sep <= 7.5f) {
                focusPaired = true;
                pairSep = sep;
                wantTgt = {(bp.pos.x + bs.pos.x) * 0.5f, (bp.pos.y + bs.pos.y) * 0.5f, (bp.pos.z + bs.pos.z) * 0.5f};
            } else {
                focusPaired = false;
                wantTgt = bp.pos;
            }
        } else if (botOnArena(focusPrimary)) {
            focusPaired = false;
            wantTgt = bots[focusPrimary].pos;
        } else {
            focusPaired = false;
            wantTgt = overviewTarget;
        }

        if (hasFloorY) wantTgt.y = std::max(wantTgt.y, floorY + 0.25f);
        if (!initialized || safeDt <= 0.f) {
            smoothTarget = wantTgt;
        } else {
            const float ta = 1.f - std::exp(-2.2f * safeDt);
            smoothTarget.x += (wantTgt.x - smoothTarget.x) * ta;
            smoothTarget.y += (wantTgt.y - smoothTarget.y) * ta;
            smoothTarget.z += (wantTgt.z - smoothTarget.z) * ta;
        }

        const float altSc = std::clamp(altitudeScale, 0.55f, 1.8f);
        const float baseAlt = std::clamp(8.5f + pairSep * 0.55f, 8.5f, 13.5f) * altSc;
        const float wantAlt = std::max(5.0f, baseAlt + std::sin(phase * 0.16f) * 0.9f);
        const float sweepHalfLen = std::clamp(6.5f + pairSep * 0.45f, 6.5f, 11.0f) * std::clamp(altSc, 0.75f, 1.4f);

        const float along = std::sin(phase * 0.20f) * sweepHalfLen;
        const float cross = std::sin(phase * 0.40f + 0.55f) * (sweepHalfLen * 0.44f);
        const float ch = std::cos(cruiseHeading);
        const float sh = std::sin(cruiseHeading);
        float offX = along * ch - cross * sh;
        float offZ = along * sh + cross * ch;
        const float hLen = std::hypot(offX, offZ);
        if (hLen < 2.0f) {
            offX = -sh * 2.0f;
            offZ = ch * 2.0f;
        }

        const Vec3 rawOff{offX, wantAlt, offZ};
        const float rawLen = std::max(2.0f, std::sqrt(rawOff.x * rawOff.x + rawOff.y * rawOff.y + rawOff.z * rawOff.z));
        const Vec3 rayDir{rawOff.x / rawLen, rawOff.y / rawLen, rawOff.z / rawLen};

        float targetLen = rawLen;
        if (raycast) {
            const float hitDist = raycast({smoothTarget.x, smoothTarget.y + 0.35f, smoothTarget.z}, rayDir, rawLen);
            if (hitDist < rawLen) targetLen = std::max(3.0f, hitDist - 0.45f);
        }
        if (!initialized || safeDt <= 0.f) {
            distSmooth = targetLen;
        } else {
            const float rate = (targetLen < distSmooth) ? 10.f : 3.5f;
            distSmooth += (targetLen - distSmooth) * (1.f - std::exp(-rate * safeDt));
        }

        Vec3 camPos{smoothTarget.x + rayDir.x * distSmooth,
                    smoothTarget.y + rayDir.y * distSmooth,
                    smoothTarget.z + rayDir.z * distSmooth};
        if (hasFloorY) camPos.y = std::max(camPos.y, floorY + 2.5f);

        const Vec3 fwd = normalize3({smoothTarget.x - camPos.x, smoothTarget.y - camPos.y, smoothTarget.z - camPos.z},
                                    {0.f, -1.f, 0.f});
        const Vec3 refUp = (std::abs(fwd.y) > 0.995f) ? Vec3{0.f, 0.f, -1.f} : Vec3{0.f, 1.f, 0.f};
        const Vec3 right = normalize3(cross3(fwd, refUp), {1.f, 0.f, 0.f});
        const Vec3 trueUp = cross3(right, fwd);
        const float bankRad = std::clamp(std::cos(phase * 0.40f + 0.55f) * 2.5f * kDegToRad,
                                         -4.f * kDegToRad, 4.f * kDegToRad);
        const float cb = std::cos(bankRad);
        const float sb = std::sin(bankRad);
        const Vec3 up = normalize3({trueUp.x * cb + right.x * sb,
                                    trueUp.y * cb + right.y * sb,
                                    trueUp.z * cb + right.z * sb},
                                   refUp);

        initialized = true;
        return CamPose{camPos, smoothTarget, up, 42.f};
    }
};

}  // namespace ra2::cam
