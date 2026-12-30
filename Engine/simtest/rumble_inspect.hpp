#pragma once

#include <cmath>
#include <vector>

#include "game/combat.hpp"

namespace ra2 {

struct RumblePickCandidate {
    int slotIdx = -1;
    float screenX = 0.f;
    float screenY = 0.f;
    float depth = 0.f;
};

// Picks the closest in-front-of-camera bot within `maxRadiusPx` of `(pickX, pickY)`.
// Near-ties (within 4 px^2) prefer the bot closer to the camera (smaller `depth`).
inline int pickRumbleBotScreenFallback(float pickX, float pickY,
                                       const std::vector<RumblePickCandidate>& cands,
                                       float maxRadiusPx = 28.f) {
    const float maxR2 = maxRadiusPx * maxRadiusPx;
    int bestSlot = -1;
    float bestDist2 = maxR2 + 1.f;
    float bestDepth = 1e30f;
    for (const RumblePickCandidate& c : cands) {
        if (c.slotIdx < 0 || c.depth <= 0.f) continue;
        const float dx = c.screenX - pickX;
        const float dy = c.screenY - pickY;
        const float d2 = dx * dx + dy * dy;
        if (d2 > maxR2) continue;
        const bool betterDist = (d2 + 4.0f < bestDist2);
        const bool tieCloser = (std::fabs(d2 - bestDist2) <= 4.0f && c.depth < bestDepth);
        if (bestSlot < 0 || betterDist || tieCloser) {
            bestSlot = c.slotIdx;
            bestDist2 = d2;
            bestDepth = c.depth;
        }
    }
    return bestSlot;
}

struct RumbleRankInfo {
    int rank = 0;
    int total = 0;
};

inline RumbleRankInfo computeRumbleBotRank(int slotIdx,
                                           const std::vector<int>& scores,
                                           const std::vector<bool>& eliminated,
                                           const std::vector<bool>& loaded) {
    const int n = static_cast<int>(loaded.size());
    int total = 0;
    for (int i = 0; i < n; ++i) {
        if (loaded[static_cast<size_t>(i)]) ++total;
    }
    if (slotIdx < 0 || slotIdx >= n || !loaded[static_cast<size_t>(slotIdx)] ||
        slotIdx >= static_cast<int>(scores.size()) || slotIdx >= static_cast<int>(eliminated.size())) {
        return {0, total};
    }
    const int myScore = scores[static_cast<size_t>(slotIdx)];
    const bool myElim = eliminated[static_cast<size_t>(slotIdx)];
    int rank = 1;
    for (int i = 0; i < n; ++i) {
        if (i == slotIdx || !loaded[static_cast<size_t>(i)]) continue;
        if (i >= static_cast<int>(scores.size()) || i >= static_cast<int>(eliminated.size())) continue;
        const int oScore = scores[static_cast<size_t>(i)];
        const bool oElim = eliminated[static_cast<size_t>(i)];
        if (oScore > myScore ||
            (oScore == myScore && !oElim && myElim) ||
            (oScore == myScore && oElim == myElim && i < slotIdx)) {
            ++rank;
        }
    }
    return {rank, total};
}

struct IntactPartsCount {
    int intact = 0;
    int total = 0;
};

inline IntactPartsCount countIntactComponents(const ra2::combat::BotCombatState& combat) {
    IntactPartsCount out;
    for (const auto& c : combat.comps) {
        if (c.isChassis) continue;
        if (!c.damageable && c.maxHp <= 0.f) continue;
        ++out.total;
        if (c.detachState == 0) ++out.intact;
    }
    return out;
}

}  // namespace ra2
