#pragma once
// Pure header-only state and elimination logic for the Annihilator game mode
// (6 competitors start; each round cuts 1 bot on knockout or clock expiry,
// then restarts with damage reset until 1 champion remains).
#include <algorithm>
#include <string>
#include <vector>

namespace ra2 {

struct AnnihilatorCompetitorSnap {
    int slot = -1;
    std::string name;
    bool eliminated = false;
    int elimReasonCode = 0;  // 0=None, 1=Immobile, 2=RingOut, 3=Destroyed
    int points = 0;
    float chassisHpFrac = 1.f;
    float totalHpFrac = 1.f;
};

struct AnnihilatorElimRecord {
    int round = 0;
    int slot = -1;
    std::string name;
    std::string reason;
    int points = 0;
};

struct AnnihilatorState {
    bool active = false;
    int initialCount = 0;
    int round = 1;
    std::vector<bool> inTournament;
    bool roundOver = false;
    bool tournamentOver = false;
    int lastElimSlot = -1;
    std::string lastElimName;
    std::string lastElimReason;
    int lastElimPoints = 0;
    int championSlot = -1;
    float nextRoundCountdown = 0.f;
    std::vector<AnnihilatorElimRecord> elimHistory;

    void clear() {
        active = false;
        initialCount = 0;
        round = 1;
        inTournament.clear();
        roundOver = false;
        tournamentOver = false;
        lastElimSlot = -1;
        lastElimName.clear();
        lastElimReason.clear();
        lastElimPoints = 0;
        championSlot = -1;
        nextRoundCountdown = 0.f;
        elimHistory.clear();
    }

    void startTournament(const std::vector<bool>& loadedMask) {
        clear();
        active = true;
        inTournament = loadedMask;
        for (bool b : inTournament) {
            if (b) ++initialCount;
        }
        round = 1;
        if (initialCount <= 1) {
            tournamentOver = true;
            roundOver = true;
            for (int i = 0; i < static_cast<int>(inTournament.size()); ++i) {
                if (inTournament[i]) { championSlot = i; break; }
            }
        }
    }

    int activeCount() const {
        int n = 0;
        for (bool b : inTournament) if (b) ++n;
        return n;
    }

    int totalRounds() const {
        return std::max(1, initialCount - 1);
    }

    bool isActive(int slot) const {
        return slot >= 0 && slot < static_cast<int>(inTournament.size()) && inTournament[slot];
    }

    bool isFinalRound() const {
        return activeCount() <= 2;
    }

    static const char* reasonLabelForCode(int code) {
        switch (code) {
            case 3: return "Destroyed";
            case 2: return "Eliminated";
            case 1: return "Immobilized";
            default: return "Eliminated";
        }
    }

    // Returns the single slot eliminated this round, or -1 if the round continues.
    int pickEliminatedSlot(const std::vector<AnnihilatorCompetitorSnap>& snaps,
                           bool timeExpired,
                           std::string& outReason) const {
        auto worstOrder = [](const AnnihilatorCompetitorSnap& a, const AnnihilatorCompetitorSnap& b) {
            if (a.points != b.points) return a.points < b.points;
            if (a.chassisHpFrac != b.chassisHpFrac) return a.chassisHpFrac < b.chassisHpFrac;
            if (a.totalHpFrac != b.totalHpFrac) return a.totalHpFrac < b.totalHpFrac;
            return a.slot > b.slot;
        };

        const AnnihilatorCompetitorSnap* bestKo = nullptr;
        for (const auto& s : snaps) {
            if (!isActive(s.slot) || !s.eliminated) continue;
            if (!bestKo || worstOrder(s, *bestKo)) bestKo = &s;
        }
        if (bestKo) {
            outReason = reasonLabelForCode(bestKo->elimReasonCode);
            return bestKo->slot;
        }

        if (timeExpired) {
            const AnnihilatorCompetitorSnap* worst = nullptr;
            for (const auto& s : snaps) {
                if (!isActive(s.slot)) continue;
                if (!worst || worstOrder(s, *worst)) worst = &s;
            }
            if (worst) {
                outReason = "Lowest Score (Time Up)";
                return worst->slot;
            }
        }
        return -1;
    }

    bool finishRound(int elimSlot, const std::string& elimName, const std::string& reason, int elimPoints) {
        if (!active || roundOver || tournamentOver || !isActive(elimSlot)) return false;
        elimHistory.push_back({round, elimSlot, elimName, reason, elimPoints});
        lastElimSlot = elimSlot;
        lastElimName = elimName;
        lastElimReason = reason;
        lastElimPoints = elimPoints;
        inTournament[elimSlot] = false;
        roundOver = true;
        if (activeCount() <= 1) {
            tournamentOver = true;
            nextRoundCountdown = 0.f;
            championSlot = -1;
            for (int i = 0; i < static_cast<int>(inTournament.size()); ++i) {
                if (inTournament[i]) { championSlot = i; break; }
            }
        } else {
            tournamentOver = false;
            nextRoundCountdown = 4.0f;
        }
        return true;
    }

    void beginNextRound() {
        if (!active || tournamentOver) return;
        ++round;
        roundOver = false;
        nextRoundCountdown = 0.f;
    }
};

}  // namespace ra2
