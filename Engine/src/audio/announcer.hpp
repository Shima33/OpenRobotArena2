#pragma once
// Priority announcer queue and stock Robot Arena 2 voiceover / intro music catalog.
// Pure C++20 (no raylib dependency) so unit tests in ra2_jolt_smoke can test it directly.
// Note: Misc_* combat callouts are intentionally omitted to match retail Robot Arena 2.exe;
// arena-specific Hazard_* / Misc_* callouts belong to Milestone 5's arena script triggers.
#include <algorithm>
#include <cctype>
#include <cstddef>
#include <cstdint>
#include <string>
#include <utility>
#include <vector>

namespace ra2::audio {

enum class AnnouncerPriority : std::uint8_t {
    Low = 0,
    Normal = 1,
    High = 2,
    Critical = 3,
};

struct AnnouncerItem {
    std::string clip;
    AnnouncerPriority priority = AnnouncerPriority::Normal;
    float volume = 0.90f;
    float maxWaitSecs = 6.0f;
    float age = 0.0f;
    bool interruptLower = false;
};

struct AnnouncerAction {
    bool stopCurrent = false;
    std::string playClip;
    float volume = 0.90f;
};

class AnnouncerQueue {
public:
    static constexpr size_t kMaxPending = 6;
    static constexpr float kBreathGapSecs = 0.18f;

    void clear() {
        queue_.clear();
        currentPlaying_ = false;
        currentClip_.clear();
        currentPriority_ = AnnouncerPriority::Low;
        gapTimer_ = 0.0f;
    }

    size_t pendingCount() const { return queue_.size(); }
    bool isBusy() const { return currentPlaying_ || !queue_.empty(); }

    void enqueue(std::string clip,
                 AnnouncerPriority priority = AnnouncerPriority::Normal,
                 float volume = 0.90f,
                 float maxWaitSecs = 6.0f,
                 bool interruptLower = false) {
        if (clip.empty()) return;
        if (currentPlaying_ && clip == currentClip_) return;
        for (const AnnouncerItem& it : queue_) {
            if (it.clip == clip) return;
        }
        AnnouncerItem item;
        item.clip = std::move(clip);
        item.priority = priority;
        item.volume = std::clamp(volume, 0.0f, 1.5f);
        item.maxWaitSecs = std::max(0.05f, maxWaitSecs);
        item.age = 0.0f;
        item.interruptLower = interruptLower;

        if (queue_.size() >= kMaxPending) {
            // Drop oldest lowest-priority queued item only if incoming is strictly higher priority.
            size_t dropIdx = 0;
            for (size_t i = 1; i < queue_.size(); ++i) {
                if (queue_[i].priority < queue_[dropIdx].priority) dropIdx = i;
            }
            if (item.priority <= queue_[dropIdx].priority) return;
            queue_.erase(queue_.begin() + static_cast<std::ptrdiff_t>(dropIdx));
        }
        queue_.push_back(std::move(item));
    }

    AnnouncerAction step(float dt, bool voiceStillPlaying) {
        const float stepDt = std::max(0.0f, dt);
        for (AnnouncerItem& it : queue_) it.age += stepDt;
        queue_.erase(
            std::remove_if(queue_.begin(), queue_.end(),
                           [](const AnnouncerItem& it) { return it.age > it.maxWaitSecs; }),
            queue_.end());

        auto bestIdx = [&]() -> size_t {
            size_t bi = 0;
            for (size_t i = 1; i < queue_.size(); ++i) {
                if (queue_[i].priority > queue_[bi].priority) bi = i;
            }
            return bi;
        };

        AnnouncerAction out;
        if (voiceStillPlaying) {
            currentPlaying_ = true;
            if (!queue_.empty()) {
                const size_t bi = bestIdx();
                if (queue_[bi].interruptLower && queue_[bi].priority > currentPriority_) {
                    AnnouncerItem item = std::move(queue_[bi]);
                    queue_.erase(queue_.begin() + static_cast<std::ptrdiff_t>(bi));
                    currentPriority_ = item.priority;
                    currentClip_ = item.clip;
                    gapTimer_ = 0.0f;
                    out.stopCurrent = true;
                    out.playClip = std::move(item.clip);
                    out.volume = item.volume;
                }
            }
            return out;
        }

        if (currentPlaying_) {
            currentPlaying_ = false;
            currentClip_.clear();
            bool immediate = false;
            if (!queue_.empty()) {
                const size_t bi = bestIdx();
                immediate = queue_[bi].interruptLower || queue_[bi].priority == AnnouncerPriority::Critical;
            }
            gapTimer_ = immediate ? 0.0f : kBreathGapSecs;
        }

        if (gapTimer_ > 0.0f) {
            gapTimer_ = std::max(0.0f, gapTimer_ - stepDt);
        }
        if (gapTimer_ <= 0.0f && !queue_.empty()) {
            const size_t bi = bestIdx();
            AnnouncerItem item = std::move(queue_[bi]);
            queue_.erase(queue_.begin() + static_cast<std::ptrdiff_t>(bi));
            currentPlaying_ = true;
            currentPriority_ = item.priority;
            currentClip_ = item.clip;
            out.stopCurrent = false;
            out.playClip = std::move(item.clip);
            out.volume = item.volume;
        }
        return out;
    }

private:
    std::vector<AnnouncerItem> queue_;
    bool currentPlaying_ = false;
    std::string currentClip_;
    AnnouncerPriority currentPriority_ = AnnouncerPriority::Low;
    float gapTimer_ = 0.0f;
};

inline std::string toLowerCopy(std::string s) {
    for (char& ch : s) ch = static_cast<char>(std::tolower(static_cast<unsigned char>(ch)));
    return s;
}

inline std::vector<std::string> prefixAnnouncerPaths(std::initializer_list<const char*> files) {
    std::vector<std::string> out;
    out.reserve(files.size());
    for (const char* f : files) out.emplace_back(std::string("sounds\\announcers\\") + f);
    return out;
}

inline std::vector<std::string> arenaWelcomeLines(const std::string& arenaPathOrName) {
    const std::string low = toLowerCopy(arenaPathOrName);
    auto has = [&](const char* k) { return low.find(k) != std::string::npos; };
    if (has("bridge")) {
        return prefixAnnouncerPaths({"Arena_Bridge_Welcome.wav", "Arena_Bridge_Enter.wav", "Arena_Bridge_PayToll.wav"});
    }
    if (has("clawtop")) {
        return prefixAnnouncerPaths({"Arena_Clawtop_Welcome.wav", "Arena_Clawtop_Enter.wav"});
    }
    if (has("combat") || has("\\box") || has("/box")) {
        return prefixAnnouncerPaths({"Arena_CombatZone.wav", "Arena_Combat_CageOfSteel.wav", "Arena_Combat_Enter.wav", "box_intro.wav"});
    }
    if (has("compressor")) {
        return prefixAnnouncerPaths({"Arena_Compressor_Welcome.wav", "Arena_Compressor_Enter.wav"});
    }
    if (has("electric")) {
        return prefixAnnouncerPaths({"Arena_Electric_Welcome.wav", "Arena_Electric_Enter.wav"});
    }
    if (has("flextop")) {
        return prefixAnnouncerPaths({"Arena_Flextop_Welcome.wav", "Arena_Flextop_Enter.wav"});
    }
    if (has("half")) {
        return prefixAnnouncerPaths({"Arena_Half_Welcome.wav", "Arena_Half_Enter.wav", "Arena_Half_HalfCircleEnter.wav", "Arena_Half_HammerWelcome.wav"});
    }
    if (has("hilltop") || has("kingofhill")) {
        return prefixAnnouncerPaths({"Arena_Hilltop_Welcome.wav", "Arena_Hilltop_Enter.wav"});
    }
    if (has("lumazone")) {
        return prefixAnnouncerPaths({"Arena_Lumazone_Welcome.wav", "Arena_Lumazone_Enter.wav"});
    }
    if (has("octagon")) {
        return prefixAnnouncerPaths({"Arena_Octagon_Welcome.wav", "Arena_Octagon_Enter.wav"});
    }
    if (has("parkinglot")) {
        return prefixAnnouncerPaths({"Arena_ParkingLot_Welcome.wav", "Arena_ParkingLot_Enter.wav"});
    }
    if (has("skull")) {
        return prefixAnnouncerPaths({"Arena_Skull_Welcome.wav", "Arena_Skull_Enter.wav"});
    }
    return prefixAnnouncerPaths({"Arena_NowhereToHide.wav", "Intro_GreatMatchComingYourWay.wav", "Intro_TheFansAreReady.wav", "Intro_HoldOnToYourSeats.wav"});
}

inline std::vector<std::string> arenaFlavorIntroLines(const std::string& arenaPathOrName) {
    const std::string low = toLowerCopy(arenaPathOrName);
    auto has = [&](const char* k) { return low.find(k) != std::string::npos; };
    if (has("clawtop")) {
        return prefixAnnouncerPaths({"Intro_Clawtop_FlamesWillLeaveMarks.wav", "Intro_Clawtop_ReachOutAndGrab.wav", "Intro_Clawtop_SpeaksSoftlyBigClaws.wav"});
    }
    if (has("compressor")) {
        return prefixAnnouncerPaths({"Intro_Compressor_ArenaHasLotsOfLove.wav", "Intro_Compressor_ArenaWillPutTheSqueezeOnYou.wav",
                                     "Intro_Compressor_HugsByThisArena.wav", "Intro_Compressor_OneStopWeightLoss.wav",
                                     "Intro_Compressor_WatchOutForSqueezePlay.wav"});
    }
    if (has("electric")) {
        return prefixAnnouncerPaths({"Intro_Electric_1000WattsofEnergy.wav", "Intro_Electric_BenFranklinDiscoverdElectricty.wav",
                                     "Intro_Electric_HighVoltageAction.wav", "Intro_Electric_PrepareToBeZapped.wav",
                                     "Intro_Electric_ShockingExperience.wav", "Intro_Electric_WattsofEnergy.wav"});
    }
    if (has("flextop")) {
        return prefixAnnouncerPaths({"Intro_Flextop_YouWillNeedYourSeaLegs.wav"});
    }
    if (has("hilltop") || has("kingofhill")) {
        return prefixAnnouncerPaths({"Intro_Hilltop_AreYouWorthyToBeKing.wav"});
    }
    if (has("parkinglot")) {
        return prefixAnnouncerPaths({"Intro_ParkingLot_WatchOutForFallingObjects.wav", "Intro_ParkingLot_WhatABeautifulDay.wav"});
    }
    if (has("skull")) {
        return prefixAnnouncerPaths({"Intro_Skull_MostWorthyUnscathed.wav", "Intro_Skull_NotAviodGazeFromSkull.wav",
                                     "Intro_Skull_NotToAngerRestlessSpirits.wav", "Intro_Skull_WatchOutForHypnoticStare.wav"});
    }
    return prefixAnnouncerPaths({"Bots_CrowdPoisedBotsArmed.wav", "Bots_FansLoveTheseBots.wav",
                                 "Bots_SeeingInterestingDesigns.wav", "Bots_YouCanFeelTension.wav",
                                 "Intro_PerfectEveningForDestruction.wav", "Intro_FansAreRestless.wav"});
}

inline const std::vector<std::string>& readyLines() {
    static const std::vector<std::string> kLines = prefixAnnouncerPaths({
        "Ready_AllOpponentsReady.wav",
        "Ready_BotsAreReady.wav",
        "Ready_LetDestructionBegin.wav",
        "Ready_ReadyToGetUnderway.wav",
    });
    return kLines;
}

inline const std::vector<std::string>& beginLines() {
    static const std::vector<std::string> kLines = prefixAnnouncerPaths({
        "Begin_AndWereOff.wav",
        "Begin_BuzzerSignalsStart.wav",
        "Begin_HereWeGo.wav",
        "Begin_KickMatchInGear.wav",
        "Begin_LetsBegin.wav",
        "Begin_MayStrongestWin.wav",
    });
    return kLines;
}

inline const std::vector<std::string>& endLines() {
    static const std::vector<std::string> kLines = prefixAnnouncerPaths({
        "End_GreatMatch.wav",
        "End_MatchIsDone.wav",
        "End_MatchIsOver.wav",
    });
    return kLines;
}

inline const std::vector<std::string>& introMusicTracks() {
    static const std::vector<std::string> kTracks = {
        "sounds\\intro_music\\aggression.wav",
        "sounds\\intro_music\\embattled.wav",
        "sounds\\intro_music\\hopp_club.wav",
        "sounds\\intro_music\\smell_glue.wav",
        "sounds\\intro_music\\tool_rage.wav",
        "sounds\\intro_music\\whatgame_loop.wav",
    };
    return kTracks;
}

inline const char* matchEndMusicTrack() {
    return "sounds\\intro_music\\hopp_club.wav";
}

}  // namespace ra2::audio
