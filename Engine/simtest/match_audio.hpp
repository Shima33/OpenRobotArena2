#pragma once
// Match motor and crowd audio pools extracted from simtest/main.cpp.
#include <string>
#include <vector>

#include "audio/audio_engine.hpp"
#include "audio/crowd_director.hpp"
#include "sim/physics_world.hpp"
#include "sim_types.hpp"

constexpr int kMaxMotorVoices = 16;

struct MotorAudioPool {
    static int maxVoices() { return kMaxMotorVoices; }
    struct VoiceSlot {
        ra2::audio::AudioEngine::LoopId loopId = ra2::audio::AudioEngine::kInvalidLoop;
        int botSlot = -1;
        bool isWeapon = false;
        std::string clip;
        float curVol = 0.f;
        float curPitch = 1.f;
        float curPan = 0.5f;
        bool inUse = false;
    };
    VoiceSlot voices[16]{};

    void stopAll(ra2::audio::AudioEngine& audio);
    void destroyAll(ra2::audio::AudioEngine& audio);
    void update(float dt, float timeScale, ra2::audio::AudioEngine& audio,
                const ra2::sim::PhysicsWorld* physics, const std::vector<BotSimState>& sim,
                bool inMatch, bool paused);
};

struct CrowdAudioPlayer {
    ra2::audio::CrowdAudioDirector director;
    ra2::audio::AudioEngine::LoopId ambientLoop = ra2::audio::AudioEngine::kInvalidLoop;
    ra2::audio::AudioEngine::LoopId bedLoop = ra2::audio::AudioEngine::kInvalidLoop;
    ra2::audio::AudioEngine::LoopId prevBedLoop = ra2::audio::AudioEngine::kInvalidLoop;
    ra2::audio::AudioEngine::LoopId chantLoop = ra2::audio::AudioEngine::kInvalidLoop;
    std::string curBedClip;
    std::string curChantClip;
    float bedTargetVol = 0.32f;
    float bedFade = 1.f;
    float prevBedVol = 0.f;
    float prevBedFade = 0.f;
    float chantFade = 0.f;
    int lastCountdownSec = -1;
    bool prevKothScoring = false;
    float lastImmobileBeepT = -1.f;
    std::vector<ra2::audio::OneShotCmd> tmpOneShots;

    void emitOneShots(ra2::audio::AudioEngine& audio, const std::vector<ra2::audio::OneShotCmd>& cmds);
    void onDamageHit(ra2::audio::AudioEngine& audio, bool active, float dmg, bool isCrit, bool isFracture);
    void onElimination(ra2::audio::AudioEngine& audio, bool active, bool matchEnding);
    void stopAll(ra2::audio::AudioEngine& audio);
    void destroyAll(ra2::audio::AudioEngine& audio);
    void update(float dt, ra2::audio::AudioEngine& audio, bool active, bool matchOver);
};
