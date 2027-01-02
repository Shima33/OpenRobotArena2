// Match motor and crowd audio pools extracted from simtest/main.cpp.
#include "match_audio.hpp"

#include <algorithm>
#include <cmath>
#include <map>
#include <string>
#include <vector>

using namespace ra2;

void MotorAudioPool::stopAll(ra2::audio::AudioEngine& audio) {
    for (VoiceSlot& v : voices) {
        if (v.loopId != ra2::audio::AudioEngine::kInvalidLoop) {
            audio.setLoopState(v.loopId, false, 0.f);
        }
        v.inUse = false;
        v.curVol = 0.f;
    }
}

void MotorAudioPool::destroyAll(ra2::audio::AudioEngine& audio) {
    for (VoiceSlot& v : voices) {
        if (v.loopId != ra2::audio::AudioEngine::kInvalidLoop) {
            audio.destroyLoop(v.loopId);
        }
        v = VoiceSlot{};
    }
}

void MotorAudioPool::update(float dt, float timeScale, ra2::audio::AudioEngine& audio,
            const ra2::sim::PhysicsWorld* physics, const std::vector<BotSimState>& sim,
            bool inMatch, bool paused) {
    if (!audio.isEnabled() || !physics || !inMatch || paused) {
        stopAll(audio);
        return;
    }

    struct GroupAgg {
        bool isWeapon = false;
        std::string clip;
        float omega = 0.f;
        float pwrScale = 0.f;
        bool commanded = false;
        float ratedGain = 20.f;
        float ratedSpeed = 24.f;
        ra2::Vec3 pos{};
    };
    struct Candidate {
        int botSlot = -1;
        bool isWeapon = false;
        std::string clip;
        float volume = 0.f;
        float pitch = 1.f;
        float pan = 0.5f;
    };

    std::vector<Candidate> cands;
    std::vector<GroupAgg> botGroups;
    const ra2::Vec3 lisPos = audio.listenerPos();
    const ra2::Vec3 lisRight = audio.listenerRight();

    for (size_t s = 0; s < sim.size(); ++s) {
        const auto& st = sim[s];
        if (st.eliminated || st.dropBody == ra2::sim::kInvalidBody || st.drives.empty()) continue;

        const float elecScale = physics->botPowerStatus(static_cast<int>(s)).elecScale;
        const auto bodyPos = physics->position(st.dropBody);
        botGroups.clear();

        for (const Drive& d : st.drives) {
            if (d.detached || d.motorSound.empty()) continue;
            const bool isWeapon = (!d.isSteering && d.wheel < 0 && d.burst < 0 && d.slider < 0 && d.piston < 0);
            const float compHp = st.combat.compHpScale(d.comp);
            const float pwrScale = std::clamp(elecScale * compHp, 0.f, 1.f);
            const bool commanded = (std::fabs(d.lastThrottle) > 0.05f);

            float omega = 0.f;
            float ratedSpd = 24.f;
            ra2::Vec3 pos{bodyPos.x, bodyPos.y, bodyPos.z};
            if (isWeapon) {
                if (d.bodyIdx < 0 || d.bodyIdx >= static_cast<int>(st.simBodies.size()) ||
                    d.parentBodyIdx < 0 || d.parentBodyIdx >= static_cast<int>(st.simBodies.size())) {
                    continue;
                }
                const auto bAxle = st.simBodies[d.bodyIdx];
                const auto bParent = st.simBodies[d.parentBodyIdx];
                if (bAxle == ra2::sim::kInvalidBody || bParent == ra2::sim::kInvalidBody) continue;
                const auto wa = physics->angularVelocity(bAxle);
                const auto wp = physics->angularVelocity(bParent);
                const float dx = wa.x - wp.x, dy = wa.y - wp.y, dz = wa.z - wp.z;
                omega = std::sqrt(dx * dx + dy * dy + dz * dz);
                ratedSpd = (d.speed > 0.f) ? (d.hingeLimited ? d.speed : ra2::sim::ra2EffectiveSpinSpeed(d.speed)) : 24.f;
                const auto ap = physics->position(bAxle);
                pos = {ap.x, ap.y, ap.z};
            } else if (d.isSteering && d.wheel >= 0) {
                ratedSpd = (d.speed > 0.f) ? d.speed : 28.f;
                const float cmdOmega = std::fabs(d.lastThrottle) * ratedSpd * pwrScale;
                const auto vLin = physics->linearVelocity(st.dropBody);
                const float rollOmega = std::min(ratedSpd, std::sqrt(vLin.x * vLin.x + vLin.y * vLin.y + vLin.z * vLin.z) / 0.22f);
                omega = commanded ? std::max(cmdOmega, rollOmega * 0.5f) : 0.f;
            } else if (d.wheel >= 0) {
                float actualOmega = 0.f;
                if (d.bodyIdx >= 0 && d.bodyIdx < static_cast<int>(st.simBodies.size()) &&
                    d.parentBodyIdx >= 0 && d.parentBodyIdx < static_cast<int>(st.simBodies.size())) {
                    const auto bAxle = st.simBodies[d.bodyIdx];
                    const auto bParent = st.simBodies[d.parentBodyIdx];
                    if (bAxle != ra2::sim::kInvalidBody && bParent != ra2::sim::kInvalidBody) {
                        const auto wa = physics->angularVelocity(bAxle);
                        const auto wp = physics->angularVelocity(bParent);
                        const float dx = wa.x - wp.x, dy = wa.y - wp.y, dz = wa.z - wp.z;
                        actualOmega = std::sqrt(dx * dx + dy * dy + dz * dz);
                    }
                }
                ratedSpd = (d.speed > 0.f) ? d.speed : 24.f;
                const float cmdOmega = std::fabs(d.lastThrottle) * ratedSpd * pwrScale;
                omega = commanded ? std::max(actualOmega, cmdOmega * 0.45f) : actualOmega;
            } else {
                continue;
            }

            GroupAgg* grp = nullptr;
            for (GroupAgg& g : botGroups) {
                if (g.isWeapon == isWeapon && g.clip == d.motorSound) {
                    grp = &g;
                    break;
                }
            }
            if (!grp) {
                botGroups.push_back({isWeapon, d.motorSound, omega, pwrScale, commanded, d.gain, ratedSpd, pos});
            } else {
                grp->commanded = grp->commanded || commanded;
                const float curRatio = omega / std::max(1.f, ratedSpd);
                const float grpRatio = grp->omega / std::max(1.f, grp->ratedSpeed);
                if (curRatio >= grpRatio) {
                    grp->omega = omega;
                    grp->ratedSpeed = ratedSpd;
                    grp->pwrScale = std::max(grp->pwrScale, pwrScale);
                    grp->ratedGain = std::max(grp->ratedGain, d.gain);
                    grp->pos = pos;
                }
            }
        }

        for (const GroupAgg& g : botGroups) {
            ra2::audio::MotorAudioParams mp =
                ra2::audio::computeMotorAudio(g.omega, g.pwrScale, g.commanded, g.isWeapon, g.ratedGain, g.ratedSpeed);
            if (!mp.active) continue;
            if (timeScale < 1.f) mp.pitch *= std::max(0.55f, timeScale);
            const ra2::audio::SpatialParams sp =
                ra2::audio::computeSpatial(g.pos, lisPos, lisRight, mp.volume, 12.0f, 90.0f);
            if (!sp.audible) continue;
            cands.push_back({static_cast<int>(s), g.isWeapon, g.clip, sp.volume, mp.pitch, sp.pan});
        }
    }

    constexpr int kMaxVoices = 16;
    if (cands.size() > static_cast<size_t>(kMaxVoices)) {
        std::partial_sort(cands.begin(), cands.begin() + kMaxVoices, cands.end(),
                          [](const Candidate& a, const Candidate& b) { return a.volume > b.volume; });
        cands.resize(static_cast<size_t>(kMaxVoices));
    }

    bool voiceMatched[kMaxVoices] = {};
    std::vector<bool> candMatched(cands.size(), false);

    // 1. Keep existing active voices on matching (botSlot, isWeapon, clip) to avoid seams/re-seeks.
    for (size_t ci = 0; ci < cands.size(); ++ci) {
        const Candidate& c = cands[ci];
        for (int vi = 0; vi < kMaxVoices; ++vi) {
            VoiceSlot& v = voices[vi];
            if (v.inUse && !voiceMatched[vi] && v.botSlot == c.botSlot &&
                v.isWeapon == c.isWeapon && v.clip == c.clip) {
                voiceMatched[vi] = true;
                candMatched[ci] = true;
                const float cdt = std::clamp(dt, 0.001f, 0.1f);
                const float alpha = 1.f - std::exp(-cdt / 0.055f);
                v.curVol += (c.volume - v.curVol) * alpha;
                v.curPitch += (c.pitch - v.curPitch) * alpha;
                v.curPan += (c.pan - v.curPan) * alpha;
                audio.setLoopState(v.loopId, true, v.curVol, v.curPitch, v.curPan);
                break;
            }
        }
    }

    // 2. Assign new top candidates into free or reusable voice slots.
    for (size_t ci = 0; ci < cands.size(); ++ci) {
        if (candMatched[ci]) continue;
        const Candidate& c = cands[ci];
        int slotIdx = -1;
        for (int vi = 0; vi < kMaxVoices; ++vi) {
            if (!voices[vi].inUse && !voiceMatched[vi] &&
                voices[vi].loopId != ra2::audio::AudioEngine::kInvalidLoop && voices[vi].clip == c.clip) {
                slotIdx = vi;
                break;
            }
        }
        if (slotIdx < 0) {
            for (int vi = 0; vi < kMaxVoices; ++vi) {
                if (!voices[vi].inUse && !voiceMatched[vi]) {
                    slotIdx = vi;
                    break;
                }
            }
        }
        if (slotIdx < 0) {
            float minVol = 1e9f;
            for (int vi = 0; vi < kMaxVoices; ++vi) {
                if (!voiceMatched[vi] && voices[vi].curVol < minVol) {
                    minVol = voices[vi].curVol;
                    slotIdx = vi;
                }
            }
        }
        if (slotIdx < 0) continue;

        VoiceSlot& v = voices[slotIdx];
        if (v.loopId == ra2::audio::AudioEngine::kInvalidLoop || v.clip != c.clip) {
            if (v.loopId != ra2::audio::AudioEngine::kInvalidLoop) audio.destroyLoop(v.loopId);
            const float phase = std::fmod(static_cast<float>(c.botSlot) * 0.37f + (c.isWeapon ? 0.51f : 0.f), 0.90f);
            v.loopId = audio.createLoop(c.clip, phase);
            v.clip = c.clip;
        }
        if (v.loopId == ra2::audio::AudioEngine::kInvalidLoop) continue;
        v.botSlot = c.botSlot;
        v.isWeapon = c.isWeapon;
        v.curVol = c.volume;
        v.curPitch = c.pitch;
        v.curPan = c.pan;
        v.inUse = true;
        voiceMatched[slotIdx] = true;
        audio.setLoopState(v.loopId, true, v.curVol, v.curPitch, v.curPan);
    }

    // 3. Smoothly fade out and silence unmatched voices.
    const float fadeAlpha = 1.f - std::exp(-std::clamp(dt, 0.001f, 0.1f) / 0.045f);
    for (int vi = 0; vi < kMaxVoices; ++vi) {
        VoiceSlot& v = voices[vi];
        if (!v.inUse || voiceMatched[vi]) continue;
        v.curVol *= (1.f - fadeAlpha);
        if (v.curVol < 0.008f) {
            if (v.loopId != ra2::audio::AudioEngine::kInvalidLoop) audio.setLoopState(v.loopId, false, 0.f);
            v.curVol = 0.f;
            v.inUse = false;
        } else if (v.loopId != ra2::audio::AudioEngine::kInvalidLoop) {
            audio.setLoopState(v.loopId, true, v.curVol, v.curPitch, v.curPan);
        }
    }
}

void CrowdAudioPlayer::emitOneShots(ra2::audio::AudioEngine& audio, const std::vector<ra2::audio::OneShotCmd>& cmds) {
    if (!audio.isEnabled()) return;
    for (const auto& cmd : cmds) {
        if (!cmd.clip || cmd.volume <= 1e-3f) continue;
        // Skip music-replaced crowd files (e.g. RW2004/RWRA2's 119.8s stompstompclap.wav).
        if (audio.clipDurationSec(cmd.clip) > ra2::audio::kLongSoundMusicThresholdSec) continue;
        audio.play2D(cmd.clip, cmd.volume, 1.0f, ra2::audio::AudioBus::Crowd);
    }
}

void CrowdAudioPlayer::onDamageHit(ra2::audio::AudioEngine& audio, bool active, float dmg, bool isCrit, bool isFracture) {
    tmpOneShots.clear();
    director.onDamageHit(dmg, isCrit, isFracture, tmpOneShots);
    if (active) emitOneShots(audio, tmpOneShots);
}

void CrowdAudioPlayer::onElimination(ra2::audio::AudioEngine& audio, bool active, bool matchEnding) {
    tmpOneShots.clear();
    director.onElimination(matchEnding, tmpOneShots);
    if (active) emitOneShots(audio, tmpOneShots);
}

void CrowdAudioPlayer::stopAll(ra2::audio::AudioEngine& audio) {
    for (auto id : {ambientLoop, bedLoop, prevBedLoop, chantLoop}) {
        if (id != ra2::audio::AudioEngine::kInvalidLoop) audio.setLoopState(id, false, 0.f);
    }
}

void CrowdAudioPlayer::destroyAll(ra2::audio::AudioEngine& audio) {
    for (auto* idp : {&ambientLoop, &bedLoop, &prevBedLoop, &chantLoop}) {
        if (*idp != ra2::audio::AudioEngine::kInvalidLoop) {
            audio.destroyLoop(*idp);
            *idp = ra2::audio::AudioEngine::kInvalidLoop;
        }
    }
    curBedClip.clear();
    curChantClip.clear();
    bedTargetVol = 0.32f;
    bedFade = 1.f;
    prevBedVol = 0.f;
    prevBedFade = 0.f;
    chantFade = 0.f;
    prevKothScoring = false;
    lastImmobileBeepT = -1.f;
    director.reset();
}

void CrowdAudioPlayer::update(float dt, ra2::audio::AudioEngine& audio, bool active, bool matchOver) {
    if (!audio.isEnabled() || !active) {
        stopAll(audio);
        return;
    }

    const auto out = director.step(dt, matchOver);
    emitOneShots(audio, out.oneShots);

    if (ambientLoop == ra2::audio::AudioEngine::kInvalidLoop) {
        ambientLoop = audio.createLoop("sounds\\crowd\\ambient_stadium.wav", 0.0f, ra2::audio::AudioBus::Crowd);
    }
    if (ambientLoop != ra2::audio::AudioEngine::kInvalidLoop) {
        audio.setLoopState(ambientLoop, true, out.ambientVolume, 1.0f, 0.5f);
    }

    const std::string wantBed = out.bedClip ? out.bedClip : "";
    if (wantBed != curBedClip) {
        if (prevBedLoop != ra2::audio::AudioEngine::kInvalidLoop) {
            audio.destroyLoop(prevBedLoop);
            prevBedLoop = ra2::audio::AudioEngine::kInvalidLoop;
        }
        if (bedLoop != ra2::audio::AudioEngine::kInvalidLoop) {
            prevBedLoop = bedLoop;
            prevBedVol = bedTargetVol * bedFade;
            prevBedFade = 1.0f;
            bedLoop = ra2::audio::AudioEngine::kInvalidLoop;
        }
        curBedClip = wantBed;
        if (!curBedClip.empty()) {
            bedLoop = audio.createLoop(curBedClip, 0.0f, ra2::audio::AudioBus::Crowd);
        }
        bedFade = (prevBedLoop != ra2::audio::AudioEngine::kInvalidLoop) ? 0.05f : 1.0f;
    }
    bedTargetVol = out.bedVolume;

    const float cdt = std::clamp(dt, 0.001f, 0.1f);
    bedFade = std::min(1.0f, bedFade + cdt / 0.80f);
    if (bedLoop != ra2::audio::AudioEngine::kInvalidLoop) {
        audio.setLoopState(bedLoop, true, bedTargetVol * bedFade, 1.0f, 0.5f);
    }
    if (prevBedLoop != ra2::audio::AudioEngine::kInvalidLoop) {
        prevBedFade = std::max(0.0f, prevBedFade - cdt / 0.80f);
        if (prevBedFade <= 0.01f) {
            audio.destroyLoop(prevBedLoop);
            prevBedLoop = ra2::audio::AudioEngine::kInvalidLoop;
        } else {
            audio.setLoopState(prevBedLoop, true, prevBedVol * prevBedFade, 1.0f, 0.5f);
        }
    }

    // chant.wav / stompstompclap.wav loop ONLY while director allows it in LoudCheer_Loop.
    std::string wantChant = out.chantLoopClip ? out.chantLoopClip : "";
    if (!wantChant.empty() && audio.clipDurationSec(wantChant) > ra2::audio::kLongSoundMusicThresholdSec) {
        const char* fallback = "sounds\\crowd\\chant.wav";
        wantChant = (audio.clipDurationSec(fallback) <= ra2::audio::kLongSoundMusicThresholdSec) ? fallback : "";
    }
    if (!wantChant.empty()) {
        if (wantChant != curChantClip) {
            if (chantLoop != ra2::audio::AudioEngine::kInvalidLoop) {
                audio.destroyLoop(chantLoop);
                chantLoop = ra2::audio::AudioEngine::kInvalidLoop;
            }
            curChantClip = wantChant;
            chantLoop = audio.createLoop(curChantClip, 0.0f, ra2::audio::AudioBus::Crowd);
            chantFade = 0.0f;
        }
        chantFade = std::min(1.0f, chantFade + cdt / 0.35f);
        if (chantLoop != ra2::audio::AudioEngine::kInvalidLoop) {
            audio.setLoopState(chantLoop, true, out.chantLoopVolume * chantFade, 1.0f, 0.5f);
        }
    } else if (chantLoop != ra2::audio::AudioEngine::kInvalidLoop) {
        chantFade = std::max(0.0f, chantFade - cdt / 0.35f);
        if (chantFade <= 0.01f) {
            audio.destroyLoop(chantLoop);
            chantLoop = ra2::audio::AudioEngine::kInvalidLoop;
            curChantClip.clear();
            chantFade = 0.0f;
        } else {
            audio.setLoopState(chantLoop, true, 0.42f * chantFade, 1.0f, 0.5f);
        }
    }
}
