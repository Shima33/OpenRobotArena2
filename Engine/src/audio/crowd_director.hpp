#pragma once
// Pure C++20 crowd excitement & transition state machine (zero raylib/OS dependencies).
// Drives continuous crowd ambience beds, tier transitions, excitement bursts,
// bored heckling during lulls, and LoudCheer-only chant / stomp-stomp-clap loops/bursts.
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <vector>

namespace ra2::audio {

enum class CrowdTier : int {
    Bored = 0,
    SomewhatBored = 1,
    Normal = 2,
    MildlyExcited = 3,
    Excited = 4,
    LoudCheer = 5,
};

struct OneShotCmd {
    const char* clip = nullptr;
    float volume = 0.0f;
};

struct CrowdOutput {
    CrowdTier tier = CrowdTier::Normal;
    const char* bedClip = "sounds\\crowd\\normal_loop.wav";
    float bedVolume = 0.32f;
    float ambientVolume = 0.16f;
    const char* chantLoopClip = nullptr;  // Strictly non-null ONLY during sustained CrowdTier::LoudCheer
    float chantLoopVolume = 0.0f;
    std::vector<OneShotCmd> oneShots;
};

class CrowdAudioDirector {
public:
    static const char* bedClipForTier(CrowdTier t) {
        switch (t) {
            case CrowdTier::Bored:         return "sounds\\crowd\\bored_loop.wav";
            case CrowdTier::SomewhatBored: return "sounds\\crowd\\somewhat_bored_loop.wav";
            case CrowdTier::Normal:        return "sounds\\crowd\\normal_loop.wav";
            case CrowdTier::MildlyExcited: return "sounds\\crowd\\mildly_excited_loop.wav";
            case CrowdTier::Excited:       return "sounds\\crowd\\excited_loop.wav";
            case CrowdTier::LoudCheer:     return "sounds\\crowd\\LoudCheer_Loop.wav";
        }
        return "sounds\\crowd\\normal_loop.wav";
    }

    void reset() {
        excitement_ = 0.40f;
        tier_ = CrowdTier::Normal;
        lullTime_ = 0.0f;
        loudCheerTime_ = 0.0f;
        burstCooldown_ = 0.0f;
        heckleCooldown_ = 4.0f;
        transitionCooldown_ = 1.5f;
        chantActive_ = false;
        chantTimer_ = 0.0f;
        chantRestTimer_ = 0.0f;
        chantIsStomp_ = false;
    }

    CrowdTier tier() const { return tier_; }
    float excitement() const { return excitement_; }

    void onDamageHit(float dmg, bool isCrit, bool isFracture, std::vector<OneShotCmd>& out) {
        if (!std::isfinite(dmg) || dmg <= 0.0f) return;

        float gain = 0.0f;
        if (dmg >= 300.0f)      gain = 0.34f;
        else if (dmg >= 100.0f) gain = 0.18f;
        else if (dmg >= 50.0f)  gain = 0.10f;
        else if (dmg >= 20.0f)  gain = 0.035f;
        if (isCrit)     gain += 0.22f;
        if (isFracture) gain += 0.16f;

        if (gain > 0.0f) {
            lullTime_ = 0.0f;
            excitement_ = std::clamp(excitement_ + gain, 0.0f, 1.0f);
            updateTier(false, out);
        }

        if (burstCooldown_ > 0.0f) return;

        if (dmg >= 300.0f || isCrit) {
            if (tier_ == CrowdTier::LoudCheer) {
                const float r = nextRand01();
                if (r < 0.45f)      out.push_back({"sounds\\crowd\\loud_burstcheer.wav", 0.58f});
                else if (r < 0.65f) out.push_back({"sounds\\crowd\\chant.wav", 0.56f});
                else if (r < 0.85f) out.push_back({"sounds\\crowd\\stompstompclap.wav", 0.56f});
                else                out.push_back({nextRand01() < 0.5f ? "sounds\\crowd\\waytogo.wav" : "sounds\\crowd\\hitemagain.wav", 0.52f});
                burstCooldown_ = 2.4f;
            } else {
                const float r = nextRand01();
                if (r < 0.80f) out.push_back({"sounds\\crowd\\loud_burstcheer.wav", 0.55f});
                else           out.push_back({nextRand01() < 0.5f ? "sounds\\crowd\\hitemagain.wav" : "sounds\\crowd\\waytogo.wav", 0.50f});
                burstCooldown_ = 2.2f;
            }
        } else if (dmg >= 100.0f || isFracture) {
            if (tier_ == CrowdTier::LoudCheer && !chantActive_) {
                const float r = nextRand01();
                if (r < 0.65f)      out.push_back({"sounds\\crowd\\med_burstcheer.wav", 0.48f});
                else if (r < 0.85f) out.push_back({nextRand01() < 0.5f ? "sounds\\crowd\\waytogo.wav" : "sounds\\crowd\\hitemagain.wav", 0.46f});
                else                out.push_back({"sounds\\crowd\\stompstompclap.wav", 0.48f});
            } else {
                const float r = nextRand01();
                if (r < 0.80f) out.push_back({"sounds\\crowd\\med_burstcheer.wav", 0.46f});
                else           out.push_back({nextRand01() < 0.5f ? "sounds\\crowd\\hitemagain.wav" : "sounds\\crowd\\waytogo.wav", 0.44f});
            }
            burstCooldown_ = 2.4f;
        } else if (dmg >= 50.0f) {
            out.push_back({"sounds\\crowd\\med_burstcheer.wav", 0.36f});
            burstCooldown_ = 3.5f;
        }
    }

    void onElimination(bool matchEnding, std::vector<OneShotCmd>& out) {
        lullTime_ = 0.0f;
        excitement_ = std::clamp(excitement_ + (matchEnding ? 0.65f : 0.38f), 0.0f, 1.0f);
        updateTier(false, out);

        if (burstCooldown_ <= 0.0f || matchEnding) {
            if (tier_ == CrowdTier::LoudCheer) {
                const float r = nextRand01();
                if (r < 0.70f)      out.push_back({"sounds\\crowd\\loud_burstcheer.wav", 0.62f});
                else if (r < 0.85f) out.push_back({"sounds\\crowd\\chant.wav", 0.56f});
                else                out.push_back({"sounds\\crowd\\stompstompclap.wav", 0.56f});
            } else {
                out.push_back({"sounds\\crowd\\loud_burstcheer.wav", 0.60f});
            }
            burstCooldown_ = 2.5f;
        }
    }

    CrowdOutput step(float dt, bool matchOver) {
        CrowdOutput out;
        const float cdt = std::clamp(dt, 0.0f, 0.25f);
        burstCooldown_ = std::max(0.0f, burstCooldown_ - cdt);
        heckleCooldown_ = std::max(0.0f, heckleCooldown_ - cdt);
        transitionCooldown_ = std::max(0.0f, transitionCooldown_ - cdt);
        lullTime_ += cdt;

        if (matchOver) {
            // Post-match cheer lingers gently instead of snapping to silence.
            if (lullTime_ > 6.0f && excitement_ > 0.45f) {
                excitement_ = std::max(0.45f, excitement_ - 0.025f * cdt);
            }
        } else if (lullTime_ > 2.0f) {
            if (excitement_ > 0.55f) {
                excitement_ = std::max(0.55f, excitement_ - 0.055f * cdt);
            } else if (excitement_ > 0.30f && lullTime_ > 5.0f) {
                excitement_ = std::max(0.30f, excitement_ - 0.022f * cdt);
            } else if (excitement_ <= 0.30f && lullTime_ > 5.0f) {
                excitement_ = std::max(0.05f, excitement_ - 0.018f * cdt);
            }
        }

        updateTier(true, out.oneShots);

        // chant and stompstompclap are ONLY permitted while inside LoudCheer_Loop.
        if (tier_ == CrowdTier::LoudCheer) {
            loudCheerTime_ += cdt;
            if (chantActive_) {
                chantTimer_ -= cdt;
                if (chantTimer_ <= 0.0f) {
                    chantActive_ = false;
                    chantTimer_ = 0.0f;
                    chantRestTimer_ = 6.0f;
                }
            } else {
                chantRestTimer_ = std::max(0.0f, chantRestTimer_ - cdt);
                if (loudCheerTime_ >= 4.0f && chantRestTimer_ <= 0.0f) {
                    chantActive_ = true;
                    chantIsStomp_ = (nextRand01() < 0.5f);
                    chantTimer_ = 7.5f;
                }
            }
        } else {
            loudCheerTime_ = 0.0f;
            chantActive_ = false;
            chantTimer_ = 0.0f;
            chantRestTimer_ = 0.0f;
        }

        if (!matchOver && (tier_ == CrowdTier::Bored || tier_ == CrowdTier::SomewhatBored) &&
            lullTime_ >= 10.0f && heckleCooldown_ <= 0.0f) {
            const float r = nextRand01();
            const char* clip = (r < 0.38f) ? "sounds\\crowd\\boo.wav"
                             : (r < 0.72f) ? "sounds\\crowd\\comeon.wav"
                                           : "sounds\\crowd\\youmakemesick.wav";
            out.oneShots.push_back({clip, 0.42f});
            heckleCooldown_ = 10.0f + 5.0f * nextRand01();
        }

        out.tier = tier_;
        out.bedClip = bedClipForTier(tier_);
        out.bedVolume = 0.24f + 0.04f * static_cast<int>(tier_);
        out.ambientVolume = 0.16f;
        if (tier_ == CrowdTier::LoudCheer && chantActive_) {
            out.chantLoopClip = chantIsStomp_ ? "sounds\\crowd\\stompstompclap.wav"
                                              : "sounds\\crowd\\chant.wav";
            out.chantLoopVolume = 0.42f;
        }
        return out;
    }

private:
    static constexpr float kThresholds[5] = {0.14f, 0.30f, 0.50f, 0.68f, 0.85f};
    static constexpr float kHyst = 0.03f;

    float nextRand01() {
        rng_ ^= rng_ << 13;
        rng_ ^= rng_ >> 17;
        rng_ ^= rng_ << 5;
        return static_cast<float>(rng_ & 0xFFFFu) / 65535.0f;
    }

    static const char* transitionClip(CrowdTier from, CrowdTier to) {
        const int a = static_cast<int>(from);
        const int b = static_cast<int>(to);
        if (a == 0 && b >= 2) return "sounds\\crowd\\bored_to_normal.wav";
        if (a == 0 && b == 1) return "sounds\\crowd\\bored_to_somewhat.wav";
        if (a == 1 && b >= 2) return "sounds\\crowd\\somewhat_to_normal.wav";
        if (a == 1 && b == 0) return "sounds\\crowd\\somewhat_to_bored.wav";
        if (a == 2 && b <= 1) return "sounds\\crowd\\normal_to_somewhat.wav";
        if (a == 3 && b <= 2) return "sounds\\crowd\\mildly_to_normal.wav";
        if (a == 4 && b <= 3) return "sounds\\crowd\\excited_to_mildly.wav";
        if (a == 5 && b <= 4) return "sounds\\crowd\\ecstatic_to_excited.wav";
        return nullptr;
    }

    void updateTier(bool allowTransitionOneShot, std::vector<OneShotCmd>& out) {
        int cur = static_cast<int>(tier_);
        while (cur < 5 && excitement_ >= kThresholds[cur] + kHyst) ++cur;
        while (cur > 0 && excitement_ <= kThresholds[cur - 1] - kHyst) --cur;
        const CrowdTier next = static_cast<CrowdTier>(cur);
        if (next != tier_) {
            if (allowTransitionOneShot && transitionCooldown_ <= 0.0f) {
                if (const char* tr = transitionClip(tier_, next)) {
                    out.push_back({tr, 0.34f});
                    transitionCooldown_ = 2.5f;
                }
            }
            tier_ = next;
        }
    }

    float excitement_ = 0.40f;
    CrowdTier tier_ = CrowdTier::Normal;
    float lullTime_ = 0.0f;
    float loudCheerTime_ = 0.0f;
    float burstCooldown_ = 0.0f;
    float heckleCooldown_ = 4.0f;
    float transitionCooldown_ = 1.5f;
    bool chantActive_ = false;
    float chantTimer_ = 0.0f;
    float chantRestTimer_ = 0.0f;
    bool chantIsStomp_ = false;
    std::uint32_t rng_ = 0xC0DED123u;
};

}  // namespace ra2::audio
