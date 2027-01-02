#pragma once
// Pure C++20 audio DSP primitives (zero raylib/OS dependencies):
//  1) MasterCompressor: lock-free stereo-linked feed-forward dynamic compressor + C1 soft limiter
//     attached to raylib's final mixed buffer so Mega-Rumbles stay loud without clipping speakers.
//  2) computeSpatial: camera-relative distance attenuation and stereo pan calculation.
#include <algorithm>
#include <atomic>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <fstream>
#include <string>
#include <vector>

#include "core/math.hpp"

namespace ra2::audio {

struct MasterCompressor {
    float sampleRate = 48000.f;
    float threshold = 0.50f;  // -6 dBFS onset of compression
    float ratio = 6.0f;       // 6:1 gain reduction above threshold
    float attackMs = 2.0f;
    float releaseMs = 120.f;
    float ceiling = 0.95f;    // hard safety ceiling (~ -0.45 dBFS)

    std::atomic<float> masterGain{1.0f};
    std::atomic<float> lastPeakIn{0.0f};
    std::atomic<float> lastPeakOut{0.0f};
    std::atomic<float> lastGain{1.0f};
    std::atomic<std::uint64_t> processedFrames{0};

    void reset() {
        env_ = 0.0f;
        lastPeakIn.store(0.0f, std::memory_order_relaxed);
        lastPeakOut.store(0.0f, std::memory_order_relaxed);
        lastGain.store(1.0f, std::memory_order_relaxed);
        processedFrames.store(0, std::memory_order_relaxed);
    }

    static float softLimitSample(float x, float ceilingVal) {
        const float knee = 0.85f * ceilingVal;
        const float headroom = std::max(1e-4f, ceilingVal - knee);
        const float ax = std::fabs(x);
        if (ax <= knee) return x;
        const float shaped = knee + headroom * std::tanh((ax - knee) / headroom);
        return x < 0.0f ? -shaped : shaped;
    }

    // Processes `frames` interleaved stereo float frames [L, R, L, R, ...] in-place.
    void processInterleavedStereo(float* samples, unsigned int frames) {
        if (!samples || frames == 0) return;
        const float sr = std::max(8000.0f, sampleRate);
        const float attCoeff = std::exp(-1.0f / (std::max(0.1f, attackMs) * 0.001f * sr));
        const float relCoeff = std::exp(-1.0f / (std::max(1.0f, releaseMs) * 0.001f * sr));
        const float mGain = std::clamp(masterGain.load(std::memory_order_relaxed), 0.0f, 2.0f);
        const float invRatio = 1.0f / std::max(1.0f, ratio);

        float pkIn = 0.0f;
        float pkOut = 0.0f;
        float minGain = 1.0f;

        for (unsigned int i = 0; i < frames; ++i) {
            float l = samples[2 * i];
            float r = samples[2 * i + 1];
            if (!std::isfinite(l)) l = 0.0f;
            if (!std::isfinite(r)) r = 0.0f;

            const float pk = std::max(std::fabs(l), std::fabs(r));
            if (pk > pkIn) pkIn = pk;

            const float coeff = (pk > env_) ? attCoeff : relCoeff;
            env_ = coeff * env_ + (1.0f - coeff) * pk;

            float g = 1.0f;
            if (env_ > threshold && env_ > 1e-6f) {
                const float targetOut = threshold + (env_ - threshold) * invRatio;
                g = targetOut / env_;
            }
            if (g < minGain) minGain = g;

            const float totalGain = g * mGain;
            l = softLimitSample(l * totalGain, ceiling);
            r = softLimitSample(r * totalGain, ceiling);
            samples[2 * i] = l;
            samples[2 * i + 1] = r;

            const float outPk = std::max(std::fabs(l), std::fabs(r));
            if (outPk > pkOut) pkOut = outPk;
        }

        lastPeakIn.store(pkIn, std::memory_order_relaxed);
        lastPeakOut.store(pkOut, std::memory_order_relaxed);
        lastGain.store(minGain, std::memory_order_relaxed);
        processedFrames.fetch_add(frames, std::memory_order_relaxed);
    }

private:
    float env_ = 0.0f;
};

struct SpatialParams {
    float volume = 1.0f;
    float pan = 0.5f;  // raylib convention: 0.0 = hard right, 0.5 = center, 1.0 = hard left
    bool audible = true;
};

inline SpatialParams computeSpatial(Vec3 src, Vec3 camPos, Vec3 camRight, float baseVol = 1.0f,
                                    float refDist = 6.0f, float maxDist = 55.0f) {
    SpatialParams out;
    if (baseVol <= 1e-4f || maxDist <= 0.1f) {
        out.volume = 0.0f;
        out.audible = false;
        return out;
    }
    const float dx = src.x - camPos.x;
    const float dy = src.y - camPos.y;
    const float dz = src.z - camPos.z;
    const float dist = std::sqrt(dx * dx + dy * dy + dz * dz);
    if (dist >= maxDist) {
        out.volume = 0.0f;
        out.audible = false;
        return out;
    }

    const float effDist = std::max(0.0f, dist - refDist);
    const float rawAtten = (refDist * 2.5f) / (refDist * 2.5f + effDist);
    const float atten = 0.55f + 0.45f * rawAtten;
    // Smooth linear tail fade over the outer 15% of maxDist so sounds never pop off abruptly.
    const float tailStart = maxDist * 0.85f;
    const float edgeFade = (dist > tailStart) ? std::clamp((maxDist - dist) / (maxDist - tailStart), 0.0f, 1.0f) : 1.0f;
    out.volume = std::clamp(baseVol * atten * edgeFade, 0.0f, 1.5f);
    out.audible = (out.volume > 1e-3f);

    if (dist > 0.25f) {
        const float rLen = std::sqrt(camRight.x * camRight.x + camRight.y * camRight.y + camRight.z * camRight.z);
        if (rLen > 1e-5f) {
            const float invD = 1.0f / dist;
            const float invR = 1.0f / rLen;
            const float rightDot = (dx * camRight.x + dy * camRight.y + dz * camRight.z) * invD * invR;
            const float nearFade = std::clamp(dist / 1.5f, 0.0f, 1.0f);
            out.pan = std::clamp(0.5f - 0.45f * rightDot * nearFade, 0.05f, 0.95f);
        }
    }
    return out;
}

struct MotorAudioParams {
    float volume = 0.0f;
    float pitch = 1.0f;
    bool active = false;
};

// Computes continuous motor loop pitch & gain from actual physical angular speed (rad/s),
// combined battery+HP power scale in [0, 1], whether throttle is commanded, and whether
// this is a weapon motor (spinner/bar) vs a drive wheel motor.
inline MotorAudioParams computeMotorAudio(float omegaRadS, float powerScale, bool commanded,
                                          bool isWeapon = false, float ratedGain = 20.0f,
                                          float ratedMaxSpeed = 24.0f) {
    MotorAudioParams out;
    const float omega = std::max(0.0f, std::isfinite(omegaRadS) ? omegaRadS : 0.0f);
    const float pwr = std::clamp(std::isfinite(powerScale) ? powerScale : 0.0f, 0.0f, 1.0f);

    const float minOmega = commanded ? 0.25f : (isWeapon ? 1.2f : 2.5f);
    if (omega < minOmega && !commanded) return out;
    if (omega < 0.15f && pwr <= 0.01f) return out;

    // Retail SpinMotor::GetMotorSoundPitch (0x004f5b50, vtable 0x006ab284):
    //   freq = (baseFreq / 2) + (curSpeed / maxSpeed) * (baseFreq / 2)
    // Equivalently pitch = 0.50 + 0.50 * (omega / ratedMaxSpeed), so every motor starts at
    // 0.50x on spin-up / stall and reaches 1.00x natural WAV pitch at its own rated speed.
    const float maxSpd = std::max(1.0f, std::isfinite(ratedMaxSpeed) ? ratedMaxSpeed : 24.0f);
    const float speedRatio = std::clamp(omega / maxSpd, 0.0f, 1.30f);
    out.pitch = std::clamp(0.50f + 0.50f * speedRatio, 0.45f, 1.15f);

    (void)ratedGain;
    const float speedFrac = std::clamp(omega / maxSpd, 0.0f, 1.0f);
    const float pwrFactor = commanded ? (0.35f + 0.65f * pwr) : (0.30f + 0.40f * pwr);
    const float coastMult = commanded ? 1.0f : (isWeapon ? 0.78f : 0.24f);
    const float baseGain = isWeapon ? 0.82f : 0.64f;
    const float maxVol = isWeapon ? 1.05f : 0.88f;

    out.volume = std::clamp(baseGain * (0.28f + 0.72f * std::sqrt(speedFrac)) * pwrFactor * coastMult,
                            0.0f, maxVol);
    out.active = (out.volume > 0.008f);
    if (!out.active) out.volume = 0.0f;
    return out;
}

struct DamageAudioParams {
    float volume = 0.0f;
    float pitch = 1.0f;
    bool audible = false;
};

// Computes impact SFX gain & pitch nuance from damage dealt (and closing speed for light
// non-damaging bumps). Heavy hits play dramatically louder and slightly weightier than light hits.
inline DamageAudioParams computeDamageAudio(float damage, float closingSpeed,
                                            bool isWeapon = false, bool isCrit = false,
                                            float pitchJitter01 = 0.5f) {
    DamageAudioParams out;
    const float dmg = std::max(0.0f, std::isfinite(damage) ? damage : 0.0f);
    const float spd = std::max(0.0f, std::isfinite(closingSpeed) ? closingSpeed : 0.0f);
    const float jitter = (std::clamp(pitchJitter01, 0.0f, 1.0f) - 0.5f) * 0.04f;  // +/-2%

    if (dmg >= 10.0f) {
        const float t = std::clamp(std::log1p((dmg - 10.0f) / 18.0f) / std::log1p(390.0f / 18.0f), 0.0f, 1.0f);
        float vol = 0.38f + 0.92f * t;
        if (isWeapon) vol *= 1.05f;
        if (isCrit) vol = std::max(vol, 1.05f);
        out.volume = std::clamp(vol, 0.36f, 1.35f);
        out.pitch = std::clamp(1.01f - 0.02f * t + jitter, 0.96f, 1.04f);
        out.audible = true;
        return out;
    }

    if (spd >= 2.2f) {
        const float st = std::clamp((spd - 2.2f) / 9.0f, 0.0f, 1.0f);
        out.volume = 0.18f + 0.18f * st;
        out.pitch = std::clamp(1.00f + jitter, 0.97f, 1.03f);
        out.audible = true;
    }
    return out;
}

// Converts an 8-bit unsigned PCM RIFF WAV in-place to 16-bit signed PCM.
// Needed because raylib 5.5 UpdateMusicStream() only decodes 16-bit and 32-bit WAVs.
inline bool upgradeWav8To16IfNeeded(std::vector<unsigned char>& bytes) {
    auto rd16 = [&](size_t off) -> std::uint16_t {
        return static_cast<std::uint16_t>(bytes[off]) |
               (static_cast<std::uint16_t>(bytes[off + 1]) << 8);
    };
    auto rd32 = [&](size_t off) -> std::uint32_t {
        return static_cast<std::uint32_t>(bytes[off]) |
               (static_cast<std::uint32_t>(bytes[off + 1]) << 8) |
               (static_cast<std::uint32_t>(bytes[off + 2]) << 16) |
               (static_cast<std::uint32_t>(bytes[off + 3]) << 24);
    };
    if (bytes.size() < 44) return false;
    if (std::memcmp(bytes.data(), "RIFF", 4) != 0 || std::memcmp(bytes.data() + 8, "WAVE", 4) != 0) {
        return false;
    }

    bool hasFmt = false, hasData = false;
    std::uint16_t fmtTag = 0, channels = 0, bps = 0;
    std::uint32_t sampleRate = 0;
    size_t dataOff = 0, dataSize = 0;

    size_t pos = 12;
    while (pos + 8 <= bytes.size()) {
        const std::uint32_t csz = rd32(pos + 4);
        const size_t payload = pos + 8;
        const size_t avail = bytes.size() - payload;
        const size_t len = std::min<size_t>(csz, avail);
        if (std::memcmp(bytes.data() + pos, "fmt ", 4) == 0 && len >= 16) {
            fmtTag = rd16(payload + 0);
            channels = rd16(payload + 2);
            sampleRate = rd32(payload + 4);
            bps = rd16(payload + 14);
            hasFmt = true;
        } else if (std::memcmp(bytes.data() + pos, "data", 4) == 0 && len > 0) {
            dataOff = payload;
            dataSize = len;
            hasData = true;
        }
        const size_t step = 8 + static_cast<size_t>(csz) + (static_cast<size_t>(csz) & 1u);
        if (step < 8 || pos + step <= pos) break;
        pos += step;
    }

    if (!hasFmt || !hasData || fmtTag != 1 || bps != 8 || channels == 0 || sampleRate == 0) {
        return false;
    }

    const std::uint32_t dataSize16 = static_cast<std::uint32_t>(dataSize * 2u);
    const std::uint32_t riffSize = 36u + dataSize16;
    const std::uint16_t blockAlign = static_cast<std::uint16_t>(channels * 2u);
    const std::uint32_t byteRate = sampleRate * blockAlign;

    std::vector<unsigned char> out(44u + dataSize16);
    auto wr16 = [&](size_t off, std::uint16_t v) {
        out[off + 0] = static_cast<unsigned char>(v & 0xFFu);
        out[off + 1] = static_cast<unsigned char>((v >> 8) & 0xFFu);
    };
    auto wr32 = [&](size_t off, std::uint32_t v) {
        out[off + 0] = static_cast<unsigned char>(v & 0xFFu);
        out[off + 1] = static_cast<unsigned char>((v >> 8) & 0xFFu);
        out[off + 2] = static_cast<unsigned char>((v >> 16) & 0xFFu);
        out[off + 3] = static_cast<unsigned char>((v >> 24) & 0xFFu);
    };
    std::memcpy(out.data() + 0, "RIFF", 4);
    wr32(4, riffSize);
    std::memcpy(out.data() + 8, "WAVE", 4);
    std::memcpy(out.data() + 12, "fmt ", 4);
    wr32(16, 16u);
    wr16(20, 1u);
    wr16(22, channels);
    wr32(24, sampleRate);
    wr32(28, byteRate);
    wr16(32, blockAlign);
    wr16(34, 16u);
    std::memcpy(out.data() + 36, "data", 4);
    wr32(40, dataSize16);

    for (size_t i = 0; i < dataSize; ++i) {
        const std::int16_t s = static_cast<std::int16_t>((static_cast<int>(bytes[dataOff + i]) - 128) << 8);
        out[44u + i * 2u + 0] = static_cast<unsigned char>(static_cast<std::uint16_t>(s) & 0xFFu);
        out[44u + i * 2u + 1] = static_cast<unsigned char>((static_cast<std::uint16_t>(s) >> 8) & 0xFFu);
    }

    bytes = std::move(out);
    return true;
}

// Fast RIFF/WAVE header duration probe from an in-memory buffer.
inline float probeWavDurationFromHeader(const unsigned char* data, size_t size) {
    if (!data || size < 12) return 0.0f;
    if (std::memcmp(data, "RIFF", 4) != 0 || std::memcmp(data + 8, "WAVE", 4) != 0) {
        return 0.0f;
    }
    auto rd16 = [&](size_t off) -> std::uint16_t {
        return static_cast<std::uint16_t>(data[off]) |
               (static_cast<std::uint16_t>(data[off + 1]) << 8);
    };
    auto rd32 = [&](size_t off) -> std::uint32_t {
        return static_cast<std::uint32_t>(data[off]) |
               (static_cast<std::uint32_t>(data[off + 1]) << 8) |
               (static_cast<std::uint32_t>(data[off + 2]) << 16) |
               (static_cast<std::uint32_t>(data[off + 3]) << 24);
    };
    std::uint32_t byteRate = 0;
    std::uint32_t dataSize = 0;
    size_t pos = 12;
    while (pos + 8 <= size) {
        const std::uint32_t csz = rd32(pos + 4);
        const size_t payload = pos + 8;
        if (std::memcmp(data + pos, "fmt ", 4) == 0 && csz >= 16 && payload + 16 <= size) {
            byteRate = rd32(payload + 8);
            if (byteRate == 0) {
                const std::uint16_t ch = rd16(payload + 2);
                const std::uint32_t sr = rd32(payload + 4);
                const std::uint16_t bps = rd16(payload + 14);
                if (ch > 0 && sr > 0 && bps >= 8) {
                    byteRate = sr * ch * (bps / 8u);
                }
            }
        } else if (std::memcmp(data + pos, "data", 4) == 0) {
            dataSize = csz;
        }
        if (byteRate > 0 && dataSize > 0) {
            return static_cast<float>(dataSize) / static_cast<float>(byteRate);
        }
        const size_t step = 8 + static_cast<size_t>(csz) + (static_cast<size_t>(csz) & 1u);
        if (step < 8 || pos + step <= pos) break;
        pos += step;
    }
    return 0.0f;
}

// Fast RIFF/WAVE duration probe from disk (seeks past chunk payloads without reading the file).
inline float probeWavFileDurationSec(const std::string& diskPath) {
    if (diskPath.empty()) return 0.0f;
    std::ifstream f(diskPath, std::ios::binary);
    if (!f) return 0.0f;
    unsigned char riff[12]{};
    if (!f.read(reinterpret_cast<char*>(riff), sizeof(riff))) return 0.0f;
    if (std::memcmp(riff, "RIFF", 4) != 0 || std::memcmp(riff + 8, "WAVE", 4) != 0) {
        return 0.0f;
    }
    auto rd16 = [](const unsigned char* p) -> std::uint16_t {
        return static_cast<std::uint16_t>(p[0]) | (static_cast<std::uint16_t>(p[1]) << 8);
    };
    auto rd32 = [](const unsigned char* p) -> std::uint32_t {
        return static_cast<std::uint32_t>(p[0]) | (static_cast<std::uint32_t>(p[1]) << 8) |
               (static_cast<std::uint32_t>(p[2]) << 16) | (static_cast<std::uint32_t>(p[3]) << 24);
    };
    std::uint32_t byteRate = 0;
    std::uint32_t dataSize = 0;
    unsigned char chdr[8]{};
    while (f.read(reinterpret_cast<char*>(chdr), sizeof(chdr))) {
        const std::uint32_t csz = rd32(chdr + 4);
        const std::streamoff pad = static_cast<std::streamoff>(csz & 1u);
        if (std::memcmp(chdr, "fmt ", 4) == 0 && csz >= 16) {
            unsigned char fmt[16]{};
            if (!f.read(reinterpret_cast<char*>(fmt), sizeof(fmt))) return 0.0f;
            byteRate = rd32(fmt + 8);
            if (byteRate == 0) {
                const std::uint16_t ch = rd16(fmt + 2);
                const std::uint32_t sr = rd32(fmt + 4);
                const std::uint16_t bps = rd16(fmt + 14);
                if (ch > 0 && sr > 0 && bps >= 8) {
                    byteRate = sr * ch * (bps / 8u);
                }
            }
            const std::streamoff rem = static_cast<std::streamoff>(csz - 16u) + pad;
            if (rem > 0) f.seekg(rem, std::ios::cur);
        } else if (std::memcmp(chdr, "data", 4) == 0) {
            dataSize = csz;
            if (byteRate == 0) {
                f.seekg(static_cast<std::streamoff>(csz) + pad, std::ios::cur);
            }
        } else {
            f.seekg(static_cast<std::streamoff>(csz) + pad, std::ios::cur);
        }
        if (byteRate > 0 && dataSize > 0) {
            return static_cast<float>(dataSize) / static_cast<float>(byteRate);
        }
    }
    return 0.0f;
}

// Stock/DSL match_countdown.wav fires once per second (0.23s–0.90s, occasionally overlapping slightly
// past 1.0s due to buffer tail), while RW2004/RW Mod+ packs the full "3-2-1-Activate" into one ~5.17s clip.
inline bool isLongSingleCountdownClip(float durationSec) {
    return durationSec > 2.5f;
}

}  // namespace ra2::audio
