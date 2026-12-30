#pragma once
// AudioEngine: raylib/miniaudio wrapper with sample caching, LoadSoundAlias voice pools,
// camera-relative 3D spatialization, music/loop management, --headless bypass, and the
// AttachAudioMixedProcessor dynamic compressor/soft-limiter.
#include <cstdint>
#include <memory>
#include <string>

#include "audio/audio_dsp.hpp"
#include "core/math.hpp"

namespace ra2::audio {

enum class AudioBus : std::uint8_t { Sfx = 0, Crowd = 1, Music = 2 };

inline constexpr float kLongSoundMusicThresholdSec = 20.0f;

inline AudioBus resolveAudioBusForDuration(AudioBus requested, float durationSec) {
    if (durationSec > kLongSoundMusicThresholdSec) {
        return AudioBus::Music;
    }
    return requested;
}

class AudioEngine {
public:
    using LoopId = int;
    static constexpr LoopId kInvalidLoop = -1;

    AudioEngine();
    ~AudioEngine();
    AudioEngine(const AudioEngine&) = delete;
    AudioEngine& operator=(const AudioEngine&) = delete;

    // Initializes the audio device when headless == false. Always safe (no-op) when headless == true.
    bool init(const std::string& assetsRoot, bool headless);
    void shutdown();

    bool isEnabled() const { return enabled_; }

    // Resolves a relative RA2 audio path (e.g. "sounds\\aluminum_collision.wav") under <assets>.
    std::string resolvePath(const std::string& relPath) const;

    // Updates listener frame (all vectors in render/world space).
    void setListener(Vec3 camPos, Vec3 camForward, Vec3 camUp);
    Vec3 listenerPos() const { return camPos_; }
    Vec3 listenerRight() const { return camRight_; }

    // Advances music streaming buffers; call once per frame.
    void update(float dt);

    // Preloads a WAV file and creates `aliasCount` shared-memory alias voices.
    bool preload(const std::string& relPath, int aliasCount = 6);

    // One-shot playback (2D UI/announcer/crowd burst or 3D camera-spatialized world SFX).
    void play2D(const std::string& relPath, float volume = 1.0f, float pitch = 1.0f,
                AudioBus bus = AudioBus::Sfx);
    bool isClipPlaying(const std::string& relPath) const;
    float clipDurationSec(const std::string& relPath) const;
    void play2DNoOverlap(const std::string& relPath, float volume = 1.0f, float pitch = 1.0f,
                         AudioBus bus = AudioBus::Sfx);
    void stopClip(const std::string& relPath);
    void stopAllClips();
    void play3D(const std::string& relPath, Vec3 worldPos, float volume = 1.0f, float pitch = 1.0f,
                float refDist = 12.0f, float maxDist = 95.0f);

    // Persistent looping voices (seamless in-memory Music streams for motor & crowd loops).
    LoopId createLoop(const std::string& relPath, float startPhaseFrac = 0.0f, AudioBus bus = AudioBus::Sfx);
    void destroyLoop(LoopId id);
    void setLoopState(LoopId id, bool playing, float volume, float pitch = 1.0f, float pan = 0.5f);
    void setLoop3D(LoopId id, bool playing, Vec3 worldPos, float baseVolume, float pitch = 1.0f,
                   float refDist = 6.0f, float maxDist = 55.0f);
    void stopAllLoops();
    void destroyAllLoops();

    // Streaming music tracks (Music/*.mp3, Sounds/intro_music/*.wav) & alphabetical Music/<folder> playlists.
    bool playMusic(const std::string& relPath, float volume = 0.45f, bool looping = true);
    bool playMusicFolder(const std::string& folderName, float volume = 0.42f);
    void stopMusic();
    void setMusicVolume(float volume);
    bool isMusicPlaying() const;
    bool isMusicFolderActive(const std::string& folderName) const;
    const std::string& currentMusicKey() const;

    // Dedicated single-voice announcer channel (obeys Announcer gain/mute).
    bool playAnnouncer(const std::string& relPath, float volume = 0.90f);
    void stopAnnouncer();
    bool isAnnouncerPlaying() const;

    void setMasterGain(float gain) { comp_.masterGain.store(gain, std::memory_order_relaxed); }
    void setSfxGain(float gain01);
    void setSfxMuted(bool muted);
    void setMusicGain(float gain01);
    void setMusicMuted(bool muted);
    void setCrowdGain(float gain01);
    void setCrowdMuted(bool muted);
    void setAnnouncerGain(float gain01);
    void setAnnouncerMuted(bool muted);
    float effectiveSfxGain() const { return sfxMuted_ ? 0.0f : sfxGain_; }
    float effectiveMusicGain() const { return musicMuted_ ? 0.0f : musicGain_; }
    float effectiveCrowdGain() const { return crowdMuted_ ? 0.0f : crowdGain_; }
    float effectiveAnnouncerGain() const { return announcerMuted_ ? 0.0f : announcerGain_; }
    float busGain(AudioBus bus) const {
        if (bus == AudioBus::Crowd) return effectiveCrowdGain();
        if (bus == AudioBus::Music) return effectiveMusicGain();
        return effectiveSfxGain();
    }
    MasterCompressor& compressor() { return comp_; }
    const MasterCompressor& compressor() const { return comp_; }

    size_t cachedClipCount() const;

private:
    struct Impl;
    std::unique_ptr<Impl> impl_;
    bool startMusicTrack(const std::string& relPath, float volume, bool looping);
    MasterCompressor comp_;
    std::string assetsRoot_;
    Vec3 camPos_{0, 0, 0};
    Vec3 camRight_{1, 0, 0};
    float sfxGain_ = 1.0f;
    bool sfxMuted_ = false;
    float musicGain_ = 1.0f;
    bool musicMuted_ = false;
    float crowdGain_ = 1.0f;
    bool crowdMuted_ = false;
    float announcerGain_ = 1.0f;
    bool announcerMuted_ = false;
    bool enabled_ = false;
};

}  // namespace ra2::audio
