#include "audio/audio_engine.hpp"

#include "audio/music_playlist.hpp"

#include <algorithm>
#include <atomic>
#include <cctype>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <map>
#include <vector>

#include "raylib.h"

namespace ra2::audio {

namespace {

std::atomic<MasterCompressor*> gActiveCompressor{nullptr};

void mixedAudioCallback(void* bufferData, unsigned int frames) {
    MasterCompressor* comp = gActiveCompressor.load(std::memory_order_acquire);
    if (!comp || !bufferData || frames == 0) return;
    comp->processInterleavedStereo(static_cast<float*>(bufferData), frames);
}

std::string normalizeRel(std::string s) {
    for (char& ch : s) {
        if (ch == '\\') ch = '/';
    }
    while (!s.empty() && s.front() == '/') s.erase(s.begin());
    return s;
}

std::string lowStr(std::string s) {
    for (char& ch : s) ch = static_cast<char>(std::tolower(static_cast<unsigned char>(ch)));
    return s;
}

}  // namespace

struct AudioEngine::Impl {
    struct ClipPool {
        bool valid = false;
        Sound master{};
        float durationSec = 0.0f;
        std::vector<Sound> aliases;
        std::vector<float> aliasBaseVol;
        std::vector<AudioBus> aliasBus;
        size_t nextIdx = 0;
    };

    struct LoopVoice {
        bool allocated = false;
        bool active = false;
        bool seekPending = false;
        float startPhaseFrac = 0.0f;
        float baseVolume = 0.0f;
        AudioBus bus = AudioBus::Sfx;
        Music stream{};
        std::string key;
    };

    std::map<std::string, ClipPool> clips;
    // std::map keeps node pointers stable across insertions (required by drwav_init_memory).
    std::map<std::string, std::vector<unsigned char>> rawFiles;
    std::map<std::string, std::string> pathIndex;  // lower(rel under assets) -> full disk path
    mutable std::map<std::string, float> durationCache;
    bool pathIndexBuilt = false;
    std::vector<LoopVoice> loops;

    Music music{};
    bool musicLoaded = false;
    float musicBaseVol = 0.45f;
    std::string musicKey;
    MusicPlaylist playlist;

    Sound announcerVoice{};
    bool announcerActive = false;
    float announcerBaseVol = 0.90f;

    const std::vector<unsigned char>* getOrLoadRawFile(const std::string& normKey, const std::string& fullPath) {
        if (auto it = rawFiles.find(normKey); it != rawFiles.end()) {
            return it->second.empty() ? nullptr : &it->second;
        }
        std::vector<unsigned char> bytes;
        if (!fullPath.empty()) {
            std::ifstream f(fullPath, std::ios::binary | std::ios::ate);
            if (f) {
                const std::streamsize sz = f.tellg();
                if (sz > 0) {
                    bytes.resize(static_cast<size_t>(sz));
                    f.seekg(0, std::ios::beg);
                    if (!f.read(reinterpret_cast<char*>(bytes.data()), sz)) bytes.clear();
                    else upgradeWav8To16IfNeeded(bytes);
                }
            }
        }
        auto [ins, _] = rawFiles.emplace(normKey, std::move(bytes));
        return ins->second.empty() ? nullptr : &ins->second;
    }

    void buildPathIndex(const std::string& assetsRoot) {
        if (pathIndexBuilt || assetsRoot.empty()) return;
        pathIndexBuilt = true;
        namespace fs = std::filesystem;
        std::error_code ec;
        for (const char* sub : {"Sounds", "Music"}) {
            const fs::path base = fs::path(assetsRoot) / sub;
            if (!fs::exists(base, ec) || !fs::is_directory(base, ec)) continue;
            for (const auto& ent : fs::recursive_directory_iterator(base, ec)) {
                if (!ent.is_regular_file(ec)) continue;
                const std::string rel = normalizeRel(fs::relative(ent.path(), fs::path(assetsRoot), ec).string());
                if (!rel.empty()) pathIndex[lowStr(rel)] = ent.path().string();
            }
        }
    }

    ClipPool* getOrLoadClip(const std::string& normKey, const std::string& fullPath, int aliasCount) {
        auto it = clips.find(normKey);
        if (it != clips.end()) return it->second.valid ? &it->second : nullptr;

        ClipPool pool;
        if (!fullPath.empty()) {
            Sound s = LoadSound(fullPath.c_str());
            if (s.frameCount > 0 && s.stream.buffer != nullptr) {
                pool.valid = true;
                pool.master = s;
                if (s.stream.sampleRate > 0) {
                    pool.durationSec = static_cast<float>(s.frameCount) / static_cast<float>(s.stream.sampleRate);
                }
                const int nAlias = std::max(1, aliasCount);
                pool.aliases.reserve(static_cast<size_t>(nAlias));
                for (int i = 0; i < nAlias; ++i) {
                    pool.aliases.push_back(LoadSoundAlias(s));
                }
                pool.aliasBaseVol.assign(static_cast<size_t>(nAlias), 0.0f);
                pool.aliasBus.assign(static_cast<size_t>(nAlias), AudioBus::Sfx);
            } else if (s.stream.buffer != nullptr) {
                UnloadSound(s);
            }
        }
        auto [ins, _] = clips.emplace(normKey, std::move(pool));
        return ins->second.valid ? &ins->second : nullptr;
    }

    void playClip(ClipPool& pool, float baseVolume, float busGainVal, AudioBus bus, float pitch, float pan) {
        if (!pool.valid || pool.aliases.empty()) return;
        // Pick first non-playing alias; fall back to round-robin oldest slot.
        size_t chosenIdx = pool.nextIdx;
        bool found = false;
        for (size_t k = 0; k < pool.aliases.size(); ++k) {
            const size_t idx = (pool.nextIdx + k) % pool.aliases.size();
            if (!IsSoundPlaying(pool.aliases[idx])) {
                chosenIdx = idx;
                pool.nextIdx = (idx + 1) % pool.aliases.size();
                found = true;
                break;
            }
        }
        Sound* chosen = &pool.aliases[chosenIdx];
        if (!found) {
            pool.nextIdx = (chosenIdx + 1) % pool.aliases.size();
            StopSound(*chosen);
        }
        pool.aliasBaseVol[chosenIdx] = baseVolume;
        pool.aliasBus[chosenIdx] = bus;
        SetSoundVolume(*chosen, std::clamp(baseVolume * busGainVal, 0.0f, 1.5f));
        SetSoundPitch(*chosen, std::clamp(pitch, 0.25f, 4.0f));
        SetSoundPan(*chosen, std::clamp(pan, 0.0f, 1.0f));
        PlaySound(*chosen);
    }
};

AudioEngine::AudioEngine() : impl_(std::make_unique<Impl>()) {}

AudioEngine::~AudioEngine() {
    shutdown();
}

bool AudioEngine::init(const std::string& assetsRoot, bool headless) {
    shutdown();
    assetsRoot_ = assetsRoot;
    comp_.reset();
    if (headless) {
        enabled_ = false;
        return true;
    }

    InitAudioDevice();
    if (!IsAudioDeviceReady()) {
        enabled_ = false;
        return false;
    }

    impl_->buildPathIndex(assetsRoot_);
    gActiveCompressor.store(&comp_, std::memory_order_release);
    AttachAudioMixedProcessor(mixedAudioCallback);
    enabled_ = true;
    return true;
}

void AudioEngine::shutdown() {
    stopAnnouncer();
    stopMusic();
    destroyAllLoops();

    if (impl_) {
        for (auto& [k, pool] : impl_->clips) {
            if (!pool.valid) continue;
            for (Sound& a : pool.aliases) {
                if (IsSoundPlaying(a)) StopSound(a);
                UnloadSoundAlias(a);
            }
            if (IsSoundPlaying(pool.master)) StopSound(pool.master);
            UnloadSound(pool.master);
        }
        impl_->clips.clear();
        impl_->rawFiles.clear();
        impl_->pathIndex.clear();
        impl_->durationCache.clear();
        impl_->pathIndexBuilt = false;
        impl_->playlist.stop();
        impl_->playlist.clearCache();
    }

    if (enabled_) {
        gActiveCompressor.store(nullptr, std::memory_order_release);
        DetachAudioMixedProcessor(mixedAudioCallback);
        if (IsAudioDeviceReady()) CloseAudioDevice();
        enabled_ = false;
    }
}

std::string AudioEngine::resolvePath(const std::string& relPath) const {
    if (relPath.empty() || assetsRoot_.empty()) return {};
    impl_->buildPathIndex(assetsRoot_);

    const std::string norm = normalizeRel(relPath);
    const std::string lnorm = lowStr(norm);
    if (auto it = impl_->pathIndex.find(lnorm); it != impl_->pathIndex.end()) return it->second;

    if (lnorm.rfind("sounds/", 0) != 0 && lnorm.rfind("music/", 0) != 0) {
        if (auto it = impl_->pathIndex.find("sounds/" + lnorm); it != impl_->pathIndex.end()) return it->second;
    }

    namespace fs = std::filesystem;
    std::error_code ec;
    const fs::path direct = fs::path(assetsRoot_) / norm;
    if (fs::exists(direct, ec) && fs::is_regular_file(direct, ec)) return direct.string();
    const fs::path underSounds = fs::path(assetsRoot_) / "Sounds" / norm;
    if (fs::exists(underSounds, ec) && fs::is_regular_file(underSounds, ec)) return underSounds.string();
    return {};
}

void AudioEngine::setListener(Vec3 camPos, Vec3 camForward, Vec3 camUp) {
    camPos_ = camPos;
    const float rx = camForward.y * camUp.z - camForward.z * camUp.y;
    const float ry = camForward.z * camUp.x - camForward.x * camUp.z;
    const float rz = camForward.x * camUp.y - camForward.y * camUp.x;
    const float rLen = std::sqrt(rx * rx + ry * ry + rz * rz);
    if (rLen > 1e-5f) {
        camRight_ = {rx / rLen, ry / rLen, rz / rLen};
    } else {
        camRight_ = {1.0f, 0.0f, 0.0f};
    }
}

void AudioEngine::update(float /*dt*/) {
    if (!enabled_) return;
    if (impl_->musicLoaded) {
        UpdateMusicStream(impl_->music);
        if (!IsMusicStreamPlaying(impl_->music) && impl_->playlist.active &&
            !impl_->playlist.tracks.empty()) {
            const size_t n = impl_->playlist.tracks.size();
            bool started = false;
            for (size_t attempt = 0; attempt < n; ++attempt) {
                const std::string nextTrack = impl_->playlist.advance();
                if (startMusicTrack(nextTrack, impl_->playlist.baseVolume,
                                    impl_->playlist.isSingleTrackLooping())) {
                    started = true;
                    break;
                }
            }
            if (!started) stopMusic();
        }
    }
    if (impl_->announcerActive && !IsSoundPlaying(impl_->announcerVoice)) {
        impl_->announcerActive = false;
        impl_->announcerVoice = Sound{};
    }
    for (Impl::LoopVoice& lv : impl_->loops) {
        if (lv.allocated && lv.active && lv.stream.stream.buffer != nullptr) {
            UpdateMusicStream(lv.stream);
        }
    }
}

bool AudioEngine::preload(const std::string& relPath, int aliasCount) {
    if (!enabled_) return false;
    const std::string normKey = lowStr(normalizeRel(relPath));
    if (normKey.empty()) return false;
    return impl_->getOrLoadClip(normKey, resolvePath(relPath), aliasCount) != nullptr;
}

void AudioEngine::play2D(const std::string& relPath, float volume, float pitch, AudioBus bus) {
    if (!enabled_ || volume <= 1e-4f) return;
    const std::string normKey = lowStr(normalizeRel(relPath));
    if (normKey.empty()) return;
    Impl::ClipPool* pool = impl_->getOrLoadClip(normKey, resolvePath(relPath), 6);
    if (!pool) return;
    const AudioBus effBus = resolveAudioBusForDuration(bus, pool->durationSec);
    const float bg = busGain(effBus);
    if (volume * bg <= 1e-4f) return;
    if (effBus == AudioBus::Music) {
        for (const Sound& v : pool->aliases) {
            if (IsSoundPlaying(v)) return;
        }
    }
    impl_->playClip(*pool, volume, bg, effBus, pitch, 0.5f);
}

bool AudioEngine::isClipPlaying(const std::string& relPath) const {
    if (!enabled_) return false;
    const std::string normKey = lowStr(normalizeRel(relPath));
    if (normKey.empty()) return false;
    auto it = impl_->clips.find(normKey);
    if (it == impl_->clips.end() || !it->second.valid) return false;
    for (const Sound& v : it->second.aliases) {
        if (IsSoundPlaying(v)) return true;
    }
    return false;
}

float AudioEngine::clipDurationSec(const std::string& relPath) const {
    if (!impl_) return 0.0f;
    const std::string normKey = lowStr(normalizeRel(relPath));
    if (normKey.empty()) return 0.0f;
    if (auto it = impl_->durationCache.find(normKey); it != impl_->durationCache.end()) {
        return it->second;
    }
    if (auto it = impl_->clips.find(normKey); it != impl_->clips.end() && it->second.valid) {
        impl_->durationCache.emplace(normKey, it->second.durationSec);
        return it->second.durationSec;
    }
    const float dur = probeWavFileDurationSec(resolvePath(relPath));
    impl_->durationCache.emplace(normKey, dur);
    return dur;
}

void AudioEngine::play2DNoOverlap(const std::string& relPath, float volume, float pitch, AudioBus bus) {
    if (!enabled_ || isClipPlaying(relPath)) return;
    play2D(relPath, volume, pitch, bus);
}

void AudioEngine::stopClip(const std::string& relPath) {
    if (!enabled_) return;
    const std::string normKey = lowStr(normalizeRel(relPath));
    if (normKey.empty()) return;
    auto it = impl_->clips.find(normKey);
    if (it == impl_->clips.end() || !it->second.valid) return;
    for (const Sound& v : it->second.aliases) {
        if (IsSoundPlaying(v)) StopSound(v);
    }
}

void AudioEngine::stopAllClips() {
    if (!impl_) return;
    for (auto& [k, pool] : impl_->clips) {
        if (!pool.valid) continue;
        for (Sound& v : pool.aliases) {
            if (IsSoundPlaying(v)) StopSound(v);
        }
    }
}

void AudioEngine::play3D(const std::string& relPath, Vec3 worldPos, float volume, float pitch,
                         float refDist, float maxDist) {
    if (!enabled_ || volume <= 1e-4f) return;
    const SpatialParams sp = computeSpatial(worldPos, camPos_, camRight_, volume, refDist, maxDist);
    if (!sp.audible) return;
    const std::string normKey = lowStr(normalizeRel(relPath));
    if (normKey.empty()) return;
    Impl::ClipPool* pool = impl_->getOrLoadClip(normKey, resolvePath(relPath), 6);
    if (!pool) return;
    const AudioBus effBus = resolveAudioBusForDuration(AudioBus::Sfx, pool->durationSec);
    const float bg = busGain(effBus);
    if (sp.volume * bg <= 1e-4f) return;
    if (effBus == AudioBus::Music) {
        for (const Sound& v : pool->aliases) {
            if (IsSoundPlaying(v)) return;
        }
    }
    impl_->playClip(*pool, sp.volume, bg, effBus, pitch, sp.pan);
}

AudioEngine::LoopId AudioEngine::createLoop(const std::string& relPath, float startPhaseFrac, AudioBus bus) {
    if (!enabled_) return kInvalidLoop;
    const std::string normKey = lowStr(normalizeRel(relPath));
    if (normKey.empty()) return kInvalidLoop;
    const std::vector<unsigned char>* bytes = impl_->getOrLoadRawFile(normKey, resolvePath(relPath));
    if (!bytes || bytes->empty()) return kInvalidLoop;

    std::string ext = std::filesystem::path(normKey).extension().string();
    if (ext.empty()) ext = ".wav";
    Music m = LoadMusicStreamFromMemory(ext.c_str(), bytes->data(), static_cast<int>(bytes->size()));
    if (m.frameCount == 0 || m.stream.buffer == nullptr) {
        if (m.stream.buffer != nullptr) UnloadMusicStream(m);
        return kInvalidLoop;
    }
    m.looping = true;

    Impl::LoopVoice lv;
    lv.allocated = true;
    lv.active = false;
    lv.startPhaseFrac = std::clamp(startPhaseFrac, 0.0f, 0.95f);
    lv.seekPending = (lv.startPhaseFrac > 0.001f);
    const float lenSec = GetMusicTimeLength(m);
    lv.bus = resolveAudioBusForDuration(bus, lenSec);
    lv.stream = m;
    lv.key = normKey;
    for (size_t i = 0; i < impl_->loops.size(); ++i) {
        if (!impl_->loops[i].allocated) {
            impl_->loops[i] = std::move(lv);
            return static_cast<LoopId>(i);
        }
    }
    impl_->loops.push_back(std::move(lv));
    return static_cast<LoopId>(impl_->loops.size() - 1);
}

void AudioEngine::destroyLoop(LoopId id) {
    if (!impl_ || id < 0 || id >= static_cast<LoopId>(impl_->loops.size())) return;
    Impl::LoopVoice& lv = impl_->loops[id];
    if (!lv.allocated) return;
    if (lv.stream.stream.buffer != nullptr) {
        if (IsMusicStreamPlaying(lv.stream)) StopMusicStream(lv.stream);
        UnloadMusicStream(lv.stream);
    }
    lv = Impl::LoopVoice{};
}

void AudioEngine::setLoopState(LoopId id, bool playing, float volume, float pitch, float pan) {
    if (!enabled_ || id < 0 || id >= static_cast<LoopId>(impl_->loops.size())) return;
    Impl::LoopVoice& lv = impl_->loops[id];
    if (!lv.allocated || lv.stream.stream.buffer == nullptr) return;
    if (!playing || volume <= 1e-3f) {
        if (lv.active || IsMusicStreamPlaying(lv.stream)) StopMusicStream(lv.stream);
        lv.baseVolume = 0.0f;
        lv.active = false;
        return;
    }
    lv.baseVolume = volume;
    const float g = busGain(lv.bus);
    SetMusicVolume(lv.stream, std::clamp(volume * g, 0.0f, 1.5f));
    SetMusicPitch(lv.stream, std::clamp(pitch, 0.15f, 3.0f));
    SetMusicPan(lv.stream, std::clamp(pan, 0.0f, 1.0f));
    if (!lv.active || !IsMusicStreamPlaying(lv.stream)) {
        PlayMusicStream(lv.stream);
        if (lv.seekPending) {
            const float len = GetMusicTimeLength(lv.stream);
            if (len > 0.05f) SeekMusicStream(lv.stream, len * lv.startPhaseFrac);
            lv.seekPending = false;
        }
        UpdateMusicStream(lv.stream);
    }
    lv.active = true;
}

void AudioEngine::setLoop3D(LoopId id, bool playing, Vec3 worldPos, float baseVolume, float pitch,
                            float refDist, float maxDist) {
    if (!enabled_) return;
    if (!playing) {
        setLoopState(id, false, 0.0f);
        return;
    }
    const SpatialParams sp = computeSpatial(worldPos, camPos_, camRight_, baseVolume, refDist, maxDist);
    setLoopState(id, sp.audible, sp.volume, pitch, sp.pan);
}

void AudioEngine::stopAllLoops() {
    if (!impl_) return;
    for (Impl::LoopVoice& lv : impl_->loops) {
        if (!lv.allocated || lv.stream.stream.buffer == nullptr) continue;
        if (IsMusicStreamPlaying(lv.stream)) StopMusicStream(lv.stream);
        lv.active = false;
    }
}

void AudioEngine::destroyAllLoops() {
    if (!impl_) return;
    for (Impl::LoopVoice& lv : impl_->loops) {
        if (!lv.allocated) continue;
        if (lv.stream.stream.buffer != nullptr) {
            if (IsMusicStreamPlaying(lv.stream)) StopMusicStream(lv.stream);
            UnloadMusicStream(lv.stream);
        }
        lv = Impl::LoopVoice{};
    }
    impl_->loops.clear();
}

bool AudioEngine::startMusicTrack(const std::string& relPath, float volume, bool looping) {
    if (!enabled_ || !impl_) return false;
    const std::string normKey = lowStr(normalizeRel(relPath));
    if (normKey.empty()) return false;
    impl_->musicBaseVol = volume;
    if (impl_->musicLoaded && impl_->musicKey == normKey) {
        impl_->music.looping = looping;
        SetMusicVolume(impl_->music, std::clamp(impl_->musicBaseVol * effectiveMusicGain(), 0.0f, 1.5f));
        if (!IsMusicStreamPlaying(impl_->music)) PlayMusicStream(impl_->music);
        return true;
    }

    if (impl_->musicLoaded) {
        if (IsMusicStreamPlaying(impl_->music)) StopMusicStream(impl_->music);
        UnloadMusicStream(impl_->music);
        impl_->music = Music{};
        impl_->musicLoaded = false;
        impl_->musicKey.clear();
    }
    const std::string diskPath = resolvePath(relPath);
    if (diskPath.empty()) return false;
    Music m{};
    const std::string ext = lowStr(std::filesystem::path(normKey).extension().string());
    if (ext == ".wav") {
        if (const std::vector<unsigned char>* bytes = impl_->getOrLoadRawFile(normKey, diskPath)) {
            m = LoadMusicStreamFromMemory(".wav", bytes->data(), static_cast<int>(bytes->size()));
        }
    } else {
        m = LoadMusicStream(diskPath.c_str());
    }
    if (m.frameCount == 0 || m.stream.buffer == nullptr) {
        if (m.stream.buffer != nullptr) UnloadMusicStream(m);
        return false;
    }
    m.looping = looping;
    impl_->musicBaseVol = volume;
    SetMusicVolume(m, std::clamp(impl_->musicBaseVol * effectiveMusicGain(), 0.0f, 1.5f));
    PlayMusicStream(m);
    impl_->music = m;
    impl_->musicLoaded = true;
    impl_->musicKey = normKey;
    return true;
}

bool AudioEngine::playMusic(const std::string& relPath, float volume, bool looping) {
    if (!enabled_ || !impl_) return false;
    impl_->playlist.stop();
    return startMusicTrack(relPath, volume, looping);
}

bool AudioEngine::playMusicFolder(const std::string& folderName, float volume) {
    if (!enabled_ || !impl_) return false;
    if (impl_->playlist.isFolderActive(folderName) && impl_->musicLoaded) {
        impl_->playlist.baseVolume = volume;
        setMusicVolume(volume);
        if (!IsMusicStreamPlaying(impl_->music)) update(0.f);
        return impl_->musicLoaded;
    }
    if (!impl_->playlist.startFolder(assetsRoot_, folderName, volume)) {
        stopMusic();
        return false;
    }
    const size_t n = impl_->playlist.tracks.size();
    for (size_t attempt = 0; attempt < n; ++attempt) {
        const std::string track = (attempt == 0) ? impl_->playlist.currentTrack() : impl_->playlist.advance();
        if (startMusicTrack(track, volume, impl_->playlist.isSingleTrackLooping())) return true;
    }
    stopMusic();
    return false;
}

void AudioEngine::stopMusic() {
    if (!impl_) return;
    impl_->playlist.stop();
    if (!impl_->musicLoaded) return;
    if (IsMusicStreamPlaying(impl_->music)) StopMusicStream(impl_->music);
    UnloadMusicStream(impl_->music);
    impl_->music = Music{};
    impl_->musicLoaded = false;
    impl_->musicKey.clear();
}

void AudioEngine::setMusicVolume(float volume) {
    if (impl_) impl_->musicBaseVol = volume;
    if (!enabled_ || !impl_->musicLoaded) return;
    SetMusicVolume(impl_->music, std::clamp(volume * effectiveMusicGain(), 0.0f, 1.5f));
}

bool AudioEngine::isMusicPlaying() const {
    return enabled_ && impl_ && impl_->musicLoaded && IsMusicStreamPlaying(impl_->music);
}

bool AudioEngine::isMusicFolderActive(const std::string& folderName) const {
    return enabled_ && impl_ && impl_->playlist.isFolderActive(folderName) && impl_->musicLoaded;
}

const std::string& AudioEngine::currentMusicKey() const {
    static const std::string kEmpty;
    return impl_ ? impl_->musicKey : kEmpty;
}

bool AudioEngine::playAnnouncer(const std::string& relPath, float volume) {
    stopAnnouncer();
    const float g = effectiveAnnouncerGain();
    if (!enabled_ || !impl_ || relPath.empty() || g <= 1e-4f) return false;
    const std::string normKey = lowStr(normalizeRel(relPath));
    if (normKey.empty()) return false;
    Impl::ClipPool* pool = impl_->getOrLoadClip(normKey, resolvePath(relPath), 1);
    if (!pool || !pool->valid || pool->aliases.empty()) return false;
    impl_->announcerVoice = pool->aliases[0];
    impl_->announcerBaseVol = volume;
    SetSoundVolume(impl_->announcerVoice, std::clamp(volume * g, 0.0f, 1.5f));
    SetSoundPitch(impl_->announcerVoice, 1.0f);
    SetSoundPan(impl_->announcerVoice, 0.5f);
    PlaySound(impl_->announcerVoice);
    impl_->announcerActive = true;
    return true;
}

void AudioEngine::stopAnnouncer() {
    if (!impl_ || !impl_->announcerActive) return;
    if (IsSoundPlaying(impl_->announcerVoice)) StopSound(impl_->announcerVoice);
    impl_->announcerVoice = Sound{};
    impl_->announcerActive = false;
}

bool AudioEngine::isAnnouncerPlaying() const {
    if (!enabled_ || !impl_ || !impl_->announcerActive) return false;
    if (!IsSoundPlaying(impl_->announcerVoice)) {
        impl_->announcerActive = false;
        impl_->announcerVoice = Sound{};
        return false;
    }
    return true;
}

void AudioEngine::setSfxGain(float gain01) {
    sfxGain_ = std::clamp(gain01, 0.0f, 1.5f);
    if (!enabled_ || !impl_) return;
    const float g = effectiveSfxGain();
    for (Impl::LoopVoice& lv : impl_->loops) {
        if (lv.allocated && lv.active && lv.bus == AudioBus::Sfx && lv.stream.stream.buffer != nullptr) {
            SetMusicVolume(lv.stream, std::clamp(lv.baseVolume * g, 0.0f, 1.5f));
        }
    }
}

void AudioEngine::setSfxMuted(bool muted) {
    sfxMuted_ = muted;
    setSfxGain(sfxGain_);
}

void AudioEngine::setMusicGain(float gain01) {
    musicGain_ = std::clamp(gain01, 0.0f, 1.5f);
    if (!enabled_ || !impl_) return;
    const float g = effectiveMusicGain();
    if (impl_->musicLoaded) {
        SetMusicVolume(impl_->music, std::clamp(impl_->musicBaseVol * g, 0.0f, 1.5f));
    }
    for (Impl::LoopVoice& lv : impl_->loops) {
        if (lv.allocated && lv.active && lv.bus == AudioBus::Music && lv.stream.stream.buffer != nullptr) {
            SetMusicVolume(lv.stream, std::clamp(lv.baseVolume * g, 0.0f, 1.5f));
        }
    }
    for (auto& [k, pool] : impl_->clips) {
        if (!pool.valid) continue;
        for (size_t i = 0; i < pool.aliases.size(); ++i) {
            if (pool.aliasBus[i] == AudioBus::Music && IsSoundPlaying(pool.aliases[i])) {
                SetSoundVolume(pool.aliases[i], std::clamp(pool.aliasBaseVol[i] * g, 0.0f, 1.5f));
            }
        }
    }
}

void AudioEngine::setMusicMuted(bool muted) {
    musicMuted_ = muted;
    setMusicGain(musicGain_);
}

void AudioEngine::setCrowdGain(float gain01) {
    crowdGain_ = std::clamp(gain01, 0.0f, 1.5f);
    if (!enabled_ || !impl_) return;
    const float g = effectiveCrowdGain();
    for (Impl::LoopVoice& lv : impl_->loops) {
        if (lv.allocated && lv.active && lv.bus == AudioBus::Crowd && lv.stream.stream.buffer != nullptr) {
            SetMusicVolume(lv.stream, std::clamp(lv.baseVolume * g, 0.0f, 1.5f));
        }
    }
}

void AudioEngine::setCrowdMuted(bool muted) {
    crowdMuted_ = muted;
    setCrowdGain(crowdGain_);
}

void AudioEngine::setAnnouncerGain(float gain01) {
    announcerGain_ = std::clamp(gain01, 0.0f, 1.5f);
    if (!enabled_ || !impl_) return;
    if (impl_->announcerActive && IsSoundPlaying(impl_->announcerVoice)) {
        SetSoundVolume(impl_->announcerVoice, std::clamp(impl_->announcerBaseVol * effectiveAnnouncerGain(), 0.0f, 1.5f));
    }
}

void AudioEngine::setAnnouncerMuted(bool muted) {
    announcerMuted_ = muted;
    setAnnouncerGain(announcerGain_);
}

size_t AudioEngine::cachedClipCount() const {
    return impl_ ? impl_->clips.size() : 0;
}

}  // namespace ra2::audio
