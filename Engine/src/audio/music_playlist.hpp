#pragma once
// Alphabetical case-insensitive folder playlist scanner & rotator for RA2/DSL Music subfolders
// ("Main UI", "Team HQ", "Workshop", etc.). Header-only and raylib-free so headless smoke tests can exercise it.
#include <algorithm>
#include <cctype>
#include <filesystem>
#include <string>
#include <unordered_map>
#include <vector>

namespace ra2::audio {

namespace detail {
inline std::string playlistLower(std::string s) {
    for (char& c : s) c = static_cast<char>(std::tolower(static_cast<unsigned char>(c)));
    return s;
}

inline std::string playlistSlash(std::string s) {
    for (char& c : s) {
        if (c == '\\') c = '/';
    }
    return s;
}

inline bool isSupportedMusicExt(const std::string& lowerExt) {
    return lowerExt == ".mp3" || lowerExt == ".wav" || lowerExt == ".ogg" || lowerExt == ".flac";
}

inline std::filesystem::path findSubdirCaseInsensitive(const std::filesystem::path& parent,
                                                     const std::string& targetName) {
    namespace fs = std::filesystem;
    std::error_code ec;
    if (parent.empty() || !fs::exists(parent, ec) || !fs::is_directory(parent, ec)) return {};
    const fs::path exact = parent / targetName;
    if (fs::exists(exact, ec) && fs::is_directory(exact, ec)) return exact;
    const std::string want = playlistLower(targetName);
    for (const auto& ent : fs::directory_iterator(parent, ec)) {
        if (!ent.is_directory(ec)) continue;
        if (playlistLower(ent.path().filename().string()) == want) return ent.path();
    }
    return {};
}
}  // namespace detail

// Scans `<assetsRoot>/Music/<folderName>` for audio tracks and returns asset-relative paths
// sorted case-insensitively alphabetically by filename (matching Windows/RA2/DSL folder order).
inline std::vector<std::string> scanMusicFolder(const std::string& assetsRoot, const std::string& folderName) {
    namespace fs = std::filesystem;
    std::vector<std::string> out;
    if (assetsRoot.empty() || folderName.empty()) return out;

    const fs::path rootPath(assetsRoot);
    const fs::path musicDir = detail::findSubdirCaseInsensitive(rootPath, "Music");
    if (musicDir.empty()) return out;
    const fs::path folderDir = detail::findSubdirCaseInsensitive(musicDir, folderName);
    if (folderDir.empty()) return out;

    struct Entry {
        std::string lowName;
        std::string rawName;
        std::string relPath;
    };
    std::vector<Entry> items;
    std::error_code ec;
    for (const auto& ent : fs::directory_iterator(folderDir, ec)) {
        if (!ent.is_regular_file(ec)) continue;
        const fs::path p = ent.path();
        const std::string ext = detail::playlistLower(p.extension().string());
        if (!detail::isSupportedMusicExt(ext)) continue;
        const std::string rawName = p.filename().string();
        std::string rel = detail::playlistSlash(fs::relative(p, rootPath, ec).string());
        if (ec || rel.empty()) {
            rel = "Music/" + folderDir.filename().string() + "/" + rawName;
        }
        items.push_back({detail::playlistLower(rawName), rawName, std::move(rel)});
    }

    std::sort(items.begin(), items.end(), [](const Entry& a, const Entry& b) {
        if (a.lowName != b.lowName) return a.lowName < b.lowName;
        return a.rawName < b.rawName;
    });

    out.reserve(items.size());
    for (auto& it : items) out.push_back(std::move(it.relPath));
    return out;
}

class MusicPlaylist {
public:
    bool active = false;
    std::string folderKey;
    std::vector<std::string> tracks;
    size_t trackIdx = 0;
    float baseVolume = 0.42f;
    std::unordered_map<std::string, std::vector<std::string>> cache;

    const std::vector<std::string>& getFolderTracks(const std::string& assetsRoot,
                                                    const std::string& folderName) {
        const std::string key = detail::playlistLower(folderName);
        auto it = cache.find(key);
        if (it == cache.end()) {
            it = cache.emplace(key, scanMusicFolder(assetsRoot, folderName)).first;
        }
        return it->second;
    }

    // Begins (or updates volume for) a folder playlist. Returns false if the folder has no tracks.
    bool startFolder(const std::string& assetsRoot, const std::string& folderName, float volume) {
        const std::string key = detail::playlistLower(folderName);
        const std::vector<std::string>& list = getFolderTracks(assetsRoot, folderName);
        if (list.empty()) {
            stop();
            return false;
        }
        baseVolume = volume;
        if (active && folderKey == key && tracks == list) {
            if (trackIdx >= tracks.size()) trackIdx = 0;
            return true;
        }
        active = true;
        folderKey = key;
        tracks = list;
        trackIdx = 0;
        return true;
    }

    bool isFolderActive(const std::string& folderName) const {
        return active && !tracks.empty() && folderKey == detail::playlistLower(folderName);
    }

    bool isSingleTrackLooping() const { return tracks.size() == 1; }

    std::string currentTrack() const {
        if (!active || tracks.empty()) return {};
        return tracks[trackIdx % tracks.size()];
    }

    std::string advance() {
        if (!active || tracks.empty()) return {};
        trackIdx = (trackIdx + 1) % tracks.size();
        return tracks[trackIdx];
    }

    void stop() {
        active = false;
        folderKey.clear();
        tracks.clear();
        trackIdx = 0;
    }

    void clearCache() { cache.clear(); }
};

}  // namespace ra2::audio
