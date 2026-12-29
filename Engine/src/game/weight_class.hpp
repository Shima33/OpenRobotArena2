#pragma once

#include <algorithm>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <sstream>
#include <string>
#include <unordered_map>

namespace ra2 {

enum class WeightTier7 : int {
    Ant = 0,
    Beetle = 1,
    Light = 2,
    Middle = 3,
    Cruiser = 4,
    Heavy = 5,
    Super = 6,
    Giga = 7,
    Open = 8,
    Count = 9
};

inline int classifyMass7(float massKg) {
    if (massKg <= 125.f) return static_cast<int>(WeightTier7::Ant);
    if (massKg <= 175.f) return static_cast<int>(WeightTier7::Beetle);
    if (massKg <= 249.f) return static_cast<int>(WeightTier7::Light);
    if (massKg <= 399.f) return static_cast<int>(WeightTier7::Middle);
    if (massKg <= 600.f) return static_cast<int>(WeightTier7::Cruiser);
    if (massKg <= 800.f) return static_cast<int>(WeightTier7::Heavy);
    if (massKg <= 1200.f) return static_cast<int>(WeightTier7::Super);
    if (massKg <= 5000.f) return static_cast<int>(WeightTier7::Giga);
    return static_cast<int>(WeightTier7::Open);
}

inline const char* weightTier7Name(int t) {
    switch (t) {
        case 0: return "Antweight";
        case 1: return "Beetleweight";
        case 2: return "Lightweight";
        case 3: return "Middleweight";
        case 4: return "Cruiserweight";
        case 5: return "Heavyweight";
        case 6: return "Superheavyweight";
        case 7: return "Gigaheavyweight";
        case 8: return "Unlimited";
        default: return "?";
    }
}

inline const char* weightTier7Short(int t) {
    switch (t) {
        case 0: return "Ant";
        case 1: return "Beetle";
        case 2: return "Light";
        case 3: return "Mid";
        case 4: return "Cruiser";
        case 5: return "Heavy";
        case 6: return "Super";
        case 7: return "Giga";
        case 8: return "Open";
        default: return "?";
    }
}

inline int fallbackTierFromStockClass(int stockCls) {
    if (stockCls == 0) return static_cast<int>(WeightTier7::Light);
    if (stockCls == 1) return static_cast<int>(WeightTier7::Middle);
    if (stockCls == 2) return static_cast<int>(WeightTier7::Heavy);
    return -1;
}

inline const char* stockWeightName(int c) {
    return c == 0 ? "Lightweight" : c == 1 ? "Middleweight" : c == 2 ? "Heavyweight" : "?";
}

struct BotMetaCacheEntry {
    std::uint64_t fileSize = 0;
    std::int64_t mtimeSec = 0;
    std::string name;
    int stockClass = -1;
    float massKg = 0.f;
    int tier7 = -1;
    bool usesCheatbot2 = false;
};

inline std::string normalizeBotCacheKey(const std::string& path) {
    std::string k = path;
    for (char& c : k) {
        if (c == '\\') c = '/';
        else c = static_cast<char>(std::tolower(static_cast<unsigned char>(c)));
    }
    return k;
}

inline std::unordered_map<std::string, BotMetaCacheEntry> loadBotMetaCache(const std::filesystem::path& cachePath) {
    std::unordered_map<std::string, BotMetaCacheEntry> out;
    std::ifstream f(cachePath);
    if (!f) return out;
    std::string line;
    if (!std::getline(f, line) || line.rfind("ORA2_BOTCACHE_V8", 0) != 0) return out;
    while (std::getline(f, line)) {
        if (line.empty()) continue;
        std::istringstream iss(line);
        std::string key, szStr, mtStr, scStr, massStr, t7Str, cb2Str, name;
        if (!std::getline(iss, key, '\t') ||
            !std::getline(iss, szStr, '\t') ||
            !std::getline(iss, mtStr, '\t') ||
            !std::getline(iss, scStr, '\t') ||
            !std::getline(iss, massStr, '\t') ||
            !std::getline(iss, t7Str, '\t') ||
            !std::getline(iss, cb2Str, '\t')) {
            continue;
        }
        std::getline(iss, name);
        BotMetaCacheEntry e;
        e.fileSize = static_cast<std::uint64_t>(std::strtoull(szStr.c_str(), nullptr, 10));
        e.mtimeSec = static_cast<std::int64_t>(std::strtoll(mtStr.c_str(), nullptr, 10));
        e.stockClass = std::atoi(scStr.c_str());
        e.massKg = static_cast<float>(std::atof(massStr.c_str()));
        e.tier7 = std::atoi(t7Str.c_str());
        e.usesCheatbot2 = (std::atoi(cb2Str.c_str()) != 0);
        e.name = std::move(name);
        out[std::move(key)] = std::move(e);
    }
    return out;
}

inline void saveBotMetaCache(const std::filesystem::path& cachePath,
                             const std::unordered_map<std::string, BotMetaCacheEntry>& cache) {
    std::ofstream f(cachePath, std::ios::trunc);
    if (!f) return;
    f << "ORA2_BOTCACHE_V8\n";
    for (const auto& [key, e] : cache) {
        std::string safeName = e.name;
        for (char& c : safeName) if (c == '\t' || c == '\r' || c == '\n') c = ' ';
        f << key << '\t' << e.fileSize << '\t' << e.mtimeSec << '\t'
          << e.stockClass << '\t' << e.massKg << '\t' << e.tier7 << '\t'
          << (e.usesCheatbot2 ? 1 : 0) << '\t' << safeName << '\n';
    }
}

}  // namespace ra2
