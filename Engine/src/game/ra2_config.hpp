#pragma once
// Non-destructive RA2.cfg parser & writer (zero raylib/OS dependencies).
#include <algorithm>
#include <cctype>
#include <cmath>
#include <fstream>
#include <sstream>
#include <string>
#include <string_view>
#include <vector>

namespace ra2 {

struct RA2Config {
    bool borderless = false;             // [Begin Graphics Config] FullScreen=0|1
    bool vsync = true;                   // [Begin Graphics Config] VSync=0|1
    int frameCap = 0;                    // [Begin Graphics Config] FrameCap=0 (Uncapped) or FPS limit (e.g. 60/120/144/240/360/480)
    bool graphicEffects = true;          // [Begin RA2 Config] GraphicEffects=0|1
    bool statusMessages = true;          // [Begin RA2 Config] GraphicMessages=0|1
    bool arenaIntros = false;            // [Begin RA2 Config] ArenaIntros=0|1
    int soundVolumeDb = -2000;           // [Begin RA2 Config] SoundVolume=-4000..0 (50% default)
    int musicVolumeDb = -2000;           // [Begin RA2 Config] MusicVolume=-4000..0 (50% default)
    int crowdVolumeDb = -2000;           // [Begin RA2 Config] CrowdVolume=-4000..0 (50% default)
    int announcerVolumeDb = -2000;       // [Begin RA2 Config] AnnouncerVolume=-4000..0 (50% default)
    bool soundMuted = false;             // [Begin RA2 Config] SoundMuted=0|1
    bool musicMuted = false;             // [Begin RA2 Config] MusicMuted=0|1
    bool crowdMuted = false;             // [Begin RA2 Config] CrowdMuted=0|1
    bool announcerMuted = false;         // [Begin RA2 Config] AnnouncerMuted=0|1
    std::string defaultCamera = "orbit"; // [Begin RA2 Config] DefaultCamera=orbit|static|watch|driver|cinematic
    std::string splitScreen = "off";     // [Begin RA2 Config] SplitScreen=off|horizontal|vertical

    static float dbToSlider01(int db100) {
        return std::clamp((static_cast<float>(db100) + 4000.0f) / 4000.0f, 0.0f, 1.0f);
    }

    static int slider01ToDb(float u) {
        const float cu = std::clamp(u, 0.0f, 1.0f);
        return std::clamp(static_cast<int>(std::lround((cu - 1.0f) * 4000.0f)), -4000, 0);
    }

    static float slider01ToGain(float u) {
        const float cu = std::clamp(u, 0.0f, 1.0f);
        return (cu <= 0.001f) ? 0.0f : std::pow(cu, 2.5f);
    }

    static std::string normalizeCameraName(std::string s) {
        while (!s.empty() && std::isspace(static_cast<unsigned char>(s.front()))) s.erase(s.begin());
        while (!s.empty() && std::isspace(static_cast<unsigned char>(s.back()))) s.pop_back();
        for (char& c : s) c = static_cast<char>(std::tolower(static_cast<unsigned char>(c)));
        if (s == "static" || s == "watch" || s == "driver" || s == "cinematic" || s == "helicopter") return s;
        return "orbit";
    }

    static std::string normalizeSplitScreenName(std::string s) {
        while (!s.empty() && std::isspace(static_cast<unsigned char>(s.front()))) s.erase(s.begin());
        while (!s.empty() && std::isspace(static_cast<unsigned char>(s.back()))) s.pop_back();
        for (char& c : s) c = static_cast<char>(std::tolower(static_cast<unsigned char>(c)));
        if (s == "horizontal" || s == "horiz" || s == "h") return "horizontal";
        if (s == "vertical" || s == "vert" || s == "v") return "vertical";
        return "off";
    }

    static int normalizeFrameCap(int fps) {
        if (fps <= 0) return 0;
        return std::clamp(fps, 30, 1000);
    }
};

namespace detail {

inline std::string cfgTrim(std::string_view sv) {
    size_t a = 0, b = sv.size();
    while (a < b && (sv[a] == ' ' || sv[a] == '\t' || sv[a] == '\r')) ++a;
    while (b > a && (sv[b - 1] == ' ' || sv[b - 1] == '\t' || sv[b - 1] == '\r')) --b;
    return std::string(sv.substr(a, b - a));
}

inline std::string cfgLower(std::string s) {
    for (char& c : s) c = static_cast<char>(std::tolower(static_cast<unsigned char>(c)));
    return s;
}

inline int cfgParseInt(const std::string& v, int fallback) {
    try {
        size_t pos = 0;
        int out = std::stoi(v, &pos);
        return pos > 0 ? out : fallback;
    } catch (...) {
        return fallback;
    }
}

}  // namespace detail

inline RA2Config parseRA2Config(std::string_view text) {
    RA2Config cfg;
    enum class Sec { None, Graphics, Ra2, Other };
    Sec sec = Sec::None;

    size_t pos = 0;
    while (pos <= text.size()) {
        size_t nl = text.find('\n', pos);
        if (nl == std::string_view::npos) nl = text.size();
        std::string line = detail::cfgTrim(text.substr(pos, nl - pos));
        pos = nl + 1;
        if (line.empty()) continue;

        const std::string low = detail::cfgLower(line);
        if (low == "[begin graphics config]") { sec = Sec::Graphics; continue; }
        if (low == "[begin ra2 config]")      { sec = Sec::Ra2; continue; }
        if (low.rfind("[begin ", 0) == 0)     { sec = Sec::Other; continue; }
        if (low.rfind("[end ", 0) == 0)       { sec = Sec::None; continue; }

        const size_t eq = line.find('=');
        if (eq == std::string::npos) continue;
        const std::string k = detail::cfgLower(detail::cfgTrim(std::string_view(line).substr(0, eq)));
        const std::string v = detail::cfgTrim(std::string_view(line).substr(eq + 1));

        if (sec == Sec::Graphics) {
            if (k == "fullscreen") cfg.borderless = (detail::cfgParseInt(v, 0) != 0);
            else if (k == "vsync") cfg.vsync = (detail::cfgParseInt(v, 1) != 0);
            else if (k == "framecap") cfg.frameCap = RA2Config::normalizeFrameCap(detail::cfgParseInt(v, 0));
        } else if (sec == Sec::Ra2) {
            if (k == "graphiceffects")       cfg.graphicEffects = (detail::cfgParseInt(v, 1) != 0);
            else if (k == "graphicmessages") cfg.statusMessages = (detail::cfgParseInt(v, 1) != 0);
            else if (k == "arenaintros")     cfg.arenaIntros = (detail::cfgParseInt(v, 0) != 0);
            else if (k == "soundvolume")     cfg.soundVolumeDb = std::clamp(detail::cfgParseInt(v, -2000), -4000, 0);
            else if (k == "musicvolume")     cfg.musicVolumeDb = std::clamp(detail::cfgParseInt(v, -2000), -4000, 0);
            else if (k == "crowdvolume")     cfg.crowdVolumeDb = std::clamp(detail::cfgParseInt(v, -2000), -4000, 0);
            else if (k == "announcervolume") cfg.announcerVolumeDb = std::clamp(detail::cfgParseInt(v, -2000), -4000, 0);
            else if (k == "soundmuted")      cfg.soundMuted = (detail::cfgParseInt(v, 0) != 0);
            else if (k == "musicmuted")      cfg.musicMuted = (detail::cfgParseInt(v, 0) != 0);
            else if (k == "crowdmuted")      cfg.crowdMuted = (detail::cfgParseInt(v, 0) != 0);
            else if (k == "announcermuted")  cfg.announcerMuted = (detail::cfgParseInt(v, 0) != 0);
            else if (k == "defaultcamera")   cfg.defaultCamera = RA2Config::normalizeCameraName(v);
            else if (k == "splitscreen")     cfg.splitScreen = RA2Config::normalizeSplitScreenName(v);
        }
    }
    return cfg;
}

inline std::string updateRA2ConfigText(std::string_view existingText, const RA2Config& cfg) {
    const std::string camStr = RA2Config::normalizeCameraName(cfg.defaultCamera);
    const std::string splitStr = RA2Config::normalizeSplitScreenName(cfg.splitScreen);
    const std::string sFs = cfg.borderless ? "1" : "0";
    const std::string sVs = cfg.vsync ? "1" : "0";
    const std::string sFc = std::to_string(RA2Config::normalizeFrameCap(cfg.frameCap));
    const std::string sGe = cfg.graphicEffects ? "1" : "0";
    const std::string sGm = cfg.statusMessages ? "1" : "0";
    const std::string sAi = cfg.arenaIntros ? "1" : "0";
    const std::string sSv = std::to_string(std::clamp(cfg.soundVolumeDb, -4000, 0));
    const std::string sMv = std::to_string(std::clamp(cfg.musicVolumeDb, -4000, 0));
    const std::string sCv = std::to_string(std::clamp(cfg.crowdVolumeDb, -4000, 0));
    const std::string sAv = std::to_string(std::clamp(cfg.announcerVolumeDb, -4000, 0));
    const std::string sSm = cfg.soundMuted ? "1" : "0";
    const std::string sMm = cfg.musicMuted ? "1" : "0";
    const std::string sCm = cfg.crowdMuted ? "1" : "0";
    const std::string sAm = cfg.announcerMuted ? "1" : "0";

    if (existingText.empty()) {
        std::ostringstream oss;
        oss << "[Begin Graphics Config]\n"
            << "FullScreen=" << sFs << "\n"
            << "VSync=" << sVs << "\n"
            << "FrameCap=" << sFc << "\n"
            << "[End Graphics Config]\n"
            << "[Begin RA2 Config]\n"
            << "GraphicEffects=" << sGe << "\n"
            << "GraphicMessages=" << sGm << "\n"
            << "ArenaIntros=" << sAi << "\n"
            << "SoundVolume=" << sSv << "\n"
            << "MusicVolume=" << sMv << "\n"
            << "CrowdVolume=" << sCv << "\n"
            << "AnnouncerVolume=" << sAv << "\n"
            << "MusicMuted=" << sMm << "\n"
            << "SoundMuted=" << sSm << "\n"
            << "CrowdMuted=" << sCm << "\n"
            << "AnnouncerMuted=" << sAm << "\n"
            << "DefaultCamera=" << camStr << "\n"
            << "SplitScreen=" << splitStr << "\n"
            << "[End RA2 Config]\n";
        return oss.str();
    }

    const std::string nlSeq = (existingText.find("\r\n") != std::string_view::npos) ? "\r\n" : "\n";
    std::vector<std::string> outLines;
    enum class Sec { None, Graphics, Ra2, Other };
    Sec sec = Sec::None;

    bool seenGraphicsSec = false, seenRa2Sec = false;
    bool wroteFs = false, wroteVs = false, wroteFc = false;
    bool wroteGe = false, wroteGm = false, wroteAi = false;
    bool wroteSv = false, wroteMv = false, wroteCv = false, wroteAv = false;
    bool wroteSm = false, wroteMm = false, wroteCm = false, wroteAm = false, wroteCam = false, wroteSplit = false;

    size_t pos = 0;
    while (pos < existingText.size()) {
        size_t nl = existingText.find('\n', pos);
        if (nl == std::string_view::npos) nl = existingText.size();
        std::string rawLine(existingText.substr(pos, nl - pos));
        if (!rawLine.empty() && rawLine.back() == '\r') rawLine.pop_back();
        pos = (nl < existingText.size()) ? (nl + 1) : existingText.size();

        const std::string trimmed = detail::cfgTrim(rawLine);
        const std::string low = detail::cfgLower(trimmed);

        if (low == "[begin graphics config]") {
            sec = Sec::Graphics;
            seenGraphicsSec = true;
            outLines.push_back(rawLine);
            continue;
        }
        if (low == "[end graphics config]") {
            if (!wroteFs) { outLines.push_back("FullScreen=" + sFs); wroteFs = true; }
            if (!wroteVs) { outLines.push_back("VSync=" + sVs); wroteVs = true; }
            if (!wroteFc) { outLines.push_back("FrameCap=" + sFc); wroteFc = true; }
            sec = Sec::None;
            outLines.push_back(rawLine);
            continue;
        }
        if (low == "[begin ra2 config]") {
            sec = Sec::Ra2;
            seenRa2Sec = true;
            outLines.push_back(rawLine);
            continue;
        }
        if (low == "[end ra2 config]") {
            if (!wroteGe)  { outLines.push_back("GraphicEffects=" + sGe); wroteGe = true; }
            if (!wroteGm)  { outLines.push_back("GraphicMessages=" + sGm); wroteGm = true; }
            if (!wroteAi)  { outLines.push_back("ArenaIntros=" + sAi); wroteAi = true; }
            if (!wroteSv)  { outLines.push_back("SoundVolume=" + sSv); wroteSv = true; }
            if (!wroteMv)  { outLines.push_back("MusicVolume=" + sMv); wroteMv = true; }
            if (!wroteCv)  { outLines.push_back("CrowdVolume=" + sCv); wroteCv = true; }
            if (!wroteAv)  { outLines.push_back("AnnouncerVolume=" + sAv); wroteAv = true; }
            if (!wroteMm)  { outLines.push_back("MusicMuted=" + sMm); wroteMm = true; }
            if (!wroteSm)  { outLines.push_back("SoundMuted=" + sSm); wroteSm = true; }
            if (!wroteCm)  { outLines.push_back("CrowdMuted=" + sCm); wroteCm = true; }
            if (!wroteAm)  { outLines.push_back("AnnouncerMuted=" + sAm); wroteAm = true; }
            if (!wroteCam) { outLines.push_back("DefaultCamera=" + camStr); wroteCam = true; }
            if (!wroteSplit) { outLines.push_back("SplitScreen=" + splitStr); wroteSplit = true; }
            sec = Sec::None;
            outLines.push_back(rawLine);
            continue;
        }
        if (low.rfind("[begin ", 0) == 0) {
            sec = Sec::Other;
            outLines.push_back(rawLine);
            continue;
        }
        if (low.rfind("[end ", 0) == 0) {
            sec = Sec::None;
            outLines.push_back(rawLine);
            continue;
        }

        const size_t eq = trimmed.find('=');
        if (eq != std::string::npos) {
            const std::string k = detail::cfgLower(detail::cfgTrim(std::string_view(trimmed).substr(0, eq)));
            if (sec == Sec::Graphics && k == "fullscreen") {
                outLines.push_back("FullScreen=" + sFs);
                wroteFs = true;
                continue;
            }
            if (sec == Sec::Graphics && k == "vsync") {
                outLines.push_back("VSync=" + sVs);
                wroteVs = true;
                continue;
            }
            if (sec == Sec::Graphics && k == "framecap") {
                outLines.push_back("FrameCap=" + sFc);
                wroteFc = true;
                continue;
            }
            if (sec == Sec::Ra2) {
                if (k == "graphiceffects")       { outLines.push_back("GraphicEffects=" + sGe); wroteGe = true; continue; }
                if (k == "graphicmessages")      { outLines.push_back("GraphicMessages=" + sGm); wroteGm = true; continue; }
                if (k == "arenaintros")          { outLines.push_back("ArenaIntros=" + sAi); wroteAi = true; continue; }
                if (k == "soundvolume")          { outLines.push_back("SoundVolume=" + sSv); wroteSv = true; continue; }
                if (k == "musicvolume")          { outLines.push_back("MusicVolume=" + sMv); wroteMv = true; continue; }
                if (k == "crowdvolume")          { outLines.push_back("CrowdVolume=" + sCv); wroteCv = true; continue; }
                if (k == "announcervolume")      { outLines.push_back("AnnouncerVolume=" + sAv); wroteAv = true; continue; }
                if (k == "musicmuted")           { outLines.push_back("MusicMuted=" + sMm); wroteMm = true; continue; }
                if (k == "soundmuted")           { outLines.push_back("SoundMuted=" + sSm); wroteSm = true; continue; }
                if (k == "crowdmuted")           { outLines.push_back("CrowdMuted=" + sCm); wroteCm = true; continue; }
                if (k == "announcermuted")       { outLines.push_back("AnnouncerMuted=" + sAm); wroteAm = true; continue; }
                if (k == "defaultcamera")        { outLines.push_back("DefaultCamera=" + camStr); wroteCam = true; continue; }
                if (k == "splitscreen")          { outLines.push_back("SplitScreen=" + splitStr); wroteSplit = true; continue; }
            }
        }
        outLines.push_back(rawLine);
    }

    if (!seenGraphicsSec) {
        outLines.push_back("[Begin Graphics Config]");
        outLines.push_back("FullScreen=" + sFs);
        outLines.push_back("VSync=" + sVs);
        outLines.push_back("FrameCap=" + sFc);
        outLines.push_back("[End Graphics Config]");
    }
    if (!seenRa2Sec) {
        outLines.push_back("[Begin RA2 Config]");
        outLines.push_back("GraphicEffects=" + sGe);
        outLines.push_back("GraphicMessages=" + sGm);
        outLines.push_back("ArenaIntros=" + sAi);
        outLines.push_back("SoundVolume=" + sSv);
        outLines.push_back("MusicVolume=" + sMv);
        outLines.push_back("CrowdVolume=" + sCv);
        outLines.push_back("AnnouncerVolume=" + sAv);
        outLines.push_back("MusicMuted=" + sMm);
        outLines.push_back("SoundMuted=" + sSm);
        outLines.push_back("CrowdMuted=" + sCm);
        outLines.push_back("AnnouncerMuted=" + sAm);
        outLines.push_back("DefaultCamera=" + camStr);
        outLines.push_back("SplitScreen=" + splitStr);
        outLines.push_back("[End RA2 Config]");
    }

    std::string out;
    out.reserve(existingText.size() + 128);
    for (const std::string& ln : outLines) {
        out += ln;
        out += nlSeq;
    }
    return out;
}

inline RA2Config loadRA2ConfigFile(const std::string& path) {
    std::ifstream f(path, std::ios::binary);
    if (!f) return RA2Config{};
    std::string contents((std::istreambuf_iterator<char>(f)), std::istreambuf_iterator<char>());
    return parseRA2Config(contents);
}

inline bool saveRA2ConfigFile(const std::string& path, const RA2Config& cfg) {
    std::string existing;
    {
        std::ifstream fin(path, std::ios::binary);
        if (fin) existing.assign((std::istreambuf_iterator<char>(fin)), std::istreambuf_iterator<char>());
    }
    const std::string updated = updateRA2ConfigText(existing, cfg);
    std::ofstream fout(path, std::ios::binary | std::ios::trunc);
    if (!fout) return false;
    fout.write(updated.data(), static_cast<std::streamsize>(updated.size()));
    return fout.good();
}

}  // namespace ra2
