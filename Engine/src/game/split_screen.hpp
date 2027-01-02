#pragma once
// Pure C++20 split-screen viewport layout helper (zero raylib or OS dependencies).
#include <algorithm>
#include <cctype>
#include <cstdint>
#include <string>
#include <string_view>
#include <vector>

namespace ra2::split {

enum class SplitScreenMode : std::uint8_t {
    Off = 0,
    Horizontal = 1,  // 2P: Top / Bottom; 3-4P: 2x2 grid
    Vertical = 2,    // 2P: Left / Right; 3-4P: 2x2 grid
};

enum class SplitCamStyle : std::uint8_t {
    Driver = 0,
    Orbit = 1,
};

inline SplitScreenMode parseSplitScreenMode(std::string_view s) {
    size_t a = 0, b = s.size();
    while (a < b && std::isspace(static_cast<unsigned char>(s[a]))) ++a;
    while (b > a && std::isspace(static_cast<unsigned char>(s[b - 1]))) --b;
    std::string low;
    low.reserve(b - a);
    for (size_t i = a; i < b; ++i) {
        low.push_back(static_cast<char>(std::tolower(static_cast<unsigned char>(s[i]))));
    }
    if (low == "horizontal" || low == "horiz" || low == "h") return SplitScreenMode::Horizontal;
    if (low == "vertical" || low == "vert" || low == "v") return SplitScreenMode::Vertical;
    return SplitScreenMode::Off;
}

inline const char* splitScreenModeConfigName(SplitScreenMode m) {
    switch (m) {
        case SplitScreenMode::Horizontal: return "horizontal";
        case SplitScreenMode::Vertical:   return "vertical";
        default:                          return "off";
    }
}

inline const char* splitScreenModeLabel(SplitScreenMode m) {
    switch (m) {
        case SplitScreenMode::Horizontal: return "Horizontal";
        case SplitScreenMode::Vertical:   return "Vertical";
        default:                          return "Off";
    }
}

inline SplitScreenMode cycleSplitScreenMode(SplitScreenMode m, int dir = 1) {
    static constexpr SplitScreenMode kOrder[3] = {
        SplitScreenMode::Off,
        SplitScreenMode::Horizontal,
        SplitScreenMode::Vertical,
    };
    int idx = static_cast<int>(m);
    if (idx < 0 || idx > 2) idx = 0;
    const int step = (dir < 0) ? -1 : 1;
    idx = (idx + step + 3) % 3;
    return kOrder[idx];
}

struct ViewportRect {
    int x = 0;
    int y = 0;
    int w = 0;
    int h = 0;
    int botSlot = -1;     // slot index in slots[], or -2 for arena overview
    int playerNum = 0;    // 1..4 for player viewports, 0 for overview
    bool isOverview = false;
};

inline std::vector<ViewportRect> computeSplitViewports(SplitScreenMode mode,
                                                       int screenW,
                                                       int screenH,
                                                       const std::vector<int>& humanSlots) {
    std::vector<ViewportRect> out;
    if (mode == SplitScreenMode::Off || humanSlots.size() < 2 || screenW < 64 || screenH < 64) {
        return out;
    }
    const int halfW = screenW / 2;
    const int remW = screenW - halfW;
    const int halfH = screenH / 2;
    const int remH = screenH - halfH;

    if (humanSlots.size() == 2) {
        out.reserve(2);
        if (mode == SplitScreenMode::Horizontal) {
            out.push_back({0, 0, screenW, halfH, humanSlots[0], humanSlots[0] + 1, false});
            out.push_back({0, halfH, screenW, remH, humanSlots[1], humanSlots[1] + 1, false});
        } else {
            out.push_back({0, 0, halfW, screenH, humanSlots[0], humanSlots[0] + 1, false});
            out.push_back({halfW, 0, remW, screenH, humanSlots[1], humanSlots[1] + 1, false});
        }
        return out;
    }

    // 3 or 4 human players: 2x2 grid (3P uses bottom-right quadrant as Arena Overview).
    out.reserve(4);
    const int qx[4] = {0, halfW, 0, halfW};
    const int qy[4] = {0, 0, halfH, halfH};
    const int qw[4] = {halfW, remW, halfW, remW};
    const int qh[4] = {halfH, halfH, remH, remH};
    for (int q = 0; q < 4; ++q) {
        if (q < 3 || humanSlots.size() >= 4) {
            const int slot = humanSlots[q];
            out.push_back({qx[q], qy[q], qw[q], qh[q], slot, slot + 1, false});
        } else {
            out.push_back({qx[q], qy[q], qw[q], qh[q], -2, 0, true});
        }
    }
    return out;
}

}  // namespace ra2::split
