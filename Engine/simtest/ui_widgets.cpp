// RA2 UI widgets, asset lookup, and install picker helpers extracted from simtest/main.cpp.
#include "ui_widgets.hpp"

#include <algorithm>
#include <atomic>
#include <cctype>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <filesystem>
#include <functional>
#include <fstream>
#include <mutex>
#include <set>
#include <sstream>
#include <string>
#include <thread>
#include <vector>

#include "formats/bot.hpp"
#include "formats/cfz.hpp"
#include "game/install_scan.hpp"
#include "game/weight_class.hpp"
#include "crash_dump.hpp"

namespace fs = std::filesystem;
using namespace ra2;

bool gUiInputBlocked = false;
ra2::audio::AudioEngine* gUiAudio = nullptr;
void playUiClick(float vol, float pitch) {
    if (gUiAudio && gUiAudio->isEnabled() && gUiAudio->effectiveSfxGain() > 1e-4f) {
        gUiAudio->play2D("sounds\\button_click.wav", vol, pitch, ra2::audio::AudioBus::Sfx);
    }
}
void playWorkshopSfx(const char* clip, float vol) {
    if (!clip) { playUiClick(vol); return; }
    if (gUiAudio && gUiAudio->isEnabled() && gUiAudio->effectiveSfxGain() > 1e-4f) {
        gUiAudio->play2D(clip, vol, 1.0f, ra2::audio::AudioBus::Sfx);
    }
}

bool uiButton(Rectangle r, const char* label, bool selected, bool enabled, int fontSize) {
    const bool hov = !gUiInputBlocked && enabled && CheckCollisionPointRec(GetMousePosition(), r);
    Color bg = !enabled ? Color{30, 34, 42, 200} : selected ? Color{50, 110, 190, 240} : hov ? Color{60, 80, 115, 240} : Color{38, 48, 66, 235};
    DrawRectangleRec(r, bg);
    DrawRectangleLinesEx(r, 1.f, selected ? Color{140, 190, 255, 255} : Color{90, 105, 130, 255});
    const int tw = MeasureText(label, fontSize);
    DrawText(label, static_cast<int>(r.x + (r.width - tw) / 2), static_cast<int>(r.y + (r.height - fontSize) / 2), fontSize,
             enabled ? RAYWHITE : GRAY);
    if (hov && IsMouseButtonPressed(MOUSE_BUTTON_LEFT)) {
        playUiClick();
        return true;
    }
    return false;
}

std::string fitText(const std::string& s, int maxW, int fontSize) {
    if (MeasureText(s.c_str(), fontSize) <= maxW) return s;
    std::string t = s;
    while (t.size() > 3 && MeasureText((t + "...").c_str(), fontSize) > maxW) t.pop_back();
    return t + "...";
}

bool samePath(const std::string& a, const std::string& b) {
    if (a.empty() || b.empty() || a == "none" || b == "none") return false;
    std::error_code ec;
    return fs::equivalent(fs::path(a), fs::path(b), ec);
}

// Scrollable pick list; returns the clicked item index or -1.
int uiPickList(Rectangle r, const char* title, const std::vector<BotEntry>& items, int& scroll, const std::string& current) {
    const Vector2 mouse = GetMousePosition();
    DrawRectangleRec(r, Color{18, 22, 28, 240});
    DrawRectangleLinesEx(r, 1.f, Color{90, 105, 130, 255});
    drawTextOutlined(title, static_cast<int>(r.x) + 10, static_cast<int>(r.y) + 8, 16, SKYBLUE);
    const int rowH = 26, top = static_cast<int>(r.y) + 34;
    const int rows = std::max(1, (static_cast<int>(r.height) - 42) / rowH);
    if (!gUiInputBlocked && CheckCollisionPointRec(mouse, r))
        scroll = std::clamp(scroll - static_cast<int>(GetMouseWheelMove()), 0, std::max(0, static_cast<int>(items.size()) - rows));
    if (items.empty()) drawTextOutlined("Nothing found", static_cast<int>(r.x) + 10, top + 6, 16, LIGHTGRAY);
    int clicked = -1;
    const int end = std::min(static_cast<int>(items.size()), scroll + rows);
    for (int i = scroll; i < end; ++i) {
        Rectangle row{r.x + 6, static_cast<float>(top + (i - scroll) * rowH), r.width - 12, static_cast<float>(rowH - 2)};
        const bool hov = !gUiInputBlocked && CheckCollisionPointRec(mouse, row);
        if (hov) DrawRectangleRec(row, Color{55, 75, 110, 220});
        else if (samePath(items[i].path, current)) DrawRectangleRec(row, Color{40, 58, 82, 180});
        drawTextOutlined(fitText(items[i].label, static_cast<int>(row.width) - 12, 15).c_str(), static_cast<int>(row.x) + 6,
                         static_cast<int>(row.y) + 4, 15, hov ? WHITE : RAYWHITE);
        if (hov && IsMouseButtonPressed(MOUSE_BUTTON_LEFT)) {
            clicked = i;
            playUiClick();
        }
    }
    return clicked;
}

// Bot picker grouped by team: logo, team name and catchphrase headers, then thumbnail grid or rows.
int uiBotList(Rectangle r, const char* title, const std::vector<BotEntry>& items, float& scroll, const std::string& current,
                     const std::string& assets, int anchorClass, bool useWeight7,
                     const std::function<void(int, std::string&, std::string&, Texture2D&)>& groupHeaderFn,
                     bool drawFrame, Texture2D fallbackThumb, bool gridMode) {
    const Vector2 mouse = GetMousePosition();
    if (drawFrame) {
        DrawRectangleRec(r, Color{18, 22, 28, 240});
        DrawRectangleLinesEx(r, 1.f, Color{90, 105, 130, 255});
        if (title) drawTextOutlined(title, static_cast<int>(r.x) + 10, static_cast<int>(r.y) + 8, 16, SKYBLUE);
    }
    const float hdrH = 56.f, rowH = 54.f;
    const Rectangle view = drawFrame ? Rectangle{r.x + 1, r.y + 34, r.width - 2, r.height - 36} : r;
    const float padL = 8.f, padR = 14.f, gap = 8.f;
    const float innerW = std::max(120.f, view.width - padL - padR);
    const int cols = std::max(2, static_cast<int>((innerW + gap) / 118.f));
    const float tileW = std::floor((innerW - gap * static_cast<float>(cols - 1)) / static_cast<float>(cols));
    const float tileH = 134.f;

    float total = 0.f;
    if (gridMode) {
        size_t i = 0;
        while (i < items.size()) {
            size_t j = i + 1;
            while (j < items.size() && items[j].team == items[i].team) ++j;
            const size_t cnt = j - i;
            const size_t rows = (cnt + static_cast<size_t>(cols) - 1) / static_cast<size_t>(cols);
            total += hdrH + static_cast<float>(rows) * (tileH + gap) + 4.f;
            i = j;
        }
    } else {
        for (size_t i = 0; i < items.size(); ++i)
            total += (i == 0 || items[i].team != items[i - 1].team) ? hdrH + rowH : rowH;
    }

    const float maxScrollPre = std::max(0.f, total - view.height);
    if (!gUiInputBlocked && CheckCollisionPointRec(mouse, r))
        scroll -= GetMouseWheelMove() * 48.f;
    scroll = std::clamp(scroll, 0.f, maxScrollPre);
    int clicked = -1;
    auto drawGroupHeader = [&](const BotEntry& e, float hy) {
        DrawRectangle(static_cast<int>(view.x), static_cast<int>(hy) + 4, static_cast<int>(view.width), static_cast<int>(hdrH) - 6, Color{30, 40, 58, 255});
        std::string hdrName, hdrMotto;
        Texture2D lg{};
        if (groupHeaderFn) {
            groupHeaderFn(e.team, hdrName, hdrMotto, lg);
        } else {
            const TeamInfo* ti = gAi.team(e.team);
            lg = e.team >= 0 ? logoFor(e.team, assets) : Texture2D{};
            hdrName = ti ? ti->name : "Other";
            if (ti && !ti->catchphrase.empty()) hdrMotto = "\"" + ti->catchphrase + "\"";
        }
        if (lg.id) DrawTexturePro(lg, {0, 0, static_cast<float>(lg.width), static_cast<float>(lg.height)},
                                  {view.x + 8, hy + 6, 44, 44}, {0, 0}, 0.f, WHITE);
        const int tx = static_cast<int>(view.x) + 62, tw = static_cast<int>(view.width) - 72;
        drawTextOutlined(fitText(hdrName, tw, 18).c_str(), tx, static_cast<int>(hy) + 9, 18, GOLD);
        if (!hdrMotto.empty()) drawTextOutlined(fitText(hdrMotto, tw, 14).c_str(), tx, static_cast<int>(hy) + 33, 14, LIGHTGRAY);
    };

    BeginScissorMode(static_cast<int>(view.x), static_cast<int>(view.y), static_cast<int>(view.width), static_cast<int>(view.height));
    if (items.empty()) {
        drawTextOutlined("No matching robots for this filter.",
                         static_cast<int>(view.x) + 14, static_cast<int>(view.y) + 16, 15, LIGHTGRAY);
    }
    float y = view.y - scroll;
    if (gridMode) {
        size_t i = 0;
        while (i < items.size()) {
            size_t j = i + 1;
            while (j < items.size() && items[j].team == items[i].team) ++j;
            if (y + hdrH >= view.y && y <= view.y + view.height) drawGroupHeader(items[i], y);
            y += hdrH;
            const size_t cnt = j - i;
            const size_t rows = (cnt + static_cast<size_t>(cols) - 1) / static_cast<size_t>(cols);
            const float thumbSz = std::min(86.f, tileW - 14.f);
            for (size_t k = 0; k < cnt; ++k) {
                const int col = static_cast<int>(k % static_cast<size_t>(cols));
                const int row = static_cast<int>(k / static_cast<size_t>(cols));
                const float ty = y + static_cast<float>(row) * (tileH + gap);
                if (ty + tileH < view.y || ty > view.y + view.height) continue;
                const BotEntry& e = items[i + k];
                const Rectangle tile{view.x + padL + static_cast<float>(col) * (tileW + gap), ty, tileW, tileH};
                const int key = entryClassKey(e, useWeight7);
                const bool hov = !gUiInputBlocked && CheckCollisionPointRec(mouse, tile) && CheckCollisionPointRec(mouse, view);
                const bool sel = samePath(e.path, current);
                const bool mismatch = anchorClass >= 0 && key != anchorClass;
                DrawRectangleRec(tile, hov ? Color{55, 75, 110, 220} : sel ? Color{42, 64, 96, 220} : Color{26, 30, 38, 210});
                DrawRectangleLinesEx(tile, sel ? 2.f : 1.f, sel ? Color{170, 185, 255, 255} : hov ? Color{140, 160, 195, 230} : Color{74, 82, 96, 200});
                const Rectangle tBox{tile.x + std::floor((tileW - thumbSz) * 0.5f), tile.y + 6.f, thumbSz, thumbSz};
                drawBotThumbBox(tBox, e.path, fallbackThumb, false);
                const std::string bName = fitText(e.name.empty() ? e.label : e.name, static_cast<int>(tileW) - 8, 13);
                const int nw = MeasureText(bName.c_str(), 13);
                drawTextOutlined(bName.c_str(), static_cast<int>(tile.x + (tileW - static_cast<float>(nw)) * 0.5f),
                                 static_cast<int>(tile.y + 6.f + thumbSz + 4.f), 13, mismatch ? GRAY : WHITE);
                const char* cn = useWeight7
                    ? (e.massKg > 0.f ? TextFormat("%s (%.0fkg)", weightTier7Short(e.tier7), e.massKg) : weightTier7Short(e.tier7))
                    : className(e.cls);
                const std::string cFit = fitText(cn, static_cast<int>(tileW) - 8, 11);
                const Color cc = useWeight7 ? tier7Color(e.tier7) : classColor(e.cls);
                const int cw = MeasureText(cFit.c_str(), 11);
                drawTextOutlined(cFit.c_str(), static_cast<int>(tile.x + (tileW - static_cast<float>(cw)) * 0.5f),
                                 static_cast<int>(tile.y + 6.f + thumbSz + 22.f), 11, cc);
                if (hov && IsMouseButtonPressed(MOUSE_BUTTON_LEFT)) clicked = static_cast<int>(i + k);
            }
            y += static_cast<float>(rows) * (tileH + gap) + 4.f;
            i = j;
        }
    } else {
        for (size_t i = 0; i < items.size(); ++i) {
            const BotEntry& e = items[i];
            if (i == 0 || e.team != items[i - 1].team) {
                if (y + hdrH >= view.y && y <= view.y + view.height) drawGroupHeader(e, y);
                y += hdrH;
            }
            Rectangle row{view.x + 10, y, view.width - 24, rowH - 4};
            if (y + rowH >= view.y && y <= view.y + view.height) {
                const int key = entryClassKey(e, useWeight7);
                const bool hov = !gUiInputBlocked && CheckCollisionPointRec(mouse, row) && CheckCollisionPointRec(mouse, view);
                const bool mismatch = anchorClass >= 0 && key != anchorClass;
                if (hov) DrawRectangleRec(row, Color{55, 75, 110, 220});
                else if (samePath(e.path, current)) DrawRectangleRec(row, Color{40, 58, 82, 180});
                else DrawRectangleRec(row, Color{24, 28, 36, 175});
                DrawRectangleLinesEx(row, 1.f, hov ? Color{140, 160, 195, 220} : Color{62, 68, 80, 160});
                drawBotThumbBox({row.x + 4.f, row.y + 3.f, 44.f, 44.f}, e.path, fallbackThumb, false);
                const char* cn = useWeight7
                    ? (e.massKg > 0.f ? TextFormat("%s (%.0fkg)", weightTier7Short(e.tier7), e.massKg) : weightTier7Name(e.tier7))
                    : className(e.cls);
                const Color cc = useWeight7 ? tier7Color(e.tier7) : classColor(e.cls);
                drawTextOutlined(fitText(e.name.empty() ? e.label : e.name, static_cast<int>(row.width) - 66, 17).c_str(),
                                 static_cast<int>(row.x) + 56, static_cast<int>(row.y) + 6, 17, mismatch ? GRAY : WHITE);
                drawTextOutlined(cn, static_cast<int>(row.x) + 56, static_cast<int>(row.y) + 28, 13, cc);
                if (hov && IsMouseButtonPressed(MOUSE_BUTTON_LEFT)) clicked = static_cast<int>(i);
            }
            y += rowH;
        }
    }
    EndScissorMode();
    // Scroll bar: drag the thumb or click the track to jump.
    const float maxScroll = std::max(0.f, total - view.height);
    if (maxScroll > 0.f) {
        const Rectangle track{r.x + r.width - 9, view.y + 2, 6, view.height - 4};
        const float thumbH = std::max(30.f, track.height * view.height / total);
        const float thumbY = track.y + (track.height - thumbH) * (scroll / maxScroll);
        DrawRectangleRec(track, Color{30, 36, 46, 255});
        DrawRectangleRec({track.x, thumbY, track.width, thumbH}, Color{120, 150, 200, 255});
        static bool dragging = false;
        const Rectangle hit{track.x - 8, track.y, track.width + 16, track.height};
        if (!gUiInputBlocked && IsMouseButtonPressed(MOUSE_BUTTON_LEFT) && CheckCollisionPointRec(mouse, hit)) dragging = true;
        if (!IsMouseButtonDown(MOUSE_BUTTON_LEFT)) dragging = false;
        if (dragging) {
            const float t = std::clamp((mouse.y - track.y - thumbH * 0.5f) / (track.height - thumbH), 0.f, 1.f);
            scroll = t * maxScroll;
            clicked = -1;
        }
    }
    if (clicked >= 0) playUiClick();
    return clicked;
}

std::string findUiFile(const fs::path& exeDir, const std::string& assets, const std::string& rel) {
    std::error_code ec;
    fs::path p1 = fs::path(assets) / "UI" / rel;
    if (fs::exists(p1, ec)) return p1.string();
    for (fs::path start : {exeDir, fs::current_path(ec)}) {
        fs::path d = start;
        for (int up = 0; up < 6 && !d.empty(); ++up) {
            fs::path a = d / "UI" / rel;
            if (fs::exists(a, ec)) return a.string();
            fs::path b = d / "Robot Arena 2 Decompiled" / "UI" / rel;
            if (fs::exists(b, ec)) return b.string();
            fs::path p = d.parent_path();
            if (p == d) break;
            d = p;
        }
    }
    return {};
}

Texture2D uiTex(const fs::path& exeDir, const std::string& assets, const std::string& rel) {
    const std::string p = findUiFile(exeDir, assets, rel);
    return p.empty() ? Texture2D{} : loadTex(p).tex;
}


UiTexBg uiTexWithBg(const fs::path& exeDir, const std::string& assets, const std::string& rel, Color fallbackBg) {
    UiTexBg out{};
    out.bg = fallbackBg;
    const std::string p = findUiFile(exeDir, assets, rel);
    if (p.empty()) return out;
    Image img = LoadImage(p.c_str());
    if (img.data) {
        if (img.width > 0 && img.height > 0) {
            out.bg = GetImageColor(img, 0, 0);
            out.bg.a = 255;
        }
        out.tex = LoadTextureFromImage(img);
        UnloadImage(img);
    } else {
        out.tex = loadTex(p).tex;
    }
    return out;
}

std::vector<BotEntry> filteredBots(const std::vector<BotEntry>& src, int weightFilter,
                                          bool useWeight7, bool allowCheatbot2) {
    if (weightFilter < 0 && allowCheatbot2) return src;
    std::vector<BotEntry> out;
    for (const BotEntry& b : src) {
        if (!allowCheatbot2 && b.usesCheatbot2) continue;
        if (weightFilter >= 0 && entryClassKey(b, useWeight7) != weightFilter) continue;
        out.push_back(b);
    }
    return out;
}

bool matchesBotSearch(const BotEntry& e, const std::string& query, const std::string& groupName) {
    if (query.empty()) return true;
    auto toLowerAscii = [](const std::string& s) {
        std::string out;
        out.reserve(s.size());
        for (unsigned char c : s) out.push_back(static_cast<char>(std::tolower(c)));
        return out;
    };
    std::string haystack = toLowerAscii(e.name);
    haystack.push_back(' ');
    haystack += toLowerAscii(e.label);
    haystack.push_back(' ');
    haystack += toLowerAscii(groupName);
    std::istringstream iss(toLowerAscii(query));
    std::string tok;
    while (iss >> tok) {
        if (haystack.find(tok) == std::string::npos) return false;
    }
    return true;
}

void drawCementBg(Texture2D bg, float sw, float sh) {
    ClearBackground(Color{42, 44, 48, 255});
    if (bg.id) {
        DrawTexturePro(bg, {0, 0, static_cast<float>(bg.width), static_cast<float>(bg.height)},
                       {0.f, 0.f, sw, sh}, {0, 0}, 0.f, Color{215, 215, 220, 255});
    }
    DrawRectangle(0, 0, static_cast<int>(sw), 66, Color{0, 0, 0, 55});
    DrawRectangle(0, static_cast<int>(sh) - 52, static_cast<int>(sw), 52, Color{0, 0, 0, 65});
}

bool uiRa2Button(Rectangle r, const char* label, bool selected, bool enabled, int fontSize) {
    const bool hov = !gUiInputBlocked && enabled && CheckCollisionPointRec(GetMousePosition(), r);
    const Color bg = !enabled  ? Color{46, 48, 52, 225}
                   : selected  ? Color{102, 84, 184, 245}
                   : hov       ? Color{92, 96, 108, 245}
                               : Color{70, 72, 78, 240};
    DrawRectangleRec(r, bg);
    DrawRectangleLinesEx(r, 1.f, selected ? Color{195, 185, 255, 255} : Color{26, 28, 32, 255});
    DrawLine(static_cast<int>(r.x) + 1, static_cast<int>(r.y) + 1,
             static_cast<int>(r.x + r.width) - 1, static_cast<int>(r.y) + 1,
             enabled ? Color{150, 152, 160, 140} : Color{85, 88, 92, 80});
    const int tw = MeasureText(label, fontSize);
    DrawText(label, static_cast<int>(r.x + (r.width - tw) * 0.5f), static_cast<int>(r.y + (r.height - fontSize) * 0.5f),
             fontSize, enabled ? WHITE : Color{130, 134, 140, 220});
    if (hov && IsMouseButtonPressed(MOUSE_BUTTON_LEFT)) {
        playUiClick();
        return true;
    }
    return false;
}

void uiCheckbox(Rectangle hit, const char* label, bool& val, Texture2D texOn, Texture2D texOff, int fontSize, bool clickSfx) {
    const Vector2 m = GetMousePosition();
    const bool hov = !gUiInputBlocked && CheckCollisionPointRec(m, hit);
    const float sz = 16.f;
    const float cy = hit.y + (hit.height - sz) * 0.5f;
    Texture2D tx = val ? texOn : texOff;
    if (tx.id) {
        DrawTexturePro(tx, {0, 0, static_cast<float>(tx.width), static_cast<float>(tx.height)},
                       {hit.x, cy, sz, sz}, {0, 0}, 0.f, WHITE);
    } else {
        DrawRectangle(static_cast<int>(hit.x), static_cast<int>(cy), static_cast<int>(sz), static_cast<int>(sz), Color{28, 30, 34, 255});
        DrawRectangleLines(static_cast<int>(hit.x), static_cast<int>(cy), static_cast<int>(sz), static_cast<int>(sz), hov ? WHITE : LIGHTGRAY);
        if (val) DrawText("X", static_cast<int>(hit.x) + 4, static_cast<int>(cy) + 1, 14, WHITE);
    }
    drawTextOutlined(label, static_cast<int>(hit.x + sz + 8.f), static_cast<int>(hit.y + (hit.height - fontSize) * 0.5f),
                     fontSize, hov ? WHITE : RAYWHITE);
    if (hov && IsMouseButtonPressed(MOUSE_BUTTON_LEFT)) {
        val = !val;
        if (clickSfx) playUiClick();
    }
}

void drawTiledDialogBg(Texture2D pat, Rectangle r) {
    DrawRectangleRec(r, Color{58, 60, 64, 248});
    if (pat.id) {
        BeginScissorMode(static_cast<int>(r.x), static_cast<int>(r.y),
                         static_cast<int>(r.width), static_cast<int>(r.height));
        const float tw = static_cast<float>(std::max(1, pat.width));
        const float th = static_cast<float>(std::max(1, pat.height));
        for (float y = r.y; y < r.y + r.height; y += th) {
            for (float x = r.x; x < r.x + r.width; x += tw) {
                DrawTexture(pat, static_cast<int>(x), static_cast<int>(y), WHITE);
            }
        }
        EndScissorMode();
    }
    DrawRectangleLinesEx(r, 1.f, Color{12, 14, 16, 255});
    DrawRectangleLinesEx({r.x + 1.f, r.y + 1.f, r.width - 2.f, r.height - 2.f}, 1.f, Color{135, 138, 146, 175});
}

bool uiRadio(Rectangle hit, const char* label, bool selected, Texture2D texOn, Texture2D texOff, int fontSize) {
    const Vector2 m = GetMousePosition();
    const bool hov = !gUiInputBlocked && CheckCollisionPointRec(m, hit);
    const float sz = 16.f;
    const float cy = hit.y + (hit.height - sz) * 0.5f;
    Texture2D tx = selected ? texOn : texOff;
    if (tx.id) {
        DrawTexturePro(tx, {0, 0, static_cast<float>(tx.width), static_cast<float>(tx.height)},
                       {hit.x, cy, sz, sz}, {0, 0}, 0.f, WHITE);
    } else {
        DrawCircle(static_cast<int>(hit.x + 8.f), static_cast<int>(cy + 8.f), 8.f, Color{36, 38, 42, 255});
        DrawCircleLines(static_cast<int>(hit.x + 8.f), static_cast<int>(cy + 8.f), 8.f, hov ? WHITE : LIGHTGRAY);
        if (selected) DrawCircle(static_cast<int>(hit.x + 8.f), static_cast<int>(cy + 8.f), 4.f, WHITE);
    }
    drawTextOutlined(label, static_cast<int>(hit.x + sz + 8.f), static_cast<int>(hit.y + (hit.height - fontSize) * 0.5f),
                     fontSize, hov ? WHITE : RAYWHITE);
    if (hov && IsMouseButtonPressed(MOUSE_BUTTON_LEFT)) {
        playUiClick();
        return true;
    }
    return false;
}

bool uiHorizSlider(Rectangle trackHit, float& val01, bool& dragging, bool& releasedNow, Texture2D knobTex) {
    val01 = std::clamp(val01, 0.f, 1.f);
    releasedNow = false;
    const Vector2 m = GetMousePosition();
    if (!gUiInputBlocked && IsMouseButtonPressed(MOUSE_BUTTON_LEFT) && CheckCollisionPointRec(m, trackHit)) {
        dragging = true;
    }
    if (dragging && !IsMouseButtonDown(MOUSE_BUTTON_LEFT)) {
        dragging = false;
        releasedNow = true;
    }
    bool changed = false;
    const float pad = 8.f;
    const float span = std::max(1.f, trackHit.width - 2.f * pad);
    if (dragging) {
        const float nv = std::clamp((m.x - (trackHit.x + pad)) / span, 0.f, 1.f);
        if (std::fabs(nv - val01) > 1e-4f) {
            val01 = nv;
            changed = true;
        }
    }
    const float ty = trackHit.y + trackHit.height * 0.5f - 3.f;
    DrawRectangleRec({trackHit.x + pad, ty, span, 6.f}, Color{16, 18, 20, 255});
    const float kx = trackHit.x + pad + val01 * span;
    if (knobTex.id) {
        DrawTexturePro(knobTex, {0, 0, static_cast<float>(knobTex.width), static_cast<float>(knobTex.height)},
                       {kx - 8.f, trackHit.y + trackHit.height * 0.5f - 14.f, 16.f, 28.f}, {0, 0}, 0.f, WHITE);
    } else {
        DrawRectangleRec({kx - 7.f, trackHit.y + trackHit.height * 0.5f - 12.f, 14.f, 24.f},
                         dragging ? Color{170, 174, 184, 255} : Color{135, 138, 146, 255});
        DrawRectangleLinesEx({kx - 7.f, trackHit.y + trackHit.height * 0.5f - 12.f, 14.f, 24.f}, 1.f, BLACK);
    }
    return changed;
}

bool uiDropdownButton(Rectangle r, const char* text, Texture2D texDown, bool open) {
    const Vector2 m = GetMousePosition();
    const bool hov = !gUiInputBlocked && CheckCollisionPointRec(m, r);
    DrawRectangleRec(r, Color{8, 10, 12, 250});
    DrawRectangleLinesEx(r, 1.f, (open || hov) ? Color{210, 215, 224, 255} : Color{130, 134, 142, 255});
    DrawText(text, static_cast<int>(r.x) + 8, static_cast<int>(r.y + (r.height - 15) * 0.5f), 15, Color{245, 145, 45, 255});
    const float aw = r.height - 4.f;
    const Rectangle ar{r.x + r.width - aw - 2.f, r.y + 2.f, aw, aw};
    if (texDown.id) {
        DrawTexturePro(texDown, {0, 0, static_cast<float>(texDown.width), static_cast<float>(texDown.height)},
                       ar, {0, 0}, 0.f, WHITE);
    } else {
        DrawRectangleRec(ar, Color{90, 94, 102, 255});
        DrawRectangleLinesEx(ar, 1.f, BLACK);
        DrawText("v", static_cast<int>(ar.x + aw * 0.3f), static_cast<int>(ar.y + 1.f), 14, BLACK);
    }
    if (hov && IsMouseButtonPressed(MOUSE_BUTTON_LEFT)) {
        playUiClick();
        return true;
    }
    return false;
}

bool uiIntSlider(Rectangle trackHit, int& val, int minVal, int maxVal, int& dragId, int myId, Texture2D knobTex) {
    maxVal = std::max(minVal, maxVal);
    val = std::clamp(val, minVal, maxVal);
    const Vector2 m = GetMousePosition();
    if (!gUiInputBlocked && IsMouseButtonPressed(MOUSE_BUTTON_LEFT) && CheckCollisionPointRec(m, trackHit)) dragId = myId;
    if (!IsMouseButtonDown(MOUSE_BUTTON_LEFT) && dragId == myId) dragId = -1;
    bool changed = false;
    const float pad = 8.f;
    const float span = std::max(1.f, trackHit.width - 2.f * pad);
    if (dragId == myId && maxVal > minVal) {
        const float t = std::clamp((m.x - (trackHit.x + pad)) / span, 0.f, 1.f);
        const int nv = minVal + static_cast<int>(std::lround(t * (maxVal - minVal)));
        if (nv != val) { val = nv; changed = true; }
    }
    const float ty = trackHit.y + trackHit.height * 0.5f - 3.f;
    DrawRectangleRec({trackHit.x + pad, ty, span, 6.f}, Color{18, 20, 24, 255});
    DrawRectangleLinesEx({trackHit.x + pad, ty, span, 6.f}, 1.f, Color{95, 100, 110, 255});
    const float frac = (maxVal > minVal) ? static_cast<float>(val - minVal) / (maxVal - minVal) : 0.f;
    const float kx = trackHit.x + pad + frac * span;
    DrawRectangleRec({trackHit.x + pad, ty, frac * span, 6.f}, Color{102, 84, 184, 220});
    if (knobTex.id) {
        DrawTexturePro(knobTex, {0, 0, static_cast<float>(knobTex.width), static_cast<float>(knobTex.height)},
                       {kx - 9.f, trackHit.y + trackHit.height * 0.5f - 10.f, 18.f, 20.f}, {0, 0}, 0.f, WHITE);
    } else {
        DrawRectangleRec({kx - 7.f, trackHit.y + trackHit.height * 0.5f - 10.f, 14.f, 20.f},
                         dragId == myId ? Color{160, 140, 255, 255} : Color{200, 204, 212, 255});
        DrawRectangleLinesEx({kx - 7.f, trackHit.y + trackHit.height * 0.5f - 10.f, 14.f, 20.f}, 1.f, BLACK);
    }
    return changed;
}

int uiArenaList(Rectangle r, const std::vector<ArenaEntry>& allArenas, const std::vector<int>& indices,
                       int currentArenaIdx, float& scroll) {
    const Vector2 mouse = GetMousePosition();
    DrawRectangleRec(r, Color{4, 5, 7, 250});
    DrawRectangleLinesEx(r, 1.f, Color{130, 134, 142, 255});
    const float rowH = 26.f;
    const float total = static_cast<float>(indices.size()) * rowH;
    const Rectangle view{r.x + 2, r.y + 4, r.width - 14, r.height - 8};
    if (!gUiInputBlocked && CheckCollisionPointRec(mouse, r))
        scroll = std::clamp(scroll - GetMouseWheelMove() * 44.f, 0.f, std::max(0.f, total - view.height));
    int clicked = -1;
    BeginScissorMode(static_cast<int>(view.x), static_cast<int>(view.y), static_cast<int>(view.width), static_cast<int>(view.height));
    for (size_t i = 0; i < indices.size(); ++i) {
        const int aIdx = indices[i];
        const float y = view.y + i * rowH - scroll;
        if (y + rowH < view.y || y > view.y + view.height) continue;
        Rectangle row{view.x + 2, y, view.width - 4, rowH - 2};
        const bool sel = (aIdx == currentArenaIdx);
        const bool hov = !gUiInputBlocked && CheckCollisionPointRec(mouse, row) && CheckCollisionPointRec(mouse, view);
        if (sel) DrawRectangleRec(row, Color{48, 52, 168, 255});
        else if (hov) DrawRectangleRec(row, Color{38, 42, 72, 220});
        DrawText(fitText(allArenas[aIdx].name, static_cast<int>(row.width) - 12, 16).c_str(),
                 static_cast<int>(row.x) + 6, static_cast<int>(row.y) + 4, 16, WHITE);
        if (hov && IsMouseButtonPressed(MOUSE_BUTTON_LEFT)) {
            clicked = aIdx;
            playUiClick();
        }
    }
    EndScissorMode();
    const float maxScroll = std::max(0.f, total - view.height);
    if (maxScroll > 0.f) {
        const Rectangle track{r.x + r.width - 10, view.y, 7, view.height};
        const float thumbH = std::max(26.f, track.height * view.height / total);
        const float thumbY = track.y + (track.height - thumbH) * (scroll / maxScroll);
        DrawRectangleRec(track, Color{24, 26, 32, 255});
        DrawRectangleRec({track.x, thumbY, track.width, thumbH}, Color{110, 120, 145, 255});
    }
    return clicked;
}

void drawWrappedText(const std::string& text, Rectangle area, int fontSize, Color col) {
    if (text.empty()) return;
    std::istringstream iss(text);
    std::string word, line;
    int y = static_cast<int>(area.y);
    const int lineStep = fontSize + 4;
    while (iss >> word) {
        std::string cand = line.empty() ? word : (line + " " + word);
        if (MeasureText(cand.c_str(), fontSize) > static_cast<int>(area.width) && !line.empty()) {
            if (y + fontSize > static_cast<int>(area.y + area.height)) break;
            drawTextOutlined(line.c_str(), static_cast<int>(area.x), y, fontSize, col);
            y += lineStep;
            line = word;
        } else {
            line = std::move(cand);
        }
    }
    if (!line.empty() && y + fontSize <= static_cast<int>(area.y + area.height)) {
        drawTextOutlined(line.c_str(), static_cast<int>(area.x), y, fontSize, col);
    }
}

int drawBottomNav(float sw, float sh, Texture2D gearTex, const char* b0, bool e0,
                         const char* b1, bool e1, const char* b2, bool e2) {
    const float bw = 74.f, bh = 26.f, gap = 4.f;
    const float totalW = bw * 3.f + gap * 2.f;
    const float bx = (sw - totalW) * 0.5f;
    const float by = sh - 38.f;
    if (gearTex.id) {
        DrawTexture(gearTex, static_cast<int>(bx - gearTex.width - 6.f), static_cast<int>(by + (bh - gearTex.height) * 0.5f), WHITE);
        DrawTexture(gearTex, static_cast<int>(bx + totalW + 6.f), static_cast<int>(by + (bh - gearTex.height) * 0.5f), WHITE);
    }
    if (uiRa2Button({bx, by, bw, bh}, b0, false, e0, 15)) return 0;
    if (uiRa2Button({bx + bw + gap, by, bw, bh}, b1, false, e1, 15)) return 1;
    if (uiRa2Button({bx + 2.f * (bw + gap), by, bw, bh}, b2, false, e2, 15)) return 2;
    return -1;
}

bool uiTextInput(Rectangle r, std::string& text, int& activeId, int myId, int maxLen,
                        const char* placeholder, bool multiLine, Color textCol, int fontSize,
                        bool inputAllowed) {
    static float sBkspTimer = 0.f;
    static int sBkspOwner = -1;
    const Vector2 mouse = GetMousePosition();
    const bool hov = inputAllowed && CheckCollisionPointRec(mouse, r);
    if (inputAllowed && IsMouseButtonPressed(MOUSE_BUTTON_LEFT)) {
        if (hov) {
            activeId = myId;
            playUiClick();
        } else if (activeId == myId) {
            activeId = -1;
        }
    }
    const bool focused = inputAllowed && (activeId == myId);
    bool changed = false;
    if (focused) {
        int ch = GetCharPressed();
        while (ch > 0) {
            if (ch >= 32 && ch <= 126 && static_cast<int>(text.size()) < maxLen) {
                text.push_back(static_cast<char>(ch));
                changed = true;
            }
            ch = GetCharPressed();
        }
        if (IsKeyPressed(KEY_BACKSPACE)) {
            if (!text.empty()) { text.pop_back(); changed = true; }
            sBkspOwner = myId;
            sBkspTimer = 0.42f;
        } else if (IsKeyDown(KEY_BACKSPACE) && sBkspOwner == myId) {
            sBkspTimer -= GetFrameTime();
            if (sBkspTimer <= 0.f) {
                if (!text.empty()) { text.pop_back(); changed = true; }
                sBkspTimer = 0.045f;
            }
        } else if (sBkspOwner == myId) {
            sBkspOwner = -1;
        }
        if (!multiLine && IsKeyPressed(KEY_ENTER)) {
            activeId = -1;
        }
    }
    DrawRectangleRec(r, Color{8, 10, 12, 250});
    DrawRectangleLinesEx(r, focused ? 2.f : 1.f,
                         focused ? Color{150, 138, 235, 255} : (hov ? Color{190, 195, 205, 255} : Color{130, 134, 142, 255}));
    const bool showCursor = focused && (std::fmod(GetTime(), 1.0) < 0.55);
    BeginScissorMode(static_cast<int>(r.x) + 4, static_cast<int>(r.y) + 2,
                     std::max(1, static_cast<int>(r.width) - 8), std::max(1, static_cast<int>(r.height) - 4));
    if (text.empty() && !focused && placeholder && placeholder[0] != '\0') {
        DrawText(placeholder, static_cast<int>(r.x) + 8,
                 static_cast<int>(r.y + (multiLine ? 8.f : (r.height - fontSize) * 0.5f)),
                 fontSize, Color{110, 114, 122, 220});
    } else if (!multiLine) {
        std::string disp = text + (showCursor ? "|" : "");
        const int maxW = std::max(10, static_cast<int>(r.width) - 14);
        while (!disp.empty() && MeasureText(disp.c_str(), fontSize) > maxW) disp.erase(disp.begin());
        DrawText(disp.c_str(), static_cast<int>(r.x) + 8,
                 static_cast<int>(r.y + (r.height - fontSize) * 0.5f), fontSize, textCol);
    } else {
        const std::string disp = text + (showCursor ? "|" : "");
        const int maxW = std::max(10, static_cast<int>(r.width) - 16);
        const int lineStep = fontSize + 4;
        int y = static_cast<int>(r.y) + 7;
        std::istringstream iss(disp);
        std::string word, line;
        bool hadWord = false;
        while (iss >> word) {
            hadWord = true;
            std::string cand = line.empty() ? word : (line + " " + word);
            if (MeasureText(cand.c_str(), fontSize) > maxW && !line.empty()) {
                DrawText(line.c_str(), static_cast<int>(r.x) + 8, y, fontSize, textCol);
                y += lineStep;
                line = word;
            } else {
                line = std::move(cand);
            }
        }
        if (!line.empty()) {
            DrawText(line.c_str(), static_cast<int>(r.x) + 8, y, fontSize, textCol);
        } else if (!hadWord && showCursor) {
            DrawText("|", static_cast<int>(r.x) + 8, y, fontSize, textCol);
        }
    }
    EndScissorMode();
    return changed;
}

bool hasMusicFolderTracks(const std::string& assetsRoot, const std::string& folderName) {
    if (assetsRoot.empty() || folderName.empty()) return false;
    std::error_code ec;
    const fs::path dir = fs::path(assetsRoot) / "Music" / folderName;
    if (!fs::is_directory(dir, ec)) return false;
    for (const auto& entry : fs::directory_iterator(dir, ec)) {
        if (!entry.is_regular_file(ec)) continue;
        std::string ext = entry.path().extension().string();
        std::transform(ext.begin(), ext.end(), ext.begin(),
                       [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
        if (ext == ".mp3" || ext == ".wav" || ext == ".ogg" || ext == ".flac") return true;
    }
    return false;
}

// Locations are discovered at run time so the same build works from any folder: the viewer can sit in the
// Robot Arena 2 folder itself or in a sub-folder of it (or anywhere, with --assets).
bool looksLikeGameRoot(const fs::path& d) {
    return ra2::looksLikeGameRoot(d);
}


static fs::path installsFile(const fs::path& exeDir) { return exeDir / "OpenRobotArena2_installs.txt"; }
static fs::path legacyInstallsFile(const fs::path& exeDir) { return exeDir / "ra2_simtest_installs.txt"; }

std::vector<std::string> loadSavedInstalls(const fs::path& exeDir) {
    std::vector<std::string> out;
    std::error_code ec;
    fs::path f = installsFile(exeDir);
    if (!fs::exists(f, ec)) {
        fs::path legacy = legacyInstallsFile(exeDir);
        if (fs::exists(legacy, ec)) f = legacy;
    }
    std::ifstream in(f);
    for (std::string l; std::getline(in, l);) {
        while (!l.empty() && (l.back() == '\r' || l.back() == ' ')) l.pop_back();
        if (!l.empty()) out.push_back(l);
    }
    return out;
}

void saveInstalls(const fs::path& exeDir, const std::vector<Install>& all, const std::vector<std::string>& autoFound) {
    std::ofstream out(installsFile(exeDir));
    for (const Install& i : all)
        if (std::find(autoFound.begin(), autoFound.end(), i.path) == autoFound.end()) out << i.path << "\n";
}

// Teams = AI/Teams.txt entry count (falling back to unique AI/TeamN or Teams/TeamN folders).
// Components = unique .txt definitions across Components.cfz and loose Components/**/*.txt (falling back to subfolders).
Install describeInstall(const fs::path& root) {
    Install in;
    in.path = ra2::safePathToString(root);
    std::error_code ec;

    // 1. Teams
    AiData tmpAi;
    const fs::path aiTeamsTxt = root / "AI" / "Teams.txt";
    if (fs::exists(aiTeamsTxt, ec) && tmpAi.loadTeamsTxt(ra2::safePathToString(aiTeamsTxt)) && !tmpAi.teams().empty()) {
        in.teams = static_cast<int>(tmpAi.teams().size());
    } else {
        auto countTeamDirs = [&](const fs::path& dir) {
            std::set<int> ids;
            try {
                std::error_code dirEc;
                fs::directory_iterator it(dir, fs::directory_options::skip_permission_denied, dirEc);
                fs::directory_iterator end;
                while (!dirEc && it != end) {
                    try {
                        std::error_code entEc;
                        if (it->is_directory(entEc) && !entEc) {
                            std::string n = ra2::safePathToString(it->path().filename());
                            if (n.size() > 4 && (n.compare(0, 4, "Team") == 0 || n.compare(0, 4, "team") == 0) &&
                                std::all_of(n.begin() + 4, n.end(), [](unsigned char c) { return std::isdigit(c); })) {
                                ids.insert(std::atoi(n.c_str() + 4));
                            }
                        }
                    } catch (...) {
                    }
                    it.increment(dirEc);
                }
            } catch (...) {
            }
            return static_cast<int>(ids.size());
        };
        in.teams = countTeamDirs(root / "AI");
        if (in.teams == 0) in.teams = countTeamDirs(root / "Teams");
    }

    // 2. Components (unique normalized .txt paths across Components.cfz and loose Components/**/*.txt)
    std::set<std::string> compKeys;
    auto addCompKey = [&](std::string k) {
        for (char& c : k) {
            if (c == '/') c = '\\';
            else c = static_cast<char>(std::tolower(static_cast<unsigned char>(c)));
        }
        if (k.size() >= 4 && k.compare(k.size() - 4, 4, ".txt") == 0) compKeys.insert(std::move(k));
    };
    // Scan all top-level *.cfz component archives (skipping ra2.cfz).
    std::vector<fs::path> cfzPaths;
    try {
        std::error_code dirEc;
        fs::directory_iterator it(root, fs::directory_options::skip_permission_denied, dirEc);
        fs::directory_iterator end;
        while (!dirEc && it != end) {
            try {
                std::error_code fe;
                if (it->is_regular_file(fe) && !fe) {
                    std::string ext = ra2::safePathToString(it->path().extension());
                    for (char& c : ext) c = static_cast<char>(std::tolower(static_cast<unsigned char>(c)));
                    if (ext == ".cfz") {
                        std::string fname = ra2::safePathToString(it->path().filename());
                        for (char& c : fname) c = static_cast<char>(std::tolower(static_cast<unsigned char>(c)));
                        if (fname != "ra2.cfz") cfzPaths.push_back(it->path());
                    }
                }
            } catch (...) {
            }
            it.increment(dirEc);
        }
    } catch (...) {
    }
    std::sort(cfzPaths.begin(), cfzPaths.end());
    for (const fs::path& cfzPath : cfzPaths) {
        std::error_code fe;
        const auto sz = fs::file_size(cfzPath, fe);
        if (fe || sz < 16) continue;
        char magic[4] = {};
        std::ifstream mf(cfzPath, std::ios::binary);
        if (!mf.read(magic, 4) || std::memcmp(magic, "CFL3", 4) != 0) continue;
        mf.close();
        try {
            for (const std::string& name : ra2::loadCfzIndexNames(cfzPath)) addCompKey(name);
        } catch (...) {
        }
    }
    const fs::path compDir = root / "Components";
    int fallbackDirCount = 0;
    fs::path stylesDir;
    if (fs::exists(compDir, ec) && !ec) {
        try {
            std::error_code dirEc;
            fs::directory_iterator it(compDir, fs::directory_options::skip_permission_denied, dirEc);
            fs::directory_iterator end;
            while (!dirEc && it != end) {
                try {
                    std::error_code entEc;
                    if (it->is_regular_file(entEc) && !entEc) {
                        addCompKey(ra2::safePathToString(it->path().filename()));
                    } else if (it->is_directory(entEc) && !entEc) {
                        std::string fn = ra2::safePathToString(it->path().filename());
                        std::transform(fn.begin(), fn.end(), fn.begin(), [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
                        if (fn == "styles") stylesDir = it->path();
                        else ++fallbackDirCount;
                    }
                } catch (...) {
                }
                it.increment(dirEc);
            }
        } catch (...) {
        }
    }
    if (!stylesDir.empty()) {
        try {
            std::error_code dirEc;
            fs::directory_iterator it(stylesDir, fs::directory_options::skip_permission_denied, dirEc);
            fs::directory_iterator end;
            while (!dirEc && it != end) {
                try {
                    std::error_code entEc;
                    if (it->is_regular_file(entEc) && !entEc) {
                        addCompKey("styles\\" + ra2::safePathToString(it->path().filename()));
                    }
                } catch (...) {
                }
                it.increment(dirEc);
            }
        } catch (...) {
        }
    }
    in.components = !compKeys.empty() ? static_cast<int>(compKeys.size()) : fallbackDirCount;
    in.metadataReady = true;
    return in;
}

// Every game folder we can see: the ancestors of the exe/cwd (nearest first), their immediate sub-folders (so
// side-by-side copies and mods are found), and any folders remembered from earlier drag-and-drops.
std::vector<Install> findGameInstalls(const fs::path& exeDir, std::vector<std::string>& autoFound) {
    std::error_code ec;
    fs::path cwd;
    try { cwd = fs::current_path(ec); } catch (...) { cwd.clear(); }
    if (ec) cwd.clear();

    std::vector<fs::path> autoPaths;
    std::vector<std::string> saved;
    try { saved = loadSavedInstalls(exeDir); } catch (...) {}

    const std::vector<fs::path> candidates = ra2::scanGameRootCandidates(exeDir, cwd, saved, &autoPaths);
    for (const fs::path& p : autoPaths) {
        std::string s = ra2::safePathToString(p);
        if (!s.empty()) autoFound.push_back(std::move(s));
    }
    std::vector<Install> out;
    out.reserve(candidates.size());
    for (const fs::path& c : candidates) {
        Install in;
        in.path = ra2::safePathToString(c);
        in.metadataReady = false;
        if (!in.path.empty()) out.push_back(std::move(in));
    }
    return out;
}

// Separate start-up window: choose which Robot Arena 2 install (or mod) to load. Returns the chosen path, or "" if closed.
std::string pickInstall(std::vector<Install>& installs, const std::vector<std::string>& autoFound, const fs::path& exeDir) {
    InitWindow(960, 560, "OpenRobotArena2 - Choose a Game Folder");
    if (!IsWindowReady()) {
        reportStartupFatal(
            "OpenRobotArena2 — Graphics Initialization Failed",
            "Failed to create the launcher OpenGL 3.3 window. Update your GPU drivers "
            "(e.g. AMD Software: Adrenalin Edition) or disable graphics overlays.");
        return {};
    }
    SetTargetFPS(60);

    std::vector<fs::path> pendingPaths;
    pendingPaths.reserve(installs.size());
    for (const Install& in : installs) {
        if (!in.metadataReady && !in.path.empty()) pendingPaths.emplace_back(in.path);
    }
    std::atomic<bool> stopScan{false};
    std::mutex metaMtx;
    std::vector<Install> completed;
    std::thread metaWorker;
    if (!pendingPaths.empty()) {
        metaWorker = std::thread([pending = std::move(pendingPaths), &stopScan, &metaMtx, &completed]() {
            for (const fs::path& p : pending) {
                if (stopScan.load(std::memory_order_relaxed)) break;
                Install desc;
                desc.path = ra2::safePathToString(p);
                try {
                    desc = describeInstall(p);
                    if (desc.path.empty()) desc.path = ra2::safePathToString(p);
                    desc.metadataReady = true;
                } catch (...) {
                    desc.metadataReady = true;
                }
                std::lock_guard<std::mutex> lock(metaMtx);
                completed.push_back(std::move(desc));
            }
        });
    }

    int sel = 0;
    float scroll = 0;
    std::string chosen;
    const int rowH = 72, top = 90, bottom = 60;
    while (!WindowShouldClose()) {
        {
            std::vector<Install> ready;
            {
                std::lock_guard<std::mutex> lock(metaMtx);
                if (!completed.empty()) ready.swap(completed);
            }
            for (const Install& desc : ready) {
                for (Install& in : installs) {
                    if (in.path == desc.path) {
                        in.teams = desc.teams;
                        in.components = desc.components;
                        in.metadataReady = true;
                        break;
                    }
                }
            }
        }
        if (IsFileDropped()) {
            FilePathList f = LoadDroppedFiles();
            for (unsigned i = 0; i < f.count; ++i) {
                try {
                    fs::path p = f.paths[i];
                    std::error_code ec;
                    if (!fs::is_directory(p, ec)) p = p.parent_path();
                    if (ra2::looksLikeGameRoot(p)) {
                        fs::path canon = fs::weakly_canonical(p, ec);
                        std::string s = ra2::safePathToString((ec || canon.empty()) ? p : canon);
                        if (!s.empty()) {
                            auto it = std::find_if(installs.begin(), installs.end(), [&](const Install& x) { return x.path == s; });
                            if (it == installs.end()) {
                                installs.push_back(describeInstall((ec || canon.empty()) ? p : canon));
                                sel = static_cast<int>(installs.size()) - 1;
                            } else {
                                sel = static_cast<int>(it - installs.begin());
                            }
                            saveInstalls(exeDir, installs, autoFound);
                        }
                    }
                } catch (...) {
                }
            }
            UnloadDroppedFiles(f);
        }
        const int viewH = GetScreenHeight() - top - bottom;
        const float maxScroll = std::max(0.f, static_cast<float>(installs.size()) * rowH - viewH);
        scroll = std::clamp(scroll - GetMouseWheelMove() * 40.f, 0.f, maxScroll);
        const Vector2 m = GetMousePosition();
        bool launch = IsKeyPressed(KEY_ENTER);
        if (!installs.empty()) {
            if (IsKeyPressed(KEY_DOWN)) sel = std::min(sel + 1, static_cast<int>(installs.size()) - 1);
            if (IsKeyPressed(KEY_UP)) sel = std::max(sel - 1, 0);
            sel = std::clamp(sel, 0, static_cast<int>(installs.size()) - 1);
        } else {
            sel = 0;
        }
        if (!installs.empty() && IsMouseButtonPressed(MOUSE_BUTTON_LEFT) && m.y >= top && m.y < top + viewH) {
            int idx = static_cast<int>((m.y - top + scroll) / rowH);
            if (idx >= 0 && idx < static_cast<int>(installs.size())) {
                static double lastClick = 0; static int lastIdx = -1;
                if (idx == lastIdx && GetTime() - lastClick < 0.4) launch = true;
                lastClick = GetTime(); lastIdx = idx; sel = idx;
            }
        }
        const Rectangle btn{static_cast<float>(GetScreenWidth()) - 200.f, static_cast<float>(GetScreenHeight()) - 50.f, 180.f, 38.f};
        if (IsMouseButtonPressed(MOUSE_BUTTON_LEFT) && CheckCollisionPointRec(m, btn)) launch = true;
        if (launch && !installs.empty() && sel >= 0 && sel < static_cast<int>(installs.size())) { chosen = installs[sel].path; break; }
        BeginDrawing();
        ClearBackground(Color{20, 22, 28, 255});
        if (installs.empty()) {
            DrawText("No Robot Arena 2 folder found", 24, 18, 26, WHITE);
            DrawText("Drag your Robot Arena 2 folder onto this window to add it, then click Load.", 24, 54, 16, LIGHTGRAY);
        } else {
            DrawText("Multiple Robot Arena 2 folders found", 24, 18, 26, WHITE);
            DrawText("Pick one to load. Drag another game folder onto this window to add it.", 24, 54, 16, LIGHTGRAY);
        }
        BeginScissorMode(0, top, GetScreenWidth(), viewH);
        if (installs.empty()) {
            DrawText("Waiting for a Robot Arena 2 folder (containing Components, AI, and Arenas)...", 30, top + 30, 18, GRAY);
        }
        for (int i = 0; i < static_cast<int>(installs.size()); ++i) {
            const float y = top + i * rowH - scroll;
            const Rectangle r{16, y + 4, static_cast<float>(GetScreenWidth()) - 32.f, rowH - 8.f};
            const bool hot = CheckCollisionPointRec(m, r);
            DrawRectangleRec(r, i == sel ? Color{40, 70, 120, 255} : (hot ? Color{36, 40, 52, 255} : Color{28, 31, 40, 255}));
            const fs::path p = installs[i].path;
            std::string name = ra2::safePathToString(p.filename());
            if (name.empty()) name = installs[i].path;
            DrawText(name.c_str(), 30, static_cast<int>(y) + 10, 22, WHITE);
            if (installs[i].metadataReady) {
                DrawText(TextFormat("%d teams   %d components", installs[i].teams, installs[i].components), 30, static_cast<int>(y) + 40, 16, Color{140, 200, 255, 255});
            } else {
                DrawText("Scanning...", 30, static_cast<int>(y) + 40, 16, Color{130, 150, 180, 255});
            }
            const int w = MeasureText(installs[i].path.c_str(), 14);
            DrawText(installs[i].path.c_str(), std::max(300, GetScreenWidth() - 36 - w), static_cast<int>(y) + 42, 14, GRAY);
        }
        EndScissorMode();
        DrawRectangleRec(btn, installs.empty() ? Color{60, 65, 76, 255} : Color{50, 120, 200, 255});
        DrawText("Load (Enter)", static_cast<int>(btn.x) + 36, static_cast<int>(btn.y) + 10, 18, installs.empty() ? GRAY : WHITE);
        DrawText("Up/Down or click to select, double-click to load", 24, GetScreenHeight() - 40, 16, GRAY);
        EndDrawing();
    }
    stopScan.store(true, std::memory_order_relaxed);
    CloseWindow();
    if (metaWorker.joinable()) metaWorker.join();
    return chosen;
}

std::string findDataDir(const fs::path& exeDir) {
    std::error_code ec;
    fs::path d = exeDir;
    for (int up = 0; up < 6 && !d.empty(); ++up) {
        for (const char* name : {"OpenRobotArena2_data", "ra2_simtest_data"})
            if (fs::exists(d / name / "teams.tsv", ec)) return (d / name).string();
        fs::path p = d.parent_path();
        if (p == d) break;
        d = p;
    }
    return {};
}

// Shown when the game folder can't be found, instead of exiting silently.
void showFatal(const std::string& line1, const std::string& line2) {
    InitWindow(900, 220, "OpenRobotArena2");
    if (!IsWindowReady()) {
        showFatalMessageBox("OpenRobotArena2", (line1 + "\n\n" + line2).c_str());
        return;
    }
    SetTargetFPS(30);
    while (!WindowShouldClose()) {
        BeginDrawing();
        ClearBackground(Color{20, 22, 28, 255});
        DrawText(line1.c_str(), 24, 40, 22, WHITE);
        DrawText(line2.c_str(), 24, 90, 18, LIGHTGRAY);
        DrawText("Close this window to exit.", 24, 170, 16, GRAY);
        EndDrawing();
    }
    CloseWindow();
}

