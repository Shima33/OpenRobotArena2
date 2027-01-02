#include "game/input_router.hpp"

#include <algorithm>
#include <cctype>
#include <cmath>
#include <set>

#include "game/wiring_editor.hpp"

namespace ra2::input {

namespace {

std::string toLowerAscii(const std::string& s) {
    std::string out;
    out.reserve(s.size());
    for (unsigned char ch : s) {
        out.push_back(static_cast<char>(std::tolower(ch)));
    }
    return out;
}

bool containsAny(const std::string& hay, std::initializer_list<const char*> needles) {
    for (const char* n : needles) {
        if (hay.find(n) != std::string::npos) return true;
    }
    return false;
}

// DirectInput scancode helpers (matching formats/bot.hpp & simtest/main.cpp key mappings).
bool isFwdKey(int sc) {
    return sc == 17 || sc == 200 || sc == 23 || sc == 72;  // W, Up, I, Num8
}
bool isBackKey(int sc) {
    return sc == 31 || sc == 208 || sc == 37 || sc == 80;  // S, Down, K, Num2
}
bool isLeftKey(int sc) {
    return sc == 30 || sc == 203 || sc == 36 || sc == 75;  // A, Left, J, Num4
}
bool isRightKey(int sc) {
    return sc == 32 || sc == 205 || sc == 38 || sc == 77;  // D, Right, L, Num6
}

float normalizeTriggerAxis(float rawAxis, bool digitalFallbackDown, bool& seenNegative) {
    if (rawAxis < -0.25f) {
        seenNegative = true;
    }
    if (seenNegative) {
        return std::clamp((rawAxis + 1.f) * 0.5f, 0.f, 1.f);
    }
    if (rawAxis > 0.15f) {
        return std::clamp(rawAxis, 0.f, 1.f);
    }
    return digitalFallbackDown ? 1.f : 0.f;
}

bool isDriveComponentType(const std::string& t) {
    const std::string lt = toLowerAscii(t);
    return lt == "spinmotor" || lt == "steering" || lt == "hovercraft" || lt == "wheel";
}

struct CtrlLinkInfo {
    bool hasFwdBack = false;
    bool hasLeftRight = false;
    bool hasDriveComp = false;
    bool hasWeaponComp = false;
    int linkCount = 0;
};

CtrlLinkInfo inspectLinksForControl(const ra2::Bot& bot, const ra2::BotControl& c) {
    CtrlLinkInfo info;
    const int id = c.kind[0];
    const int ax = c.kind[1] & 0xF;
    for (const ra2::BotLink& lk : bot.links) {
        if (lk.control != id || (lk.axis & 0xF) != ax) continue;
        ++info.linkCount;
        const std::string lf = toLowerAscii(lk.function);
        if (containsAny(lf, {"forward", "backward"})) info.hasFwdBack = true;
        if (containsAny(lf, {"left", "right", "steerleft", "steerright"})) info.hasLeftRight = true;
        if (lk.component >= 0 && lk.component < static_cast<int>(bot.components.size())) {
            const std::string& ct = bot.components[lk.component].type;
            if (isDriveComponentType(ct)) {
                info.hasDriveComp = true;
            } else if (ra2::wiring::isWireableComponentType(ct)) {
                info.hasWeaponComp = true;
            }
        }
    }
    return info;
}

bool isExactForwardPair(const std::vector<int>& keys) {
    if (keys.size() < 2) return false;
    return (isFwdKey(keys[0]) && isBackKey(keys[1])) || (isBackKey(keys[0]) && isFwdKey(keys[1]));
}

bool isExactTurnPair(const std::vector<int>& keys) {
    if (keys.size() < 2) return false;
    return (isLeftKey(keys[0]) && isRightKey(keys[1])) || (isRightKey(keys[0]) && isLeftKey(keys[1]));
}

// Physical slots occupied by a binding (pair bindings reserve both individual endpoints).
void markKindUsed(GamepadBindingKind k, std::set<GamepadBindingKind>& used) {
    used.insert(k);
    if (k == GamepadBindingKind::TriggerPair) {
        used.insert(GamepadBindingKind::LeftTrigger);
        used.insert(GamepadBindingKind::RightTrigger);
    } else if (k == GamepadBindingKind::BumperPair) {
        used.insert(GamepadBindingKind::BtnLB);
        used.insert(GamepadBindingKind::BtnRB);
    } else if (k == GamepadBindingKind::LeftTrigger || k == GamepadBindingKind::RightTrigger) {
        used.insert(GamepadBindingKind::TriggerPair);
    } else if (k == GamepadBindingKind::BtnLB || k == GamepadBindingKind::BtnRB) {
        used.insert(GamepadBindingKind::BumperPair);
    }
}

GamepadBindingKind pickFirstFree(const std::vector<GamepadBindingKind>& pool,
                                 const std::set<GamepadBindingKind>& used) {
    for (GamepadBindingKind k : pool) {
        if (used.find(k) == used.end()) return k;
    }
    return GamepadBindingKind::None;
}

float evalRawKind(GamepadBindingKind kind, const GamepadSnapshot& cur, float sign) {
    switch (kind) {
        case GamepadBindingKind::LeftStickY:   return applyStickDeadzone(cur.leftY) * sign;
        case GamepadBindingKind::LeftStickX:   return applyStickDeadzone(cur.leftX) * sign;
        case GamepadBindingKind::RightStickY:  return applyStickDeadzone(cur.rightY) * sign;
        case GamepadBindingKind::RightStickX:  return applyStickDeadzone(cur.rightX) * sign;
        case GamepadBindingKind::RightTrigger: return applyTriggerDeadzone(cur.rightTrigger);
        case GamepadBindingKind::LeftTrigger:  return applyTriggerDeadzone(cur.leftTrigger);
        case GamepadBindingKind::BtnA:         return cur.btnA ? 1.f : 0.f;
        case GamepadBindingKind::BtnB:         return cur.btnB ? 1.f : 0.f;
        case GamepadBindingKind::BtnX:         return cur.btnX ? 1.f : 0.f;
        case GamepadBindingKind::BtnY:         return cur.btnY ? 1.f : 0.f;
        case GamepadBindingKind::BtnLB:        return cur.btnLB ? 1.f : 0.f;
        case GamepadBindingKind::BtnRB:        return cur.btnRB ? 1.f : 0.f;
        case GamepadBindingKind::BtnL3:        return cur.btnL3 ? 1.f : 0.f;
        case GamepadBindingKind::BtnR3:        return cur.btnR3 ? 1.f : 0.f;
        case GamepadBindingKind::TriggerPair:
            return (applyTriggerDeadzone(cur.rightTrigger) - applyTriggerDeadzone(cur.leftTrigger)) * sign;
        case GamepadBindingKind::BumperPair:
            return ((cur.btnRB ? 1.f : 0.f) - (cur.btnLB ? 1.f : 0.f)) * sign;
        case GamepadBindingKind::DpadY:
            return ((cur.dpadDown ? 1.f : 0.f) - (cur.dpadUp ? 1.f : 0.f)) * sign;
        case GamepadBindingKind::DpadX:
            return ((cur.dpadRight ? 1.f : 0.f) - (cur.dpadLeft ? 1.f : 0.f)) * sign;
        default:
            return 0.f;
    }
}

}  // namespace

const char* inputSourceShortLabel(InputSource s) {
    switch (s) {
        case InputSource::AI:       return "AI";
        case InputSource::Keyboard: return "KB";
        case InputSource::Gamepad1: return "GP1";
        case InputSource::Gamepad2: return "GP2";
        case InputSource::Gamepad3: return "GP3";
        case InputSource::Gamepad4: return "GP4";
        default:                    return "AI";
    }
}

const char* inputSourceLabel(InputSource s) {
    switch (s) {
        case InputSource::AI:       return "AI";
        case InputSource::Keyboard: return "Keyboard";
        case InputSource::Gamepad1: return "Gamepad 1";
        case InputSource::Gamepad2: return "Gamepad 2";
        case InputSource::Gamepad3: return "Gamepad 3";
        case InputSource::Gamepad4: return "Gamepad 4";
        default:                    return "AI";
    }
}

InputSource cycleInputSource(InputSource cur, int direction,
                             const std::array<bool, 4>& connectedGamepads,
                             bool includeDisconnectedGamepads) {
    std::vector<InputSource> avail;
    avail.reserve(6);
    avail.push_back(InputSource::AI);
    avail.push_back(InputSource::Keyboard);
    for (int g = 0; g < 4; ++g) {
        if (includeDisconnectedGamepads || connectedGamepads[g]) {
            avail.push_back(gamepadSourceFromIndex(g));
        }
    }
    const int n = static_cast<int>(avail.size());
    int pos = -1;
    for (int i = 0; i < n; ++i) {
        if (avail[i] == cur) {
            pos = i;
            break;
        }
    }
    const int step = (direction < 0) ? -1 : 1;
    if (pos < 0) {
        return (step > 0) ? InputSource::AI : avail.back();
    }
    int next = (pos + step) % n;
    if (next < 0) next += n;
    return avail[next];
}

float TriggerCalibration::normalizeLeft(float rawAxis, bool digitalFallbackDown) {
    return normalizeTriggerAxis(rawAxis, digitalFallbackDown, seenNegativeL);
}

float TriggerCalibration::normalizeRight(float rawAxis, bool digitalFallbackDown) {
    return normalizeTriggerAxis(rawAxis, digitalFallbackDown, seenNegativeR);
}

float applyStickDeadzone(float raw, float deadzone) {
    const float mag = std::fabs(raw);
    if (mag <= deadzone) return 0.f;
    const float denom = std::max(1e-4f, 1.f - deadzone);
    const float u = std::clamp((mag - deadzone) / denom, 0.f, 1.f);
    const float curved = 0.7f * u + 0.3f * u * u * u;
    return (raw < 0.f) ? -curved : curved;
}

float applyTriggerDeadzone(float norm, float deadzone) {
    if (norm <= deadzone) return 0.f;
    const float denom = std::max(1e-4f, 1.f - deadzone);
    return std::clamp((norm - deadzone) / denom, 0.f, 1.f);
}

const char* gamepadBindingLabel(GamepadBindingKind kind) {
    switch (kind) {
        case GamepadBindingKind::LeftStickY:   return "LS Up/Dn";
        case GamepadBindingKind::LeftStickX:   return "LS L/R";
        case GamepadBindingKind::RightStickY:  return "RS Up/Dn";
        case GamepadBindingKind::RightStickX:  return "RS L/R";
        case GamepadBindingKind::RightTrigger: return "RT";
        case GamepadBindingKind::LeftTrigger:  return "LT";
        case GamepadBindingKind::BtnA:         return "A";
        case GamepadBindingKind::BtnB:         return "B";
        case GamepadBindingKind::BtnX:         return "X";
        case GamepadBindingKind::BtnY:         return "Y";
        case GamepadBindingKind::BtnLB:        return "LB";
        case GamepadBindingKind::BtnRB:        return "RB";
        case GamepadBindingKind::BtnL3:        return "L3";
        case GamepadBindingKind::BtnR3:        return "R3";
        case GamepadBindingKind::TriggerPair:  return "LT / RT";
        case GamepadBindingKind::BumperPair:   return "LB / RB";
        case GamepadBindingKind::DpadY:        return "D-Pad U/D";
        case GamepadBindingKind::DpadX:        return "D-Pad L/R";
        default:                               return "-";
    }
}

const GamepadControlBinding* GamepadBotMap::findByControlIndex(int idx) const {
    for (const auto& b : bindings) {
        if (b.controlIndex == idx) return &b;
    }
    return nullptr;
}

bool GamepadBotMap::hasBindingKind(GamepadBindingKind kind) const {
    for (const auto& b : bindings) {
        if (b.kind == kind) return true;
    }
    return false;
}

GamepadBotMap buildGamepadBotMap(const ra2::Bot& bot) {
    GamepadBotMap map;
    const int nCtrls = static_cast<int>(bot.controls.size());
    if (nCtrls <= 0) return map;

    std::vector<CtrlLinkInfo> linkInfos(nCtrls);
    std::vector<bool> bound(nCtrls, false);
    std::set<GamepadBindingKind> used;

    auto validCtrl = [&](int i) -> bool {
        const int id = bot.controls[i].kind[0];
        return id >= 0 && id <= 64;
    };

    auto sigIdxOf = [&](int i) -> int {
        const auto& c = bot.controls[i];
        return (c.kind[0] << 4) | (c.kind[1] & 0xF);
    };

    auto bindCtrl = [&](int i, GamepadBindingKind kind, float sign) {
        if (i < 0 || i >= nCtrls || bound[i] || kind == GamepadBindingKind::None) return;
        bound[i] = true;
        markKindUsed(kind, used);
        GamepadControlBinding b;
        b.controlIndex = i;
        b.sigIdx = sigIdxOf(i);
        b.ctrlType = bot.controls[i].kind[2];
        b.kind = kind;
        b.sign = sign;
        b.controlName = bot.controls[i].name;
        b.label = gamepadBindingLabel(kind);
        map.bindings.push_back(std::move(b));
    };

    for (int i = 0; i < nCtrls; ++i) {
        if (!validCtrl(i)) {
            bound[i] = true;
            continue;
        }
        linkInfos[i] = inspectLinksForControl(bot, bot.controls[i]);
    }

    // Step 1: Arcade drive detection (Forward + LeftRight/Turn/Steer).
    int fwdIdx = -1;
    int fwdScore = 0;
    int turnIdx = -1;
    int turnScore = 0;

    for (int i = 0; i < nCtrls; ++i) {
        if (bound[i]) continue;
        const auto& c = bot.controls[i];
        if (c.kind[2] != ra2::wiring::kCtrlAnalog) continue;
        const std::string ln = toLowerAscii(c.name);
        const CtrlLinkInfo& li = linkInfos[i];

        const bool singleSideLeft = containsAny(ln, {"left"}) && !containsAny(ln, {"right"});
        const bool singleSideRight = containsAny(ln, {"right"}) && !containsAny(ln, {"left"});
        const bool isSingleSideDrive = singleSideLeft || singleSideRight;

        int fs = 0;
        if (!isSingleSideDrive) {
            if (ln == "forward" || ln == "fwd" || ln == "drive" || ln == "throttle") fs = 100;
            else if (containsAny(ln, {"forward", "fwd", "throttle", "move", "gas"})) fs = 75;
            else if (li.hasFwdBack) fs = 65;
            else if (isExactForwardPair(c.keys) && !containsAny(ln, {"weapon", "arm", "lift", "flip", "hammer", "saw"})) fs = 40;
            if (li.hasDriveComp && fs > 0) fs += 15;
            if (fs > fwdScore) {
                fwdScore = fs;
                fwdIdx = i;
            }
        }

        int ts = 0;
        const bool looksLikeWeaponSpinner = containsAny(ln, {"weapon", "blade", "drum", "bar", "disc", "saw"}) ||
                                            (ln == "spin" && !li.hasDriveComp);
        if (!isSingleSideDrive) {
            if (ln == "leftright" || ln == "turn" || ln == "steer" || ln == "steering") ts = 100;
            else if (containsAny(ln, {"leftright", "turn", "steer", "rotate"})) ts = 75;
            else if (ln == "spin" && li.hasDriveComp && !looksLikeWeaponSpinner) ts = 70;
            else if (li.hasLeftRight && !looksLikeWeaponSpinner) ts = 65;
            else if (isExactTurnPair(c.keys) && !looksLikeWeaponSpinner && !containsAny(ln, {"weapon", "arm", "turret", "claw"})) ts = 40;
            if (li.hasDriveComp && ts > 0) ts += 15;
            if (ts > turnScore) {
                turnScore = ts;
                turnIdx = i;
            }
        }
    }

    if (fwdIdx >= 0 && fwdIdx == turnIdx) {
        if (fwdScore >= turnScore) turnIdx = -1;
        else fwdIdx = -1;
    }

    if (fwdIdx >= 0) {
        const auto& keys = bot.controls[fwdIdx].keys;
        // GLFW/raylib leftY: -1 is Up, +1 is Down. keySignals: +1 is keys[0], -1 is keys[1].
        float sign = -1.f;
        if (keys.size() >= 2 && isBackKey(keys[0]) && isFwdKey(keys[1])) {
            sign = 1.f;
        }
        bindCtrl(fwdIdx, GamepadBindingKind::LeftStickY, sign);
    }

    if (turnIdx >= 0) {
        const auto& keys = bot.controls[turnIdx].keys;
        // GLFW/raylib leftX: -1 is Left, +1 is Right. Stock RA2/AutoWire binds A(Left)=keys[0], D(Right)=keys[1].
        float sign = -1.f;
        if (keys.size() >= 2 && isRightKey(keys[0]) && isLeftKey(keys[1])) {
            sign = 1.f;
        }
        bindCtrl(turnIdx, GamepadBindingKind::LeftStickX, sign);
    }

    // Step 2: Tank drive fallback if no arcade pair was found.
    if (fwdIdx < 0 && turnIdx < 0) {
        int leftTrack = -1;
        int rightTrack = -1;
        for (int i = 0; i < nCtrls; ++i) {
            if (bound[i]) continue;
            const auto& c = bot.controls[i];
            if (c.kind[2] != ra2::wiring::kCtrlAnalog) continue;
            const std::string ln = toLowerAscii(c.name);
            const bool namedLeft = containsAny(ln, {"left", "l drive", "l_drive", "l-drive", "l wheel", "l track"});
            const bool namedRight = containsAny(ln, {"right", "r drive", "r_drive", "r-drive", "r wheel", "r track"});
            if (namedLeft && !namedRight && leftTrack < 0) leftTrack = i;
            else if (namedRight && !namedLeft && rightTrack < 0) rightTrack = i;
        }
        if (leftTrack < 0 || rightTrack < 0) {
            // Secondary heuristic: pair of W/S (or Q/A) and Up/Down (or E/D) analog drive controls.
            int a = -1, b = -1;
            for (int i = 0; i < nCtrls; ++i) {
                if (bound[i]) continue;
                const auto& c = bot.controls[i];
                if (c.kind[2] != ra2::wiring::kCtrlAnalog || c.keys.size() < 2) continue;
                if (a < 0 && (isFwdKey(c.keys[0]) || isBackKey(c.keys[0]))) {
                    a = i;
                } else if (a >= 0 && b < 0 && (isFwdKey(c.keys[0]) || isBackKey(c.keys[0]))) {
                    b = i;
                }
            }
            if (a >= 0 && b >= 0) {
                leftTrack = a;
                rightTrack = b;
            }
        }
        if (leftTrack >= 0 && rightTrack >= 0) {
            auto trackSign = [&](int idx) -> float {
                const auto& keys = bot.controls[idx].keys;
                if (keys.size() >= 2 && isBackKey(keys[0]) && isFwdKey(keys[1])) return 1.f;
                return -1.f;
            };
            bindCtrl(leftTrack, GamepadBindingKind::LeftStickY, trackSign(leftTrack));
            bindCtrl(rightTrack, GamepadBindingKind::RightStickY, trackSign(rightTrack));
            map.isTankDrive = true;
        }
    }

    static const std::vector<GamepadBindingKind> kButtonPool = {
        GamepadBindingKind::RightTrigger,
        GamepadBindingKind::BtnA,
        GamepadBindingKind::BtnRB,
        GamepadBindingKind::BtnB,
        GamepadBindingKind::LeftTrigger,
        GamepadBindingKind::BtnLB,
        GamepadBindingKind::BtnX,
        GamepadBindingKind::BtnY,
        GamepadBindingKind::BtnR3,
        GamepadBindingKind::BtnL3,
    };
    static const std::vector<GamepadBindingKind> kSwitchPool = {
        GamepadBindingKind::BtnX,
        GamepadBindingKind::BtnY,
        GamepadBindingKind::BtnLB,
        GamepadBindingKind::BtnRB,
        GamepadBindingKind::BtnB,
        GamepadBindingKind::BtnA,
        GamepadBindingKind::BtnL3,
        GamepadBindingKind::BtnR3,
        GamepadBindingKind::RightTrigger,
        GamepadBindingKind::LeftTrigger,
    };
    static const std::vector<GamepadBindingKind> kAnalogPool = {
        GamepadBindingKind::RightStickY,
        GamepadBindingKind::RightStickX,
        GamepadBindingKind::TriggerPair,
        GamepadBindingKind::BumperPair,
        GamepadBindingKind::DpadY,
        GamepadBindingKind::DpadX,
        GamepadBindingKind::LeftStickY,
        GamepadBindingKind::LeftStickX,
    };

    // Step 3: Priority binding — Buttons first (primary weapon fire -> RT), then Switches (spinner -> X), then remaining Analogs.
    for (int i = 0; i < nCtrls; ++i) {
        if (bound[i] || bot.controls[i].kind[2] != ra2::wiring::kCtrlButton) continue;
        bindCtrl(i, pickFirstFree(kButtonPool, used), 1.f);
    }
    for (int i = 0; i < nCtrls; ++i) {
        if (bound[i] || bot.controls[i].kind[2] != ra2::wiring::kCtrlSwitch) continue;
        bindCtrl(i, pickFirstFree(kSwitchPool, used), 1.f);
    }
    for (int i = 0; i < nCtrls; ++i) {
        if (bound[i]) continue;
        const auto& c = bot.controls[i];
        if (c.keys.size() >= 2) {
            GamepadBindingKind k = pickFirstFree(kAnalogPool, used);
            if (k == GamepadBindingKind::None) k = pickFirstFree(kButtonPool, used);
            float sign = 1.f;
            if (k == GamepadBindingKind::RightStickY || k == GamepadBindingKind::LeftStickY || k == GamepadBindingKind::DpadY) {
                sign = -1.f;
                if (c.keys.size() >= 2 && isBackKey(c.keys[0]) && isFwdKey(c.keys[1])) sign = 1.f;
            }
            bindCtrl(i, k, sign);
        } else {
            GamepadBindingKind k = pickFirstFree(kButtonPool, used);
            if (k == GamepadBindingKind::None) k = pickFirstFree(kAnalogPool, used);
            bindCtrl(i, k, 1.f);
        }
    }

    std::sort(map.bindings.begin(), map.bindings.end(),
              [](const GamepadControlBinding& a, const GamepadControlBinding& b) {
                  return a.controlIndex < b.controlIndex;
              });
    return map;
}

bool isBindingPressed(GamepadBindingKind kind, const GamepadSnapshot& snap) {
    switch (kind) {
        case GamepadBindingKind::BtnA:         return snap.btnA;
        case GamepadBindingKind::BtnB:         return snap.btnB;
        case GamepadBindingKind::BtnX:         return snap.btnX;
        case GamepadBindingKind::BtnY:         return snap.btnY;
        case GamepadBindingKind::BtnLB:        return snap.btnLB;
        case GamepadBindingKind::BtnRB:        return snap.btnRB;
        case GamepadBindingKind::BtnL3:        return snap.btnL3;
        case GamepadBindingKind::BtnR3:        return snap.btnR3;
        case GamepadBindingKind::RightTrigger: return snap.rightTrigger > 0.5f;
        case GamepadBindingKind::LeftTrigger:  return snap.leftTrigger > 0.5f;
        case GamepadBindingKind::LeftStickY:   return std::fabs(snap.leftY) > 0.5f;
        case GamepadBindingKind::LeftStickX:   return std::fabs(snap.leftX) > 0.5f;
        case GamepadBindingKind::RightStickY:  return std::fabs(snap.rightY) > 0.5f;
        case GamepadBindingKind::RightStickX:  return std::fabs(snap.rightX) > 0.5f;
        case GamepadBindingKind::TriggerPair:  return snap.rightTrigger > 0.5f || snap.leftTrigger > 0.5f;
        case GamepadBindingKind::BumperPair:   return snap.btnRB || snap.btnLB;
        case GamepadBindingKind::DpadY:        return snap.dpadUp || snap.dpadDown;
        case GamepadBindingKind::DpadX:        return snap.dpadLeft || snap.dpadRight;
        default:                               return false;
    }
}

void pollGamepadSwitchEdges(const GamepadBotMap& map,
                            const GamepadSnapshot& cur,
                            const GamepadSnapshot& prev,
                            std::map<int, bool>& switchStates) {
    if (!cur.connected) return;
    for (const auto& b : map.bindings) {
        if (b.ctrlType != ra2::wiring::kCtrlSwitch || b.sigIdx < 0) continue;
        if (isBindingPressed(b.kind, cur) && !isBindingPressed(b.kind, prev)) {
            switchStates[b.sigIdx] = !switchStates[b.sigIdx];
        }
    }
}

void evalGamepadSignals(const GamepadBotMap& map,
                        const GamepadSnapshot& cur,
                        const std::map<int, bool>& switchStates,
                        std::vector<float>& outSig,
                        bool blendAdd) {
    if (!blendAdd) {
        std::fill(outSig.begin(), outSig.end(), 0.f);
    }
    if (!cur.connected) return;

    const bool dpadYBound = map.hasBindingKind(GamepadBindingKind::DpadY);
    const bool dpadXBound = map.hasBindingKind(GamepadBindingKind::DpadX);

    for (const auto& b : map.bindings) {
        if (b.sigIdx < 0) continue;
        if (static_cast<int>(outSig.size()) <= b.sigIdx) {
            outSig.resize(static_cast<size_t>(b.sigIdx) + 1, 0.f);
        }
        if (b.ctrlType == ra2::wiring::kCtrlSwitch) {
            auto it = switchStates.find(b.sigIdx);
            const float sv = (it != switchStates.end() && it->second) ? 1.f : 0.f;
            if (blendAdd) {
                outSig[b.sigIdx] = std::max(outSig[b.sigIdx], sv);
            } else {
                outSig[b.sigIdx] = sv;
            }
            continue;
        }
        float v = evalRawKind(b.kind, cur, b.sign);
        // Allow D-Pad to mirror left-stick arcade drive when not bound to another control.
        if (b.kind == GamepadBindingKind::LeftStickY && !dpadYBound) {
            const float dv = ((cur.dpadDown ? 1.f : 0.f) - (cur.dpadUp ? 1.f : 0.f)) * b.sign;
            if (std::fabs(dv) > std::fabs(v)) v = dv;
        } else if (b.kind == GamepadBindingKind::LeftStickX && !dpadXBound) {
            const float dv = ((cur.dpadRight ? 1.f : 0.f) - (cur.dpadLeft ? 1.f : 0.f)) * b.sign;
            if (std::fabs(dv) > std::fabs(v)) v = dv;
        }
        if (blendAdd) {
            outSig[b.sigIdx] = std::clamp(outSig[b.sigIdx] + v, -1.f, 1.f);
        } else {
            outSig[b.sigIdx] = std::clamp(v, -1.f, 1.f);
        }
    }
}

}  // namespace ra2::input
