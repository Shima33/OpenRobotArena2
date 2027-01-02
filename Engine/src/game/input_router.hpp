#pragma once

#include <array>
#include <cstdint>
#include <map>
#include <string>
#include <vector>

#include "formats/bot.hpp"

namespace ra2::input {

enum class InputSource : std::uint8_t {
    AI = 0,
    Keyboard,
    Gamepad1,
    Gamepad2,
    Gamepad3,
    Gamepad4,
};

constexpr bool isHumanSource(InputSource s) {
    return s != InputSource::AI;
}

constexpr bool isGamepadSource(InputSource s) {
    return s == InputSource::Gamepad1 || s == InputSource::Gamepad2 ||
           s == InputSource::Gamepad3 || s == InputSource::Gamepad4;
}

constexpr int gamepadIndex(InputSource s) {
    switch (s) {
        case InputSource::Gamepad1: return 0;
        case InputSource::Gamepad2: return 1;
        case InputSource::Gamepad3: return 2;
        case InputSource::Gamepad4: return 3;
        default: return -1;
    }
}

constexpr InputSource gamepadSourceFromIndex(int idx) {
    switch (idx) {
        case 0: return InputSource::Gamepad1;
        case 1: return InputSource::Gamepad2;
        case 2: return InputSource::Gamepad3;
        case 3: return InputSource::Gamepad4;
        default: return InputSource::AI;
    }
}

const char* inputSourceShortLabel(InputSource s);
const char* inputSourceLabel(InputSource s);

// Cycles through {AI, Keyboard, [connected Gamepad1..4]}.
// If includeDisconnectedGamepads is true, all four gamepad slots are included regardless of connection state.
// If cur is a disconnected gamepad (and includeDisconnectedGamepads is false), steps cleanly into the valid list.
InputSource cycleInputSource(InputSource cur, int direction,
                             const std::array<bool, 4>& connectedGamepads,
                             bool includeDisconnectedGamepads = false);

// Raylib-agnostic gamepad state snapshot.
struct GamepadSnapshot {
    bool connected = false;
    float leftX = 0.f;        // -1 left .. +1 right
    float leftY = 0.f;        // -1 up   .. +1 down (standard GLFW/raylib/XInput screen-Y convention)
    float rightX = 0.f;       // -1 left .. +1 right
    float rightY = 0.f;       // -1 up   .. +1 down
    float leftTrigger = 0.f;  // normalized [0, 1]
    float rightTrigger = 0.f; // normalized [0, 1]
    bool btnA = false;        // Face Down (Xbox A / PS Cross)
    bool btnB = false;        // Face Right (Xbox B / PS Circle)
    bool btnX = false;        // Face Left (Xbox X / PS Square)
    bool btnY = false;        // Face Up (Xbox Y / PS Triangle)
    bool btnLB = false;       // Left Bumper (L1)
    bool btnRB = false;       // Right Bumper (R1)
    bool btnL3 = false;       // Left Stick click
    bool btnR3 = false;       // Right Stick click
    bool dpadUp = false;
    bool dpadDown = false;
    bool dpadLeft = false;
    bool dpadRight = false;
    bool btnBack = false;     // Select / Back / View
    bool btnStart = false;    // Start / Menu
};

// Protects against Windows/GLFW reporting untouched [-1, +1] analog triggers as 0.0f initially.
struct TriggerCalibration {
    bool seenNegativeL = false;
    bool seenNegativeR = false;
    float normalizeLeft(float rawAxis, bool digitalFallbackDown);
    float normalizeRight(float rawAxis, bool digitalFallbackDown);
};

// Rescaled radial deadzone with smooth linear+cubic response curve.
float applyStickDeadzone(float raw, float deadzone = 0.16f);
float applyTriggerDeadzone(float norm, float deadzone = 0.08f);

enum class GamepadBindingKind : std::uint8_t {
    None = 0,
    LeftStickY,
    LeftStickX,
    RightStickY,
    RightStickX,
    RightTrigger,
    LeftTrigger,
    BtnA,
    BtnB,
    BtnX,
    BtnY,
    BtnLB,
    BtnRB,
    BtnL3,
    BtnR3,
    TriggerPair,
    BumperPair,
    DpadY,
    DpadX,
};

const char* gamepadBindingLabel(GamepadBindingKind kind);

struct GamepadControlBinding {
    int controlIndex = -1;
    int sigIdx = -1;
    int ctrlType = 0;  // ra2::wiring::kCtrlAnalog / kCtrlSwitch / kCtrlButton
    GamepadBindingKind kind = GamepadBindingKind::None;
    float sign = 1.f;
    std::string controlName;
    std::string label;
};

struct GamepadBotMap {
    std::vector<GamepadControlBinding> bindings;
    bool isTankDrive = false;

    const GamepadControlBinding* findByControlIndex(int idx) const;
    bool hasBindingKind(GamepadBindingKind kind) const;
};

// Dynamically maps any RA2 .bot's controls to gamepad axes/buttons without modifying the .bot file.
GamepadBotMap buildGamepadBotMap(const ra2::Bot& bot);

// Returns true when the given physical input is currently pressed (threshold > 0.5f for analog inputs).
bool isBindingPressed(GamepadBindingKind kind, const GamepadSnapshot& snap);

// Flips switchStates[sigIdx] on rising edges of any kCtrlSwitch binding.
void pollGamepadSwitchEdges(const GamepadBotMap& map,
                            const GamepadSnapshot& cur,
                            const GamepadSnapshot& prev,
                            std::map<int, bool>& switchStates);

// Evaluates mapped gamepad controls into outSig indexed by ((id << 4) | ax).
// When blendAdd is true, adds analog/button contributions to existing outSig clamped to [-1, 1].
void evalGamepadSignals(const GamepadBotMap& map,
                        const GamepadSnapshot& cur,
                        const std::map<int, bool>& switchStates,
                        std::vector<float>& outSig,
                        bool blendAdd = false);

}  // namespace ra2::input
