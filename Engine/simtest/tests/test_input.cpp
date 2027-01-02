#include "test_harness.hpp"

#include <array>
#include <cmath>
#include <map>
#include <set>
#include <string>
#include <vector>

#include "formats/bot.hpp"
#include "game/input_router.hpp"
#include "game/split_screen.hpp"
#include "game/wiring_editor.hpp"

namespace {

ra2::BotControl makeCtrl(const std::string& name, int id, int ax, int type, std::vector<int> keys) {
    ra2::BotControl c;
    c.name = name;
    c.kind[0] = id;
    c.kind[1] = ax;
    c.kind[2] = type;
    c.keys = std::move(keys);
    return c;
}

}  // namespace

RA2_TEST(input, source_cycling_and_helpers, Unit) {
    using ra2::input::InputSource;

    RA2_CHECK(!ra2::input::isHumanSource(InputSource::AI));
    RA2_CHECK(ra2::input::isHumanSource(InputSource::Keyboard));
    RA2_CHECK(ra2::input::isHumanSource(InputSource::Gamepad1));
    RA2_CHECK(!ra2::input::isGamepadSource(InputSource::Keyboard));
    RA2_CHECK(ra2::input::isGamepadSource(InputSource::Gamepad4));
    RA2_CHECK_EQ(ra2::input::gamepadIndex(InputSource::AI), -1);
    RA2_CHECK_EQ(ra2::input::gamepadIndex(InputSource::Keyboard), -1);
    RA2_CHECK_EQ(ra2::input::gamepadIndex(InputSource::Gamepad1), 0);
    RA2_CHECK_EQ(ra2::input::gamepadIndex(InputSource::Gamepad4), 3);
    RA2_CHECK_EQ(std::string(ra2::input::inputSourceShortLabel(InputSource::Gamepad2)), std::string("GP2"));
    RA2_CHECK_EQ(std::string(ra2::input::inputSourceLabel(InputSource::Keyboard)), std::string("Keyboard"));

    // 0 gamepads connected: AI <-> Keyboard only.
    const std::array<bool, 4> none{false, false, false, false};
    RA2_CHECK_EQ(static_cast<int>(ra2::input::cycleInputSource(InputSource::AI, 1, none)),
                 static_cast<int>(InputSource::Keyboard));
    RA2_CHECK_EQ(static_cast<int>(ra2::input::cycleInputSource(InputSource::Keyboard, 1, none)),
                 static_cast<int>(InputSource::AI));
    RA2_CHECK_EQ(static_cast<int>(ra2::input::cycleInputSource(InputSource::AI, -1, none)),
                 static_cast<int>(InputSource::Keyboard));
    // Stepping off a disconnected gamepad recovers cleanly.
    RA2_CHECK_EQ(static_cast<int>(ra2::input::cycleInputSource(InputSource::Gamepad3, 1, none)),
                 static_cast<int>(InputSource::AI));

    // 2 gamepads connected (GP1 and GP3).
    const std::array<bool, 4> two{true, false, true, false};
    RA2_CHECK_EQ(static_cast<int>(ra2::input::cycleInputSource(InputSource::Keyboard, 1, two)),
                 static_cast<int>(InputSource::Gamepad1));
    RA2_CHECK_EQ(static_cast<int>(ra2::input::cycleInputSource(InputSource::Gamepad1, 1, two)),
                 static_cast<int>(InputSource::Gamepad3));
    RA2_CHECK_EQ(static_cast<int>(ra2::input::cycleInputSource(InputSource::Gamepad3, 1, two)),
                 static_cast<int>(InputSource::AI));
    RA2_CHECK_EQ(static_cast<int>(ra2::input::cycleInputSource(InputSource::AI, -1, two)),
                 static_cast<int>(InputSource::Gamepad3));
}

RA2_TEST(input, gamepad_auto_map_arcade_and_polarity, Unit) {
    using ra2::input::GamepadBindingKind;
    using namespace ra2::wiring;

    // Standard arcade bot matching Stock RA2 / AutoWire polarity.
    ra2::Bot bot;
    bot.controls.push_back(makeCtrl("Forward", 1, 0, kCtrlAnalog, {17, 31}));   // W / S
    bot.controls.push_back(makeCtrl("LeftRight", 2, 0, kCtrlAnalog, {30, 32})); // A / D
    bot.controls.push_back(makeCtrl("Weapon", 3, 0, kCtrlButton, {57}));        // Space
    bot.controls.push_back(makeCtrl("Spinner", 4, 0, kCtrlSwitch, {33}));       // F
    bot.controls.push_back(makeCtrl("Arm", 5, 0, kCtrlAnalog, {16, 18}));       // Q / E

    const auto map = ra2::input::buildGamepadBotMap(bot);
    RA2_CHECK(!map.isTankDrive);
    RA2_REQUIRE_EQ(map.bindings.size(), size_t{5});

    const auto* fwd = map.findByControlIndex(0);
    const auto* turn = map.findByControlIndex(1);
    const auto* wpn = map.findByControlIndex(2);
    const auto* spin = map.findByControlIndex(3);
    const auto* arm = map.findByControlIndex(4);
    RA2_REQUIRE(fwd && turn && wpn && spin && arm);

    RA2_CHECK_EQ(static_cast<int>(fwd->kind), static_cast<int>(GamepadBindingKind::LeftStickY));
    RA2_CHECK_NEAR(fwd->sign, -1.f, 1e-5f);
    RA2_CHECK_EQ(static_cast<int>(turn->kind), static_cast<int>(GamepadBindingKind::LeftStickX));
    RA2_CHECK_NEAR(turn->sign, -1.f, 1e-5f);
    RA2_CHECK_EQ(static_cast<int>(wpn->kind), static_cast<int>(GamepadBindingKind::RightTrigger));
    RA2_CHECK_EQ(static_cast<int>(spin->kind), static_cast<int>(GamepadBindingKind::BtnX));
    RA2_CHECK_EQ(static_cast<int>(arm->kind), static_cast<int>(GamepadBindingKind::RightStickY));

    // Zero duplicate physical bindings.
    std::set<GamepadBindingKind> seen;
    for (const auto& b : map.bindings) {
        RA2_CHECK(seen.insert(b.kind).second);
    }

    // Verify swapped-polarity bot automatically flips sign so Stick Up = Forward and Stick Left = Left.
    ra2::Bot swapped;
    swapped.controls.push_back(makeCtrl("Forward", 1, 0, kCtrlAnalog, {31, 17}));   // S / W
    swapped.controls.push_back(makeCtrl("LeftRight", 2, 0, kCtrlAnalog, {32, 30})); // D / A
    const auto smap = ra2::input::buildGamepadBotMap(swapped);
    const auto* sfwd = smap.findByControlIndex(0);
    const auto* sturn = smap.findByControlIndex(1);
    RA2_REQUIRE(sfwd && sturn);
    RA2_CHECK_NEAR(sfwd->sign, 1.f, 1e-5f);
    RA2_CHECK_NEAR(sturn->sign, 1.f, 1e-5f);

    // Check stick Up (leftY=-1) gives +1 on standard bot and -1 on swapped bot (matching W/S keySignals).
    ra2::input::GamepadSnapshot snap;
    snap.connected = true;
    snap.leftY = -1.f;
    snap.leftX = -1.f;
    std::map<int, bool> sw;
    std::vector<float> sig;
    ra2::input::evalGamepadSignals(map, snap, sw, sig);
    RA2_CHECK_NEAR(sig[fwd->sigIdx], 1.f, 1e-4f);
    RA2_CHECK_NEAR(sig[turn->sigIdx], 1.f, 1e-4f);
    ra2::input::evalGamepadSignals(smap, snap, sw, sig);
    RA2_CHECK_NEAR(sig[sfwd->sigIdx], -1.f, 1e-4f);
    RA2_CHECK_NEAR(sig[sturn->sigIdx], -1.f, 1e-4f);
}

RA2_TEST(input, gamepad_auto_map_tank_drive, Unit) {
    using ra2::input::GamepadBindingKind;
    using namespace ra2::wiring;

    ra2::Bot bot;
    bot.controls.push_back(makeCtrl("Left Drive", 1, 0, kCtrlAnalog, {17, 31}));     // W / S
    bot.controls.push_back(makeCtrl("Right Drive", 2, 0, kCtrlAnalog, {200, 208}));  // Up / Down
    bot.controls.push_back(makeCtrl("Flipper", 3, 0, kCtrlButton, {57}));            // Space

    const auto map = ra2::input::buildGamepadBotMap(bot);
    RA2_CHECK(map.isTankDrive);
    const auto* ld = map.findByControlIndex(0);
    const auto* rd = map.findByControlIndex(1);
    const auto* fl = map.findByControlIndex(2);
    RA2_REQUIRE(ld && rd && fl);
    RA2_CHECK_EQ(static_cast<int>(ld->kind), static_cast<int>(GamepadBindingKind::LeftStickY));
    RA2_CHECK_EQ(static_cast<int>(rd->kind), static_cast<int>(GamepadBindingKind::RightStickY));
    RA2_CHECK_EQ(static_cast<int>(fl->kind), static_cast<int>(GamepadBindingKind::RightTrigger));
}

RA2_TEST(input, gamepad_deadzone_triggers_and_switch_edges, Unit) {
    using namespace ra2::wiring;

    // Deadzone & curve.
    RA2_CHECK_NEAR(ra2::input::applyStickDeadzone(0.0f), 0.f, 1e-6f);
    RA2_CHECK_NEAR(ra2::input::applyStickDeadzone(0.15f), 0.f, 1e-6f);
    RA2_CHECK_NEAR(ra2::input::applyStickDeadzone(-0.15f), 0.f, 1e-6f);
    const float midPos = ra2::input::applyStickDeadzone(0.58f);
    const float midNeg = ra2::input::applyStickDeadzone(-0.58f);
    RA2_CHECK(midPos > 0.3f && midPos < 0.6f);
    RA2_CHECK_NEAR(midNeg, -midPos, 1e-5f);
    RA2_CHECK_NEAR(ra2::input::applyStickDeadzone(1.0f), 1.f, 1e-5f);
    RA2_CHECK_NEAR(ra2::input::applyStickDeadzone(-1.0f), -1.f, 1e-5f);

    // Windows/GLFW untouched trigger 0.0f quirk protection.
    ra2::input::TriggerCalibration cal;
    RA2_CHECK_NEAR(cal.normalizeRight(0.0f, false), 0.f, 1e-6f);
    RA2_CHECK_NEAR(cal.normalizeRight(0.0f, true), 1.f, 1e-6f);
    // Once a negative value is observed, standard [-1, +1] -> [0, 1] mapping engages.
    RA2_CHECK_NEAR(cal.normalizeRight(-1.0f, false), 0.f, 1e-6f);
    RA2_CHECK_NEAR(cal.normalizeRight(0.0f, false), 0.5f, 1e-6f);
    RA2_CHECK_NEAR(cal.normalizeRight(1.0f, false), 1.f, 1e-6f);

    // Switch rising-edge toggle & D-pad drive fallback + blendAdd.
    ra2::Bot bot;
    bot.controls.push_back(makeCtrl("Forward", 1, 0, kCtrlAnalog, {17, 31}));
    bot.controls.push_back(makeCtrl("LeftRight", 2, 0, kCtrlAnalog, {30, 32}));
    bot.controls.push_back(makeCtrl("Spinner", 3, 0, kCtrlSwitch, {33}));
    const auto map = ra2::input::buildGamepadBotMap(bot);
    const auto* fwd = map.findByControlIndex(0);
    const auto* turn = map.findByControlIndex(1);
    const auto* spin = map.findByControlIndex(2);
    RA2_REQUIRE(fwd && turn && spin);

    ra2::input::GamepadSnapshot prev, cur;
    prev.connected = true;
    cur.connected = true;
    std::map<int, bool> swState;

    // Rising edge turns spinner ON.
    cur.btnX = true;
    ra2::input::pollGamepadSwitchEdges(map, cur, prev, swState);
    RA2_CHECK(swState[spin->sigIdx]);
    // Holding button does NOT toggle it off.
    prev = cur;
    ra2::input::pollGamepadSwitchEdges(map, cur, prev, swState);
    RA2_CHECK(swState[spin->sigIdx]);
    // Release does NOT toggle.
    cur.btnX = false;
    ra2::input::pollGamepadSwitchEdges(map, cur, prev, swState);
    RA2_CHECK(swState[spin->sigIdx]);
    // Second press toggles OFF.
    prev = cur;
    cur.btnX = true;
    ra2::input::pollGamepadSwitchEdges(map, cur, prev, swState);
    RA2_CHECK(!swState[spin->sigIdx]);

    // D-Pad drives LeftStickY/LeftStickX when D-Pad is unbound.
    cur.btnX = false;
    cur.dpadUp = true;
    cur.dpadLeft = true;
    std::vector<float> sig;
    ra2::input::evalGamepadSignals(map, cur, swState, sig, false);
    RA2_CHECK_NEAR(sig[fwd->sigIdx], 1.f, 1e-4f);
    RA2_CHECK_NEAR(sig[turn->sigIdx], 1.f, 1e-4f);

    // blendAdd merges with existing keyboard signal and clamps to [-1, 1].
    sig[fwd->sigIdx] = 0.7f;
    ra2::input::evalGamepadSignals(map, cur, swState, sig, true);
    RA2_CHECK_NEAR(sig[fwd->sigIdx], 1.f, 1e-4f);
}

RA2_TEST(input, split_screen_viewport_layouts, Unit) {
    using namespace ra2::split;

    // Parsing, config names, and cycling.
    RA2_CHECK_EQ(static_cast<int>(parseSplitScreenMode("off")), static_cast<int>(SplitScreenMode::Off));
    RA2_CHECK_EQ(static_cast<int>(parseSplitScreenMode("  Horizontal ")), static_cast<int>(SplitScreenMode::Horizontal));
    RA2_CHECK_EQ(static_cast<int>(parseSplitScreenMode("V")), static_cast<int>(SplitScreenMode::Vertical));
    RA2_CHECK_EQ(static_cast<int>(parseSplitScreenMode("invalid")), static_cast<int>(SplitScreenMode::Off));
    RA2_CHECK_EQ(std::string(splitScreenModeConfigName(SplitScreenMode::Horizontal)), std::string("horizontal"));
    RA2_CHECK_EQ(std::string(splitScreenModeConfigName(SplitScreenMode::Vertical)), std::string("vertical"));
    RA2_CHECK_EQ(static_cast<int>(cycleSplitScreenMode(SplitScreenMode::Off, 1)), static_cast<int>(SplitScreenMode::Horizontal));
    RA2_CHECK_EQ(static_cast<int>(cycleSplitScreenMode(SplitScreenMode::Horizontal, 1)), static_cast<int>(SplitScreenMode::Vertical));
    RA2_CHECK_EQ(static_cast<int>(cycleSplitScreenMode(SplitScreenMode::Vertical, 1)), static_cast<int>(SplitScreenMode::Off));
    RA2_CHECK_EQ(static_cast<int>(cycleSplitScreenMode(SplitScreenMode::Off, -1)), static_cast<int>(SplitScreenMode::Vertical));

    // Off mode or <2 players yields empty layout.
    RA2_CHECK(computeSplitViewports(SplitScreenMode::Off, 1280, 720, {0, 1}).empty());
    RA2_CHECK(computeSplitViewports(SplitScreenMode::Horizontal, 1280, 720, {0}).empty());

    // 2P Horizontal & Vertical on odd resolution (1365x767): exact full pixel coverage, zero gaps.
    const auto h2 = computeSplitViewports(SplitScreenMode::Horizontal, 1365, 767, {0, 2});
    RA2_REQUIRE_EQ(h2.size(), size_t{2});
    RA2_CHECK_EQ(h2[0].x, 0); RA2_CHECK_EQ(h2[0].y, 0); RA2_CHECK_EQ(h2[0].w, 1365); RA2_CHECK_EQ(h2[0].h, 383);
    RA2_CHECK_EQ(h2[1].x, 0); RA2_CHECK_EQ(h2[1].y, 383); RA2_CHECK_EQ(h2[1].w, 1365); RA2_CHECK_EQ(h2[1].h, 384);
    RA2_CHECK_EQ(h2[0].botSlot, 0); RA2_CHECK_EQ(h2[0].playerNum, 1);
    RA2_CHECK_EQ(h2[1].botSlot, 2); RA2_CHECK_EQ(h2[1].playerNum, 3);
    RA2_CHECK(!h2[0].isOverview && !h2[1].isOverview);

    const auto v2 = computeSplitViewports(SplitScreenMode::Vertical, 1365, 767, {0, 1});
    RA2_REQUIRE_EQ(v2.size(), size_t{2});
    RA2_CHECK_EQ(v2[0].w + v2[1].w, 1365);
    RA2_CHECK_EQ(v2[0].h, 767); RA2_CHECK_EQ(v2[1].h, 767);
    RA2_CHECK_EQ(v2[1].x, v2[0].w);

    // 3P produces 2x2 grid with quadrant 3 as Arena Overview (-2).
    const auto q3 = computeSplitViewports(SplitScreenMode::Horizontal, 1365, 767, {0, 1, 2});
    RA2_REQUIRE_EQ(q3.size(), size_t{4});
    RA2_CHECK_EQ(q3[0].botSlot, 0); RA2_CHECK(!q3[0].isOverview);
    RA2_CHECK_EQ(q3[1].botSlot, 1); RA2_CHECK(!q3[1].isOverview);
    RA2_CHECK_EQ(q3[2].botSlot, 2); RA2_CHECK(!q3[2].isOverview);
    RA2_CHECK_EQ(q3[3].botSlot, -2); RA2_CHECK(q3[3].isOverview);
    int area3 = 0;
    for (const auto& r : q3) area3 += r.w * r.h;
    RA2_CHECK_EQ(area3, 1365 * 767);

    // 4P produces 4 player quadrants.
    const auto q4 = computeSplitViewports(SplitScreenMode::Vertical, 1280, 720, {0, 1, 2, 3});
    RA2_REQUIRE_EQ(q4.size(), size_t{4});
    for (int i = 0; i < 4; ++i) {
        RA2_CHECK_EQ(q4[i].botSlot, i);
        RA2_CHECK_EQ(q4[i].playerNum, i + 1);
        RA2_CHECK(!q4[i].isOverview);
    }
}
