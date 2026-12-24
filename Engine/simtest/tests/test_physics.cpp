#include "test_harness.hpp"

#include <algorithm>
#include <cmath>
#include <filesystem>
#include <string>
#include <vector>

#include "formats/bot.hpp"
#include "sim/physics_world.hpp"

using namespace ra2::sim;
using ra2::test::fmtNote;
using ra2::test::iequals;
using ra2::test::toLowerAscii;

namespace {

V3 runDrop(float frameDt, int frames, uint64_t& outSteps, float& outSpeed) {
    PhysicsWorld w;
    w.addStaticBox({50, 0.5f, 50}, {0, -0.5f, 0});  // floor, top surface at y = 0
    BodyId box = w.addDynamicBox({0.5f, 0.5f, 0.5f}, {0, 3, 0}, 10.f);
    for (int i = 0; i < frames; ++i) w.advance(frameDt);
    outSteps = static_cast<uint64_t>(w.stepCount());
    const V3 p = w.position(box), v = w.linearVelocity(box);
    outSpeed = std::sqrt(v.x * v.x + v.y * v.y + v.z * v.z);
    return p;
}

float evalLinksRectified(const std::vector<ra2::BotLink>& links, int comp, const std::vector<float>& sig) {
    float total = 0.f;
    for (const auto& l : links) {
        if (l.component != comp || l.control < 0) continue;
        const int idx = (l.control << 4) | (l.axis & 0xF);
        if (idx < 0 || idx >= static_cast<int>(sig.size())) continue;
        const float sign = l.invert ? -1.f : 1.f;
        const float halfMag = std::max(0.f, sig[idx] * sign);
        if (l.function.find("Counter-clockwise") != std::string::npos ||
            l.function.find("Retract") != std::string::npos) {
            total -= halfMag;
        } else if (l.function.find("Clockwise") != std::string::npos ||
                   l.function.find("Extend") != std::string::npos) {
            total += halfMag;
        }
    }
    return std::clamp(total, -1.f, 1.f);
}

}  // namespace

RA2_TEST(physics, box_and_mesh_drop, Unit) {
    uint64_t stepsA = 0, stepsB = 0;
    float spdA = 0.f, spdB = 0.f;
    const V3 a = runDrop(1.f / 60.f, 180, stepsA, spdA);
    const V3 b = runDrop(1.f / 144.f, 432, stepsB, spdB);
    RA2_CHECK_NEAR(a.y, 0.5f, 0.02f);
    RA2_CHECK_NEAR(b.y, 0.5f, 0.02f);
    RA2_CHECK_NEAR(a.y, b.y, 0.01f);

    // Same drop onto a triangle-mesh floor like arena collision meshes.
    PhysicsWorld w;
    const BodyId floor = w.addStaticMesh({-20, 0, -20, 20, 0, -20, 20, 0, 20, -20, 0, 20}, {0, 2, 1, 0, 3, 2});
    RA2_REQUIRE_NE(floor, kInvalidBody);
    const BodyId box = w.addDynamicBox({0.5f, 0.5f, 0.5f}, {1, 3, 1}, 10.f, 0.7f);
    for (int i = 0; i < 360; ++i) w.advance(1.f / 120.f);
    const float my = w.position(box).y;
    RA2_CHECK_NEAR(my, 0.5f, 0.02f);

    ctx.setNote(fmtNote("60Hz=%.4f(steps=%llu) 144Hz=%.4f(steps=%llu) mesh=%.4f",
                        a.y, static_cast<unsigned long long>(stepsA),
                        b.y, static_cast<unsigned long long>(stepsB), my));
}

RA2_TEST(physics, burst_lock, Unit) {
    PhysicsWorld w;
    w.addStaticBox({50, 0.5f, 50}, {0, -0.5f, 0});
    BodyId chassis = w.addDynamicBox({1.0f, 0.5f, 0.8f}, {0, 0.5f, -0.6f}, 100.f);
    BodyId arm = w.addDynamicBox({0.15f, 0.08f, 0.8f}, {0, 0.90f, 1.05f}, 15.f);
    auto hinge = w.addHinge(chassis, arm, {0, 0.90f, 0.22f}, {1, 0, 0});
    auto bm = w.addBurstMotor(hinge, chassis, arm, -1.2f, 20.f, 2000.f, 5.f, 200.f, 0.2f);
    RA2_REQUIRE_GE(hinge, 0);
    RA2_REQUIRE_GE(bm, 0);

    // 1. Impact while locked at BurstStart must not knock the arm loose.
    w.addDynamicBox({0.3f, 0.3f, 0.3f}, {0.10f, 2.0f, 1.35f}, 80.f);
    float maxDeflect1 = 0.f;
    for (int i = 0; i < 240; ++i) {
        w.advance(1.f / 240.f);
        maxDeflect1 = std::max(maxDeflect1, std::fabs(w.hingeAngle(hinge)));
    }

    // 2. Firing unlocks the latch and reaches full sweep.
    w.triggerBurstMotor(bm, true);
    bool reachedHolding = false;
    float holdAngle = 0.f;
    for (int i = 0; i < 240; ++i) {
        w.advance(1.f / 240.f);
        if (w.burstMotorState(bm) == PhysicsWorld::BurstState::Holding) {
            reachedHolding = true;
            holdAngle = std::min(holdAngle, w.hingeAngle(hinge));
        }
    }

    // 3. Releasing returns to Idle and re-locks at BurstStart against another impact.
    w.triggerBurstMotor(bm, false);
    for (int i = 0; i < 480 && w.burstMotorState(bm) != PhysicsWorld::BurstState::Idle; ++i) w.advance(1.f / 240.f);
    const bool backIdle = w.burstMotorState(bm) == PhysicsWorld::BurstState::Idle;
    const float restAngle = std::fabs(w.hingeAngle(hinge));

    w.addDynamicBox({0.3f, 0.3f, 0.3f}, {-0.10f, 2.2f, 1.35f}, 80.f);
    float maxDeflect2 = 0.f;
    for (int i = 0; i < 240; ++i) {
        w.advance(1.f / 240.f);
        maxDeflect2 = std::max(maxDeflect2, std::fabs(w.hingeAngle(hinge)));
    }

    RA2_CHECK_LT(maxDeflect1, 0.03f);
    RA2_CHECK(reachedHolding);
    RA2_CHECK_LT(holdAngle, -1.10f);
    RA2_CHECK(backIdle);
    RA2_CHECK_LT(restAngle, 0.03f);
    RA2_CHECK_LT(maxDeflect2, 0.03f);
    ctx.setNote(fmtNote("deflect1=%.4f hold=%.4f rest=%.4f deflect2=%.4f",
                        maxDeflect1, holdAngle, restAngle, maxDeflect2));
}

RA2_TEST(physics, high_fps_piston_pulse, Unit) {
    PhysicsWorld w;
    w.addStaticBox({50, 0.5f, 50}, {0, -0.5f, 0});
    BodyId chassis = w.addDynamicBox({1.0f, 0.5f, 0.5f}, {0, 0.5f, -0.6f}, 150.f);
    BodyId shaft = w.addDynamicBox({0.1f, 0.1f, 0.4f}, {0, 0.5f, 0.4f}, 15.f);
    auto s = w.addSlider(chassis, shaft, {0, 0, 1}, 0.f, 0.73f, 2.f);
    auto p = w.addBurstPiston(s, chassis, shaft, 0.73f, 60.f, 5000.f, 3.0f, 2500.f, 0.20f, 1.0f);
    RA2_REQUIRE_GE(s, 0);
    RA2_REQUIRE_GE(p, 0);

    // 1 ms frame (0 physics steps at 240 Hz), then release on the very next frame.
    w.triggerBurstPiston(p, true);
    w.advance(1.f / 1000.f);
    w.triggerBurstPiston(p, false);
    float maxPos = 0.f;
    for (int i = 0; i < 300; ++i) {
        w.advance(1.f / 1000.f);
        maxPos = std::max(maxPos, w.sliderPosition(s));
    }

    // Holding fire continuously must respect the 1.0 s cooldown before firing a second shot.
    float secondFireT = -1.f;
    auto prev = w.burstPistonState(p);
    for (int i = 0; i < 360; ++i) {
        w.triggerBurstPiston(p, true);
        w.advance(1.f / 240.f);
        const auto cur = w.burstPistonState(p);
        if (prev == PhysicsWorld::BurstState::Idle && cur == PhysicsWorld::BurstState::Firing) {
            secondFireT = static_cast<float>(w.stepCount()) / 240.f;
            break;
        }
        prev = cur;
    }

    RA2_CHECK_GT(maxPos, 0.65f);
    RA2_CHECK_GE(secondFireT, 0.99f);
    RA2_CHECK_LE(secondFireT, 1.15f);
    ctx.setNote(fmtNote("maxPos=%.4f secondFireT=%.3fs", maxPos, secondFireT));
}

RA2_TEST(physics, bridge_underside, Unit) {
    PhysicsWorld w;
    w.addStaticBox({50, 0.5f, 50}, {0, -0.5f, 0});
    const float y0 = 1.35f, y1 = 1.50f;
    const std::vector<float> verts = {
        -2.f, y0, -2.f,  2.f, y0, -2.f,  2.f, y0, 2.f, -2.f, y0, 2.f,
        -2.f, y1, -2.f,  2.f, y1, -2.f,  2.f, y1, 2.f, -2.f, y1, 2.f,
    };
    const std::vector<std::uint32_t> idx = {
        0, 1, 2, 0, 2, 3,
        4, 7, 6, 4, 6, 5,
        0, 4, 5, 0, 5, 1,
        3, 2, 6, 3, 6, 7,
        0, 3, 7, 0, 7, 4,
        1, 5, 6, 1, 6, 2,
    };
    RA2_REQUIRE_NE(w.addStaticMesh(verts, idx), kInvalidBody);

    BodyId chassis = w.addDynamicBox({0.8f, 0.3f, 0.8f}, {0, 0.30f, 0}, 150.f);
    BodyId ram = w.addDynamicBox({0.3f, 0.15f, 0.3f}, {0, 0.90f, 0}, 20.f);
    BodyId topBox = w.addDynamicBox({0.2f, 0.15f, 0.2f}, {1.0f, 2.5f, 0}, 10.f);
    auto s = w.addSlider(chassis, ram, {0, 1, 0}, 0.f, 0.80f, 2.f);
    auto p = w.addBurstPiston(s, chassis, ram, 0.80f, 30.f, 5000.f, 3.f, 2500.f, 0.30f, 1.0f);
    RA2_REQUIRE_GE(s, 0);
    RA2_REQUIRE_GE(p, 0);

    w.triggerBurstPiston(p, true);
    float maxRamY = 0.f;
    for (int i = 0; i < 240; ++i) {
        w.advance(1.f / 240.f);
        maxRamY = std::max(maxRamY, w.position(ram).y);
    }
    const float topY = w.position(topBox).y;
    RA2_CHECK_GT(maxRamY, 1.0f);
    RA2_CHECK_LT(maxRamY, y0);
    RA2_CHECK_GT(topY, 1.55f);
    RA2_CHECK_LT(topY, 1.75f);
    ctx.setNote(fmtNote("maxRamY=%.4f (<%.2f) topY=%.4f", maxRamY, y0, topY));
}

RA2_TEST(physics, car_steering, Unit) {
    PhysicsWorld w;
    w.addStaticBox({25.f, 0.5f, 25.f}, {0.f, -0.5f, 0.f});
    auto addGroupedBox = [&](V3 he, V3 org, float mass, int sub) {
        PhysicsWorld::HullPart hp;
        hp.mass = mass;
        hp.friction = 0.05f;
        hp.xyz = {
            -he.x, -he.y, -he.z,  he.x, -he.y, -he.z,  he.x,  he.y, -he.z, -he.x,  he.y, -he.z,
            -he.x, -he.y,  he.z,  he.x, -he.y,  he.z,  he.x,  he.y,  he.z, -he.x,  he.y,  he.z,
        };
        return w.addDynamicCompound({hp}, org, 1.f, 0, sub);
    };
    BodyId chassis = addGroupedBox({0.7f, 0.25f, 1.4f}, {0.f, 0.45f, 0.f}, 120.f, 0);
    BodyId rl = addGroupedBox({0.15f, 0.28f, 0.28f}, {-0.9f, 0.28f, -1.0f}, 10.f, 1);
    BodyId rr = addGroupedBox({0.15f, 0.28f, 0.28f}, { 0.9f, 0.28f, -1.0f}, 10.f, 2);
    auto hrl = w.addHinge(chassis, rl, {-0.9f, 0.28f, -1.0f}, {1.f, 0.f, 0.f});
    auto hrr = w.addHinge(chassis, rr, { 0.9f, 0.28f, -1.0f}, {1.f, 0.f, 0.f});
    auto wrl = w.addMagicWheel(chassis, rl, {-0.9f, 0.28f, -1.0f}, {1.f, 0.f, 0.f}, hrl, 1.5f, true);
    auto wrr = w.addMagicWheel(chassis, rr, { 0.9f, 0.28f, -1.0f}, {1.f, 0.f, 0.f}, hrr, 1.5f, true);

    BodyId fl = addGroupedBox({0.15f, 0.28f, 0.28f}, {-0.9f, 0.28f, 1.0f}, 10.f, 3);
    BodyId fr = addGroupedBox({0.15f, 0.28f, 0.28f}, { 0.9f, 0.28f, 1.0f}, 10.f, 4);
    auto sfl = w.addSteerHinge(chassis, fl, {-0.9f, 0.28f, 1.0f}, {0.f, 1.f, 0.f}, 0.61f);
    auto sfr = w.addSteerHinge(chassis, fr, { 0.9f, 0.28f, 1.0f}, {0.f, 1.f, 0.f}, 0.61f);
    auto wfl = w.addMagicWheel(chassis, fl, {-0.9f, 0.28f, 1.0f}, {1.f, 0.f, 0.f}, -1, 1.5f, true, 28.f, sfl, 0.61f);
    auto wfr = w.addMagicWheel(chassis, fr, { 0.9f, 0.28f, 1.0f}, {1.f, 0.f, 0.f}, -1, 1.5f, true, 28.f, sfr, 0.61f);
    RA2_REQUIRE(hrl >= 0 && hrr >= 0 && wrl >= 0 && wrr >= 0 && sfl >= 0 && sfr >= 0 && wfl >= 0 && wfr >= 0);

    auto yawOf = [&](BodyId id) {
        const Quat4 q = w.orientation(id);
        const float fx = 2.f * (q.x * q.z + q.w * q.y);
        const float fz = 1.f - 2.f * (q.x * q.x + q.y * q.y);
        return std::atan2(fx, fz);
    };

    for (int i = 0; i < 60; ++i) w.advance(1.f / 240.f);
    for (auto wh : {wrl, wrr, wfl, wfr}) w.setWheelDrive(wh, 300.f, 1.f);
    w.setWheelSteer(wfl, 0.55f);
    w.setWheelSteer(wfr, 0.55f);
    for (int i = 0; i < 360; ++i) w.advance(1.f / 240.f);
    const float yaw1 = yawOf(chassis);
    const float flRoll = std::fabs(w.wheelRollAngle(wfl));

    w.setWheelSteer(wfl, -0.55f);
    w.setWheelSteer(wfr, -0.55f);
    float dYaw2 = 0.f, prevYaw = yaw1;
    for (int i = 0; i < 480; ++i) {
        w.advance(1.f / 240.f);
        const float y = yawOf(chassis);
        float dy = y - prevYaw;
        while (dy > 3.14159f) dy -= 6.283185f;
        while (dy < -3.14159f) dy += 6.283185f;
        dYaw2 += dy;
        prevYaw = y;
    }

    RA2_CHECK_GT(yaw1, 0.5f);
    RA2_CHECK_LT(dYaw2, -0.5f);
    RA2_CHECK_GT(flRoll, 4.0f);
    ctx.setNote(fmtNote("yawLeft=%.3f dYawRight=%.3f flRoll=%.2f", yaw1, dYaw2, flRoll));
}

RA2_TEST(physics, wall_seam_wedge, Unit) {
    PhysicsWorld w;
    const std::vector<float> v = {
        -10.f, 0.f, -10.f,  10.f, 0.f, -10.f,  10.f, 0.f, 10.f,  -10.f, 0.f, 10.f,
        -10.f, 5.f, -10.f,  10.f, 5.f, -10.f,  10.f, 5.f, 10.f,  -10.f, 5.f, 10.f,
    };
    const std::vector<std::uint32_t> idx = {
        0, 3, 2, 0, 2, 1,
        4, 5, 6, 4, 6, 7,
        1, 2, 6, 1, 6, 5,
        0, 4, 7, 0, 7, 3,
        0, 1, 5, 0, 5, 4,
        3, 7, 6, 3, 6, 2,
    };
    RA2_REQUIRE_NE(w.addStaticMesh(v, idx), kInvalidBody);

    PhysicsWorld::HullPart ch;
    ch.mass = 80.f; ch.friction = 0.05f;
    ch.xyz = {
        -0.6f, -0.20f, -0.5f,  0.6f, -0.20f, -0.5f,  0.6f, 0.20f, -0.5f,  -0.6f, 0.20f, -0.5f,
        -0.6f, -0.20f,  0.5f,  0.6f, -0.20f,  0.5f,  0.6f, 0.20f,  0.5f,  -0.6f, 0.20f,  0.5f,
    };
    PhysicsWorld::HullPart wk;
    wk.mass = 12.f; wk.friction = 0.20f;
    wk.xyz = {
        0.6f, -0.17f, -0.4f,  1.4f, -0.17f, -0.4f,  0.6f, 0.05f, -0.4f,  1.4f, -0.13f, -0.4f,
        0.6f, -0.17f,  0.4f,  1.4f, -0.17f,  0.4f,  0.6f, 0.05f,  0.4f,  1.4f, -0.13f,  0.4f,
    };
    BodyId bot = w.addDynamicCompound({ch, wk}, {6.0f, 0.30f, 0.0f}, 1.f, 0, 0);
    PhysicsWorld::HullPart whp;
    whp.mass = 10.f; whp.friction = 0.05f;
    whp.xyz = {
        -0.2f, -0.20f, -0.1f,  0.2f, -0.20f, -0.1f,  0.2f, 0.20f, -0.1f,  -0.2f, 0.20f, -0.1f,
        -0.2f, -0.20f,  0.1f,  0.2f, -0.20f,  0.1f,  0.2f, 0.20f,  0.1f,  -0.2f, 0.20f,  0.1f,
    };
    BodyId wl = w.addDynamicCompound({whp}, {5.6f, 0.20f, -0.6f}, 1.f, 0, 1);
    BodyId wr = w.addDynamicCompound({whp}, {5.6f, 0.20f,  0.6f}, 1.f, 0, 2);
    auto hl = w.addHinge(bot, wl, {5.6f, 0.20f, -0.6f}, {0.f, 0.f, -1.f});
    auto hr = w.addHinge(bot, wr, {5.6f, 0.20f,  0.6f}, {0.f, 0.f, -1.f});
    auto mwl = w.addMagicWheel(bot, wl, {5.6f, 0.20f, -0.6f}, {0.f, 0.f, -1.f}, hl, 1.5f, true);
    auto mwr = w.addMagicWheel(bot, wr, {5.6f, 0.20f,  0.6f}, {0.f, 0.f, -1.f}, hr, 1.5f, true);
    RA2_REQUIRE(bot != kInvalidBody && mwl >= 0 && mwr >= 0);

    w.setWheelDrive(mwl, 600.f, 1.f);
    w.setWheelDrive(mwr, 600.f, 1.f);
    float maxComX = -1e9f;
    for (int i = 0; i < 480; ++i) {
        w.advance(1.f / 240.f);
        maxComX = std::max(maxComX, w.position(bot).x);
    }
    w.setWheelDrive(mwl, -600.f, -1.f);
    w.setWheelDrive(mwr, -600.f, -1.f);
    for (int i = 0; i < 360; ++i) w.advance(1.f / 240.f);
    const float revX = w.position(bot).x;

    RA2_CHECK_LT(maxComX, 9.3f);
    RA2_CHECK_LT(revX, 6.5f);
    ctx.setNote(fmtNote("maxComX=%.3f revX=%.3f", maxComX, revX));
}

RA2_TEST(physics, wheel_calibration, Unit) {
    auto evalWheel = [](float grip, float resistance, float& outX, float& outStopPerV) {
        PhysicsWorld w;
        w.addStaticBox({60.f, 0.5f, 10.f}, {0.f, -0.5f, 0.f});
        PhysicsWorld::HullPart ch;
        ch.mass = 80.f; ch.friction = 0.05f;
        ch.xyz = {
            -0.5f, -0.20f, -0.4f,  0.5f, -0.20f, -0.4f,  0.5f, 0.20f, -0.4f,  -0.5f, 0.20f, -0.4f,
            -0.5f, -0.20f,  0.4f,  0.5f, -0.20f,  0.4f,  0.5f, 0.20f,  0.4f,  -0.5f, 0.20f,  0.4f,
        };
        BodyId bot = w.addDynamicCompound({ch}, {0.f, 0.30f, 0.f}, 1.f, 0, 0);
        PhysicsWorld::HullPart whp;
        whp.mass = 10.f; whp.friction = 0.05f;
        whp.xyz = {
            -0.2f, -0.20f, -0.1f,  0.2f, -0.20f, -0.1f,  0.2f, 0.20f, -0.1f,  -0.2f, 0.20f, -0.1f,
            -0.2f, -0.20f,  0.1f,  0.2f, -0.20f,  0.1f,  0.2f, 0.20f,  0.1f,  -0.2f, 0.20f,  0.1f,
        };
        BodyId wl = w.addDynamicCompound({whp}, {0.f, 0.20f, -0.55f}, 1.f, 0, 1);
        BodyId wr = w.addDynamicCompound({whp}, {0.f, 0.20f,  0.55f}, 1.f, 0, 2);
        auto hl = w.addHinge(bot, wl, {0.f, 0.20f, -0.55f}, {0.f, 0.f, -1.f});
        auto hr = w.addHinge(bot, wr, {0.f, 0.20f,  0.55f}, {0.f, 0.f, -1.f});
        auto mwl = w.addMagicWheel(bot, wl, {0.f, 0.20f, -0.55f}, {0.f, 0.f, -1.f}, hl, grip, true, 36.f, -1, 0.61f, resistance);
        auto mwr = w.addMagicWheel(bot, wr, {0.f, 0.20f,  0.55f}, {0.f, 0.f, -1.f}, hr, grip, true, 36.f, -1, 0.61f, resistance);
        w.setWheelDrive(mwl, 600.f, 1.f);
        w.setWheelDrive(mwr, 600.f, 1.f);
        for (int i = 0; i < 360; ++i) w.advance(1.f / 240.f);
        outX = w.position(bot).x;
        const float vCut = std::max(0.1f, w.linearVelocity(bot).x);
        w.setWheelDrive(mwl, 0.f, 0.f);
        w.setWheelDrive(mwr, 0.f, 0.f);
        for (int i = 0; i < 144; ++i) w.advance(1.f / 240.f);
        outStopPerV = (w.position(bot).x - outX) / vCut;
    };

    float xRef = 0.f, sRef = 0.f, xLowRes = 0.f, sLowRes = 0.f, xLock = 0.f, sLock = 0.f;
    float xIce = 0.f, sIce = 0.f, xHigh = 0.f, sHigh = 0.f;
    evalWheel(1.0f, 0.20f, xRef, sRef);
    evalWheel(1.0f, 0.10f, xLowRes, sLowRes);
    evalWheel(1.0f, 1.00f, xLock, sLock);
    evalWheel(0.5f, 0.20f, xIce, sIce);
    evalWheel(2.3f, 0.20f, xHigh, sHigh);

    RA2_CHECK_GT(xRef, 2.0f);
    RA2_CHECK_GT(xLowRes, xRef * 1.05f);
    RA2_CHECK_LT(xLock, 0.05f);
    RA2_CHECK_GT(xHigh, xRef * 1.6f);
    RA2_CHECK_LT(xIce, xRef * 0.65f);
    RA2_CHECK_LT(sHigh, sIce * 0.5f);
    ctx.setNote(fmtNote("ref=%.2f lowRes=%.2f lock=%.3f ice=%.2f high=%.2f stopRatio=%.3f/%.3f",
                        xRef, xLowRes, xLock, xIce, xHigh, sHigh, sIce));
}

RA2_TEST(physics, battery_and_air, Unit) {
    PhysicsWorld w;
    w.addStaticBox({25.f, 0.5f, 25.f}, {0.f, -0.5f, 0.f});
    auto mkBox = [&](V3 he, V3 org, float mass, int sub) {
        PhysicsWorld::HullPart hp;
        hp.mass = mass;
        hp.friction = 0.2f;
        hp.xyz = {
            -he.x, -he.y, -he.z,  he.x, -he.y, -he.z,  he.x,  he.y, -he.z, -he.x,  he.y, -he.z,
            -he.x, -he.y,  he.z,  he.x, -he.y,  he.z,  he.x,  he.y,  he.z, -he.x,  he.y,  he.z,
        };
        return w.addDynamicCompound({hp}, org, 1.f, 0, sub);
    };
    BodyId base = mkBox({0.6f, 0.25f, 0.6f}, {0.f, 0.25f, 0.f}, 500.f, 0);
    BodyId rotor = mkBox({0.3f, 0.05f, 0.05f}, {0.f, 0.60f, 0.f}, 2.f, 1);
    BodyId wedge = mkBox({0.15f, 0.05f, 0.15f}, {0.45f, 0.30f, 0.f}, 2.f, 2);
    auto h = w.addHinge(base, rotor, {0.f, 0.60f, 0.f}, {0.f, 1.f, 0.f}, 0, 100.f);
    auto s = w.addSlider(base, wedge, {0.f, 1.f, 0.f}, 0.f, 0.4f, 0.f, 0, 0.f);
    auto piston = w.addBurstPiston(s, base, wedge, 0.4f, 12.f, 800.f, 4.f, 400.f, 0.05f, 0.30f, 0, 100.f);
    RA2_REQUIRE(h >= 0 && s >= 0 && piston >= 0);

    w.setBotPowerSources(0, 250.f, 160.f, 80.f, 120.f, true, true);
    w.setHingeMotor(h, 20.f, 200.f);

    for (int i = 0; i < 120; ++i) w.advance(1.f / 240.f);
    const auto pMid = w.botPowerStatus(0);
    const float wMid = std::fabs(w.angularVelocity(rotor).y);

    for (int i = 0; i < 600; ++i) w.advance(1.f / 240.f);
    const auto pLate = w.botPowerStatus(0);
    const float wLate = std::fabs(w.angularVelocity(rotor).y);

    for (int i = 0; i < 480; ++i) {
        if (w.burstPistonReady(piston)) w.triggerBurstPiston(piston, true);
        w.advance(1.f / 240.f);
    }
    for (int i = 0; i < 300 && !w.burstPistonReady(piston); ++i) w.advance(1.f / 240.f);
    const bool refired = w.burstPistonReady(piston);
    if (refired) w.triggerBurstPiston(piston, true);
    w.advance(1.f / 240.f);
    const auto pAirOut = w.botPowerStatus(0);

    RA2_CHECK_GT(pMid.elecScale, 0.99f);
    RA2_CHECK_GE(pLate.elecScale, 0.25f);
    RA2_CHECK_LT(pLate.elecScale, 0.75f);
    RA2_CHECK_GT(pLate.elecCharge, 0.f);
    RA2_CHECK_LT(wLate, wMid * 0.85f);
    RA2_CHECK_NEAR(pAirOut.elecScale, 0.25f, 0.001f);
    RA2_CHECK(refired);
    RA2_CHECK_GT(pAirOut.airCharge, 0.f);
    RA2_CHECK_LT(pAirOut.airCharge, 20.f);
    RA2_CHECK_GT(pAirOut.airScale, 0.f);
    RA2_CHECK_LT(pAirOut.airScale, 0.25f);
    ctx.setNote(fmtNote("mid=%.2f late=%.2f end=%.2f Q=%.2f w=%.1f->%.1f airQ=%.2f airScale=%.2f",
                        pMid.elecScale, pLate.elecScale, pAirOut.elecScale, pLate.elecCharge,
                        wMid, wLate, pAirOut.airCharge, pAirOut.airScale));
}

RA2_TEST(physics, burst_low_battery_droop, Unit) {
    PhysicsWorld w;
    w.addStaticBox({25.f, 0.5f, 25.f}, {0.f, -0.5f, 0.f});
    BodyId chassis = w.addDynamicBox({0.8f, 0.35f, 0.8f}, {0.f, 0.35f, 0.f}, 500.f);
    BodyId arm = w.addDynamicBox({0.10f, 0.08f, 0.65f}, {0.f, 0.95f, 1.50f}, 30.f);
    auto hinge = w.addHinge(chassis, arm, {0.f, 0.95f, 0.85f}, {1.f, 0.f, 0.f}, 0, 500.f);
    auto bm = w.addBurstMotor(hinge, chassis, arm, +1.4f, 20.f, 3000.f, 4.f, 800.f, 0.2f, 0, 500.f);
    RA2_REQUIRE(hinge >= 0 && bm >= 0);

    w.setBotPowerSources(0, 600.f, 60.f, 0.f, 0.f, true, false);
    w.triggerBurstMotor(bm, true);
    for (int i = 0; i < 600; ++i) w.advance(1.f / 240.f);
    const float droopAngle = std::fabs(w.hingeAngle(hinge));
    const auto stAfter = w.burstMotorState(bm);
    w.triggerBurstMotor(bm, true);
    for (int i = 0; i < 30; ++i) w.advance(1.f / 240.f);
    const bool blockedWhileDrooped = (w.burstMotorState(bm) == PhysicsWorld::BurstState::Idle);

    RA2_CHECK_GT(droopAngle, 0.50f);
    RA2_CHECK(stAfter == PhysicsWorld::BurstState::Idle);
    RA2_CHECK(blockedWhileDrooped);
    ctx.setNote(fmtNote("droopAngle=%.3f", droopAngle));
}

RA2_TEST(physics, servo_stiffness_and_half_axis, Unit) {
    // 1. Stiff Hinge Servo
    double restAngDbg = 0.0, movedAngDbg = 0.0, latchedAngDbg = 0.0;
    {
        PhysicsWorld w;
        w.setGravity({9.81f, 0.f, 0.f});
        const BodyId base = w.addStaticBox({0.5f, 0.5f, 0.5f}, {0.f, 2.f, 0.f});
        PhysicsWorld::HullPart hp;
        hp.mass = 100.f; hp.friction = 0.2f; hp.compIndex = 1;
        hp.xyz = {-0.2f, -0.2f, 0.8f,  0.2f, -0.2f, 0.8f,  0.2f, 0.2f, 0.8f, -0.2f, 0.2f, 0.8f,
                  -0.2f, -0.2f, 1.2f,  0.2f, -0.2f, 1.2f,  0.2f, 0.2f, 1.2f, -0.2f, 0.2f, 1.2f};
        const BodyId arm = w.addDynamicCompound({hp}, {0.f, 2.f, 0.f}, 1.f, 0, 1, 100.f);
        const auto h = w.addHinge(base, arm, {0.f, 2.f, 0.f}, {0.f, 1.f, 0.f}, -1, 0.f);
        const float activeT = 26.f * 70.f * 4.5f;
        const float holdT = 26.f * 70.f * 8.0f;
        for (int i = 0; i < 240; ++i) {
            w.setHingeServo(h, 0.f, activeT, holdT, 0.f);
            w.advance(1.f / 240.f);
        }
        restAngDbg = w.hingeAngle(h);
        RA2_CHECK_LT(std::fabs(restAngDbg), 0.05);

        for (int i = 0; i < 84; ++i) {
            w.setHingeServo(h, 3.0f, activeT, holdT, 1.f);
            w.advance(1.f / 240.f);
        }
        movedAngDbg = w.hingeAngle(h);
        for (int i = 0; i < 120; ++i) {
            w.setHingeServo(h, 0.f, activeT, holdT, 0.f);
            w.advance(1.f / 240.f);
        }
        latchedAngDbg = w.hingeAngle(h);
        RA2_CHECK_GT(std::fabs(movedAngDbg), 0.5);
        RA2_CHECK_LT(std::fabs(latchedAngDbg - movedAngDbg), 0.05);
    }

    // 2. Stiff Slider Servo
    {
        PhysicsWorld w;
        w.setGravity({0.f, -9.81f, 0.f});
        const BodyId base = w.addStaticBox({0.5f, 0.5f, 0.5f}, {0.f, 1.f, 0.f});
        const BodyId load = w.addDynamicBox({0.25f, 0.25f, 0.25f}, {0.f, 2.f, 0.f}, 40.f);
        const auto s = w.addSlider(base, load, {0.f, 1.f, 0.f}, 0.f, 0.6f, 0.f, -1, 0.f);
        const float activeF = 40.f * 50.f * 4.0f;
        const float holdF = 40.f * 50.f * 6.0f;
        for (int i = 0; i < 60; ++i) {
            w.setSliderServo(s, 1.5f, activeF, holdF, 1.f);
            w.advance(1.f / 240.f);
        }
        const float liftedPos = w.sliderPosition(s);
        for (int i = 0; i < 120; ++i) {
            w.setSliderServo(s, 0.f, activeF, holdF, 0.f);
            w.advance(1.f / 240.f);
        }
        const float heldPos = w.sliderPosition(s);
        RA2_CHECK_GT(liftedPos, 0.2f);
        RA2_CHECK_LT(std::fabs(heldPos - liftedPos), 0.03f);
    }

    // 3. Synthetic half-axis link rectification
    std::vector<ra2::BotLink> synth = {
        {12, "Spin Clockwise",         0, 0, 0},
        {12, "Spin Clockwise",         0, 0, 1},
        {13, "Spin Clockwise",         0, 0, 0},
        {13, "Spin Counter-clockwise", 0, 0, 1},
    };
    std::vector<float> sigPos(65, 0.f), sigNeg(65, 0.f), sigZero(65, 0.f);
    sigPos[0] = 1.f; sigNeg[0] = -1.f;
    RA2_CHECK_NEAR(evalLinksRectified(synth, 12, sigPos), 1.f, 1e-4f);
    RA2_CHECK_NEAR(evalLinksRectified(synth, 12, sigNeg), 1.f, 1e-4f);
    RA2_CHECK_NEAR(evalLinksRectified(synth, 12, sigZero), 0.f, 1e-4f);
    RA2_CHECK_NEAR(evalLinksRectified(synth, 13, sigPos), 1.f, 1e-4f);
    RA2_CHECK_NEAR(evalLinksRectified(synth, 13, sigNeg), -1.f, 1e-4f);

    ctx.setNote(fmtNote("hinge r=%.3f->m=%.3f->l=%.3f", restAngDbg, movedAngDbg, latchedAngDbg));
}

RA2_TEST(integration, starcore_bots, ModAssets) {
    namespace fs = std::filesystem;
    RA2_SKIP_IF(!ctx.env.hasStarcore(), "Starcore pack not present");
    const fs::path aiDir = ctx.env.starcoreRoot / "AI";
    RA2_SKIP_IF(!fs::is_directory(aiDir), "Starcore AI directory missing");

    std::error_code ec;
    int totalBots = 0;
    int parsedBots = 0;
    bool foundAlienQueen = false;
    int aqActiveOutputs = 0;
    std::string aqPathStr;

    for (const auto& tEntry : fs::directory_iterator(aiDir, ec)) {
        if (!tEntry.is_directory(ec)) continue;
        const std::string dirLow = toLowerAscii(tEntry.path().filename().string());
        if (dirLow.rfind("team", 0) != 0) continue;
        for (const auto& entry : fs::directory_iterator(tEntry.path(), ec)) {
            if (!entry.is_regular_file(ec) || !iequals(entry.path().extension().string(), ".bot")) continue;
            ++totalBots;
            try {
                const ra2::Bot bot = ra2::loadBotFile(entry.path().string());
                ++parsedBots;
                if (!foundAlienQueen && toLowerAscii(bot.name).find("alien queen") != std::string::npos) {
                    foundAlienQueen = true;
                    aqPathStr = tEntry.path().filename().string() + "/" + entry.path().filename().string();
                    // Dynamically check every wired control drives at least one active rectified link output.
                    std::vector<int> linkedComps;
                    for (const auto& l : bot.links) {
                        if (l.component >= 0 &&
                            std::find(linkedComps.begin(), linkedComps.end(), l.component) == linkedComps.end()) {
                            linkedComps.push_back(l.component);
                        }
                    }
                    for (const auto& ctrl : bot.controls) {
                        if (ctrl.name.empty()) continue;
                        std::vector<float> sig(65, 0.f);
                        const int idx = (ctrl.kind[0] << 4) | (ctrl.kind[1] & 0xF);
                        if (idx < 0) continue;
                        if (idx >= static_cast<int>(sig.size())) sig.resize(idx + 1, 0.f);
                        sig[idx] = 1.f;
                        bool drivesAny = false;
                        for (int comp : linkedComps) {
                            if (std::fabs(evalLinksRectified(bot.links, comp, sig)) > 0.5f) {
                                drivesAny = true;
                                break;
                            }
                        }
                        if (drivesAny) ++aqActiveOutputs;
                    }
                    RA2_CHECK_MSG(aqActiveOutputs >= 2,
                                  "expected Alien Queen controls to drive >=2 active rectified link outputs, got " << aqActiveOutputs);
                }
            } catch (const std::exception& e) {
                ctx.addFailure(__FILE__, __LINE__, "loadBotFile(" + entry.path().string() + ")", e.what());
            } catch (...) {
                ctx.addFailure(__FILE__, __LINE__, "loadBotFile(" + entry.path().string() + ")", "exception thrown");
            }
        }
    }

    RA2_CHECK_GT(totalBots, 0);
    RA2_CHECK_EQ(parsedBots, totalBots);
    ctx.setNote(fmtNote("bots=%d/%d alienQueen=%s(activeCtrls=%d)",
                        parsedBots, totalBots, foundAlienQueen ? aqPathStr.c_str() : "none", aqActiveOutputs));
}
