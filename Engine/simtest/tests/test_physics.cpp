#include "test_harness.hpp"

#include <algorithm>
#include <cmath>
#include <filesystem>
#include <string>
#include <vector>

#include "formats/bot.hpp"
#include "formats/gmf.hpp"
#include "scene/bot_assembly.hpp"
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

RA2_TEST(physics, wide_arm_wall_slide, Unit) {
    // Part A: Symmetric wide-arm wheeled bot pressed steadily into a vertical static mesh wall (mFriction = 1.0f)
    // by a gentle +1.5 m/s^2 lateral gravity. Wall-slide friction cap (0.18) lets it glide forward without yawing in.
    float posZ = -99.f, posX = 0.f, yaw = 0.f;
    {
        PhysicsWorld w;
        const std::vector<float> v = {
            -10.f, 0.f, -15.f,  2.5f, 0.f, -15.f,  2.5f, 0.f, 15.f,  -10.f, 0.f, 15.f,
             2.5f, 0.f, -15.f,  2.5f, 3.f, -15.f,  2.5f, 3.f, 15.f,   2.5f, 0.f, 15.f,
        };
        const std::vector<std::uint32_t> idx = {
            0, 3, 2, 0, 2, 1,
            4, 7, 6, 4, 6, 5,
        };
        RA2_REQUIRE_NE(w.addStaticMesh(v, idx), kInvalidBody);
        w.setGravity({1.5f, -9.81f, 0.f});

        PhysicsWorld::HullPart ch;
        ch.mass = 120.f; ch.friction = 0.20f;
        ch.xyz = {
            -0.5f, -0.20f, -0.6f,  0.5f, -0.20f, -0.6f,  0.5f, 0.20f, -0.6f, -0.5f, 0.20f, -0.6f,
            -0.5f, -0.20f,  0.6f,  0.5f, -0.20f,  0.6f,  0.5f, 0.20f,  0.6f, -0.5f, 0.20f,  0.6f,
        };
        PhysicsWorld::HullPart armL;
        armL.mass = 20.f; armL.friction = 0.80f;
        armL.xyz = {
            -2.10f, -0.10f, -0.15f, -0.5f, -0.10f, -0.15f, -0.5f, 0.15f, -0.15f, -2.10f, 0.15f, -0.15f,
            -2.10f, -0.10f,  0.15f, -0.5f, -0.10f,  0.15f, -0.5f, 0.15f,  0.15f, -2.10f, 0.15f,  0.15f,
        };
        PhysicsWorld::HullPart armR;
        armR.mass = 20.f; armR.friction = 0.80f;
        armR.xyz = {
             0.5f, -0.10f, -0.15f,  2.10f, -0.10f, -0.15f,  2.10f, 0.15f, -0.15f,  0.5f, 0.15f, -0.15f,
             0.5f, -0.10f,  0.15f,  2.10f, -0.10f,  0.15f,  2.10f, 0.15f,  0.15f,  0.5f, 0.15f,  0.15f,
        };
        // Centered at x = +0.35 m -> right arm tip at x = +2.45 m (5 cm from the wall at x = +2.50 m).
        BodyId bot = w.addDynamicCompound({ch, armL, armR}, {0.35f, 0.30f, -4.0f}, 1.f, 0, 0, 0.f);
        RA2_REQUIRE_NE(bot, kInvalidBody);

        PhysicsWorld::HullPart whp;
        whp.mass = 12.f; whp.friction = 0.05f;
        whp.xyz = {
            -0.12f, -0.22f, -0.22f,  0.12f, -0.22f, -0.22f,  0.12f, 0.22f, -0.22f, -0.12f, 0.22f, -0.22f,
            -0.12f, -0.22f,  0.22f,  0.12f, -0.22f,  0.22f,  0.12f, 0.22f,  0.22f, -0.12f, 0.22f,  0.22f,
        };
        BodyId wl = w.addDynamicCompound({whp}, {-0.25f, 0.22f, -4.0f}, 1.f, 0, 1);
        BodyId wr = w.addDynamicCompound({whp}, { 0.95f, 0.22f, -4.0f}, 1.f, 0, 2);
        auto hl = w.addHinge(bot, wl, {-0.25f, 0.22f, -4.0f}, {1.f, 0.f, 0.f});
        auto hr = w.addHinge(bot, wr, { 0.95f, 0.22f, -4.0f}, {1.f, 0.f, 0.f});
        auto mwl = w.addMagicWheel(bot, wl, {-0.25f, 0.22f, -4.0f}, {1.f, 0.f, 0.f}, hl, 1.5f, true);
        auto mwr = w.addMagicWheel(bot, wr, { 0.95f, 0.22f, -4.0f}, {1.f, 0.f, 0.f}, hr, 1.5f, true);
        RA2_REQUIRE(mwl >= 0 && mwr >= 0);

        w.setWheelDrive(mwl, 600.f, 1.f);
        w.setWheelDrive(mwr, 600.f, 1.f);
        for (int i = 0; i < 360; ++i) w.advance(1.f / 240.f);

        const V3 pos = w.position(bot);
        const Quat4 q = w.orientation(bot);
        posX = pos.x;
        posZ = pos.z;
        yaw = std::atan2(2.f * (q.x * q.z + q.w * q.y), 1.f - 2.f * (q.x * q.x + q.y * q.y));
        RA2_CHECK_GT(posZ, -1.0f);          // slid forward > 3.0 m along the wall
        RA2_CHECK_LT(std::fabs(yaw), 0.25f); // did not violently yaw into the wall
    }

    // Part B: Horizontal static mesh floor friction stays high (|n.y| >= 0.45 is untouched by the wall cap).
    float floorSlideZ = 0.f;
    {
        PhysicsWorld w;
        const std::vector<float> v = {
            -10.f, 0.f, -10.f,  10.f, 0.f, -10.f,  10.f, 0.f, 10.f,  -10.f, 0.f, 10.f,
        };
        const std::vector<std::uint32_t> idx = {0, 3, 2, 0, 2, 1};
        RA2_REQUIRE_NE(w.addStaticMesh(v, idx), kInvalidBody);
        w.setGravity({0.f, -9.81f, 4.0f});  // 4.0 m/s^2 << 0.894*9.81 = 8.77, >> 0.18*9.81 = 1.77

        PhysicsWorld::HullPart bp;
        bp.mass = 20.f; bp.friction = 0.80f;
        bp.xyz = {
            -0.25f, -0.25f, -0.25f,  0.25f, -0.25f, -0.25f,  0.25f, 0.25f, -0.25f, -0.25f, 0.25f, -0.25f,
            -0.25f, -0.25f,  0.25f,  0.25f, -0.25f,  0.25f,  0.25f, 0.25f,  0.25f, -0.25f, 0.25f,  0.25f,
        };
        BodyId blk = w.addDynamicCompound({bp}, {0.f, 0.26f, 0.f}, 1.f, 0, 0, 0.f);
        RA2_REQUIRE_NE(blk, kInvalidBody);
        for (int i = 0; i < 120; ++i) w.advance(1.f / 240.f);
        floorSlideZ = w.position(blk).z;
        RA2_CHECK_LT(std::fabs(floorSlideZ), 0.05f);
    }

    ctx.setNote(fmtNote("z=%.2f (dz=%.2f) x=%.2f yaw=%.3f floorSlide=%.4f", posZ, posZ + 4.0f, posX, yaw, floorSlideZ));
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
        // 8-sided octagonal cylinder wheel (radius 0.20 m, width 0.20 m) so high-speed rolling doesn't vault on square corners.
        for (int k = 0; k < 8; ++k) {
            const float a = static_cast<float>(k) * (2.f * 3.14159265f / 8.f);
            const float wx = 0.20f * std::cos(a);
            const float wy = 0.20f * std::sin(a);
            whp.xyz.insert(whp.xyz.end(), {wx, wy, -0.1f, wx, wy, 0.1f});
        }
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

    float xRef = 0.f, sRef = 0.f, xLowRes = 0.f, sLowRes = 0.f, xHighRes = 0.f, sHighRes = 0.f;
    float xIce = 0.f, sIce = 0.f, xHigh = 0.f, sHigh = 0.f;
    evalWheel(1.0f, 0.20f, xRef, sRef);
    evalWheel(1.0f, 0.10f, xLowRes, sLowRes);
    evalWheel(1.0f, 1.00f, xHighRes, sHighRes);
    evalWheel(0.5f, 0.20f, xIce, sIce);
    evalWheel(2.3f, 0.20f, xHigh, sHigh);

    RA2_CHECK_GT(xRef, 2.0f);
    RA2_CHECK_GT(xLowRes, xRef * 1.05f);
    RA2_CHECK_GT(xHighRes, 0.40f);
    RA2_CHECK_LT(xHighRes, xRef * 0.55f);
    RA2_CHECK_GT(xHigh, xRef * 1.6f);
    RA2_CHECK_LT(xIce, xRef * 0.65f);
    RA2_CHECK_LT(sHigh, sIce * 0.5f);
    ctx.setNote(fmtNote("ref=%.2f lowRes=%.2f highRes=%.3f ice=%.2f high=%.2f stopRatio=%.3f/%.3f",
                        xRef, xLowRes, xHighRes, xIce, xHigh, sHigh, sIce));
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

RA2_TEST(physics, flat_battery_and_air_depletion, Unit) {
    // Part A: DSL 2.2/2.6 flat 1e12 battery stays at 100% power until empty, then shuts off cleanly at 0.
    float midElecScale = 0.f, midElecQ = 0.f, lowElecScale = 0.f, endElecQ = -1.f, endElecScale = -1.f;
    {
        PhysicsWorld w;
        w.addStaticBox({25.f, 0.5f, 25.f}, {0.f, -0.5f, 0.f});
        BodyId base = w.addDynamicBox({0.6f, 0.25f, 0.6f}, {0.f, 0.25f, 0.f}, 500.f);
        BodyId rotor = w.addDynamicBox({0.3f, 0.05f, 0.05f}, {0.f, 0.60f, 0.f}, 2.f);
        auto h = w.addHinge(base, rotor, {0.f, 0.60f, 0.f}, {0.f, 1.f, 0.f}, 0, 100.f);
        RA2_REQUIRE_GE(h, 0);

        w.setBotPowerSources(0, 200.f, 1e12f, 0.f, 0.f, true, false);
        w.setHingeMotor(h, 20.f, 200.f);

        for (int i = 0; i < 240; ++i) w.advance(1.f / 240.f);
        const auto pMid = w.botPowerStatus(0);
        midElecScale = pMid.elecScale;
        midElecQ = pMid.elecCharge;

        for (int i = 0; i < 216; ++i) w.advance(1.f / 240.f);
        const auto pLow = w.botPowerStatus(0);
        lowElecScale = pLow.elecScale;

        for (int i = 0; i < 48; ++i) w.advance(1.f / 240.f);
        const auto pEnd = w.botPowerStatus(0);
        endElecQ = pEnd.elecCharge;
        endElecScale = pEnd.elecScale;

        RA2_CHECK_GT(midElecScale, 0.999f);
        RA2_CHECK_NEAR(midElecQ, 100.f, 2.f);
        RA2_CHECK_GT(lowElecScale, 0.999f);
        RA2_CHECK_NEAR(endElecQ, 0.f, 1e-6f);
        RA2_CHECK_NEAR(endElecScale, 0.f, 1e-6f);
    }

    // Part B: Flat CO2 tanks — both rpu * dt > 1 (DSL 2.2 co2tank) and rpu * dt < 1 (DSL 2.6 co2tank2).
    auto runFlatAir = [&](float airMaxCharge, float airMaxOut, float& s1, float& s2, float& endQ, float& endS, bool& readyEnd) {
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
        BodyId wedge = mkBox({0.15f, 0.05f, 0.15f}, {0.45f, 0.30f, 0.f}, 2.f, 2);
        auto s = w.addSlider(base, wedge, {0.f, 1.f, 0.f}, 0.f, 0.4f, 0.f, 0, 0.f);
        auto piston = w.addBurstPiston(s, base, wedge, 0.4f, 12.f, 800.f, 4.f, 400.f, 0.05f, 0.30f, 0, 100.f);
        RA2_REQUIRE(s >= 0 && piston >= 0);

        w.setBotPowerSources(0, 0.f, 0.f, airMaxCharge, airMaxOut, false, true);

        auto fireAndSample = [&](float& outScale) {
            for (int i = 0; i < 300 && !w.burstPistonReady(piston); ++i) w.advance(1.f / 240.f);
            w.triggerBurstPiston(piston, true);
            w.advance(1.f / 240.f);
            outScale = w.botPowerStatus(0).airScale;
            for (int i = 0; i < 80; ++i) w.advance(1.f / 240.f);
        };

        float s3 = 0.f;
        fireAndSample(s1);
        fireAndSample(s2);
        fireAndSample(s3);
        for (int i = 0; i < 144; ++i) w.advance(1.f / 240.f);
        const auto pEnd = w.botPowerStatus(0);
        endQ = pEnd.airCharge;
        endS = pEnd.airScale;
        readyEnd = w.burstPistonReady(piston);
    };

    float a1s1 = 0.f, a1s2 = 0.f, a1q = -1.f, a1s = -1.f;
    float a2s1 = 0.f, a2s2 = 0.f, a2q = -1.f, a2s = -1.f;
    bool a1Ready = true, a2Ready = true;
    runFlatAir(60.f, 1e6f, a1s1, a1s2, a1q, a1s, a1Ready);
    runFlatAir(60.f, 5000.f, a2s1, a2s2, a2q, a2s, a2Ready);

    RA2_CHECK_GT(a1s1, 0.999f);
    RA2_CHECK_GT(a1s2, 0.999f);
    RA2_CHECK_NEAR(a1q, 0.f, 1e-6f);
    RA2_CHECK_NEAR(a1s, 0.f, 1e-6f);
    RA2_CHECK(!a1Ready);

    RA2_CHECK_GT(a2s1, 0.999f);
    RA2_CHECK_GT(a2s2, 0.999f);
    RA2_CHECK_NEAR(a2q, 0.f, 1e-6f);
    RA2_CHECK_NEAR(a2s, 0.f, 1e-6f);
    RA2_CHECK(!a2Ready);

    ctx.setNote(fmtNote("elec=%.3f(%.1f)->%.3f->%.1f/%.1f air1=%.3f/%.3f->%.1f air2=%.3f/%.3f->%.1f",
                        midElecScale, midElecQ, lowElecScale, endElecQ, endElecScale,
                        a1s1, a1s2, a1q, a2s1, a2s2, a2q));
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

RA2_TEST(physics, burst_total_active_window, Unit) {
    // Retail BurstMotor (0x00446810 / 0x00446670): 0.60 s timer runs from trigger across both swing and hold.
    PhysicsWorld w;
    w.setGravity({0.f, 0.f, 0.f});
    BodyId base = w.addStaticBox({0.8f, 0.35f, 0.8f}, {0.f, 0.35f, 0.f});
    BodyId arm = w.addDynamicBox({0.10f, 0.08f, 0.65f}, {0.f, 0.95f, 1.50f}, 30.f);
    auto hinge = w.addHinge(base, arm, {0.f, 0.95f, 0.85f}, {1.f, 0.f, 0.f});
    auto bm = w.addBurstMotor(hinge, base, arm, -2.0f, 10.f, 2000.f, 6.f, 2000.f, 0.60f);
    RA2_REQUIRE(hinge >= 0 && bm >= 0);

    w.triggerBurstMotor(bm, true);
    int holdStep = -1, retractStep = -1;
    for (int i = 1; i <= 240; ++i) {
        w.advance(PhysicsWorld::kStep);
        const auto st = w.burstMotorState(bm);
        if (holdStep < 0 && st == PhysicsWorld::BurstState::Holding) holdStep = i;
        if (retractStep < 0 && st == PhysicsWorld::BurstState::Retracting) retractStep = i;
    }
    const float holdTime = holdStep / 240.f;
    const float retractTime = retractStep / 240.f;
    RA2_CHECK_GT(holdStep, 20);           // swing took meaningful time (> 0.08 s)
    RA2_CHECK_NEAR(retractTime, 0.60f, 0.03f);  // NOT holdTime + 0.60 s
    ctx.setNote(fmtNote("hold=%.3fs retract=%.3fs", holdTime, retractTime));
}

RA2_TEST(physics, zero_power_burst_motor_flops_lifelessly, Unit) {
    // Zero-power BurstMotors (e.g. skirts_hinge.txt / UM_hinge.txt: burst = 0 0 0, power = 0 0)
    // must stay locked until triggered, then unlock and flop lifelessly under gravity with no retract/loop.
    PhysicsWorld w;
    BodyId base = w.addStaticBox({0.8f, 0.35f, 0.8f}, {0.f, 2.0f, 0.f});
    BodyId arm = w.addDynamicBox({0.10f, 0.08f, 0.65f}, {0.f, 2.0f, 1.50f}, 30.f);
    // Axis +X, arm extends toward +Z -> gravity (-Y) pulls +Z downward, rotating right-hand +angle around +X.
    auto hinge = w.addHinge(base, arm, {0.f, 2.0f, 0.85f}, {1.f, 0.f, 0.f});
    auto bm = w.addBurstMotor(hinge, base, arm, +1.4f, 0.f, 0.f, 0.f, 0.f, 0.60f);
    RA2_REQUIRE(hinge >= 0 && bm >= 0);

    // 1. Before firing: stays locked near 0.
    for (int i = 0; i < 60; ++i) w.advance(PhysicsWorld::kStep);
    const float lockedAng = w.hingeAngle(hinge);
    RA2_CHECK_LT(std::fabs(lockedAng), 0.03f);

    // 2. Fire once: unlocks and falls under gravity without powering or cycling Firing/Holding/Retracting.
    w.triggerBurstMotor(bm, true);
    bool everNonIdle = false;
    for (int i = 0; i < 240; ++i) {
        w.advance(PhysicsWorld::kStep);
        if (w.burstMotorState(bm) != PhysicsWorld::BurstState::Idle) everNonIdle = true;
    }
    const float flopAng = w.hingeAngle(hinge);
    RA2_CHECK(!everNonIdle);
    RA2_CHECK_GT(flopAng, 0.50f);
    RA2_CHECK_LE(flopAng, 1.45f);
    RA2_CHECK(w.burstMotorState(bm) == PhysicsWorld::BurstState::Idle);
    ctx.setNote(fmtNote("locked=%.4f flop=%.3f", lockedAng, flopAng));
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

namespace {

ra2::Vec3 gmfXformPt(const ra2::Mat4& m, const ra2::Vec3& v) {
    return {
        v.x * m.m[0][0] + v.y * m.m[1][0] + v.z * m.m[2][0] + m.m[3][0],
        v.x * m.m[0][1] + v.y * m.m[1][1] + v.z * m.m[2][1] + m.m[3][1],
        v.x * m.m[0][2] + v.y * m.m[1][2] + v.z * m.m[2][2] + m.m[3][2],
    };
}

float gmfMatMaxDiff(const ra2::Mat4& a, const ra2::Mat4& b) {
    float d = 0.f;
    for (int r = 0; r < 4; ++r) {
        for (int c = 0; c < 3; ++c) {
            d = std::max(d, std::fabs(a.m[r][c] - b.m[r][c]));
        }
    }
    return d;
}

const ra2::GmfObject* findGmfObj(const ra2::GmfModel& m, const std::string& name) {
    for (const auto& o : m.objects) {
        if ((o.type == 2 || o.type == 24) && iequals(o.name, name)) return &o;
    }
    return nullptr;
}

void gmfObjBounds(const ra2::GmfObject& o, const ra2::Mat4& tm, ra2::Vec3& outMin, ra2::Vec3& outMax) {
    outMin = {1e9f, 1e9f, 1e9f};
    outMax = {-1e9f, -1e9f, -1e9f};
    for (const auto& v : o.mesh.verts) {
        const ra2::Vec3 p = gmfXformPt(tm, v);
        outMin.x = std::min(outMin.x, p.x); outMin.y = std::min(outMin.y, p.y); outMin.z = std::min(outMin.z, p.z);
        outMax.x = std::max(outMax.x, p.x); outMax.y = std::max(outMax.y, p.y); outMax.z = std::max(outMax.z, p.z);
    }
}

bool matIsFinite(const ra2::Mat4& m) {
    for (int r = 0; r < 4; ++r)
        for (int c = 0; c < 4; ++c)
            if (!std::isfinite(m.m[r][c])) return false;
    return true;
}

}  // namespace

RA2_TEST(gmf, RigidBodyTransformAndUseDispUnit, Unit) {
    // 1. orthonormalizeRigid strips non-unit scale while preserving rotation & translation.
    {
        ra2::Mat4 scaled = ra2::rotationZ(0.75f) * ra2::translation({1.5f, -2.0f, 3.25f});
        scaled.m[0][0] *= 0.2f; scaled.m[0][1] *= 0.2f; scaled.m[0][2] *= 0.2f;
        scaled.m[1][0] *= 1.77f; scaled.m[1][1] *= 1.77f; scaled.m[1][2] *= 1.77f;
        scaled.m[2][0] *= 0.2f; scaled.m[2][1] *= 0.2f; scaled.m[2][2] *= 0.2f;
        const ra2::Mat4 rigid = ra2::orthonormalizeRigid(scaled);
        const ra2::Mat4 expected = ra2::rotationZ(0.75f) * ra2::translation({1.5f, -2.0f, 3.25f});
        RA2_CHECK_LT(gmfMatMaxDiff(rigid, expected), 1e-4f);
    }

    // 2. Root body Identity BODY.tm overrides stale scaled/rotated OBJ2.tm on display & geoproxy.
    ra2::GmfModel model;
    ra2::Mat4 stale;
    stale.m[0][0] = 0.f;  stale.m[0][1] = 0.2f; stale.m[0][2] = 0.f;
    stale.m[1][0] = -0.2f; stale.m[1][1] = 0.f; stale.m[1][2] = 0.f;
    stale.m[2][0] = 0.f;  stale.m[2][1] = 0.f;  stale.m[2][2] = 0.2f;
    stale.m[3][0] = 0.5f; stale.m[3][1] = -0.3f; stale.m[3][2] = 0.1f;

    ra2::GmfBodyTm root;
    root.name = "main_part";
    root.geoproxy = "main_col";
    root.shapeType = 3;
    root.isSubBody = false;
    root.tm = ra2::translation({0.f, 0.2f, 0.f});
    model.allBodies.push_back(root);

    ra2::GmfObject dispObj;
    dispObj.type = 2;
    dispObj.name = "main_part";
    dispObj.tm = stale;
    dispObj.localTm = stale;
    model.objects.push_back(dispObj);

    ra2::GmfObject colObj;
    colObj.type = 2;
    colObj.name = "main_col";
    colObj.tm = stale;
    colObj.localTm = stale;
    model.objects.push_back(colObj);

    // 3. Compound sub-body uses orthonormalized BODY.tm (stripping scale) and ignores stale OBJ2.tm
    //    (e.g. DSL 2.2 slapwheel.gmf / s3wheel.gmf where parent helper OBJ2 sits at the old offset).
    ra2::Mat4 subStale = ra2::rotationZ(0.5f) * ra2::translation({0.f, 0.f, 0.4f});
    for (int r = 0; r < 3; ++r)
        for (int c = 0; c < 3; ++c) subStale.m[r][c] *= 0.6f;
    ra2::GmfBodyTm subBody;
    subBody.name = "sub_part";
    subBody.isSubBody = true;
    subBody.tm = subStale;
    model.allBodies.push_back(subBody);
    ra2::GmfObject subObj;
    subObj.type = 2;
    subObj.name = "sub_part";
    subObj.tm = stale;
    subObj.localTm = stale;
    model.objects.push_back(subObj);

    // 4. Child visual sub-mesh composes localTm onto resolved parent transform.
    ra2::GmfObject childObj;
    childObj.type = 2;
    childObj.name = "main_trim";
    childObj.parent = "main_part";
    childObj.localTm = ra2::translation({0.1f, 0.f, 0.f});
    childObj.tm = childObj.localTm * stale;
    model.objects.push_back(childObj);

    // 5. Attachment point returns o.tm untouched.
    ra2::GmfObject ap;
    ap.type = 21;
    ap.name = "Point01";
    ap.tm = ra2::translation({0.3f, 0.4f, 0.5f});
    ap.localTm = ap.tm;
    model.objects.push_back(ap);

    // 6. useDisp / dispproxy hiding + shared display proxy guard.
    ra2::GmfBodyTm wBody;
    wBody.name = "wheel";
    wBody.useDisp = true;
    wBody.dispproxy = "wheel_display";
    wBody.isSubBody = true;
    model.allBodies.push_back(wBody);
    ra2::GmfObject wObj; wObj.type = 2; wObj.name = "wheel";
    ra2::GmfObject wdObj; wdObj.type = 2; wdObj.name = "wheel_display";
    model.objects.push_back(wObj);
    model.objects.push_back(wdObj);

    // Shared display proxy guard: if another body displays "shared_mesh", it must stay visible.
    ra2::GmfBodyTm sh1; sh1.name = "shared_mesh"; sh1.useDisp = true; sh1.dispproxy = "other_disp";
    ra2::GmfBodyTm sh2; sh2.name = "helper_body"; sh2.useDisp = true; sh2.dispproxy = "shared_mesh";
    model.allBodies.push_back(sh1);
    model.allBodies.push_back(sh2);
    ra2::GmfObject shObj; shObj.type = 2; shObj.name = "shared_mesh";
    model.objects.push_back(shObj);

    RA2_CHECK_LT(gmfMatMaxDiff(model.resolveObjectTm(model.objects[0]), root.tm), 1e-4f);
    RA2_CHECK_LT(gmfMatMaxDiff(model.resolveObjectTm(model.objects[1]), root.tm), 1e-4f);
    RA2_CHECK_LT(gmfMatMaxDiff(model.resolveObjectTm(model.objects[2]), ra2::orthonormalizeRigid(subStale)), 1e-4f);
    RA2_CHECK_LT(gmfMatMaxDiff(model.resolveObjectTm(model.objects[3]),
                               childObj.localTm * root.tm), 1e-4f);
    RA2_CHECK_LT(gmfMatMaxDiff(model.resolveObjectTm(model.objects[4]), ap.tm), 1e-4f);
    RA2_CHECK_MSG(model.isHiddenBodyCollisionMesh(model.objects[5]), "wheel should be hidden by dispproxy");
    RA2_CHECK_MSG(!model.isHiddenBodyCollisionMesh(model.objects[6]), "wheel_display should remain visible");
    RA2_CHECK_MSG(!model.isHiddenBodyCollisionMesh(model.objects[7]), "shared_mesh used as another body's dispproxy must remain visible");
}

RA2_TEST(gmf, StockGmfTransformParity, StockAssets) {
    namespace fs = std::filesystem;
    RA2_SKIP_IF(!ctx.env.hasStock(), "Stock install not present");
    const fs::path comp = ctx.env.stockRoot / "Components";
    RA2_SKIP_IF(!fs::is_directory(comp), "Stock Components directory missing");

    // spinmotor1.gmf: motor & axle match o.tm, axle rotated onto -Z toward Point03.
    {
        const ra2::GmfModel m = ra2::loadGmfFile((comp / "redbird" / "spinmotor1.gmf").string());
        const auto* motor = findGmfObj(m, "motor");
        const auto* axle = findGmfObj(m, "axle");
        RA2_CHECK_MSG(motor != nullptr && axle != nullptr, "spinmotor1 missing motor/axle");
        if (motor && axle) {
            RA2_CHECK_LT(gmfMatMaxDiff(m.resolveObjectTm(*motor), motor->tm), 1e-4f);
            RA2_CHECK_LT(gmfMatMaxDiff(m.resolveObjectTm(*axle), axle->tm), 1e-4f);
            ra2::Vec3 mn, mx;
            gmfObjBounds(*axle, m.resolveObjectTm(*axle), mn, mx);
            RA2_CHECK_LT(mn.z, -0.10f);
        }
    }

    // caster1.gmf: display matches o.tm; collision uses BODY.tm (y = +0.0218).
    {
        const ra2::GmfModel m = ra2::loadGmfFile((comp / "caster" / "caster1.gmf").string());
        const auto* disp = findGmfObj(m, "caster_display");
        const auto* col = findGmfObj(m, "caster_collision");
        RA2_CHECK_MSG(disp != nullptr && col != nullptr, "caster1 missing display/collision");
        if (disp && col) {
            RA2_CHECK_LT(gmfMatMaxDiff(m.resolveObjectTm(*disp), disp->tm), 1e-4f);
            const ra2::Mat4 colTm = m.resolveObjectTm(*col);
            RA2_CHECK_NEAR(colTm.m[3][1], 0.0218f, 1e-3f);
        }
    }

    // polespike1.gmf: display matches o.tm, collision uses BODY.tm (Identity).
    {
        const ra2::GmfModel m = ra2::loadGmfFile((comp / "polespike" / "polespike1.gmf").string());
        const auto* disp = findGmfObj(m, "pole_spike");
        const auto* col = findGmfObj(m, "pole_collision");
        RA2_CHECK_MSG(disp != nullptr && col != nullptr, "polespike1 missing display/collision");
        if (disp && col) {
            RA2_CHECK_LT(gmfMatMaxDiff(m.resolveObjectTm(*disp), disp->tm), 1e-4f);
            RA2_CHECK_LT(gmfMatMaxDiff(m.resolveObjectTm(*col), ra2::Mat4{}), 1e-4f);
        }
    }

    // extender6.gmf: visual & collision match o.tm (Y in [0..1.23]).
    {
        const ra2::GmfModel m = ra2::loadGmfFile((comp / "extender_round" / "extender6.gmf").string());
        const auto* disp = findGmfObj(m, "extender_round");
        const auto* col = findGmfObj(m, "extender_round_collision");
        RA2_CHECK_MSG(disp != nullptr && col != nullptr, "extender6 missing display/collision");
        if (disp && col) {
            RA2_CHECK_LT(gmfMatMaxDiff(m.resolveObjectTm(*disp), disp->tm), 1e-4f);
            RA2_CHECK_LT(gmfMatMaxDiff(m.resolveObjectTm(*col), col->tm), 1e-4f);
            ra2::Vec3 mn, mx;
            gmfObjBounds(*disp, m.resolveObjectTm(*disp), mn, mx);
            RA2_CHECK_NEAR(mn.y, 0.0f, 0.02f);
            RA2_CHECK_NEAR(mx.y, 1.23f, 0.02f);
        }
    }
}

RA2_TEST(gmf, DslScoutBotGmfTransforms, ModAssets) {
    namespace fs = std::filesystem;
    const fs::path dsl21 = ctx.env.repoRoot / "DSL 2.1";
    RA2_SKIP_IF(!fs::is_directory(dsl21), "DSL 2.1 directory not present");
    const fs::path comp = dsl21 / "Components";

    // multiextender01.gmf: full size upright (Z span > 0.12 m, not shrunk 0.20x).
    {
        const ra2::GmfModel m = ra2::loadGmfFile((comp / "multiextender" / "multiextender01.gmf").string());
        const auto* disp = findGmfObj(m, "multiextender");
        const auto* col = findGmfObj(m, "collision");
        RA2_CHECK_MSG(disp != nullptr && col != nullptr, "multiextender01 missing display/collision");
        if (disp && col) {
            ra2::Vec3 dmn, dmx, cmn, cmx;
            gmfObjBounds(*disp, m.resolveObjectTm(*disp), dmn, dmx);
            gmfObjBounds(*col, m.resolveObjectTm(*col), cmn, cmx);
            RA2_CHECK_GT(dmx.z - dmn.z, 0.12f);
            RA2_CHECK_GT(cmx.z - cmn.z, 0.10f);
        }
    }

    // ax2550.GMF: full flat size (X span > 0.20 m, Z span > 0.30 m, Y min > 0.10 m).
    {
        const ra2::GmfModel m = ra2::loadGmfFile((comp / "power" / "ax2550.GMF").string());
        const auto* disp = findGmfObj(m, "ax2550");
        const auto* col = findGmfObj(m, "collision");
        RA2_CHECK_MSG(disp != nullptr && col != nullptr, "ax2550 missing display/collision");
        if (disp && col) {
            ra2::Vec3 dmn, dmx, cmn, cmx;
            gmfObjBounds(*disp, m.resolveObjectTm(*disp), dmn, dmx);
            gmfObjBounds(*col, m.resolveObjectTm(*col), cmn, cmx);
            RA2_CHECK_GT(dmx.x - dmn.x, 0.20f);
            RA2_CHECK_GT(dmx.z - dmn.z, 0.30f);
            RA2_CHECK_GT(dmn.y, 0.10f);
            RA2_CHECK_GT(cmx.z - cmn.z, 0.25f);
        }
    }

    // vladwheel.gmf: wheel hidden by dispproxy, wheel_display visible with unit scale.
    {
        const ra2::GmfModel m = ra2::loadGmfFile((comp / "vladimp" / "vladwheel.gmf").string());
        const auto* wObj = findGmfObj(m, "wheel");
        const auto* wdObj = findGmfObj(m, "wheel_display");
        RA2_CHECK_MSG(wObj != nullptr && wdObj != nullptr, "vladwheel missing wheel/wheel_display");
        if (wObj && wdObj) {
            RA2_CHECK_MSG(m.isHiddenBodyCollisionMesh(*wObj), "vladwheel 'wheel' should be hidden");
            RA2_CHECK_MSG(!m.isHiddenBodyCollisionMesh(*wdObj), "vladwheel 'wheel_display' should be visible");
            const ra2::Mat4 wdTm = m.resolveObjectTm(*wdObj);
            const float sx = std::sqrt(wdTm.m[0][0] * wdTm.m[0][0] + wdTm.m[0][1] * wdTm.m[0][1] + wdTm.m[0][2] * wdTm.m[0][2]);
            RA2_CHECK_NEAR(sx, 1.0f, 1e-4f);
        }
    }

    // Assemble DSL 2.1 AI/Team0/Bot0.bot (Scout) and confirm key parts load with finite transforms.
    const fs::path scoutPath = dsl21 / "AI" / "Team0" / "Bot0.bot";
    RA2_SKIP_IF(!fs::is_regular_file(scoutPath), "DSL 2.1 Team0/Bot0.bot missing");
    ra2::ComponentCatalog cat;
    const fs::path cfzPath = dsl21 / "Components.cfz";
    if (fs::is_regular_file(cfzPath)) cat.loadCfz(cfzPath.string());
    cat.loadStatsDir(comp.string());
    const ra2::Bot bot = ra2::loadBotFile(scoutPath.string());
    const ra2::AssembledBot ab = ra2::assembleBot(bot, cat, comp.string());
    RA2_CHECK_GT(static_cast<int>(ab.parts.size()), 0);
    bool hasMulti = false, hasAx = false, hasVlad = false;
    for (const auto& p : ab.parts) {
        RA2_CHECK_MSG(matIsFinite(p.world), "non-finite part world transform in Scout");
        const std::string low = toLowerAscii(p.modelPath);
        if (low.find("multiextender01") != std::string::npos) hasMulti = true;
        if (low.find("ax2550") != std::string::npos) hasAx = true;
        if (low.find("vladwheel") != std::string::npos) hasVlad = true;
    }
    RA2_CHECK_MSG(hasMulti, "Scout missing multiextender01");
    RA2_CHECK_MSG(hasAx, "Scout missing ax2550");
    RA2_CHECK_MSG(hasVlad, "Scout missing vladwheel");
    ctx.setNote(fmtNote("scout='%s' parts=%zu warnings=%zu", bot.name.c_str(), ab.parts.size(), ab.warnings.size()));
}

RA2_TEST(gmf, DslSecondSentinelMotorMount, ModAssets) {
    namespace fs = std::filesystem;
    const fs::path dsl21 = ctx.env.repoRoot / "DSL 2.1";
    const fs::path bot2Path = dsl21 / "AI" / "Team0" / "Bot2.bot";
    RA2_SKIP_IF(!fs::is_regular_file(bot2Path), "DSL 2.1 Team0/Bot2.bot missing");
    const fs::path comp = dsl21 / "Components";

    ra2::ComponentCatalog cat;
    const fs::path cfzPath = dsl21 / "Components.cfz";
    if (fs::is_regular_file(cfzPath)) cat.loadCfz(cfzPath.string());
    cat.loadStatsDir(comp.string());
    const ra2::Bot bot = ra2::loadBotFile(bot2Path.string());
    const ra2::AssembledBot ab = ra2::assembleBot(bot, cat, comp.string());
    RA2_CHECK_GT(static_cast<int>(ab.parts.size()), 0);

    std::vector<float> motorMinX, motorMaxX, wheelX;
    for (const auto& p : ab.parts) {
        if (!p.model) continue;
        const std::string low = toLowerAscii(p.modelPath);
        if (low.find("npc-t64") != std::string::npos) {
            const auto* mObj = findGmfObj(*p.model, "motor");
            RA2_CHECK_MSG(mObj != nullptr, "npc-t64 missing motor mesh");
            if (mObj) {
                ra2::Vec3 mn, mx;
                gmfObjBounds(*mObj, p.objectWorld(*mObj), mn, mx);
                motorMinX.push_back(mn.x);
                motorMaxX.push_back(mx.x);
            }
        } else if (low.find("tazwheel") != std::string::npos) {
            wheelX.push_back(p.world.m[3][0]);
        }
    }

    RA2_CHECK_EQ(static_cast<int>(motorMinX.size()), 2);
    RA2_CHECK_EQ(static_cast<int>(wheelX.size()), 2);
    if (motorMinX.size() == 2) {
        // One motor strictly on left side (maxX < 0), one strictly on right side (minX > 0).
        std::vector<std::pair<float, float>> mb = {{motorMinX[0], motorMaxX[0]}, {motorMinX[1], motorMaxX[1]}};
        std::sort(mb.begin(), mb.end());
        RA2_CHECK_LT(mb[0].second, 0.0f);
        RA2_CHECK_GT(mb[1].first, 0.0f);
    }
    if (wheelX.size() == 2) {
        std::sort(wheelX.begin(), wheelX.end());
        RA2_CHECK_LT(wheelX[0], -0.66f);
        RA2_CHECK_GT(wheelX[1], 0.66f);
        RA2_CHECK_GT(wheelX[1] - wheelX[0], 1.35f);
        ctx.setNote(fmtNote("bot='%s' wheelX=[%.3f, %.3f] span=%.3f",
                            bot.name.c_str(), wheelX[0], wheelX[1], wheelX[1] - wheelX[0]));
    }
}

RA2_TEST(gmf, DslBiohazardBurstMotorArm, ModAssets) {
    namespace fs = std::filesystem;
    const fs::path dsl21 = ctx.env.repoRoot / "DSL 2.1";
    const fs::path bot4Path = dsl21 / "AI" / "Team0" / "Bot4.bot";
    RA2_SKIP_IF(!fs::is_regular_file(bot4Path), "DSL 2.1 Team0/Bot4.bot missing");
    const fs::path comp21 = dsl21 / "Components";

    ra2::ComponentCatalog cat21;
    const fs::path cfz21 = dsl21 / "Components.cfz";
    if (fs::is_regular_file(cfz21)) cat21.loadCfz(cfz21.string());
    cat21.loadStatsDir(comp21.string());
    const ra2::Bot bot21 = ra2::loadBotFile(bot4Path.string());
    const ra2::AssembledBot ab21 = ra2::assembleBot(bot21, cat21, comp21.string());

    bool foundArm21 = false;
    for (const auto& p : ab21.parts) {
        if (p.componentIndex == 4 && p.model) {
            foundArm21 = true;
            const auto& W = p.world.m;
            RA2_CHECK_GT(std::fabs(W[2][2]), 0.95f);
            RA2_CHECK_LT(std::fabs(W[2][0]), 0.10f);
            RA2_CHECK_GT(W[1][1], 0.95f);
            const auto* armObj = findGmfObj(*p.model, "bioarm2");
            RA2_CHECK_MSG(armObj != nullptr, "DSL 2.1 bioarm2 mesh missing");
            if (armObj) {
                ra2::Vec3 mn, mx;
                gmfObjBounds(*armObj, p.objectWorld(*armObj), mn, mx);
                const float spanX = mx.x - mn.x;
                const float spanZ = mx.z - mn.z;
                RA2_CHECK_GT(spanZ, 2.0f);
                RA2_CHECK_LT(spanX, 0.7f);
                ctx.setNote(fmtNote("dsl21 bioarm2 spanX=%.3f spanZ=%.3f W[1][1]=%.3f", spanX, spanZ, W[1][1]));
            }
        }
    }
    RA2_CHECK_MSG(foundArm21, "DSL 2.1 Biohazard missing component [4] bioarm2");

    // Also verify DSL 2.2 Reference Biohazard if installed.
    const fs::path dsl22 = ctx.env.repoRoot / "DSL 2.2 Reference";
    const fs::path bot22Path = dsl22 / "AI" / "Team3" / "Bot4.bot";
    if (fs::is_regular_file(bot22Path)) {
        const fs::path comp22 = dsl22 / "Components";
        ra2::ComponentCatalog cat22;
        const fs::path cfz22 = dsl22 / "Components.cfz";
        if (fs::is_regular_file(cfz22)) cat22.loadCfz(cfz22.string());
        cat22.loadStatsDir(comp22.string());
        const ra2::Bot bot22 = ra2::loadBotFile(bot22Path.string());
        const ra2::AssembledBot ab22 = ra2::assembleBot(bot22, cat22, comp22.string());

        bool foundArm22 = false, foundAxle22 = false;
        for (const auto& p : ab22.parts) {
            if (!p.model) continue;
            if (p.componentIndex == 33) {
                foundArm22 = true;
                const auto& W = p.world.m;
                RA2_CHECK_GT(std::fabs(W[2][2]), 0.95f);
                RA2_CHECK_GT(W[1][1], 0.95f);
            } else if (p.componentIndex == 35) {
                foundAxle22 = true;
                const auto& W = p.world.m;
                RA2_CHECK_GT(std::fabs(W[2][2]), 0.95f);
            }
        }
        RA2_CHECK_MSG(foundArm22, "DSL 2.2 Biohazard missing component [33] bioarm2");
        RA2_CHECK_MSG(foundAxle22, "DSL 2.2 Biohazard missing component [35] extenders_axle_sl");
    }
}

RA2_TEST(gmf, DslIrlPneuburstPoint08Orientation, ModAssets) {
    namespace fs = std::filesystem;
    const fs::path irl = ctx.env.repoRoot / "DSL-IRL 2.6";
    const fs::path avalonPath = irl / "AI" / "Team0" / "Bot1.bot";
    RA2_SKIP_IF(!fs::is_regular_file(avalonPath), "DSL-IRL 2.6 AI/Team0/Bot1.bot missing");
    const fs::path compDir = irl / "Components";

    ra2::ComponentCatalog cat;
    cat.loadAllCfz(irl.string());
    cat.loadStatsDir(compDir.string());

    const ra2::Bot avalon = ra2::loadBotFile(avalonPath.string());
    const ra2::AssembledBot ab = ra2::assembleBot(avalon, cat, compDir.string());

    bool found69 = false, found70 = false, found79 = false, found80 = false, found90 = false, found93 = false;
    ra2::Vec3 p69{}, p70{}, p79{}, p80{}, p90{}, p93{};
    for (const auto& p : ab.parts) {
        if (!p.model) continue;
        if (p.componentIndex == 69) {
            found69 = true;
            // S-40 length axis (row1) must run along world X (crossbar), not Y/Z.
            RA2_CHECK_GT(std::fabs(p.world.m[1][0]), 0.99f);
            p69 = {p.world.m[3][0], p.world.m[3][1], p.world.m[3][2]};
        } else if (p.componentIndex == 70) {
            found70 = true;
            RA2_CHECK_GT(std::fabs(p.world.m[1][0]), 0.99f);
            p70 = {p.world.m[3][0], p.world.m[3][1], p.world.m[3][2]};
        } else if (p.componentIndex == 79) {
            found79 = true;
            p79 = {p.world.m[3][0], p.world.m[3][1], p.world.m[3][2]};
        } else if (p.componentIndex == 80) {
            found80 = true;
            p80 = {p.world.m[3][0], p.world.m[3][1], p.world.m[3][2]};
        } else if (p.componentIndex == 90) {
            found90 = true;
            // Rear self-righting S-80 crossbar (row1) must run along world X.
            RA2_CHECK_GT(std::fabs(p.world.m[1][0]), 0.99f);
            p90 = {p.world.m[3][0], p.world.m[3][1], p.world.m[3][2]};
        } else if (p.componentIndex == 93) {
            found93 = true;
            p93 = {p.world.m[3][0], p.world.m[3][1], p.world.m[3][2]};
        }
    }
    RA2_CHECK_MSG(found69 && found70 && found79 && found80 && found90 && found93,
                  "Avalon missing [69]/[70]/[79]/[80]/[90]/[93]");
    // Flipper arms [69] and [70] must match symmetrically in Y and Z.
    RA2_CHECK_NEAR(p69.y, p70.y, 0.005f);
    RA2_CHECK_NEAR(p69.z, p70.z, 0.005f);
    // Front scoop plates [79] and [80] must be symmetric, forward, and low (not flipped back/up).
    RA2_CHECK_NEAR(p79.y, p80.y, 0.005f);
    RA2_CHECK_NEAR(p79.z, p80.z, 0.005f);
    RA2_CHECK_LT(p79.z, -0.65f);
    RA2_CHECK_LT(p79.y, 0.20f);
    // Rear self-righting outer bar [93] must rest forward over the top deck (not flipped back/down).
    RA2_CHECK_LT(p93.z, -0.15f);
    RA2_CHECK_GT(p93.y, 0.35f);

    ctx.setNote(fmtNote("avalon p69=(%.3f %.3f %.3f) p70=(%.3f %.3f %.3f) p79=(%.3f %.3f %.3f) p90=(%.3f %.3f %.3f) p93=(%.3f %.3f %.3f)",
                        p69.x, p69.y, p69.z, p70.x, p70.y, p70.z,
                        p79.x, p79.y, p79.z, p90.x, p90.y, p90.z, p93.x, p93.y, p93.z));
}

RA2_TEST(gmf, DslIrlAfterShockDslCfzComponents, ModAssets) {
    namespace fs = std::filesystem;
    const fs::path irl = ctx.env.repoRoot / "DSL-IRL 2.6";
    const fs::path aftershockPath = irl / "AI" / "Team5" / "Bot0.bot";
    RA2_SKIP_IF(!fs::is_regular_file(aftershockPath), "DSL-IRL 2.6 AI/Team5/Bot0.bot missing");
    const fs::path compDir = irl / "Components";

    ra2::ComponentCatalog cat;
    RA2_CHECK_GE(cat.loadAllCfz(irl.string()), static_cast<size_t>(1));
    cat.loadStatsDir(compDir.string());

    for (const char* name : {"Components\\aftershock1.txt", "Components\\aftershock2.txt",
                             "Components\\aftershock3.txt", "Components\\aftershock4.txt"}) {
        RA2_CHECK_MSG(!cat.modelFor(name).empty(), std::string("missing model mapping for ") + name);
    }

    const ra2::Bot aftershock = ra2::loadBotFile(aftershockPath.string());
    const ra2::AssembledBot ab = ra2::assembleBot(aftershock, cat, compDir.string());
    RA2_CHECK_MSG(ab.warnings.empty(), ab.warnings.empty() ? "" : ab.warnings.front());

    bool found73 = false, found74 = false, found94 = false, found95 = false, found96 = false, found97 = false;
    float minY = 1e9f;
    for (const auto& p : ab.parts) {
        if (!p.model) continue;
        if (p.componentIndex == 73) found73 = true;
        else if (p.componentIndex == 74) found74 = true;
        else if (p.componentIndex == 94) found94 = true;
        else if (p.componentIndex == 95) found95 = true;
        else if (p.componentIndex == 96) found96 = true;
        else if (p.componentIndex == 97) found97 = true;
        minY = std::min(minY, p.world.m[3][1]);
        RA2_CHECK_GT(p.world.m[3][1], -0.15f);
    }
    RA2_CHECK_MSG(found73 && found74 && found94 && found95 && found96 && found97,
                  "AfterShock missing one of [73],[74],[94],[95],[96],[97]");

    // Also verify Team16/Bot0 (Hu Tao) resolves its DSL.cfz custom components cleanly.
    const fs::path huTaoPath = irl / "AI" / "Team16" / "Bot0.bot";
    size_t huTaoWarnings = 0;
    if (fs::is_regular_file(huTaoPath)) {
        const ra2::Bot huTao = ra2::loadBotFile(huTaoPath.string());
        const ra2::AssembledBot hb = ra2::assembleBot(huTao, cat, compDir.string());
        huTaoWarnings = hb.warnings.size();
        RA2_CHECK_MSG(hb.warnings.empty(), hb.warnings.empty() ? "" : hb.warnings.front());
    }

    ctx.setNote(fmtNote("aftershock parts=%zu warnings=%zu minY=%.3f hutao_warnings=%zu",
                        ab.parts.size(), ab.warnings.size(), minY, huTaoWarnings));
}

RA2_TEST(gmf, DslIrlChildPosQuatOffsets, ModAssets) {
    namespace fs = std::filesystem;
    const fs::path irl = ctx.env.repoRoot / "DSL-IRL 2.6";
    const fs::path botPath = irl / "AI" / "Team9" / "Bot1.bot";
    RA2_SKIP_IF(!fs::is_regular_file(botPath), "DSL-IRL 2.6 AI/Team9/Bot1.bot missing");
    const fs::path compDir = irl / "Components";

    ra2::ComponentCatalog cat;
    RA2_CHECK_GE(cat.loadAllCfz(irl.string()), static_cast<size_t>(1));
    cat.loadStatsDir(compDir.string());

    const ra2::Bot bot = ra2::loadBotFile(botPath.string());
    const ra2::AssembledBot ab = ra2::assembleBot(bot, cat, compDir.string());
    RA2_CHECK_MSG(ab.warnings.empty(), ab.warnings.empty() ? "" : ab.warnings.front());
    RA2_CHECK_EQ(ab.parts.size(), static_cast<size_t>(160));

    bool f56 = false, f57 = false, f70 = false, f76 = false, f97 = false, f98 = false;
    ra2::Vec3 p56{}, p57{}, p70{}, p76{}, p97{}, p98{};
    float maxAbsX = 0.f, maxZ = -1e9f;
    for (const auto& p : ab.parts) {
        if (!p.model) continue;
        const ra2::Vec3 t{p.world.m[3][0], p.world.m[3][1], p.world.m[3][2]};
        maxAbsX = std::max(maxAbsX, std::fabs(t.x));
        maxZ = std::max(maxZ, t.z);
        if (p.componentIndex == 56) { f56 = true; p56 = t; }
        else if (p.componentIndex == 57) { f57 = true; p57 = t; }
        else if (p.componentIndex == 70) { f70 = true; p70 = t; }
        else if (p.componentIndex == 76) { f76 = true; p76 = t; }
        else if (p.componentIndex == 97) { f97 = true; p97 = t; }
        else if (p.componentIndex == 98) { f98 = true; p98 = t; }
    }
    RA2_CHECK_MSG(f56 && f57 && f70 && f76 && f97 && f98,
                  "4-bar connection missing one of [56],[57],[70],[76],[97],[98]");
    // Rear upper burst motors [70]/[76] must sit inside the rear hull (not hanging at z=+0.678).
    RA2_CHECK_LT(p70.z, 0.20f);
    RA2_CHECK_LT(p76.z, 0.20f);
    RA2_CHECK_NEAR(p70.z, p76.z, 0.01f);
    RA2_CHECK_NEAR(p70.x, -p76.x, 0.01f);
    // Side extender assemblies [56]/[57] must be pulled inward.
    RA2_CHECK_LT(std::fabs(p56.x), 0.85f);
    RA2_CHECK_LT(std::fabs(p57.x), 0.85f);
    RA2_CHECK_LT(maxAbsX, 0.95f);
    RA2_CHECK_LT(maxZ, 0.45f);
    // Flipper wedge tips [97]/[98] must reach forward near the front wedge (not stuck at z=-0.664).
    RA2_CHECK_LT(p97.z, -1.15f);
    RA2_CHECK_LT(p98.z, -1.15f);

    // Also verify Kanna (non-identity child quat + pos on wheel [8]) assembles cleanly with symmetric wheels.
    const fs::path kannaPath = irl / "AI" / "Team16" / "Bot4.bot";
    float k7x = 0.f, k8x = 0.f;
    if (fs::is_regular_file(kannaPath)) {
        const ra2::Bot kanna = ra2::loadBotFile(kannaPath.string());
        const ra2::AssembledBot kb = ra2::assembleBot(kanna, cat, compDir.string());
        RA2_CHECK_MSG(kb.warnings.empty(), kb.warnings.empty() ? "" : kb.warnings.front());
        bool fk7 = false, fk8 = false;
        for (const auto& p : kb.parts) {
            if (p.componentIndex == 7) { fk7 = true; k7x = p.world.m[3][0]; }
            else if (p.componentIndex == 8) { fk8 = true; k8x = p.world.m[3][0]; }
        }
        RA2_CHECK_MSG(fk7 && fk8, "Kanna missing wheel [7] or [8]");
        RA2_CHECK_NEAR(std::fabs(k7x), std::fabs(k8x), 0.01f);
    }

    ctx.setNote(fmtNote("4bar p70=(%.3f %.3f %.3f) p56x=%.3f p97z=%.3f maxAbsX=%.3f maxZ=%.3f kanna=(%.3f, %.3f)",
                        p70.x, p70.y, p70.z, p56.x, p97.z, maxAbsX, maxZ, k7x, k8x));
}

RA2_TEST(gmf, DslGrogShellPanelAttachments, ModAssets) {
    namespace fs = std::filesystem;
    const fs::path dsl21 = ctx.env.repoRoot / "DSL 2.1";
    const fs::path grogPath = dsl21 / "AI" / "Team1" / "Bot2.bot";
    RA2_SKIP_IF(!fs::is_regular_file(grogPath), "DSL 2.1 Team1/Bot2.bot missing");
    const fs::path comp = dsl21 / "Components";

    ra2::ComponentCatalog cat;
    const fs::path cfzPath = dsl21 / "Components.cfz";
    if (fs::is_regular_file(cfzPath)) cat.loadCfz(cfzPath.string());
    cat.loadStatsDir(comp.string());
    const ra2::Bot bot = ra2::loadBotFile(grogPath.string());
    const ra2::AssembledBot ab = ra2::assembleBot(bot, cat, comp.string());

    const int expectedComps[] = {27, 28, 29, 30, 37, 38};
    int foundCount = 0;
    float minYAll = 1e9f;
    float minRadialAll = 1e9f;
    for (const auto& p : ab.parts) {
        if (!p.model) continue;
        bool isTarget = false;
        for (int id : expectedComps) {
            if (p.componentIndex == id) { isTarget = true; break; }
        }
        if (!isTarget) continue;
        ++foundCount;
        float minY = 1e9f, maxR = 0.f;
        for (const auto& o : p.model->objects) {
            if ((o.type != 2 && o.type != 24) || p.model->isHiddenBodyCollisionMesh(o)) continue;
            ra2::Vec3 mn, mx;
            gmfObjBounds(o, p.objectWorld(o), mn, mx);
            minY = std::min(minY, mn.y);
            const float xs[2] = {mn.x, mx.x};
            const float zs[2] = {mn.z, mx.z};
            for (float x : xs) {
                for (float z : zs) {
                    maxR = std::max(maxR, std::sqrt(x * x + z * z));
                }
            }
        }
        minYAll = std::min(minYAll, minY);
        minRadialAll = std::min(minRadialAll, maxR);
        RA2_CHECK_GT(minY, 0.0f);
        RA2_CHECK_GT(maxR, 1.05f);
    }
    RA2_CHECK_EQ(foundCount, 6);
    ctx.setNote(fmtNote("grog side weapons=%d minY=%.3f minMaxR=%.3f", foundCount, minYAll, minRadialAll));
}

RA2_TEST(gmf, DslCompoundWheelMountOffset, ModAssets) {
    namespace fs = std::filesystem;
    const fs::path dsl21 = ctx.env.repoRoot / "DSL 2.1";
    RA2_SKIP_IF(!fs::is_directory(dsl21), "DSL 2.1 directory not present");
    const fs::path comp = dsl21 / "Components";

    ra2::ComponentCatalog cat;
    const fs::path cfzPath = dsl21 / "Components.cfz";
    if (fs::is_regular_file(cfzPath)) cat.loadCfz(cfzPath.string());
    cat.loadStatsDir(comp.string());

    auto objXBounds = [](const ra2::PlacedPart& p, const std::string& objName, float& minX, float& maxX) -> bool {
        if (!p.model) return false;
        const auto* o = findGmfObj(*p.model, objName);
        if (!o) return false;
        ra2::Vec3 mn, mx;
        gmfObjBounds(*o, p.objectWorld(*o), mn, mx);
        minX = mn.x;
        maxX = mx.x;
        return true;
    };

    // 1. S3 (AI/Team7/Bot3.bot): both s3wheel.gmf wheel_display meshes sit snug against s3.gmf.
    {
        const fs::path botPath = dsl21 / "AI" / "Team7" / "Bot3.bot";
        RA2_SKIP_IF(!fs::is_regular_file(botPath), "DSL 2.1 Team7/Bot3.bot missing");
        const ra2::Bot bot = ra2::loadBotFile(botPath.string());
        const ra2::AssembledBot ab = ra2::assembleBot(bot, cat, comp.string());
        float bodyMinX = 1e9f, bodyMaxX = -1e9f;
        bool hasBody = false;
        std::vector<std::pair<float, float>> wheels;
        for (const auto& p : ab.parts) {
            if (!p.model) continue;
            const std::string low = toLowerAscii(p.modelPath);
            float mnX = 0.f, mxX = 0.f;
            if (low.find("s3.gmf") != std::string::npos && objXBounds(p, "s3", mnX, mxX)) {
                bodyMinX = std::min(bodyMinX, mnX);
                bodyMaxX = std::max(bodyMaxX, mxX);
                hasBody = true;
            } else if (low.find("s3wheel.gmf") != std::string::npos && objXBounds(p, "wheel_display", mnX, mxX)) {
                wheels.push_back({mnX, mxX});
            }
        }
        RA2_CHECK_MSG(hasBody, "S3 missing s3.gmf");
        RA2_CHECK_EQ(static_cast<int>(wheels.size()), 2);
        if (hasBody && wheels.size() == 2) {
            std::sort(wheels.begin(), wheels.end());
            const float leftGap = std::fabs(bodyMinX - wheels[0].second);
            const float rightGap = std::fabs(wheels[1].first - bodyMaxX);
            const float maxAbsX = std::max(std::fabs(wheels[0].first), std::fabs(wheels[1].second));
            RA2_CHECK_LT(leftGap, 0.12f);
            RA2_CHECK_LT(rightGap, 0.12f);
            RA2_CHECK_LT(maxAbsX, 1.25f);
        }
    }

    // 2. SlapHappy (AI/Team6/Bot3.bot): both slapwheel.gmf wheel_display meshes sit close to chassis.
    {
        const fs::path botPath = dsl21 / "AI" / "Team6" / "Bot3.bot";
        RA2_SKIP_IF(!fs::is_regular_file(botPath), "DSL 2.1 Team6/Bot3.bot missing");
        const ra2::Bot bot = ra2::loadBotFile(botPath.string());
        const ra2::AssembledBot ab = ra2::assembleBot(bot, cat, comp.string());
        int wheelCount = 0;
        float maxAbsX = 0.f;
        for (const auto& p : ab.parts) {
            if (!p.model) continue;
            const std::string low = toLowerAscii(p.modelPath);
            float mnX = 0.f, mxX = 0.f;
            if (low.find("slapwheel.gmf") != std::string::npos && objXBounds(p, "wheel_display", mnX, mxX)) {
                ++wheelCount;
                maxAbsX = std::max(maxAbsX, std::max(std::fabs(mnX), std::fabs(mxX)));
            }
        }
        RA2_CHECK_EQ(wheelCount, 2);
        RA2_CHECK_LT(maxAbsX, 1.05f);
    }

    // 3. Growler (AI/Team11/Bot3.bot): all 4 growlerwheel.gmf meshes sit tucked close to growlerwheelframe.
    {
        const fs::path botPath = dsl21 / "AI" / "Team11" / "Bot3.bot";
        RA2_SKIP_IF(!fs::is_regular_file(botPath), "DSL 2.1 Team11/Bot3.bot missing");
        const ra2::Bot bot = ra2::loadBotFile(botPath.string());
        const ra2::AssembledBot ab = ra2::assembleBot(bot, cat, comp.string());
        bool hasFrame = false;
        int wheelCount = 0;
        float maxAbsX = 0.f;
        for (const auto& p : ab.parts) {
            if (!p.model) continue;
            const std::string low = toLowerAscii(p.modelPath);
            float mnX = 0.f, mxX = 0.f;
            if (low.find("growlerwheelframe.gmf") != std::string::npos &&
                objXBounds(p, "growlerwheelframe", mnX, mxX)) {
                hasFrame = true;
            } else if (low.find("growlerwheel.gmf") != std::string::npos &&
                       objXBounds(p, "wheel_display", mnX, mxX)) {
                ++wheelCount;
                maxAbsX = std::max(maxAbsX, std::max(std::fabs(mnX), std::fabs(mxX)));
            }
        }
        RA2_CHECK_MSG(hasFrame, "Growler missing growlerwheelframe.gmf");
        RA2_CHECK_EQ(wheelCount, 4);
        RA2_CHECK_LT(maxAbsX, 0.90f);
    }

    // 4. Ronin (AI/Team3/Bot5.bot): all roninwheel.gmf meshes sit tucked inside tread assembly.
    {
        const fs::path botPath = dsl21 / "AI" / "Team3" / "Bot5.bot";
        RA2_SKIP_IF(!fs::is_regular_file(botPath), "DSL 2.1 Team3/Bot5.bot missing");
        const ra2::Bot bot = ra2::loadBotFile(botPath.string());
        const ra2::AssembledBot ab = ra2::assembleBot(bot, cat, comp.string());
        int wheelCount = 0;
        float maxAbsX = 0.f;
        for (const auto& p : ab.parts) {
            if (!p.model) continue;
            const std::string low = toLowerAscii(p.modelPath);
            float mnX = 0.f, mxX = 0.f;
            if (low.find("roninwheel.gmf") != std::string::npos && objXBounds(p, "wheel_display", mnX, mxX)) {
                ++wheelCount;
                maxAbsX = std::max(maxAbsX, std::max(std::fabs(mnX), std::fabs(mxX)));
            }
        }
        RA2_CHECK_GT(wheelCount, 0);
        RA2_CHECK_LT(maxAbsX, 1.25f);
    }

    // 5. The Stuff of Champions (Team14/Bot4) & WreckTangle 2 (Team14/Bot5): finite transforms and tucked wheels.
    const fs::path comboBots[] = {
        dsl21 / "AI" / "Team14" / "Bot4.bot",
        dsl21 / "AI" / "Team14" / "Bot5.bot",
    };
    int comboWheels = 0;
    for (const fs::path& botPath : comboBots) {
        if (!fs::is_regular_file(botPath)) continue;
        const ra2::Bot bot = ra2::loadBotFile(botPath.string());
        const ra2::AssembledBot ab = ra2::assembleBot(bot, cat, comp.string());
        RA2_CHECK_GT(static_cast<int>(ab.parts.size()), 0);
        for (const auto& p : ab.parts) {
            RA2_CHECK_MSG(matIsFinite(p.world), "non-finite part world transform in combo bot");
            if (!p.model) continue;
            const std::string low = toLowerAscii(p.modelPath);
            if (low.find("s3wheel.gmf") != std::string::npos ||
                low.find("slapwheel.gmf") != std::string::npos ||
                low.find("growlerwheel.gmf") != std::string::npos) {
                ++comboWheels;
                float mnX = 0.f, mxX = 0.f;
                if (objXBounds(p, "wheel_display", mnX, mxX)) {
                    RA2_CHECK_LT(std::max(std::fabs(mnX), std::fabs(mxX)), 2.15f);
                }
            }
        }
    }
    RA2_CHECK_GT(comboWheels, 0);

    // 6. DSL 2.2 Reference regression check: recentered slapwheel.gmf / s3wheel.gmf must ignore
    //    the stale OBJ2 wheel_rbodies offset (-0.421 / -0.439 m).
    int dsl22Checked = 0;
    const fs::path dsl22 = ctx.env.repoRoot / "DSL 2.2 Reference";
    if (fs::is_directory(dsl22)) {
        const fs::path comp22 = dsl22 / "Components";
        ra2::ComponentCatalog cat22;
        const fs::path cfz22 = dsl22 / "Components.cfz";
        if (fs::is_regular_file(cfz22)) cat22.loadCfz(cfz22.string());
        cat22.loadStatsDir(comp22.string());

        // Slap Happy (DSL 2.2 AI/Team6/Bot4.bot)
        const fs::path slapPath = dsl22 / "AI" / "Team6" / "Bot4.bot";
        if (fs::is_regular_file(slapPath)) {
            const ra2::Bot bot = ra2::loadBotFile(slapPath.string());
            const ra2::AssembledBot ab = ra2::assembleBot(bot, cat22, comp22.string());
            int wheelCount = 0;
            float maxAbsX = 0.f;
            for (const auto& p : ab.parts) {
                if (!p.model) continue;
                const std::string low = toLowerAscii(p.modelPath);
                float mnX = 0.f, mxX = 0.f;
                if (low.find("slapwheel.gmf") != std::string::npos && objXBounds(p, "wheel_display", mnX, mxX)) {
                    ++wheelCount;
                    maxAbsX = std::max(maxAbsX, std::max(std::fabs(mnX), std::fabs(mxX)));
                }
            }
            RA2_CHECK_EQ(wheelCount, 2);
            RA2_CHECK_LT(maxAbsX, 1.05f);
            dsl22Checked += wheelCount;
        }

        // The Stuff of Champions (DSL 2.2 AI/Team14/Bot4.bot)
        const fs::path stuffPath = dsl22 / "AI" / "Team14" / "Bot4.bot";
        if (fs::is_regular_file(stuffPath)) {
            const ra2::Bot bot = ra2::loadBotFile(stuffPath.string());
            const ra2::AssembledBot ab = ra2::assembleBot(bot, cat22, comp22.string());
            int slapCount = 0, s3Count = 0;
            float slapMaxAbsX = 0.f, s3MaxAbsX = 0.f;
            for (const auto& p : ab.parts) {
                if (!p.model) continue;
                const std::string low = toLowerAscii(p.modelPath);
                float mnX = 0.f, mxX = 0.f;
                if (low.find("slapwheel.gmf") != std::string::npos && objXBounds(p, "wheel_display", mnX, mxX)) {
                    ++slapCount;
                    slapMaxAbsX = std::max(slapMaxAbsX, std::max(std::fabs(mnX), std::fabs(mxX)));
                } else if (low.find("s3wheel.gmf") != std::string::npos && objXBounds(p, "wheel_display", mnX, mxX)) {
                    ++s3Count;
                    s3MaxAbsX = std::max(s3MaxAbsX, std::max(std::fabs(mnX), std::fabs(mxX)));
                }
            }
            RA2_CHECK_EQ(slapCount, 1);
            RA2_CHECK_EQ(s3Count, 1);
            RA2_CHECK_LT(slapMaxAbsX, 1.12f);
            RA2_CHECK_LT(s3MaxAbsX, 1.05f);
            dsl22Checked += slapCount + s3Count;
        }
    }
    ctx.setNote(fmtNote("compound wheels verified; comboWheels=%d dsl22=%d", comboWheels, dsl22Checked));
}

RA2_TEST(gmf, DslSirKillalotEarlyEofCenter, ModAssets) {
    namespace fs = std::filesystem;
    const fs::path dsl21 = ctx.env.repoRoot / "DSL 2.1";
    const fs::path botPath = dsl21 / "AI" / "Team8" / "Bot5.bot";
    RA2_SKIP_IF(!fs::is_regular_file(botPath), "DSL 2.1 Team8/Bot5.bot missing");
    const fs::path comp = dsl21 / "Components";

    // 1. sircenter.GMF declares 14 objects in GM_ObjectList but stops cleanly at EOF after 13.
    const ra2::GmfModel center = ra2::loadGmfFile((comp / "sirkillalot" / "sircenter.GMF").string());
    RA2_CHECK_MSG(findGmfObj(center, "sircenter") != nullptr, "sircenter mesh missing");
    RA2_CHECK_MSG(findGmfObj(center, "collision") != nullptr, "sircenter collision mesh missing");
    int apCount = 0;
    for (const auto& o : center.objects) {
        if (o.type == 21) ++apCount;
    }
    RA2_CHECK_GE(apCount, 9);
    for (int id = 1; id <= 9; ++id) {
        const auto* ap = center.attachPoint(id);
        RA2_CHECK_MSG(ap != nullptr && ap->attachId == id, "sircenter missing attach point");
    }
    RA2_CHECK_EQ(static_cast<int>(center.allBodies.size()), 1);
    if (!center.allBodies.empty()) {
        RA2_CHECK_EQ(toLowerAscii(center.allBodies[0].name), std::string("sircenter"));
    }

    // 2. Assemble Sir Killalot (AI/Team8/Bot5.bot) with zero warnings and upright geometry.
    ra2::ComponentCatalog cat;
    const fs::path cfzPath = dsl21 / "Components.cfz";
    if (fs::is_regular_file(cfzPath)) cat.loadCfz(cfzPath.string());
    cat.loadStatsDir(comp.string());
    const ra2::Bot bot = ra2::loadBotFile(botPath.string());
    const ra2::AssembledBot ab = ra2::assembleBot(bot, cat, comp.string());
    RA2_CHECK_MSG(ab.warnings.empty(), "Sir Killalot assembled with warnings");
    RA2_CHECK_EQ(static_cast<int>(ab.parts.size()), static_cast<int>(bot.components.size()));

    bool hasCenter = false, hasHead = false, hasFrame = false;
    float headMaxY = -1e9f, frameMinY = 1e9f;
    for (const auto& p : ab.parts) {
        RA2_CHECK_MSG(matIsFinite(p.world), "non-finite part world transform in Sir Killalot");
        if (p.componentIndex == 2) {
            hasCenter = (p.model != nullptr);
        }
        if (!p.model) continue;
        const std::string low = toLowerAscii(p.modelPath);
        if (low.find("sirhead.gmf") != std::string::npos) {
            if (const auto* o = findGmfObj(*p.model, "sirhead")) {
                ra2::Vec3 mn, mx;
                gmfObjBounds(*o, p.objectWorld(*o), mn, mx);
                headMaxY = mx.y;
                hasHead = true;
            }
        } else if (low.find("sirframe.gmf") != std::string::npos) {
            if (const auto* o = findGmfObj(*p.model, "sirframe")) {
                ra2::Vec3 mn, mx;
                gmfObjBounds(*o, p.objectWorld(*o), mn, mx);
                frameMinY = mn.y;
                hasFrame = true;
            }
        }
    }
    RA2_CHECK_MSG(hasCenter, "Sir Killalot [2] sircenter has null model");
    RA2_CHECK_MSG(hasHead, "Sir Killalot missing sirhead");
    RA2_CHECK_MSG(hasFrame, "Sir Killalot missing sirframe");
    RA2_CHECK_GT(headMaxY, 0.6f);
    RA2_CHECK_GT(frameMinY, -0.15f);
    ctx.setNote(fmtNote("sirk headMaxY=%.3f frameMinY=%.3f warnings=%zu", headMaxY, frameMinY, ab.warnings.size()));
}

RA2_TEST(physics, LimitedHingeHighGainStability, Unit) {
    PhysicsWorld w;
    w.addStaticBox({50.f, 0.5f, 50.f}, {0.f, -0.5f, 0.f});
    PhysicsWorld::HullPart ch;
    ch.mass = 120.f; ch.friction = 0.5f;
    ch.xyz = {
        -0.6f, -0.25f, -0.5f,  0.6f, -0.25f, -0.5f,  0.6f, 0.25f, -0.5f,  -0.6f, 0.25f, -0.5f,
        -0.6f, -0.25f,  0.5f,  0.6f, -0.25f,  0.5f,  0.6f, 0.25f,  0.5f,  -0.6f, 0.25f,  0.5f,
    };
    PhysicsWorld::HullPart arm;
    arm.mass = 15.f; arm.friction = 0.3f;
    arm.xyz = {
        -0.08f, 0.25f, -0.08f,  0.08f, 0.25f, -0.08f,  0.08f, 1.05f, -0.08f,  -0.08f, 1.05f, -0.08f,
        -0.08f, 0.25f,  0.08f,  0.08f, 0.25f,  0.08f,  0.08f, 1.05f,  0.08f,  -0.08f, 1.05f,  0.08f,
    };
    const V3 org{0.f, 0.30f, 0.f};
    const BodyId chassis = w.addDynamicCompound({ch}, org, 1.f, 0, 0);
    const BodyId hammer = w.addDynamicCompound({arm}, org, 1.f, 0, 1);
    const auto h = w.addHinge(chassis, hammer, {0.f, 0.55f, 0.f}, {1.f, 0.f, 0.f}, 0, 0.f,
                              true, -1.745f, 1.745f, 0.f);
    RA2_REQUIRE_GE(h, 0);

    // Oscillate with extreme DSL betaburst2/hammermotorinv/okmotor settings (150 rad/s, 3.08e11 N*m).
    float minAng = 1e9f, maxAng = -1e9f, maxAbsAng = 0.f;
    float maxY = -1e9f, maxSpd = 0.f;
    bool allFinite = true;
    for (int i = 0; i < 180; ++i) {
        const float t = static_cast<float>(i) / 60.f;
        const int phase = static_cast<int>(t / 0.35f) % 2;
        const float dir = (phase == 0) ? 1.f : -1.f;
        w.setHingeMotor(h, dir * 150.f, 3.08e11f, 1.f);
        w.advance(1.f / 60.f);
        const float ang = w.hingeAngle(h);
        const V3 p = w.position(chassis);
        const V3 v = w.linearVelocity(chassis);
        if (!std::isfinite(ang) || !std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z) ||
            !std::isfinite(v.x) || !std::isfinite(v.y) || !std::isfinite(v.z)) {
            allFinite = false;
            break;
        }
        minAng = std::min(minAng, ang);
        maxAng = std::max(maxAng, ang);
        maxAbsAng = std::max(maxAbsAng, std::fabs(ang));
        maxY = std::max(maxY, p.y);
        maxSpd = std::max(maxSpd, std::sqrt(v.x * v.x + v.y * v.y + v.z * v.z));
    }

    // Releasing throttle turns the limited SpinMotor off cleanly.
    w.setHingeMotor(h, 0.f, 0.f, 0.f);
    for (int i = 0; i < 30; ++i) {
        w.advance(1.f / 60.f);
        const float ang = w.hingeAngle(h);
        if (!std::isfinite(ang)) { allFinite = false; break; }
        maxAbsAng = std::max(maxAbsAng, std::fabs(ang));
    }

    RA2_CHECK_MSG(allFinite, "non-finite state during limited high-gain hammer oscillation");
    RA2_CHECK_LE(maxAbsAng, 2.0f);
    RA2_CHECK_GE(maxAng - minAng, 2.2f);
    RA2_CHECK_LT(maxY, 2.0f);
    RA2_CHECK_LT(maxSpd, 10.0f);
    ctx.setNote(fmtNote("ang=[%.3f, %.3f] maxAbs=%.3f maxY=%.3f maxSpd=%.3f",
                        minAng, maxAng, maxAbsAng, maxY, maxSpd));
}

RA2_TEST(physics, limited_servo_matches_spinmotor_caps, Unit) {
    PhysicsWorld w;
    w.addStaticBox({50.f, 0.5f, 50.f}, {0.f, -0.5f, 0.f});
    PhysicsWorld::HullPart ch;
    ch.mass = 120.f; ch.friction = 0.5f;
    ch.xyz = {
        -0.6f, -0.25f, -0.5f,  0.6f, -0.25f, -0.5f,  0.6f, 0.25f, -0.5f,  -0.6f, 0.25f, -0.5f,
        -0.6f, -0.25f,  0.5f,  0.6f, -0.25f,  0.5f,  0.6f, 0.25f,  0.5f,  -0.6f, 0.25f,  0.5f,
    };
    PhysicsWorld::HullPart arm;
    arm.mass = 20.f; arm.friction = 0.3f;
    arm.xyz = {
        -0.08f, 0.25f, -0.08f,  0.08f, 0.25f, -0.08f,  0.08f, 1.05f, -0.08f,  -0.08f, 1.05f, -0.08f,
        -0.08f, 0.25f,  0.08f,  0.08f, 0.25f,  0.08f,  0.08f, 1.05f,  0.08f,  -0.08f, 1.05f,  0.08f,
    };
    const V3 org{0.f, 0.30f, 0.f};
    const BodyId chassis = w.addDynamicCompound({ch}, org, 1.f, 0, 0);
    const BodyId hammer = w.addDynamicCompound({arm}, org, 1.f, 0, 1);
    const auto h = w.addHinge(chassis, hammer, {0.f, 0.55f, 0.f}, {1.f, 0.f, 0.f}, 0, 0.f,
                              true, -1.745f, 1.745f, 0.f);
    RA2_REQUIRE_GE(h, 0);

    // Oscillate with extreme DSL 2.2 Beta/OverKill ServoMotor settings (150 rad/s, 1e10 N*m).
    float minAng = 1e9f, maxAng = -1e9f, maxY = -1e9f, maxSpd = 0.f;
    bool allFinite = true;
    for (int i = 0; i < 180; ++i) {
        const float t = static_cast<float>(i) / 60.f;
        const int phase = static_cast<int>(t / 0.35f) % 2;
        const float dir = (phase == 0) ? 1.f : -1.f;
        w.setHingeServo(h, dir * 150.f, 1e10f, 1e10f, 1.f);
        w.advance(1.f / 60.f);
        const float ang = w.hingeAngle(h);
        const V3 p = w.position(chassis);
        const V3 v = w.linearVelocity(chassis);
        if (!std::isfinite(ang) || !std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z) ||
            !std::isfinite(v.x) || !std::isfinite(v.y) || !std::isfinite(v.z)) {
            allFinite = false;
            break;
        }
        minAng = std::min(minAng, ang);
        maxAng = std::max(maxAng, ang);
        maxY = std::max(maxY, p.y);
        maxSpd = std::max(maxSpd, std::sqrt(v.x * v.x + v.y * v.y + v.z * v.z));
    }

    // Hold mode at 0 rad/s should remain stable and finite.
    w.setHingeServo(h, 0.f, 1e10f, 1e10f, 0.f);
    for (int i = 0; i < 30; ++i) {
        w.advance(1.f / 60.f);
        const float ang = w.hingeAngle(h);
        if (!std::isfinite(ang)) { allFinite = false; break; }
        minAng = std::min(minAng, ang);
        maxAng = std::max(maxAng, ang);
    }

    RA2_CHECK_MSG(allFinite, "non-finite state during limited servo oscillation");
    RA2_CHECK_LT(minAng, -1.2f);
    RA2_CHECK_GT(maxAng, 1.2f);
    RA2_CHECK_LT(maxY, 1.5f);
    RA2_CHECK_LT(maxSpd, 10.0f);
    ctx.setNote(fmtNote("ang=[%.3f, %.3f] maxY=%.3f maxSpd=%.3f", minAng, maxAng, maxY, maxSpd));
}

RA2_TEST(physics, LockedHingeTankTreadsMagicMobility, Unit) {
    PhysicsWorld w;
    w.addStaticBox({60.f, 0.5f, 10.f}, {0.f, -0.5f, 0.f});
    PhysicsWorld::HullPart ch;
    ch.mass = 120.f; ch.friction = 0.2f;
    ch.xyz = {
        -0.5f, -0.15f, -0.35f,  0.5f, -0.15f, -0.35f,  0.5f, 0.20f, -0.35f,  -0.5f, 0.20f, -0.35f,
        -0.5f, -0.15f,  0.35f,  0.5f, -0.15f,  0.35f,  0.5f, 0.20f,  0.35f,  -0.5f, 0.20f,  0.35f,
    };
    PhysicsWorld::HullPart trL, trR;
    trL.mass = 15.f; trL.friction = 0.05f;
    trL.xyz = {
        -0.6f, -0.25f, -0.55f,  0.6f, -0.25f, -0.55f,  0.6f, 0.15f, -0.55f,  -0.6f, 0.15f, -0.55f,
        -0.6f, -0.25f, -0.38f,  0.6f, -0.25f, -0.38f,  0.6f, 0.15f, -0.38f,  -0.6f, 0.15f, -0.38f,
    };
    trR.mass = 15.f; trR.friction = 0.05f;
    trR.xyz = {
        -0.6f, -0.25f, 0.38f,  0.6f, -0.25f, 0.38f,  0.6f, 0.15f, 0.38f,  -0.6f, 0.15f, 0.38f,
        -0.6f, -0.25f, 0.55f,  0.6f, -0.25f, 0.55f,  0.6f, 0.15f, 0.55f,  -0.6f, 0.15f, 0.55f,
    };
    const V3 org{0.f, 0.28f, 0.f};
    const BodyId bot = w.addDynamicCompound({ch}, org, 1.f, 0, 0);
    const BodyId tl = w.addDynamicCompound({trL}, org, 1.f, 0, 1);
    const BodyId tr = w.addDynamicCompound({trR}, org, 1.f, 0, 2);
    // DSL lockmotor.gmf / treads1..2.gmf encode locked joints as [1.5700, 1.5708].
    const auto hl = w.addHinge(bot, tl, {0.f, 0.23f, -0.46f}, {0.f, 0.f, -1.f}, 0, 0.f,
                               true, 1.5700f, 1.5708f, 0.f);
    const auto hr = w.addHinge(bot, tr, {0.f, 0.23f,  0.46f}, {0.f, 0.f, -1.f}, 0, 0.f,
                               true, 1.5700f, 1.5708f, 0.f);
    const auto mwl = w.addMagicWheel(bot, tl, {0.f, 0.23f, -0.46f}, {0.f, 0.f, -1.f}, hl, 1.5f, true,
                                     26.f, -1, 0.61f, 0.1f, 0, 0.f, true);
    const auto mwr = w.addMagicWheel(bot, tr, {0.f, 0.23f,  0.46f}, {0.f, 0.f, -1.f}, hr, 1.5f, true,
                                     26.f, -1, 0.61f, 0.1f, 0, 0.f, true);
    RA2_REQUIRE_GE(hl, 0);
    RA2_REQUIRE_GE(hr, 0);
    RA2_REQUIRE_GE(mwl, 0);
    RA2_REQUIRE_GE(mwr, 0);

    w.setWheelDrive(mwl, 600.f, 1.f);
    w.setWheelDrive(mwr, 600.f, 1.f);
    float maxAbsL = 0.f, maxAbsR = 0.f, minUpY = 1.f;
    for (int i = 0; i < 120; ++i) {
        w.advance(1.f / 60.f);
        maxAbsL = std::max(maxAbsL, std::fabs(w.hingeAngle(hl)));
        maxAbsR = std::max(maxAbsR, std::fabs(w.hingeAngle(hr)));
        const auto q = w.orientation(bot);
        const float upY = 1.f - 2.f * (q.x * q.x + q.z * q.z);
        minUpY = std::min(minUpY, upY);
    }
    const float dx = w.position(bot).x;
    RA2_CHECK_LT(maxAbsL, 0.05f);
    RA2_CHECK_LT(maxAbsR, 0.05f);
    RA2_CHECK_GE(dx, 2.0f);
    RA2_CHECK_GT(minUpY, 0.85f);
    ctx.setNote(fmtNote("dx=%.3f maxAbsL=%.4f maxAbsR=%.4f minUpY=%.3f", dx, maxAbsL, maxAbsR, minUpY));
}

RA2_TEST(gmf, DslLimitedHingesAndTreads, ModAssets) {
    namespace fs = std::filesystem;
    const fs::path dsl21 = ctx.env.repoRoot / "DSL 2.1";
    RA2_SKIP_IF(!fs::is_directory(dsl21), "DSL 2.1 directory not present");
    const fs::path comp = dsl21 / "Components";

    struct Expect {
        const char* rel;
        float lo;
        float hi;
        bool locked;
    };
    const Expect cases[] = {
        {"betaburst/betaburst2.gmf", -1.745f, 1.745f, false},
        {"hammermotor/hammermotorinv.gmf", -1.9f, 1.7f, false},
        {"tdd/tddgear.gmf", -1.5708f, 1.5708f, false},
        {"treads/lockmotor.gmf", 1.5700f, 1.5708f, true},
        {"treads/treads2.gmf", 1.5700f, 1.5708f, true},
    };
    for (const Expect& tc : cases) {
        const fs::path p = comp / tc.rel;
        RA2_CHECK_MSG(fs::is_regular_file(p), tc.rel);
        if (!fs::is_regular_file(p)) continue;
        const ra2::GmfModel m = ra2::loadGmfFile(p.string());
        RA2_CHECK_MSG(!m.hinges.empty(), tc.rel);
        if (m.hinges.empty()) continue;
        const ra2::GmfHinge& hg = m.hinges[0];
        RA2_CHECK_MSG(hg.isLimited, tc.rel);
        RA2_CHECK_NEAR(hg.minLimit, tc.lo, 0.01f);
        RA2_CHECK_NEAR(hg.maxLimit, tc.hi, 0.01f);
        const bool isLocked = hg.isLimited && std::fabs(hg.maxLimit - hg.minLimit) < 0.02f;
        RA2_CHECK_EQ(isLocked, tc.locked);
    }

    // treads2.gmf has opposite-facing Axle_F points (Point01 +Z, Point02 -Z) for dual-side track mounting.
    const fs::path treads2Path = comp / "treads" / "treads2.gmf";
    if (fs::is_regular_file(treads2Path)) {
        const ra2::GmfModel t2 = ra2::loadGmfFile(treads2Path.string());
        const auto* p1 = t2.attachPoint(1);
        const auto* p2 = t2.attachPoint(2);
        RA2_CHECK_MSG(p1 != nullptr && p2 != nullptr, "treads2 missing Point01/Point02");
        if (p1 && p2) {
            RA2_CHECK_GT(p1->tm.m[2][2], 0.5f);
            RA2_CHECK_LT(p2->tm.m[2][2], -0.5f);
        }
    }

    // betawheel.gmf has an unlimited internal hinge connecting its contact mesh (wheel2_rbodies) to the wheel body.
    const fs::path betaWheelPath = comp / "betaburst" / "betawheel.gmf";
    RA2_CHECK_MSG(fs::is_regular_file(betaWheelPath), "betaburst/betawheel.gmf");
    if (fs::is_regular_file(betaWheelPath)) {
        const ra2::GmfModel bw = ra2::loadGmfFile(betaWheelPath.string());
        RA2_CHECK_MSG(!bw.hinges.empty(), "betawheel missing hinge");
        if (!bw.hinges.empty()) {
            const ra2::GmfHinge& hg = bw.hinges[0];
            RA2_CHECK_MSG(!hg.isLimited, "betawheel hinge should be unlimited");
            const bool touchesContact = iequals(hg.b1, "wheel2_rbodies") || iequals(hg.b2, "wheel2_rbodies");
            RA2_CHECK_MSG(touchesContact, "betawheel hinge should connect wheel2_rbodies");
        }
    }
    ctx.setNote("verified 5 DSL 2.1 limited/locked hinge GMFs + treads2 dual mounts + betawheel contact hinge");
}

RA2_TEST(physics, HovercraftHighClearance, Unit) {
    PhysicsWorld pw;
    pw.addStaticBox({60.f, 0.5f, 60.f}, {0.f, -0.5f, 0.f});
    pw.setBotPowerSources(0, 1000.f, 500.f, 5000.f, 1000.f, true, true);
    const BodyId hb = pw.addDynamicBox({0.6f, 0.25f, 0.6f}, {0.f, 0.5f, 0.f}, 120.f);
    const auto h1 = pw.addHovercraft(hb, {0.f, 0.f, -0.35f}, {0.f, 0.f, 1.f}, {0.f, 1.f, 0.f}, 14.f, 0, 20.f);
    const auto h2 = pw.addHovercraft(hb, {0.f, 0.f,  0.35f}, {0.f, 0.f, 1.f}, {0.f, 1.f, 0.f}, 14.f, 0, 20.f);
    RA2_REQUIRE_GE(h1, 0);
    RA2_REQUIRE_GE(h2, 0);
    pw.setHovercraftInput(h1, 1.f, 0.f);
    pw.setHovercraftInput(h2, 1.f, 0.f);
    for (int i = 0; i < 180; ++i) pw.advance(1.f / 60.f);
    const V3 p = pw.position(hb);
    RA2_CHECK_GE(p.y, 1.25f);
    RA2_CHECK_LT(p.y, 2.20f);
    RA2_CHECK_GT(p.z, 2.0f);
    ctx.setNote(fmtNote("dual hover y=%.3f z=%.3f", p.y, p.z));
}

RA2_TEST(gmf, FrenzyUprightHammerAssembly, ModAssets) {
    namespace fs = std::filesystem;
    const fs::path dsl21 = ctx.env.repoRoot / "DSL 2.1";
    const fs::path frenzyPath = dsl21 / "AI" / "Team12" / "Bot4.bot";
    const fs::path betaPath = dsl21 / "AI" / "Team7" / "Bot5.bot";
    RA2_SKIP_IF(!fs::is_regular_file(frenzyPath), "DSL 2.1 Team12/Bot4.bot (frenZy) missing");
    RA2_SKIP_IF(!fs::is_regular_file(betaPath), "DSL 2.1 Team7/Bot5.bot (Beta) missing");
    const fs::path comp = dsl21 / "Components";

    ra2::ComponentCatalog cat;
    const fs::path cfzPath = dsl21 / "Components.cfz";
    if (fs::is_regular_file(cfzPath)) cat.loadCfz(cfzPath.string());
    cat.loadStatsDir(comp.string());

    auto findPart = [](const ra2::AssembledBot& ab, int compIdx) -> const ra2::PlacedPart* {
        for (const auto& p : ab.parts) {
            if (p.componentIndex == compIdx) return &p;
        }
        return nullptr;
    };

    // 1. frenZy: off-center bmotor_axle COM settles under gravity so hammer stands straight up (+Y).
    const ra2::Bot frenzyBot = ra2::loadBotFile(frenzyPath.string());
    const ra2::AssembledBot frenzyAsm = ra2::assembleBot(frenzyBot, cat, comp.string());
    const auto* fMotor = findPart(frenzyAsm, 23);
    const auto* fHam2 = findPart(frenzyAsm, 25);
    const auto* fHam1 = findPart(frenzyAsm, 26);
    RA2_REQUIRE(fMotor != nullptr && fHam2 != nullptr && fHam1 != nullptr);
    RA2_REQUIRE(fHam1->model != nullptr);
    RA2_CHECK_MSG(iequals(fMotor->hingeHost, "bmotor_axle"), "frenZy comp[23] hingeHost should be bmotor_axle");

    // Local +Z of frenzyhammer2 points along the hammer shaft.
    const ra2::Vec3 fDir{fHam2->world.m[2][0], fHam2->world.m[2][1], fHam2->world.m[2][2]};
    RA2_CHECK_GT(fDir.y, 0.99f);
    RA2_CHECK_LT(std::fabs(fDir.x), 0.05f);

    float hamMaxY = -1e9f;
    double hamSumX = 0.0;
    size_t hamVertCount = 0;
    if (const auto* o = findGmfObj(*fHam1->model, "frenzyhammer")) {
        const ra2::Mat4 ow = fHam1->objectWorld(*o);
        for (const auto& v : o->mesh.verts) {
            const ra2::Vec3 wp = gmfXformPt(ow, v);
            hamMaxY = std::max(hamMaxY, wp.y);
            hamSumX += wp.x;
            ++hamVertCount;
        }
    }
    RA2_REQUIRE_GT(static_cast<int>(hamVertCount), 0);
    const float hamMeanX = static_cast<float>(hamSumX / static_cast<double>(hamVertCount));
    RA2_CHECK_GT(hamMaxY, 2.2f);
    RA2_CHECK_LT(std::fabs(hamMeanX), 0.4f);

    // 2. Beta: centered axle COM must NOT be rotated; handle still points straight up (+Y).
    const ra2::Bot betaBot = ra2::loadBotFile(betaPath.string());
    const ra2::AssembledBot betaAsm = ra2::assembleBot(betaBot, cat, comp.string());
    const auto* bMotor = findPart(betaAsm, 1);
    const auto* bHandle = findPart(betaAsm, 33);
    RA2_REQUIRE(bMotor != nullptr && bHandle != nullptr);
    RA2_CHECK_MSG(bMotor->hingeHost.empty(), "Beta comp[1] centered axle should not be gravity-rotated");
    RA2_CHECK_GT(bHandle->world.m[1][1], 0.99f);

    ctx.setNote(fmtNote("frenZy dir=(%.3f,%.3f,%.3f) maxY=%.3f meanX=%.3f betaHandleY=%.3f",
                        fDir.x, fDir.y, fDir.z, hamMaxY, hamMeanX, bHandle->world.m[1][1]));
}

RA2_TEST(gmf, DslRetailMassOverrideParity, Unit) {
    // 1. Unit check: synthetic 2-root GMF (base=10 + sub-body base_sub=3, second root axle=5).
    ra2::GmfModel synth;
    {
        ra2::GmfBodyTm b0; b0.name = "base"; b0.mass = 10.f; b0.isSubBody = false;
        ra2::GmfBodyTm b1; b1.name = "base_sub"; b1.mass = 3.f; b1.isSubBody = true;
        ra2::GmfBodyTm b2; b2.name = "axle"; b2.mass = 5.f; b2.isSubBody = false;
        synth.allBodies = {b0, b1, b2};
    }
    RA2_CHECK_NEAR(ra2::computeComponentMassKg(synth, "base", 0.f), 18.f, 1e-4f);
    RA2_CHECK_NEAR(ra2::computeComponentMassKg(synth, "base", 25.f), 30.f, 1e-4f);
    RA2_CHECK_NEAR(ra2::computeComponentMassKg(synth, "axle", 12.f), 25.f, 1e-4f);
    RA2_CHECK_NEAR(ra2::computeComponentMassKg(synth, "", 20.f), 25.f, 1e-4f);

    // 2. DSL 2.1 asset check: shared-GMF skirts, key components, and 45/45 Team0-14 non-replicas.
    namespace fs = std::filesystem;
    const fs::path dsl21 = ctx.env.repoRoot / "DSL 2.1";
    if (!fs::is_directory(dsl21 / "AI") || !fs::is_directory(dsl21 / "Components")) {
        ctx.setNote("unit ok; DSL 2.1 not present");
        return;
    }
    const fs::path compDir = dsl21 / "Components";
    ra2::ComponentCatalog cat;
    if (fs::is_regular_file(dsl21 / "Components.cfz")) cat.loadCfz((dsl21 / "Components.cfz").string());
    cat.loadStatsDir(compDir.string());

    std::map<std::string, ra2::GmfModel> gmfCache;
    auto compMass = [&](const std::string& relTxt) -> float {
        const std::string relGmf = cat.modelFor(relTxt);
        if (relGmf.empty()) return -1.f;
        const fs::path gmfPath = compDir / relGmf;
        const std::string key = toLowerAscii(gmfPath.string());
        auto it = gmfCache.find(key);
        if (it == gmfCache.end()) {
            if (!fs::is_regular_file(gmfPath)) return -1.f;
            it = gmfCache.emplace(key, ra2::loadGmfFile(gmfPath.string())).first;
        }
        const ra2::ComponentStats* st = cat.statsFor(relTxt);
        const std::string master = (st && !st->masterBody.empty()) ? st->masterBody : cat.masterFor(relTxt);
        return ra2::computeComponentMassKg(it->second, master, st ? st->massOverride : 0.f);
    };

    // Shared GMF (p40.gmf) with distinct .txt mass overrides.
    RA2_CHECK_NEAR(compMass("Components\\skirts_poly.txt"), 2.f, 1e-3f);
    RA2_CHECK_NEAR(compMass("Components\\skirts_alu.txt"), 3.f, 1e-3f);
    RA2_CHECK_NEAR(compMass("Components\\skirts_steel.txt"), 8.f, 1e-3f);
    RA2_CHECK_NEAR(compMass("Components\\miniwheel.txt"), 10.f, 1e-3f);
    RA2_CHECK_NEAR(compMass("Components\\slimbody.txt"), 30.f, 1e-3f);
    RA2_CHECK_NEAR(compMass("Components\\betaburst.txt"), 80.f, 1e-3f);

    int checkedBots = 0;
    int mismatches = 0;
    float scoutKg = 0.f, samuraiKg = 0.f, shogunKg = 0.f, badDogKg = 0.f;
    for (int t = 0; t < 15; ++t) {
        for (int bi = 0; bi < 3; ++bi) {
            const fs::path bp = dsl21 / "AI" / ("Team" + std::to_string(t)) / ("Bot" + std::to_string(bi) + ".bot");
            if (!fs::is_regular_file(bp)) continue;
            const ra2::Bot bot = ra2::loadBotFile(bp.string());
            float total = 0.f;
            for (const auto& c : bot.components) {
                if (c.type == "Chassis") {
                    total += (c.armorWeight > 0.f && c.surfaceArea > 0.f) ? (c.armorWeight * c.surfaceArea) : 30.f;
                } else if (c.type != "SmartZone") {
                    const float cm = compMass(c.file);
                    if (cm > 0.f) total += cm;
                }
            }
            const int derivedCls = (total < 250.f) ? 0 : (total < 400.f ? 1 : 2);
            if (derivedCls != bot.weightClass) ++mismatches;
            if (t == 0 && bi == 0) scoutKg = total;
            if (t == 3 && bi == 1) samuraiKg = total;
            if (t == 3 && bi == 2) shogunKg = total;
            if (t == 11 && bi == 2) badDogKg = total;
            ++checkedBots;
        }
    }
    RA2_CHECK_EQ(checkedBots, 45);
    RA2_CHECK_EQ(mismatches, 0);
    RA2_CHECK_LT(scoutKg, 250.f);
    RA2_CHECK_LT(samuraiKg, 400.f);
    RA2_CHECK_LT(shogunKg, 800.f);
    RA2_CHECK_LT(badDogKg, 800.f);
    ctx.setNote(fmtNote("nonRep=%d/%d mismatches=%d scout=%.1f samurai=%.1f shogun=%.1f baddog=%.1f",
                        checkedBots, checkedBots, mismatches, scoutKg, samuraiKg, shogunKg, badDogKg));
}

RA2_TEST(physics, negative_wheel_grip_magnitude, Unit) {
    auto evalWheel = [](float grip) -> float {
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
        // 8-sided octagonal cylinder wheel (radius 0.20 m, width 0.20 m) so high-speed rolling doesn't vault on square corners.
        for (int k = 0; k < 8; ++k) {
            const float a = static_cast<float>(k) * (2.f * 3.14159265f / 8.f);
            const float wx = 0.20f * std::cos(a);
            const float wy = 0.20f * std::sin(a);
            whp.xyz.insert(whp.xyz.end(), {wx, wy, -0.1f, wx, wy, 0.1f});
        }
        BodyId wl = w.addDynamicCompound({whp}, {0.f, 0.20f, -0.55f}, 1.f, 0, 1);
        BodyId wr = w.addDynamicCompound({whp}, {0.f, 0.20f,  0.55f}, 1.f, 0, 2);
        auto hl = w.addHinge(bot, wl, {0.f, 0.20f, -0.55f}, {0.f, 0.f, -1.f});
        auto hr = w.addHinge(bot, wr, {0.f, 0.20f,  0.55f}, {0.f, 0.f, -1.f});
        auto mwl = w.addMagicWheel(bot, wl, {0.f, 0.20f, -0.55f}, {0.f, 0.f, -1.f}, hl, grip, true, 36.f, -1, 0.61f, 0.20f);
        auto mwr = w.addMagicWheel(bot, wr, {0.f, 0.20f,  0.55f}, {0.f, 0.f, -1.f}, hr, grip, true, 36.f, -1, 0.61f, 0.20f);
        w.setWheelDrive(mwl, 600.f, 1.f);
        w.setWheelDrive(mwr, 600.f, 1.f);
        for (int i = 0; i < 360; ++i) w.advance(1.f / 240.f);
        return w.position(bot).x;
    };

    const float xPos = evalWheel(1.15f);
    const float xNeg = evalWheel(-1.15f);
    const float xFloor = evalWheel(0.25f);
    RA2_CHECK_GT(xPos, 2.0f);
    RA2_CHECK_NEAR(xNeg, xPos, 1e-3f);
    RA2_CHECK_GT(xNeg, xFloor * 2.0f);

    namespace fs = std::filesystem;
    const fs::path dsl22 = ctx.env.repoRoot / "DSL 2.2 Reference";
    if (!fs::is_directory(dsl22 / "Components")) {
        ctx.setNote(fmtNote("pos=%.3f neg=%.3f floor=%.3f; DSL 2.2 not present", xPos, xNeg, xFloor));
        return;
    }
    ra2::ComponentCatalog cat;
    cat.loadStatsDir((dsl22 / "Components").string());
    const ra2::ComponentStats* rw = cat.statsFor("Components\\rubber wheel.txt");
    const ra2::ComponentStats* aw2 = cat.statsFor("Components\\styles\\antwheel2.TXT");
    RA2_REQUIRE(rw != nullptr);
    RA2_REQUIRE(aw2 != nullptr);
    RA2_CHECK_LT(rw->grip, 0.f);
    RA2_CHECK_NEAR(std::fabs(rw->grip), 1.15f, 1e-3f);
    RA2_CHECK_LT(aw2->grip, 0.f);
    RA2_CHECK_NEAR(std::fabs(aw2->grip), 0.97f, 1e-3f);
    ctx.setNote(fmtNote("pos=%.3f neg=%.3f floor=%.3f rw=%.2f aw2=%.2f", xPos, xNeg, xFloor, rw->grip, aw2->grip));
}

RA2_TEST(physics, extreme_dsl_actuator_clamps, Unit) {
    PhysicsWorld w;
    w.addStaticBox({10.f, 0.5f, 10.f}, {0.f, -0.5f, 0.f});
    w.addStaticBox({0.5f, 4.f, 10.f}, {1.0f, 1.5f, 0.f});

    auto makeBox = [](float hx, float hy, float hz, float mass, float fric) {
        PhysicsWorld::HullPart p;
        p.mass = mass;
        p.friction = fric;
        p.xyz = {
            -hx, -hy, -hz,   hx, -hy, -hz,   hx,  hy, -hz,  -hx,  hy, -hz,
            -hx, -hy,  hz,   hx, -hy,  hz,   hx,  hy,  hz,  -hx,  hy,  hz,
        };
        return p;
    };

    const BodyId base = w.addDynamicCompound({makeBox(0.5f, 0.2f, 0.5f, 60.f, 0.8f)}, {0.f, 0.25f, 0.f}, 1.f, 0, 0);
    // Tiny ultra-thin plate with extreme friction & DSL okmotor.txt ServoMotor torque.
    const BodyId servoArm = w.addDynamicCompound({makeBox(0.35f, 0.0005f, 0.1f, 0.001f, 50.f)}, {0.5f, 0.35f, 0.f}, 1.f, 0, 1);
    const auto servoH = w.addHinge(base, servoArm, {0.25f, 0.35f, 0.f}, {0.f, 0.f, 1.f});
    w.setHingeServo(servoH, 40.f, 1e10f, 5.6e12f);

    // Extreme BurstMotor driven into the static wall.
    const BodyId burstArm = w.addDynamicCompound({makeBox(0.4f, 0.05f, 0.1f, 1.5f, 30.f)}, {0.55f, 0.6f, 0.25f}, 1.f, 0, 2);
    const auto burstH = w.addHinge(base, burstArm, {0.25f, 0.6f, 0.25f}, {0.f, 1.f, 0.f});
    const auto burstId = w.addBurstMotor(burstH, base, burstArm, 2.2f, 500.f, 1e9f, 500.f, 630000.f, 0.25f);
    w.triggerBurstMotor(burstId, true);

    // Extreme BurstPiston driven downward into the static floor.
    const BodyId pistonHead = w.addDynamicCompound({makeBox(0.15f, 0.05f, 0.15f, 0.5f, 20.f)}, {0.f, 0.15f, -0.35f}, 1.f, 0, 3);
    const auto slider = w.addSlider(base, pistonHead, {0.f, -1.f, 0.f}, 0.f, 0.8f, 1.f);
    const auto pistonId = w.addBurstPiston(slider, base, pistonHead, 0.8f, 1000.f, 1e8f, 500.f, 1e8f, 0.2f, 0.2f);
    w.triggerBurstPiston(pistonId, true);

    const BodyId ids[4] = {base, servoArm, burstArm, pistonHead};
    float maxSpd = 0.f;
    for (int i = 0; i < 360; ++i) {
        w.advance(1.f / 240.f);
        if (i == 90) w.setHingeServo(servoH, 0.f, 1e10f, 5.6e12f);  // exercise holdTorque clamp
        for (BodyId id : ids) {
            const V3 pos = w.position(id);
            const V3 lv = w.linearVelocity(id);
            const V3 av = w.angularVelocity(id);
            RA2_REQUIRE(std::isfinite(pos.x) && std::isfinite(pos.y) && std::isfinite(pos.z));
            RA2_REQUIRE(std::isfinite(lv.x) && std::isfinite(lv.y) && std::isfinite(lv.z));
            RA2_REQUIRE(std::isfinite(av.x) && std::isfinite(av.y) && std::isfinite(av.z));
            const float spd = std::sqrt(lv.x * lv.x + lv.y * lv.y + lv.z * lv.z);
            maxSpd = std::max(maxSpd, spd);
            RA2_CHECK_LT(spd, 205.f);
        }
    }
    ctx.setNote(fmtNote("maxSpd=%.2f m/s", maxSpd));
}

RA2_TEST(physics, servo_one_way_assist_and_wheel_grounded, Unit) {
    auto makeBox = [](float hx, float hy, float hz, float mass, float fric) {
        PhysicsWorld::HullPart p;
        p.mass = mass;
        p.friction = fric;
        p.xyz = {
            -hx, -hy, -hz,   hx, -hy, -hz,   hx,  hy, -hz,  -hx,  hy, -hz,
            -hx, -hy,  hz,   hx, -hy,  hz,   hx,  hy,  hz,  -hx,  hy,  hz,
        };
        return p;
    };

    // 1. One-way servo assist allows an external thruster to overdrive past targetVel without braking.
    auto runAssist = [&](bool oneWayAssist) -> float {
        PhysicsWorld w;
        const BodyId base = w.addDynamicCompound({makeBox(0.5f, 0.5f, 0.5f, 500.f, 0.5f)}, {0.f, 2.f, 0.f}, 1.f, 0, 0);
        const BodyId arm = w.addDynamicCompound({makeBox(0.1f, 0.4f, 0.1f, 2.f, 0.5f)}, {0.7f, 2.4f, 0.f}, 1.f, 0, 1);
        const auto h = w.addHinge(base, arm, {0.7f, 2.f, 0.f}, {0.f, 0.f, 1.f});
        w.setHingeServo(h, 10.f, 5000.f, 8000.f, 1.f, oneWayAssist);
        for (int i = 0; i < 60; ++i) w.advance(1.f / 240.f);
        // Apply strong tangential impulse accelerating arm along +Z rotation well past +10 rad/s.
        const V3 r = {w.position(arm).x - 0.7f, w.position(arm).y - 2.0f, 0.f};
        const float rLen = std::max(0.05f, std::hypot(r.x, r.y));
        const V3 tang = {-r.y / rLen, r.x / rLen, 0.f};
        w.applyBodyWorldImpulse(arm, {tang.x * 20.f, tang.y * 20.f, 0.f});
        float peakW = 0.f;
        for (int i = 0; i < 40; ++i) {
            w.setHingeServo(h, 10.f, 5000.f, 8000.f, 1.f, oneWayAssist);
            w.advance(1.f / 240.f);
            peakW = std::max(peakW, w.angularVelocity(arm).z - w.angularVelocity(base).z);
        }
        return peakW;
    };

    const float peakBidirectional = runAssist(false);
    const float peakAssist = runAssist(true);
    RA2_CHECK_LT(peakBidirectional, 14.f);
    RA2_CHECK_GT(peakAssist, 20.f);

    // 2. wheelGrounded reports true when resting on the floor and false when suspended in the air.
    {
        PhysicsWorld w;
        w.addStaticBox({20.f, 0.5f, 20.f}, {0.f, -0.5f, 0.f});
        const BodyId chLow = w.addDynamicCompound({makeBox(0.5f, 0.15f, 0.4f, 60.f, 0.2f)}, {0.f, 0.25f, 0.f}, 1.f, 0, 0);
        const BodyId wlLow = w.addDynamicCompound({makeBox(0.18f, 0.18f, 0.08f, 8.f, 0.2f)}, {0.f, 0.18f, 0.5f}, 1.f, 0, 1);
        const auto hlLow = w.addHinge(chLow, wlLow, {0.f, 0.18f, 0.5f}, {0.f, 0.f, 1.f});
        const auto mwLow = w.addMagicWheel(chLow, wlLow, {0.f, 0.18f, 0.5f}, {0.f, 0.f, 1.f}, hlLow, 1.f, true);

        const BodyId chAir = w.addDynamicCompound({makeBox(0.5f, 0.15f, 0.4f, 60.f, 0.2f)}, {5.f, 4.0f, 0.f}, 1.f, 1, 0);
        const BodyId wlAir = w.addDynamicCompound({makeBox(0.18f, 0.18f, 0.08f, 8.f, 0.2f)}, {5.f, 3.93f, 0.5f}, 1.f, 1, 1);
        const auto hlAir = w.addHinge(chAir, wlAir, {5.f, 3.93f, 0.5f}, {0.f, 0.f, 1.f});
        const auto mwAir = w.addMagicWheel(chAir, wlAir, {5.f, 3.93f, 0.5f}, {0.f, 0.f, 1.f}, hlAir, 1.f, true);

        for (int i = 0; i < 30; ++i) w.advance(1.f / 240.f);
        RA2_CHECK(w.wheelGrounded(mwLow));
        RA2_CHECK(!w.wheelGrounded(mwAir));
        RA2_CHECK(!w.wheelGrounded(-1));
    }

    ctx.setNote(fmtNote("bidir=%.2f assist=%.2f rad/s", peakBidirectional, peakAssist));
}

RA2_TEST(physics, inverted_burst_piston_thruster, Unit) {
    auto makeBox = [](float hx, float hy, float hz, float mass, float fric) {
        PhysicsWorld::HullPart p;
        p.mass = mass;
        p.friction = fric;
        p.xyz = {
            -hx, -hy, -hz,   hx, -hy, -hz,   hx,  hy, -hz,  -hx,  hy, -hz,
            -hx, -hy,  hz,   hx, -hy,  hz,   hx,  hy,  hz,  -hx,  hy,  hz,
        };
        return p;
    };

    PhysicsWorld w;
    w.addStaticBox({40.f, 0.5f, 40.f}, {0.f, -0.5f, 0.f});
    const BodyId chassis = w.addDynamicCompound({makeBox(0.8f, 0.25f, 0.7f, 200.f, 0.8f)}, {0.f, 0.25f, 0.f}, 1.f, 0, 0);
    const BodyId gavel = w.addDynamicCompound({makeBox(0.08f, 0.75f, 0.08f, 60.f, 0.3f)}, {0.f, 1.30f, 0.f}, 1.f, 0, 1);
    const BodyId shaft = w.addDynamicCompound({makeBox(0.06f, 0.06f, 0.06f, 5.f, 0.3f)}, {0.f, 1.95f, 0.f}, 1.f, 0, 2);

    const auto h = w.addHinge(chassis, gavel, {0.f, 0.55f, 0.f}, {0.f, 0.f, 1.f}, -1, 0.f, true, -1.57f, 1.57f, 0.f);
    const auto s = w.addSlider(gavel, shaft, {1.f, 0.f, 0.f}, 0.f, 10.f, 8.f);
    const auto p = w.addBurstPiston(s, gavel, shaft, 10.f, 1000.f, 5000.f, 1000.f, 0.f, 0.f, 0.50f, -1, 0.f,
                                    true, {0.f, 1.95f, 0.f}, {1.f, 0.f, 0.f});
    RA2_REQUIRE_GE(h, 0);
    RA2_REQUIRE_GE(s, 0);
    RA2_REQUIRE_GE(p, 0);

    // Cock the gavel back near -1.57 rad first.
    for (int i = 0; i < 120; ++i) {
        w.setHingeServo(h, -10.f, 4000.f, 4000.f, 1.f);
        w.advance(1.f / 240.f);
    }
    const float startAng = w.hingeAngle(h);
    RA2_REQUIRE_LT(startAng, -1.2f);

    // Release servo and fire the inverted-limit thruster (pushes along -axis -> +Z torque across the top).
    w.setHingeMotor(h, 0.f, 0.f, 0.f);
    w.triggerBurstPiston(p, true);

    float maxAng = startAng;
    float maxSliderAbs = 0.f;
    float maxY = 0.f;
    for (int i = 0; i < 150; ++i) {
        w.advance(1.f / 240.f);
        const float ang = w.hingeAngle(h);
        const float sp = w.sliderPosition(s);
        const V3 pos = w.position(chassis);
        RA2_REQUIRE(std::isfinite(ang) && std::isfinite(sp) && std::isfinite(pos.x) && std::isfinite(pos.y) && std::isfinite(pos.z));
        maxAng = std::max(maxAng, ang);
        maxSliderAbs = std::max(maxSliderAbs, std::fabs(sp));
        maxY = std::max(maxY, pos.y);
    }

    RA2_CHECK_LT(maxSliderAbs, 0.05f);
    RA2_CHECK_GT(maxAng, 1.0f);
    RA2_CHECK_LT(maxY, 2.0f);
    ctx.setNote(fmtNote("start=%.3f maxAng=%.3f maxSlider=%.4f maxY=%.3f", startAng, maxAng, maxSliderAbs, maxY));
}

RA2_TEST(physics, wheel_grip_mesh_grounding, Unit) {
    auto makeBox = [](float cx, float cy, float cz, float hx, float hy, float hz, float mass, float fric) {
        PhysicsWorld::HullPart p;
        p.mass = mass;
        p.friction = fric;
        p.xyz = {
            cx - hx, cy - hy, cz - hz,  cx + hx, cy - hy, cz - hz,
            cx + hx, cy + hy, cz - hz,  cx - hx, cy + hy, cz - hz,
            cx - hx, cy - hy, cz + hz,  cx + hx, cy - hy, cz + hz,
            cx + hx, cy + hy, cz + hz,  cx - hx, cy + hy, cz + hz,
        };
        return p;
    };

    auto makeWheelCyl = [](float cx, float cy, float cz, float halfW, float r, float mass, float fric) {
        PhysicsWorld::HullPart p;
        p.mass = mass;
        p.friction = fric;
        constexpr int kSides = 16;
        for (int s = 0; s < kSides; ++s) {
            const float a = (2.f * 3.14159265f * static_cast<float>(s)) / static_cast<float>(kSides);
            const float y = cy + std::cos(a) * r;
            const float z = cz + std::sin(a) * r;
            p.xyz.insert(p.xyz.end(), {cx - halfW, y, z, cx + halfW, y, z});
        }
        return p;
    };

    // 1. Synthetic T-Minus geometry: skid rests at y = -0.10, cylindrical solid wheel hulls end at y = -0.01 (9 cm up),
    // while non-solid cylindrical wheel_traction grip hulls extend to y = -0.13 (3 cm below skid).
    PhysicsWorld w;
    w.addStaticBox({60.f, 0.5f, 60.f}, {0.f, -0.5f, 0.f});
    const V3 org{0.f, 0.12f, 0.f};
    const BodyId chassis = w.addDynamicCompound({
        makeBox(0.f, 0.15f, 0.f, 0.45f, 0.25f, 0.55f, 80.f, 0.6f),  // bottom y = -0.10
    }, org, 1.f, 0, 0);
    const BodyId wl = w.addDynamicCompound({
        makeWheelCyl(-0.65f, 0.265f, 0.f, 0.12f, 0.275f, 18.f, 0.1f),  // y = -0.01..0.54
    }, org, 1.f, 0, 1);
    const BodyId wr = w.addDynamicCompound({
        makeWheelCyl( 0.65f, 0.265f, 0.f, 0.12f, 0.275f, 18.f, 0.1f),  // y = -0.01..0.54
    }, org, 1.f, 0, 2);

    const auto hl = w.addHinge(chassis, wl, {org.x - 0.65f, org.y + 0.265f, org.z}, {1.f, 0.f, 0.f});
    const auto hr = w.addHinge(chassis, wr, {org.x + 0.65f, org.y + 0.265f, org.z}, {1.f, 0.f, 0.f});
    const auto w0 = w.addMagicWheel(chassis, wl, {org.x - 0.65f, org.y + 0.265f, org.z}, {1.f, 0.f, 0.f}, hl, 1.18f, true, 36.f, -1, 0.61f, 0.25f);
    const auto w1 = w.addMagicWheel(chassis, wr, {org.x + 0.65f, org.y + 0.265f, org.z}, {1.f, 0.f, 0.f}, hr, 1.18f, true, 36.f, -1, 0.61f, 0.25f);
    RA2_REQUIRE(w0 >= 0 && w1 >= 0);

    // Without grip meshes: solid wheel hulls sit 9 cm above floor -> not grounded, negligible drive.
    for (int i = 0; i < 120; ++i) w.advance(PhysicsWorld::kStep);
    const float zNoGrip0 = w.position(chassis).z;
    const float restY = w.position(chassis).y;
    w.setWheelDrive(w0, 4000.f, 1.f);
    w.setWheelDrive(w1, 4000.f, 1.f);
    for (int i = 0; i < 120; ++i) w.advance(PhysicsWorld::kStep);
    const bool groundedWithoutGrip = w.wheelGrounded(w0) || w.wheelGrounded(w1);
    const float dispNoGrip = std::fabs(w.position(chassis).z - zNoGrip0);
    RA2_CHECK(!groundedWithoutGrip);
    RA2_CHECK_LT(dispNoGrip, 0.05f);

    // With wheel_traction grip meshes reaching y = -0.13: grounded and drives forward without hovering.
    const auto gripL = makeWheelCyl(-0.65f, 0.26f, 0.f, 0.16f, 0.39f, 0.f, 0.f).xyz;  // y = -0.13..0.65
    const auto gripR = makeWheelCyl( 0.65f, 0.26f, 0.f, 0.16f, 0.39f, 0.f, 0.f).xyz;  // y = -0.13..0.65
    w.setWheelGripShape(w0, {gripL});
    w.setWheelGripShape(w1, {gripR});
    const float zGrip0 = w.position(chassis).z;
    for (int i = 0; i < 240; ++i) w.advance(PhysicsWorld::kStep);
    const float dispGrip = std::fabs(w.position(chassis).z - zGrip0);
    const float gripY = w.position(chassis).y;
    RA2_CHECK(w.wheelGrounded(w0) && w.wheelGrounded(w1));
    RA2_CHECK_GT(dispGrip, 1.0f);
    RA2_CHECK_NEAR(gripY, restY, 0.02f);

    // 2. Live DSL 2.2 BB_T-Minus.bot geometry check (wheel_traction extends below tminusarm & solid wheel).
    namespace fs = std::filesystem;
    const fs::path dsl22 = ctx.env.repoRoot / "DSL 2.2 Reference";
    const fs::path tminusPath = dsl22 / "Robot Designs" / "BB_T-Minus.bot";
    int liveChecked = 0;
    if (fs::is_regular_file(tminusPath)) {
        ra2::ComponentCatalog cat;
        const fs::path cfzPath = dsl22 / "Components.cfz";
        if (fs::is_regular_file(cfzPath)) cat.loadCfz(cfzPath.string());
        cat.loadStatsDir((dsl22 / "Components").string());
        const ra2::Bot bot = ra2::loadBotFile(tminusPath.string());
        const ra2::AssembledBot ab = ra2::assembleBot(bot, cat, (dsl22 / "Components").string());
        float armMinY = 1e9f, wheelSolidMinY = 1e9f, wheelGripMinY = 1e9f;
        for (const auto& p : ab.parts) {
            if (!p.model) continue;
            const std::string low = toLowerAscii(p.modelPath);
            if (low.find("tminusarm.gmf") != std::string::npos) {
                if (const auto* o = findGmfObj(*p.model, "collision")) {
                    ra2::Vec3 mn, mx;
                    gmfObjBounds(*o, p.objectWorld(*o), mn, mx);
                    armMinY = std::min(armMinY, mn.y);
                }
            } else if (low.find("tminuswheel.gmf") != std::string::npos) {
                if (const auto* o = findGmfObj(*p.model, "wheel")) {
                    ra2::Vec3 mn, mx;
                    gmfObjBounds(*o, p.objectWorld(*o), mn, mx);
                    wheelSolidMinY = std::min(wheelSolidMinY, mn.y);
                }
                if (const auto* o = findGmfObj(*p.model, "wheel_traction")) {
                    ra2::Vec3 mn, mx;
                    gmfObjBounds(*o, p.objectWorld(*o), mn, mx);
                    wheelGripMinY = std::min(wheelGripMinY, mn.y);
                }
            }
        }
        RA2_CHECK_LT(wheelGripMinY, -0.11f);
        RA2_CHECK_GT(armMinY, -0.11f);
        RA2_CHECK_GT(wheelSolidMinY, -0.03f);
        RA2_CHECK_LT(wheelGripMinY, armMinY);
        liveChecked = 1;
    }
    ctx.setNote(fmtNote("dispNoGrip=%.3fm dispGrip=%.3fm restY=%.3f gripY=%.3f live=%d",
                        dispNoGrip, dispGrip, restY, gripY, liveChecked));
}

RA2_TEST(physics, ice_arena_surface_grip_coast, Unit) {
    auto measureCoast = [](float gripScale, float& outCoastZ, float& outLatDriftX) {
        auto makeBox = [](float cx, float cy, float cz, float hx, float hy, float hz, float mass, float fric) {
            PhysicsWorld::HullPart p;
            p.mass = mass;
            p.friction = fric;
            p.xyz = {
                cx - hx, cy - hy, cz - hz,  cx + hx, cy - hy, cz - hz,
                cx + hx, cy + hy, cz - hz,  cx - hx, cy + hy, cz - hz,
                cx - hx, cy - hy, cz + hz,  cx + hx, cy - hy, cz + hz,
                cx + hx, cy + hy, cz + hz,  cx - hx, cy + hy, cz + hz,
            };
            return p;
        };
        PhysicsWorld w;
        w.setArenaSurfaceGripScale(gripScale);
        w.addStaticBox({100.f, 0.5f, 100.f}, {0.f, -0.5f, 0.f});
        const V3 org{0.f, 0.30f, 0.f};
        const BodyId ch = w.addDynamicCompound({makeBox(0.f, 0.f, 0.f, 0.5f, 0.15f, 0.6f, 80.f, 0.5f)}, org, 1.f, 0, 0);
        const BodyId wl = w.addDynamicCompound({makeBox(-0.6f, -0.05f, 0.f, 0.08f, 0.2f, 0.2f, 10.f, 0.05f)}, org, 1.f, 0, 1);
        const BodyId wr = w.addDynamicCompound({makeBox( 0.6f, -0.05f, 0.f, 0.08f, 0.2f, 0.2f, 10.f, 0.05f)}, org, 1.f, 0, 2);
        const auto hl = w.addHinge(ch, wl, {org.x - 0.6f, org.y - 0.05f, org.z}, {1.f, 0.f, 0.f});
        const auto hr = w.addHinge(ch, wr, {org.x + 0.6f, org.y - 0.05f, org.z}, {1.f, 0.f, 0.f});
        const auto w0 = w.addMagicWheel(ch, wl, {org.x - 0.6f, org.y - 0.05f, org.z}, {1.f, 0.f, 0.f}, hl, 1.0f, true, 36.f, -1, 0.61f, 0.2f);
        const auto w1 = w.addMagicWheel(ch, wr, {org.x + 0.6f, org.y - 0.05f, org.z}, {1.f, 0.f, 0.f}, hr, 1.0f, true, 36.f, -1, 0.61f, 0.2f);
        for (int i = 0; i < 60; ++i) w.advance(PhysicsWorld::kStep);
        // Push up to speed, release throttle, and measure freewheel coast distance.
        w.setWheelDrive(w0, 2500.f, 1.f);
        w.setWheelDrive(w1, 2500.f, 1.f);
        for (int i = 0; i < 120; ++i) w.advance(PhysicsWorld::kStep);
        const float z0 = w.position(ch).z;
        w.setWheelDrive(w0, 0.f, 0.f);
        w.setWheelDrive(w1, 0.f, 0.f);
        for (int i = 0; i < 240; ++i) w.advance(PhysicsWorld::kStep);
        outCoastZ = std::fabs(w.position(ch).z - z0);

        // Give lateral velocity impulse and measure sideways slide distance.
        const float x0 = w.position(ch).x;
        w.setLinearVelocity(ch, {5.f, 0.f, 0.f});
        for (int i = 0; i < 480; ++i) w.advance(PhysicsWorld::kStep);
        outLatDriftX = std::fabs(w.position(ch).x - x0);
    };

    float coastNorm = 0.f, latNorm = 0.f, coastIce = 0.f, latIce = 0.f;
    measureCoast(1.0f, coastNorm, latNorm);
    measureCoast(0.12f, coastIce, latIce);
    RA2_CHECK_GT(coastIce, coastNorm * 2.0f);
    RA2_CHECK_GT(latIce, latNorm * 2.0f);
    ctx.setNote(fmtNote("coast=%.2f->%.2fm latDrift=%.2f->%.2fm", coastNorm, coastIce, latNorm, latIce));
}

RA2_TEST(physics, spinmotor_stock_torque_and_flat_drag, Unit) {
    auto makeBox = [](float cx, float cy, float cz, float hx, float hy, float hz, float mass) {
        PhysicsWorld::HullPart p;
        p.mass = mass;
        p.friction = 0.3f;
        p.xyz = {
            cx - hx, cy - hy, cz - hz,  cx + hx, cy - hy, cz - hz,
            cx + hx, cy + hy, cz - hz,  cx - hx, cy + hy, cz - hz,
            cx - hx, cy - hy, cz + hz,  cx + hx, cy - hy, cz + hz,
            cx + hx, cy + hy, cz + hz,  cx - hx, cy + hy, cz + hz,
        };
        return p;
    };

    const std::vector<PhysicsWorld::HullPart> heavyParts = {
        makeBox( 1.2f, 0.f,  0.0f, 0.25f, 0.15f, 0.25f, 150.f),
        makeBox(-1.2f, 0.f,  0.0f, 0.25f, 0.15f, 0.25f, 150.f),
        makeBox( 0.0f, 0.f,  1.2f, 0.25f, 0.15f, 0.25f, 150.f),
        makeBox( 0.0f, 0.f, -1.2f, 0.25f, 0.15f, 0.25f, 150.f),
    };

    // 1. Heavy flywheel (~872 kg*m^2) accelerates past 200 rad/s under Dual-Perm torque (67 * 40 = 2680 N*m)
    //    instead of stalling at ~42.8 rad/s under Jolt's inertia-scaled angular damping.
    // 2. With motor off, flat Havok drag (-0.3 * omega) coasts gently rather than losing ~20 rad/s in 2s.
    float wStart = 0.f, wDriven = 0.f, wCoast = 0.f;
    {
        PhysicsWorld w;
        w.setGravity({0, 0, 0});
        const BodyId anchor = w.addStaticBox({0.5f, 0.5f, 0.5f}, {0.f, 0.f, 0.f});
        const BodyId rotor = w.addDynamicCompound(heavyParts, {0.f, 2.f, 0.f}, 1.f, 0, 1);
        const auto h = w.addHinge(anchor, rotor, {0.f, 2.f, 0.f}, {0.f, 1.f, 0.f});
        w.setHingeMotor(h, 200.f, 100000.f);
        for (int i = 0; i < 480; ++i) w.advance(PhysicsWorld::kStep);
        wStart = std::fabs(w.angularVelocity(rotor).y);

        w.setHingeMotor(h, 228.f, 67.f * 40.f);
        for (int i = 0; i < 480; ++i) w.advance(PhysicsWorld::kStep);
        wDriven = std::fabs(w.angularVelocity(rotor).y);

        w.setHingeMotor(h, 0.f, 0.f);
        for (int i = 0; i < 480; ++i) w.advance(PhysicsWorld::kStep);
        wCoast = std::fabs(w.angularVelocity(rotor).y);
    }
    RA2_CHECK_GT(wStart, 195.f);
    RA2_CHECK_GT(wDriven, wStart + 4.f);
    RA2_CHECK_LT(wCoast, wDriven - 0.05f);
    RA2_CHECK_GT(wCoast, wDriven - 1.0f);

    // 3. SpinMotor HP scaling keeps full maxTorque (gain * 40) while scaling top speed (100% -> 50%).
    auto spinAccel = [&](const std::vector<PhysicsWorld::HullPart>& parts, float hpSc, float torque, int steps) {
        PhysicsWorld w;
        w.setGravity({0, 0, 0});
        const BodyId anchor = w.addStaticBox({0.5f, 0.5f, 0.5f}, {0.f, 0.f, 0.f});
        const BodyId rotor = w.addDynamicCompound(parts, {0.f, 2.f, 0.f}, 1.f, 0, 1);
        const auto h = w.addHinge(anchor, rotor, {0.f, 2.f, 0.f}, {0.f, 1.f, 0.f});
        w.setHingeHpScale(h, hpSc);
        w.setHingeMotor(h, 228.f, torque);
        for (int i = 0; i < steps; ++i) w.advance(PhysicsWorld::kStep);
        return std::fabs(w.angularVelocity(rotor).y);
    };
    const float wHeavyFull = spinAccel(heavyParts, 1.0f, 67.f * 40.f, 240);
    const float wHeavyHalf = spinAccel(heavyParts, 0.5f, 67.f * 40.f, 240);
    RA2_CHECK_GT(wHeavyFull, 2.5f);
    RA2_CHECK_NEAR(wHeavyHalf, wHeavyFull, 0.15f);

    const std::vector<PhysicsWorld::HullPart> lightParts = {makeBox(0.f, 0.f, 0.f, 0.25f, 0.1f, 0.25f, 5.f)};
    const float wLightFull = spinAccel(lightParts, 1.0f, 200.f, 240);
    const float wLightHalf = spinAccel(lightParts, 0.5f, 200.f, 240);
    RA2_CHECK_NEAR(wLightFull, 228.f, 2.0f);
    RA2_CHECK_NEAR(wLightHalf, 114.f, 2.0f);

    ctx.setNote(fmtNote("wStart=%.1f wDriven=%.1f wCoast=%.1f heavy=%.2f/%.2f light=%.1f/%.1f",
                        wStart, wDriven, wCoast, wHeavyFull, wHeavyHalf, wLightFull, wLightHalf));
}

RA2_TEST(physics, render_pose_interpolation, Unit) {
    PhysicsWorld w;
    const BodyId box = w.addDynamicBox({0.25f, 0.25f, 0.25f}, {0.f, 5.0f, 0.f}, 10.f);
    RA2_REQUIRE_NE(box, kInvalidBody);

    RA2_CHECK_EQ(w.advance(PhysicsWorld::kStep * 2.0f), 2);
    const V3 pPrev = w.origin(box);

    // Advance by 1.5 steps -> runs 1 step, leaves 0.5 step in accumulator.
    RA2_CHECK_EQ(w.advance(PhysicsWorld::kStep * 1.5f), 1);
    const float alpha = w.interpAlpha();
    RA2_CHECK_GT(alpha, 0.45f);
    RA2_CHECK_LT(alpha, 0.55f);

    const V3 pCur = w.origin(box);
    V3 pMid{}, pEnd{};
    Quat4 qMid{}, qEnd{};
    w.interpolatedPose(box, alpha, pMid, qMid);
    w.interpolatedPose(box, 1.0f, pEnd, qEnd);

    RA2_CHECK_LT(pCur.y, pPrev.y);
    RA2_CHECK_LT(pMid.y, pPrev.y);
    RA2_CHECK_GT(pMid.y, pCur.y);
    RA2_CHECK_NEAR(pEnd.y, pCur.y, 1e-5f);

    // Verify adaptive maxSteps cap limits steps per frame cleanly.
    const int capped = w.advance(0.1f, 4);
    RA2_CHECK_LE(capped, 4);

    // Offset high-RPM spinner (S3-like, pivot 1.78 m from shape origin at 127.25 rad/s):
    // interpolating in COM space must avoid the ~6.2 cm origin-lerp chord wobble.
    float maxMidAnchorErr = 0.f;
    {
        PhysicsWorld sw;
        const BodyId chassis = sw.addStaticBox({0.6f, 0.5f, 0.8f}, {0.f, 1.0f, 0.f});
        const V3 pivot{-0.10f, 0.705f, 1.63f};
        std::vector<float> pts;
        for (int sx : {-1, 1})
            for (int sy : {-1, 1})
                for (int sz : {-1, 1})
                    pts.insert(pts.end(), {pivot.x + sx * 0.03f, pivot.y + sy * 0.45f, pivot.z + sz * 0.45f});
        PhysicsWorld::HullPart part;
        part.xyz = std::move(pts);
        part.mass = 45.f;
        part.friction = 0.5f;
        const BodyId disc = sw.addDynamicCompound({part}, {0.f, 0.f, 0.f}, 0.5f, 0, 1, 45.f);
        const auto h = sw.addHinge(chassis, disc, pivot, {1.f, 0.f, 0.f}, -1, 0.f, false, 0.f, 0.f, 0.f);
        sw.setHingeMotor(h, 127.25f, 4900.f, 1.f);
        auto quatRot = [](Quat4 q, V3 v) -> V3 {
            const float tx = 2.f * (q.y * v.z - q.z * v.y);
            const float ty = 2.f * (q.z * v.x - q.x * v.z);
            const float tz = 2.f * (q.x * v.y - q.y * v.x);
            return {v.x + q.w * tx + (q.y * tz - q.z * ty),
                    v.y + q.w * ty + (q.z * tx - q.x * tz),
                    v.z + q.w * tz + (q.x * ty - q.y * tx)};
        };
        for (int i = 0; i < 240; ++i) {
            sw.advance(PhysicsWorld::kStep);
            if (i < 180) continue;
            V3 dp{}; Quat4 dq{};
            sw.interpolatedPose(disc, 0.5f, dp, dq);
            const V3 rp = quatRot(dq, pivot);
            const float dx = (dp.x + rp.x) - pivot.x;
            const float dy = (dp.y + rp.y) - pivot.y;
            const float dz = (dp.z + rp.z) - pivot.z;
            maxMidAnchorErr = std::max(maxMidAnchorErr, std::sqrt(dx * dx + dy * dy + dz * dz));
        }
        RA2_CHECK_LT(maxMidAnchorErr, 0.001f);
    }
    ctx.setNote(fmtNote("yPrev=%.5f yMid=%.5f yCur=%.5f alpha=%.2f capped=%d spinnerMidErr=%.5fm",
                        pPrev.y, pMid.y, pCur.y, alpha, capped, maxMidAnchorErr));
}

RA2_TEST(physics, ra2_physics_parity_patch, Unit) {
    // 1. Default world gravity is -12.0 m/s^2 (retail PhysicsManager 0x004AC2E0).
    {
        PhysicsWorld w;
        const BodyId box = w.addDynamicBox({0.25f, 0.25f, 0.25f}, {0.f, 10.f, 0.f}, 10.f);
        for (int i = 0; i < 60; ++i) w.advance(PhysicsWorld::kStep);  // 0.25 s
        const float vy = w.linearVelocity(box).y;
        RA2_CHECK_NEAR(vy, -3.0f, 0.15f);
    }

    // 2. Effective SpinMotor speed curve (0.68 slope above 35 rad/s).
    RA2_CHECK_NEAR(ra2EffectiveSpinSpeed(10.f), 10.f, 1e-4f);
    RA2_CHECK_NEAR(ra2EffectiveSpinSpeed(35.f), 35.f, 1e-4f);
    RA2_CHECK_NEAR(ra2EffectiveSpinSpeed(60.f), 52.0f, 1e-3f);
    RA2_CHECK_NEAR(ra2EffectiveSpinSpeed(194.f), 143.12f, 1e-3f);
    RA2_CHECK_NEAR(ra2EffectiveSpinSpeed(100.f), 79.2f, 1e-3f);
    RA2_CHECK_NEAR(ra2EffectiveSpinSpeed(150.f), 113.2f, 1e-3f);
    RA2_CHECK_NEAR(ra2EffectiveSpinSpeed(300.f), 215.2f, 1e-3f);
    RA2_CHECK_NEAR(ra2EffectiveSpinSpeed(-194.f), -143.12f, 1e-3f);

    auto makeBox = [](float cx, float cy, float cz, float hx, float hy, float hz, float mass, float fric = 0.05f) {
        PhysicsWorld::HullPart p;
        p.mass = mass;
        p.friction = fric;
        p.xyz = {
            cx - hx, cy - hy, cz - hz,  cx + hx, cy - hy, cz - hz,
            cx + hx, cy + hy, cz - hz,  cx - hx, cy + hy, cz - hz,
            cx - hx, cy - hy, cz + hz,  cx + hx, cy - hy, cz + hz,
            cx + hx, cy + hy, cz + hz,  cx - hx, cy + hy, cz + hz,
        };
        return p;
    };

    // 3. Airborne MagicMobility drag (-0.10 * mass * v).
    float vAirPlain = 0.f, vAirMagic = 0.f;
    {
        PhysicsWorld w;
        w.setGravity({0.f, 0.f, 0.f});
        const BodyId plain = w.addDynamicCompound({makeBox(0.f, 0.f, 0.f, 0.5f, 0.2f, 0.5f, 100.f)}, {0.f, 5.f, -3.f}, 1.f, 0, 0);
        const BodyId magic = w.addDynamicCompound({makeBox(0.f, 0.f, 0.f, 0.5f, 0.2f, 0.5f, 100.f)}, {0.f, 5.f,  3.f}, 1.f, 1, 0);
        const BodyId wh = w.addDynamicCompound({makeBox(0.f, 0.f, 0.f, 0.1f, 0.2f, 0.2f, 5.f)}, {0.6f, 5.f, 3.f}, 1.f, 1, 1);
        const auto h = w.addHinge(magic, wh, {0.6f, 5.f, 3.f}, {1.f, 0.f, 0.f});
        w.addMagicWheel(magic, wh, {0.6f, 5.f, 3.f}, {1.f, 0.f, 0.f}, h, 1.f, true);
        w.setLinearVelocity(plain, {10.f, 0.f, 0.f});
        w.setLinearVelocity(magic, {10.f, 0.f, 0.f});
        w.setLinearVelocity(wh, {10.f, 0.f, 0.f});
        for (int i = 0; i < 240; ++i) w.advance(PhysicsWorld::kStep);  // 1.0 s
        vAirPlain = w.linearVelocity(plain).x;
        vAirMagic = w.linearVelocity(magic).x;
    }
    RA2_CHECK_LT(vAirMagic, vAirPlain - 0.5f);
    RA2_CHECK_NEAR(vAirMagic, 9.05f, 0.35f);

    // 4. Mass-scaled grounded drag (-1.0 * mass * v): 600 kg reaches ~1/3 speed of 200 kg under same push force.
    auto termSpeed = [&](float chMass) {
        PhysicsWorld w;
        w.addStaticBox({120.f, 0.5f, 20.f}, {0.f, -0.5f, 0.f});
        const BodyId ch = w.addDynamicCompound({makeBox(0.f, 0.f, 0.f, 0.6f, 0.18f, 0.5f, chMass)}, {0.f, 0.30f, 0.f}, 1.f, 0, 0);
        const BodyId wl = w.addDynamicCompound({makeBox(0.f, 0.f, 0.f, 0.2f, 0.20f, 0.1f, 5.f)}, {0.f, 0.20f, -0.6f}, 1.f, 0, 1);
        const BodyId wr = w.addDynamicCompound({makeBox(0.f, 0.f, 0.f, 0.2f, 0.20f, 0.1f, 5.f)}, {0.f, 0.20f,  0.6f}, 1.f, 0, 2);
        const auto hl = w.addHinge(ch, wl, {0.f, 0.20f, -0.6f}, {0.f, 0.f, -1.f});
        const auto hr = w.addHinge(ch, wr, {0.f, 0.20f,  0.6f}, {0.f, 0.f, -1.f});
        const auto mwl = w.addMagicWheel(ch, wl, {0.f, 0.20f, -0.6f}, {0.f, 0.f, -1.f}, hl, 1.f, true, 36.f, -1, 0.61f, 0.2f);
        const auto mwr = w.addMagicWheel(ch, wr, {0.f, 0.20f,  0.6f}, {0.f, 0.f, -1.f}, hr, 1.f, true, 36.f, -1, 0.61f, 0.2f);
        for (int i = 0; i < 60; ++i) w.advance(PhysicsWorld::kStep);
        w.setWheelDrive(mwl, 1500.f, 1.f);
        w.setWheelDrive(mwr, 1500.f, 1.f);
        for (int i = 0; i < 960; ++i) w.advance(PhysicsWorld::kStep);  // 4.0 s
        return std::fabs(w.linearVelocity(ch).x);
    };
    const float v200 = termSpeed(200.f);
    const float v600 = termSpeed(600.f);
    RA2_CHECK_GT(v200, v600 * 2.0f);
    RA2_CHECK_LT(v600, v200 * 0.45f);

    // 5. Grounded 10 rad/s angular velocity limiter decelerates faster above 10 rad/s than below.
    float dropHigh = 0.f, dropLow = 0.f;
    {
        PhysicsWorld w;
        w.addStaticBox({60.f, 0.5f, 60.f}, {0.f, -0.5f, 0.f});
        const BodyId ch = w.addDynamicCompound({makeBox(0.f, 0.f, 0.f, 0.6f, 0.18f, 0.6f, 100.f)}, {0.f, 0.30f, 0.f}, 1.f, 0, 0);
        const BodyId wl = w.addDynamicCompound({makeBox(0.f, 0.f, 0.f, 0.2f, 0.20f, 0.1f, 5.f)}, {0.f, 0.20f, -0.65f}, 1.f, 0, 1);
        const BodyId wr = w.addDynamicCompound({makeBox(0.f, 0.f, 0.f, 0.2f, 0.20f, 0.1f, 5.f)}, {0.f, 0.20f,  0.65f}, 1.f, 0, 2);
        const auto hl = w.addHinge(ch, wl, {0.f, 0.20f, -0.65f}, {0.f, 0.f, -1.f});
        const auto hr = w.addHinge(ch, wr, {0.f, 0.20f,  0.65f}, {0.f, 0.f, -1.f});
        w.addMagicWheel(ch, wl, {0.f, 0.20f, -0.65f}, {0.f, 0.f, -1.f}, hl, 1.f, true, 36.f, -1, 0.61f, 0.2f);
        w.addMagicWheel(ch, wr, {0.f, 0.20f,  0.65f}, {0.f, 0.f, -1.f}, hr, 1.f, true, 36.f, -1, 0.61f, 0.2f);
        for (int i = 0; i < 60; ++i) w.advance(PhysicsWorld::kStep);

        w.setAngularVelocity(ch, {0.f, 20.f, 0.f});
        for (int i = 0; i < 60; ++i) w.advance(PhysicsWorld::kStep);  // 0.25 s
        dropHigh = 20.f - w.angularVelocity(ch).y;

        w.setAngularVelocity(ch, {0.f, 8.f, 0.f});
        for (int i = 0; i < 60; ++i) w.advance(PhysicsWorld::kStep);  // 0.25 s
        dropLow = 8.f - w.angularVelocity(ch).y;
    }
    RA2_CHECK_GT(dropHigh, dropLow * 1.5f);

    ctx.setNote(fmtNote("air=%.2f/%.2f term=%.2f/%.2f angDrop=%.2f/%.2f",
                        vAirPlain, vAirMagic, v200, v600, dropHigh, dropLow));
}

RA2_TEST(physics, horizontal_flail_spinner_stability, Unit) {
    auto makeBox = [](float cx, float cy, float cz, float hx, float hy, float hz, float mass, float fric = 0.5f) {
        PhysicsWorld::HullPart p;
        p.mass = mass;
        p.friction = fric;
        p.xyz = {
            cx - hx, cy - hy, cz - hz,  cx + hx, cy - hy, cz - hz,
            cx + hx, cy + hy, cz - hz,  cx - hx, cy + hy, cz - hz,
            cx - hx, cy - hy, cz + hz,  cx + hx, cy - hy, cz + hz,
            cx + hx, cy + hy, cz + hz,  cx - hx, cy + hy, cz + hz,
        };
        return p;
    };

    PhysicsWorld w;
    w.addStaticBox({60.f, 0.5f, 60.f}, {0.f, -0.5f, 0.f});

    // Grounded 200 kg 2WD chassis + wheels at z = +/-0.55 m.
    const BodyId ch = w.addDynamicCompound({makeBox(0.f, 0.f, 0.f, 0.55f, 0.18f, 0.5f, 200.f)}, {0.f, 0.30f, 0.f}, 1.f, 0, 0);
    const BodyId wl = w.addDynamicCompound({makeBox(0.f, 0.f, 0.f, 0.2f, 0.20f, 0.1f, 5.f)}, {0.f, 0.20f, -0.55f}, 1.f, 0, 1);
    const BodyId wr = w.addDynamicCompound({makeBox(0.f, 0.f, 0.f, 0.2f, 0.20f, 0.1f, 5.f)}, {0.f, 0.20f,  0.55f}, 1.f, 0, 2);
    const auto hl = w.addHinge(ch, wl, {0.f, 0.20f, -0.55f}, {0.f, 0.f, -1.f});
    const auto hr = w.addHinge(ch, wr, {0.f, 0.20f,  0.55f}, {0.f, 0.f, -1.f});
    w.addMagicWheel(ch, wl, {0.f, 0.20f, -0.55f}, {0.f, 0.f, -1.f}, hl, 1.f, true, 36.f, -1, 0.61f, 0.2f);
    w.addMagicWheel(ch, wr, {0.f, 0.20f,  0.55f}, {0.f, 0.f, -1.f}, hr, 1.f, true, 36.f, -1, 0.61f, 0.2f);

    // Horizontal Y-axis spinner bar (30 kg) driven at Dual Perm stats (200 speed, 68 gain -> 2720 N*m).
    const BodyId sp = w.addDynamicCompound({makeBox(0.f, 0.f, 0.f, 0.9f, 0.05f, 0.15f, 30.f)}, {0.f, 0.55f, 0.f}, 1.f, 0, 3);
    const auto hSpin = w.addHinge(ch, sp, {0.f, 0.55f, 0.f}, {0.f, 1.f, 0.f});
    RA2_REQUIRE(hSpin >= 0);

    // Four passive hinged flails (4 kg each at r = 1.1 m, free hinge with 0 torque).
    const float fx[4] = { 1.1f, -1.1f,  0.0f,  0.0f};
    const float fz[4] = { 0.0f,  0.0f,  1.1f, -1.1f};
    BodyId flails[4]{};
    for (int k = 0; k < 4; ++k) {
        flails[k] = w.addDynamicCompound({makeBox(0.f, 0.f, 0.f, 0.12f, 0.08f, 0.12f, 4.f)},
                                         {fx[k], 0.55f, fz[k]}, 1.f, 0, 4 + k);
        const auto hf = w.addHinge(sp, flails[k], {fx[k], 0.55f, fz[k]}, {0.f, 1.f, 0.f});
        RA2_REQUIRE(hf >= 0);
        w.setHingeMotor(hf, 0.f, 0.f, 0.f);
    }

    // Settle for 0.25s, then spin up for 2.0s.
    for (int i = 0; i < 60; ++i) w.advance(PhysicsWorld::kStep);
    w.setHingeMotor(hSpin, ra2EffectiveSpinSpeed(200.f), 68.f * 40.f, 1.f);
    for (int i = 0; i < 480; ++i) w.advance(PhysicsWorld::kStep);

    const float wSpin = std::fabs(w.angularVelocity(sp).y);
    const float wCh = std::fabs(w.angularVelocity(ch).y);
    const V3 chPos = w.position(ch);
    const Quat4 chQ = w.orientation(ch);
    const float upY = 1.f - 2.f * (chQ.x * chQ.x + chQ.z * chQ.z);

    RA2_CHECK(std::isfinite(chPos.x) && std::isfinite(chPos.y) && std::isfinite(chPos.z));
    for (int k = 0; k < 4; ++k) {
        const V3 fp = w.position(flails[k]);
        RA2_CHECK(std::isfinite(fp.x) && std::isfinite(fp.y) && std::isfinite(fp.z));
    }
    RA2_CHECK_GT(upY, 0.85f);
    RA2_CHECK_GT(wSpin, 40.f);
    RA2_CHECK_LT(wCh, wSpin * 0.15f);
    ctx.setNote(fmtNote("wSpin=%.2f wCh=%.2f upY=%.3f", wSpin, wCh, upY));
}

RA2_TEST(physics, razercrusher_hinge_polarity_and_limits, ModAssets) {
    namespace fs = std::filesystem;
    const fs::path rw2004 = fs::path(ctx.env.stockRoot).parent_path() / "RA2 RW2004";
    const fs::path gmfPath = rw2004 / "Components" / "razer" / "razercrusher.gmf";
    if (!fs::is_regular_file(gmfPath)) {
        ctx.skip("RA2 RW2004 razercrusher.gmf not installed");
        return;
    }
    const ra2::GmfModel m = ra2::loadGmfFile(gmfPath.string());
    RA2_REQUIRE(!m.hinges.empty());
    const ra2::GmfHinge& hg = m.hinges[0];
    const ra2::Vec3 canon = m.canonicalMotorAxis(hg);
    const float axDot = canon.x * hg.axis.x + canon.y * hg.axis.y + canon.z * hg.axis.z;
    const bool axisFlipped = axDot < 0.f;
    // Retail HingeController::Tick() (0x00481450) negates motor vel when any axis component < -0.5.
    RA2_CHECK(axisFlipped);
    RA2_CHECK_GT(canon.z, 0.9f);
    const float joltMin = axisFlipped ? -hg.maxLimit : hg.minLimit;
    const float joltMax = axisFlipped ? -hg.minLimit : hg.maxLimit;
    RA2_CHECK_NEAR(joltMin, -1.2f, 0.01f);
    RA2_CHECK_NEAR(joltMax, 0.0f, 0.01f);

    // Measure actual claw movement for Ming 3 (mount=1) and Razer (mount=2) under Lefthook = -1 vs +1.
    ra2::ComponentCatalog cat;
    cat.loadStatsDir((rw2004 / "Components").string());
    auto testBot = [&](const std::string& file, int servoComp) -> std::string {
        const fs::path bp = rw2004 / "Robot Designs" / file;
        if (!fs::is_regular_file(bp)) return file + ":missing";
        const ra2::Bot bot = ra2::loadBotFile(bp.string());
        const ra2::AssembledBot ab = ra2::assembleBot(bot, cat, (rw2004 / "Components").string());
        const ra2::PlacedPart* sp = nullptr;
        for (const auto& p : ab.parts) if (p.componentIndex == servoComp) { sp = &p; break; }
        if (!sp || !sp->model || sp->model->hinges.empty()) return file + ":no-servo";

        // Compute claw subtree centroid in RA2 model space, then map to Jolt (z negated, nose = 0 for both? check bindings).
        const auto& sh = sp->model->hinges[0];
        auto xformPt = [](const ra2::Mat4& tm, ra2::Vec3 v) {
            return ra2::Vec3{
                v.x * tm.m[0][0] + v.y * tm.m[1][0] + v.z * tm.m[2][0] + tm.m[3][0],
                v.x * tm.m[0][1] + v.y * tm.m[1][1] + v.z * tm.m[2][1] + tm.m[3][1],
                v.x * tm.m[0][2] + v.y * tm.m[1][2] + v.z * tm.m[2][2] + tm.m[3][2],
            };
        };
        auto xformDir = [](const ra2::Mat4& tm, ra2::Vec3 v) {
            return ra2::Vec3{
                v.x * tm.m[0][0] + v.y * tm.m[1][0] + v.z * tm.m[2][0],
                v.x * tm.m[0][1] + v.y * tm.m[1][1] + v.z * tm.m[2][1],
                v.x * tm.m[0][2] + v.y * tm.m[1][2] + v.z * tm.m[2][2],
            };
        };
        // Find child subtree of servoComp.
        std::vector<uint8_t> inSub(bot.components.size(), 0);
        inSub[servoComp] = 1;
        bool chg = true;
        while (chg) {
            chg = false;
            for (size_t i = 0; i < bot.components.size(); ++i) {
                const int par = bot.components[i].parent;
                if (!inSub[i] && par >= 0 && inSub[par]) { inSub[i] = 1; chg = true; }
            }
        }
        inSub[servoComp] = 0;
        // Build simple centroid of claw tip (farthest child from pivot).
        const ra2::Vec3 pivRa2 = xformPt(sp->world, sh.point);
        ra2::Vec3 tipRa2 = pivRa2;
        float bestD2 = 0.f;
        for (const auto& p : ab.parts) {
            if (!inSub[p.componentIndex]) continue;
            const ra2::Vec3 pt{p.world.m[3][0], p.world.m[3][1], p.world.m[3][2]};
            const float d2 = (pt.x - pivRa2.x) * (pt.x - pivRa2.x) +
                             (pt.y - pivRa2.y) * (pt.y - pivRa2.y) +
                             (pt.z - pivRa2.z) * (pt.z - pivRa2.z);
            if (d2 > bestD2) { bestD2 = d2; tipRa2 = pt; }
        }
        // Build raw Jolt axis (with nose=0, matching RW2004 Bindings nose=2*pi).
        const auto* stServo = cat.statsFor(bot.components[servoComp].file);
        const std::string masterServo = (stServo && !stServo->masterBody.empty())
            ? stServo->masterBody
            : cat.masterFor(bot.components[servoComp].file);
        const bool mountedOnB2 = ra2::isHingedComponentMountedOnB2(*sp->model, masterServo, sh);
        const ra2::Vec3 localAx = sp->model->canonicalMotorAxis(sh, mountedOnB2, sp->world);
        const bool flipped = (localAx.x * sh.axis.x + localAx.y * sh.axis.y + localAx.z * sh.axis.z) < 0.f;
        ra2::Vec3 axRa2 = xformDir(sp->world, localAx);
        // Z-reflection to Jolt space (matching scene_loader.cpp).
        const V3 pivJ{pivRa2.x, pivRa2.y, -pivRa2.z};
        const V3 tipJ{tipRa2.x, tipRa2.y, -tipRa2.z};
        const V3 axJ{axRa2.x, axRa2.y, -axRa2.z};
        const float loL = flipped ? -sh.maxLimit : sh.minLimit;
        const float hiL = flipped ? -sh.minLimit : sh.maxLimit;

        // Simulate full LittleMetalFriend sequence: open (+1.0) -> close (-1.0) -> re-open (+1.0).
        int leftIdx = -1;
        for (const auto& c : bot.controls) if (c.name == "Lefthook") leftIdx = (c.kind[0] << 4) | (c.kind[1] & 0xF);
        auto evalVel = [&](float lh) {
            std::vector<float> sig(65, 0.f);
            if (leftIdx >= 0) sig[leftIdx] = lh;
            return -1.0f * evalLinksRectified(bot.links, servoComp, sig) * 2.0f;
        };

        PhysicsWorld w;
        const BodyId base = w.addStaticBox({0.2f, 0.2f, 0.2f}, pivJ);
        const BodyId arm = w.addDynamicBox({0.1f, 0.1f, 0.1f}, tipJ, 15.0f);
        const auto h = w.addHinge(base, arm, pivJ, axJ, -1, 0.f, true, loL, hiL, 0.f);

        const float velOpen = evalVel(+1.0f);
        const float velClose = evalVel(-1.0f);
        w.setHingeServo(h, velOpen, 5000.f, 8000.f, 1.f);
        for (int s = 0; s < 240; ++s) w.advance(PhysicsWorld::kStep);
        const float angOpen = w.hingeAngle(h);
        const V3 tipOpen = w.position(arm);

        w.setHingeServo(h, velClose, 5000.f, 8000.f, 1.f);
        for (int s = 0; s < 240; ++s) w.advance(PhysicsWorld::kStep);
        const float angClose = w.hingeAngle(h);
        const V3 tipClose = w.position(arm);

        w.setHingeServo(h, velOpen, 5000.f, 8000.f, 1.f);
        for (int s = 0; s < 240; ++s) w.advance(PhysicsWorld::kStep);
        const float angReopen = w.hingeAngle(h);

        RA2_CHECK(std::isfinite(angOpen) && std::isfinite(angClose) && std::isfinite(angReopen));
        if (file == "Ming 3.bot") {
            RA2_CHECK_LT(std::fabs(angOpen), 0.15f);
            RA2_CHECK_LE(angClose, -0.9f);
            RA2_CHECK_LT(tipClose.y, tipOpen.y - 0.5f);
            RA2_CHECK_GT(angReopen, -0.15f);
        } else if (file == "Razer.bot") {
            RA2_CHECK_LE(angOpen, -0.9f);
            RA2_CHECK_GT(tipOpen.y, tipJ.y + 0.3f);
            RA2_CHECK_GT(angClose, -0.15f);
            RA2_CHECK_LT(tipClose.y, tipOpen.y - 0.3f);
            RA2_CHECK_LE(angReopen, -0.9f);
        }
        return fmtNote("%s(open=%.2f close=%.2f reopen=%.2f y0=%.2f yOpen=%.2f yClose=%.2f)",
                       file.c_str(), angOpen, angClose, angReopen, tipJ.y, tipOpen.y, tipClose.y);
    };

    const std::string mingNote = testBot("Ming 3.bot", 8);
    const std::string razerNote = testBot("Razer.bot", 30);
    ctx.setNote(mingNote + " | " + razerNote);
}

RA2_TEST(physics, tank_turn_agility_and_no_drift, Unit) {
    auto makeBox = [](float hx, float hy, float hz, float mass, float fric) {
        PhysicsWorld::HullPart p;
        p.mass = mass;
        p.friction = fric;
        p.xyz = {
            -hx, -hy, -hz,   hx, -hy, -hz,
             hx,  hy, -hz,  -hx,  hy, -hz,
            -hx, -hy,  hz,   hx, -hy,  hz,
             hx,  hy,  hz,  -hx,  hy,  hz,
        };
        return p;
    };
    auto makeWheel = [](float radius, float halfW, float mass, float fric) {
        PhysicsWorld::HullPart whp;
        whp.mass = mass;
        whp.friction = fric;
        for (int k = 0; k < 12; ++k) {
            const float a = static_cast<float>(k) * (2.f * 3.14159265f / 12.f);
            const float wx = radius * std::cos(a);
            const float wy = radius * std::sin(a);
            whp.xyz.insert(whp.xyz.end(), {wx, wy, -halfW, wx, wy, halfW});
        }
        return whp;
    };

    // 4WD heavy tank-drive bot matching modest 4x TWM3Rdrive parameters (300 kg, wheelbase 1.30 m,
    // track 1.02 m, resistance 0.30, grip 0.80, wheel hull friction 0.01 on 0.5 floor).
    PhysicsWorld w;
    w.addStaticBox({60.f, 0.5f, 60.f}, {0.f, -0.5f, 0.f});
    const BodyId ch = w.addDynamicCompound({makeBox(0.65f, 0.16f, 0.42f, 280.f, 0.5f)}, {0.f, 0.28f, 0.f}, 1.f, 0, 0);
    const float wxOff[4] = {-0.65f, 0.65f, -0.65f, 0.65f};
    const float wzOff[4] = {-0.51f, -0.51f, 0.51f, 0.51f};
    PhysicsWorld::WheelId mw[4] = {-1, -1, -1, -1};
    for (int i = 0; i < 4; ++i) {
        const float axisSign = (wzOff[i] < 0.f) ? -1.f : 1.f;
        const BodyId wb = w.addDynamicCompound({makeWheel(0.20f, 0.08f, 5.f, 0.01f)},
                                               {wxOff[i], 0.20f, wzOff[i]}, 1.f, 0, i + 1);
        const auto h = w.addHinge(ch, wb, {wxOff[i], 0.20f, wzOff[i]}, {0.f, 0.f, axisSign});
        mw[i] = w.addMagicWheel(ch, wb, {wxOff[i], 0.20f, wzOff[i]}, {0.f, 0.f, axisSign},
                                h, 0.80f, true, 26.f, -1, 0.61f, 0.30f);
    }
    for (int i = 0; i < 60; ++i) w.advance(PhysicsWorld::kStep);

    auto yawFromQuat = [](const Quat4& q) {
        const float siny = 2.f * (q.w * q.y + q.x * q.z);
        const float cosy = 1.f - 2.f * (q.y * q.y + q.z * q.z);
        return std::atan2(siny, cosy);
    };

    // 1. Modest turning drive (1000 N per wheel) must turn smoothly without a static-friction wall.
    const float yaw0 = yawFromQuat(w.orientation(ch));
    for (int i = 0; i < 4; ++i) {
        w.setWheelDrive(mw[i], 1000.f, 1.f);
    }
    float totalYaw = 0.f;
    float prevYaw = yaw0;
    float peakWy = 0.f;
    for (int i = 0; i < 360; ++i) {  // 1.5 s
        w.advance(PhysicsWorld::kStep);
        const float cur = yawFromQuat(w.orientation(ch));
        float d = cur - prevYaw;
        while (d > 3.14159265f) d -= 6.2831853f;
        while (d < -3.14159265f) d += 6.2831853f;
        totalYaw += std::fabs(d);
        prevYaw = cur;
        peakWy = std::max(peakWy, std::fabs(w.angularVelocity(ch).y));
    }
    const float turnDeg = totalYaw * (180.f / 3.14159265f);
    RA2_CHECK_GE(peakWy, 1.2f);
    RA2_CHECK_GE(turnDeg, 60.f);

    // 2. Releasing turn input must decay yaw angular velocity rapidly (< 0.5 rad/s within 0.5 s).
    for (int i = 0; i < 4; ++i) w.setWheelDrive(mw[i], 0.f, 0.f);
    for (int i = 0; i < 120; ++i) w.advance(PhysicsWorld::kStep);  // 0.5 s
    const float wyAfterStop = std::fabs(w.angularVelocity(ch).y);
    RA2_CHECK_LT(wyAfterStop, 0.5f);

    // 3. Driving forward + turning must keep sideways slip tightly damped (no 7.1.3 drift).
    for (int i = 0; i < 4; ++i) {
        const bool left = (wzOff[i] < 0.f);
        // Left wheels push forward (axisSign = -1 -> +drive goes -X? Keep consistent with hinge polarity):
        // Drive both forward, right side stronger to arc while moving.
        const float driveN = left ? 1000.f : -2000.f;
        w.setWheelDrive(mw[i], driveN, left ? 1.f : -1.f);
    }
    float maxSideSlip = 0.f;
    for (int i = 0; i < 240; ++i) {  // 1.0 s
        w.advance(PhysicsWorld::kStep);
        const Quat4 q = w.orientation(ch);
        const V3 v = w.linearVelocity(ch);
        // Local Z axis (sideways axis perpendicular to X forward) in world XZ plane:
        const float szx = 2.f * (q.x * q.z + q.w * q.y);
        const float szz = 1.f - 2.f * (q.x * q.x + q.y * q.y);
        const float sideV = std::fabs(v.x * szx + v.z * szz);
        maxSideSlip = std::max(maxSideSlip, sideV);
    }
    // Peak transient during a sudden 1000 N / -2000 N differential arc on grip=0.80 (~0.58 m/s)
    // stays well below the undamped power-slide regime (~1.5 m/s).
    RA2_CHECK_LT(maxSideSlip, 0.75f);

    ctx.setNote(fmtNote("turnDeg=%.1f peakWy=%.2f stopWy=%.2f maxSide=%.3f",
                        turnDeg, peakWy, wyAfterStop, maxSideSlip));
}

RA2_TEST(physics, magic_mobility_angular_brake_stability, Unit) {
    auto makeBox = [](float hx, float hy, float hz, float mass, float fric) {
        PhysicsWorld::HullPart p;
        p.mass = mass;
        p.friction = fric;
        p.xyz = {
            -hx, -hy, -hz,   hx, -hy, -hz,   hx,  hy, -hz,  -hx,  hy, -hz,
            -hx, -hy,  hz,   hx, -hy,  hz,   hx,  hy,  hz,  -hx,  hy,  hz,
        };
        return p;
    };
    auto makeWheel = [](float r, float hw, float mass, float fric) {
        PhysicsWorld::HullPart p;
        p.mass = mass;
        p.friction = fric;
        constexpr int kSides = 12;
        for (int s = 0; s < kSides; ++s) {
            const float a = (2.f * 3.14159265f * static_cast<float>(s)) / static_cast<float>(kSides);
            const float x = std::cos(a) * r;
            const float y = std::sin(a) * r;
            p.xyz.insert(p.xyz.end(), {x, y, -hw, x, y, hw});
        }
        return p;
    };

    // High attached mass (heavy 294 kg shell) over a compact light chassis (Tempest / BW-Robokilase regime).
    // Before clamping the grounded quadratic brake (b1=3) and 10 rad/s cap in applyMagicDrive(),
    // |w| > 5 rad/s triggered explicit-Euler sign-flip explosions past 200+ rad/s and 55+ m/s.
    PhysicsWorld w;
    w.addStaticBox({60.f, 0.5f, 60.f}, {0.f, -0.5f, 0.f});
    const BodyId ch = w.addDynamicCompound({makeBox(0.28f, 0.08f, 0.25f, 35.f, 0.5f)}, {0.f, 0.20f, 0.f}, 1.f, 0, 0);
    const BodyId shell = w.addDynamicCompound({makeBox(0.55f, 0.12f, 0.55f, 294.f, 0.3f)}, {0.f, 0.45f, 0.f}, 1.f, 0, 1);
    const auto sh = w.addHinge(ch, shell, {0.f, 0.32f, 0.f}, {0.f, 1.f, 0.f});
    RA2_REQUIRE_GE(sh, 0);

    const float wzOff[2] = {-0.26f, 0.26f};
    for (int i = 0; i < 2; ++i) {
        const float axisSign = (wzOff[i] < 0.f) ? -1.f : 1.f;
        const BodyId wb = w.addDynamicCompound({makeWheel(0.18f, 0.05f, 8.f, 0.1f)},
                                               {0.f, 0.18f, wzOff[i]}, 1.f, 0, i + 2);
        const auto h = w.addHinge(ch, wb, {0.f, 0.18f, wzOff[i]}, {0.f, 0.f, axisSign});
        const auto mw = w.addMagicWheel(ch, wb, {0.f, 0.18f, wzOff[i]}, {0.f, 0.f, axisSign},
                                        h, 1.0f, true, 20.f, -1, 0.61f, 0.2f);
        RA2_REQUIRE_GE(mw, 0);
    }
    for (int i = 0; i < 40; ++i) w.advance(PhysicsWorld::kStep);

    w.setAngularVelocity(ch, {8.f, 16.f, -8.f});
    float maxLinSpd = 0.f;
    float maxAngSpd = 0.f;
    for (int i = 0; i < 120; ++i) {
        w.advance(PhysicsWorld::kStep);
        const V3 lv = w.linearVelocity(ch);
        const V3 av = w.angularVelocity(ch);
        RA2_REQUIRE(std::isfinite(lv.x) && std::isfinite(lv.y) && std::isfinite(lv.z));
        RA2_REQUIRE(std::isfinite(av.x) && std::isfinite(av.y) && std::isfinite(av.z));
        maxLinSpd = std::max(maxLinSpd, std::sqrt(lv.x * lv.x + lv.y * lv.y + lv.z * lv.z));
        maxAngSpd = std::max(maxAngSpd, std::sqrt(av.x * av.x + av.y * av.y + av.z * av.z));
    }
    const V3 avEnd = w.angularVelocity(ch);
    const float endAng = std::sqrt(avEnd.x * avEnd.x + avEnd.y * avEnd.y + avEnd.z * avEnd.z);
    RA2_CHECK_LT(maxLinSpd, 10.f);
    RA2_CHECK_LT(maxAngSpd, 25.f);
    RA2_CHECK_LT(endAng, 2.0f);
    ctx.setNote(fmtNote("maxV=%.2f maxW=%.2f endW=%.2f", maxLinSpd, maxAngSpd, endAng));
}

RA2_TEST(physics, offset_axle_wheel_traction_center, Unit) {
    auto makeBox = [](float cx, float cy, float cz, float hx, float hy, float hz, float mass, float fric) {
        PhysicsWorld::HullPart p;
        p.mass = mass;
        p.friction = fric;
        p.xyz = {
            cx - hx, cy - hy, cz - hz,  cx + hx, cy - hy, cz - hz,
            cx + hx, cy + hy, cz - hz,  cx - hx, cy + hy, cz - hz,
            cx - hx, cy - hy, cz + hz,  cx + hx, cy - hy, cz + hz,
            cx + hx, cy + hy, cz + hz,  cx - hx, cy + hy, cz + hz,
        };
        return p;
    };
    auto makeWheelBox = [](float cx, float cy, float cz, float r, float hw, float mass, float fric) {
        PhysicsWorld::HullPart p;
        p.mass = mass;
        p.friction = fric;
        constexpr int kSides = 12;
        for (int s = 0; s < kSides; ++s) {
            const float a = (2.f * 3.14159265f * static_cast<float>(s)) / static_cast<float>(kSides);
            const float x = cx + std::cos(a) * r;
            const float y = cy + std::sin(a) * r;
            p.xyz.insert(p.xyz.end(), {x, y, cz - hw, x, y, cz + hw});
        }
        return p;
    };

    // Synthetic BW-True Love / slim body geometry: motor axle pivots sit only 0.064 m apart (±0.032 m),
    // while actual wheel_traction tires sit 0.70 m apart (±0.35 m). At drive = 900 N/wheel, pivot-based
    // turn torque is ~58 N*m (locked below the retail 145 N*m deadzone), whereas traction-center torque
    // is ~630 N*m and spins briskly.
    PhysicsWorld w;
    w.addStaticBox({60.f, 0.5f, 60.f}, {0.f, -0.5f, 0.f});
    const BodyId ch = w.addDynamicCompound({makeBox(0.f, 0.16f, 0.f, 0.30f, 0.10f, 0.25f, 120.f, 0.5f)},
                                           {0.f, 0.05f, 0.f}, 1.f, 0, 0);
    const float pivotZ[2] = {-0.032f, 0.032f};
    const float tireZ[2] = {-0.35f, 0.35f};
    PhysicsWorld::WheelId mw[2] = {-1, -1};
    for (int i = 0; i < 2; ++i) {
        const float axisSign = (tireZ[i] < 0.f) ? -1.f : 1.f;
        const BodyId wb = w.addDynamicCompound({makeWheelBox(0.f, 0.16f, tireZ[i], 0.16f, 0.05f, 6.f, 0.05f)},
                                               {0.f, 0.05f, 0.f}, 1.f, 0, i + 1);
        const auto h = w.addHinge(ch, wb, {0.f, 0.21f, pivotZ[i]}, {0.f, 0.f, axisSign});
        mw[i] = w.addMagicWheel(ch, wb, {0.f, 0.21f, pivotZ[i]}, {0.f, 0.f, axisSign},
                                h, 1.0f, true, 22.f, -1, 0.61f, 0.2f);
        w.setWheelGripShape(mw[i], {makeWheelBox(0.f, 0.16f, tireZ[i], 0.16f, 0.05f, 0.f, 0.f).xyz});
    }
    for (int i = 0; i < 60; ++i) w.advance(PhysicsWorld::kStep);

    auto yawFromQuat = [](const Quat4& q) {
        return std::atan2(2.f * (q.w * q.y + q.x * q.z), 1.f - 2.f * (q.y * q.y + q.z * q.z));
    };
    const float yaw0 = yawFromQuat(w.orientation(ch));
    w.setWheelDrive(mw[0], 900.f, 1.f);
    w.setWheelDrive(mw[1], 900.f, 1.f);
    float totalYaw = 0.f;
    float prevYaw = yaw0;
    for (int i = 0; i < 360; ++i) {
        w.advance(PhysicsWorld::kStep);
        const float cur = yawFromQuat(w.orientation(ch));
        float d = cur - prevYaw;
        while (d > 3.14159265f) d -= 6.2831853f;
        while (d < -3.14159265f) d += 6.2831853f;
        totalYaw += std::fabs(d);
        prevYaw = cur;
    }
    const float turnDeg = totalYaw * (180.f / 3.14159265f);
    RA2_CHECK_GT(turnDeg, 90.f);
    ctx.setNote(fmtNote("turnDeg=%.1f", turnDeg));
}

RA2_TEST(physics, spinner_throw_restitution_and_stall_resistance, Unit) {
    auto makeBox = [](float cx, float cy, float cz, float hx, float hy, float hz,
                      float mass, float fric = 0.5f, float rest = -1.f) {
        PhysicsWorld::HullPart p;
        p.mass = mass;
        p.friction = fric;
        p.restitution = rest;
        p.xyz = {
            cx - hx, cy - hy, cz - hz,  cx + hx, cy - hy, cz - hz,
            cx + hx, cy + hy, cz - hz,  cx - hx, cy + hy, cz - hz,
            cx - hx, cy - hy, cz + hz,  cx + hx, cy - hy, cz + hz,
            cx + hx, cy + hy, cz + hz,  cx - hx, cy + hy, cz + hz,
        };
        return p;
    };

    // 1. Per-subshape GMF restitution: 0.6 bounces distinctly higher than 0.1 on a static floor.
    float maxYLow = 0.f, maxYHigh = 0.f;
    {
        PhysicsWorld w;
        w.addStaticBox({20.f, 0.5f, 20.f}, {0.f, -0.5f, 0.f});
        const BodyId bLow = w.addDynamicCompound({makeBox(0.f, 0.f, 0.f, 0.25f, 0.25f, 0.25f, 10.f, 0.5f, 0.1f)},
                                                 {-2.f, 3.0f, 0.f}, 1.f, 0, 0);
        const BodyId bHigh = w.addDynamicCompound({makeBox(0.f, 0.f, 0.f, 0.25f, 0.25f, 0.25f, 10.f, 0.5f, 0.6f)},
                                                  {2.f, 3.0f, 0.f}, 1.f, 1, 0);
        bool bouncedLow = false, bouncedHigh = false;
        for (int i = 0; i < 360; ++i) {
            w.advance(PhysicsWorld::kStep);
            const auto pl = w.position(bLow);
            const auto ph = w.position(bHigh);
            if (!bouncedLow && pl.y < 0.35f) bouncedLow = true;
            if (!bouncedHigh && ph.y < 0.35f) bouncedHigh = true;
            if (bouncedLow) maxYLow = std::max(maxYLow, pl.y);
            if (bouncedHigh) maxYHigh = std::max(maxYHigh, ph.y);
        }
        RA2_CHECK_GT(maxYHigh, maxYLow + 0.18f);
    }

    // 2. Dual Perm (200 rad/s -> ~147 rad/s, 68*40 N*m) horizontal spinner throws a 100 kg target
    //    strongly while retaining substantial RPM through the hit (no instant dead stall).
    PhysicsWorld w;
    w.setGravity({0.f, 0.f, 0.f});
    const BodyId ch = w.addDynamicCompound({makeBox(0.f, 0.f, 0.f, 0.45f, 0.20f, 0.45f, 120.f, 0.5f, 0.3f)},
                                           {0.f, 0.f, 0.f}, 1.f, 0, 0);
    const BodyId bar = w.addDynamicCompound({makeBox(0.f, 0.f, 0.f, 0.90f, 0.06f, 0.12f, 25.f, 0.8f, 0.3f)},
                                            {0.f, 0.f, 0.f}, 1.f, 0, 1);
    const auto hSpin = w.addHinge(ch, bar, {0.f, 0.f, 0.f}, {0.f, 1.f, 0.f});
    w.setHingeMotor(hSpin, ra2EffectiveSpinSpeed(200.f), 68.f * 40.f, 1.f);
    for (int i = 0; i < 120; ++i) w.advance(PhysicsWorld::kStep);  // 0.5s spin-up

    const float preW = std::fabs(w.angularVelocity(bar).y);
    const BodyId target = w.addDynamicCompound({makeBox(0.f, 0.f, 0.f, 0.40f, 0.30f, 0.40f, 100.f, 0.5f, 0.3f)},
                                               {1.05f, 0.f, 0.f}, 1.f, 1, 0);
    float peakTargetSpd = 0.f;
    float minPostW = preW;
    for (int i = 0; i < 60; ++i) {
        w.advance(PhysicsWorld::kStep);
        const auto v = w.linearVelocity(target);
        peakTargetSpd = std::max(peakTargetSpd, std::sqrt(v.x * v.x + v.y * v.y + v.z * v.z));
        minPostW = std::min(minPostW, std::fabs(w.angularVelocity(bar).y));
    }
    RA2_CHECK_GT(preW, 100.f);
    RA2_CHECK_GT(peakTargetSpd, 4.0f);
    RA2_CHECK_GT(minPostW, preW * 0.25f);
    ctx.setNote(fmtNote("bounceLo=%.2f bounceHi=%.2f preW=%.1f minW=%.1f throwSpd=%.2f",
                        maxYLow, maxYHigh, preW, minPostW, peakTargetSpd));
}
