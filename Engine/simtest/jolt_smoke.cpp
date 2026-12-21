// Headless physics smoke test: a box dropped on a floor must settle at rest, and fixed stepping must be frame-rate independent.
#include <cmath>
#include <cstdio>
#include <filesystem>

#include "bot_ai.hpp"
#include "arena_catalog.hpp"
#include "chassis_decals.hpp"
#include "chassis_deform.hpp"
#include "particles.hpp"
#include "audio/announcer.hpp"
#include "audio/audio_dsp.hpp"
#include "audio/crowd_director.hpp"
#include "audio/music_playlist.hpp"
#include "formats/bot.hpp"
#include "formats/cfz.hpp"
#include "formats/gmf.hpp"
#include "game/ai_data.hpp"
#include "game/arena_script.hpp"
#include "game/camera_director.hpp"
#include "game/combat.hpp"
#include "game/ra2_config.hpp"
#include "scene/bot_assembly.hpp"
#include "sim/arena_hulls.hpp"
#include "sim/physics_world.hpp"
#ifdef _WIN32
#define WIN32_LEAN_AND_MEAN
#define NOMINMAX
#include <windows.h>
#endif

using namespace ra2::sim;

static V3 runDrop(float frameDt, int frames) {
    PhysicsWorld w;
    w.addStaticBox({50, 0.5f, 50}, {0, -0.5f, 0});             // floor, top surface at y = 0
    BodyId box = w.addDynamicBox({0.5f, 0.5f, 0.5f}, {0, 3, 0}, 10.f);
    for (int i = 0; i < frames; ++i) w.advance(frameDt);
    V3 p = w.position(box), v = w.linearVelocity(box);
    std::printf("  dt=%.4f steps=%llu  y=%.4f  |v|=%.5f\n", frameDt, static_cast<unsigned long long>(w.stepCount()), p.y,
                std::sqrt(v.x * v.x + v.y * v.y + v.z * v.z));
    return p;
}

// Same drop, but onto a triangle-mesh floor (two triangles) like the arena collision meshes.
static float runMeshDrop() {
    PhysicsWorld w;
    BodyId floor = w.addStaticMesh({-20, 0, -20, 20, 0, -20, 20, 0, 20, -20, 0, 20}, {0, 2, 1, 0, 3, 2});
    BodyId box = w.addDynamicBox({0.5f, 0.5f, 0.5f}, {1, 3, 1}, 10.f, 0.7f);
    for (int i = 0; i < 360; ++i) w.advance(1.f / 120.f);
    std::printf("  mesh floor id=%u  y=%.4f\n", floor, w.position(box).y);
    return w.position(box).y;
}

static bool runBurstLockTest() {
    PhysicsWorld w;
    w.addStaticBox({50, 0.5f, 50}, {0, -0.5f, 0});
    BodyId chassis = w.addDynamicBox({1.0f, 0.5f, 0.8f}, {0, 0.5f, -0.6f}, 100.f);
    BodyId arm = w.addDynamicBox({0.15f, 0.08f, 0.8f}, {0, 0.90f, 1.05f}, 15.f);
    auto hinge = w.addHinge(chassis, arm, {0, 0.90f, 0.22f}, {1, 0, 0});
    auto bm = w.addBurstMotor(hinge, chassis, arm, -1.2f, 20.f, 2000.f, 5.f, 200.f, 0.2f);
    if (hinge < 0 || bm < 0) return false;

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

    const bool ok = maxDeflect1 < 0.03f && reachedHolding && holdAngle < -1.10f && backIdle && restAngle < 0.03f &&
                    maxDeflect2 < 0.03f;
    std::printf("  burst lock: deflect1=%.4f holdAngle=%.4f restAngle=%.4f deflect2=%.4f (%s)\n", maxDeflect1,
                holdAngle, restAngle, maxDeflect2, ok ? "ok" : "FAIL");
    return ok;
}

static bool runHighFpsPistonPulseTest() {
    PhysicsWorld w;
    w.addStaticBox({50, 0.5f, 50}, {0, -0.5f, 0});
    BodyId chassis = w.addDynamicBox({1.0f, 0.5f, 0.5f}, {0, 0.5f, -0.6f}, 150.f);
    BodyId shaft = w.addDynamicBox({0.1f, 0.1f, 0.4f}, {0, 0.5f, 0.4f}, 15.f);
    auto s = w.addSlider(chassis, shaft, {0, 0, 1}, 0.f, 0.73f, 2.f);
    auto p = w.addBurstPiston(s, chassis, shaft, 0.73f, 60.f, 5000.f, 3.0f, 2500.f, 0.20f, 1.0f);
    if (s < 0 || p < 0) return false;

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

    const bool ok = maxPos > 0.65f && secondFireT >= 0.99f && secondFireT <= 1.15f;
    std::printf("  high-fps piston pulse: maxPos=%.4f secondFireT=%.3fs (%s)\n", maxPos, secondFireT, ok ? "ok" : "FAIL");
    return ok;
}

static bool runHazardAvoidanceTest() {
    const std::vector<botai::HazardZone> hazards = {{{-2.f, -1.f}, {2.f, 1.f}}};
    auto stepThree = [&](botai::Brain& b, botai::Self s, const std::vector<botai::Enemy>& enemies) {
        botai::Output out{};
        for (int i = 0; i < 3; ++i) {
            s.time += botai::Brain::kTickInterval;
            out = b.step(botai::Brain::kTickInterval, s, enemies, hazards);
        }
        return out;
    };

    // 1. Detour around hazard blocking straight line to enemy.
    botai::Brain b1("Rammer", {});
    const auto o1 = stepThree(b1, {{0.f, -5.f}, {0.f, 1.f}}, {{0, {0.f, 5.f}, false}});

    // 2. Escape when inside hazard facing away from nearest exit (+Z): must back out.
    botai::Brain b2("Rammer", {});
    const auto o2 = stepThree(b2, {{0.f, 0.6f}, {0.f, -1.f}}, {{0, {0.f, 5.f}, false}});

    // 3. Hold outside when enemy sits inside the hazard.
    botai::Brain b3("Rammer", {});
    const auto o3 = stepThree(b3, {{0.f, -2.1f}, {0.f, 1.f}}, {{0, {0.f, 0.f}, false}});

    const bool ok = std::fabs(o1.turn) > 1.f && o2.throttle < 0.f && o3.throttle <= 0.f;
    std::printf("  hazard avoid: detourTurn=%.1f escapeThr=%.1f holdThr=%.1f (%s)\n", o1.turn, o2.throttle,
                o3.throttle, ok ? "ok" : "FAIL");
    return ok;
}

static bool runBridgeUndersideTest() {
    PhysicsWorld w;
    w.addStaticBox({50, 0.5f, 50}, {0, -0.5f, 0});
    const float y0 = 1.35f, y1 = 1.50f;
    const std::vector<float> verts = {
        -2.f, y0, -2.f,  2.f, y0, -2.f,  2.f, y0, 2.f, -2.f, y0, 2.f,
        -2.f, y1, -2.f,  2.f, y1, -2.f,  2.f, y1, 2.f, -2.f, y1, 2.f,
    };
    // Outward winding: -Y underside (0,1,2 / 0,2,3) and +Y deck (4,7,6 / 4,6,5).
    const std::vector<std::uint32_t> idx = {
        0, 1, 2, 0, 2, 3,
        4, 7, 6, 4, 6, 5,
        0, 4, 5, 0, 5, 1,
        3, 2, 6, 3, 6, 7,
        0, 3, 7, 0, 7, 4,
        1, 5, 6, 1, 6, 2,
    };
    if (w.addStaticMesh(verts, idx) == kInvalidBody) return false;

    BodyId chassis = w.addDynamicBox({0.8f, 0.3f, 0.8f}, {0, 0.30f, 0}, 150.f);
    BodyId ram = w.addDynamicBox({0.3f, 0.15f, 0.3f}, {0, 0.90f, 0}, 20.f);
    BodyId topBox = w.addDynamicBox({0.2f, 0.15f, 0.2f}, {1.0f, 2.5f, 0}, 10.f);
    auto s = w.addSlider(chassis, ram, {0, 1, 0}, 0.f, 0.80f, 2.f);
    auto p = w.addBurstPiston(s, chassis, ram, 0.80f, 30.f, 5000.f, 3.f, 2500.f, 0.30f, 1.0f);
    if (s < 0 || p < 0) return false;

    w.triggerBurstPiston(p, true);
    float maxRamY = 0.f;
    for (int i = 0; i < 240; ++i) {
        w.advance(1.f / 240.f);
        maxRamY = std::max(maxRamY, w.position(ram).y);
    }
    const float topY = w.position(topBox).y;
    const bool ok = maxRamY > 1.0f && maxRamY < y0 && topY > 1.55f && topY < 1.75f;
    std::printf("  bridge underside: maxRamY=%.4f (<%.2f) topY=%.4f (%s)\n", maxRamY, y0, topY, ok ? "ok" : "FAIL");
    return ok;
}

static bool runNavGrid25DTest() {
    auto bakeGrid = [](PhysicsWorld& w, float minX, float maxX, float minY, float maxY, float minZ, float maxZ,
                       const std::vector<botai::NavPoint>& spawns) {
        botai::NavGrid nav;
        nav.build(
            minX, maxX, minY, maxY, minZ, maxZ, -5.f, spawns, {}, {},
            [&](float x0, float y0, float z0, float x1, float y1, float z1) {
                std::vector<botai::NavHit> out;
                for (const auto& h : w.raycastStaticAll({x0, y0, z0}, {x1, y1, z1}))
                    out.push_back({h.point.y, h.normal.y, h.normal.x, h.normal.z});
                return out;
            },
            [&](float x0, float y0, float z0, float x1, float y1, float z1) {
                return w.raycastStaticWall({x0, y0, z0}, {x1, y1, z1}, 0.55f);
            });
        return nav;
    };

    // 1. Overpass + narrow ramp: floor y=0, deck slab y=[1.35, 1.50] (x in [-3,3], z in [-2,2]),
    //    and closed sloped ramp wedge (x in [-9,-3], z in [-1.5,1.5], y=0 -> 1.50).
    PhysicsWorld w1;
    w1.addStaticBox({20, 0.5f, 20}, {0, -0.5f, 0});
    const float y0 = 1.35f, y1 = 1.50f;
    const std::vector<float> deckV = {
        -3.f, y0, -2.f,  3.f, y0, -2.f,  3.f, y0, 2.f, -3.f, y0, 2.f,
        -3.f, y1, -2.f,  3.f, y1, -2.f,  3.f, y1, 2.f, -3.f, y1, 2.f,
    };
    const std::vector<std::uint32_t> deckI = {
        0, 1, 2, 0, 2, 3,  4, 7, 6, 4, 6, 5,
        0, 4, 5, 0, 5, 1,  3, 2, 6, 3, 6, 7,
        0, 3, 7, 0, 7, 4,  1, 5, 6, 1, 6, 2,
    };
    const std::vector<float> rampV = {
        -9.f, 0.f, -1.5f,   -9.f, 0.f, 1.5f,
        -3.f, 0.f, -1.5f,   -3.f, 0.f, 1.5f,
        -3.f, y1,  -1.5f,   -3.f, y1,  1.5f,
    };
    const std::vector<std::uint32_t> rampI = {
        0, 1, 5, 0, 5, 4,
        0, 2, 3, 0, 3, 1,
        2, 4, 5, 2, 5, 3,
        0, 4, 2, 1, 3, 5,
    };
    if (w1.addStaticMesh(deckV, deckI) == kInvalidBody || w1.addStaticMesh(rampV, rampI) == kInvalidBody) return false;
    const botai::NavGrid nav1 = bakeGrid(w1, -10.5f, 4.5f, -0.5f, 2.0f, -3.5f, 3.5f, {{0.f, 0.1f, 0.f}});
    const auto path = nav1.findPath(0.f, 0.f, 0.f, 0.f, y1, 0.f);
    float minPathX = 1e9f, maxSlopeAbsZ = 0.f;
    for (const auto& wp : path) {
        minPathX = std::min(minPathX, wp.x);
        if (wp.x < -3.2f && wp.y > 0.15f && wp.y < 1.40f) maxSlopeAbsZ = std::max(maxSlopeAbsZ, std::fabs(wp.z));
    }
    const bool overpassOk = nav1.multiLayerCols > 0 && !path.empty() && minPathX < -3.0f && maxSlopeAbsZ <= 0.85f;
    // Verify a side approach (-6, 0, 3) wraps around the side curb to enter at the centered front apron (x < -8).
    const auto sidePath = nav1.findPath(-6.0f, 0.f, 3.0f, 0.f, y1, 0.f);
    float minSideX = 1e9f, maxSideSlopeZ = 0.f;
    for (const auto& wp : sidePath) {
        minSideX = std::min(minSideX, wp.x);
        if (wp.x < -3.2f && wp.y > 0.15f && wp.y < 1.40f) maxSideSlopeZ = std::max(maxSideSlopeZ, std::fabs(wp.z));
    }
    const bool sideAvoidOk = !sidePath.empty() && minSideX < -8.0f && maxSideSlopeZ <= 0.65f;

    // 2. Asymmetric climb/drop: base y=0 (x in [0,2]), step y=+0.27 (z in [0,2]), drop y=-0.50 (z in [2,4]), pit y=-1.00 (z in [4,6]).
    PhysicsWorld w2;
    w2.addStaticBox({1.f, 0.5f, 3.f}, {1.f, -0.5f, 3.f});
    w2.addStaticBox({1.f, 0.5f, 1.f}, {3.f, -0.23f, 1.f});
    w2.addStaticBox({1.f, 0.5f, 1.f}, {3.f, -1.00f, 3.f});
    w2.addStaticBox({1.f, 0.5f, 1.f}, {3.f, -1.50f, 5.f});
    const botai::NavGrid nav2 = bakeGrid(w2, 0.f, 4.5f, -2.f, 1.f, 0.f, 6.f, {{1.f, 0.1f, 1.f}});
    auto hasEdge = [&](int a, int b) {
        if (a < 0 || b < 0) return false;
        for (int d = 0; d < 8; ++d) if (nav2.nodes[a].nbr[d] == b) return true;
        return false;
    };
    const int l1 = nav2.findNearestNode(1.8f, 0.f, 1.1f), r1 = nav2.findNearestNode(2.6f, 0.27f, 1.1f);
    const int l2 = nav2.findNearestNode(1.8f, 0.f, 2.6f), r2 = nav2.findNearestNode(2.6f, -0.50f, 2.6f);
    const int l3 = nav2.findNearestNode(1.8f, 0.f, 4.8f), r3 = nav2.findNearestNode(2.6f, -1.00f, 4.8f);
    const bool stepOk = hasEdge(l1, r1) && hasEdge(r1, l1);
    const bool dropOk = hasEdge(l2, r2) && !hasEdge(r2, l2);
    const bool cliffOk = !hasEdge(l3, r3) && !hasEdge(r3, l3);

    // 3. Out-of-bounds floor at exact same Y=0 separated by a low 0.22 m curb (+z) and an elevated 0.50 m rail (-x).
    PhysicsWorld w3;
    w3.addStaticBox({10.f, 0.5f, 10.f}, {0.f, -0.5f, 0.f});
    w3.addStaticBox({10.f, 0.11f, 0.08f}, {0.f, 0.11f, 4.0f});    // 0.22m tall curb at z = 4.0
    w3.addStaticBox({0.08f, 0.08f, 10.f}, {-4.0f, 0.52f, 0.f});   // floating rail [0.44..0.60] at x = -4.0
    const botai::NavGrid nav3 = bakeGrid(w3, -9.f, 9.f, -0.5f, 1.5f, -9.f, 9.f, {{0.f, 0.1f, 0.f}});
    bool oobBlocked = true;
    for (const botai::NavNode& nd : nav3.nodes) {
        if ((nd.z > 4.0f || nd.x < -4.0f) && nd.reachable) oobBlocked = false;
    }
    const int oobCurb = nav3.findNearestNode(0.f, 0.f, 6.5f);
    const int oobRail = nav3.findNearestNode(-6.5f, 0.f, 0.f);
    if (oobCurb < 0 || nav3.nodes[oobCurb].z >= 4.0f || oobRail < 0 || nav3.nodes[oobRail].x <= -4.0f)
        oobBlocked = false;

    const bool ok = overpassOk && sideAvoidOk && stepOk && dropOk && cliffOk && oobBlocked;
    std::printf("  navgrid 2.5d: multiCols=%d minX=%.2f slopeZ=%.2f sideMinX=%.2f sideZ=%.2f step=%d drop=%d cliff=%d oob=%d (%s)\n",
                nav1.multiLayerCols, minPathX, maxSlopeAbsZ, minSideX, maxSideSlopeZ, stepOk ? 1 : 0, dropOk ? 1 : 0,
                cliffOk ? 1 : 0, oobBlocked ? 1 : 0, ok ? "ok" : "FAIL");
    return ok;
}

static bool runRumbleSpawnTest() {
    PhysicsWorld w;
    // Lower arena floor (20 x 20 m at y = 0), upper bridge deck at y = 1.6 m (x in [-2, 6], z in [-2, 2]),
    // and a gentle ramp from x = -8.5 (y = 0) up to x = -2.0 (y = 1.6) so flood-fill reaches both layers.
    w.addStaticBox({10.f, 0.5f, 10.f}, {0.f, -0.5f, 0.f});
    const float y1 = 1.6f;
    const std::vector<float> deckV = {
        -2.f, y1, -2.f,  6.f, y1, -2.f,  6.f, y1, 2.f,  -2.f, y1, 2.f,
        -2.f, y1 - 0.3f, -2.f,  6.f, y1 - 0.3f, -2.f,  6.f, y1 - 0.3f, 2.f,  -2.f, y1 - 0.3f, 2.f,
    };
    const std::vector<std::uint32_t> deckI = {
        0, 3, 2, 0, 2, 1,  4, 5, 6, 4, 6, 7,
        0, 1, 5, 0, 5, 4,  3, 7, 6, 3, 6, 2,
        1, 2, 6, 1, 6, 5,  0, 4, 7, 0, 7, 3,
    };
    const std::vector<float> rampV = {
        -8.5f, 0.f, -1.5f,  -8.5f, 0.f, 1.5f,
        -2.0f, 0.f, -1.5f,  -2.0f, 0.f, 1.5f,
        -2.0f, y1,  -1.5f,  -2.0f, y1,  1.5f,
    };
    const std::vector<std::uint32_t> rampI = {
        0, 1, 5, 0, 5, 4,  0, 2, 3, 0, 3, 1,
        2, 4, 5, 2, 5, 3,  0, 4, 2, 1, 3, 5,
    };
    // FlexTop-style raised rim bumper along +x edge (0.58 m tall, 0.7 m wide) + thin wall strip along -z edge.
    w.addStaticBox({0.35f, 0.29f, 10.0f}, {9.65f, 0.29f, 0.f});
    w.addStaticBox({10.0f, 0.6f, 0.05f}, {0.f, 0.6f, -9.2f});
    if (w.addStaticMesh(deckV, deckI) == kInvalidBody || w.addStaticMesh(rampV, rampI) == kInvalidBody) return false;
    botai::NavGrid g;
    const float h = 0.75f * 0.55f;
    g.build(-10.f, 10.f, -1.f, 3.f, -10.f, 10.f, -5.f,
            {{-6.f, 0.1f, -6.f}, {6.f, 0.1f, 6.f}},
            {{-9.f, -0.5f, -9.f, -5.f, 1.0f, -5.f}}, {},
            [&](float x0, float y0, float z0, float x1, float y1, float z1) {
                std::vector<botai::NavHit> out;
                for (const auto& hit : w.raycastStaticAll({x0, y0, z0}, {x1, y1, z1}))
                    out.push_back({hit.point.y, hit.normal.y, hit.normal.x, hit.normal.z});
                return out;
            },
            [&](float x0, float y0, float z0, float x1, float y1, float z1) { return w.raycastStaticWall({x0, y0, z0}, {x1, y1, z1}, h); });

    const float minSpacing = 2.50f;
    const float flatRadius = 1.50f;
    const auto spawns = g.computeRumbleSpawns(
        {{-6.f, 0.f, -6.f}, {6.f, 0.f, 6.f}}, minSpacing, flatRadius,
        [&](float x, float y, float z) {
            return !w.hasStaticOverlapCylinder({x, y + 0.625f, z}, flatRadius, 0.425f);
        });
    bool spacingOk = spawns.size() >= 6;
    bool geomOk = true;
    bool hasUpperLayer = false;
    for (size_t i = 2; i < spawns.size(); ++i) {
        if (spawns[i].y > 1.3f) hasUpperLayer = true;
        // Must not overlap hazard corner, raised +x rim bumper, or thin -z wall.
        if (spawns[i].x <= -5.f && spawns[i].z <= -5.f && spawns[i].y < 1.f) geomOk = false;
        if (spawns[i].y < 1.f && spawns[i].x > 9.3f - 1.25f) geomOk = false;
        if (spawns[i].y < 1.f && spawns[i].z < -9.15f + 1.25f) geomOk = false;
        for (size_t j = 0; j < i; ++j) {
            if (std::fabs(spawns[i].y - spawns[j].y) >= 1.2f) continue;
            const float d = std::hypot(spawns[i].x - spawns[j].x, spawns[i].z - spawns[j].z);
            if (d < minSpacing - 1e-3f) spacingOk = false;
        }
    }
    // Verify maxRadius cap keeps Rumble spawns within the requested arena radius even on a huge flat floor.
    bool radCapOk = false;
    {
        PhysicsWorld bw;
        bw.addStaticBox({100.f, 0.5f, 100.f}, {0.f, -0.5f, 0.f});
        botai::NavGrid bg;
        bg.build(-45.f, 45.f, -1.f, 2.f, -45.f, 45.f, -5.f,
                 {{-5.f, 0.f, -5.f}, {5.f, 0.f, -5.f}, {5.f, 0.f, 5.f}, {-5.f, 0.f, 5.f}}, {}, {},
                 [&](float x0, float y0, float z0, float x1, float y1, float z1) {
                     std::vector<botai::NavHit> out;
                     for (const auto& hit : bw.raycastStaticAll({x0, y0, z0}, {x1, y1, z1}))
                         out.push_back({hit.point.y, hit.normal.y, hit.normal.x, hit.normal.z});
                     return out;
                 },
                 [&](float x0, float y0, float z0, float x1, float y1, float z1) { return bw.raycastStaticWall({x0, y0, z0}, {x1, y1, z1}, 0.55f); });
        const auto capped = bg.computeRumbleSpawns(
            {{-5.f, 0.f, -5.f}, {5.f, 0.f, -5.f}, {5.f, 0.f, 5.f}, {-5.f, 0.f, 5.f}},
            2.50f, 1.50f,
            [&](float x, float y, float z) { return !bw.hasStaticOverlapCylinder({x, y + 0.625f, z}, 1.50f, 0.425f); },
            30.f);
        radCapOk = capped.size() > 4;
        for (const auto& sp : capped) {
            if (std::hypot(sp.x, sp.z) > 30.01f) radCapOk = false;
        }
    }
    const bool ok = spacingOk && geomOk && hasUpperLayer && radCapOk;
    std::printf("  rumble spawns: total=%zu upper=%d spacingOk=%d geomOk=%d radCap=%d (%s)\n", spawns.size(),
                hasUpperLayer ? 1 : 0, spacingOk ? 1 : 0, geomOk ? 1 : 0, radCapOk ? 1 : 0, ok ? "ok" : "FAIL");
    return ok;
}

static bool runKothAiTest() {
    botai::Params p;
    p.radius = 0.8f;
    p.maxThrottle = 100.f;
    p.maxTurn = 60.f;
    botai::Brain brain("Rammer", p);
    botai::Self self;
    self.pos = {0.f, -6.f};
    self.fwd = {0.f, 1.f};
    botai::KothInfo koth;
    koth.active = true;
    koth.center = {0.f, 0.f};
    koth.radius = 2.0f;
    koth.selfInZone = false;
    // Far enemy at (8, -6) should be ignored while outside KingZone: bot must head toward center (0, 0).
    botai::Output outOutside = brain.step(0.2f, self, {{1, {8.f, -6.f}, false, 0.f}}, {}, nullptr, &koth);
    for (int i = 0; i < 3; ++i) outOutside = brain.step(0.15f, self, {{1, {8.f, -6.f}, false, 0.f}}, {}, nullptr, &koth);
    // Inside zone with no nearby intruder: should settle/face enemy cleanly without chasing across map.
    koth.selfInZone = true;
    self.pos = {0.1f, 0.1f};
    botai::Output outInside = brain.step(0.2f, self, {{1, {8.f, -6.f}, false, 0.f}}, {}, nullptr, &koth);
    for (int i = 0; i < 3; ++i) outInside = brain.step(0.15f, self, {{1, {8.f, -6.f}, false, 0.f}}, {}, nullptr, &koth);

    const bool ok = outOutside.throttle > 0.f && std::fabs(outInside.throttle) < 1e-3f;
    std::printf("  koth ai: outsideThr=%.1f insideThr=%.1f (%s)\n", outOutside.throttle, outInside.throttle, ok ? "ok" : "FAIL");
    return ok;
}

static bool runFlipperImmobileTest() {
    botai::Params pf;
    pf.maxThrottle = 100.f;
    pf.maxTurn = 60.f;
    botai::Brain flipBrain("Flipper", pf);

    botai::Params pr = pf;
    pr.hasFlipper = true;
    botai::Brain burstRammer("Rammer", pr);

    botai::Params pn = pf;
    botai::Brain plainRammer("Rammer", pn);

    auto probe = [](botai::Brain& br, float immT, bool inverted) {
        botai::Self s;
        s.pos = {0.f, 0.f};
        s.fwd = {0.f, 1.f};
        s.inverted = inverted;
        s.immobileFor = immT;
        return br.step(0.10f, s, {{1, {0.f, 3.f}, false, 0.f}});
    };

    // Upright immobilized Flipper / hasFlipper Rammer pulses fire/selfRight on [0, 0.45) + [1.5, 1.95), off [0.45, 1.50).
    const bool flipOn1 = probe(flipBrain, 0.10f, false).fire && probe(burstRammer, 0.20f, false).selfRight;
    const bool flipOff = !probe(flipBrain, 0.80f, false).fire && !probe(burstRammer, 1.00f, false).fire;
    const bool flipOn2 = probe(flipBrain, 1.60f, false).fire && probe(burstRammer, 1.70f, false).selfRight;
    const bool plainOff = !probe(plainRammer, 0.10f, false).fire && !probe(plainRammer, 1.60f, false).fire;

    // Inverted non-invertible bot also pulses selfRight instead of latching permanently.
    bool invPulseOn = false, invPulseOff = false;
    for (int i = 0; i < 10; ++i) {
        const auto o = probe(plainRammer, -1.f, true);
        if (i >= 3 && i <= 5 && o.selfRight) invPulseOn = true;
        if (i >= 7 && i <= 9 && !o.selfRight) invPulseOff = true;
    }

    const bool ok = flipOn1 && flipOff && flipOn2 && plainOff && invPulseOn && invPulseOff;
    std::printf("  flipper immobile: on1=%d off=%d on2=%d plainOff=%d invPulse=%d/%d (%s)\n", flipOn1 ? 1 : 0,
                flipOff ? 1 : 0, flipOn2 ? 1 : 0, plainOff ? 1 : 0, invPulseOn ? 1 : 0, invPulseOff ? 1 : 0,
                ok ? "ok" : "FAIL");
    return ok;
}

static bool runCarSteeringTest() {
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
    // Rear driven wheels at z = -1.0 (spin axis +X -> forward +Z = +X x +Y)
    BodyId rl = addGroupedBox({0.15f, 0.28f, 0.28f}, {-0.9f, 0.28f, -1.0f}, 10.f, 1);
    BodyId rr = addGroupedBox({0.15f, 0.28f, 0.28f}, { 0.9f, 0.28f, -1.0f}, 10.f, 2);
    auto hrl = w.addHinge(chassis, rl, {-0.9f, 0.28f, -1.0f}, {1.f, 0.f, 0.f});
    auto hrr = w.addHinge(chassis, rr, { 0.9f, 0.28f, -1.0f}, {1.f, 0.f, 0.f});
    auto wrl = w.addMagicWheel(chassis, rl, {-0.9f, 0.28f, -1.0f}, {1.f, 0.f, 0.f}, hrl, 1.5f, true);
    auto wrr = w.addMagicWheel(chassis, rr, { 0.9f, 0.28f, -1.0f}, {1.f, 0.f, 0.f}, hrr, 1.5f, true);

    // Front steered wheels at z = +1.0 (kingpin axis +Y, roll axis +X)
    BodyId fl = addGroupedBox({0.15f, 0.28f, 0.28f}, {-0.9f, 0.28f, 1.0f}, 10.f, 3);
    BodyId fr = addGroupedBox({0.15f, 0.28f, 0.28f}, { 0.9f, 0.28f, 1.0f}, 10.f, 4);
    auto sfl = w.addSteerHinge(chassis, fl, {-0.9f, 0.28f, 1.0f}, {0.f, 1.f, 0.f}, 0.61f);
    auto sfr = w.addSteerHinge(chassis, fr, { 0.9f, 0.28f, 1.0f}, {0.f, 1.f, 0.f}, 0.61f);
    auto wfl = w.addMagicWheel(chassis, fl, {-0.9f, 0.28f, 1.0f}, {1.f, 0.f, 0.f}, -1, 1.5f, true, 28.f, sfl, 0.61f);
    auto wfr = w.addMagicWheel(chassis, fr, { 0.9f, 0.28f, 1.0f}, {1.f, 0.f, 0.f}, -1, 1.5f, true, 28.f, sfr, 0.61f);
    if (hrl < 0 || hrr < 0 || wrl < 0 || wrr < 0 || sfl < 0 || sfr < 0 || wfl < 0 || wfr < 0) return false;

    auto yawOf = [&](BodyId id) {
        const Quat4 q = w.orientation(id);
        const float fx = 2.f * (q.x * q.z + q.w * q.y);
        const float fz = 1.f - 2.f * (q.x * q.x + q.y * q.y);
        return std::atan2(fx, fz);
    };

    for (int i = 0; i < 60; ++i) w.advance(1.f / 240.f);  // settle on floor
    // Drive forward + steer left (+0.55 rad around +Y -> CCW +Y yaw)
    for (auto wh : {wrl, wrr, wfl, wfr}) w.setWheelDrive(wh, 300.f, 1.f);
    w.setWheelSteer(wfl, 0.55f);
    w.setWheelSteer(wfr, 0.55f);
    for (int i = 0; i < 360; ++i) w.advance(1.f / 240.f);
    const float yaw1 = yawOf(chassis);
    const float flRoll = std::fabs(w.wheelRollAngle(wfl));

    // Steer right (-0.55 rad around +Y -> CW -Y yaw delta)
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

    const bool ok = yaw1 > 0.5f && dYaw2 < -0.5f && flRoll > 4.0f;
    std::printf("  car steering: yawLeft=%.3f dYawRight=%.3f flRoll=%.2f (%s)\n", yaw1, dYaw2, flRoll, ok ? "ok" : "FAIL");
    return ok;
}

static bool runWallSeamWedgeTest() {
    PhysicsWorld w;
    // Closed inward-wound room [-10, 10] x [0, 5] x [-10, 10] (no double-sided outward wall twins).
    const std::vector<float> v = {
        -10.f, 0.f, -10.f,  10.f, 0.f, -10.f,  10.f, 0.f, 10.f,  -10.f, 0.f, 10.f,
        -10.f, 5.f, -10.f,  10.f, 5.f, -10.f,  10.f, 5.f, 10.f,  -10.f, 5.f, 10.f,
    };
    const std::vector<std::uint32_t> idx = {
        0, 3, 2, 0, 2, 1,  // floor (+Y)
        4, 5, 6, 4, 6, 7,  // ceiling (-Y)
        1, 2, 6, 1, 6, 5,  // +X wall (-X inward)
        0, 4, 7, 0, 7, 3,  // -X wall (+X inward)
        0, 1, 5, 0, 5, 4,  // -Z wall (+Z inward)
        3, 7, 6, 3, 6, 2,  // +Z wall (-Z inward)
    };
    if (w.addStaticMesh(v, idx) == kInvalidBody) return false;

    // Bot with a protruding thin low wedge/fork just 3 cm above the floor, driven nose-first into the +X wall-floor seam.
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
    if (bot == kInvalidBody || mwl < 0 || mwr < 0) return false;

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

    const bool ok = maxComX < 9.3f && revX < 6.5f;
    std::printf("  wall seam wedge: maxComX=%.3f revX=%.3f (%s)\n", maxComX, revX, ok ? "ok" : "FAIL");
    return ok;
}

static bool runWheelCalibrationTest() {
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

    const bool ok = xRef > 2.0f && xLowRes > xRef * 1.05f && xLock < 0.05f &&
                    xHigh > xRef * 1.6f && xIce < xRef * 0.65f && sHigh < sIce * 0.5f;
    std::printf("  wheel calibration: ref=%.2f lowRes=%.2f lock=%.3f ice=%.2f high=%.2f stopRatio=%.3f/%.3f (%s)\n",
                xRef, xLowRes, xLock, xIce, xHigh, sHigh, sIce, ok ? "ok" : "FAIL");
    return ok;
}

static bool runBatteryAirTest() {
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
    if (h < 0 || s < 0 || piston < 0) return false;

    w.setBotPowerSources(0, 250.f, 160.f, 80.f, 120.f, true, true);
    w.setHingeMotor(h, 20.f, 200.f);

    for (int i = 0; i < 120; ++i) w.advance(1.f / 240.f);  // 0.5 s: still in linear headroom phase
    const auto pMid = w.botPowerStatus(0);
    const float wMid = std::fabs(w.angularVelocity(rotor).y);

    for (int i = 0; i < 600; ++i) w.advance(1.f / 240.f);  // +2.5 s -> deep in exponential decay tail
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
    const bool ok = (pMid.elecScale > 0.99f) && (pLate.elecScale >= 0.25f && pLate.elecScale < 0.75f) &&
                    (pLate.elecCharge > 0.f) && (wLate < wMid * 0.85f) &&
                    (pAirOut.elecScale >= 0.249f && pAirOut.elecScale <= 0.251f) &&
                    refired && (pAirOut.airCharge > 0.f && pAirOut.airCharge < 20.f) &&
                    (pAirOut.airScale > 0.f && pAirOut.airScale < 0.25f);
    std::printf("  battery/air: midScale=%.2f lateScale=%.2f endElecScale=%.2f lateQ=%.2f w=%.1f->%.1f airQ=%.2f airScale=%.2f refired=%d (%s)\n",
                pMid.elecScale, pLate.elecScale, pAirOut.elecScale, pLate.elecCharge, wMid, wLate,
                pAirOut.airCharge, pAirOut.airScale, refired ? 1 : 0, ok ? "ok" : "FAIL");
    return ok;
}

static bool runBurstLowBatteryDroopTest() {
    PhysicsWorld w;
    w.addStaticBox({25.f, 0.5f, 25.f}, {0.f, -0.5f, 0.f});
    BodyId chassis = w.addDynamicBox({0.8f, 0.35f, 0.8f}, {0.f, 0.35f, 0.f}, 500.f);
    // Arm clears the chassis +Z face (z <= 0.80) so it swings down unimpeded until the floor stops it (~0.75-0.95 rad).
    BodyId arm = w.addDynamicBox({0.10f, 0.08f, 0.65f}, {0.f, 0.95f, 1.50f}, 30.f);
    auto hinge = w.addHinge(chassis, arm, {0.f, 0.95f, 0.85f}, {1.f, 0.f, 0.f}, 0, 500.f);
    auto bm = w.addBurstMotor(hinge, chassis, arm, +1.4f, 20.f, 3000.f, 4.f, 800.f, 0.2f, 0, 500.f);
    if (hinge < 0 || bm < 0) return false;

    // Live output = 60 W vs 500 W rate (12% -> ~96 Nm retract vs ~220 Nm gravity torque; stalls & droops, no 0.6s spring-back).
    w.setBotPowerSources(0, 600.f, 60.f, 0.f, 0.f, true, false);
    w.triggerBurstMotor(bm, true);
    for (int i = 0; i < 600; ++i) w.advance(1.f / 240.f);  // 2.5 s (well past 0.60 s fire drainWindow)
    const float droopAngle = std::fabs(w.hingeAngle(hinge));
    const auto stAfter = w.burstMotorState(bm);
    w.triggerBurstMotor(bm, true);
    for (int i = 0; i < 30; ++i) w.advance(1.f / 240.f);
    const bool blockedWhileDrooped = (w.burstMotorState(bm) == PhysicsWorld::BurstState::Idle);
    const bool ok = (droopAngle > 0.50f) && (stAfter == PhysicsWorld::BurstState::Idle) && blockedWhileDrooped;
    std::printf("  burst droop: droopAngle=%.3f idle=%d blocked=%d (%s)\n",
                droopAngle, stAfter == PhysicsWorld::BurstState::Idle ? 1 : 0, blockedWhileDrooped ? 1 : 0,
                ok ? "ok" : "FAIL");
    return ok;
}

static bool runMassCalibrationImpactTest() {
    auto cubeHull = [](float he, float mass, int compIdx) {
        PhysicsWorld::HullPart h;
        h.mass = mass;
        h.compIndex = compIdx;
        for (int sx : {-1, 1})
            for (int sy : {-1, 1})
                for (int sz : {-1, 1})
                    h.xyz.insert(h.xyz.end(), {sx * he, sy * he, sz * he});
        return h;
    };

    // 1. Dynamic 10 kg RA2 body (inflated 3x to 30 kg for Jolt stability) hitting 100 kg dynamic body at 10 m/s.
    float jDyn = 0.f, vDyn = 0.f, ra2M1 = 0.f, joltM1 = 0.f;
    int botHitA = -1, compHitA = -1, botHitB = -1, compHitB = -1;
    {
        PhysicsWorld w;
        w.setGravity({0.f, 0.f, 0.f});
        BodyId a = w.addDynamicCompound({cubeHull(0.4f, 30.f, 7)}, {-0.45f, 0.f, 0.f}, 0.5f, 0, 0, 10.f);
        BodyId b = w.addDynamicCompound({cubeHull(0.4f, 100.f, 0)}, {0.45f, 0.f, 0.f}, 0.5f, 1, 0, 100.f);
        V3 comLocal{};
        w.massInfo(a, joltM1, comLocal);
        ra2M1 = w.ra2Mass(a);
        w.setLinearVelocity(a, {10.f, 0.f, 0.f});
        for (int i = 0; i < 12; ++i) w.advance(1.f / 240.f);
        const auto imps = w.drainImpacts();
        if (!imps.empty()) {
            jDyn = imps[0].impulseJ;
            vDyn = imps[0].closingSpeed;
            botHitA = imps[0].botA; compHitA = imps[0].compA;
            botHitB = imps[0].botB; compHitB = imps[0].compB;
        }
    }
    const float expectedDynJ = 0.5f * vDyn / (0.1f + 0.01f);
    const bool attrOk = (botHitA == 0 && compHitA == 7 && botHitB == 1 && compHitB == 0) ||
                        (botHitA == 1 && compHitA == 0 && botHitB == 0 && compHitB == 7);

    // 2. 200 kg body hitting static wall at 10 m/s: verifies 100 kg invMass floor (0.01) + static invMass (0.08).
    float jStat = 0.f, vStat = 0.f;
    {
        PhysicsWorld w;
        w.setGravity({0.f, 0.f, 0.f});
        w.addStaticBox({0.5f, 2.f, 2.f}, {1.0f, 0.f, 0.f});
        BodyId heavy = w.addDynamicBox({0.4f, 0.4f, 0.4f}, {0.0f, 0.f, 0.f}, 200.f);
        w.setLinearVelocity(heavy, {10.f, 0.f, 0.f});
        for (int i = 0; i < 12; ++i) w.advance(1.f / 240.f);
        const auto imps = w.drainImpacts();
        if (!imps.empty()) {
            jStat = imps[0].impulseJ;
            vStat = imps[0].closingSpeed;
        }
    }
    const float expectedStatJ = 0.5f * vStat / (0.01f + 0.08f);

    const bool ok = std::fabs(joltM1 - 30.f) < 0.2f && std::fabs(ra2M1 - 10.f) < 0.01f && attrOk &&
                    vDyn > 9.5f && vDyn < 10.5f && std::fabs(jDyn - expectedDynJ) < expectedDynJ * 0.08f &&
                    vStat > 9.5f && vStat < 10.5f && std::fabs(jStat - expectedStatJ) < expectedStatJ * 0.08f;
    std::printf("  mass cal impact: ra2M=%.1f joltM=%.1f attr=(%d,%d)-(%d,%d) vDyn=%.2f J=%.2f(exp %.2f) vStat=%.2f J=%.2f(exp %.2f) (%s)\n",
                ra2M1, joltM1, botHitA, compHitA, botHitB, compHitB, vDyn, jDyn, expectedDynJ, vStat, jStat,
                expectedStatJ, ok ? "ok" : "FAIL");
    return ok;
}

static bool runContactSpamFilterTest() {
    // 1. Settling box drop: initial impact captured in first 0.5 s, zero resting micro-jitter spam in final 0.5 s.
    int dropInitial = 0, dropSettled = 0;
    {
        PhysicsWorld w;
        w.addStaticBox({20.f, 0.5f, 20.f}, {0.f, -0.5f, 0.f});
        w.addDynamicBox({0.5f, 0.5f, 0.5f}, {0.f, 1.0f, 0.f}, 20.f);
        for (int i = 0; i < 120; ++i) w.advance(1.f / 240.f);
        dropInitial = static_cast<int>(w.drainImpacts().size());
        for (int i = 0; i < 120; ++i) w.advance(1.f / 240.f);
        dropSettled = static_cast<int>(w.drainImpacts().size());
    }

    // 2. Sustained high-speed grinding across 120 substeps (0.5 s) obeys 4-step (60 Hz) cooldown.
    int grindCount = 0;
    std::uint64_t minStepDelta = 999;
    {
        PhysicsWorld w;
        w.setGravity({0.f, 0.f, 0.f});
        w.setImpactCooldownSteps(4);
        w.addStaticBox({20.f, 0.5f, 20.f}, {0.f, -0.5f, 0.f});
        BodyId b = w.addDynamicBox({0.5f, 0.5f, 0.5f}, {0.f, 0.495f, 0.f}, 20.f);
        for (int i = 0; i < 120; ++i) {
            w.setLinearVelocity(b, {0.f, -2.5f, 0.f});
            w.advance(1.f / 240.f);
        }
        const auto imps = w.drainImpacts();
        grindCount = static_cast<int>(imps.size());
        for (size_t i = 1; i < imps.size(); ++i) {
            minStepDelta = std::min(minStepDelta, imps[i].step - imps[i - 1].step);
        }
    }

    const bool ok = dropInitial >= 1 && dropInitial <= 8 && dropSettled == 0 &&
                    grindCount >= 20 && grindCount <= 32 && minStepDelta >= 4;
    std::printf("  contact spam filter: dropInitial=%d dropSettled=%d grind=%d minDelta=%llu (%s)\n",
                dropInitial, dropSettled, grindCount, static_cast<unsigned long long>(minStepDelta),
                ok ? "ok" : "FAIL");
    return ok;
}

static bool runChassisArmorAreaTest() {
    // 1x1x1 m unit cube has exact 3D surface area = 6.0 m^2.
    // With Titanium armor tuple [id=3, weight=16, 0, strength=300, 0]: mass = 96 kg, maxHp = 1800.
    const std::string txt =
        "1.08\n"
        "Name: AreaTest\n"
        "Class: 2\n"
        "false\n"
        "1\n"
        "-1\n0\n0\n"
        "0 0 0\n0 0 0 1\n0 0\n"
        "Chassis\nchassis\n"
        "4\n0 0\n1000 0\n1000 1000\n0 1000\n"
        "4\n0 0\n1000 0\n1000 1000\n0 1000\n"
        "1.0 0\n"
        "false\n"
        "false\n"
        "3 16 0 300 0\n"
        "0\n"
        "0\n0\n";
    std::vector<std::uint8_t> bytes(txt.begin(), txt.end());
    const ra2::Bot b = ra2::loadBot(bytes);
    if (b.components.empty()) return false;
    const auto& ch = b.components[0];
    // Cube width = 1000 * 0.0022 = 2.2 m, height = 1.0 m -> area = 2*(2.2*2.2) + 4*(2.2*1.0) = 9.68 + 8.8 = 18.48 m^2.
    const float expectedArea = 2.f * (2.2f * 2.2f) + 4.f * (2.2f * 1.0f);
    const float mass = ch.armorWeight * ch.surfaceArea;
    const int maxHp = static_cast<int>(ch.armorStrength * ch.surfaceArea);
    const bool ok = ch.armorId == 3 && std::fabs(ch.armorWeight - 16.f) < 1e-4f &&
                    std::fabs(ch.armorStrength - 300.f) < 1e-4f &&
                    std::fabs(ch.surfaceArea - expectedArea) < 1e-3f &&
                    std::fabs(mass - 16.f * expectedArea) < 0.05f &&
                    std::abs(maxHp - static_cast<int>(300.f * expectedArea)) <= 1;
    std::printf("  chassis armor area: id=%d w=%.1f s=%.1f area=%.2f(exp %.2f) mass=%.1f maxHp=%d (%s)\n",
                ch.armorId, ch.armorWeight, ch.armorStrength, ch.surfaceArea, expectedArea, mass, maxHp,
                ok ? "ok" : "FAIL");
    return ok;
}

static bool runCfzAndCombatStatsTest() {
    ra2::ComponentCatalog cat;
    cat.loadTxtMemory("components\\parent_axe.txt",
        "dir = axe\n"
        "model = axe.gmf\n"
        "base = Weapon\n"
        "type = weapons\n"
        "piercing = .4\n"
        "concussion = .9\n"
        "normal = false -1 0 0  -.7071 0 .7071\n");
    cat.loadTxtMemory("components\\child_axe.txt",
        "master = parent_axe.txt\n"
        "hitpoints = 1500\n");
    cat.loadTxtMemory("components\\plate.txt",
        "dir = ram_plate\n"
        "model = ramplate1.gmf\n"
        "base = Component\n"
        "type = extras\n"
        "material = metal(.4)\n"
        "fracture = 40\n");
    cat.loadTxtMemory("components\\wheel.txt",
        "dir = wheel1\n"
        "model = wheel1.gmf\n"
        "base = Wheel\n"
        "type = mobility\n"
        "material = rubber(0)\n");
    cat.loadTxtMemory("components\\board.txt",
        "dir = controlboard\n"
        "model = controlboard.gmf\n"
        "base = ControlBoard\n"
        "type = power\n"
        "damageable = false\n");

    const auto* ch = cat.statsFor("Components\\child_axe.txt");
    const auto* pl = cat.statsFor("Components\\plate.txt");
    const auto* wh = cat.statsFor("Components\\wheel.txt");
    const auto* bd = cat.statsFor("Components\\board.txt");
    bool memOk = ch && pl && wh && bd &&
                 cat.modelFor("Components\\child_axe.txt") == "axe/axe.gmf" &&
                 ch->base == "Weapon" && ch->category == 5 &&
                 std::fabs(ch->damageScale - 0.8f) < 1e-4f &&
                 std::fabs(ch->piercing - 0.4f) < 1e-4f &&
                 std::fabs(ch->concussion - 0.9f) < 1e-4f &&
                 std::fabs(ch->hitpoints - 1500.f) < 1e-3f &&
                 !ch->normalBothSides && ch->edgeNormals.size() == 2 &&
                 pl->material == ra2::MaterialKind::Metal &&
                 std::fabs(pl->damageScale - 0.4f) < 1e-4f &&
                 std::fabs(pl->fracture - 40.f) < 1e-3f &&
                 wh->material == ra2::MaterialKind::Rubber &&
                 std::fabs(wh->damageScale - 0.0f) < 1e-4f &&
                 bd->category == 1 && !bd->damageable &&
                 std::fabs(bd->hitpoints - 400.f) < 1e-3f &&
                 std::fabs(bd->fracture - 0.f) < 1e-4f;

    // Optional live archive checks when repo asset folders exist next to Robot Arena 2 Decompiled.
    namespace fs = std::filesystem;
    std::error_code ec;
    fs::path repoRoot;
    for (fs::path p = fs::current_path(ec); !p.empty(); p = p.parent_path()) {
        if (fs::exists(p / "Robot Arena 2 v1.4 2022 - Stock" / "Components.cfz", ec)) {
            repoRoot = p;
            break;
        }
        if (p == p.parent_path()) break;
    }

    bool cfzOk = true;
    int stockEntries = 0;
    bool dslCustomOk = true;
    if (!repoRoot.empty()) {
        const fs::path stockCfz = repoRoot / "Robot Arena 2 v1.4 2022 - Stock" / "Components.cfz";
        const auto entries = ra2::loadCfzFile(stockCfz.string());
        stockEntries = static_cast<int>(entries.size());

        ra2::ComponentCatalog stockCat;
        const bool loaded = stockCat.loadCfz(stockCfz.string());
        const auto* axe = stockCat.statsFor("Components\\axe.txt");
        const auto* ram = stockCat.statsFor("Components\\ramplate1.txt");
        const auto* cb = stockCat.statsFor("Components\\controlboard.txt");
        const auto* saw2 = stockCat.statsFor("Components\\styles\\sawblade2.txt");
        const auto* rt1 = stockCat.statsFor("Components\\razortip1.txt");
        cfzOk = loaded && stockEntries >= 135 &&
                axe && axe->base == "Weapon" && std::fabs(axe->damageScale - 0.8f) < 1e-4f &&
                !axe->normalBothSides && axe->edgeNormals.size() == 1 &&
                ram && std::fabs(ram->damageScale - 0.4f) < 1e-4f && std::fabs(ram->fracture - 40.f) < 1e-3f &&
                cb && !cb->damageable && cb->category == 1 &&
                saw2 && std::fabs(saw2->massOverride - 18.f) < 1e-3f &&
                rt1 && std::fabs(rt1->hitpoints - 500.f) < 1e-3f &&
                stockCat.modelFor("Components\\Styles\\sawblade2.txt") == "sawblade/sawblade2.gmf";

        const fs::path dslRoot = repoRoot / "DSL 2.1";
        if (fs::exists(dslRoot / "Components.cfz", ec)) {
            ra2::ComponentCatalog dslCat;
            const bool dslCfzLoaded = dslCat.loadCfz((dslRoot / "Components.cfz").string());
            dslCat.loadStatsDir((dslRoot / "Components").string());
            const auto* night = dslCat.statsFor("Components\\Nightmare.txt");
            const auto* etek = dslCat.statsFor("Components\\etek.txt");
            const auto* z2 = dslCat.statsFor("Components\\styles\\ztek2.txt");
            dslCustomOk = dslCfzLoaded && night && !dslCat.modelFor("Components\\Nightmare.txt").empty() &&
                          etek && std::fabs(etek->massOverride - 50.f) < 1e-3f &&
                          z2 && z2->base == "SpinMotor" && dslCat.masterFor("Components\\styles\\ztek2.txt") == "etek";
        }
    }

    const bool ok = memOk && cfzOk && dslCustomOk;
    std::printf("  cfz & combat stats: mem=%s stockCfz=%s(%d) dsl=%s (%s)\n",
                memOk ? "ok" : "FAIL", cfzOk ? "ok" : "FAIL", stockEntries,
                dslCustomOk ? "ok" : "FAIL", ok ? "ok" : "FAIL");
    return ok;
}

static bool runCombatDamagePipelineTest() {
    using namespace ra2::combat;
    const float qId[4] = {0.f, 0.f, 0.f, 1.f};
    const float s45 = std::sqrt(0.5f);
    const float qYaw90[4] = {0.f, s45, 0.f, s45};  // +90 deg around Y: local -X rotates to world +Z

    // 1. Base FUN_00489470 math & material guards (v=10, J=50 -> base before matScale: W/P/C combos)
    AttackerSpec wep; wep.material = ra2::MaterialKind::Metal; wep.damageScale = 0.8f; wep.piercing = 1.f; wep.concussion = 0.5f;
    AttackerSpec ram; ram.material = ra2::MaterialKind::Metal; ram.damageScale = 0.4f; ram.piercing = 0.f; ram.concussion = 1.f;
    AttackerSpec met; met.material = ra2::MaterialKind::Metal; met.damageScale = 0.1f; met.piercing = 0.f; met.concussion = 1.f;
    AttackerSpec rub; rub.material = ra2::MaterialKind::Rubber; rub.damageScale = 0.f; rub.piercing = 0.f; rub.concussion = 1.f;
    AttackerSpec arena = AttackerSpec::arenium();

    const float dWep = computeImpactDamage(wep, ra2::MaterialKind::Metal, 10.f, 50.f, {1, 0, 0}, qId);  // (100+25)*0.8 = 100
    const float dRam = computeImpactDamage(ram, ra2::MaterialKind::Metal, 10.f, 50.f, {1, 0, 0}, qId);  // 50*0.4 = 20
    const float dMet = computeImpactDamage(met, ra2::MaterialKind::Metal, 10.f, 50.f, {1, 0, 0}, qId);  // 50*0.1 = 5
    const float dRub = computeImpactDamage(rub, ra2::MaterialKind::Metal, 10.f, 50.f, {1, 0, 0}, qId);  // 0
    const float dArRub = computeImpactDamage(arena, ra2::MaterialKind::Rubber, 10.f, 50.f, {1, 0, 0}, qId); // 0
    const float dHitAr = computeImpactDamage(wep, ra2::MaterialKind::Arenium, 10.f, 50.f, {1, 0, 0}, qId); // 0
    const bool matOk = std::fabs(dWep - 100.f) < 1e-3f && std::fabs(dRam - 20.f) < 1e-3f &&
                       std::fabs(dMet - 5.f) < 1e-3f && dRub == 0.f && dArRub == 0.f && dHitAr == 0.f;

    // 2. Weapon::vt[6] directional edge normals + 90-deg body rotation + multi-normal cap 1.0
    std::vector<ra2::Vec3> singleN = {{-1.f, 0.f, 0.f}};
    wep.bodyEdgeNormals = &singleN;
    wep.normalBothSides = false;
    const float eFront = computeImpactDamage(wep, ra2::MaterialKind::Metal, 10.f, 50.f, {-1, 0, 0}, qId);
    const float eBack  = computeImpactDamage(wep, ra2::MaterialKind::Metal, 10.f, 50.f, {1, 0, 0}, qId);
    const float eSide  = computeImpactDamage(wep, ra2::MaterialKind::Metal, 10.f, 50.f, {0, 0, 1}, qId);
    const float eRot90 = computeImpactDamage(wep, ra2::MaterialKind::Metal, 10.f, 50.f, {0, 0, 1}, qYaw90);
    wep.normalBothSides = true;
    const float eBothBack = computeImpactDamage(wep, ra2::MaterialKind::Metal, 10.f, 50.f, {1, 0, 0}, qId);
    std::vector<ra2::Vec3> multiN = {{1, 0, 0}, {0.8f, 0.6f, 0.f}};
    wep.bodyEdgeNormals = &multiN;
    const float eCapped = computeImpactDamage(wep, ra2::MaterialKind::Metal, 10.f, 50.f, {1, 0, 0}, qId);
    const bool normOk = std::fabs(eFront - 100.f) < 1e-3f && eBack == 0.f && eSide == 0.f &&
                        std::fabs(eRot90 - 100.f) < 1e-3f && std::fabs(eBothBack - 100.f) < 1e-3f &&
                        std::fabs(eCapped - 100.f) < 1e-3f;

    // 3. Deadzone (<10), chassis spill damage, damageable=false ControlBoard, and 0 HP + 3 hits > 40 destruction
    BotCombatState bot;
    bot.comps.resize(4);
    bot.comps[0] = {true, 0, 100.f, 100.f, 0.f, true};                       // Chassis
    bot.comps[1] = {false, 1, 400.f, 400.f, 0.f, false};                      // ControlBoard (damageable=false)
    bot.comps[2] = {false, 1, 400.f, 400.f, 0.f, true};                       // Battery near impact (dist=0.5)
    bot.comps[3] = {false, 1, 400.f, 400.f, 0.f, true};                       // Battery far (dist=1.2)
    auto posFn = [](int ci) -> ra2::Vec3 {
        if (ci == 2) return {0.5f, 0.f, 0.f};
        if (ci == 3) return {1.2f, 0.f, 0.f};
        return {0.f, 0.f, 0.f};
    };
    const auto rLow = applyDamageToBot(bot, 0, 9.99f, {0, 0, 0}, posFn);      // ignored < 10
    const auto rHit1 = applyDamageToBot(bot, 0, 60.f, {0, 0, 0}, posFn);      // chHp: 100->40, spillDmg=(1-1)*60=0, crit=0
    const int critAfter1 = bot.critHits;
    const auto rHit2 = applyDamageToBot(bot, 0, 60.f, {0, 0, 0}, posFn);      // chHp: 40->-20 (<=0 && 60>40 -> crit=1), spillDmg=0.6*60=36 -> bat takes 18 (382)
    const int critAfter2 = bot.critHits;
    const float batHpAfterHit2 = bot.comps[2].curHp;
    const auto rSoft = applyDamageToBot(bot, 0, 35.f, {0, 0, 0}, posFn);      // chHp: -20->-55 (<=0 but 35<=40 -> crit still 1; negative curHp amplifies spill)
    const int critAfterSoft = bot.critHits;
    const auto rHit3 = applyDamageToBot(bot, 0, 50.f, {0, 0, 0}, posFn);      // crit=2
    const int critAfter3 = bot.critHits;
    const bool destroyedAfter3 = bot.destroyed;
    const auto rHit4 = applyDamageToBot(bot, 0, 41.f, {0, 0, 0}, posFn);      // crit=3 -> destroyed!
    const auto rPostChassis = applyDamageToBot(bot, 0, 60.f, {0, 0, 0}, posFn);  // post-destruction chassis hit: no extra crit/KO
    bot.comps.push_back({false, 2, 50.f, 10.f, 20.f, true});                 // attached external comp (idx 4)
    const auto rPostComp = applyDamageToBot(bot, 4, 100.f, {0, 0, 0}, posFn); // must still fracture & snap off!
    const bool spillCritOk = rLow.appliedDmg == 0.f &&
                             rHit1.appliedDmg == 60.f && critAfter1 == 0 &&
                             rHit2.critTriggered && critAfter2 == 1 &&
                             std::fabs(batHpAfterHit2 - 382.f) < 1e-2f &&
                             std::fabs(bot.comps[1].curHp - 400.f) < 1e-3f &&
                             bot.comps[2].curHp < batHpAfterHit2 &&
                             std::fabs(bot.comps[3].curHp - 400.f) < 1e-3f &&
                             !rSoft.critTriggered && critAfterSoft == 1 &&
                             rHit3.critTriggered && critAfter3 == 2 && !destroyedAfter3 &&
                             rHit4.critTriggered && rHit4.destroyedNow && bot.critHits == 3 && bot.destroyed &&
                             !rPostChassis.critTriggered && !rPostChassis.destroyedNow && bot.critHits == 3 &&
                             rPostComp.fracturedComp == 4;

    // 4. Live Jolt impact pipeline integration: Weapon block slamming into Chassis block
    PhysicsWorld w;
    w.setGravity({0, 0, 0});
    auto mkBox = [](float hx, float hy, float hz, float m, int compIdx) {
        PhysicsWorld::HullPart h;
        h.mass = m; h.friction = 0.2f; h.compIndex = compIdx;
        h.xyz = {-hx, -hy, -hz, hx, -hy, -hz, hx, hy, -hz, -hx, hy, -hz,
                 -hx, -hy,  hz, hx, -hy,  hz, hx, hy,  hz, -hx, hy,  hz};
        return std::vector<PhysicsWorld::HullPart>{h};
    };
    const BodyId bAtk = w.addDynamicCompound(mkBox(0.3f, 0.3f, 0.3f, 10.f, 1), {0, 2, 0}, 1.f, 0, 0, 10.f);
    const BodyId bTgt = w.addDynamicCompound(mkBox(0.5f, 0.5f, 0.5f, 40.f, 0), {2.0f, 2, 0}, 1.f, 1, 0, 40.f);
    w.setLinearVelocity(bAtk, {12.f, 0.f, 0.f});

    BotCombatState simTgt;
    simTgt.comps.push_back({true, 0, 200.f, 200.f, 0.f, true});
    AttackerSpec liveWep;
    liveWep.material = ra2::MaterialKind::Metal;
    liveWep.damageScale = 0.8f;
    liveWep.piercing = 1.f;
    liveWep.concussion = 0.5f;
    liveWep.normalBothSides = true;
    std::vector<ra2::Vec3> xEdge = {{1.f, 0.f, 0.f}};
    liveWep.bodyEdgeNormals = &xEdge;

    float liveDmg = 0.f;
    for (int i = 0; i < 60; ++i) {
        w.advance(PhysicsWorld::kStep);
        for (const auto& ev : w.drainImpacts()) {
            if (ev.botA == 0 && ev.botB == 1) {
                const auto q = w.orientation(ev.bodyA);
                const float q4[4] = {q.x, q.y, q.z, q.w};
                const float d = computeImpactDamage(liveWep, ra2::MaterialKind::Metal, ev.closingSpeed, ev.impulseJ,
                                                    {ev.normal.x, ev.normal.y, ev.normal.z}, q4);
                const auto r = applyDamageToBot(simTgt, ev.compB, d, {ev.point.x, ev.point.y, ev.point.z},
                                                [&](int) { auto o = w.origin(bTgt); return ra2::Vec3{o.x, o.y, o.z}; });
                liveDmg += r.appliedDmg;
            }
        }
    }
    const bool joltOk = liveDmg > 50.f && simTgt.chassisHp() < 150.f;

    const bool ok = matOk && normOk && spillCritOk && joltOk;
    std::printf("  combat pipeline: mat=%s norm=%s spillCrit=%s jolt(dmg=%.1f hp=%.1f)=%s (%s)\n",
                matOk ? "ok" : "FAIL", normOk ? "ok" : "FAIL", spillCritOk ? "ok" : "FAIL",
                liveDmg, simTgt.chassisHp(), joltOk ? "ok" : "FAIL", ok ? "ok" : "FAIL");
    return ok;
}

static bool runHpDegradationTest() {
    using namespace ra2::combat;
    // 1. ScaleByHP (FUN_0045fa90) math and motor-smoke flag (<= 50% HP)
    const bool curveOk = std::fabs(scaleByHp(100.f, 100.f) - 1.0f) < 1e-4f &&
                         std::fabs(scaleByHp(50.f, 100.f) - 0.75f) < 1e-4f &&
                         std::fabs(scaleByHp(0.f, 100.f) - 0.5f) < 1e-4f &&
                         std::fabs(scaleByHp(-20.f, 100.f) - 0.5f) < 1e-4f;
    BotCombatState cb;
    cb.comps.push_back({true, 0, 100.f, 100.f, 0.f, true});
    cb.comps.push_back({false, 2, 100.f, 100.f, 0.f, true});
    applyDamageToBot(cb, 1, 50.f, {0, 0, 0}, nullptr);
    const bool smokeOk = cb.comps[1].smoking && std::fabs(cb.compHpScale(1) - 0.75f) < 1e-4f;

    // 2. Battery supply degradation: 0.5 supply scale halves live output -> elecScale = 0.50 against 100 demand
    bool batOk = false;
    {
        PhysicsWorld w;
        w.setGravity({0, 0, 0});
        BodyId stat = w.addStaticBox({1, 1, 1}, {0, 0, 0});
        BodyId arm = w.addDynamicBox({0.2f, 0.2f, 0.2f}, {0, 3, 0}, 5.f);
        auto h = w.addHinge(stat, arm, {0, 3, 0}, {0, 1, 0}, 0, 100.f);
        w.setBotPowerSources(0, 100000.f, 100.f, 0.f, 0.f, true, false);
        w.setHingeMotor(h, 20.f, 50.f);
        w.advance(PhysicsWorld::kStep);
        const float fullSc = w.botPowerStatus(0).elecScale;
        w.setBotPowerHpScale(0, 0.5f, 1.f);
        w.advance(PhysicsWorld::kStep);
        const float halfSc = w.botPowerStatus(0).elecScale;
        batOk = std::fabs(fullSc - 1.0f) < 1e-3f && std::fabs(halfSc - 0.5f) < 0.02f;
    }

    // 3. Spin/Hinge motor degradation (1.0 vs 0.5 hpScale, unlimited battery)
    auto spinAngVel = [](float hpSc) {
        PhysicsWorld w;
        w.setGravity({0, 0, 0});
        BodyId stat = w.addStaticBox({1, 1, 1}, {0, 0, 0});
        BodyId rotor = w.addDynamicBox({0.5f, 0.2f, 0.5f}, {0, 3, 0}, 5.f);
        auto h = w.addHinge(stat, rotor, {0, 3, 0}, {0, 1, 0}, 0, 100.f);
        w.setBotPowerSources(0, 1e6f, 1000.f, 0.f, 0.f, true, false);
        w.setHingeHpScale(h, hpSc);
        w.setHingeMotor(h, 20.f, 200.f);
        for (int i = 0; i < 120; ++i) w.advance(PhysicsWorld::kStep);
        return std::fabs(w.angularVelocity(rotor).y);
    };
    const float hFull = spinAngVel(1.0f), hHalf = spinAngVel(0.5f);
    const float hRatio = hFull > 1e-3f ? hHalf / hFull : 0.f;
    const bool hingeOk = hRatio > 0.45f && hRatio < 0.55f;

    // 4. Magic wheel drive degradation (1.0 vs 0.5 hpScale)
    auto driveSpeed = [](float hpSc) {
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
        auto mwl = w.addMagicWheel(bot, wl, {0.f, 0.20f, -0.55f}, {0.f, 0.f, -1.f}, hl, 1.0f, true, 36.f, -1, 0.61f, 0.2f, 0, 100.f);
        auto mwr = w.addMagicWheel(bot, wr, {0.f, 0.20f,  0.55f}, {0.f, 0.f, -1.f}, hr, 1.0f, true, 36.f, -1, 0.61f, 0.2f, 0, 100.f);
        w.setBotPowerSources(0, 1e6f, 1000.f, 0.f, 0.f, true, false);
        w.setWheelHpScale(mwl, hpSc);
        w.setWheelHpScale(mwr, hpSc);
        w.setWheelDrive(mwl, 400.f, 1.f);
        w.setWheelDrive(mwr, 400.f, 1.f);
        for (int i = 0; i < 240; ++i) w.advance(PhysicsWorld::kStep);
        return w.linearVelocity(bot).x;
    };
    const float wFull = driveSpeed(1.0f), wHalf = driveSpeed(0.5f);
    const float wRatio = wFull > 1e-3f ? wHalf / wFull : 0.f;
    const bool wheelOk = wRatio > 0.43f && wRatio < 0.58f;

    // 5. BurstMotor degradation (1.0 vs 0.5 hpScale -> ~50% peak angular velocity)
    auto burstPeak = [](float hpSc) {
        PhysicsWorld w;
        w.setGravity({0, 0, 0});
        BodyId stat = w.addStaticBox({1, 1, 1}, {0, 0, 0});
        BodyId arm = w.addDynamicBox({0.2f, 0.2f, 0.8f}, {0, 3, 0}, 4.f);
        auto h = w.addHinge(stat, arm, {0, 3, -0.5f}, {1, 0, 0}, 0, 100.f);
        auto bm = w.addBurstMotor(h, stat, arm, 1.2f, 20.f, 400.f, 10.f, 200.f, 0.2f, 0, 100.f);
        w.setBotPowerSources(0, 1e6f, 1000.f, 0.f, 0.f, true, false);
        w.setBurstMotorHpScale(bm, hpSc);
        w.triggerBurstMotor(bm, true);
        float peak = 0.f;
        for (int i = 0; i < 60; ++i) {
            w.advance(PhysicsWorld::kStep);
            peak = std::max(peak, std::fabs(w.angularVelocity(arm).x));
        }
        return peak;
    };
    const float bFull = burstPeak(1.0f), bHalf = burstPeak(0.5f);
    const float bRatio = bFull > 1e-3f ? bHalf / bFull : 0.f;
    const bool burstOk = bRatio > 0.42f && bRatio < 0.58f;

    const bool ok = curveOk && smokeOk && batOk && hingeOk && wheelOk && burstOk;
    std::printf("  hp degradation: curve=%s smoke=%s bat=%s hinge(%.2f)=%s wheel(%.2f)=%s burst(%.2f)=%s (%s)\n",
                curveOk ? "ok" : "FAIL", smokeOk ? "ok" : "FAIL", batOk ? "ok" : "FAIL",
                hRatio, hingeOk ? "ok" : "FAIL", wRatio, wheelOk ? "ok" : "FAIL", bRatio, burstOk ? "ok" : "FAIL",
                ok ? "ok" : "FAIL");
    return ok;
}

static bool runFractureDetachmentTest() {
    using namespace ra2::combat;
    // 1. 5-condition fracture gate & recursive BFS subtree detachment
    ra2::Bot bot;
    bot.components.resize(5);
    bot.components[0].parent = -1;  // Chassis
    bot.components[1].parent = 0;   // InternalMotor
    bot.components[2].parent = 1;   // Extender (external mountZone 2)
    bot.components[3].parent = 2;   // ExternalMotor
    bot.components[4].parent = 3;   // Weapon

    BotCombatState cb;
    cb.comps.push_back({true,  0, 500.f, 500.f,  0.f, true});
    cb.comps.push_back({false, 1, 100.f, 100.f,  0.f, false});
    cb.comps.push_back({false, 2, 100.f, 100.f, 15.f, true});
    cb.comps.push_back({false, 2,  80.f,  80.f, 10.f, true});
    cb.comps.push_back({false, 2,  60.f,  60.f, 10.f, true});

    const auto r1 = applyDamageToBot(cb, 2, 70.f, {0, 0, 0}, nullptr);
    const float hpAfter1 = cb.comps[2].curHp;
    const bool smokeAfter1 = cb.comps[2].smoking;
    const auto r2 = applyDamageToBot(cb, 2, 10.f, {0, 0, 0}, nullptr);
    const float hpAfter2 = cb.comps[2].curHp;
    const auto r3 = applyDamageToBot(cb, 2, 12.f, {0, 0, 0}, nullptr);
    const bool gateOk = (r1.fracturedComp == -1 && std::fabs(hpAfter1 - 30.f) < 1e-3f && smokeAfter1 &&
                         r1.appliedDmg == 70.f &&
                         r2.fracturedComp == -1 && std::fabs(hpAfter2 - 20.f) < 1e-3f && r2.appliedDmg == 10.f &&
                         r3.fracturedComp == 2 && std::fabs(cb.comps[2].curHp - 8.f) < 1e-3f && r3.appliedDmg == 12.f);

    const std::vector<int> detached = detachSubtree(bot, cb, 2);
    const bool bfsOk = (detached.size() == 3 && detached[0] == 2 && detached[1] == 3 && detached[2] == 4 &&
                        cb.comps[0].detachState == 0 && cb.comps[1].detachState == 0 &&
                        cb.comps[2].detachState == 1 && cb.comps[3].detachState == 2 && cb.comps[4].detachState == 2 &&
                        !cb.comps[2].smoking && !cb.comps[3].smoking && !cb.comps[4].smoking &&
                        cb.compHpScale(2) == 0.f && cb.compHpScale(3) == 0.f && cb.compHpScale(4) == 0.f);

    const auto d2 = applyDamageToBot(cb, 2, 50.f, {0, 0, 0}, nullptr);
    const auto d3 = applyDamageToBot(cb, 3, 50.f, {0, 0, 0}, nullptr);
    const auto d4 = applyDamageToBot(cb, 4, 50.f, {0, 0, 0}, nullptr);
    const bool immuneOk = (d2.appliedDmg == 0.f && d2.fracturedComp == -1 &&
                           d3.appliedDmg == 0.f && d3.fracturedComp == -1 &&
                           d4.appliedDmg == 0.f && d4.fracturedComp == -1);

    // 2. PhysicsWorld live rebuildDynamicCompound + Arenium debris with 0.25s grace (no separation spike)
    PhysicsWorld w;
    w.setGravity({0, -9.81f, 0});
    w.addStaticBox({10.f, 0.5f, 10.f}, {0.f, -0.5f, 0.f});
    auto mkHull = [](float x0, float x1, float y0, float y1, float z0, float z1, float m, int compIdx) {
        PhysicsWorld::HullPart h;
        h.mass = m; h.friction = 0.4f; h.compIndex = compIdx;
        h.xyz = {x0, y0, z0, x1, y0, z0, x1, y1, z0, x0, y1, z0,
                 x0, y0, z1, x1, y0, z1, x1, y1, z1, x0, y1, z1};
        return h;
    };
    const auto hCore = mkHull(-0.4f, 0.4f, 0.0f, 0.4f, -0.4f, 0.4f, 20.f, 0);
    const auto hWing = mkHull(0.45f, 1.05f, 0.0f, 0.4f, -0.2f, 0.2f, 4.f, 2);
    const BodyId chassis = w.addDynamicCompound({hCore, hWing}, {0.f, 1.0f, 0.f}, 100.f, 0, 0, 24.f);
    const BodyId child = w.addDynamicCompound({mkHull(-0.2f, 0.2f, -0.2f, 0.2f, -0.2f, 0.2f, 2.f, 3)},
                                              {-0.6f, 1.2f, 0.f}, 100.f, 0, 1, 2.f);
    const auto hinge = w.addHinge(chassis, child, {-0.4f, 1.2f, 0.f}, {0.f, 0.f, 1.f}, 0, 0.f);
    w.setHingeMotor(hinge, 4.0f, 50.f);
    for (int i = 0; i < 48; ++i) w.advance(PhysicsWorld::kStep);

    const float angleBefore = w.hingeAngle(hinge);
    const auto cOrig = w.origin(chassis);
    const auto cVel = w.linearVelocity(chassis);
    const auto cAng = w.angularVelocity(chassis);
    const bool rebuilt = w.rebuildDynamicCompound(chassis, {hCore}, 100.f, 20.f);
    const BodyId debris = w.addDebrisCompound({mkHull(-0.3f, 0.3f, -0.2f, 0.2f, -0.2f, 0.2f, 4.f, 2)},
                                              {cOrig.x + 0.75f, cOrig.y + 0.2f, cOrig.z}, 100.f,
                                              cVel, cAng, 0, 0.25f, 4.f);

    float maxSpeed = 0.f;
    bool finiteOk = true;
    for (int i = 0; i < 144; ++i) {
        w.advance(PhysicsWorld::kStep);
        for (BodyId bid : {chassis, child, debris}) {
            const auto p = w.position(bid);
            const auto v = w.linearVelocity(bid);
            if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z) ||
                !std::isfinite(v.x) || !std::isfinite(v.y) || !std::isfinite(v.z)) {
                finiteOk = false;
            }
            const float spd = std::sqrt(v.x * v.x + v.y * v.y + v.z * v.z);
            maxSpeed = std::max(maxSpeed, spd);
        }
    }
    const float angleAfter = w.hingeAngle(hinge);
    const auto dPos = w.position(debris);
    const bool physOk = rebuilt && debris != kInvalidBody && finiteOk && maxSpeed < 20.f &&
                        std::isfinite(angleAfter) && std::fabs(angleAfter - angleBefore) > 0.1f &&
                        dPos.y > -0.2f && dPos.y < 0.6f;

    // 3. Wheel detachment must keep the motor's axle hinge attached & transfer axle hits into the motor.
    bool axleOk = false;
    {
        PhysicsWorld w2;
        w2.setGravity({0, -9.81f, 0});
        w2.addStaticBox({10.f, 0.5f, 10.f}, {0.f, -0.5f, 0.f});
        const auto hBase = mkHull(-0.4f, 0.4f, -0.2f, 0.2f, -0.4f, 0.4f, 30.f, 0);
        const auto hAxle = mkHull(0.45f, 0.70f, -0.10f, 0.10f, -0.10f, 0.10f, 10.f, 1);
        const auto hWheel = mkHull(0.70f, 0.90f, -0.25f, 0.25f, -0.25f, 0.25f, 8.f, 2);
        const BodyId c2 = w2.addDynamicCompound({hBase}, {0.f, 1.0f, 0.f}, 100.f, 0, 0, 30.f);
        const BodyId axle2 = w2.addDynamicCompound({hAxle, hWheel}, {0.f, 1.0f, 0.f}, 100.f, 0, 1, 18.f);
        const auto hinge2 = w2.addHinge(c2, axle2, {0.45f, 1.0f, 0.f}, {1.f, 0.f, 0.f}, 0, 0.f);
        const auto wheelId = w2.addMagicWheel(c2, axle2, {0.70f, 1.0f, 0.f}, {1.f, 0.f, 0.f}, hinge2,
                                              1.f, true, 30.f, -1, 0.61f, 0.2f, 0, 0.f);
        for (int i = 0; i < 12; ++i) w2.advance(PhysicsWorld::kStep);
        const float angBefore = w2.hingeAngle(hinge2);

        w2.disableWheel(wheelId, false);
        const bool axleRebuilt = w2.rebuildDynamicCompound(axle2, {hAxle}, 100.f, 10.f);
        w2.setHingeMotor(hinge2, 6.0f, 50.f);
        for (int i = 0; i < 96; ++i) w2.advance(PhysicsWorld::kStep);

        const float angAfter = w2.hingeAngle(hinge2);
        const auto cp = w2.position(c2);
        const auto ap = w2.position(axle2);
        const float dx = ap.x - cp.x, dy = ap.y - cp.y, dz = ap.z - cp.z;
        const float distCA = std::sqrt(dx * dx + dy * dy + dz * dz);

        const auto rh = w2.raycastBots({ap.x, ap.y + 1.0f, ap.z}, {ap.x, ap.y - 1.0f, ap.z}, true);
        BotCombatState cb2;
        cb2.comps.push_back({true,  0, 500.f, 500.f,  0.f, true});   // Chassis
        cb2.comps.push_back({false, 1, 400.f, 400.f, 20.f, true});   // Internal motor (owns axle hull)
        cb2.comps.push_back({false, 2, 400.f, 400.f, 20.f, true});   // Detached wheel
        cb2.comps[2].detachState = 1;
        const auto axleHit = applyDamageToBot(cb2, rh.compIndex, 250.f, {ap.x, ap.y, ap.z}, nullptr);

        axleOk = axleRebuilt && distCA < 1.2f && std::fabs(angAfter - angBefore) > 0.2f &&
                 rh.botSlot == 0 && rh.compIndex == 1 &&
                 std::fabs(cb2.comps[1].curHp - 150.f) < 1e-3f && cb2.comps[1].smoking &&
                 axleHit.fracturedComp == -1;
    }

    const bool ok = gateOk && bfsOk && immuneOk && physOk && axleOk;
    std::printf("  fracture/detach: gate=%s bfs=%s immune=%s phys(maxV=%.2f,dy=%.2f,dAng=%.2f)=%s axle=%s (%s)\n",
                gateOk ? "ok" : "FAIL", bfsOk ? "ok" : "FAIL", immuneOk ? "ok" : "FAIL",
                maxSpeed, dPos.y, std::fabs(angleAfter - angleBefore), physOk ? "ok" : "FAIL",
                axleOk ? "ok" : "FAIL", ok ? "ok" : "FAIL");
    return ok;
}

static bool runDeadBotAvoidanceTest() {
    auto flatRay = [](float, float, float, float, float, float) {
        return std::vector<botai::NavHit>{botai::NavHit{0.f, 1.f, 0.f, 0.f}};
    };
    auto noWall = [](float, float, float, float, float, float) { return false; };

    botai::NavGrid nav;
    nav.build(-10.f, 10.f, -2.f, 2.f, -10.f, 10.f, -5.f, {{0.f, 0.f, 0.f}}, {}, {}, flatRay, noWall);
    const int sIdx = nav.findNearestNode(-6.f, 0.f, 0.f);
    const int gIdx = nav.findNearestNode(6.f, 0.f, 0.f);
    const bool preClear = nav.isStraightClear(sIdx, gIdx, 1);

    const std::vector<botai::NavGrid::DynamicObstacle> pileup = {
        {0.f, 0.f, -1.0f, 1.0f},
        {0.f, 0.f,  0.0f, 1.0f},
        {0.f, 0.f,  1.0f, 1.0f},
    };
    nav.stampDynamicObstacles(pileup);
    const bool blockedStraight = !nav.isStraightClear(sIdx, gIdx, 1);

    const auto path = nav.findPath(-6.f, 0.f, 0.f, 6.f, 0.f, 0.f);
    float minWreckDist = 1e9f;
    float maxAbsZ = 0.f;
    botai::NavPoint prev{-6.f, 0.f, 0.f};
    for (const auto& wp : path) {
        maxAbsZ = std::max(maxAbsZ, std::fabs(wp.z));
        for (int k = 1; k <= 10; ++k) {
            const float t = static_cast<float>(k) / 10.f;
            const float px = prev.x + (wp.x - prev.x) * t;
            const float pz = prev.z + (wp.z - prev.z) * t;
            for (const auto& ob : pileup) {
                minWreckDist = std::min(minWreckDist, std::hypot(px - ob.x, pz - ob.z));
            }
        }
        prev = wp;
    }
    const bool detourOk = !path.empty() && minWreckDist >= 1.5f && maxAbsZ >= 2.0f;

    botai::Params bp;
    bp.maxTurn = 80.f;
    bp.topSpeed = 8.f;
    botai::Brain brain("Rammer", bp);
    botai::Self self;
    self.pos = {-6.f, 0.f};
    self.fwd = {1.f, 0.f};
    self.y = 0.f;
    float yaw = std::atan2(self.fwd.x, self.fwd.z);
    const std::vector<botai::Enemy> enemies = {{1, {6.f, 0.f}, false, 0.f}};
    std::atomic<int> budget{8};
    float maxTurnSeen = 0.f;
    float minSimWreckDist = 1e9f;
    for (int step = 0; step < 30; ++step) {
        budget.store(8, std::memory_order_relaxed);
        self.time = 0.5f + step * botai::Brain::kTickInterval;
        const auto bo = brain.step(botai::Brain::kTickInterval, self, enemies, {}, &nav, nullptr, &budget);
        maxTurnSeen = std::max(maxTurnSeen, std::fabs(bo.turn));
        // Integrate simple yaw/forward response to confirm closed-loop detour steering around the pileup.
        yaw += (bo.turn / 100.f) * 2.5f * botai::Brain::kTickInterval;
        self.fwd = {std::sin(yaw), std::cos(yaw)};
        self.speed = (bo.throttle / 100.f) * bp.topSpeed;
        self.pos = self.pos + self.fwd * (self.speed * botai::Brain::kTickInterval);
        for (const auto& ob : pileup) {
            minSimWreckDist = std::min(minSimWreckDist, std::hypot(self.pos.x - ob.x, self.pos.z - ob.z));
        }
        if (self.pos.x >= 5.0f) break;
    }
    const bool steerOk = maxTurnSeen > 15.f && self.pos.x >= 4.0f && minSimWreckDist >= 1.5f;

    // Soft-penalty fallback + hazard priority in a narrow [-8..8] x [-2..2] corridor
    botai::NavGrid corrHaz;
    corrHaz.build(-8.f, 8.f, -2.f, 2.f, -2.f, 2.f, -5.f, {{-6.f, 0.f, 1.f}},
                  {{-2.f, -1.f, -3.f, 2.f, 1.f, -0.1f}}, {}, flatRay, noWall);
    corrHaz.stampDynamicObstacles({{0.f, 0.f, 1.0f, 1.0f}});
    const auto hazPath = corrHaz.findPath(-6.f, 0.f, 1.0f, 6.f, 0.f, 1.0f);
    bool hazSafeOk = !hazPath.empty();
    for (const auto& wp : hazPath) {
        const int wi = corrHaz.findNearestNode(wp.x, wp.y, wp.z);
        if (wi >= 0 && corrHaz.nodes[wi].hazard) hazSafeOk = false;
    }

    botai::NavGrid corrFull;
    corrFull.build(-8.f, 8.f, -2.f, 2.f, -2.f, 2.f, -5.f, {{-6.f, 0.f, 0.f}}, {}, {}, flatRay, noWall);
    corrFull.stampDynamicObstacles({{0.f, 0.f, -1.5f, 1.2f}, {0.f, 0.f, 0.f, 1.2f}, {0.f, 0.f, 1.5f, 1.2f}});
    const auto wallToWallPath = corrFull.findPath(-6.f, 0.f, 0.f, 6.f, 0.f, 0.f);
    const bool fallbackOk = !wallToWallPath.empty();

    nav.clearDynamicObstacles();
    const bool postClear = nav.isStraightClear(sIdx, gIdx, 1);

    const bool ok = preClear && blockedStraight && detourOk && steerOk && hazSafeOk && fallbackOk && postClear;
    std::printf("  dead bot avoid: clear=%d/%d blk=%d minD=%.2f/%.2f turn=%.1f hazSafe=%d wall2wall=%d (%s)\n",
                preClear ? 1 : 0, postClear ? 1 : 0, blockedStraight ? 1 : 0,
                minWreckDist, minSimWreckDist, maxTurnSeen, hazSafeOk ? 1 : 0, fallbackOk ? 1 : 0,
                ok ? "ok" : "FAIL");
    return ok;
}

static bool runParticlePoolTest() {
    ra2fx::ParticlePool pool;
    pool.emitImpactSparks(0.f, 0.25f, 0.f, 0.f, 1.f, 0.f, 60.f, false);
    pool.emitImpactSparks(0.f, 0.25f, 0.f, 1.f, 0.f, 0.f, 40.f, true);
    pool.emitCritBurst(0.f, 0.4f, 0.f, 2);
    pool.emitDetachBurst(0.f, 0.5f, 0.f);
    const size_t initialCount = pool.count();
    for (size_t i = 0; i < ra2fx::ParticlePool::kMaxParticles + 200; ++i) {
        pool.emitSmokePuff(0.f, 0.2f, 0.f, 1.f, 0.f, -0.5f, (i & 1) != 0);
    }
    const bool capOk = initialCount > 30 && pool.count() == ra2fx::ParticlePool::kMaxParticles;

    bool finiteOk = true;
    bool floorOk = true;
    for (int s = 0; s < 50; ++s) {
        pool.step(0.05f, 0.f);
        for (const auto& p : pool.particles()) {
            if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z) ||
                !std::isfinite(p.vx) || !std::isfinite(p.vy) || !std::isfinite(p.vz)) {
                finiteOk = false;
            }
            if (p.gravity < -1.f && p.y < -0.05f) floorOk = false;
        }
    }
    const bool expireOk = (pool.count() == 0);

    ra2fx::DamagePopupPool popPool;
    popPool.addHit(1, 0.f, 0.2f, 0.f, 45.f, false, false);
    popPool.step(0.10f);
    popPool.addHit(1, 0.3f, 0.2f, 0.2f, 35.f, true, false);
    const bool coalesceOk = (popPool.count() == 1 &&
                             std::fabs(popPool.popups[0].amount - 80.f) < 1e-4f &&
                             popPool.popups[0].isCrit);
    popPool.addHit(2, 0.f, 0.2f, 0.f, 25.f, false, false);
    popPool.addHit(1, 3.0f, 0.2f, 0.f, 30.f, false, false);
    const bool distinctOk = (popPool.count() == 3);
    const float yBefore = popPool.popups[0].y;
    popPool.step(0.1f);
    const bool riseOk = (popPool.popups[0].y > yBefore);
    for (size_t i = 0; i < ra2fx::DamagePopupPool::kMaxPopups + 16; ++i) {
        popPool.addHit(static_cast<int>(i) + 10, static_cast<float>(i * 3), 0.2f, 0.f, 15.f, false, false);
    }
    const bool popCapOk = (popPool.count() == ra2fx::DamagePopupPool::kMaxPopups);
    for (int s = 0; s < 30; ++s) popPool.step(0.05f);
    const bool popExpireOk = (popPool.count() == 0);
    const bool popupsOk = coalesceOk && distinctOk && popCapOk && riseOk && popExpireOk;

    ra2fx::ElectricArcPool arcPool;
    arcPool.emitChassisCritArcs(0, 1, 12, 0.5f, 0.25f, 0.5f);
    const bool crit1ArcsOk = (arcPool.count() == 4);
    arcPool.emitChassisCritArcs(0, 2, 12, 0.5f, 0.25f, 0.5f);
    const bool crit2ArcsOk = (arcPool.count() == 11);
    arcPool.emitWorldArc(0.f, 0.f, 0.f, 2.f, 0.f, 0.f, 0.5f, 0.2f);
    const bool worldArcOk = (arcPool.count() == 12);

    float poly[(ra2fx::ElectricArcPool::kSegments + 1) * 3] = {};
    const auto seedBefore = arcPool.arcs[0].seed;
    ra2fx::ElectricArcPool::buildPolyline(0.f, 0.f, 0.f, 2.f, 0.f, 0.f, 0.2f, seedBefore,
                                          ra2fx::ElectricArcPool::kSegments, poly);
    bool polyOk = std::fabs(poly[0]) < 1e-5f && std::fabs(poly[1]) < 1e-5f && std::fabs(poly[2]) < 1e-5f &&
                  std::fabs(poly[ra2fx::ElectricArcPool::kSegments * 3] - 2.f) < 1e-5f;
    float midDisp = 0.f;
    for (int i = 0; i <= ra2fx::ElectricArcPool::kSegments; ++i) {
        if (!std::isfinite(poly[i * 3]) || !std::isfinite(poly[i * 3 + 1]) || !std::isfinite(poly[i * 3 + 2])) {
            polyOk = false;
        }
        if (i > 0 && i < ra2fx::ElectricArcPool::kSegments) {
            midDisp = std::max(midDisp, std::hypot(poly[i * 3 + 1], poly[i * 3 + 2]));
        }
    }
    polyOk = polyOk && (midDisp > 1e-4f);
    arcPool.step(0.05f);
    const bool reseedOk = !arcPool.arcs.empty() && (arcPool.arcs[0].seed != seedBefore);
    for (int i = 0; i < 270; ++i) arcPool.emitWorldArc(0.f, 0.f, 0.f, 1.f, 0.f, 0.f, 0.5f, 0.2f);
    const bool arcCapOk = (arcPool.count() == ra2fx::ElectricArcPool::kMaxArcs);
    for (int s = 0; s < 25; ++s) arcPool.step(0.05f);
    const bool arcExpireOk = (arcPool.count() == 0);
    const bool arcsOk = crit1ArcsOk && crit2ArcsOk && worldArcOk && polyOk && reseedOk && arcCapOk && arcExpireOk;

    const bool ok = capOk && finiteOk && floorOk && expireOk && popupsOk && arcsOk;
    std::printf("  particles: init=%zu cap=%d finite=%d floor=%d expire=%zu popups=%s arcs=%s (%s)\n",
                initialCount, capOk ? 1 : 0, finiteOk ? 1 : 0, floorOk ? 1 : 0, pool.count(),
                popupsOk ? "ok" : "FAIL", arcsOk ? "ok" : "FAIL", ok ? "ok" : "FAIL");
    return ok;
}

static bool runChassisDentingTest() {
    using ra2fx::ChassisDeform;
    const float ratioOk =
        std::fabs(ChassisDeform::maxDentForArmor(80.f) - 0.4f) < 1e-4f &&
        std::fabs(ChassisDeform::maxDentForArmor(100.f) - 0.32f) < 1e-4f &&
        std::fabs(ChassisDeform::maxDentForArmor(150.f) - (0.4f * 80.f / 150.f)) < 1e-4f &&
        std::fabs(ChassisDeform::maxDentForArmor(175.f) - (0.4f * 80.f / 175.f)) < 1e-4f;

    const std::vector<float> baseVerts = {
        0.5f, 0.0f, -0.5f,  0.5f, 0.0f,  0.5f,  0.5f, 0.4f,  0.5f,
        0.5f, 0.0f, -0.5f,  0.5f, 0.4f,  0.5f,  0.5f, 0.4f, -0.5f,
        0.5f, 0.0f,  3.0f,  0.5f, 0.0f,  3.5f,  0.5f, 0.4f,  3.0f
    };
    const std::vector<float> baseNorms = {
        1.f, 0.f, 0.f,  1.f, 0.f, 0.f,  1.f, 0.f, 0.f,
        1.f, 0.f, 0.f,  1.f, 0.f, 0.f,  1.f, 0.f, 0.f,
        1.f, 0.f, 0.f,  1.f, 0.f, 0.f,  1.f, 0.f, 0.f
    };
    auto singleHitDent = [&](float armorStrength) {
        ChassisDeform df;
        df.initFromTriangles(baseVerts.data(), baseNorms.data(), 9, armorStrength);
        df.applyHit({0.5f, 0.2f, 0.0f}, {-1.f, 0.f, 0.f}, 80.f);
        std::vector<float> v = baseVerts, n = baseNorms;
        df.writeToMesh(v.data(), n.data(), 9);
        return 0.5f - v[6];
    };
    const float dPl = singleHitDent(80.f);
    const float dAl = singleHitDent(100.f);
    const float dTi = singleHitDent(150.f);
    const float dSt = singleHitDent(175.f);
    const bool armorOk = ratioOk && (dPl > dAl) && (dAl > dTi) && (dTi > dSt) && (dSt > 0.05f);

    ChassisDeform df;
    df.initFromTriangles(baseVerts.data(), baseNorms.data(), 9, 80.f);
    const bool hit1Ok = df.applyHit({0.5f, 0.2f, 0.0f}, {-1.f, 0.f, 0.f}, 80.f);
    std::vector<float> v = baseVerts, n = baseNorms;
    df.writeToMesh(v.data(), n.data(), 9);
    const bool weldOk =
        hit1Ok &&
        std::fabs(v[0] - v[9]) < 1e-6f && std::fabs(v[1] - v[10]) < 1e-6f && std::fabs(v[2] - v[11]) < 1e-6f &&
        std::fabs(v[6] - v[12]) < 1e-6f && std::fabs(v[7] - v[13]) < 1e-6f && std::fabs(v[8] - v[14]) < 1e-6f;
    const bool radiusOk = std::fabs(v[18] - baseVerts[18]) < 1e-6f &&
                          std::fabs(v[19] - baseVerts[19]) < 1e-6f &&
                          std::fabs(v[20] - baseVerts[20]) < 1e-6f;
    const float depth1 = 0.5f - v[6];

    for (int k = 0; k < 10; ++k) {
        df.applyHit({0.5f, 0.2f, 0.0f}, {-1.f, -1.f, 0.f}, 100.f);
    }
    df.writeToMesh(v.data(), n.data(), 9);
    const float dx = v[6] - baseVerts[6];
    const float dy = v[7] - baseVerts[7];
    const float dz = v[8] - baseVerts[8];
    const float totalDisp = std::sqrt(dx * dx + dy * dy + dz * dz);
    const float maxTotal = std::max(ChassisDeform::maxDentForArmor(80.f) * ChassisDeform::kCumulativeMult, 0.45f);
    bool baseplateOk = true;
    for (int bc : {0, 1, 3}) {
        if (std::fabs(v[bc * 3] - baseVerts[bc * 3]) > 1e-6f ||
            std::fabs(v[bc * 3 + 1] - baseVerts[bc * 3 + 1]) > 1e-6f ||
            std::fabs(v[bc * 3 + 2] - baseVerts[bc * 3 + 2]) > 1e-6f) {
            baseplateOk = false;
        }
    }
    bool floorYOk = true;
    bool normOk = true;
    for (int uc : {2, 4, 5}) {
        if (v[uc * 3 + 1] < df.minRestY + 0.01f - 1e-5f) floorYOk = false;
    }
    for (int k = 0; k < 9; ++k) {
        if (!std::isfinite(n[k * 3]) || !std::isfinite(n[k * 3 + 1]) || !std::isfinite(n[k * 3 + 2]) ||
            n[k * 3] <= 0.f) {
            normOk = false;
        }
    }
    const bool cumOk = (0.5f - v[6]) > depth1 && totalDisp <= maxTotal + 1e-4f && floorYOk && normOk;

    const bool didReset = df.reset();
    df.writeToMesh(v.data(), n.data(), 9);
    bool resetOk = didReset && !df.hasDents && df.dirty;
    for (size_t i = 0; i < v.size(); ++i) {
        if (std::fabs(v[i] - baseVerts[i]) > 1e-6f || std::fabs(n[i] - baseNorms[i]) > 1e-6f) resetOk = false;
    }

    // Subdivision + popup underside ballooning test on coarse EMERGENCY-sized box (12 tris, h=0.85m).
    bool popupOk = false;
    {
        constexpr float W = 1.1f, H = 0.85f;
        std::vector<float> boxV, boxN, boxUv;
        auto pushTri = [&](float ax, float ay, float az, float bx, float by, float bz, float cx, float cy, float cz,
                           float nx, float ny, float nz,
                           float ua, float va, float ub, float vb, float uc, float vc) {
            boxV.insert(boxV.end(), {ax, ay, az, bx, by, bz, cx, cy, cz});
            boxN.insert(boxN.end(), {nx, ny, nz, nx, ny, nz, nx, ny, nz});
            boxUv.insert(boxUv.end(), {ua, va, ub, vb, uc, vc});
        };
        // Wound for {1, 1, -1} Z-reflection so e2 x e1 points outward.
        pushTri(-W, H, -W,  W, H, -W,  W, H,  W,  0,  1,  0,  0, 0, 1, 0, 1, 1);
        pushTri(-W, H, -W,  W, H,  W, -W, H,  W,  0,  1,  0,  0, 0, 1, 1, 0, 1);
        pushTri(-W, 0, -W,  W, 0,  W,  W, 0, -W,  0, -1,  0,  0, 0, 1, 1, 1, 0);
        pushTri(-W, 0, -W, -W, 0,  W,  W, 0,  W,  0, -1,  0,  0, 0, 0, 1, 1, 1);
        pushTri(-W, 0,  W, -W, H,  W,  W, H,  W,  0,  0,  1,  0, 0, 0, 1, 1, 1);
        pushTri(-W, 0,  W,  W, H,  W,  W, 0,  W,  0,  0,  1,  0, 0, 1, 1, 1, 0);
        pushTri( W, 0, -W,  W, H, -W, -W, H, -W,  0,  0, -1,  0, 0, 0, 1, 1, 1);
        pushTri( W, 0, -W, -W, H, -W, -W, 0, -W,  0,  0, -1,  0, 0, 1, 1, 1, 0);
        pushTri( W, 0,  W,  W, H,  W,  W, H, -W,  1,  0,  0,  0, 0, 0, 1, 1, 1);
        pushTri( W, 0,  W,  W, H, -W,  W, 0, -W,  1,  0,  0,  0, 0, 1, 1, 1, 0);
        pushTri(-W, 0, -W, -W, H, -W, -W, H,  W, -1,  0,  0,  0, 0, 0, 1, 1, 1);
        pushTri(-W, 0, -W, -W, H,  W, -W, 0,  W, -1,  0,  0,  0, 0, 1, 1, 1, 0);

        std::vector<float> subV, subN, subUv;
        ra2fx::subdivideChassisForDeform(boxV, boxN, boxUv, subV, subN, subUv);
        const int subTris = static_cast<int>(subV.size() / 9);
        const int subVertCount = static_cast<int>(subV.size() / 3);
        bool hasInteriorTop = false, hasMidWall = false, uvsOk = true, subNormsOk = true;
        for (int k = 0; k < subVertCount; ++k) {
            const float x = subV[k * 3], y = subV[k * 3 + 1], z = subV[k * 3 + 2];
            if (std::fabs(x) < 0.55f && std::fabs(z) < 0.55f && std::fabs(y - H) < 1e-3f) hasInteriorTop = true;
            if (std::fabs(y - 0.5f * H) < 1e-3f) hasMidWall = true;
            if (subUv[k * 2] < -1e-4f || subUv[k * 2] > 1.f + 1e-4f ||
                subUv[k * 2 + 1] < -1e-4f || subUv[k * 2 + 1] > 1.f + 1e-4f) uvsOk = false;
            if (!std::isfinite(subN[k * 3]) || !std::isfinite(subN[k * 3 + 1]) || !std::isfinite(subN[k * 3 + 2]))
                subNormsOk = false;
        }
        const bool subOk = (subTris > 12 && subTris <= 384) && hasInteriorTop && hasMidWall && uvsOk && subNormsOk;

        ChassisDeform popDf;
        popDf.initFromTriangles(subV.data(), subN.data(), subVertCount, 100.f);
        const bool hit1 = popDf.applyHit({0.f, 0.f, 0.f}, {0.f, 1.f, 0.f}, 100.f);
        float maxTopPuff1 = 0.f;
        bool popBaseLocked = true;
        for (size_t u = 0; u < popDf.curVerts.size(); ++u) {
            if (popDf.restVerts[u].y <= 0.015f) {
                const float dx = popDf.curVerts[u].x - popDf.restVerts[u].x;
                const float dy = popDf.curVerts[u].y - popDf.restVerts[u].y;
                const float dz = popDf.curVerts[u].z - popDf.restVerts[u].z;
                if (dx * dx + dy * dy + dz * dz > 1e-12f) popBaseLocked = false;
            } else if (popDf.restVerts[u].y > H - 0.05f) {
                maxTopPuff1 = std::max(maxTopPuff1, popDf.curVerts[u].y - popDf.restVerts[u].y);
            }
        }
        popDf.applyHit({0.f, 0.f, 0.f}, {0.f, 1.f, 0.f}, 100.f);
        popDf.applyHit({0.f, 0.f, 0.f}, {0.f, 1.f, 0.f}, 100.f);
        float maxTopPuff3 = 0.f;
        for (size_t u = 0; u < popDf.curVerts.size(); ++u) {
            if (popDf.restVerts[u].y > H - 0.05f) {
                maxTopPuff3 = std::max(maxTopPuff3, popDf.curVerts[u].y - popDf.restVerts[u].y);
            }
        }
        std::vector<float> pv = subV, pn = subN;
        popDf.writeToMesh(pv.data(), pn.data(), subVertCount);
        bool topNormsUp = true;
        for (int k = 0; k < subVertCount; ++k) {
            if (subN[k * 3 + 1] > 0.9f) {
                if (!std::isfinite(pn[k * 3]) || !std::isfinite(pn[k * 3 + 1]) || !std::isfinite(pn[k * 3 + 2]) ||
                    pn[k * 3 + 1] <= 0.f) topNormsUp = false;
            }
        }

        // Verify downward axe hit still dents interior top panel downward.
        ChassisDeform axeDf;
        axeDf.initFromTriangles(subV.data(), subN.data(), subVertCount, 100.f);
        axeDf.applyHit({0.f, H, 0.f}, {0.f, -1.f, 0.f}, 100.f);
        float minTopDent = 0.f;
        for (size_t u = 0; u < axeDf.curVerts.size(); ++u) {
            if (axeDf.restVerts[u].y > H - 0.05f) {
                minTopDent = std::min(minTopDent, axeDf.curVerts[u].y - axeDf.restVerts[u].y);
            }
        }
        popupOk = subOk && hit1 && popBaseLocked && maxTopPuff1 > 0.05f &&
                  maxTopPuff3 > maxTopPuff1 + 0.05f && topNormsUp && minTopDent < -0.05f;
    }

    const bool ok = armorOk && weldOk && baseplateOk && radiusOk && cumOk && resetOk && popupOk;
    std::printf("  chassis dent: armor(%.3f>%.3f>%.3f>%.3f)=%d weld=%d base=%d rad=%d cum(%.3f/%.3f)=%d rst=%d popup=%d (%s)\n",
                dPl, dAl, dTi, dSt, armorOk ? 1 : 0, weldOk ? 1 : 0, baseplateOk ? 1 : 0, radiusOk ? 1 : 0,
                totalDisp, maxTotal, cumOk ? 1 : 0, resetOk ? 1 : 0, popupOk ? 1 : 0, ok ? "ok" : "FAIL");
    return ok;
}

static bool runChassisDecalsTest() {
    using ra2fx::ChassisDecals;
    using ra2fx::DecalBitmap;

    // 1. Parse `decal =` metadata via ComponentCatalog (and stock CFZ if available).
    ra2::ComponentCatalog cat;
    cat.loadTxtMemory("Components\\test_axe.txt",
                      "base = Weapon\ntype = weapons\npiercing = 2\ndecal = single_slash.tga 0 0 1 .5 .5 1\n");
    const auto* tst = cat.statsFor("Components\\test_axe.txt");
    bool parseOk = tst && tst->decalFile == "single_slash.tga" &&
                   std::fabs(tst->decalSx - 0.5f) < 1e-4f && std::fabs(tst->decalSy - 0.5f) < 1e-4f;
    const std::string cfzPath = "V:/Github/ra2_decomp/Robot Arena 2 v1.4 2022 - Stock/Components.cfz";
    if (std::filesystem::exists(cfzPath)) {
        ra2::ComponentCatalog stockCat;
        if (stockCat.loadCfz(cfzPath)) {
            const auto* axe = stockCat.statsFor("Components\\axe.txt");
            if (!axe || axe->decalFile != "single_slash.tga") parseOk = false;
        }
    }

    // 2. Build synthetic 64x64 uncompressed 32-bit white TGA and a 16x16 red decal bitmap.
    constexpr int W = 64, H = 64;
    std::vector<std::uint8_t> srcTga(18 + W * H * 4, 255);
    srcTga[0] = 0; srcTga[1] = 0; srcTga[2] = 2;
    srcTga[12] = W & 0xFF; srcTga[13] = (W >> 8) & 0xFF;
    srcTga[14] = H & 0xFF; srcTga[15] = (H >> 8) & 0xFF;
    srcTga[16] = 32; srcTga[17] = 0x20;

    DecalBitmap stamp;
    stamp.w = 16; stamp.h = 16;
    stamp.rgba.resize(16 * 16 * 4);
    for (int i = 0; i < 16 * 16; ++i) {
        stamp.rgba[i * 4 + 0] = 220;
        stamp.rgba[i * 4 + 1] = 30;
        stamp.rgba[i * 4 + 2] = 30;
        stamp.rgba[i * 4 + 3] = 200;
    }

    // 4 triangles across 2 disconnected UV islands: Island 0 on +X wall, Island 1 on -X wall.
    const std::vector<float> verts = {
        0.5f, 0.0f, -0.5f,   0.5f, 0.0f,  0.5f,   0.5f, 0.5f,  0.5f,
        0.5f, 0.0f, -0.5f,   0.5f, 0.5f,  0.5f,   0.5f, 0.5f, -0.5f,
       -0.5f, 0.0f, -0.5f,  -0.5f, 0.5f,  0.5f,  -0.5f, 0.0f,  0.5f,
       -0.5f, 0.0f, -0.5f,  -0.5f, 0.5f, -0.5f,  -0.5f, 0.5f,  0.5f,
    };
    const std::vector<float> uvs = {
        0.05f, 0.05f,  0.45f, 0.05f,  0.45f, 0.45f,
        0.05f, 0.05f,  0.45f, 0.45f,  0.05f, 0.45f,
        0.55f, 0.55f,  0.95f, 0.95f,  0.95f, 0.55f,
        0.55f, 0.55f,  0.55f, 0.95f,  0.95f, 0.95f,
    };

    ChassisDecals cd;
    cd.initFromMesh(verts.data(), uvs.data(), 12, W, H);
    const bool lazyOk = cd.valid() && cd.curPixels.empty() && cd.pixelIsland.empty();

    const bool stamped1 = cd.applyStamp(srcTga, stamp, {0.5f, 0.25f, 0.0f}, {-1.f, 0.f, 0.f}, 0.55f, 0.55f, 1.0f);
    int redCount0 = 0, bleedCount1 = 0;
    if (cd.curPixels.size() == W * H * 4) {
        for (int py = 3; py <= 28; ++py) {
            for (int px = 3; px <= 28; ++px) {
                const std::uint8_t* p = cd.curPixels.data() + (py * W + px) * 4;
                if (p[0] > p[1] + 30) ++redCount0;
            }
        }
        for (int py = 35; py <= 60; ++py) {
            for (int px = 35; px <= 60; ++px) {
                const std::uint8_t* p = cd.curPixels.data() + (py * W + px) * 4;
                if (p[0] != 255 || p[1] != 255 || p[2] != 255) ++bleedCount1;
            }
        }
    }
    const bool maskOk = stamped1 && cd.hasStamps && cd.dirty && (redCount0 > 20) && (bleedCount1 == 0);

    const bool blockedCooldown = !cd.applyStamp(srcTga, stamp, {0.5f, 0.25f, 0.0f}, {-1.f, 0.f, 0.f}, 0.4f, 0.4f, 1.02f);
    const bool allowedLater = cd.applyStamp(srcTga, stamp, {0.5f, 0.25f, 0.0f}, {-1.f, 0.f, 0.f}, 0.4f, 0.4f, 1.10f);
    for (int k = 0; k < 70; ++k) {
        cd.applyStamp(srcTga, stamp, {0.5f, 0.25f, 0.0f}, {-1.f, 0.f, 0.f}, 0.4f, 0.4f, 1.20f + k * 0.10f);
    }
    const bool capOk = blockedCooldown && allowedLater && (cd.stampCount == ChassisDecals::kMaxStampsPerBot);

    const bool didReset = cd.reset(srcTga);
    bool cleanReset = didReset && !cd.hasStamps && cd.dirty && cd.curPixels.size() == W * H * 4;
    if (cleanReset) {
        for (size_t i = 0; i < cd.curPixels.size(); ++i) {
            if (cd.curPixels[i] != 255) { cleanReset = false; break; }
        }
    }
    cd.dirty = false;
    cd.releaseCpuCache();
    const bool resetOk = cleanReset && cd.curPixels.empty() && cd.pixelIsland.empty();

    const bool ok = parseOk && lazyOk && maskOk && capOk && resetOk;
    std::printf("  chassis decals: parse=%d lazy=%d stamp(%d px,bleed=%d)=%d cap(%d)=%d rst=%d (%s)\n",
                parseOk ? 1 : 0, lazyOk ? 1 : 0, redCount0, bleedCount1, maskOk ? 1 : 0,
                cd.stampCount, capOk ? 1 : 0, resetOk ? 1 : 0, ok ? "ok" : "FAIL");
    return ok;
}

static bool runMotorAxisCanonicalizationTest() {
    namespace fs = std::filesystem;
    std::error_code ec;
    fs::path repoRoot;
    for (fs::path p = fs::current_path(ec); !p.empty(); p = p.parent_path()) {
        if (fs::exists(p / "Robot Arena 2 v1.4 2022 - Stock" / "Components.cfz", ec)) {
            repoRoot = p;
            break;
        }
        if (p == p.parent_path()) break;
    }

    auto hasAxleKind = [](const ra2::GmfModel& m) {
        for (const auto& o : m.objects) {
            if (o.type != 21) continue;
            std::string lk;
            for (char c : o.attachKind) lk += static_cast<char>(std::tolower(static_cast<unsigned char>(c)));
            if (lk.find("axle_m") != std::string::npos) return true;
        }
        return false;
    };

    bool angOk = true, z1Ok = true, z2Ok = true, dslOk = true;
    if (!repoRoot.empty()) {
        const fs::path stockComp = repoRoot / "Robot Arena 2 v1.4 2022 - Stock" / "Components";
        const auto mAng = ra2::loadGmfFile((stockComp / "anglemotor" / "anglemotor1.gmf").string());
        const auto mZ1 = ra2::loadGmfFile((stockComp / "ztek" / "ztek1.gmf").string());
        const auto mZ2 = ra2::loadGmfFile((stockComp / "ztek" / "ztek2.gmf").string());

        angOk = hasAxleKind(mAng) && !mAng.hinges.empty() &&
                mAng.hinges[0].axis.z < -0.9f &&
                mAng.canonicalMotorAxis(mAng.hinges[0]).z < -0.9f;
        z1Ok = hasAxleKind(mZ1) && !mZ1.hinges.empty() &&
               mZ1.hinges[0].axis.z > 0.9f &&
               mZ1.canonicalMotorAxis(mZ1.hinges[0]).z < -0.9f;
        z2Ok = hasAxleKind(mZ2) && !mZ2.hinges.empty() &&
               mZ2.hinges[0].axis.z > 0.9f &&
               mZ2.canonicalMotorAxis(mZ2.hinges[0]).z < -0.9f;

        const fs::path dslComp = repoRoot / "DSL 2.1" / "Components";
        if (fs::exists(dslComp / "npcmotors" / "npc-t64.gmf", ec)) {
            const auto mNpc = ra2::loadGmfFile((dslComp / "npcmotors" / "npc-t64.gmf").string());
            const auto mWm = ra2::loadGmfFile((dslComp / "wheelmotor" / "wheelmotor.GMF").string());
            const bool npcOk = hasAxleKind(mNpc) && !mNpc.hinges.empty() &&
                               mNpc.hinges[0].axis.z < -0.9f &&
                               mNpc.canonicalMotorAxis(mNpc.hinges[0]).z > 0.9f;
            const bool wmOk = hasAxleKind(mWm) && !mWm.hinges.empty() &&
                              mWm.hinges[0].axis.y < -0.9f &&
                              mWm.canonicalMotorAxis(mWm.hinges[0]).y > 0.9f;
            dslOk = npcOk && wmOk;
        }
    }

    const bool ok = angOk && z1Ok && z2Ok && dslOk;
    std::printf("  motor axis canonicalization: anglemotor=%s ztek1=%s ztek2=%s dsl=%s (%s)\n",
                angOk ? "ok" : "FAIL", z1Ok ? "ok" : "FAIL", z2Ok ? "ok" : "FAIL",
                dslOk ? "ok" : "FAIL", ok ? "ok" : "FAIL");
    return ok;
}

static bool runPyBindingsAndAiScriptsTest() {
    namespace fs = std::filesystem;
    std::error_code ec;
    fs::path repoRoot;
    for (fs::path p = fs::current_path(ec); !p.empty(); p = p.parent_path()) {
        if (fs::exists(p / "Robot Arena 2 v1.4 2022 - Stock" / "AI" / "Bindings.py", ec)) {
            repoRoot = p;
            break;
        }
        if (p == p.parent_path()) break;
    }

    auto hasZoneRule = [](const ra2::AiClassProfile* p, const char* zn, const char* trig) {
        if (!p) return false;
        for (const auto& r : p->zoneRules) {
            if (r.zone == zn && std::find(r.triggers.begin(), r.triggers.end(), trig) != r.triggers.end()) return true;
        }
        return false;
    };
    auto hasSrimech = [](const ra2::AiClassProfile* p, const char* trig) {
        return p && std::find(p->srimechTriggers.begin(), p->srimechTriggers.end(), trig) != p->srimechTriggers.end();
    };

    bool stockOk = true, dslOk = true, starOk = true;
    int stockBinds = 0, dslBinds = 0, starBinds = 0, starProfs = 0;

    if (!repoRoot.empty()) {
        // 1. Stock: 15 teams, 45 Bindings.py entries
        {
            const fs::path stockAi = repoRoot / "Robot Arena 2 v1.4 2022 - Stock" / "AI";
            ra2::AiData ai;
            const bool tOk = ai.loadTeamsTxt((stockAi / "Teams.txt").string()) && ai.teams().size() == 15;
            const bool bOk = ai.loadBindingsPy((stockAi / "Bindings.py").string()) && ai.liveBindingCount() == 45;
            stockBinds = static_cast<int>(ai.liveBindingCount());
            ai.loadAiScripts(stockAi.string());
            const auto* lug = ai.bindingFor("", "LugNut");
            const auto* sent = ai.bindingFor("", "Sentinel");
            const auto* box = ai.bindingFor("", "The Boxer");
            const auto* arc = ai.bindingFor("", "Arc Pounder");
            const auto* alarm = ai.bindingFor("anything/custom.bot", "ALARM");
            stockOk = tOk && bOk &&
                      lug && std::fabs(lug->nose + 1.5707963f) < 1e-3f &&
                      sent && sent->car &&
                      box && box->triggers.size() == 2 && box->triggers[0] == "JabLeft" && box->triggers[1] == "JabRight" &&
                      arc && arc->ai == "Whipper" && arc->invertible && arc->whip == "around" && arc->zone == "swing" &&
                      alarm && alarm->ai == "Poker";
        }
        // 2. DSL 2.1: 21 teams, 125 Bindings.py entries, custom Omni/Frenzy/SwitchWep/Topknot
        const fs::path dslAi = repoRoot / "DSL 2.1" / "AI";
        if (fs::exists(dslAi / "Bindings.py", ec)) {
            ra2::AiData ai;
            const bool tOk = ai.loadTeamsTxt((dslAi / "Teams.txt").string()) && ai.teams().size() == 21;
            const bool bOk = ai.loadBindingsPy((dslAi / "Bindings.py").string()) && ai.liveBindingCount() == 125;
            dslBinds = static_cast<int>(ai.liveBindingCount());
            ai.loadAiScripts(dslAi.string());
            const auto* grog = ai.bindingFor("", "Grog, the Vengeful");
            const auto* hh = ai.bindingFor("", "Hammerhead Shark");
            const auto* ninja = ai.bindingFor("", "Ninja Assassin");
            const auto* pOmni = ai.profileFor("Omni");
            const auto* pFrenzy = ai.profileFor("Frenzy");
            const auto* pSw = ai.profileFor("SwitchWep");
            const auto* pTop = ai.profileFor("Topknot");
            dslOk = tOk && bOk &&
                    grog && std::fabs(grog->nose - 2.25f * 3.14159265f) < 1e-3f &&
                    hh && hh->ai == "Rammer" && hh->invertible &&
                    ninja && ninja->range && std::fabs(*ninja->range - 99.f) < 1e-3f &&
                    pOmni && pOmni->isSpinner && pOmni->defaultReloadTicks == 3 &&
                    hasZoneRule(pOmni, "weapon", "fire") && hasSrimech(pOmni, "srimech") &&
                    pFrenzy && pFrenzy->isWhipper && pFrenzy->whipChannel == "hammer" &&
                    pSw && hasZoneRule(pSw, "primarywep", "primarywep") && hasZoneRule(pSw, "otherwep2", "otherwep2") && hasSrimech(pSw, "srimech") &&
                    pTop && pTop->isWhipper && pTop->whipZone == "whipzone" &&
                    hasZoneRule(pTop, "axef", "firef") && hasZoneRule(pTop, "axer", "firer");
        }
        // 3. Starcore: 20 teams, 120 Bindings.py entries, ~100+ custom profiles + inheritance
        const fs::path starAi = repoRoot / "Robot Arena 2 v1.4 - Starcore" / "AI";
        if (fs::exists(starAi / "Bindings.py", ec)) {
            ra2::AiData ai;
            const bool tOk = ai.loadTeamsTxt((starAi / "Teams.txt").string()) && ai.teams().size() == 20;
            const bool bOk = ai.loadBindingsPy((starAi / "Bindings.py").string()) && ai.liveBindingCount() == 120;
            starBinds = static_cast<int>(ai.liveBindingCount());
            starProfs = static_cast<int>(ai.loadAiScripts(starAi.string()));
            const auto* pDual = ai.profileFor("Dual");
            const auto* pFbs = ai.profileFor("FBS");
            const auto* pEco = ai.profileFor("EcoOmni");
            starOk = tOk && bOk && starProfs >= 80 &&
                     pDual && hasZoneRule(pDual, "fire1", "fire1") && hasZoneRule(pDual, "fire2", "fire2") && hasSrimech(pDual, "srm") &&
                     pFbs && pFbs->isFbs && pFbs->isSpinner &&
                     pEco && pEco->isSpinner && hasZoneRule(pEco, "weapon", "fire") &&
                     hasZoneRule(pEco, "weapon2", "fire2") && hasSrimech(pEco, "srimech");
        }
    }

    // 4. Runtime Brain check for Omni + Frenzy profiles
    bool brainOk = false;
    {
        botai::Params po;
        po.useProfile = true;
        po.profEngage = true;
        po.profSpinner = true;
        po.spinRange = 6.0f;
        botai::Brain brOmni("Omni", po);
        botai::Self s;
        s.pos = {0, 0};
        s.fwd = {0, -1};
        s.inSmartZone = true;
        s.inverted = true;
        std::vector<botai::Enemy> en = {{1, {0, -3.f}, false, 0.f}};
        botai::Output outOmni;
        for (int k = 0; k < 4; ++k) outOmni = brOmni.step(0.125f, s, en);

        botai::Params pf;
        pf.useProfile = true;
        pf.profEngage = true;
        pf.profWhipper = true;
        pf.profWhipAnalog = true;
        botai::Brain brFrenzy("Frenzy", pf);
        s.inverted = false;
        bool sawPos = false, sawNeg = false;
        for (int k = 0; k < 16; ++k) {
            const auto of = brFrenzy.step(0.125f, s, en);
            if (of.whipAnalog > 0.5f) sawPos = true;
            if (of.whipAnalog < -0.5f) sawNeg = true;
        }
        brainOk = outOmni.spin && outOmni.fire && outOmni.selfRight && sawPos && sawNeg;
    }

    const bool ok = stockOk && dslOk && starOk && brainOk;
    std::printf("  py bindings & ai scripts: stock=%s(%d) dsl=%s(%d) starcore=%s(%d,%d prof) brain=%s (%s)\n",
                stockOk ? "ok" : "FAIL", stockBinds, dslOk ? "ok" : "FAIL", dslBinds,
                starOk ? "ok" : "FAIL", starBinds, starProfs, brainOk ? "ok" : "FAIL", ok ? "ok" : "FAIL");
    return ok;
}

static bool runAudioDspCompressorTest() {
    using namespace ra2::audio;
    MasterCompressor comp;
    comp.sampleRate = 48000.f;

    // 1. Sub-threshold signal stays transparent (~unity gain)
    std::vector<float> buf(960 * 2);
    for (int i = 0; i < 960; ++i) {
        const float s = 0.20f * std::sin(2.0f * 3.14159265f * 440.f * i / 48000.f);
        buf[2 * i] = s;
        buf[2 * i + 1] = s;
    }
    comp.processInterleavedStereo(buf.data(), 960);
    const float pk1 = comp.lastPeakOut.load();
    const bool unityOk = std::fabs(pk1 - 0.20f) < 1e-3f && comp.lastGain.load() > 0.99f;

    // 2. Moderate overload (2.0 peak) gets dynamically compressed below ceiling
    for (int i = 0; i < 960; ++i) {
        const float s = 2.0f * std::sin(2.0f * 3.14159265f * 440.f * i / 48000.f);
        buf[2 * i] = s;
        buf[2 * i + 1] = s;
    }
    comp.processInterleavedStereo(buf.data(), 960);
    const bool compOk = comp.lastPeakOut.load() <= comp.ceiling + 1e-5f && comp.lastGain.load() < 0.6f;

    // 3. Extreme Mega-Rumble overload (100.0 peak + NaN/Inf) stays finite and <= ceiling
    for (int i = 0; i < 960; ++i) {
        const float s = 100.0f * std::sin(2.0f * 3.14159265f * 220.f * i / 48000.f);
        buf[2 * i] = s;
        buf[2 * i + 1] = -s;
    }
    buf[10] = std::numeric_limits<float>::quiet_NaN();
    buf[11] = std::numeric_limits<float>::infinity();
    comp.processInterleavedStereo(buf.data(), 960);
    bool rumbleOk = true;
    for (float x : buf) {
        if (!std::isfinite(x) || std::fabs(x) > comp.ceiling + 1e-5f) {
            rumbleOk = false;
            break;
        }
    }

    // 4. Camera-relative spatialization & raylib pan polarity (0.5 center, <0.5 right, >0.5 left)
    const SpatialParams spCenter = computeSpatial({0, 0, -6}, {0, 0, 0}, {1, 0, 0}, 1.0f);
    const SpatialParams spRight  = computeSpatial({8, 0, -2}, {0, 0, 0}, {1, 0, 0}, 1.0f);
    const SpatialParams spLeft   = computeSpatial({-8, 0, -2}, {0, 0, 0}, {1, 0, 0}, 1.0f);
    const SpatialParams spFar    = computeSpatial({0, 0, -18}, {0, 0, 0}, {1, 0, 0}, 1.0f);
    const SpatialParams spOut    = computeSpatial({0, 0, -80}, {0, 0, 0}, {1, 0, 0}, 1.0f);
    const bool spatialOk = spCenter.audible && std::fabs(spCenter.pan - 0.5f) < 1e-3f &&
                           spRight.audible && spRight.pan < 0.15f &&
                           spLeft.audible && spLeft.pan > 0.85f &&
                           spCenter.volume > spFar.volume &&
                           !spOut.audible && spOut.volume == 0.0f;

    // 5. Motor sound .txt parsing & style inheritance + CFZ stock catalog check
    auto lowCmp = [](std::string s) {
        std::transform(s.begin(), s.end(), s.begin(), [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
        return s;
    };
    ra2::ComponentCatalog motorCat;
    motorCat.loadTxtMemory("Components\\parent_motor.txt",
                           "base = SpinMotor\ntype = mechanics\npower = 36 24\n"
                           "motorsound = sounds\\bigmotor_loop.wav\nfiresound = sounds\\burst_trigger.wav\n"
                           "damagesounds = sounds\\a.wav, sounds\\b.wav\n");
    motorCat.loadTxtMemory("Components\\Styles\\child_motor.txt",
                           "master = Components\\parent_motor.txt\npower = 36 48\n");
    const auto* mParent = motorCat.statsFor("Components\\parent_motor.txt");
    const auto* mChild = motorCat.statsFor("Components\\Styles\\child_motor.txt");
    const bool memTxtOk = mParent && lowCmp(mParent->motorSound) == "sounds\\bigmotor_loop.wav" &&
                          lowCmp(mParent->fireSound) == "sounds\\burst_trigger.wav" &&
                          mParent->damageSounds.size() == 2 &&
                          lowCmp(mParent->damageSounds[0]) == "sounds\\a.wav" &&
                          lowCmp(mParent->damageSounds[1]) == "sounds\\b.wav" &&
                          mChild && lowCmp(mChild->motorSound) == "sounds\\bigmotor_loop.wav" &&
                          lowCmp(mChild->fireSound) == "sounds\\burst_trigger.wav" &&
                          mChild->damageSounds.size() == 2;
    bool stockTxtOk = true;
    const std::string cfzPath = "V:/Github/ra2_decomp/Robot Arena 2 v1.4 2022 - Stock/Components.cfz";
    if (std::filesystem::exists(cfzPath)) {
        ra2::ComponentCatalog stockCat;
        if (stockCat.loadCfz(cfzPath)) {
            const auto* am = stockCat.statsFor("Components\\anglemotor1.txt");
            const auto* rb = stockCat.statsFor("Components\\redbird1.txt");
            const auto* zt = stockCat.statsFor("Components\\ztek1.txt");
            const auto* z2 = stockCat.statsFor("Components\\Styles\\ztek2.txt");
            const auto* cs = stockCat.statsFor("Components\\carsteering1.txt");
            const auto* bm = stockCat.statsFor("Components\\burst motor.txt");
            const auto* bp = stockCat.statsFor("Components\\burstpiston1.txt");
            const auto* bs = stockCat.statsFor("Components\\burst_small1.txt");
            const auto* hm = stockCat.statsFor("Components\\hammer.txt");
            const auto* ca = stockCat.statsFor("Components\\chassis_alum.txt");
            const auto* cSt = stockCat.statsFor("Components\\chassis_steel.txt");
            const auto* ct = stockCat.statsFor("Components\\chassis_tit.txt");
            const auto* cp = stockCat.statsFor("Components\\chassis_plast.txt");
            const auto* mw = stockCat.statsFor("Components\\miniwheel.txt");
            if (!am || lowCmp(am->motorSound) != "sounds\\motorloop2.wav" ||
                !rb || lowCmp(rb->motorSound) != "sounds\\motorloop.wav" ||
                !zt || lowCmp(zt->motorSound) != "sounds\\bigmotor_loop.wav" ||
                !z2 || lowCmp(z2->motorSound) != "sounds\\bigmotor_loop.wav" ||
                !cs || lowCmp(cs->motorSound) != "sounds\\motorloop.wav" ||
                !bm || lowCmp(bm->fireSound) != "sounds\\burst_trigger.wav" ||
                !bp || lowCmp(bp->fireSound) != "sounds\\air_trigger.wav" ||
                !bs || lowCmp(bs->fireSound) != "sounds\\burstmotor_fire.wav" ||
                !hm || hm->damageSounds.size() != 1 || lowCmp(hm->damageSounds[0]) != "sounds\\hammer_hit.wav" ||
                !ca || ca->damageSounds.size() != 3 ||
                !cSt || cSt->damageSounds.size() != 2 ||
                !ct || ct->damageSounds.size() != 2 ||
                !cp || cp->damageSounds.size() != 2 ||
                !mw || mw->damageSounds.size() != 2) {
                stockTxtOk = false;
                std::printf("  [mtxt diag] am='%s' bm='%s' hm=%zu ca=%zu\n",
                            am ? am->motorSound.c_str() : "<null>",
                            bm ? bm->fireSound.c_str() : "<null>",
                            hm ? hm->damageSounds.size() : 0,
                            ca ? ca->damageSounds.size() : 0);
            }
        }
    }
    const bool motorTxtOk = memTxtOk && stockTxtOk;

    // 6. computeMotorAudio speed-to-pitch curve, battery sag, and weapon coasting
    const MotorAudioParams maStop = computeMotorAudio(0.0f, 1.0f, false);
    const MotorAudioParams maAng  = computeMotorAudio(18.0f, 1.0f, true);
    const MotorAudioParams maRed  = computeMotorAudio(26.0f, 1.0f, true);
    const MotorAudioParams maZtek = computeMotorAudio(36.0f, 1.0f, true);
    const MotorAudioParams maLow  = computeMotorAudio(9.0f, 0.25f, true);
    const MotorAudioParams maWepCoast = computeMotorAudio(15.0f, 1.0f, false, true);
    const MotorAudioParams maWhlCoast = computeMotorAudio(15.0f, 1.0f, false, false);
    const bool motorCurveOk = (!maStop.active && maStop.volume == 0.0f) &&
                              (maZtek.pitch > maRed.pitch && maRed.pitch > maAng.pitch) &&
                              (maLow.pitch < maZtek.pitch && maLow.volume < maZtek.volume) &&
                              (maWepCoast.active && maWepCoast.volume > maWhlCoast.volume);

    // 7. computeDamageAudio: volume scales strongly with damage; heavy hits louder & slightly deeper
    const DamageAudioParams daIdle  = computeDamageAudio(0.0f, 0.5f, false, false, 0.5f);
    const DamageAudioParams daBump  = computeDamageAudio(0.0f, 4.0f, false, false, 0.5f);
    const DamageAudioParams daMin   = computeDamageAudio(10.0f, 4.0f, false, false, 0.5f);
    const DamageAudioParams da15    = computeDamageAudio(15.0f, 5.0f, false, false, 0.5f);
    const DamageAudioParams da60    = computeDamageAudio(60.0f, 8.0f, false, false, 0.5f);
    const DamageAudioParams da150   = computeDamageAudio(150.0f, 12.0f, false, false, 0.5f);
    const DamageAudioParams da350   = computeDamageAudio(350.0f, 18.0f, false, false, 0.5f);
    const bool dmgCurveOk = (!daIdle.audible && daIdle.volume == 0.0f) &&
                            (daBump.audible && daBump.volume < daMin.volume) &&
                            (da15.volume < da60.volume && da60.volume < da150.volume && da150.volume < da350.volume) &&
                            (da60.volume >= 0.70f) &&
                            (da350.volume > 2.5f * daMin.volume && da350.pitch < daMin.pitch);

    const bool ok = unityOk && compOk && rumbleOk && spatialOk && motorTxtOk && motorCurveOk && dmgCurveOk;
    std::printf("  audio dsp & spatial: unity=%s comp=%s rumble=%s spatial=%s mtxt=%s mcurve=%s dcurve=%s (%s)\n",
                unityOk ? "ok" : "FAIL", compOk ? "ok" : "FAIL",
                rumbleOk ? "ok" : "FAIL", spatialOk ? "ok" : "FAIL",
                motorTxtOk ? "ok" : "FAIL", motorCurveOk ? "ok" : "FAIL",
                dmgCurveOk ? "ok" : "FAIL", ok ? "ok" : "FAIL");
    return ok;
}

static bool runRA2ConfigTest() {
    const std::string stockSample =
        "[Begin Graphics Config]\r\n"
        "3DHardware=1\r\n"
        "FullScreen=0\r\n"
        "FSDisplayWidth=1600\r\n"
        "[End Graphics Config]\r\n"
        "[Begin RA2 Config]\r\n"
        "EventNumBots=4\r\n"
        "GraphicDetail=2\r\n"
        "GraphicEffects=1\r\n"
        "GraphicMessages=1\r\n"
        "ArenaIntros=0\r\n"
        "SoundVolume=-2578\r\n"
        "MusicVolume=-4000\r\n"
        "MusicMuted=1\r\n"
        "SoundMuted=0\r\n"
        "DefaultCamera=orbit\r\n"
        "[End RA2 Config]\r\n"
        "[Begin Input Config]\r\n"
        "device0 = guid 1234; deadzone 500\r\n"
        "[End Input Config]\r\n";

    const ra2::RA2Config defCfg{};
    const bool defOk = defCfg.soundVolumeDb == -2000 && defCfg.musicVolumeDb == -2000 &&
                       defCfg.crowdVolumeDb == -2000 && defCfg.announcerVolumeDb == -2000 &&
                       std::fabs(ra2::RA2Config::dbToSlider01(defCfg.soundVolumeDb) - 0.5f) < 1e-5f;

    const ra2::RA2Config p1 = ra2::parseRA2Config(stockSample);
    const bool parseOk = defOk && !p1.borderless && p1.graphicEffects && p1.statusMessages && !p1.arenaIntros &&
                         p1.soundVolumeDb == -2578 && p1.musicVolumeDb == -4000 &&
                         !p1.soundMuted && p1.musicMuted && p1.defaultCamera == "orbit";

    const float uMin = ra2::RA2Config::dbToSlider01(-4000);
    const float uMax = ra2::RA2Config::dbToSlider01(0);
    const float uMid = ra2::RA2Config::dbToSlider01(-2578);
    const int rtDb = ra2::RA2Config::slider01ToDb(uMid);
    const bool sliderOk = std::fabs(uMin - 0.0f) < 1e-5f && std::fabs(uMax - 1.0f) < 1e-5f &&
                          std::abs(rtDb - (-2578)) <= 1 &&
                          ra2::RA2Config::slider01ToGain(0.0f) == 0.0f &&
                          std::fabs(ra2::RA2Config::slider01ToGain(1.0f) - 1.0f) < 1e-5f;

    ra2::RA2Config mod = p1;
    mod.borderless = true;
    mod.graphicEffects = false;
    mod.statusMessages = false;
    mod.arenaIntros = true;
    mod.soundVolumeDb = -600;
    mod.musicVolumeDb = -1200;
    mod.crowdVolumeDb = -850;
    mod.announcerVolumeDb = -400;
    mod.musicMuted = false;
    mod.soundMuted = true;
    mod.crowdMuted = true;
    mod.announcerMuted = true;
    mod.defaultCamera = "watch";
    const std::string updated = ra2::updateRA2ConfigText(stockSample, mod);
    const ra2::RA2Config p2 = ra2::parseRA2Config(updated);
    const bool roundTripOk = p2.borderless && !p2.graphicEffects && !p2.statusMessages && p2.arenaIntros &&
                             p2.soundVolumeDb == -600 && p2.musicVolumeDb == -1200 &&
                             p2.crowdVolumeDb == -850 && p2.announcerVolumeDb == -400 &&
                             !p2.musicMuted && p2.soundMuted && p2.crowdMuted && p2.announcerMuted &&
                             p2.defaultCamera == "watch";
    const bool preserveOk = updated.find("FSDisplayWidth=1600") != std::string::npos &&
                            updated.find("EventNumBots=4") != std::string::npos &&
                            updated.find("device0 = guid 1234; deadzone 500") != std::string::npos;
    const bool camNormOk = ra2::RA2Config::normalizeCameraName("driver") == "driver" &&
                           ra2::RA2Config::normalizeCameraName("Cinematic") == "cinematic" &&
                           ra2::RA2Config::normalizeCameraName("unknown") == "orbit";

    const bool ok = parseOk && sliderOk && roundTripOk && preserveOk && camNormOk;
    std::printf("  ra2.cfg config: parse=%s slider=%s roundtrip=%s preserve=%s cam=%s (%s)\n",
                parseOk ? "ok" : "FAIL", sliderOk ? "ok" : "FAIL",
                roundTripOk ? "ok" : "FAIL", preserveOk ? "ok" : "FAIL",
                camNormOk ? "ok" : "FAIL", ok ? "ok" : "FAIL");
    return ok;
}

static bool runCrowdAudioDirectorTest() {
    using namespace ra2::audio;
    CrowdAudioDirector dir;
    dir.reset();
    std::vector<OneShotCmd> cmds;

    const auto initOut = dir.step(0.1f, false);
    const bool initOk = (initOut.tier == CrowdTier::Normal &&
                         std::string(initOut.bedClip) == "sounds\\crowd\\normal_loop.wav" &&
                         initOut.chantLoopClip == nullptr && initOut.chantLoopVolume == 0.0f);

    // Non-LoudCheer hits must NEVER emit chant.wav or stompstompclap.wav in oneShots
    bool nonLoudCleanOk = true;
    auto hasChantClip = [](const char* p) -> bool {
        return p && (std::string(p) == "sounds\\crowd\\chant.wav" ||
                     std::string(p) == "sounds\\crowd\\stompstompclap.wav");
    };
    dir.onDamageHit(55.f, false, false, cmds);
    for (const auto& c : cmds) if (dir.tier() != CrowdTier::LoudCheer && hasChantClip(c.clip)) nonLoudCleanOk = false;
    cmds.clear();
    for (int i = 0; i < 18; ++i) dir.step(0.25f, false);  // clear burstCooldown (4.5s) before heavy escalation

    // Escalate to LoudCheer with heavy hits + crit + KO
    dir.onDamageHit(140.f, false, true, cmds);
    dir.onDamageHit(320.f, true, false, cmds);
    dir.onElimination(false, cmds);
    const bool loudReachedOk = (dir.tier() == CrowdTier::LoudCheer && !cmds.empty());

    // Sustain LoudCheer for > 5s so chant/stompstompclap loop engages
    bool chantTriggeredInLoud = false;
    for (int i = 0; i < 120; ++i) {
        if (i % 15 == 0) dir.onDamageHit(80.f, false, false, cmds);  // keep lullTime low & LoudCheer sustained
        const auto st = dir.step(0.05f, false);
        if (st.chantLoopClip != nullptr) {
            if (st.tier == CrowdTier::LoudCheer && hasChantClip(st.chantLoopClip) && st.chantLoopVolume > 0.1f) {
                chantTriggeredInLoud = true;
            } else {
                nonLoudCleanOk = false;
            }
        }
        for (const auto& c : st.oneShots) {
            if (st.tier != CrowdTier::LoudCheer && hasChantClip(c.clip)) nonLoudCleanOk = false;
        }
    }

    // Long quiet stretch: must drop out of LoudCheer cleanly, never play chant outside LoudCheer,
    // reach Bored tier, and emit heckling.
    bool leftLoudStoppedChant = false;
    bool heckledOk = false;
    CrowdTier finalTier = CrowdTier::LoudCheer;
    for (int i = 0; i < 600; ++i) {
        const auto st = dir.step(0.1f, false);
        finalTier = st.tier;
        if (st.tier != CrowdTier::LoudCheer) {
            if (st.chantLoopClip == nullptr && st.chantLoopVolume == 0.0f) leftLoudStoppedChant = true;
            else nonLoudCleanOk = false;
            for (const auto& c : st.oneShots) {
                if (hasChantClip(c.clip)) nonLoudCleanOk = false;
                if (c.clip && (std::string(c.clip) == "sounds\\crowd\\boo.wav" ||
                               std::string(c.clip) == "sounds\\crowd\\comeon.wav" ||
                               std::string(c.clip) == "sounds\\crowd\\youmakemesick.wav")) {
                    heckledOk = true;
                }
            }
        }
    }
    const bool boredReachedOk = (finalTier == CrowdTier::Bored);

    // Verify 8-bit -> 16-bit WAV streaming upgrade (fixes raylib 5.5 UpdateMusicStream garbage playback)
    std::vector<unsigned char> wav8(44 + 3, 0);
    auto wr16 = [&](size_t o, std::uint16_t v) { wav8[o] = v & 0xFF; wav8[o + 1] = (v >> 8) & 0xFF; };
    auto wr32 = [&](size_t o, std::uint32_t v) {
        wav8[o] = v & 0xFF; wav8[o + 1] = (v >> 8) & 0xFF;
        wav8[o + 2] = (v >> 16) & 0xFF; wav8[o + 3] = (v >> 24) & 0xFF;
    };
    std::memcpy(wav8.data(), "RIFF", 4); wr32(4, 36 + 3);
    std::memcpy(wav8.data() + 8, "WAVE", 4); std::memcpy(wav8.data() + 12, "fmt ", 4);
    wr32(16, 16); wr16(20, 1); wr16(22, 1); wr32(24, 22050); wr32(28, 22050); wr16(32, 1); wr16(34, 8);
    std::memcpy(wav8.data() + 36, "data", 4); wr32(40, 3);
    wav8[44] = 0x00; wav8[45] = 0x80; wav8[46] = 0xFF;
    const bool upg1 = upgradeWav8To16IfNeeded(wav8);
    const bool upgIdemp = !upgradeWav8To16IfNeeded(wav8);
    auto rd16s = [&](size_t o) -> std::int16_t {
        return static_cast<std::int16_t>(wav8[o] | (static_cast<std::uint16_t>(wav8[o + 1]) << 8));
    };
    bool wavUpgOk = upg1 && upgIdemp && wav8.size() == 44 + 6 &&
                    (wav8[34] | (wav8[35] << 8)) == 16 &&
                    rd16s(44) == -32768 && rd16s(46) == 0 && rd16s(48) == 32512;
    const std::string stockCrowdWav = "V:/Github/ra2_decomp/Robot Arena 2 v1.4 2022 - Stock/Sounds/crowd/normal_loop.wav";
    if (std::filesystem::exists(stockCrowdWav)) {
        std::ifstream f(stockCrowdWav, std::ios::binary);
        std::vector<unsigned char> sb((std::istreambuf_iterator<char>(f)), std::istreambuf_iterator<char>());
        if (!upgradeWav8To16IfNeeded(sb) || (sb[34] | (sb[35] << 8)) != 16) wavUpgOk = false;
    }

    const bool ok = initOk && loudReachedOk && chantTriggeredInLoud && leftLoudStoppedChant &&
                    nonLoudCleanOk && boredReachedOk && heckledOk && wavUpgOk;
    std::printf("  crowd director: init=%s loud=%s chantInLoud=%s exitStop=%s clean=%s bored=%s heckle=%s wav8to16=%s (%s)\n",
                initOk ? "ok" : "FAIL", loudReachedOk ? "ok" : "FAIL",
                chantTriggeredInLoud ? "ok" : "FAIL", leftLoudStoppedChant ? "ok" : "FAIL",
                nonLoudCleanOk ? "ok" : "FAIL", boredReachedOk ? "ok" : "FAIL",
                heckledOk ? "ok" : "FAIL", wavUpgOk ? "ok" : "FAIL", ok ? "ok" : "FAIL");
    return ok;
}

static bool runAnnouncerQueueTest() {
    using namespace ra2::audio;
    AnnouncerQueue q;

    // 1. Priority ordering + breath gap serialization + dedupe
    q.enqueue("low.wav", AnnouncerPriority::Low, 0.8f, 6.0f, false);
    q.enqueue("low.wav", AnnouncerPriority::Low, 0.8f, 6.0f, false);  // duplicate ignored
    q.enqueue("high.wav", AnnouncerPriority::High, 0.9f, 6.0f, false);
    const bool dedupeOk = (q.pendingCount() == 2);
    const auto a1 = q.step(0.01f, false);
    const bool prioOk = (!a1.stopCurrent && a1.playClip == "high.wav");
    const auto aWait = q.step(0.05f, true);  // still playing -> waits
    const auto aGap0 = q.step(0.05f, false); // breath gap starts (0.18s - 0.05s = 0.13s)
    const auto aGap1 = q.step(0.15f, false); // breath gap elapsed -> plays low.wav
    const bool gapOk = aWait.playClip.empty() && aGap0.playClip.empty() && (aGap1.playClip == "low.wav");

    // 2. Critical interrupt replaces currently playing lower-priority clip immediately
    q.enqueue("crit.wav", AnnouncerPriority::Critical, 0.95f, 5.0f, true);
    const auto aInt = q.step(0.01f, true);
    const bool intOk = (aInt.stopCurrent && aInt.playClip == "crit.wav");

    // 3. Stale item expiry (drops when age > maxWaitSecs while busy)
    q.enqueue("stale.wav", AnnouncerPriority::Normal, 0.9f, 0.5f, false);
    (void)q.step(0.30f, true);
    (void)q.step(0.30f, true);  // age=0.60 > 0.50 -> pruned
    const auto aAfter = q.step(0.30f, false);
    const bool expireOk = (aAfter.playClip.empty() && !q.isBusy());

    // 4. Stock line catalog + on-disk asset verification
    bool catalogOk = !readyLines().empty() && !beginLines().empty() && !endLines().empty() &&
                     !introMusicTracks().empty() &&
                     !arenaWelcomeLines("electric").empty() &&
                     !arenaFlavorIntroLines("skull").empty();
    namespace fs = std::filesystem;
    std::error_code ec;
    fs::path stockRoot;
    for (fs::path p = fs::current_path(ec); !p.empty(); p = p.parent_path()) {
        if (fs::is_directory(p / "Robot Arena 2 v1.4 2022 - Stock" / "Sounds" / "announcers", ec)) {
            stockRoot = p / "Robot Arena 2 v1.4 2022 - Stock";
            break;
        }
        if (p == p.parent_path()) break;
    }
    int verifiedFiles = 0;
    if (!stockRoot.empty()) {
        auto checkList = [&](const std::vector<std::string>& list) {
            for (const std::string& rel : list) {
                std::string norm = rel;
                std::replace(norm.begin(), norm.end(), '\\', '/');
                if (!fs::is_regular_file(stockRoot / norm, ec)) {
                    std::printf("    MISSING stock audio: %s\n", rel.c_str());
                    catalogOk = false;
                } else {
                    ++verifiedFiles;
                }
            }
        };
        checkList(readyLines());
        checkList(beginLines());
        checkList(endLines());
        checkList(introMusicTracks());
        for (const char* ar : {"bridge", "clawtop", "combat", "compressor", "electric",
                               "flextop", "half", "hilltop", "lumazone", "octagon",
                               "parkinglot", "skull", "custom_fallback"}) {
            checkList(arenaWelcomeLines(ar));
            checkList(arenaFlavorIntroLines(ar));
        }
        if (!fs::is_regular_file(stockRoot / "Music" / "Main UI" / "Enter the Battlefield.mp3", ec)) {
            catalogOk = false;
        } else {
            ++verifiedFiles;
        }
    }

    const bool ok = dedupeOk && prioOk && gapOk && intOk && expireOk && catalogOk;
    std::printf("  announcer queue: dedupe=%s prio=%s gap=%s int=%s expire=%s catalog=%s(%d files) (%s)\n",
                dedupeOk ? "ok" : "FAIL", prioOk ? "ok" : "FAIL", gapOk ? "ok" : "FAIL",
                intOk ? "ok" : "FAIL", expireOk ? "ok" : "FAIL",
                catalogOk ? "ok" : "FAIL", verifiedFiles, ok ? "ok" : "FAIL");
    return ok;
}

static bool runCameraDirectorTest() {
    using namespace ra2::cam;
    auto isFinitePose = [](const CamPose& cp) {
        return std::isfinite(cp.pos.x) && std::isfinite(cp.pos.y) && std::isfinite(cp.pos.z) &&
               std::isfinite(cp.target.x) && std::isfinite(cp.target.y) && std::isfinite(cp.target.z) &&
               std::isfinite(cp.up.x) && std::isfinite(cp.up.y) && std::isfinite(cp.up.z) &&
               std::isfinite(cp.fovy);
    };

    // 1. Driver Camera: upright behind bot, flipped upside down (roll & pitch), vertical singularity, wall clearance.
    DriverCameraState drv;
    std::vector<BotKinematics> bots(3);
    bots[0].slot = 0; bots[0].loaded = true; bots[0].pos = {0.f, 0.2f, 0.f}; bots[0].nfx = 0.f; bots[0].nfz = -1.f;
    bots[1].slot = 1; bots[1].loaded = true; bots[1].pos = {2.f, 0.2f, 0.f}; bots[1].nfx = 0.f; bots[1].nfz = -1.f;
    bots[2].slot = 2; bots[2].loaded = true; bots[2].pos = {12.f, 0.2f, 0.f}; bots[2].nfx = 0.f; bots[2].nfz = -1.f;

    const CamPose drvUp = drv.update(bots, true, -1, 0.016f, true, 0.0f, nullptr);
    const bool drvUprightOk = isFinitePose(drvUp) && drv.targetSlot == 0 &&
                              drvUp.pos.z > bots[0].pos.z && drvUp.target.z < bots[0].pos.z &&
                              std::fabs(drvUp.up.y - 1.f) < 1e-4f;

    // 180-deg barrel roll onto roof: q = (0, 0, 1, 0) -> nose still horizontal -Z, camera stays behind & upright
    bots[0].qz = 1.f; bots[0].qw = 0.f;
    const CamPose drvRollFlip = drv.update(bots, true, -1, 0.016f, true, 0.0f, nullptr);
    const bool drvRollOk = isFinitePose(drvRollFlip) &&
                           drvRollFlip.pos.z > bots[0].pos.z && drvRollFlip.target.z < bots[0].pos.z &&
                           std::fabs(drvRollFlip.up.y - 1.f) < 1e-4f;

    // 90-deg nose-up vertical pitch singularity: q = (sin 45, 0, 0, cos 45) -> must hold heading cleanly without NaN
    bots[0].qx = 0.7071068f; bots[0].qy = 0.f; bots[0].qz = 0.f; bots[0].qw = 0.7071068f;
    const CamPose drvVert = drv.update(bots, true, -1, 0.016f, true, 0.0f, nullptr);
    const bool drvVertOk = isFinitePose(drvVert) && drvVert.pos.z > bots[0].pos.z;

    // Wall clearance pull-in
    bots[0].qx = 0.f; bots[0].qw = 1.f;
    auto wallAt19 = [](Vec3, Vec3, float) { return 1.9f; };
    const CamPose drvWall = drv.update(bots, true, -1, 0.25f, true, 0.0f, wallAt19);
    const float wallDist = std::hypot(drvWall.pos.x - bots[0].pos.x, drvWall.pos.z - bots[0].pos.z);
    const bool drvWallOk = isFinitePose(drvWall) && wallDist <= 2.5f && drvWall.pos.y >= 0.28f;

    // Mouse orbit around bot (180 deg) + F5 snap back to default position behind bot
    drv.applyOrbitDrag(450.f, 0.f);
    const CamPose drvOrbit = drv.update(bots, true, -1, 0.016f, true, 0.0f, nullptr);
    drv.resetView();
    const CamPose drvReset = drv.update(bots, true, -1, 0.016f, true, 0.0f, nullptr);
    const bool drvOrbitResetOk = isFinitePose(drvOrbit) && isFinitePose(drvReset) &&
                                 drvOrbit.pos.z < bots[0].pos.z &&
                                 drvReset.pos.z > bots[0].pos.z &&
                                 drv.userYawOffsetDeg == 0.f && drv.userPitchOffsetDeg == 0.f &&
                                 drv.userZoomScale == 1.f;

    // 2. Cinematic Director: ignore chip hits & non-destruction elims, focus big hits/crits, wall azimuth avoidance, quiet pair.
    CinematicDirector cin;
    cin.onHit(0.5f, bots[0].pos, 1, 0, 30.f, false, false);
    cin.onElimination(0.6f, bots[0].pos, 0, false);
    const bool cinFilterOk = cin.events.empty();
    cin.onHit(1.0f, bots[1].pos, 0, 1, 110.f, false, false);
    const CamPose cin1 = cin.update(bots, 1.0f, 0.016f, true, 0.0f, -5.0f, {}, nullptr);
    const bool cinInitOk = cinFilterOk && isFinitePose(cin1) && cin.focusPrimary == 1 && cin1.pos.y <= 2.2f;

    // Huge crit after only 1.0s (< 2.1s minHold) must NOT strobe yet
    cin.onHit(2.0f, bots[2].pos, 1, 2, 240.f, true, false);
    const CamPose cinHold = cin.update(bots, 2.0f, 1.0f, true, 0.0f, -5.0f, {}, nullptr);
    const bool cinHoldOk = isFinitePose(cinHold) && cin.focusPrimary == 1;

    // Advance past 2.1s minHold -> must smash-cut to bot 2
    cin.onHit(3.3f, bots[2].pos, 1, 2, 240.f, true, false);
    cin.update(bots, 2.7f, 0.7f, true, 0.0f, -5.0f, {}, nullptr);
    const CamPose cinCut = cin.update(bots, 3.4f, 0.7f, true, 0.0f, -5.0f, {}, nullptr);
    const float cutHoriz = std::hypot(cinCut.pos.x - bots[2].pos.x, cinCut.pos.z - bots[2].pos.z);
    const bool cinCutOk = isFinitePose(cinCut) && cin.focusPrimary == 2 && cutHoriz <= 8.5f && cinCut.pos.y >= 0.28f;

    // Azimuth wall avoidance: block +Z rays, force cut, ensure chosen camera direction avoids blocked +Z sector
    auto blockPlusZ = [](Vec3, Vec3 dir, float maxDist) { return (dir.z > 0.4f) ? 0.5f : maxDist; };
    cin.requestManualCut();
    const CamPose cinWall = cin.update(bots, 2.3f, 0.1f, true, 0.0f, -5.0f, {}, blockPlusZ);
    const bool cinWallOk = isFinitePose(cinWall) && (cinWall.pos.z - bots[cin.focusPrimary].pos.z) <= cin.shotDist * 0.45f;

    // Quiet-period fallback frames closest active pair (bots 0 & 1 are 2m apart vs 12m to bot 2)
    cin.reset();
    bots[0].vel = {1.5f, 0.f, 0.f};
    const CamPose cinQuiet = cin.update(bots, 0.5f, 0.016f, true, 0.0f, -5.0f, {}, nullptr);
    const bool cinQuietOk = isFinitePose(cinQuiet) &&
                            ((cin.focusPrimary == 0 && cin.focusSecondary == 1) ||
                             (cin.focusPrimary == 1 && cin.focusSecondary == 0));

    // 3. Free Camera: pose init round-trip, mouse look + wheel travel, unbounded negative-Y noclip.
    FreeCameraState freeC;
    freeC.initFromPose({10.f, 5.f, 10.f}, {0.f, 2.f, 0.f});
    const CamPose f0 = freeC.pose();
    const Vec3 expDir = normalize3({-10.f, -3.f, -10.f});
    const Vec3 gotDir = normalize3({f0.target.x - f0.pos.x, f0.target.y - f0.pos.y, f0.target.z - f0.pos.z});
    const float dotDir = expDir.x * gotDir.x + expDir.y * gotDir.y + expDir.z * gotDir.z;
    freeC.applyInput(0.f, 0.f, 40.f, true);  // fly forward past target and below floor (unbounded noclip)
    const CamPose fFly = freeC.pose();
    const bool freeOk = isFinitePose(f0) && isFinitePose(fFly) && dotDir > 0.9995f && fFly.pos.y < -10.f;

    // 4. F2 Orbit framing: tight midpoint for small/uneven groups, vertical multi-tier inclusion, bounded large Rumble zoom.
    const auto orbUneven = computeOrbitFrame({{6.f, 0.f, 0.f}, {6.f, 0.f, 1.f}, {6.f, 0.f, -1.f}, {-6.f, 0.f, 0.f}}, 20.f);
    const auto orbTier = computeOrbitFrame({{0.f, 0.f, -4.f}, {0.f, 4.f, 4.f}}, 20.f);
    std::vector<Vec3> rumblePts;
    for (int i = 0; i < 62; ++i) {
        const float gx = -22.f + 44.f * static_cast<float>(i % 8) / 7.f;
        const float gz = -22.f + 44.f * static_cast<float>(i / 8) / 7.f;
        rumblePts.push_back({gx, 0.f, gz});
    }
    rumblePts.push_back({-40.f, 0.f, 0.f});
    rumblePts.push_back({ 40.f, 0.f, 0.f});
    const auto orbRumble = computeOrbitFrame(rumblePts, 24.f);
    const bool orbitOk =
        orbUneven.valid && std::fabs(orbUneven.target.x) < 0.1f && orbUneven.dist < 16.f &&
        orbTier.valid && std::fabs(orbTier.target.y - 2.0f) < 0.1f && orbTier.dist >= 8.f && orbTier.dist <= 16.f &&
        orbRumble.valid && orbRumble.dist >= 16.f && orbRumble.dist <= 28.f;

    const bool ok = drvUprightOk && drvRollOk && drvVertOk && drvWallOk && drvOrbitResetOk &&
                    cinInitOk && cinHoldOk && cinCutOk && cinWallOk && cinQuietOk && freeOk && orbitOk;
    std::printf("  camera director: drv=(%s/%s/%s/%s/%s) cin=(%s/%s/%s/%s/%s) free=%s orbit=%s (%s)\n",
                drvUprightOk ? "ok" : "FAIL", drvRollOk ? "ok" : "FAIL",
                drvVertOk ? "ok" : "FAIL", drvWallOk ? "ok" : "FAIL", drvOrbitResetOk ? "ok" : "FAIL",
                cinInitOk ? "ok" : "FAIL", cinHoldOk ? "ok" : "FAIL",
                cinCutOk ? "ok" : "FAIL", cinWallOk ? "ok" : "FAIL",
                cinQuietOk ? "ok" : "FAIL", freeOk ? "ok" : "FAIL", orbitOk ? "ok" : "FAIL", ok ? "ok" : "FAIL");
    return ok;
}

static bool runServoStiffnessAndHalfAxisTest() {
    // 1. Stiff Hinge Servo: holds 0 rad rigidly under heavy eccentric load (~2943 N*m external torque), moves when commanded, latches new angle
    bool hingeHoldOk = false, hingeMoveLatchOk = false;
    double restAngDbg = 0.0, movedAngDbg = 0.0, latchedAngDbg = 0.0;
    {
        PhysicsWorld w;
        w.setGravity({9.81f, 0.f, 0.f});  // sideways gravity puts continuous torque on eccentric Z-offset turret around vertical Y hinge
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
        const float restAng = w.hingeAngle(h);
        restAngDbg = restAng;
        hingeHoldOk = (std::fabs(restAng) < 0.05f);

        for (int i = 0; i < 84; ++i) {
            w.setHingeServo(h, 3.0f, activeT, holdT, 1.f);
            w.advance(1.f / 240.f);
        }
        const float movedAng = w.hingeAngle(h);
        movedAngDbg = movedAng;
        for (int i = 0; i < 120; ++i) {
            w.setHingeServo(h, 0.f, activeT, holdT, 0.f);
            w.advance(1.f / 240.f);
        }
        const float latchedAng = w.hingeAngle(h);
        latchedAngDbg = latchedAng;
        hingeMoveLatchOk = (std::fabs(movedAng) > 0.5f && std::fabs(latchedAng - movedAng) < 0.05f);
    }

    // 2. Stiff Slider Servo: lifts heavy vertical load against gravity and holds height when released
    bool sliderOk = false;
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
        sliderOk = (liftedPos > 0.2f && std::fabs(heldPos - liftedPos) < 0.03f);
    }

    // 3. Half-axis link rectification (matches Alien Queen Forward/LeftRight dual-half spinner wiring)
    auto evalLinksRectified = [](const std::vector<ra2::BotLink>& links, int comp, const std::vector<float>& sig) {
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
    };

    std::vector<ra2::BotLink> synth = {
        {12, "Spin Clockwise",         0, 0, 0},
        {12, "Spin Clockwise",         0, 0, 1},
        {13, "Spin Clockwise",         0, 0, 0},
        {13, "Spin Counter-clockwise", 0, 0, 1},
    };
    std::vector<float> sigPos(65, 0.f), sigNeg(65, 0.f), sigZero(65, 0.f);
    sigPos[0] = 1.f; sigNeg[0] = -1.f;
    bool halfSynthOk = std::fabs(evalLinksRectified(synth, 12, sigPos) - 1.f) < 1e-4f &&
                       std::fabs(evalLinksRectified(synth, 12, sigNeg) - 1.f) < 1e-4f &&
                       std::fabs(evalLinksRectified(synth, 12, sigZero)) < 1e-4f &&
                       std::fabs(evalLinksRectified(synth, 13, sigPos) - 1.f) < 1e-4f &&
                       std::fabs(evalLinksRectified(synth, 13, sigNeg) + 1.f) < 1e-4f;

    bool alienQueenOk = true;
    const std::filesystem::path aqPath = "V:/Github/ra2_decomp/Robot Arena 2 v1.4 - Starcore/AI/Team1/Bot2.bot";
    if (std::filesystem::exists(aqPath)) {
        try {
            const ra2::Bot aq = ra2::loadBotFile(aqPath.string());
            auto sigForCtrl = [&](const char* name, float val) {
                std::vector<float> s(65, 0.f);
                for (const auto& c : aq.controls) {
                    if (c.name == name) {
                        const int idx = (c.kind[0] << 4) | (c.kind[1] & 0xF);
                        if (idx >= static_cast<int>(s.size())) s.resize(idx + 1, 0.f);
                        s[idx] = val;
                    }
                }
                return s;
            };
            const float fFwd12  = evalLinksRectified(aq.links, 12, sigForCtrl("Forward", 1.f));
            const float fBack12 = evalLinksRectified(aq.links, 12, sigForCtrl("Forward", -1.f));
            const float tPos13  = evalLinksRectified(aq.links, 13, sigForCtrl("LeftRight", 1.f));
            const float tNeg13  = evalLinksRectified(aq.links, 13, sigForCtrl("LeftRight", -1.f));
            const float sp12    = evalLinksRectified(aq.links, 12, sigForCtrl("Spin", 1.f));
            const float sp13    = evalLinksRectified(aq.links, 13, sigForCtrl("Spin", 1.f));
            alienQueenOk = (std::fabs(fFwd12) > 0.9f && std::fabs(fBack12) > 0.9f &&
                            std::fabs(tPos13) > 0.9f && std::fabs(tNeg13) > 0.9f &&
                            std::fabs(sp12) > 0.9f && std::fabs(sp13) > 0.9f);
        } catch (...) {
            alienQueenOk = false;
        }
    }

    const bool ok = hingeHoldOk && hingeMoveLatchOk && sliderOk && halfSynthOk && alienQueenOk;
    std::printf("  servo stiffness & half-axis: hinge=(%s/%s r=%.3f->m=%.3f->l=%.3f) slider=%s half=%s alienQueen=%s (%s)\n",
                hingeHoldOk ? "ok" : "FAIL", hingeMoveLatchOk ? "ok" : "FAIL",
                restAngDbg, movedAngDbg, latchedAngDbg,
                sliderOk ? "ok" : "FAIL", halfSynthOk ? "ok" : "FAIL",
                alienQueenOk ? "ok" : "FAIL", ok ? "ok" : "FAIL");
    return ok;
}

static bool runFlexTopAndCustomArenaTest() {
    auto ieq = [](const std::string& a, const std::string& b) {
        if (a.size() != b.size()) return false;
        for (size_t i = 0; i < a.size(); ++i)
            if (std::tolower(static_cast<unsigned char>(a[i])) != std::tolower(static_cast<unsigned char>(b[i]))) return false;
        return true;
    };
    auto rotateY = [](Quat4 q) -> V3 {
        // q * (0,1,0) * q^-1
        return {
            2.f * (q.x * q.y - q.w * q.z),
            1.f - 2.f * (q.x * q.x + q.z * q.z),
            2.f * (q.y * q.z + q.w * q.x)
        };
    };

    const std::filesystem::path flexPath = "V:/Github/ra2_decomp/Robot Arena 2 Decompiled/Arenas/flextop/flextop.gmf";
    bool parseOk = true;
    bool massOk = true;
    bool flatOk = true;
    bool tiltOk = true;
    bool holeOk = true;
    bool restoreOk = true;
    float tiltX = 0.f, holeY = 0.f, restUpY = 0.f;

    if (std::filesystem::exists(flexPath)) {
        ra2::GmfModel fm = ra2::loadGmfFile(flexPath.string());
        const ra2::GmfBodyTm* floorBody = nullptr;
        const ra2::GmfBodyTm* planeBody = nullptr;
        for (const auto& b : fm.allBodies) {
            if (ieq(b.name, "floor_collision")) floorBody = &b;
            if (ieq(b.name, "Plane01")) planeBody = &b;
        }
        const ra2::GmfObject* floorObj = nullptr;
        for (const auto& o : fm.objects) {
            if ((o.type == 2 || o.type == 24) && ieq(o.name, "floor_collision")) { floorObj = &o; break; }
        }
        parseOk = floorBody && floorBody->mass > 300.f && !floorBody->noCollision &&
                  ieq(floorBody->dispproxy, "floor_display") &&
                  planeBody && planeBody->isInfinitePlane &&
                  fm.pointConstraints.size() == 1 &&
                  ieq(fm.pointConstraints[0].b1, "anchor03") &&
                  ieq(fm.pointConstraints[0].b2, "floor_collision") &&
                  fm.dashpots.size() == 2 && fm.dashpots[0].type == 49 &&
                  std::fabs(fm.dashpots[0].strength - 1000.f) < 1.f &&
                  floorObj != nullptr;

        if (parseOk) {
            PhysicsWorld w;
            const V3 org0{floorBody->tm.m[3][0], floorBody->tm.m[3][1], -floorBody->tm.m[3][2]};
            auto hulls = buildDynamicArenaHulls(*floorObj, floorBody->tm, org0, 0.4f);
            const BodyId bid = w.addDynamicArenaBody(hulls, org0, floorBody->mass, 0.4f, 0.3f);
            const ra2::Vec3 lp = fm.pointConstraints[0].pivot2;
            const ra2::Vec3 wpRa2{
                lp.x * floorBody->tm.m[0][0] + lp.y * floorBody->tm.m[1][0] + lp.z * floorBody->tm.m[2][0] + floorBody->tm.m[3][0],
                lp.x * floorBody->tm.m[0][1] + lp.y * floorBody->tm.m[1][1] + lp.z * floorBody->tm.m[2][1] + floorBody->tm.m[3][1],
                lp.x * floorBody->tm.m[0][2] + lp.y * floorBody->tm.m[1][2] + lp.z * floorBody->tm.m[2][2] + floorBody->tm.m[3][2],
            };
            const PhysicsWorld::ConstraintId pcId = w.addPointConstraint(kInvalidBody, bid, {wpRa2.x, wpRa2.y, -wpRa2.z});
            const float strengthSum = fm.dashpots[0].strength + fm.dashpots[1].strength;
            w.addAngularDashpot(bid, strengthSum * 18.0f, 0.45f, strengthSum * 36.0f, 0.66f);

            float realMass = 0.f;
            V3 comLoc{};
            w.massInfo(bid, realMass, comLoc);
            massOk = (bid != kInvalidBody && pcId >= 0 && hulls.size() >= 18 &&
                      std::fabs(realMass - floorBody->mass) < 5.f);

            // 1. Level equilibrium when empty (1.0 s)
            for (int k = 0; k < 240; ++k) w.advance(1.f / 240.f);
            const V3 u0 = rotateY(w.orientation(bid));
            const V3 o0 = w.origin(bid);
            flatOk = (u0.y > 0.998f && std::fabs(o0.y - org0.y) < 0.03f);

            // 2. Off-center 150 kg box tilts FlexTop visibly toward +X without flipping
            const BodyId weight = w.addDynamicBox({0.6f, 0.3f, 0.6f}, {7.5f, 2.0f, 0.f}, 150.f);
            for (int k = 0; k < 480; ++k) w.advance(1.f / 240.f);
            const V3 u1 = rotateY(w.orientation(bid));
            const V3 o1 = w.origin(bid);
            tiltX = u1.x;
            tiltOk = (u1.x > 0.08f && u1.x < 0.65f && u1.y > 0.70f && std::hypot(o1.x - org0.x, o1.z - org0.z) < 0.3f);

            // 3. Center pit hole remains open: box dropped at (0, 2.5, 0) falls cleanly below y = 0
            const BodyId probe = w.addDynamicBox({0.3f, 0.3f, 0.3f}, {0.f, 2.5f, 0.f}, 20.f);
            for (int k = 0; k < 360; ++k) w.advance(1.f / 240.f);
            holeY = w.position(probe).y;
            holeOk = (holeY < 0.0f);

            // 4. Removing load returns platform toward level via restoring angular dashpot
            w.removeBody(weight);
            w.removeBody(probe);
            for (int k = 0; k < 720; ++k) w.advance(1.f / 240.f);
            const V3 u2 = rotateY(w.orientation(bid));
            restUpY = u2.y;
            restoreOk = (u2.y > 0.98f);
        }
    }

    // 5. Custom / DSL arena parsing & collider coverage check
    bool customOk = true;
    const char* customArenas[] = {
        "V:/Github/ra2_decomp/DSL 2.1/Arenas/lowlag/lowlag.gmf",
        "V:/Github/ra2_decomp/DSL 2.1/Arenas/BATTLEBOX_2_0/arena.gmf",
        "V:/Github/ra2_decomp/DSL 2.1/Arenas/infinity/infinity.gmf",
        "V:/Github/ra2_decomp/DSL 2.1/Arenas/batman/batman_arena.gmf",
        "V:/Github/ra2_decomp/DSL 2.1/Arenas/robotwarsseries2/robotwarsseries2.gmf",
        "V:/Github/ra2_decomp/Robot Arena 2 v1.4 - Starcore/Arenas/lt_testarena/test.gmf",
    };
    int customChecked = 0;
    for (const char* ap : customArenas) {
        if (!std::filesystem::exists(ap)) continue;
        ++customChecked;
        const ra2::GmfModel m = ra2::loadGmfFile(ap);
        bool hasCol = false;
        for (const auto& b : m.allBodies) {
            if (b.noCollision) continue;
            if (b.isInfinitePlane || !b.geoproxy.empty()) { hasCol = true; break; }
            for (const auto& o : m.objects) {
                if ((o.type == 2 || o.type == 24) && !o.mesh.faces.empty() && ieq(o.name, b.name)) {
                    hasCol = true;
                    break;
                }
            }
            if (hasCol) break;
        }
        if (!hasCol) {
            for (const auto& o : m.objects) {
                if ((o.type == 2 || o.type == 24) && !o.mesh.faces.empty()) { hasCol = true; break; }
            }
        }
        if (!hasCol) {
            std::printf("    custom arena '%s' yielded no colliders!\n", ap);
            customOk = false;
        }
    }

    // 6. Arena catalog regression check: capitalized Startpoint ("Type = Startpoint") + skipping backup .gmf files
    bool catalogOk = true;
    const std::string dslRoot = "V:/Github/ra2_decomp/DSL 2.1";
    if (std::filesystem::exists(dslRoot + "/Arenas/DSLCaveArena/DSLCaveArena.gmf")) {
        const auto dslArenas = ra2::scanArenaEntries("", dslRoot);
        bool hasCaveNew = false, hasCaveOld = false;
        for (const auto& ae : dslArenas) {
            const std::string r = [&]() {
                std::string s = ae.rel;
                for (char& c : s) c = static_cast<char>(std::tolower(static_cast<unsigned char>(c)));
                return s;
            }();
            if (r == "dslcavearena/dslcavearena.gmf" && ae.stockSpawns == 4 && ae.name == "DSL Cave Arena")
                hasCaveNew = true;
            if (r == "dslcavearena/dslcavearenaold.gmf") hasCaveOld = true;
        }
        catalogOk = hasCaveNew && !hasCaveOld;
    }

    const bool ok = parseOk && massOk && flatOk && tiltOk && holeOk && restoreOk && customOk && catalogOk;
    std::printf("  flextop & custom arenas: parse=%s mass=%s flat=%s tilt=%s(%.3f) hole=%s(%.2fm) restore=%s(%.4f) custom=%s(%d) (%s)\n",
                parseOk ? "ok" : "FAIL", massOk ? "ok" : "FAIL", flatOk ? "ok" : "FAIL",
                tiltOk ? "ok" : "FAIL", tiltX, holeOk ? "ok" : "FAIL", holeY,
                restoreOk ? "ok" : "FAIL", restUpY, customOk ? "ok" : "FAIL", customChecked,
                ok ? "ok" : "FAIL");
    return ok;
}

static bool runArenaHingeParsingTest() {
    const std::string stockRoot = "V:/Github/ra2_decomp/Robot Arena 2 Decompiled/Arenas/";
    auto findHinge = [](const ra2::GmfModel& m, const std::string& name) -> const ra2::GmfHinge* {
        for (const auto& h : m.hinges) {
            if (h.name == name) return &h;
        }
        return nullptr;
    };
    auto approx = [](float v, float target, float tol = 0.01f) {
        return std::fabs(v - target) < tol;
    };

    bool halfOk = false;
    {
        const auto m = ra2::loadGmfFile(stockRoot + "half/half.gmf");
        const auto* h = findHinge(m, "Hinge01");
        halfOk = (m.hinges.size() == 1 && h != nullptr &&
                  h->b1 == "Collision Box" && h->b2 == "Hammer" &&
                  h->isLimited && approx(h->loLimit(), 0.0f) && approx(h->hiLimit(), 1.632f));
    }

    bool compOk = false;
    {
        const auto m = ra2::loadGmfFile(stockRoot + "compressor/compressor.gmf");
        compOk = (m.hinges.size() == 4);
        for (const char* nm : {"Hinge01", "Hinge02", "Hinge03", "Hinge04"}) {
            const auto* h = findHinge(m, nm);
            if (!h || !h->isLimited || !approx(h->loLimit(), 0.0f) || !approx(h->hiLimit(), 0.271f)) {
                compOk = false;
            }
        }
    }

    bool octOk = false;
    {
        const auto m = ra2::loadGmfFile(stockRoot + "octagon/octagon.gmf");
        const auto* h1 = findHinge(m, "Hinge01");
        const auto* h2 = findHinge(m, "Hinge02");
        const auto* hm1 = findHinge(m, "hammerhinge1");
        const auto* hm2 = findHinge(m, "hammerhinge2");
        octOk = (m.hinges.size() == 4 && h1 && h2 && hm1 && hm2 &&
                 h1->isLimited && approx(h1->loLimit(), 0.017f) && approx(h1->hiLimit(), 1.222f) &&
                 h2->isLimited && approx(h2->loLimit(), 0.017f) && approx(h2->hiLimit(), 1.222f) &&
                 hm1->isLimited && approx(hm1->loLimit(), 0.0f) && approx(hm1->hiLimit(), 1.920f) &&
                 hm2->isLimited && approx(hm2->loLimit(), 0.0f) && approx(hm2->hiLimit(), 1.920f));
    }

    bool clawOk = false;
    {
        const auto m = ra2::loadGmfFile(stockRoot + "tabletop/clawtop.gmf");
        const auto* h1 = findHinge(m, "Hinge01");
        const auto* h2 = findHinge(m, "Hinge02");
        clawOk = (m.hinges.size() == 2 && h1 && h2 && !h1->isLimited && !h2->isLimited);
    }

    bool parkOk = false;
    {
        const auto m = ra2::loadGmfFile(stockRoot + "parkinglot/parkinglot.gmf");
        const auto* h1 = findHinge(m, "Hinge01");
        const auto* h2 = findHinge(m, "Hinge02");
        parkOk = (m.hinges.size() == 2 && h1 && h2 &&
                  h1->isLimited && approx(h1->loLimit(), -1.571f) && approx(h1->hiLimit(), 1.571f) &&
                  h2->isLimited && approx(h2->loLimit(), -1.571f) && approx(h2->hiLimit(), 1.571f));
    }

    bool bbOk = true;
    bool bbChecked = false;
    const std::string bbPath = "V:/Github/ra2_decomp/DSL 2.1/Arenas/BATTLEBOX_2_0/arena.gmf";
    if (std::filesystem::exists(bbPath)) {
        bbChecked = true;
        const auto m = ra2::loadGmfFile(bbPath);
        const auto* sh = findHinge(m, "saw_hinge");
        const auto* ss = findHinge(m, "saws_spin");
        const auto* sp = findHinge(m, "spinner");
        const auto* hm1 = findHinge(m, "hammerhinge1");
        bbOk = (m.hinges.size() == 20 && sh && ss && sp && hm1 &&
                !sh->b2.empty() && sh->b2 == ss->b1 &&
                sh->isLimited && sh->minLimit > sh->maxLimit &&
                approx(sh->loLimit(), 0.0f) && approx(sh->hiLimit(), 0.70f) &&
                !ss->isLimited);
    }

    const bool ok = halfOk && compOk && octOk && clawOk && parkOk && bbOk;
    std::printf("  arena hinge parsing: half=%s comp=%s oct=%s claw=%s park=%s bb=%s(%s) (%s)\n",
                halfOk ? "ok" : "FAIL", compOk ? "ok" : "FAIL", octOk ? "ok" : "FAIL",
                clawOk ? "ok" : "FAIL", parkOk ? "ok" : "FAIL",
                bbChecked ? (bbOk ? "ok" : "FAIL") : "skip", bbChecked ? "20" : "0",
                ok ? "ok" : "FAIL");
    return ok;
}

static bool runArenaHazardPhysicsPrimitivesTest() {
    auto mkBoxHull = [](float x0, float x1, float y0, float y1, float z0, float z1, float m, int compIdx = -1) {
        PhysicsWorld::HullPart h;
        h.mass = m;
        h.friction = 0.4f;
        h.compIndex = compIdx;
        h.xyz = {x0, y0, z0, x1, y0, z0, x1, y1, z0, x0, y1, z0,
                 x0, y0, z1, x1, y0, z1, x1, y1, z1, x0, y1, z1};
        return h;
    };

    // 1. Hollow dynamic shell (synthetic 12-sided rolling drum + optional Hamster Ball GMF)
    bool hollowOk = false;
    bool hamsterChecked = false;
    float dbgDrumDx = 0.f, dbgDrumRot = 0.f, dbgBotDist = 0.f;
    float dbgBallBpY = 0.f, dbgBallHpY = 0.f, dbgBallD = 0.f, dbgBallR = 0.f;
    int dbgBallHulls = 0;
    {
        PhysicsWorld w;
        w.addStaticBox({80.f, 0.5f, 80.f}, {0.f, -3.6f, 0.f});
        ra2::GmfObject drumObj;
        drumObj.type = 2;
        drumObj.name = "hollow_drum";
        const float R = 3.0f;
        const int kSides = 12;
        constexpr float kPi = 3.14159265359f;
        // 0..11: back ring (z=-R), 12..23: front ring (z=+R), 24: back center, 25: front center
        for (int i = 0; i < kSides; ++i) {
            const float a = (2.f * kPi * i) / kSides;
            drumObj.mesh.verts.push_back({R * std::cos(a), R * std::sin(a), -R});
        }
        for (int i = 0; i < kSides; ++i) {
            const float a = (2.f * kPi * i) / kSides;
            drumObj.mesh.verts.push_back({R * std::cos(a), R * std::sin(a),  R});
        }
        drumObj.mesh.verts.push_back({0.f, 0.f, -R});
        drumObj.mesh.verts.push_back({0.f, 0.f,  R});
        for (int i = 0; i < kSides; ++i) {
            const int j = (i + 1) % kSides;
            drumObj.mesh.faces.push_back({i, j, kSides + j, 0});
            drumObj.mesh.faces.push_back({i, kSides + j, kSides + i, 0});
            drumObj.mesh.faces.push_back({24, j, i, 0});
            drumObj.mesh.faces.push_back({25, kSides + i, kSides + j, 0});
        }
        const ra2::Mat4 idTm;
        const auto shellHulls = buildDynamicArenaHulls(drumObj, idTm, {0.f, 0.f, 0.f}, 0.8f, true);
        const BodyId shell = w.addDynamicArenaBody(shellHulls, {0.f, 0.f, 0.f}, 400.f, 0.8f, 0.1f);
        const BodyId insideBot = w.addDynamicCompound({mkBoxHull(-0.4f, 0.4f, -0.3f, 0.3f, -0.4f, 0.4f, 50.f, 0)},
                                                      {0.f, 0.f, 0.f}, 100.f, 0, 0, 50.f);
        for (int i = 0; i < 120; ++i) w.advance(PhysicsWorld::kStep);
        const V3 shell0 = w.position(shell);
        const V3 bot0 = w.position(insideBot);
        for (int i = 0; i < 240; ++i) {
            if (i % 6 == 0) {
                w.applyBodyWorldForce(shell, {12000.f, 0.f, 0.f});
                w.applyBodyWorldForce(insideBot, {2500.f, 0.f, 0.f});
            }
            w.advance(PhysicsWorld::kStep);
        }
        const V3 shell1 = w.position(shell);
        const V3 bot1 = w.position(insideBot);
        const Quat4 q1 = w.orientation(shell);
        const float rotAng = 2.f * std::acos(std::clamp(std::fabs(q1.w), 0.f, 1.f));
        const float relDist = std::hypot(bot1.x - shell1.x, bot1.z - shell1.z);
        dbgDrumDx = shell1.x - shell0.x;
        dbgDrumRot = rotAng;
        dbgBotDist = relDist;
        const bool insideOk = shellHulls.size() >= 12 && bot0.y < -0.5f && relDist < R - 0.1f;
        const bool rollOk = dbgDrumDx > 0.2f && rotAng > 0.15f;
        hollowOk = insideOk && rollOk;

        const std::string hamPath = "V:/Github/ra2_decomp/DSL 2.1/Arenas/Hamster/test2.gmf";
        if (std::filesystem::exists(hamPath)) {
            hamsterChecked = true;
            const auto gm = ra2::loadGmfFile(hamPath);
            const ra2::GmfObject* ballObj = nullptr;
            const ra2::GmfBodyTm* ballBody = nullptr;
            for (const auto& bt : gm.allBodies) {
                if (bt.name == "ball") { ballBody = &bt; break; }
            }
            for (const auto& o : gm.objects) {
                if (o.name == "ball") { ballObj = &o; break; }
            }
            bool gmOk = false;
            if (ballObj && ballBody && !ballObj->mesh.verts.empty()) {
                float minX = 1e9f, maxX = -1e9f, minY = 1e9f, maxY = -1e9f, minZ = 1e9f, maxZ = -1e9f;
                for (const auto& v : ballObj->mesh.verts) {
                    const float wx = v.x * ballBody->tm.m[0][0] + v.y * ballBody->tm.m[1][0] + v.z * ballBody->tm.m[2][0] + ballBody->tm.m[3][0];
                    const float wy = v.x * ballBody->tm.m[0][1] + v.y * ballBody->tm.m[1][1] + v.z * ballBody->tm.m[2][1] + ballBody->tm.m[3][1];
                    const float wz = -(v.x * ballBody->tm.m[0][2] + v.y * ballBody->tm.m[1][2] + v.z * ballBody->tm.m[2][2] + ballBody->tm.m[3][2]);
                    minX = std::min(minX, wx); maxX = std::max(maxX, wx);
                    minY = std::min(minY, wy); maxY = std::max(maxY, wy);
                    minZ = std::min(minZ, wz); maxZ = std::max(maxZ, wz);
                }
                const float cx = 0.5f * (minX + maxX);
                const float cy = 0.5f * (minY + maxY);
                const float cz = 0.5f * (minZ + maxZ);
                dbgBallR = 0.5f * std::max({maxX - minX, maxY - minY, maxZ - minZ});

                PhysicsWorld hw;
                hw.addStaticBox({150.f, 0.5f, 150.f}, {cx, minY - 0.52f, cz});
                const V3 orig{ballBody->tm.m[3][0], ballBody->tm.m[3][1], -ballBody->tm.m[3][2]};
                const auto hHulls = buildDynamicArenaHulls(*ballObj, ballBody->tm, orig, 0.5f, true);
                dbgBallHulls = static_cast<int>(hHulls.size());
                const BodyId hb = hw.addDynamicArenaBody(hHulls, orig, ballBody->mass, 0.5f, 0.1f);
                const BodyId hBot = hw.addDynamicCompound({mkBoxHull(-0.4f, 0.4f, -0.25f, 0.25f, -0.4f, 0.4f, 40.f, 0)},
                                                          {cx, cy, cz}, 100.f, 0, 0, 40.f);
                for (int i = 0; i < 240; ++i) hw.advance(PhysicsWorld::kStep);
                const V3 bp = hw.position(hBot);
                const V3 hp = hw.position(hb);
                dbgBallBpY = bp.y;
                dbgBallHpY = hp.y;
                dbgBallD = std::sqrt((bp.x - hp.x) * (bp.x - hp.x) +
                                     (bp.y - hp.y) * (bp.y - hp.y) +
                                     (bp.z - hp.z) * (bp.z - hp.z));
                gmOk = hb != kInvalidBody && dbgBallHulls >= 8 && bp.y < cy && dbgBallD < dbgBallR;
            }
            hollowOk = hollowOk && gmOk;
        }
    }

    // 2. noCollision dynamic body + 3. disableBodyPairCollision
    bool noColOk = false, pairOk = false;
    float dbgDaY = 0.f, dbgDbY = 0.f;
    {
        PhysicsWorld w;
        w.addStaticBox({20.f, 0.5f, 20.f}, {0.f, -0.5f, 0.f});
        w.addStaticBox({1.f, 1.f, 1.f}, {0.f, 1.f, 0.f});  // overlapping static box
        PhysicsWorld::ArenaBodyOptions ncOpts;
        ncOpts.noCollision = true;
        const BodyId ncBody = w.addDynamicArenaBody({mkBoxHull(-1.f, 1.f, -0.5f, 0.5f, -1.f, 1.f, 20.f)},
                                                    {0.f, 1.f, 0.f}, 20.f, ncOpts);
        const auto ncHinge = w.addArenaHinge(kInvalidBody, ncBody, {0.f, 1.f, 0.f}, {0.f, 1.f, 0.f}, false);
        w.setArenaHingePower(ncHinge, 4.f, 100.f);
        w.setArenaHingeDirection(ncHinge, 100);
        const BodyId overlapDyn = w.addDynamicBox({0.4f, 0.4f, 0.4f}, {0.f, 1.f, 0.f}, 10.f);
        for (int i = 0; i < 120; ++i) w.advance(PhysicsWorld::kStep);
        const auto ncImpacts = w.drainImpacts();
        bool zeroNcImpacts = true;
        for (const auto& ev : ncImpacts) {
            if (ev.bodyA == ncBody || ev.bodyB == ncBody) zeroNcImpacts = false;
        }
        (void)overlapDyn;
        noColOk = zeroNcImpacts && std::fabs(w.hingeAngle(ncHinge)) > 0.5f;

        // Disabled pair collision
        const BodyId da = w.addDynamicArenaBody({mkBoxHull(-0.5f, 0.5f, -0.5f, 0.5f, -0.5f, 0.5f, 20.f)},
                                                {6.f, 3.0f, 0.f}, 20.f, 0.4f, 0.05f);
        const BodyId db = w.addDynamicArenaBody({mkBoxHull(-0.5f, 0.5f, -0.5f, 0.5f, -0.5f, 0.5f, 20.f)},
                                                {6.f, 1.5f, 0.f}, 20.f, 0.4f, 0.05f);
        w.disableBodyPairCollision(da, db);
        for (int i = 0; i < 480; ++i) w.advance(PhysicsWorld::kStep);
        const auto pairImpacts = w.drainImpacts();
        bool mutualImpact = false;
        for (const auto& ev : pairImpacts) {
            if ((ev.bodyA == da && ev.bodyB == db) || (ev.bodyA == db && ev.bodyB == da)) mutualImpact = true;
        }
        dbgDaY = w.position(da).y;
        dbgDbY = w.position(db).y;
        pairOk = !mutualImpact && std::fabs(dbgDaY - 0.5f) < 0.05f && std::fabs(dbgDbY - 0.5f) < 0.05f;
    }

    // 4. setBodyActive & setBodyPinned
    bool actPinOk = false;
    {
        PhysicsWorld w;
        w.addStaticBox({20.f, 0.5f, 20.f}, {0.f, -0.5f, 0.f});
        PhysicsWorld::ArenaBodyOptions sOpts;
        sOpts.startInactive = true;
        const BodyId bid = w.addDynamicArenaBody({mkBoxHull(-0.5f, 0.5f, -0.5f, 0.5f, -0.5f, 0.5f, 20.f)},
                                                 {0.f, 5.f, 0.f}, 20.f, sOpts);
        for (int i = 0; i < 120; ++i) w.advance(PhysicsWorld::kStep);
        const float ySleep = w.position(bid).y;
        const bool wasInactive = !w.isBodyActive(bid);
        w.setBodyActive(bid, true);
        for (int i = 0; i < 96; ++i) w.advance(PhysicsWorld::kStep);
        const float yAwake = w.position(bid).y;
        w.setBodyPinned(bid, true);
        for (int i = 0; i < 120; ++i) w.advance(PhysicsWorld::kStep);
        const float yPinned = w.position(bid).y;
        w.setBodyPinned(bid, false);
        for (int i = 0; i < 96; ++i) w.advance(PhysicsWorld::kStep);
        const float yUnpinned = w.position(bid).y;
        actPinOk = wasInactive && std::fabs(ySleep - 5.f) < 1e-3f && yAwake < 4.5f &&
                   std::fabs(yPinned - yAwake) < 1e-3f && yUnpinned < yPinned - 0.5f;
    }

    // 5. Arena Hinge + Chained Dynamic-to-Dynamic Hinge + Torque
    bool hingeOk = false;
    float dbgLockedAng = 0.f, dbgSwungAng = 0.f, dbgSawVel = 0.f, dbgTdAng = 0.f;
    {
        PhysicsWorld w;
        w.setGravity({0.f, 0.f, 0.f});
        const BodyId arm = w.addDynamicArenaBody({mkBoxHull(0.f, 2.f, -0.1f, 0.1f, -0.2f, 0.2f, 50.f)},
                                                 {0.f, 2.f, 0.f}, 50.f);
        const BodyId saw = w.addDynamicArenaBody({mkBoxHull(-0.4f, 0.4f, -0.05f, 0.05f, -0.4f, 0.4f, 15.f)},
                                                 {2.f, 2.f, 0.f}, 15.f);
        const auto hArm = w.addArenaHinge(kInvalidBody, arm, {0.f, 2.f, 0.f}, {0.f, 0.f, 1.f}, true, 0.70f, 0.f);
        const auto hSaw = w.addArenaHinge(arm, saw, {2.f, 2.f, 0.f}, {1.f, 0.f, 0.f}, false);
        w.setArenaHingeAutoLocks(hArm, false, true);
        w.setArenaHingeLock(hArm, true);
        w.setArenaHingePower(hArm, 10.f, 100.f);
        w.setArenaHingeDirection(hArm, 100);
        w.setArenaHingePower(hSaw, 20.f, 100.f);
        w.setArenaHingeDirection(hSaw, -100);
        for (int i = 0; i < 72; ++i) w.advance(PhysicsWorld::kStep);
        dbgLockedAng = w.hingeAngle(hArm);
        w.setArenaHingeLock(hArm, false);
        for (int i = 0; i < 120; ++i) w.advance(PhysicsWorld::kStep);
        dbgSwungAng = w.hingeAngle(hArm);
        dbgSawVel = std::fabs(w.angularVelocity(saw).x);

        const BodyId td = w.addDynamicArenaBody({mkBoxHull(-1.f, 1.f, -0.1f, 0.1f, -1.f, 1.f, 100.f)},
                                                {10.f, 2.f, 0.f}, 100.f);
        const auto hTd = w.addArenaHinge(kInvalidBody, td, {10.f, 2.f, 0.f}, {0.f, 0.f, 1.f}, true, -1.57f, 1.57f);
        w.applyArenaHingeTorque(hTd, 300.f);
        for (int i = 0; i < 240; ++i) w.advance(PhysicsWorld::kStep);
        dbgTdAng = w.hingeAngle(hTd);

        // Striking hazard power check: HellRaiser flipper launches a 250 kg bot; heavy Hammer exceeds 10 rad/s.
        bool powerOk = false;
        {
            PhysicsWorld wp;
            wp.setGravity({0.f, -9.81f, 0.f});
            const BodyId flip = wp.addDynamicArenaBody({mkBoxHull(0.f, 2.0f, -0.1f, 0.1f, -0.6f, 0.6f, 50.f)},
                                                       {0.f, 0.f, 0.f}, 50.f);
            const auto hFlip = wp.addArenaHinge(kInvalidBody, flip, {0.f, 0.f, 0.f}, {0.f, 0.f, 1.f}, true, 0.f, 0.9f);
            const BodyId bot = wp.addDynamicBox({0.4f, 0.3f, 0.4f}, {1.2f, 0.42f, 0.f}, 250.f);
            const float startBotY = wp.position(bot).y;
            wp.setArenaHingePower(hFlip, 80.f, 1500.f);
            wp.setArenaHingeDirection(hFlip, -100);
            float maxBotY = startBotY;
            for (int i = 0; i < 84; ++i) {
                wp.advance(PhysicsWorld::kStep);
                maxBotY = std::max(maxBotY, wp.position(bot).y);
            }

            const BodyId ham = wp.addDynamicArenaBody({mkBoxHull(0.f, 3.0f, -0.25f, 0.25f, -0.35f, 0.35f, 250.f)},
                                                      {12.f, 0.f, 0.f}, 250.f);
            const auto hHam = wp.addArenaHinge(kInvalidBody, ham, {12.f, 0.f, 0.f}, {0.f, 0.f, 1.f}, true, 0.f, 2.2f);
            wp.setArenaHingePower(hHam, 95.f, 1200.f);
            wp.setArenaHingeDirection(hHam, -100);
            float peakHamVel = 0.f;
            for (int i = 0; i < 60; ++i) {
                wp.advance(PhysicsWorld::kStep);
                peakHamVel = std::max(peakHamVel, std::fabs(wp.angularVelocity(ham).z));
            }
            powerOk = (maxBotY > startBotY + 0.8f) && (peakHamVel > 10.0f);
        }

        hingeOk = std::fabs(dbgLockedAng) < 0.05f && std::fabs(dbgSwungAng - 0.70f) < 0.06f &&
                  dbgSawVel > 5.0f && std::fabs(dbgTdAng) > 0.1f && powerOk;
    }

    // 6. Arena Prismatic (Spikes, Saws, Lava Island 400t Faller, Unlimited + initialOffset)
    bool prismOk = false;
    float dbgMaxSp = 0.f, dbgRestSp = 0.f, dbgSawUp = 0.f, dbgSawDn = 0.f;
    float dbgStepHold = 0.f, dbgStepDrop = 0.f, dbgYShifted = 0.f, dbgYFell = 0.f;
    {
        PhysicsWorld w;
        const BodyId sp = w.addDynamicArenaBody({mkBoxHull(-0.5f, 0.5f, 0.f, 0.3f, -0.5f, 0.5f, 40.f)},
                                                {0.f, 0.f, 0.f}, 40.f);
        const auto cSp = w.addArenaPrismatic(kInvalidBody, sp, {0.f, 1.f, 0.f}, 0.f, 0.5f, 0.f);
        w.applyArenaPrismaticForce(cSp, 40000.f);
        for (int i = 0; i < 72; ++i) { w.advance(PhysicsWorld::kStep); dbgMaxSp = std::max(dbgMaxSp, w.sliderPosition(cSp)); }
        for (int i = 0; i < 192; ++i) w.advance(PhysicsWorld::kStep);
        dbgRestSp = w.sliderPosition(cSp);

        const BodyId saw = w.addDynamicArenaBody({mkBoxHull(-0.5f, 0.5f, -0.2f, 0.f, -0.5f, 0.5f, 100.f)},
                                                 {5.f, 0.f, 0.f}, 100.f);
        const auto cSaw = w.addArenaPrismatic(kInvalidBody, saw, {0.f, 1.f, 0.f}, 0.f, 0.36f, 0.f);
        w.setArenaPrismaticPower(cSaw, 2.0f, -2000.f);
        w.setArenaPrismaticDirection(cSaw, 1);
        for (int i = 0; i < 120; ++i) w.advance(PhysicsWorld::kStep);
        dbgSawUp = w.sliderPosition(cSaw);
        w.setArenaPrismaticDirection(cSaw, -1);
        for (int i = 0; i < 120; ++i) w.advance(PhysicsWorld::kStep);
        dbgSawDn = w.sliderPosition(cSaw);

        const BodyId step = w.addDynamicArenaBody({mkBoxHull(-1.f, 1.f, -0.2f, 0.f, -1.f, 1.f, 400000.f)},
                                                  {10.f, 10.f, 0.f}, 400000.f);
        const auto cStep = w.addArenaPrismatic(kInvalidBody, step, {0.f, 1.f, 0.f}, 1.f, -30.f, 0.f);
        w.setArenaPrismaticAutoLock(cStep, true);
        w.setArenaPrismaticPower(cStep, 0.002f, 20.f);
        for (int i = 0; i < 120; ++i) w.advance(PhysicsWorld::kStep);
        dbgStepHold = w.sliderPosition(cStep);
        w.setArenaPrismaticLock(cStep, false);
        w.setArenaPrismaticDirection(cStep, 1);
        for (int i = 0; i < 120; ++i) w.advance(PhysicsWorld::kStep);
        dbgStepDrop = w.sliderPosition(cStep);

        const BodyId unlim = w.addDynamicArenaBody({mkBoxHull(-0.5f, 0.5f, -0.2f, 0.2f, -0.5f, 0.5f, 20.f)},
                                                   {15.f, 5.f, 0.f}, 20.f);
        const auto cUnlim = w.addArenaPrismatic(kInvalidBody, unlim, {0.f, 1.f, 0.f}, 0.f, 0.f, 1.0f);
        dbgYShifted = w.origin(unlim).y;
        for (int i = 0; i < 240; ++i) w.advance(PhysicsWorld::kStep);
        dbgYFell = w.origin(unlim).y;
        (void)cUnlim;
        prismOk = dbgMaxSp >= 0.42f && dbgRestSp < 0.15f &&
                  dbgSawUp >= 0.32f && dbgSawDn <= 0.06f &&
                  std::fabs(dbgStepHold) < 0.02f && dbgStepDrop < -0.5f &&
                  std::fabs(dbgYShifted - 6.0f) < 0.02f && dbgYFell < 3.0f;
    }

    // 7. applyBodyWorldForce + 8. raycastBots + 9. setArenaBodySubMaterial
    bool forceOk = false, rayOk = false, subMatOk = false;
    {
        PhysicsWorld w;
        w.addStaticBox({30.f, 0.5f, 30.f}, {0.f, -0.5f, 0.f});
        const BodyId b = w.addDynamicBox({0.5f, 0.5f, 0.5f}, {0.f, 0.5f, 0.f}, 100.f);
        for (int t = 0; t < 3; ++t) {
            w.applyBodyWorldForce(b, {0.f, 240.f * 100.f, 0.f});
            for (int i = 0; i < 60; ++i) w.advance(PhysicsWorld::kStep);
        }
        forceOk = w.position(b).y > 1.0f;

        const BodyId bot = w.addDynamicCompound({mkBoxHull(-0.5f, 0.5f, 0.f, 0.8f, -0.5f, 0.5f, 30.f, 5)},
                                                {0.f, 0.5f, 8.f}, 100.f, 2, 0, 30.f);
        (void)bot;
        const auto hit1 = w.raycastBots({0.f, 0.9f, 4.f}, {0.f, 0.9f, 12.f});
        w.addStaticBox({2.f, 2.f, 0.2f}, {0.f, 1.f, 6.f});
        const auto hit2 = w.raycastBots({0.f, 0.9f, 4.f}, {0.f, 0.9f, 12.f});
        rayOk = (hit1.botSlot == 2 && hit1.compIndex == 5) && (hit2.botSlot == -1);

        const BodyId haz = w.addDynamicArenaBody({mkBoxHull(-0.5f, 0.5f, 0.f, 1.f, -0.5f, 0.5f, 100.f)},
                                                 {10.f, 0.f, 0.f}, 100.f);
        w.setBodyPinned(haz, true);
        w.setArenaBodySubMaterial(haz, {true, 1, 0.8f, 42});
        const BodyId striker = w.addDynamicCompound({mkBoxHull(-0.4f, 0.4f, 0.f, 0.6f, -0.4f, 0.4f, 40.f, 0)},
                                                    {6.f, 0.f, 0.f}, 100.f, 0, 0, 40.f);
        w.setLinearVelocity(striker, {8.f, 0.f, 0.f});
        w.drainImpacts();
        for (int i = 0; i < 144; ++i) w.advance(PhysicsWorld::kStep);
        for (const auto& ev : w.drainImpacts()) {
            const bool aHaz = (ev.bodyA == haz && ev.botB == 0);
            const bool bHaz = (ev.bodyB == haz && ev.botA == 0);
            if (aHaz || bHaz) {
                const int mk = aHaz ? ev.arenaMatKindA : ev.arenaMatKindB;
                const float sc = aHaz ? ev.arenaDamageScaleA : ev.arenaDamageScaleB;
                const int st = aHaz ? ev.arenaSoundTagA : ev.arenaSoundTagB;
                if (mk == 1 && std::fabs(sc - 0.8f) < 1e-4f && st == 42 && ev.impulseJ * sc > 0.5f) {
                    subMatOk = true;
                }
            }
        }
    }

    const bool ok = hollowOk && noColOk && pairOk && actPinOk && hingeOk && prismOk && forceOk && rayOk && subMatOk;
    std::printf("  arena hazard primitives: hollow=%s(%s) nocol=%s pair=%s actpin=%s hinge=%s prism=%s force=%s ray=%s submat=%s (%s)\n",
                hollowOk ? "ok" : "FAIL", hamsterChecked ? "ball" : "synth",
                noColOk ? "ok" : "FAIL", pairOk ? "ok" : "FAIL", actPinOk ? "ok" : "FAIL",
                hingeOk ? "ok" : "FAIL", prismOk ? "ok" : "FAIL", forceOk ? "ok" : "FAIL",
                rayOk ? "ok" : "FAIL", subMatOk ? "ok" : "FAIL", ok ? "ok" : "FAIL");
    if (!ok) {
        std::printf("    diag hollow: drumDx=%.3f drumRot=%.3f botDist=%.3f ballHulls=%d bpY=%.3f hpY=%.3f ballD=%.3f ballR=%.3f\n"
                    "    diag pair: daY=%.3f dbY=%.3f | hinge: lock=%.3f swung=%.3f sawV=%.2f td=%.3f\n"
                    "    diag prism: maxSp=%.3f restSp=%.3f sawUp=%.3f sawDn=%.3f stepH=%.3f stepD=%.3f ySh=%.3f yFell=%.3f\n",
                    dbgDrumDx, dbgDrumRot, dbgBotDist, dbgBallHulls, dbgBallBpY, dbgBallHpY, dbgBallD, dbgBallR,
                    dbgDaY, dbgDbY, dbgLockedAng, dbgSwungAng, dbgSawVel, dbgTdAng,
                    dbgMaxSp, dbgRestSp, dbgSawUp, dbgSawDn, dbgStepHold, dbgStepDrop, dbgYShifted, dbgYFell);
    }
    return ok;
}

static bool runMusicPlaylistTest() {
    namespace fs = std::filesystem;
    const std::string stockRoot = "V:/Github/ra2_decomp/Robot Arena 2 Decompiled";
    const auto stockMain = ra2::audio::scanMusicFolder(stockRoot, "Main UI");
    const auto stockHq = ra2::audio::scanMusicFolder(stockRoot, "Team HQ");
    const auto stockWork = ra2::audio::scanMusicFolder(stockRoot, "Workshop");
    const bool stockOk =
        stockMain.size() == 1 && stockMain[0] == "Music/Main UI/Enter the Battlefield.mp3" &&
        stockHq.size() == 1 && stockHq[0] == "Music/Team HQ/Robot Tribal Dance.mp3" &&
        stockWork.size() == 1 && stockWork[0] == "Music/Workshop/Deep inside the Bot Lab.mp3" &&
        ra2::audio::scanMusicFolder(stockRoot, "DoesNotExist").empty();

    bool dslOk = true;
    bool dslChecked = false;
    const std::string dslRoot = "V:/Github/ra2_decomp/DSL 2.1";
    if (fs::exists(dslRoot + "/Music/Main UI")) {
        dslChecked = true;
        const auto dslMain = ra2::audio::scanMusicFolder(dslRoot, "Main UI");
        const auto dslHq = ra2::audio::scanMusicFolder(dslRoot, "Team HQ");
        const auto dslWork = ra2::audio::scanMusicFolder(dslRoot, "Workshop");
        // Verify case-insensitive alphabetical order: ADSLTC -> dsl-DiE oXide -> Enter the Battlefield
        const bool orderOk =
            dslMain.size() == 3 &&
            dslMain[0] == "Music/Main UI/ADSLTC.mp3" &&
            dslMain[1] == "Music/Main UI/dsl-DiE oXide.mp3" &&
            dslMain[2] == "Music/Main UI/Enter the Battlefield.mp3" &&
            dslHq.size() == 2 &&
            dslHq[0] == "Music/Team HQ/a DiE.oXide-NoNameRMX.mp3" &&
            dslHq[1] == "Music/Team HQ/Robot Tribal Dance.mp3" &&
            dslWork.size() == 2 &&
            dslWork[0] == "Music/Workshop/a_DiE.oXide.mp3" &&
            dslWork[1] == "Music/Workshop/Deep inside the Bot Lab.mp3";

        ra2::audio::MusicPlaylist pl;
        const bool startOk = pl.startFolder(dslRoot, "main ui", 0.42f) &&
                             pl.isFolderActive("Main UI") &&
                             !pl.isSingleTrackLooping() &&
                             pl.currentTrack() == "Music/Main UI/ADSLTC.mp3";
        const std::string t1 = pl.advance();
        const std::string t2 = pl.advance();
        const std::string t3 = pl.advance();
        const bool cycleOk = (t1 == "Music/Main UI/dsl-DiE oXide.mp3") &&
                             (t2 == "Music/Main UI/Enter the Battlefield.mp3") &&
                             (t3 == "Music/Main UI/ADSLTC.mp3");
        // Re-invoking startFolder on the active folder preserves the current track index
        const bool preserveOk = pl.startFolder(dslRoot, "Main UI", 0.50f) &&
                                pl.currentTrack() == "Music/Main UI/ADSLTC.mp3";
        // Single-track stock folder loops in-stream
        ra2::audio::MusicPlaylist spl;
        const bool singleOk = spl.startFolder(stockRoot, "Main UI", 0.42f) && spl.isSingleTrackLooping();
        dslOk = orderOk && startOk && cycleOk && preserveOk && singleOk;
    }

    // Also verify synthetic mixed-case sort & non-audio filtering on a temporary folder
    bool synthOk = false;
    {
        std::error_code ec;
        const fs::path tmpRoot = fs::temp_directory_path(ec) / "ra2_music_playlist_test";
        fs::remove_all(tmpRoot, ec);
        fs::create_directories(tmpRoot / "Music" / "Main UI", ec);
        auto touch = [&](const char* name) {
            std::FILE* f = std::fopen((tmpRoot / "Music" / "Main UI" / name).string().c_str(), "wb");
            if (f) std::fclose(f);
        };
        touch("Zeta.mp3");
        touch("alpha.mp3");
        touch("Beta.MP3");
        touch("vssver.scc");
        touch("Thumbs.db");
        const auto res = ra2::audio::scanMusicFolder(tmpRoot.string(), "Main UI");
        synthOk = res.size() == 3 &&
                  res[0] == "Music/Main UI/alpha.mp3" &&
                  res[1] == "Music/Main UI/Beta.MP3" &&
                  res[2] == "Music/Main UI/Zeta.mp3";
        fs::remove_all(tmpRoot, ec);
    }

    const bool ok = stockOk && dslOk && synthOk;
    std::printf("  music playlist: stock=%s dsl=%s(%s) synth=%s (%s)\n",
                stockOk ? "ok" : "FAIL",
                dslChecked ? (dslOk ? "ok" : "FAIL") : "skip", dslChecked ? "3/2/2" : "0",
                synthOk ? "ok" : "FAIL", ok ? "ok" : "FAIL");
    return ok;
}

static bool runArenaScriptRuntimeTest() {
    namespace fs = std::filesystem;
    using namespace ra2::sim;
    using namespace ra2::script;

    const std::string stockRoot = "V:/Github/ra2_decomp/Robot Arena 2 Decompiled";
    const std::string dslRoot = "V:/Github/ra2_decomp/DSL 2.1";
    const bool hasDsl = fs::exists(dslRoot + "/Arenas");

    struct TestScriptHost : ArenaScriptHost {
        PhysicsWorld world;
        std::vector<std::string> roots;
        std::unordered_map<std::string, BodyId> bodies;
        std::unordered_map<std::string, PhysicsWorld::ConstraintId> hinges;
        std::unordered_map<std::string, PhysicsWorld::ConstraintId> prims;
        std::unordered_map<std::string, int> zoneCb;
        std::unordered_map<std::string, std::vector<int>> zoneOcc;
        std::vector<PhysicsWorld::ConstraintId> createdHinges;
        std::vector<PhysicsWorld::ConstraintId> createdPrisms;
        std::string gameType = "DEATHMATCH";
        float elapsed = 0.f;
        int dmgCalls = 0, forceCalls = 0, zapCalls = 0, ptsCalls = 0, lastPts = 0, elimCalls = 0;
        float lastDmg = 0.f;
        int botInZones = -1;
        V3 botPos[2] = {{0.f, 0.5f, 0.f}, {5.f, 0.5f, 0.f}};

        static std::string lowStr(std::string s) {
            for (char& c : s) c = static_cast<char>(std::tolower(static_cast<unsigned char>(c)));
            return s;
        }
        std::string resolveAssetPath(const std::string& relPath) const override {
            std::string n = relPath;
            for (char& c : n) if (c == '\\') c = '/';
            for (const std::string& r : roots) {
                fs::path p1 = fs::path(r) / n;
                if (fs::is_regular_file(p1)) return p1.string();
                fs::path p2 = fs::path(r) / "Arenas" / n;
                if (fs::is_regular_file(p2)) return p2.string();
            }
            return {};
        }
        std::vector<std::string> moduleSearchRoots() const override { return roots; }
        BodyId findArenaBody(const std::string& name) const override {
            auto it = bodies.find(lowStr(name));
            return it == bodies.end() ? kInvalidBody : it->second;
        }
        void setBodyPinned(BodyId body, bool pinned) override { world.setBodyPinned(body, pinned); }
        void setBodyActive(BodyId body, bool active) override { world.setBodyActive(body, active); }
        void setBodySubMaterial(BodyId body, const PhysicsWorld::ArenaSubMaterial& mat) override {
            world.setArenaBodySubMaterial(body, mat);
        }
        int registerSoundTag(const std::string& rel) override {
            return rel.empty() ? -1 : 1;
        }
        PhysicsWorld::ConstraintId getOrCreateArenaHinge(const std::string& name) override {
            const std::string lk = lowStr(name);
            auto it = hinges.find(lk);
            if (it != hinges.end()) return it->second;
            // Create fallback dummy dynamic body + hinge so any script GetHinge works even without GMF
            auto hull = [](float x0, float x1) {
                PhysicsWorld::HullPart p;
                p.mass = 20.f; p.friction = 0.5f;
                p.xyz = {x0,-0.1f,-0.1f, x1,-0.1f,-0.1f, x1,0.1f,-0.1f, x0,0.1f,-0.1f,
                         x0,-0.1f,0.1f, x1,-0.1f,0.1f, x1,0.1f,0.1f, x0,0.1f,0.1f};
                return p;
            };
            const BodyId b = world.addDynamicArenaBody({hull(-0.5f, 0.5f)}, {0.f, 3.f, 0.f}, 20.f);
            const auto cid = world.addArenaHinge(kInvalidBody, b, {0.f, 3.f, 0.f}, {0.f, 0.f, 1.f}, true, -1.5f, 1.5f);
            hinges[lk] = cid;
            createdHinges.push_back(cid);
            return cid;
        }
        PhysicsWorld::ConstraintId createArenaPrismatic(
            const std::string& b1, const std::string& b2,
            V3 physAxis, float loLimit, float hiLimit, float initOffset) override {
            const BodyId ba = findArenaBody(b1);
            BodyId bb = findArenaBody(b2);
            if (bb == kInvalidBody) {
                PhysicsWorld::HullPart p;
                p.mass = 30.f; p.friction = 0.5f;
                p.xyz = {-0.3f,-0.1f,-0.3f, 0.3f,-0.1f,-0.3f, 0.3f,0.1f,-0.3f, -0.3f,0.1f,-0.3f,
                         -0.3f,-0.1f,0.3f, 0.3f,-0.1f,0.3f, 0.3f,0.1f,0.3f, -0.3f,0.1f,0.3f};
                const float ox = static_cast<float>(bodies.size()) * 3.0f;
                bb = world.addDynamicArenaBody({p}, {ox, 0.f, 0.f}, 30.f);
                bodies[lowStr(b2)] = bb;
            }
            const auto cid = world.addArenaPrismatic(ba, bb, physAxis, loLimit, hiLimit, initOffset);
            prims[lowStr(b2)] = cid;
            createdPrisms.push_back(cid);
            return cid;
        }
        void setHingePower(PhysicsWorld::ConstraintId c, float v, float g) override { world.setArenaHingePower(c, v, g); }
        void setHingeDirection(PhysicsWorld::ConstraintId c, int d) override { world.setArenaHingeDirection(c, d); }
        void setHingeLock(PhysicsWorld::ConstraintId c, bool l) override { world.setArenaHingeLock(c, l); }
        void setHingeAutoLocks(PhysicsWorld::ConstraintId c, bool mn, bool mx) override { world.setArenaHingeAutoLocks(c, mn, mx); }
        void setHingeLimits(PhysicsWorld::ConstraintId c, float lo, float hi) override { world.setArenaHingeLimits(c, lo, hi); }
        void applyHingeTorque(PhysicsWorld::ConstraintId c, float t) override { world.applyArenaHingeTorque(c, t); }
        void setPrismaticPower(PhysicsWorld::ConstraintId c, float v, float g) override { world.setArenaPrismaticPower(c, v, g); }
        void setPrismaticDirection(PhysicsWorld::ConstraintId c, int d) override { world.setArenaPrismaticDirection(c, d); }
        void setPrismaticLock(PhysicsWorld::ConstraintId c, bool l) override { world.setArenaPrismaticLock(c, l); }
        void setPrismaticAutoLock(PhysicsWorld::ConstraintId c, bool a) override { world.setArenaPrismaticAutoLock(c, a); }
        void applyPrismaticForce(PhysicsWorld::ConstraintId c, float f) override { world.applyArenaPrismaticForce(c, f); }
        void registerZoneCallback(const std::string& z, int cb) override { zoneCb[lowStr(z)] = cb; }
        std::vector<int> getRobotsInZone(const std::string& z) const override {
            auto it = zoneOcc.find(lowStr(z));
            return it == zoneOcc.end() ? std::vector<int>{} : it->second;
        }
        std::vector<int> getActivePlayers() const override { return {0, 1}; }
        bool isMatchOver() const override { return false; }
        bool isMatchPaused() const override { return false; }
        bool isEliminated(int) const override { return false; }
        bool isDefeated(int) const override { return false; }
        void eliminatePlayer(int) override { ++elimCalls; }
        void addPoints(int, int pts) override { ++ptsCalls; lastPts += pts; }
        V3 getBotLocationPhys(int idx) const override { return (idx == 0 || idx == 1) ? botPos[idx] : V3{}; }
        float getBotHeadingRad(int) const override { return 0.f; }
        float getBotWeightKg(int) const override { return 100.f; }
        float getBotCompHealthRatio(int, int) const override { return 1.f; }
        std::string getGameTypeName() const override { return gameType; }
        float getTimeElapsedSec() const override { return elapsed; }
        void applyBotDamage(int, int, float amt, V3) override { ++dmgCalls; lastDmg += amt; }
        void applyBotForce(int, V3) override { ++forceCalls; }
        void applyBotZap(int, int, float) override { ++zapCalls; }
        bool raycastBots(V3 from, V3 to, int& ob, int& oc, V3& op) const override {
            (void)from; (void)to; (void)ob; (void)oc; (void)op;
            return false;
        }
        int createSound(const std::string&, bool, V3) override { return 1; }
        void playSound(int) override {}
        void loopSound(int) override {}
        void stopSound(int) override {}
        void removeSound(int) override {}
        void fadeInSound(int, int, int) override {}
        void fadeOutSound(int, int) override {}
        void setSoundVolume(int, int, int) override {}
    };

    // 1. Verify GMF -> script discovery + PocketPy loading & ticking across ALL 12 stock arenas.
    int stockOkCnt = 0, stockTotal = 0;
    const char* stockMods[] = {
        "box", "Bridge", "clawtop", "compressor", "electric", "flextop",
        "half", "hilltop", "king", "octagon", "parkinglot", "Skull"
    };
    for (const char* mod : stockMods) {
        ++stockTotal;
        TestScriptHost h;
        h.roots = {stockRoot};
        ArenaScriptRuntime rt;
        if (!rt.loadModule(&h, mod, true)) {
            std::printf("    FAIL stock script '%s': %s\n", mod, rt.lastError().c_str());
            continue;
        }
        rt.activate(true);
        for (int t = 0; t < 4; ++t) {
            if (!rt.tickNow()) {
                std::printf("    FAIL stock tick '%s': %s\n", mod, rt.lastError().c_str());
                break;
            }
        }
        if (rt.lastError().empty()) ++stockOkCnt;
    }

    // 2. Verify highlight DSL arenas + GMF script discovery.
    int dslOkCnt = 0, dslTotal = 0;
    bool dslFindOk = true;
    if (hasDsl) {
        dslFindOk =
            findArenaScriptModule(dslRoot + "/Arenas/AON2/aon2.gmf", {dslRoot, stockRoot}) == "AON2" &&
            findArenaScriptModule(dslRoot + "/Arenas/BATTLEBOX_2_0/arena.gmf", {dslRoot, stockRoot}) == "BATTLEBOX_2_0" &&
            findArenaScriptModule(dslRoot + "/Arenas/DSLDrumArena/DSLDrum.gmf", {dslRoot, stockRoot}) == "DSLDrumArena";

        const char* dslMods[] = {
            "AON2", "BATTLEBOX_2_0", "DSLCaveArena", "DSLDrumArena",
            "DSLLavaArena", "DSLobsarena", "bbeans", "bbeans2", "DSLspinner", "small"
        };
        for (const char* mod : dslMods) {
            ++dslTotal;
            TestScriptHost h;
            h.roots = {dslRoot, stockRoot};
            ArenaScriptRuntime rt;
            if (!rt.loadModule(&h, mod, true)) {
                std::printf("    FAIL dsl script '%s': %s\n", mod, rt.lastError().c_str());
                continue;
            }
            rt.activate(true);
            for (int t = 0; t < 4; ++t) {
                if (!rt.tickNow()) {
                    std::printf("    FAIL dsl tick '%s': %s\n", mod, rt.lastError().c_str());
                    break;
                }
            }
            if (rt.lastError().empty()) ++dslOkCnt;
        }
    }

    // 3. End-to-end live physics driven by box.py (spikes + saw prismatic + submaterial).
    bool liveBoxOk = false;
    {
        TestScriptHost h;
        h.roots = {stockRoot};
        ArenaScriptRuntime rt;
        if (rt.loadModule(&h, "box", true)) {
            rt.activate(true);
            const auto cSp1 = h.prims["spikes1"];
            const auto cSaw = h.prims["floorsaw"];
            const int sawZone = h.zoneCb["saw_zone"];
            const int spkZone = h.zoneCb["spike_zone1"];
            const float ySp0 = h.world.sliderPosition(cSp1);
            const float ySaw0 = h.world.sliderPosition(cSaw);
            rt.sendZoneEvent(1, spkZone, 1, true);
            rt.sendZoneEvent(1, sawZone, 1, true);
            float maxSp = 0.f, maxSaw = 0.f;
            for (int step = 0; step < 180; ++step) {
                h.world.advance(PhysicsWorld::kStep);
                rt.step(PhysicsWorld::kStep);
                maxSp = std::max(maxSp, h.world.sliderPosition(cSp1));
                maxSaw = std::max(maxSaw, h.world.sliderPosition(cSaw));
            }
            const auto spMat = h.world.arenaBodySubMaterial(h.bodies["spikes1"]);
            liveBoxOk = (ySp0 < 0.05f) && (maxSp > 0.35f) && (maxSaw - ySaw0 > 0.20f) &&
                        spMat.hasOverride && std::fabs(spMat.damageScale - 0.7f) < 0.05f;
            if (!liveBoxOk) {
                std::printf("    DBG liveBox: ySp0=%.3f maxSp=%.3f ySaw0=%.3f maxSaw=%.3f ov=%d sc=%.2f\n",
                            ySp0, maxSp, ySaw0, maxSaw, spMat.hasOverride ? 1 : 0, spMat.damageScale);
            }
        }
    }

    // 4. End-to-end electric.py (center grate zaps + deals damage + applies upward force).
    bool liveElecOk = false;
    {
        TestScriptHost h;
        h.roots = {stockRoot};
        ArenaScriptRuntime rt;
        if (rt.loadModule(&h, "electric", true)) {
            rt.activate(true);
            const int cb = h.zoneCb["center zone"];
            const int cbBtn = h.zoneCb["button zone 1"];
            rt.sendZoneEvent(1, cb, 1, true);
            rt.sendZoneEvent(1, cbBtn, 1, true);
            for (int t = 0; t < 25; ++t) rt.tickNow();
            liveElecOk = (h.zapCalls >= 1) && (h.dmgCalls >= 1) && (h.lastDmg >= 24.f) && (h.forceCalls >= 1);
            if (!liveElecOk) {
                std::printf("    DBG elec: cb=%d cbBtn=%d zap=%d dmg=%d lastDmg=%.1f frc=%d\n",
                            cb, cbBtn, h.zapCalls, h.dmgCalls, h.lastDmg, h.forceCalls);
            }
        }
    }

    // 5. End-to-end king.py KOTH scoring via GetRobotsInPhantom.
    bool liveKingOk = false;
    {
        TestScriptHost h;
        h.roots = {stockRoot};
        h.gameType = "KING OF THE HILL";
        h.zoneOcc["kingzone"] = {1};
        ArenaScriptRuntime rt;
        if (rt.loadModule(&h, "king", true)) {
            rt.activate(true);
            for (int t = 0; t < 10; ++t) rt.tickNow();
            liveKingOk = (h.ptsCalls >= 1 && h.lastPts >= 10);
        }
    }

    // 6. Real octagon.gmf GMF-backed check: HellRaiser flips UP (never into floor) & PitSlider slides smoothly.
    bool liveOctOk = false;
    {
        const auto m = ra2::loadGmfFile(stockRoot + "/Arenas/octagon/octagon.gmf");
        struct OctHost final : TestScriptHost {
            const ra2::GmfModel& gm;
            BodyId staticArena = kInvalidBody;
            std::unordered_map<std::string, ra2::GmfHinge> hingeDefs;
            explicit OctHost(const ra2::GmfModel& mod) : gm(mod) {
                for (const auto& hg : gm.hinges) hingeDefs[lowStr(hg.name)] = hg;
            }
            PhysicsWorld::ConstraintId getOrCreateArenaHinge(const std::string& name) override {
                const std::string lk = lowStr(name);
                if (auto it = hinges.find(lk); it != hinges.end()) return it->second;
                auto dit = hingeDefs.find(lk);
                if (dit == hingeDefs.end()) return -1;
                const auto& hg = dit->second;
                const BodyId ba = findArenaBody(hg.b1);
                const BodyId bb = findArenaBody(hg.b2);
                if (bb == kInvalidBody) return -1;
                const auto cid = world.addArenaHinge(
                    ba, bb,
                    ra2PointToPhys({hg.point.x, hg.point.y, hg.point.z}),
                    ra2AxisToPhys({hg.axis.x, hg.axis.y, hg.axis.z}),
                    hg.isLimited, hg.loLimit(), hg.hiLimit(), hg.friction);
                if (cid >= 0 && ba == kInvalidBody && !hg.b1.empty() && staticArena != kInvalidBody) {
                    world.disableBodyPairCollision(staticArena, bb);
                }
                hinges[lk] = cid;
                return cid;
            }
            PhysicsWorld::ConstraintId createArenaPrismatic(
                const std::string& b1, const std::string& b2,
                V3 physAxis, float loLimit, float hiLimit, float initOffset) override {
                const BodyId ba = findArenaBody(b1);
                const BodyId bb = findArenaBody(b2);
                if (bb == kInvalidBody) return -1;
                const auto cid = world.addArenaPrismatic(ba, bb, physAxis, loLimit, hiLimit, initOffset);
                if (cid >= 0 && ba == kInvalidBody && !b1.empty() && staticArena != kInvalidBody) {
                    world.disableBodyPairCollision(staticArena, bb);
                }
                prims[lowStr(b2)] = cid;
                return cid;
            }
        } h(m);
        h.roots = {stockRoot};

        // Build static main_collision mesh & dynamic startblock1/hellraiser1 bodies.
        std::vector<float> sVerts;
        std::vector<std::uint32_t> sIdx;
        for (const auto& o : m.objects) {
            if (o.name == "main_collision" && !o.mesh.faces.empty()) {
                for (const auto& v : o.mesh.verts) {
                    const float wx = v.x * o.tm.m[0][0] + v.y * o.tm.m[1][0] + v.z * o.tm.m[2][0] + o.tm.m[3][0];
                    const float wy = v.x * o.tm.m[0][1] + v.y * o.tm.m[1][1] + v.z * o.tm.m[2][1] + o.tm.m[3][1];
                    const float wz = v.x * o.tm.m[0][2] + v.y * o.tm.m[1][2] + v.z * o.tm.m[2][2] + o.tm.m[3][2];
                    sVerts.push_back(wx); sVerts.push_back(wy); sVerts.push_back(-wz);
                }
                for (const auto& f : o.mesh.faces) {
                    sIdx.push_back(f[0]); sIdx.push_back(f[2]); sIdx.push_back(f[1]);
                }
            }
        }
        h.staticArena = h.world.addStaticMesh(sVerts, sIdx);
        for (const auto& b : m.allBodies) {
            if (b.name != "hellraiser1" && b.name != "startblock1") continue;
            const ra2::GmfObject* col = nullptr;
            for (const auto& o : m.objects) {
                if ((o.type == 2 || o.type == 24) && !o.mesh.faces.empty() &&
                    (o.name == b.geoproxy || o.name == b.name)) { col = &o; break; }
            }
            if (!col) continue;
            const V3 org{b.tm.m[3][0], b.tm.m[3][1], -b.tm.m[3][2]};
            auto hulls = buildDynamicArenaHulls(*col, b.tm, org, b.friction > 0.f ? b.friction : 0.3f, false);
            PhysicsWorld::ArenaBodyOptions opts;
            opts.friction = b.friction;
            h.bodies[OctHost::lowStr(b.name)] = h.world.addDynamicArenaBody(hulls, org, b.mass, opts);
        }

        ArenaScriptRuntime rt;
        if (rt.loadModule(&h, "octagon", true)) {
            rt.activate(true);
            const BodyId hell1 = h.bodies["hellraiser1"];
            const float hellY0 = h.world.position(hell1).y;
            const auto cPit1 = h.prims["startblock1"];
            rt.sendZoneEvent(1, h.zoneCb["hellzone1"], 1, true);
            float hellMaxY = hellY0, hellMinY = hellY0;
            // Run ~27s so HellRaiser flips/retracts AND Pit1 opens past delay=45 (22.5s).
            const int totalSteps = 27 * 240;
            for (int step = 0; step < totalSteps; ++step) {
                h.world.advance(PhysicsWorld::kStep);
                rt.step(PhysicsWorld::kStep);
                const float hy = h.world.position(hell1).y;
                hellMaxY = std::max(hellMaxY, hy);
                hellMinY = std::min(hellMinY, hy);
            }
            const float pitPos = h.world.sliderPosition(cPit1);
            liveOctOk = (hellMaxY > hellY0 + 0.12f) && (hellMinY >= hellY0 - 0.06f) && (pitPos < -0.50f);
            if (!liveOctOk) {
                std::printf("    DBG liveOct: hellY0=%.3f maxY=%.3f minY=%.3f pitPos=%.3f\n",
                            hellY0, hellMaxY, hellMinY, pitPos);
            }
        }
    }

    const bool ok = (stockOkCnt == stockTotal) && dslFindOk &&
                    (!hasDsl || dslOkCnt == dslTotal) && liveBoxOk && liveElecOk && liveKingOk && liveOctOk;
    std::printf("  arena script runtime: stock=%d/%d dsl=%s(%d/%d) liveBox=%s elec=%s king=%s oct=%s (%s)\n",
                stockOkCnt, stockTotal,
                hasDsl ? (dslFindOk ? "ok" : "FAIL") : "skip", dslOkCnt, dslTotal,
                liveBoxOk ? "ok" : "FAIL", liveElecOk ? "ok" : "FAIL", liveKingOk ? "ok" : "FAIL",
                liveOctOk ? "ok" : "FAIL",
                ok ? "ok" : "FAIL");
    return ok;
}

int main() {
    std::setvbuf(stdout, nullptr, _IONBF, 0);
    std::printf("Jolt smoke test (fixed %d Hz)\n", PhysicsWorld::kStepHz);
    V3 a = runDrop(1.f / 60.f, 180);   // 3 s at 60 fps
    V3 b = runDrop(1.f / 144.f, 432);  // 3 s at 144 fps
    const float my = runMeshDrop();
    const bool burstOk = runBurstLockTest();
    const bool pulseOk = runHighFpsPistonPulseTest();
    const bool hazardOk = runHazardAvoidanceTest();
    const bool bridgeOk = runBridgeUndersideTest();
    const bool navOk = runNavGrid25DTest();
    const bool rumbleOk = runRumbleSpawnTest();
    const bool kothOk = runKothAiTest();
    const bool flipOk = runFlipperImmobileTest();
    const bool steerOk = runCarSteeringTest();
    const bool seamOk = runWallSeamWedgeTest();
    const bool calOk = runWheelCalibrationTest();
    const bool pwrOk = runBatteryAirTest();
    const bool droopOk = runBurstLowBatteryDroopTest();
    const bool massCalOk = runMassCalibrationImpactTest();
    const bool spamOk = runContactSpamFilterTest();
    const bool areaOk = runChassisArmorAreaTest();
    const bool cfzOk = runCfzAndCombatStatsTest();
    const bool combatOk = runCombatDamagePipelineTest();
    const bool hpDegOk = runHpDegradationTest();
    const bool detachOk = runFractureDetachmentTest();
    const bool deadAvoidOk = runDeadBotAvoidanceTest();
    const bool partOk = runParticlePoolTest();
    const bool dentOk = runChassisDentingTest();
    const bool decalOk = runChassisDecalsTest();
    const bool motorAxisOk = runMotorAxisCanonicalizationTest();
    const bool pyAiOk = runPyBindingsAndAiScriptsTest();
    const bool audioDspOk = runAudioDspCompressorTest();
    const bool cfgOk = runRA2ConfigTest();
    const bool crowdOk = runCrowdAudioDirectorTest();
    const bool annOk = runAnnouncerQueueTest();
    const bool camOk = runCameraDirectorTest();
    const bool servoHalfOk = runServoStiffnessAndHalfAxisTest();
    const bool flexTopCustomOk = runFlexTopAndCustomArenaTest();
    const bool arenaHingeOk = runArenaHingeParsingTest();
    const bool arenaPrimOk = runArenaHazardPhysicsPrimitivesTest();
    const bool musicPlOk = runMusicPlaylistTest();
    const bool scriptOk = runArenaScriptRuntimeTest();
    bool ok = std::fabs(a.y - 0.5f) < 0.02f && std::fabs(b.y - 0.5f) < 0.02f && std::fabs(a.y - b.y) < 0.01f &&
              std::fabs(my - 0.5f) < 0.02f && burstOk && pulseOk && hazardOk && bridgeOk && navOk && rumbleOk && kothOk &&
              flipOk && steerOk && seamOk && calOk && pwrOk && droopOk && massCalOk && spamOk && areaOk && cfzOk && combatOk && hpDegOk && detachOk && deadAvoidOk && partOk && dentOk && decalOk && motorAxisOk && pyAiOk && audioDspOk && cfgOk && crowdOk && annOk && camOk && servoHalfOk && flexTopCustomOk && arenaHingeOk && arenaPrimOk && musicPlOk && scriptOk;
    std::printf("%s\n", ok ? "PASS: box rests on floor (centre y ~ 0.5), frame-rate independent, burst latch, pulse, hazards, bridge & 2.5D nav ok"
                           : "FAIL");
#ifdef _WIN32
    // Launched by double-click: this process owns the console alone, so keep the window open.
    DWORD pids[2];
    if (GetConsoleProcessList(pids, 2) == 1) {
        std::printf("\nPress Enter to close...");
        std::getchar();
    }
#endif
    return ok ? 0 : 1;
}
