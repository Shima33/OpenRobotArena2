// Headless physics smoke test: a box dropped on a floor must settle at rest, and fixed stepping must be frame-rate independent.
#include <cmath>
#include <cstdio>
#include <filesystem>

#include "bot_ai.hpp"
#include "chassis_decals.hpp"
#include "chassis_deform.hpp"
#include "particles.hpp"
#include "audio/announcer.hpp"
#include "audio/audio_dsp.hpp"
#include "audio/crowd_director.hpp"
#include "formats/bot.hpp"
#include "formats/cfz.hpp"
#include "formats/gmf.hpp"
#include "game/ai_data.hpp"
#include "game/combat.hpp"
#include "game/ra2_config.hpp"
#include "scene/bot_assembly.hpp"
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
    const bool ok = spacingOk && geomOk && hasUpperLayer;
    std::printf("  rumble spawns: total=%zu upper=%d spacingOk=%d geomOk=%d (%s)\n", spawns.size(), hasUpperLayer ? 1 : 0,
                spacingOk ? 1 : 0, geomOk ? 1 : 0, ok ? "ok" : "FAIL");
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
    const bool spillCritOk = rLow.appliedDmg == 0.f &&
                             rHit1.appliedDmg == 60.f && critAfter1 == 0 &&
                             rHit2.critTriggered && critAfter2 == 1 &&
                             std::fabs(batHpAfterHit2 - 382.f) < 1e-2f &&
                             std::fabs(bot.comps[1].curHp - 400.f) < 1e-3f &&
                             bot.comps[2].curHp < batHpAfterHit2 &&
                             std::fabs(bot.comps[3].curHp - 400.f) < 1e-3f &&
                             !rSoft.critTriggered && critAfterSoft == 1 &&
                             rHit3.critTriggered && critAfter3 == 2 && !destroyedAfter3 &&
                             rHit4.critTriggered && rHit4.destroyedNow && bot.critHits == 3 && bot.destroyed;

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

    const bool ok = gateOk && bfsOk && immuneOk && physOk;
    std::printf("  fracture/detach: gate=%s bfs=%s immune=%s phys(maxV=%.2f,dy=%.2f,dAng=%.2f)=%s (%s)\n",
                gateOk ? "ok" : "FAIL", bfsOk ? "ok" : "FAIL", immuneOk ? "ok" : "FAIL",
                maxSpeed, dPos.y, std::fabs(angleAfter - angleBefore), physOk ? "ok" : "FAIL",
                ok ? "ok" : "FAIL");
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
    for (int i = 0; i < 2200; ++i) {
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
    for (int i = 0; i < 75; ++i) {
        popPool.addHit(i + 10, static_cast<float>(i * 3), 0.2f, 0.f, 15.f, false, false);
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

    const bool ok = armorOk && weldOk && baseplateOk && radiusOk && cumOk && resetOk;
    std::printf("  chassis dent: armor(%.3f>%.3f>%.3f>%.3f)=%d weld=%d base=%d rad=%d cum(%.3f/%.3f)=%d rst=%d (%s)\n",
                dPl, dAl, dTi, dSt, armorOk ? 1 : 0, weldOk ? 1 : 0, baseplateOk ? 1 : 0, radiusOk ? 1 : 0,
                totalDisp, maxTotal, cumOk ? 1 : 0, resetOk ? 1 : 0, ok ? "ok" : "FAIL");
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

    const bool ok = parseOk && sliderOk && roundTripOk && preserveOk;
    std::printf("  ra2.cfg config: parse=%s slider=%s roundtrip=%s preserve=%s (%s)\n",
                parseOk ? "ok" : "FAIL", sliderOk ? "ok" : "FAIL",
                roundTripOk ? "ok" : "FAIL", preserveOk ? "ok" : "FAIL", ok ? "ok" : "FAIL");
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

int main() {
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
    bool ok = std::fabs(a.y - 0.5f) < 0.02f && std::fabs(b.y - 0.5f) < 0.02f && std::fabs(a.y - b.y) < 0.01f &&
              std::fabs(my - 0.5f) < 0.02f && burstOk && pulseOk && hazardOk && bridgeOk && navOk && rumbleOk && kothOk &&
              flipOk && steerOk && seamOk && calOk && pwrOk && droopOk && massCalOk && spamOk && areaOk && cfzOk && combatOk && hpDegOk && detachOk && deadAvoidOk && partOk && dentOk && decalOk && motorAxisOk && pyAiOk && audioDspOk && cfgOk && crowdOk && annOk;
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
