#include "test_harness.hpp"

#include <algorithm>
#include <atomic>
#include <cmath>
#include <filesystem>
#include <string>
#include <vector>

#include "bot_ai.hpp"
#include "game/ai_data.hpp"
#include "game/camera_director.hpp"
#include "sim/physics_world.hpp"

using namespace ra2::sim;
using ra2::test::fmtNote;

RA2_TEST(ai, hazard_avoidance, Unit) {
    const std::vector<botai::HazardZone> hazards = {{{-2.f, -1.f}, {2.f, 1.f}}};
    auto stepThree = [&](botai::Brain& b, botai::Self s, const std::vector<botai::Enemy>& enemies) {
        botai::Output out{};
        for (int i = 0; i < 3; ++i) {
            s.time += botai::Brain::kTickInterval;
            out = b.step(botai::Brain::kTickInterval, s, enemies, hazards);
        }
        return out;
    };

    botai::Brain b1("Rammer", {});
    const auto o1 = stepThree(b1, {{0.f, -5.f}, {0.f, 1.f}}, {{0, {0.f, 5.f}, false}});

    botai::Brain b2("Rammer", {});
    const auto o2 = stepThree(b2, {{0.f, 0.6f}, {0.f, -1.f}}, {{0, {0.f, 5.f}, false}});

    botai::Brain b3("Rammer", {});
    const auto o3 = stepThree(b3, {{0.f, -2.1f}, {0.f, 1.f}}, {{0, {0.f, 0.f}, false}});

    RA2_CHECK_GT(std::fabs(o1.turn), 1.f);
    RA2_CHECK_LT(o2.throttle, 0.f);
    RA2_CHECK_LE(o3.throttle, 0.f);
    ctx.setNote(fmtNote("detourTurn=%.1f escapeThr=%.1f holdThr=%.1f", o1.turn, o2.throttle, o3.throttle));
}

RA2_TEST(ai, navgrid_25d, Unit) {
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
        0, 1, 5, 0, 5, 4,  0, 2, 3, 0, 3, 1,
        2, 4, 5, 2, 5, 3,  0, 4, 2, 1, 3, 5,
    };
    RA2_REQUIRE_NE(w1.addStaticMesh(deckV, deckI), kInvalidBody);
    RA2_REQUIRE_NE(w1.addStaticMesh(rampV, rampI), kInvalidBody);
    const botai::NavGrid nav1 = bakeGrid(w1, -10.5f, 4.5f, -0.5f, 2.0f, -3.5f, 3.5f, {{0.f, 0.1f, 0.f}});
    const auto path = nav1.findPath(0.f, 0.f, 0.f, 0.f, y1, 0.f);
    float minPathX = 1e9f, maxSlopeAbsZ = 0.f;
    for (const auto& wp : path) {
        minPathX = std::min(minPathX, wp.x);
        if (wp.x < -3.2f && wp.y > 0.15f && wp.y < 1.40f) maxSlopeAbsZ = std::max(maxSlopeAbsZ, std::fabs(wp.z));
    }
    RA2_CHECK_GT(nav1.multiLayerCols, 0);
    RA2_CHECK(!path.empty());
    RA2_CHECK_LT(minPathX, -3.0f);
    RA2_CHECK_LE(maxSlopeAbsZ, 0.85f);

    const auto sidePath = nav1.findPath(-6.0f, 0.f, 3.0f, 0.f, y1, 0.f);
    float minSideX = 1e9f, maxSideSlopeZ = 0.f;
    for (const auto& wp : sidePath) {
        minSideX = std::min(minSideX, wp.x);
        if (wp.x < -3.2f && wp.y > 0.15f && wp.y < 1.40f) maxSideSlopeZ = std::max(maxSideSlopeZ, std::fabs(wp.z));
    }
    RA2_CHECK(!sidePath.empty());
    RA2_CHECK_LT(minSideX, -8.0f);
    RA2_CHECK_LE(maxSideSlopeZ, 0.65f);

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
    RA2_CHECK(hasEdge(l1, r1) && hasEdge(r1, l1));
    RA2_CHECK(hasEdge(l2, r2) && !hasEdge(r2, l2));
    RA2_CHECK(!hasEdge(l3, r3) && !hasEdge(r3, l3));

    PhysicsWorld w3;
    w3.addStaticBox({10.f, 0.5f, 10.f}, {0.f, -0.5f, 0.f});
    w3.addStaticBox({10.f, 0.11f, 0.08f}, {0.f, 0.11f, 4.0f});
    w3.addStaticBox({0.08f, 0.08f, 10.f}, {-4.0f, 0.52f, 0.f});
    const botai::NavGrid nav3 = bakeGrid(w3, -9.f, 9.f, -0.5f, 1.5f, -9.f, 9.f, {{0.f, 0.1f, 0.f}});
    for (const botai::NavNode& nd : nav3.nodes) {
        if (nd.z > 4.0f || nd.x < -4.0f) RA2_CHECK(!nd.reachable);
    }
    const int oobCurb = nav3.findNearestNode(0.f, 0.f, 6.5f);
    const int oobRail = nav3.findNearestNode(-6.5f, 0.f, 0.f);
    RA2_REQUIRE_GE(oobCurb, 0);
    RA2_REQUIRE_GE(oobRail, 0);
    RA2_CHECK_LT(nav3.nodes[oobCurb].z, 4.0f);
    RA2_CHECK_GT(nav3.nodes[oobRail].x, -4.0f);
    ctx.setNote(fmtNote("multiCols=%d minX=%.2f sideMinX=%.2f", nav1.multiLayerCols, minPathX, minSideX));
}

RA2_TEST(ai, rumble_spawns, Unit) {
    PhysicsWorld w;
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
    w.addStaticBox({0.35f, 0.29f, 10.0f}, {9.65f, 0.29f, 0.f});
    w.addStaticBox({10.0f, 0.6f, 0.05f}, {0.f, 0.6f, -9.2f});
    RA2_REQUIRE_NE(w.addStaticMesh(deckV, deckI), kInvalidBody);
    RA2_REQUIRE_NE(w.addStaticMesh(rampV, rampI), kInvalidBody);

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
    RA2_CHECK_GE(spawns.size(), size_t{6});
    bool hasUpperLayer = false;
    for (size_t i = 2; i < spawns.size(); ++i) {
        if (spawns[i].y > 1.3f) hasUpperLayer = true;
        if (spawns[i].y < 1.f) {
            RA2_CHECK(!(spawns[i].x <= -5.f && spawns[i].z <= -5.f));
            RA2_CHECK_LE(spawns[i].x, 9.3f - 1.25f);
            RA2_CHECK_GE(spawns[i].z, -9.15f + 1.25f);
        }
        for (size_t j = 0; j < i; ++j) {
            if (std::fabs(spawns[i].y - spawns[j].y) >= 1.2f) continue;
            RA2_CHECK_GE(std::hypot(spawns[i].x - spawns[j].x, spawns[i].z - spawns[j].z), minSpacing - 1e-3f);
        }
    }
    RA2_CHECK(hasUpperLayer);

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
    RA2_CHECK_GT(capped.size(), size_t{4});
    for (const auto& sp : capped) {
        RA2_CHECK_LE(std::hypot(sp.x, sp.z), 30.01f);
    }
    ctx.setNote(fmtNote("total=%zu capped=%zu upper=%d", spawns.size(), capped.size(), hasUpperLayer ? 1 : 0));
}

RA2_TEST(ai, koth_ai, Unit) {
    botai::Params p;
    p.radius = 0.8f; p.maxThrottle = 100.f; p.maxTurn = 60.f;
    botai::Brain brain("Rammer", p);
    botai::Self self;
    self.pos = {0.f, -6.f}; self.fwd = {0.f, 1.f};
    botai::KothInfo koth;
    koth.active = true; koth.center = {0.f, 0.f}; koth.radius = 2.0f; koth.selfInZone = false;
    botai::Output outOutside = brain.step(0.2f, self, {{1, {8.f, -6.f}, false, 0.f}}, {}, nullptr, &koth);
    for (int i = 0; i < 3; ++i) outOutside = brain.step(0.15f, self, {{1, {8.f, -6.f}, false, 0.f}}, {}, nullptr, &koth);

    koth.selfInZone = true;
    self.pos = {0.1f, 0.1f};
    botai::Output outInside = brain.step(0.2f, self, {{1, {8.f, -6.f}, false, 0.f}}, {}, nullptr, &koth);
    for (int i = 0; i < 3; ++i) outInside = brain.step(0.15f, self, {{1, {8.f, -6.f}, false, 0.f}}, {}, nullptr, &koth);

    RA2_CHECK_GT(outOutside.throttle, 0.f);
    RA2_CHECK_NEAR(outInside.throttle, 0.f, 1e-3f);
    ctx.setNote(fmtNote("outside=%.1f inside=%.1f", outOutside.throttle, outInside.throttle));
}

RA2_TEST(ai, flipper_immobile, Unit) {
    botai::Params pf; pf.maxThrottle = 100.f; pf.maxTurn = 60.f;
    botai::Brain flipBrain("Flipper", pf);
    botai::Params pr = pf; pr.hasFlipper = true;
    botai::Brain burstRammer("Rammer", pr);
    botai::Brain plainRammer("Rammer", pf);

    auto probe = [](botai::Brain& br, float immT, bool inverted) {
        botai::Self s;
        s.pos = {0.f, 0.f}; s.fwd = {0.f, 1.f};
        s.inverted = inverted; s.immobileFor = immT;
        return br.step(0.10f, s, {{1, {0.f, 3.f}, false, 0.f}});
    };

    RA2_CHECK(probe(flipBrain, 0.10f, false).fire && probe(burstRammer, 0.20f, false).selfRight);
    RA2_CHECK(!probe(flipBrain, 0.80f, false).fire && !probe(burstRammer, 1.00f, false).fire);
    RA2_CHECK(probe(flipBrain, 1.60f, false).fire && probe(burstRammer, 1.70f, false).selfRight);
    RA2_CHECK(!probe(plainRammer, 0.10f, false).fire && !probe(plainRammer, 1.60f, false).fire);

    bool invPulseOn = false, invPulseOff = false;
    for (int i = 0; i < 10; ++i) {
        const auto o = probe(plainRammer, -1.f, true);
        if (i >= 3 && i <= 5 && o.selfRight) invPulseOn = true;
        if (i >= 7 && i <= 9 && !o.selfRight) invPulseOff = true;
    }
    RA2_CHECK(invPulseOn && invPulseOff);
}

RA2_TEST(ai, dead_bot_avoidance, Unit) {
    auto flatRay = [](float, float, float, float, float, float) {
        return std::vector<botai::NavHit>{botai::NavHit{0.f, 1.f, 0.f, 0.f}};
    };
    auto noWall = [](float, float, float, float, float, float) { return false; };

    botai::NavGrid nav;
    nav.build(-10.f, 10.f, -2.f, 2.f, -10.f, 10.f, -5.f, {{0.f, 0.f, 0.f}}, {}, {}, flatRay, noWall);
    const int sIdx = nav.findNearestNode(-6.f, 0.f, 0.f);
    const int gIdx = nav.findNearestNode(6.f, 0.f, 0.f);
    RA2_CHECK(nav.isStraightClear(sIdx, gIdx, 1));

    const std::vector<botai::NavGrid::DynamicObstacle> pileup = {
        {0.f, 0.f, -1.0f, 1.0f}, {0.f, 0.f, 0.0f, 1.0f}, {0.f, 0.f, 1.0f, 1.0f},
    };
    nav.stampDynamicObstacles(pileup);
    RA2_CHECK(!nav.isStraightClear(sIdx, gIdx, 1));

    const auto path = nav.findPath(-6.f, 0.f, 0.f, 6.f, 0.f, 0.f);
    float minWreckDist = 1e9f, maxAbsZ = 0.f;
    botai::NavPoint prev{-6.f, 0.f, 0.f};
    for (const auto& wp : path) {
        maxAbsZ = std::max(maxAbsZ, std::fabs(wp.z));
        for (int k = 1; k <= 10; ++k) {
            const float t = static_cast<float>(k) / 10.f;
            const float px = prev.x + (wp.x - prev.x) * t;
            const float pz = prev.z + (wp.z - prev.z) * t;
            for (const auto& ob : pileup) minWreckDist = std::min(minWreckDist, std::hypot(px - ob.x, pz - ob.z));
        }
        prev = wp;
    }
    RA2_CHECK(!path.empty());
    RA2_CHECK_GE(minWreckDist, 1.5f);
    RA2_CHECK_GE(maxAbsZ, 2.0f);

    botai::Params bp; bp.maxTurn = 80.f; bp.topSpeed = 8.f;
    botai::Brain brain("Rammer", bp);
    botai::Self self;
    self.pos = {-6.f, 0.f}; self.fwd = {1.f, 0.f}; self.y = 0.f;
    float yaw = std::atan2(self.fwd.x, self.fwd.z);
    const std::vector<botai::Enemy> enemies = {{1, {6.f, 0.f}, false, 0.f}};
    std::atomic<int> budget{8};
    float maxTurnSeen = 0.f, minSimWreckDist = 1e9f;
    for (int step = 0; step < 30; ++step) {
        budget.store(8, std::memory_order_relaxed);
        self.time = 0.5f + step * botai::Brain::kTickInterval;
        const auto bo = brain.step(botai::Brain::kTickInterval, self, enemies, {}, &nav, nullptr, &budget);
        maxTurnSeen = std::max(maxTurnSeen, std::fabs(bo.turn));
        yaw += (bo.turn / 100.f) * 2.5f * botai::Brain::kTickInterval;
        self.fwd = {std::sin(yaw), std::cos(yaw)};
        self.speed = (bo.throttle / 100.f) * bp.topSpeed;
        self.pos = self.pos + self.fwd * (self.speed * botai::Brain::kTickInterval);
        for (const auto& ob : pileup) minSimWreckDist = std::min(minSimWreckDist, std::hypot(self.pos.x - ob.x, self.pos.z - ob.z));
        if (self.pos.x >= 5.0f) break;
    }
    RA2_CHECK_GT(maxTurnSeen, 15.f);
    RA2_CHECK_GE(self.pos.x, 4.0f);
    RA2_CHECK_GE(minSimWreckDist, 1.5f);

    botai::NavGrid corrHaz;
    corrHaz.build(-8.f, 8.f, -2.f, 2.f, -2.f, 2.f, -5.f, {{-6.f, 0.f, 1.f}},
                  {{-2.f, -1.f, -3.f, 2.f, 1.f, -0.1f}}, {}, flatRay, noWall);
    corrHaz.stampDynamicObstacles({{0.f, 0.f, 1.0f, 1.0f}});
    const auto hazPath = corrHaz.findPath(-6.f, 0.f, 1.0f, 6.f, 0.f, 1.0f);
    RA2_CHECK(!hazPath.empty());
    for (const auto& wp : hazPath) {
        const int wi = corrHaz.findNearestNode(wp.x, wp.y, wp.z);
        if (wi >= 0) RA2_CHECK(!corrHaz.nodes[wi].hazard);
    }

    botai::NavGrid corrFull;
    corrFull.build(-8.f, 8.f, -2.f, 2.f, -2.f, 2.f, -5.f, {{-6.f, 0.f, 0.f}}, {}, {}, flatRay, noWall);
    corrFull.stampDynamicObstacles({{0.f, 0.f, -1.5f, 1.2f}, {0.f, 0.f, 0.f, 1.2f}, {0.f, 0.f, 1.5f, 1.2f}});
    RA2_CHECK(!corrFull.findPath(-6.f, 0.f, 0.f, 6.f, 0.f, 0.f).empty());

    nav.clearDynamicObstacles();
    RA2_CHECK(nav.isStraightClear(sIdx, gIdx, 1));
    ctx.setNote(fmtNote("minD=%.2f/%.2f turn=%.1f", minWreckDist, minSimWreckDist, maxTurnSeen));
}

RA2_TEST(ai, camera_director, Unit) {
    using namespace ra2::cam;
    auto isFinitePose = [](const CamPose& cp) {
        return std::isfinite(cp.pos.x) && std::isfinite(cp.pos.y) && std::isfinite(cp.pos.z) &&
               std::isfinite(cp.target.x) && std::isfinite(cp.target.y) && std::isfinite(cp.target.z) &&
               std::isfinite(cp.up.x) && std::isfinite(cp.up.y) && std::isfinite(cp.up.z) &&
               std::isfinite(cp.fovy);
    };

    DriverCameraState drv;
    std::vector<BotKinematics> bots(3);
    bots[0].slot = 0; bots[0].loaded = true; bots[0].pos = {0.f, 0.2f, 0.f}; bots[0].nfx = 0.f; bots[0].nfz = -1.f;
    bots[1].slot = 1; bots[1].loaded = true; bots[1].pos = {2.f, 0.2f, 0.f}; bots[1].nfx = 0.f; bots[1].nfz = -1.f;
    bots[2].slot = 2; bots[2].loaded = true; bots[2].pos = {12.f, 0.2f, 0.f}; bots[2].nfx = 0.f; bots[2].nfz = -1.f;

    const CamPose drvUp = drv.update(bots, true, -1, 0.016f, true, 0.0f, nullptr);
    RA2_CHECK(isFinitePose(drvUp) && drv.targetSlot == 0);
    RA2_CHECK_GT(drvUp.pos.z, bots[0].pos.z);
    RA2_CHECK_LT(drvUp.target.z, bots[0].pos.z);
    RA2_CHECK_NEAR(drvUp.up.y, 1.f, 1e-4f);

    bots[0].qz = 1.f; bots[0].qw = 0.f;
    const CamPose drvRollFlip = drv.update(bots, true, -1, 0.016f, true, 0.0f, nullptr);
    RA2_CHECK(isFinitePose(drvRollFlip) && drvRollFlip.pos.z > bots[0].pos.z && drvRollFlip.target.z < bots[0].pos.z);
    RA2_CHECK_NEAR(drvRollFlip.up.y, 1.f, 1e-4f);

    bots[0].qx = 0.7071068f; bots[0].qy = 0.f; bots[0].qz = 0.f; bots[0].qw = 0.7071068f;
    const CamPose drvVert = drv.update(bots, true, -1, 0.016f, true, 0.0f, nullptr);
    RA2_CHECK(isFinitePose(drvVert) && drvVert.pos.z > bots[0].pos.z);

    bots[0].qx = 0.f; bots[0].qw = 1.f;
    auto wallAt19 = [](Vec3, Vec3, float) { return 1.9f; };
    const CamPose drvWall = drv.update(bots, true, -1, 0.25f, true, 0.0f, wallAt19);
    RA2_CHECK(isFinitePose(drvWall));
    RA2_CHECK_LE(std::hypot(drvWall.pos.x - bots[0].pos.x, drvWall.pos.z - bots[0].pos.z), 2.5f);
    RA2_CHECK_GE(drvWall.pos.y, 0.28f);

    drv.applyOrbitDrag(450.f, 0.f);
    const CamPose drvOrbit = drv.update(bots, true, -1, 0.016f, true, 0.0f, nullptr);
    drv.resetView();
    const CamPose drvReset = drv.update(bots, true, -1, 0.016f, true, 0.0f, nullptr);
    RA2_CHECK(isFinitePose(drvOrbit) && isFinitePose(drvReset));
    RA2_CHECK_LT(drvOrbit.pos.z, bots[0].pos.z);
    RA2_CHECK_GT(drvReset.pos.z, bots[0].pos.z);
    RA2_CHECK_EQ(drv.userYawOffsetDeg, 0.f);
    RA2_CHECK_EQ(drv.userPitchOffsetDeg, 0.f);
    RA2_CHECK_EQ(drv.userZoomScale, 1.f);

    CinematicDirector cin;
    cin.onHit(0.5f, bots[0].pos, 1, 0, 30.f, false, false);
    cin.onElimination(0.6f, bots[0].pos, 0, false);
    RA2_CHECK(cin.events.empty());
    cin.onHit(1.0f, bots[1].pos, 0, 1, 110.f, false, false);
    const CamPose cin1 = cin.update(bots, 1.0f, 0.016f, true, 0.0f, -5.0f, {}, nullptr);
    RA2_CHECK(isFinitePose(cin1) && cin.focusPrimary == 1 && cin1.pos.y <= 2.2f);

    cin.onHit(2.0f, bots[2].pos, 1, 2, 240.f, true, false);
    const CamPose cinHold = cin.update(bots, 2.0f, 1.0f, true, 0.0f, -5.0f, {}, nullptr);
    RA2_CHECK(isFinitePose(cinHold) && cin.focusPrimary == 1);

    cin.onHit(3.3f, bots[2].pos, 1, 2, 240.f, true, false);
    cin.update(bots, 2.7f, 0.7f, true, 0.0f, -5.0f, {}, nullptr);
    const CamPose cinCut = cin.update(bots, 3.4f, 0.7f, true, 0.0f, -5.0f, {}, nullptr);
    RA2_CHECK(isFinitePose(cinCut) && cin.focusPrimary == 2);
    RA2_CHECK_LE(std::hypot(cinCut.pos.x - bots[2].pos.x, cinCut.pos.z - bots[2].pos.z), 8.5f);
    RA2_CHECK_GE(cinCut.pos.y, 0.28f);

    auto blockPlusZ = [](Vec3, Vec3 dir, float maxDist) { return (dir.z > 0.4f) ? 0.5f : maxDist; };
    cin.requestManualCut();
    const CamPose cinWall = cin.update(bots, 2.3f, 0.1f, true, 0.0f, -5.0f, {}, blockPlusZ);
    RA2_CHECK(isFinitePose(cinWall));
    RA2_CHECK_LE(cinWall.pos.z - bots[cin.focusPrimary].pos.z, cin.shotDist * 0.45f);

    cin.reset();
    bots[0].vel = {1.5f, 0.f, 0.f};
    const CamPose cinQuiet = cin.update(bots, 0.5f, 0.016f, true, 0.0f, -5.0f, {}, nullptr);
    RA2_CHECK(isFinitePose(cinQuiet) &&
              ((cin.focusPrimary == 0 && cin.focusSecondary == 1) ||
               (cin.focusPrimary == 1 && cin.focusSecondary == 0)));

    FreeCameraState freeC;
    freeC.initFromPose({10.f, 5.f, 10.f}, {0.f, 2.f, 0.f});
    const CamPose f0 = freeC.pose();
    const Vec3 expDir = normalize3({-10.f, -3.f, -10.f});
    const Vec3 gotDir = normalize3({f0.target.x - f0.pos.x, f0.target.y - f0.pos.y, f0.target.z - f0.pos.z});
    const float dotDir = expDir.x * gotDir.x + expDir.y * gotDir.y + expDir.z * gotDir.z;
    freeC.applyInput(0.f, 0.f, 40.f, true);
    const CamPose fFly = freeC.pose();
    RA2_CHECK(isFinitePose(f0) && isFinitePose(fFly));
    RA2_CHECK_GT(dotDir, 0.9995f);
    RA2_CHECK_LT(fFly.pos.y, -10.f);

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
    RA2_CHECK(orbUneven.valid && std::fabs(orbUneven.target.x) < 0.1f && orbUneven.dist < 16.f);
    RA2_CHECK(orbTier.valid && std::fabs(orbTier.target.y - 2.0f) < 0.1f && orbTier.dist >= 8.f && orbTier.dist <= 16.f);
    RA2_CHECK(orbRumble.valid && orbRumble.dist >= 16.f && orbRumble.dist <= 28.f);
}

RA2_TEST(ai, brain_and_bindings_unit, Unit) {
    botai::Params po;
    po.useProfile = true; po.profEngage = true; po.profSpinner = true; po.spinRange = 6.0f;
    botai::Brain brOmni("Omni", po);
    botai::Self s;
    s.pos = {0, 0}; s.fwd = {0, -1}; s.inSmartZone = true; s.inverted = true;
    std::vector<botai::Enemy> en = {{1, {0, -3.f}, false, 0.f}};
    botai::Output outOmni;
    for (int k = 0; k < 4; ++k) outOmni = brOmni.step(0.125f, s, en);
    RA2_CHECK(outOmni.spin && outOmni.fire && outOmni.selfRight);

    botai::Params pf;
    pf.useProfile = true; pf.profEngage = true; pf.profWhipper = true; pf.profWhipAnalog = true;
    botai::Brain brFrenzy("Frenzy", pf);
    s.inverted = false;
    bool sawPos = false, sawNeg = false;
    for (int k = 0; k < 16; ++k) {
        const auto of = brFrenzy.step(0.125f, s, en);
        if (of.whipAnalog > 0.5f) sawPos = true;
        if (of.whipAnalog < -0.5f) sawNeg = true;
    }
    RA2_CHECK(sawPos && sawNeg);
}

RA2_TEST(integration, ai_packs, StockAssets) {
    namespace fs = std::filesystem;
    RA2_SKIP_IF(!ctx.env.hasStock(), "Stock AI directory not found");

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

    int stockBinds = 0, dslBinds = 0, starBinds = 0, starProfs = 0;
    {
        const fs::path stockAi = ctx.env.stockRoot / "AI";
        ra2::AiData ai;
        RA2_CHECK(ai.loadTeamsTxt((stockAi / "Teams.txt").string()));
        RA2_CHECK_GE(ai.teams().size(), size_t{15});
        RA2_CHECK(ai.loadBindingsPy((stockAi / "Bindings.py").string()));
        stockBinds = static_cast<int>(ai.liveBindingCount());
        RA2_CHECK_GE(stockBinds, 45);
        ai.loadAiScripts(stockAi.string());

        const auto* lug = ai.bindingFor("", "LugNut");
        const auto* sent = ai.bindingFor("", "Sentinel");
        const auto* box = ai.bindingFor("", "The Boxer");
        const auto* arc = ai.bindingFor("", "Arc Pounder");
        const auto* alarm = ai.bindingFor("anything/custom.bot", "ALARM");
        RA2_REQUIRE(lug && sent && box && arc && alarm);
        RA2_CHECK_NEAR(lug->nose, -1.5707963f, 1e-3f);
        RA2_CHECK(sent->car);
        RA2_REQUIRE_EQ(box->triggers.size(), size_t{2});
        RA2_CHECK_EQ(box->triggers[0], std::string("JabLeft"));
        RA2_CHECK_EQ(box->triggers[1], std::string("JabRight"));
        RA2_CHECK_EQ(arc->ai, std::string("Whipper"));
        RA2_CHECK(arc->invertible && arc->whip == "around" && arc->zone == "swing");
        RA2_CHECK_EQ(alarm->ai, std::string("Poker"));
    }

    std::error_code ec;
    const fs::path dslAi = ctx.env.dslRoot / "AI";
    if (ctx.env.hasDsl() && fs::exists(dslAi / "Bindings.py", ec)) {
        ra2::AiData ai;
        RA2_CHECK(ai.loadTeamsTxt((dslAi / "Teams.txt").string()));
        RA2_CHECK_GE(ai.teams().size(), size_t{21});
        RA2_CHECK(ai.loadBindingsPy((dslAi / "Bindings.py").string()));
        dslBinds = static_cast<int>(ai.liveBindingCount());
        RA2_CHECK_GE(dslBinds, 125);
        ai.loadAiScripts(dslAi.string());

        const auto* grog = ai.bindingFor("", "Grog, the Vengeful");
        const auto* hh = ai.bindingFor("", "Hammerhead Shark");
        const auto* ninja = ai.bindingFor("", "Ninja Assassin");
        const auto* pOmni = ai.profileFor("Omni");
        const auto* pFrenzy = ai.profileFor("Frenzy");
        const auto* pSw = ai.profileFor("SwitchWep");
        const auto* pTop = ai.profileFor("Topknot");
        RA2_REQUIRE(grog && hh && ninja && pOmni && pFrenzy && pSw && pTop);
        RA2_CHECK_NEAR(grog->nose, 2.25f * 3.14159265f, 1e-3f);
        RA2_CHECK(hh->ai == "Rammer" && hh->invertible);
        RA2_REQUIRE(ninja->range.has_value());
        RA2_CHECK_NEAR(*ninja->range, 99.f, 1e-3f);
        RA2_CHECK(pOmni->isSpinner && pOmni->defaultReloadTicks == 3);
        RA2_CHECK(hasZoneRule(pOmni, "weapon", "fire") && hasSrimech(pOmni, "srimech"));
        RA2_CHECK(pFrenzy->isWhipper && pFrenzy->whipChannel == "hammer");
        RA2_CHECK(hasZoneRule(pSw, "primarywep", "primarywep") && hasZoneRule(pSw, "otherwep2", "otherwep2") && hasSrimech(pSw, "srimech"));
        RA2_CHECK(pTop->isWhipper && pTop->whipZone == "whipzone");
        RA2_CHECK(hasZoneRule(pTop, "axef", "firef") && hasZoneRule(pTop, "axer", "firer"));
    }

    const fs::path starAi = ctx.env.starcoreRoot / "AI";
    if (ctx.env.hasStarcore() && fs::exists(starAi / "Bindings.py", ec)) {
        ra2::AiData ai;
        RA2_CHECK(ai.loadTeamsTxt((starAi / "Teams.txt").string()));
        RA2_CHECK_GE(ai.teams().size(), size_t{20});
        RA2_CHECK(ai.loadBindingsPy((starAi / "Bindings.py").string()));
        starBinds = static_cast<int>(ai.liveBindingCount());
        RA2_CHECK_GE(starBinds, 120);
        starProfs = static_cast<int>(ai.loadAiScripts(starAi.string()));
        RA2_CHECK_GE(starProfs, 80);

        const auto* pDual = ai.profileFor("Dual");
        const auto* pFbs = ai.profileFor("FBS");
        const auto* pEco = ai.profileFor("EcoOmni");
        RA2_REQUIRE(pDual && pFbs && pEco);
        RA2_CHECK(hasZoneRule(pDual, "fire1", "fire1") && hasZoneRule(pDual, "fire2", "fire2") && hasSrimech(pDual, "srm"));
        RA2_CHECK(pFbs->isFbs && pFbs->isSpinner);
        RA2_CHECK(pEco->isSpinner && hasZoneRule(pEco, "weapon", "fire") && hasZoneRule(pEco, "weapon2", "fire2") && hasSrimech(pEco, "srimech"));
    }

    ctx.setNote(fmtNote("stock=%d dsl=%d starcore=%d(%d prof)", stockBinds, dslBinds, starBinds, starProfs));
}
