#include "test_harness.hpp"

#include <algorithm>
#include <atomic>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <string>
#include <vector>

#include "bot_ai.hpp"
#include "game/ai_data.hpp"
#include "annihilator.hpp"
#include "rumble_inspect.hpp"
#include "game/camera_director.hpp"
#include "sim/physics_world.hpp"

using namespace ra2::sim;
using ra2::test::fmtNote;
using ra2::test::ScopedTempDir;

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

    const auto classicPasses = botai::buildRumbleSpawnPasses(1.5f);
    RA2_REQUIRE_EQ(classicPasses.size(), size_t{3});
    RA2_CHECK_NEAR(classicPasses[0].minSpacing, 2.50f, 1e-4f);
    RA2_CHECK_NEAR(classicPasses[0].flatRadius, 1.50f, 1e-4f);
    RA2_CHECK_NEAR(classicPasses[1].minSpacing, 2.15f, 1e-4f);
    RA2_CHECK_NEAR(classicPasses[1].flatRadius, 1.275f, 1e-4f);
    RA2_CHECK_NEAR(classicPasses[2].minSpacing, 1.85f, 1e-4f);
    RA2_CHECK_NEAR(classicPasses[2].flatRadius, 1.08f, 1e-4f);

    const auto wide6Passes = botai::buildRumbleSpawnPasses(6.0f);
    RA2_REQUIRE_EQ(wide6Passes.size(), size_t{2});
    RA2_CHECK_NEAR(wide6Passes[0].minSpacing, 12.0f, 1e-4f);
    RA2_CHECK_NEAR(wide6Passes[0].flatRadius, 6.0f, 1e-4f);
    RA2_CHECK_NEAR(wide6Passes[1].minSpacing, 9.9f, 1e-4f);
    RA2_CHECK_NEAR(wide6Passes[1].flatRadius, 6.0f, 1e-4f);

    const auto wide10Passes = botai::buildRumbleSpawnPasses(10.0f);
    RA2_REQUIRE_EQ(wide10Passes.size(), size_t{2});
    RA2_CHECK_NEAR(wide10Passes[0].minSpacing, 20.0f, 1e-4f);
    RA2_CHECK_NEAR(wide10Passes[0].flatRadius, 10.0f, 1e-4f);
    RA2_CHECK_NEAR(wide10Passes[1].minSpacing, 16.5f, 1e-4f);
    RA2_CHECK_NEAR(wide10Passes[1].flatRadius, 10.0f, 1e-4f);

    std::vector<botai::NavPoint> wideSeed = {{-5.f, 0.f, -5.f}, {5.f, 0.f, -5.f}, {5.f, 0.f, 5.f}, {-5.f, 0.f, 5.f}};
    const size_t stockCount = wideSeed.size();
    const auto widePass1 = bg.computeRumbleSpawns(
        wideSeed, wide6Passes[0].minSpacing, wide6Passes[0].flatRadius,
        [&](float x, float y, float z) {
            return !bw.hasStaticOverlapCylinder({x, y + 0.625f, z}, wide6Passes[0].flatRadius, 0.425f);
        },
        40.f);
    for (size_t i = stockCount; i < widePass1.size(); ++i) {
        for (size_t j = 0; j < i; ++j) {
            RA2_CHECK_GE(std::hypot(widePass1[i].x - widePass1[j].x, widePass1[i].z - widePass1[j].z),
                         12.0f - 1e-3f);
        }
    }
    const auto widePass2 = bg.computeRumbleSpawns(
        widePass1, wide6Passes[1].minSpacing, wide6Passes[1].flatRadius,
        [&](float x, float y, float z) {
            return !bw.hasStaticOverlapCylinder({x, y + 0.625f, z}, wide6Passes[1].flatRadius, 0.425f);
        },
        40.f);
    RA2_CHECK_GT(widePass2.size(), stockCount);
    for (size_t i = stockCount; i < widePass2.size(); ++i) {
        RA2_CHECK_LE(std::fabs(widePass2[i].x), 39.01f);
        RA2_CHECK_LE(std::fabs(widePass2[i].z), 39.01f);
        for (size_t j = 0; j < i; ++j) {
            RA2_CHECK_GE(std::hypot(widePass2[i].x - widePass2[j].x, widePass2[i].z - widePass2[j].z),
                         9.9f - 1e-3f);
        }
    }
    ctx.setNote(fmtNote("total=%zu capped=%zu wide6=%zu upper=%d",
                        spawns.size(), capped.size(), widePass2.size(), hasUpperLayer ? 1 : 0));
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

    // Verify world-space rail shots on stationary bots: displacement, crane rise, and wall clearance.
    cin.reset();
    bots[0].vel = {};
    bots[1].vel = {};
    bots[2].vel = {};
    int railKindsSeen = 0;
    bool seenDolly = false, seenCrane = false, seenFlyby = false, seenBridge = false;
    float cinClock = 1.0f;
    for (int attempt = 0; attempt < 30; ++attempt) {
        cin.requestManualCut();
        const CamPose p0 = cin.update(bots, cinClock, 0.016f, true, 0.0f, -5.0f, {}, nullptr);
        cinClock += 0.016f;
        RA2_CHECK(isFinitePose(p0));
        RA2_CHECK_GE(p0.pos.y, 0.28f);
        if (!cin.shotUsesRail) continue;

        RA2_CHECK_LE(p0.pos.y, 2.2f);
        const auto startKind = cin.shotKind;
        CamPose pCur = p0;
        const int maxSteps = std::max(1, static_cast<int>((cin.shotDuration - 0.15f) / 0.05f));
        for (int step = 0; step < maxSteps; ++step) {
            cinClock += 0.05f;
            pCur = cin.update(bots, cinClock, 0.05f, true, 0.0f, -5.0f, {}, nullptr);
            RA2_CHECK(isFinitePose(pCur));
            RA2_CHECK_GE(pCur.pos.y, 0.28f);
        }
        RA2_CHECK(cin.shotKind == startKind);
        const float disp = std::sqrt((pCur.pos.x - p0.pos.x) * (pCur.pos.x - p0.pos.x) +
                                     (pCur.pos.y - p0.pos.y) * (pCur.pos.y - p0.pos.y) +
                                     (pCur.pos.z - p0.pos.z) * (pCur.pos.z - p0.pos.z));
        RA2_CHECK_GT(disp, 1.5f);

        if (cin.shotKind == CinematicDirector::ShotKind::DollyTrack && !seenDolly) {
            seenDolly = true; ++railKindsSeen;
            const float d0 = std::hypot(p0.pos.x - p0.target.x, p0.pos.z - p0.target.z);
            const float d1 = std::hypot(pCur.pos.x - pCur.target.x, pCur.pos.z - pCur.target.z);
            const float lat = std::hypot(pCur.pos.x - p0.pos.x, pCur.pos.z - p0.pos.z);
            RA2_CHECK(lat > 1.5f || std::fabs(d1 - d0) > 0.3f);
        } else if (cin.shotKind == CinematicDirector::ShotKind::CraneReveal && !seenCrane) {
            seenCrane = true; ++railKindsSeen;
            RA2_CHECK_GT(pCur.pos.y - p0.pos.y, 0.8f);
        } else if (cin.shotKind == CinematicDirector::ShotKind::FlybyPass && !seenFlyby) {
            seenFlyby = true; ++railKindsSeen;
            const float lat = std::hypot(pCur.pos.x - p0.pos.x, pCur.pos.z - p0.pos.z);
            RA2_CHECK_GT(lat, 1.5f);
        } else if (cin.shotKind == CinematicDirector::ShotKind::RackPanBridge && !seenBridge) {
            seenBridge = true; ++railKindsSeen;
        }
    }
    RA2_CHECK_GE(railKindsSeen, 2);

    // Ensure a rail shot with +Z wall blocking stays clear of the wall.
    for (int attempt = 0; attempt < 20; ++attempt) {
        cin.requestManualCut();
        const CamPose pWall = cin.update(bots, cinClock, 0.1f, true, 0.0f, -5.0f, {}, blockPlusZ);
        cinClock += 0.1f;
        RA2_CHECK(isFinitePose(pWall));
        RA2_CHECK_GE(pWall.pos.y, 0.28f);
        if (cin.shotUsesRail) {
            RA2_CHECK_LE(pWall.pos.z - bots[cin.focusPrimary].pos.z, cin.shotDist * 0.45f);
            break;
        }
    }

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

    std::vector<BotKinematics> heliBots = bots;
    BotKinematics farBot{};
    farBot.slot = 3;
    farBot.pos = {45.f, 0.2f, 45.f};
    farBot.loaded = true;
    heliBots.push_back(farBot);

    HelicopterCameraState heli;
    const CamPose h0 = heli.update(heliBots, 0.016f, true, 0.0f, -5.0f, {0.f, 0.25f, 0.f}, 14.f, nullptr);
    RA2_CHECK(isFinitePose(h0));
    RA2_CHECK_GE(h0.pos.y, 8.0f);
    RA2_CHECK_LE(h0.pos.y, 15.0f);
    RA2_CHECK_GE(heli.focusPrimary, 0);
    RA2_CHECK_LE(heli.focusPrimary, 2);
    if (heli.focusPaired) {
        RA2_CHECK_GE(heli.focusSecondary, 0);
        RA2_CHECK_LE(heli.focusSecondary, 2);
    }
    RA2_CHECK_LT(std::hypot(h0.target.x, h0.target.z), 6.f);
    RA2_CHECK_NEAR(h0.fovy, 42.f, 1e-4f);
    RA2_CHECK_NEAR(std::sqrt(h0.up.x * h0.up.x + h0.up.y * h0.up.y + h0.up.z * h0.up.z), 1.f, 1e-4f);
    RA2_CHECK_GT(h0.up.y, 0.f);
    const Vec3 h0Fwd = normalize3({h0.target.x - h0.pos.x, h0.target.y - h0.pos.y, h0.target.z - h0.pos.z});
    RA2_CHECK_NEAR(h0Fwd.x * h0.up.x + h0Fwd.y * h0.up.y + h0Fwd.z * h0.up.z, 0.f, 1e-4f);

    CamPose hPrev = h0, h1 = h0;
    float maxStepJump = 0.f;
    for (int step = 0; step < 100; ++step) {
        h1 = heli.update(heliBots, 0.05f, true, 0.0f, -5.0f, {0.f, 0.25f, 0.f}, 14.f, nullptr);
        RA2_CHECK(isFinitePose(h1));
        RA2_CHECK_GE(h1.pos.y, 8.0f);
        const float jump = std::sqrt((h1.pos.x - hPrev.pos.x) * (h1.pos.x - hPrev.pos.x) +
                                     (h1.pos.y - hPrev.pos.y) * (h1.pos.y - hPrev.pos.y) +
                                     (h1.pos.z - hPrev.pos.z) * (h1.pos.z - hPrev.pos.z));
        maxStepJump = std::max(maxStepJump, jump);
        hPrev = h1;
    }
    RA2_CHECK_GT(std::hypot(h1.pos.x - h0.pos.x, h1.pos.z - h0.pos.z), 2.0f);
    RA2_CHECK_LT(maxStepJump, 0.5f);

    auto ceilingAt8 = [](Vec3, Vec3, float) { return 8.0f; };
    CamPose hCeil = h1;
    for (int step = 0; step < 30; ++step) {
        hCeil = heli.update(heliBots, 0.05f, true, 0.0f, -5.0f, {0.f, 0.25f, 0.f}, 14.f, ceilingAt8);
    }
    RA2_CHECK(isFinitePose(hCeil));
    RA2_CHECK_LT(hCeil.pos.y, 8.5f);
    RA2_CHECK_GE(hCeil.pos.y, 2.5f);

    heli.nextPass();
    const CamPose hNext = heli.update(heliBots, 0.016f, true, 0.0f, -5.0f, {0.f, 0.25f, 0.f}, 14.f, nullptr);
    RA2_CHECK(isFinitePose(hNext));
    RA2_CHECK_GT(std::hypot(hNext.pos.x - h1.pos.x, hNext.pos.z - h1.pos.z), 1.5f);

    heli.setTarget(3);
    CamPose hFar = hNext;
    for (int step = 0; step < 80; ++step) {
        hFar = heli.update(heliBots, 0.05f, true, 0.0f, -5.0f, {0.f, 0.25f, 0.f}, 14.f, nullptr);
    }
    RA2_CHECK(isFinitePose(hFar));
    RA2_CHECK_EQ(heli.focusPrimary, 3);
    RA2_CHECK(!heli.focusPaired);
    RA2_CHECK_LT(std::hypot(hFar.target.x - 45.f, hFar.target.z - 45.f), 1.5f);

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

RA2_TEST(ai, judge_profile_and_bindings, Unit) {
    namespace fs = std::filesystem;
    constexpr float kPi = 3.14159265f;

    // 1. Synthetic unit check for Judge-style binding keys and AI profile detection.
    {
        ScopedTempDir tmp("judgeai");
        const fs::path pyBind = tmp / "Bindings.py";
        {
            std::ofstream f(pyBind);
            f << "list = []\n";
            f << "list.append((\"SynthJudge\",\"Judge\",{'MotorID':45,'StartAngle':-math.pi/2,'Tolerance':math.pi/4,'reload':8,'beta':-64000,'tactic':\"Charge\",'weapons':(46,)}))\n";
        }
        const fs::path pyClass = tmp / "Judge.py";
        {
            std::ofstream f(pyClass);
            f << "class Judge(AI.SuperAI):\n";
            f << "    def __init__(self, **args):\n";
            f << "        self.reloadDelay = 4\n";
            f << "    def Tick(self):\n";
            f << "        if abs(self.GetMotorAngle(self.motor) - self.startangle) > self.tolerance:\n";
            f << "            self.Input(\"Hammer\", 0, -100)\n";
        }
        ra2::AiData ai;
        RA2_REQUIRE(ai.loadBindingsPy(pyBind.string()));
        ai.loadAiScripts(tmp.path().string());
        const auto* pj = ai.profileFor("Judge");
        RA2_REQUIRE(pj != nullptr);
        RA2_CHECK(pj->isJudge);
        RA2_CHECK_EQ(pj->hammerChannel, std::string("hammer"));
        RA2_CHECK_EQ(pj->defaultReloadTicks, 4);
        const auto* b = ai.bindingFor("", "SynthJudge");
        RA2_REQUIRE(b != nullptr);
        RA2_REQUIRE(b->motorId.has_value() && b->startAngle.has_value() && b->tolerance.has_value() && b->betaForce.has_value() && b->reload.has_value());
        RA2_CHECK_EQ(*b->motorId, 45);
        RA2_CHECK_NEAR(*b->startAngle, -kPi * 0.5f, 1e-3f);
        RA2_CHECK_NEAR(*b->tolerance, kPi * 0.25f, 1e-3f);
        RA2_CHECK_EQ(*b->reload, 8);
        RA2_CHECK_NEAR(*b->betaForce, -64000.f, 1e-1f);
        RA2_CHECK_EQ(b->tactic, std::string("Charge"));
    }

    // 2. Live DSL 2.2 Judge.py + all 5 Bindings.py entries.
    const fs::path dsl22Ai = ctx.env.repoRoot / "DSL 2.2 Reference" / "AI";
    int dsl22Checked = 0;
    if (fs::is_regular_file(dsl22Ai / "Bindings.py") && fs::is_regular_file(dsl22Ai / "Judge.py")) {
        ra2::AiData ai;
        RA2_REQUIRE(ai.loadBindingsPy((dsl22Ai / "Bindings.py").string()));
        ai.loadAiScripts(dsl22Ai.string());
        const auto* pj = ai.profileFor("Judge");
        RA2_REQUIRE(pj != nullptr);
        RA2_CHECK(pj->isJudge);
        RA2_CHECK_EQ(pj->hammerChannel, std::string("hammer"));
        RA2_CHECK_EQ(pj->defaultReloadTicks, 4);

        const auto* beta = ai.bindingFor("", "Beta");
        const auto* judge = ai.bindingFor("", "The Judge");
        const auto* ok = ai.bindingFor("", "OverKill");
        const auto* tdd = ai.bindingFor("", "That Darn Dustpan!");
        const auto* fz = ai.bindingFor("", "frenZy");
        RA2_REQUIRE(beta && judge && ok && tdd && fz);

        RA2_CHECK(beta->ai == "Judge" && beta->motorId && *beta->motorId == 1 && beta->reload && *beta->reload == 5);
        RA2_CHECK(beta->startAngle && std::fabs(*beta->startAngle - (-0.6f * kPi)) < 1e-3f);
        RA2_CHECK(beta->betaForce && std::fabs(*beta->betaForce - (-64000.f)) < 1.f);

        RA2_CHECK(judge->ai == "Judge" && judge->motorId && *judge->motorId == 45 && judge->reload && *judge->reload == 8);
        RA2_CHECK(judge->startAngle && std::fabs(*judge->startAngle - (-0.5f * kPi)) < 1e-3f);
        RA2_CHECK_EQ(judge->tactic, std::string("Charge"));

        RA2_CHECK(ok->ai == "Judge" && ok->motorId && *ok->motorId == 6 && ok->reload && *ok->reload == 4 && ok->invertible);
        RA2_CHECK(ok->startAngle && std::fabs(*ok->startAngle - (0.5f * kPi)) < 1e-3f);

        RA2_CHECK(tdd->ai == "Judge" && tdd->motorId && *tdd->motorId == 13 && tdd->reload && *tdd->reload == 32);
        RA2_CHECK(tdd->startAngle && std::fabs(*tdd->startAngle - (0.5f * kPi)) < 1e-3f);

        RA2_CHECK(fz->ai == "Judge" && fz->motorId && *fz->motorId == 5);
        RA2_CHECK(fz->startAngle && std::fabs(*fz->startAngle - (0.6f * kPi)) < 1e-3f);
        dsl22Checked = 5;
    }

    ctx.setNote(fmtNote("unit ok; dsl22 bots=%d", dsl22Checked));
}

RA2_TEST(ai, wide_bot_wall_clearance_and_unhook, Unit) {
    // 1. Flat 18x18 arena with a central pillar wall x in [-1.0, 1.0], z in [-2.5, 2.5].
    botai::NavGrid nav;
    auto rayAll = [](float, float, float, float, float, float) {
        return std::vector<botai::NavHit>{{0.f, 1.f, 0.f, 0.f}};
    };
    auto segHitsPillar = [](float x0, float z0, float x1, float z1) {
        float t0 = 0.f, t1 = 1.f;
        const float dx = x1 - x0, dz = z1 - z0;
        auto clip = [&](float p, float q) {
            if (std::fabs(p) < 1e-6f) return q >= 0.f;
            const float r = q / p;
            if (p < 0.f) { if (r > t1) return false; if (r > t0) t0 = r; }
            else         { if (r < t0) return false; if (r < t1) t1 = r; }
            return true;
        };
        return clip(-dx, x0 - (-1.0f)) && clip(dx, 1.0f - x0) &&
               clip(-dz, z0 - (-2.5f)) && clip(dz, 2.5f - z0);
    };
    auto rayWall = [&](float x0, float, float z0, float x1, float, float z1) {
        return segHitsPillar(x0, z0, x1, z1);
    };
    nav.build(-9.f, 9.f, -1.f, 3.f, -9.f, 9.f, -5.f, {{-5.f, 0.f, 0.f}}, {}, {}, rayAll, rayWall);
    RA2_REQUIRE(!nav.empty());

    auto minClearanceAlong = [&](const std::vector<botai::NavPoint>& path) {
        int minC = 999;
        for (const auto& pt : path) {
            const int ni = nav.findNearestNode(pt.x, pt.y, pt.z);
            if (ni >= 0) minC = std::min(minC, nav.nodes[ni].clearance);
        }
        return minC;
    };
    const auto pNarrow = nav.findPath(-4.5f, 0.f, 0.5f, 4.5f, 0.f, 0.5f, 1);
    const auto pWide = nav.findPath(-4.5f, 0.f, 0.5f, 4.5f, 0.f, 0.5f, 3);
    RA2_REQUIRE(!pNarrow.empty());
    RA2_REQUIRE(!pWide.empty());
    const int minCNarrow = minClearanceAlong(pNarrow);
    const int minCWide = minClearanceAlong(pWide);
    RA2_CHECK_GT(minCWide, minCNarrow);

    // 2. wallEscapeDir next to the left face of the pillar (x ~ -1.3) points in -X (away from wall).
    const int nearWallIdx = nav.findNearestNode(-1.4f, 0.f, 0.f);
    RA2_REQUIRE_GE(nearWallIdx, 0);
    float ex = 0.f, ez = 0.f;
    RA2_REQUIRE(nav.wallEscapeDir(nearWallIdx, ex, ez));
    RA2_CHECK_LT(ex, -0.7f);

    // 3. Wide bot Brain (bodyRadius = 2.4 m) stalled next to the pillar triggers early wall-unhook (< 1.0 s).
    botai::Params bp;
    bp.bodyRadius = 2.4f;
    bp.radius = 0.1f;
    bp.topSpeed = 12.f;
    bp.maxThrottle = 100.f;
    bp.maxTurn = 60.f;
    botai::Brain brain("Omni", bp);
    const std::vector<botai::Enemy> enemies = {{1, {5.f, 0.f}, false, 0.f}};

    botai::Self self;
    self.pos = {-1.4f, 0.f};
    self.fwd = {1.f, 0.f};
    self.speed = 0.05f;
    self.yawRate = 0.05f;
    self.immobileFor = -1.f;
    self.y = 0.f;

    bool unhooked = false;
    float unhookT = -1.f;
    float unhookThrottle = 0.f;
    constexpr float kDt = 1.f / 60.f;
    for (int i = 0; i < 66; ++i) {
        self.time = static_cast<float>(i) * kDt;
        const auto o = brain.step(kDt, self, enemies, {}, &nav);
        if (i >= 10 && o.throttle < -50.f) {
            unhooked = true;
            unhookT = self.time;
            unhookThrottle = o.throttle;
            break;
        }
    }
    RA2_CHECK(unhooked);
    RA2_CHECK_LE(unhookT, 1.15f);
    RA2_CHECK_LT(unhookThrottle, -50.f);
    ctx.setNote(fmtNote("minClr=%d->%d esc=(%.2f,%.2f) unhookT=%.2fs thr=%.0f",
                        minCNarrow, minCWide, ex, ez, unhookT, unhookThrottle));
}

RA2_TEST(ai, flipper2_profile_no_spin_hijack, Unit) {
    namespace fs = std::filesystem;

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

    // 1. Synthetic unit check covering Flipper2 (zone + trigger + spin_range) and Spinner (no zone).
    {
        ScopedTempDir tmp("flipper2ai");
        {
            std::ofstream f(tmp / "Flipper2.py");
            f << "class FlipperEngage(AI.Tactic):\n";
            f << "    pass\n";
            f << "class Flipper2(AI.SuperAI):\n";
            f << "    def __init__(self, **args):\n";
            f << "        self.zone = \"flip\"\n";
            f << "        self.zone2 = \"weapon\"\n";
            f << "        self.trigger = \"Flip\"\n";
            f << "        self.spin_range = 50\n";
            f << "        self.tactics.append(FlipperEngage(self))\n";
            f << "    def Tick(self):\n";
            f << "        if self.botinzone == 1:\n";
            f << "            self.Input(\"Fire\", 0, 1)\n";
            f << "        self.Input(\"Spin\", 0, 100)\n";
            f << "    def InvertHandler(self):\n";
            f << "        if self.UseSrimech == 1:\n";
            f << "            self.Input(\"Srimech\", 0, 1)\n";
            f << "        else:\n";
            f << "            self.Input(self.trigger, 0, 1)\n";
            f << "    def SmartZoneEvent(self, direction, id, robot, chassis):\n";
            f << "        if id == 2:\n";
            f << "            self.botinzone = 1\n";
        }
        {
            std::ofstream f(tmp / "Spinner.py");
            f << "class Spinner(AI.SuperAI):\n";
            f << "    def __init__(self, **args):\n";
            f << "        self.spin_range = 3.0\n";
            f << "        self.trigger = \"Spin\"\n";
        }
        ra2::AiData ai;
        ai.loadAiScripts(tmp.path().string());

        const auto* f2 = ai.profileFor("Flipper2");
        const auto* sp = ai.profileFor("Spinner");
        RA2_REQUIRE(f2 && sp);
        RA2_CHECK_EQ(f2->spinTrigger, std::string("spin"));
        RA2_CHECK(f2->isFlipper && f2->useEngage && f2->isSpinner);
        RA2_CHECK(hasZoneRule(f2, "flip", "flip"));
        RA2_CHECK(hasZoneRule(f2, "weapon", "fire"));
        RA2_CHECK(hasSrimech(f2, "srimech"));
        RA2_CHECK(hasSrimech(f2, "flip"));

        RA2_CHECK(sp->isSpinner);
        RA2_CHECK_EQ(sp->spinTrigger, std::string("spin"));
    }

    // 2. Live DSL 2.2 Flipper2.py + T-Minus binding check.
    const fs::path dsl22Ai = ctx.env.repoRoot / "DSL 2.2 Reference" / "AI";
    int liveChecked = 0;
    if (fs::is_regular_file(dsl22Ai / "Bindings.py") && fs::is_regular_file(dsl22Ai / "Flipper2.py")) {
        ra2::AiData ai;
        RA2_REQUIRE(ai.loadBindingsPy((dsl22Ai / "Bindings.py").string()));
        ai.loadAiScripts(dsl22Ai.string());

        const auto* tminus = ai.bindingFor("", "T-Minus");
        const auto* f2 = ai.profileFor("Flipper2");
        RA2_REQUIRE(tminus && f2);
        RA2_CHECK_EQ(tminus->ai, std::string("Flipper2"));
        RA2_CHECK_EQ(f2->spinTrigger, std::string("spin"));
        RA2_CHECK(f2->isFlipper && f2->useEngage && f2->isSpinner);
        RA2_CHECK(hasZoneRule(f2, "flip", "flip"));
        RA2_CHECK(hasZoneRule(f2, "weapon", "fire"));
        RA2_CHECK(hasSrimech(f2, "srimech"));
        RA2_CHECK(hasSrimech(f2, "flip"));
        liveChecked = 1;
    }
    ctx.setNote(fmtNote("dsl22=%d", liveChecked));
}

RA2_TEST(ai, dsl_irl_ai_profiles_and_fbs, Unit) {
    namespace fs = std::filesystem;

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
    auto hasAlwaysOn = [](const ra2::AiClassProfile* p, const char* ch) {
        return p && std::find(p->alwaysOnChannels.begin(), p->alwaysOnChannels.end(), ch) != p->alwaysOnChannels.end();
    };

    int checkedPacks = 0;

    // 1. Live DSL-IRL 2.6 AI pack checks
    const fs::path irlAi = ctx.env.repoRoot / "DSL-IRL 2.6" / "AI";
    if (fs::is_regular_file(irlAi / "Bindings.py") && fs::is_regular_file(irlAi / "TopPusher.py")) {
        ra2::AiData ai;
        RA2_REQUIRE(ai.loadBindingsPy((irlAi / "Bindings.py").string()));
        ai.loadAiScripts(irlAi.string());

        const auto* tp = ai.profileFor("TopPusher");
        const auto* sw = ai.profileFor("Swarf");
        const auto* hunter = ai.bindingFor("", "Hunter");
        RA2_REQUIRE(tp && sw && hunter);
        // TopPusher inherits Omni (spin_range=3.0), so verify it is NOT polluted by Swarf.py's "hammer" srimech.
        RA2_CHECK(!hasSrimech(tp, "hammer"));
        RA2_CHECK(hasZoneRule(tp, "push", "push"));
        RA2_CHECK_EQ(hunter->tactic, std::string("Charge"));
        RA2_CHECK(sw->isSpinner && hasSrimech(sw, "hammer"));

        const auto* ah = ai.profileFor("Arrowhead");
        RA2_REQUIRE(ah);
        RA2_CHECK(hasZoneRule(ah, "zone1", "fire1"));
        RA2_CHECK(hasZoneRule(ah, "zone2", "fire2"));
        RA2_CHECK(!hasZoneRule(ah, "zone2", "srimech"));
        RA2_CHECK(hasSrimech(ah, "srimech"));
        RA2_CHECK(ah->useEngage && !ah->useCharge);

        const auto* lth = ai.profileFor("LaserGuidedTH");
        const auto* taz = ai.bindingFor("", "Tazbot");
        RA2_REQUIRE(lth && taz);
        RA2_CHECK(lth->isTurret && lth->turretRequiresZone && lth->useEngage && !lth->useCharge);
        RA2_REQUIRE(taz->servoRange.has_value() && taz->turretDelta.has_value());
        RA2_CHECK_NEAR(*taz->servoRange, 4.f, 1e-4f);
        RA2_CHECK_NEAR(*taz->turretDelta, 0.75f, 1e-4f);

        const auto* lv2 = ai.profileFor("LaserGuidedV2");
        RA2_REQUIRE(lv2);
        RA2_CHECK(lv2->isTurret && !lv2->turretRequiresZone && lv2->useEngage && !lv2->useCharge);

        const auto* fbs2 = ai.profileFor("FBS_2");
        const auto* slap = ai.bindingFor("", "Slap Happy");
        RA2_REQUIRE(fbs2 && slap);
        RA2_CHECK(fbs2->isFbs && fbs2->isSpinner && fbs2->useEngage && !fbs2->useCharge);
        RA2_REQUIRE(slap->fbsRange.has_value() && slap->chaseTime.has_value());
        RA2_CHECK_NEAR(*slap->fbsRange, 8.f, 1e-4f);
        RA2_CHECK_NEAR(*slap->chaseTime, 15.f, 1e-4f);

        const auto* drum = ai.profileFor("Drum");
        const auto* vert = ai.profileFor("VertSpinner");
        const auto* invOmni = ai.profileFor("InvertOmni");
        const auto* spinup2 = ai.profileFor("SpinupOmni2");
        const auto* bidir = ai.profileFor("BiDirRam");
        RA2_REQUIRE(drum && vert && invOmni && spinup2 && bidir);
        RA2_CHECK(drum->invertReverseSpin && drum->useEngage && !drum->useCharge);
        RA2_CHECK(vert->invertReverseSpin && vert->useEngage && !vert->useCharge);
        RA2_CHECK(hasSrimech(vert, "sriturn"));
        RA2_CHECK(hasSrimech(invOmni, "driveback"));
        RA2_CHECK(hasSrimech(spinup2, "sridrive"));
        RA2_CHECK(bidir->useCharge && !bidir->useEngage);
        ++checkedPacks;
    }

    // 2. Live DSL 2.2 Reference AI pack checks
    const fs::path dsl22Ai = ctx.env.repoRoot / "DSL 2.2 Reference" / "AI";
    if (fs::is_regular_file(dsl22Ai / "Bindings.py") && fs::is_regular_file(dsl22Ai / "EternalFlame.py")) {
        ra2::AiData ai;
        RA2_REQUIRE(ai.loadBindingsPy((dsl22Ai / "Bindings.py").string()));
        ai.loadAiScripts(dsl22Ai.string());

        const auto* ef = ai.profileFor("EternalFlame");
        const auto* alc = ai.profileFor("AlcoholicStepfather");
        RA2_REQUIRE(ef && alc);
        RA2_CHECK(hasAlwaysOn(ef, "flame"));
        RA2_CHECK(ef->useEngage && !ef->useCharge);
        RA2_CHECK(alc->isTurret && !alc->turretRequiresZone);
        RA2_CHECK(hasAlwaysOn(alc, "literalfire"));
        ++checkedPacks;
    }

    // 3. botai::Brain FBS runtime check (CCW, CW, and out-of-range)
    auto stepBrain = [](botai::Brain& b, float enemyDist) {
        botai::Self s{};
        s.pos = {0.f, 0.f};
        s.fwd = {0.f, 1.f};
        s.time = 1.0f;
        const std::vector<botai::Enemy> enemies = {{1, {0.f, enemyDist}, false, 0.f}};
        return b.step(botai::Brain::kTickInterval, s, enemies);
    };

    botai::Params pCcw;
    pCcw.useProfile = true;
    pCcw.profEngage = true;
    pCcw.profFbs = true;
    pCcw.fbsRange = 12.f;
    pCcw.fbsClockwise = false;
    botai::Brain bCcw("FBS_2", pCcw);
    const auto oCcw = stepBrain(bCcw, 5.f);
    RA2_CHECK_LE(oCcw.turn, -99.f);

    botai::Params pCw = pCcw;
    pCw.fbsClockwise = true;
    botai::Brain bCw("FBS_2", pCw);
    const auto oCw = stepBrain(bCw, 5.f);
    RA2_CHECK_GE(oCw.turn, 99.f);

    botai::Brain bFar("FBS_2", pCcw);
    const auto oFar = stepBrain(bFar, 25.f);
    RA2_CHECK_GT(oFar.turn, -99.f);

    ctx.setNote(fmtNote("packs=%d ccw=%.1f cw=%.1f far=%.1f", checkedPacks, oCcw.turn, oCw.turn, oFar.turn));
}

RA2_TEST(ai, little_metal_friend_grabber_and_srimech, ModAssets) {
    namespace fs = std::filesystem;
    const fs::path rw2004Ai = fs::path(ctx.env.stockRoot).parent_path() / "RA2 RW2004" / "AI";
    const fs::path stockAi = ctx.env.stockRoot / "AI";

    auto hasChan = [](const ra2::AiClassProfile* p, const std::string& ch) {
        return p && std::find(p->grabChannels.begin(), p->grabChannels.end(), ch) != p->grabChannels.end();
    };
    auto hasSrimech = [](const ra2::AiClassProfile* p, const std::string& ch) {
        return p && std::find(p->srimechTriggers.begin(), p->srimechTriggers.end(), ch) != p->srimechTriggers.end();
    };

    int checked = 0;
    if (fs::is_regular_file(rw2004Ai / "Other.py")) {
        ra2::AiData ai;
        ai.loadAiScripts(rw2004Ai.string());
        const auto* lmf = ai.profileFor("LittleMetalFriend");
        RA2_REQUIRE(lmf != nullptr);
        RA2_CHECK(lmf->isGrabber);
        RA2_CHECK(!lmf->isWhipper);
        RA2_CHECK_EQ(lmf->grabZone, std::string("squeeze"));
        RA2_CHECK(hasChan(lmf, "lefthook"));
        RA2_CHECK(hasChan(lmf, "righthook"));
        RA2_CHECK_NEAR(lmf->grabOpenVal, 1.0f, 1e-4f);
        RA2_CHECK_NEAR(lmf->grabCloseVal, -1.0f, 1e-4f);
        RA2_CHECK(lmf->isSpinner);
        RA2_CHECK(hasSrimech(lmf, "srimech"));
        ++checked;
    }
    if (fs::is_regular_file(stockAi / "Other.py")) {
        ra2::AiData ai;
        ai.loadAiScripts(stockAi.string());
        const auto* lmf = ai.profileFor("LittleMetalFriend");
        RA2_REQUIRE(lmf != nullptr);
        RA2_CHECK(lmf->isGrabber);
        RA2_CHECK(!lmf->isWhipper);
        RA2_CHECK_EQ(lmf->grabZone, std::string("squeeze"));
        RA2_CHECK(hasChan(lmf, "lefthook"));
        RA2_CHECK(hasChan(lmf, "righthook"));
        RA2_CHECK_NEAR(lmf->grabOpenVal, 0.0f, 1e-4f);
        RA2_CHECK_NEAR(lmf->grabCloseVal, -1.0f, 1e-4f);
        ++checked;
    }
    RA2_CHECK_GT(checked, 0);
    ctx.setNote(fmtNote("checked=%d", checked));
}

RA2_TEST(game, annihilator_round_progression_and_tiebreaks, Unit) {
    ra2::AnnihilatorState st;
    st.startTournament({true, true, true, true, true, true});
    RA2_CHECK(st.active);
    RA2_CHECK_EQ(st.initialCount, 6);
    RA2_CHECK_EQ(st.activeCount(), 6);
    RA2_CHECK_EQ(st.totalRounds(), 5);
    RA2_CHECK_EQ(st.round, 1);
    RA2_CHECK(!st.isFinalRound());

    // Round 1: knockout (Destroyed) immediately cuts bot 2.
    std::string reason;
    std::vector<ra2::AnnihilatorCompetitorSnap> r1 = {
        {0, "B0", false, 0, 100, 1.0f, 1.0f},
        {1, "B1", false, 0,  50, 0.9f, 0.9f},
        {2, "B2", true,  3,  80, 0.0f, 0.2f},
        {3, "B3", false, 0,  30, 0.8f, 0.8f},
        {4, "B4", false, 0,  10, 0.7f, 0.7f},
        {5, "B5", false, 0,   0, 0.6f, 0.6f},
    };
    int e1 = st.pickEliminatedSlot(r1, false, reason);
    RA2_CHECK_EQ(e1, 2);
    RA2_CHECK_EQ(reason, std::string("Destroyed"));
    RA2_CHECK(st.finishRound(e1, "B2", reason, 80));
    RA2_CHECK(st.roundOver && !st.tournamentOver);
    RA2_CHECK_EQ(st.activeCount(), 5);
    st.beginNextRound();
    RA2_CHECK_EQ(st.round, 2);

    // Round 2: immobilized bot 4 cut.
    std::vector<ra2::AnnihilatorCompetitorSnap> r2 = {
        {0, "B0", false, 0, 40, 1.0f, 1.0f},
        {1, "B1", false, 0, 30, 1.0f, 1.0f},
        {3, "B3", false, 0, 20, 1.0f, 1.0f},
        {4, "B4", true,  1, 90, 0.5f, 0.5f},
        {5, "B5", false, 0, 10, 1.0f, 1.0f},
    };
    int e2 = st.pickEliminatedSlot(r2, false, reason);
    RA2_CHECK_EQ(e2, 4);
    RA2_CHECK_EQ(reason, std::string("Immobilized"));
    RA2_CHECK(st.finishRound(e2, "B4", reason, 90));
    RA2_CHECK_EQ(st.activeCount(), 4);
    st.beginNextRound();
    RA2_CHECK_EQ(st.round, 3);

    // Round 3: simultaneous double knockout picks only the single worst eliminated bot (B3, lower points than B1).
    std::vector<ra2::AnnihilatorCompetitorSnap> r3 = {
        {0, "B0", false, 0, 50, 1.0f, 1.0f},
        {1, "B1", true,  2, 40, 0.5f, 0.5f},
        {3, "B3", true,  3, 15, 0.1f, 0.1f},
        {5, "B5", false, 0, 20, 1.0f, 1.0f},
    };
    int e3 = st.pickEliminatedSlot(r3, false, reason);
    RA2_CHECK_EQ(e3, 3);
    RA2_CHECK_EQ(reason, std::string("Destroyed"));
    RA2_CHECK(st.finishRound(e3, "B3", reason, 15));
    RA2_CHECK_EQ(st.activeCount(), 3);
    st.beginNextRound();
    RA2_CHECK_EQ(st.round, 4);

    // Round 4: clock expires with score tie between B1 and B5 -> lowest chassisHpFrac (B5) cut.
    std::vector<ra2::AnnihilatorCompetitorSnap> r4 = {
        {0, "B0", false, 0, 50, 0.9f, 0.9f},
        {1, "B1", false, 0, 10, 0.8f, 0.8f},
        {5, "B5", false, 0, 10, 0.4f, 0.9f},
    };
    RA2_CHECK_EQ(st.pickEliminatedSlot(r4, false, reason), -1);
    int e4 = st.pickEliminatedSlot(r4, true, reason);
    RA2_CHECK_EQ(e4, 5);
    RA2_CHECK_EQ(reason, std::string("Lowest Score (Time Up)"));
    RA2_CHECK(st.finishRound(e4, "B5", reason, 10));
    RA2_CHECK_EQ(st.activeCount(), 2);
    st.beginNextRound();
    RA2_CHECK_EQ(st.round, 5);
    RA2_CHECK(st.isFinalRound());

    // Round 5 (Final): tie on points & chassis HP -> lowest totalHpFrac (B1) cut on timeout -> B0 Champion!
    std::vector<ra2::AnnihilatorCompetitorSnap> r5 = {
        {0, "B0", false, 0, 25, 0.5f, 0.8f},
        {1, "B1", false, 0, 25, 0.5f, 0.3f},
    };
    int e5 = st.pickEliminatedSlot(r5, true, reason);
    RA2_CHECK_EQ(e5, 1);
    RA2_CHECK(st.finishRound(e5, "B1", reason, 25));
    RA2_CHECK(st.tournamentOver);
    RA2_CHECK_EQ(st.championSlot, 0);
    RA2_CHECK_EQ(st.activeCount(), 1);
    RA2_CHECK_EQ(st.elimHistory.size(), size_t{5});
}

RA2_TEST(game, rumble_bot_inspector_helpers, Unit) {
    // 1. pickRumbleBotScreenFallback: nearest in radius, ignores behind-camera, breaks near-ties by depth.
    const std::vector<ra2::RumblePickCandidate> cands = {
        {0, 100.f, 100.f, -2.0f},  // behind camera (ignored)
        {1, 100.f, 100.f, 15.0f},  // exact match, farther
        {2, 101.f, 100.f,  8.0f},  // within 4 px^2 tie tolerance, closer -> wins
        {3, 140.f, 100.f,  3.0f},  // outside 28px radius
    };
    RA2_CHECK_EQ(ra2::pickRumbleBotScreenFallback(100.f, 100.f, cands, 28.f), 2);
    RA2_CHECK_EQ(ra2::pickRumbleBotScreenFallback(140.f, 100.f, cands, 28.f), 3);
    RA2_CHECK_EQ(ra2::pickRumbleBotScreenFallback(200.f, 200.f, cands, 28.f), -1);
    RA2_CHECK_EQ(ra2::pickRumbleBotScreenFallback(100.f, 100.f, {{0, 100.f, 100.f, -1.f}}, 28.f), -1);

    // 2. computeRumbleBotRank: score desc, alive beats elim on tie, unloaded excluded.
    const std::vector<int> scores   = {50, 100, 100, 20, 999};
    const std::vector<bool> elim    = {false, true, false, false, false};
    const std::vector<bool> loaded  = {true, true, true, true, false};
    const auto r2 = ra2::computeRumbleBotRank(2, scores, elim, loaded);
    const auto r1 = ra2::computeRumbleBotRank(1, scores, elim, loaded);
    const auto r0 = ra2::computeRumbleBotRank(0, scores, elim, loaded);
    const auto r4 = ra2::computeRumbleBotRank(4, scores, elim, loaded);
    RA2_CHECK_EQ(r2.total, 4);
    RA2_CHECK_EQ(r2.rank, 1);  // alive 100 beats elim 100
    RA2_CHECK_EQ(r1.rank, 2);
    RA2_CHECK_EQ(r0.rank, 3);
    RA2_CHECK_EQ(r4.rank, 0);  // unloaded

    // 3. countIntactComponents: skips chassis and zero-HP undamageable entries, counts detachState == 0.
    ra2::combat::BotCombatState combat;
    ra2::combat::CompCombatState ch{}; ch.isChassis = true; ch.maxHp = 1000.f; ch.detachState = 0;
    ra2::combat::CompCombatState p1{}; p1.maxHp = 400.f; p1.detachState = 0;
    ra2::combat::CompCombatState p2{}; p2.maxHp = 400.f; p2.detachState = 1;
    ra2::combat::CompCombatState p3{}; p3.maxHp = 0.f; p3.damageable = false; p3.detachState = 0;
    ra2::combat::CompCombatState p4{}; p4.maxHp = 200.f; p4.detachState = 0;
    combat.comps = {ch, p1, p2, p3, p4};
    const auto cnt = ra2::countIntactComponents(combat);
    RA2_CHECK_EQ(cnt.intact, 2);
    RA2_CHECK_EQ(cnt.total, 3);
}

RA2_TEST(ai, omni_multizone_extracts_all_weapon_zones, ModAssets) {
    namespace fs = std::filesystem;
    std::error_code ec;
    const fs::path rwAi = ctx.env.repoRoot / "RA2 RW2004" / "AI";
    RA2_SKIP_IF(!fs::is_regular_file(rwAi / "OmniMultiZone.py", ec), "RA2 RW2004/AI/OmniMultiZone.py not found");

    ra2::AiData ai;
    ai.loadAiScripts(rwAi.string());
    if (fs::is_regular_file(rwAi / "Bindings.py", ec)) {
        ai.loadBindingsPy((rwAi / "Bindings.py").string());
        const auto* bs = ai.bindingForName("Body Splash");
        const auto* arn = ai.bindingForName("Arnold A. Terminegger");
        RA2_REQUIRE(bs != nullptr && arn != nullptr);
        RA2_CHECK_EQ(bs->ai, std::string("OmniMultiZone"));
        RA2_CHECK_EQ(arn->ai, std::string("OmniMultiZone"));
    }

    const auto* omz = ai.profileFor("OmniMultiZone");
    RA2_REQUIRE(omz != nullptr);
    auto hasRule = [&](const char* zone, const char* trig) {
        for (const auto& zr : omz->zoneRules) {
            if (zr.zone == zone) {
                for (const auto& t : zr.triggers) {
                    if (t == trig) return true;
                }
            }
        }
        return false;
    };
    RA2_CHECK(hasRule("weapon", "fire"));
    RA2_CHECK(hasRule("weapon1", "fire1"));
    RA2_CHECK(hasRule("weapon2", "fire2"));
    RA2_CHECK(hasRule("weapon3", "fire3"));
    RA2_CHECK(hasRule("weapon4", "fire4"));
    RA2_CHECK(std::find(omz->srimechTriggers.begin(), omz->srimechTriggers.end(), std::string("srimech")) != omz->srimechTriggers.end());
    ctx.setNote(fmtNote("zoneRules=%zu", omz->zoneRules.size()));
}

RA2_TEST(ai, anti_circle_dance_intercept_and_orbit_break, Unit) {
    // 1. Two symmetric Engage bots starting 3.5 m apart facing perpendicular (classic circle-dance setup)
    //    must pivot/intercept and collide within 5.0 s under realistic tank-drive kinematics.
    botai::Params bp;
    bp.useProfile = true;
    bp.profEngage = true;
    bp.radius = 1.0f;
    bp.maxTurn = 60.f;
    bp.maxTurnSpeed = 2.5f;
    bp.topSpeed = 8.0f;
    bp.maxThrottle = 100.f;

    botai::Brain bA("Engage", bp);
    botai::Brain bB("Engage", bp);
    bA.setTickPhase(0.0f);
    bB.setTickPhase(0.0625f);

    struct Kin { float x, z, yaw, speed, yawRate; };
    Kin a{-1.75f, 0.f, 0.f, 0.f, 0.f};
    Kin b{ 1.75f, 0.f, 3.14159265f, 0.f, 0.f};
    const float dt = 1.f / 60.f;
    float minDist = 999.f;
    float hitTime = -1.f;
    for (int step = 0; step < 300; ++step) {
        const float t = step * dt;
        const float afx = std::sin(a.yaw), afz = std::cos(a.yaw);
        const float bfx = std::sin(b.yaw), bfz = std::cos(b.yaw);
        botai::Self sa{{a.x, a.z}, {afx, afz}, a.speed, a.yawRate, t, -1.f, false, false, 0.f};
        botai::Self sb{{b.x, b.z}, {bfx, bfz}, b.speed, b.yawRate, t, -1.f, false, false, 0.f};
        const botai::Enemy ea{1, {b.x, b.z}, false, 0.f, {bfx * b.speed, bfz * b.speed}};
        const botai::Enemy eb{0, {a.x, a.z}, false, 0.f, {afx * a.speed, afz * a.speed}};
        const botai::Output oa = bA.step(dt, sa, {ea});
        const botai::Output ob = bB.step(dt, sb, {eb});

        auto adv = [&](Kin& k, const botai::Output& o) {
            const float th = o.throttle / 100.f;
            const float tr = o.turn / 100.f;
            // Tank-drive coupling: forward throttle trims available turn rate.
            const float effTurnRate = 2.6f * (1.f - 0.55f * std::fabs(th));
            k.yawRate = tr * effTurnRate;
            k.yaw += k.yawRate * dt;
            const float targetV = th * bp.topSpeed;
            k.speed += (targetV - k.speed) * std::min(1.f, dt * 4.5f);
            k.x += std::sin(k.yaw) * k.speed * dt;
            k.z += std::cos(k.yaw) * k.speed * dt;
        };
        adv(a, oa);
        adv(b, ob);
        const float d = std::hypot(a.x - b.x, a.z - b.z);
        if (d < minDist) minDist = d;
        if (d < 1.25f) { hitTime = t; break; }
    }
    RA2_CHECK_LT(minDist, 1.25f);
    RA2_CHECK_GE(hitTime, 0.f);

    // 2. Velocity lead steers ahead of a laterally-moving opponent, and rejects leading into a hazard.
    {
        botai::Brain brLead("Engage", bp);
        botai::Self s{{0.f, 0.f}, {1.f, 0.f}, 2.f, 0.f, 0.f, -1.f, false, false, 0.f};
        // Enemy directly ahead at +X with strong +Z lateral velocity -> lead pulls turn toward +Z.
        const botai::Enemy eMove{1, {5.f, 0.f}, false, 0.f, {0.f, 5.f}};
        botai::Output oLead{};
        for (int k = 0; k < 4; ++k) oLead = brLead.step(0.125f, s, {eMove});
        const float leadHeading = std::atan2(0.f * 5.f - 1.f * 0.f, 1.f * 5.f + 0.f * 0.f);
        // With fwd=(1,0), positive Z is negative headingTo angle -> negative turn command.
        (void)leadHeading;
        RA2_CHECK_LT(oLead.turn, -15.f);

        // Place a hazard box right over the lead area (x in [4, 7], z in [0.5, 4]) -> lead must be rejected.
        botai::Brain brHaz("Engage", bp);
        const std::vector<botai::HazardZone> hz = {{{4.f, 0.5f}, {7.f, 4.f}}};
        botai::Output oHaz{};
        for (int k = 0; k < 4; ++k) oHaz = brHaz.step(0.125f, s, {eMove}, hz);
        RA2_CHECK_GT(oHaz.turn, oLead.turn + 10.f);
    }

    // 3. No integer truncation on small headings: 15 deg (0.26 rad) error produces |turn| >= 18.
    {
        botai::Brain brSmall("Engage", bp);
        const float err = 0.26f;
        botai::Self s{{0.f, 0.f}, {1.f, 0.f}, 0.f, 0.f, 0.f, -1.f, false, false, 0.f};
        const botai::Enemy eSmall{1, {5.f * std::cos(err), 5.f * std::sin(err)}, false, 0.f, {0.f, 0.f}};
        botai::Output oSmall{};
        for (int k = 0; k < 2; ++k) oSmall = brSmall.step(0.125f, s, {eSmall});
        RA2_CHECK_GE(std::fabs(oSmall.turn), 18.f);
    }

    ctx.setNote(fmtNote("duelHit=%.2fs minD=%.2f", hitTime, minDist));
}
