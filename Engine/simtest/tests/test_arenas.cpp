#include "test_harness.hpp"

#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstdint>
#include <filesystem>
#include <string>
#include <unordered_map>
#include <vector>

#include "arena_catalog.hpp"
#include "formats/gmf.hpp"
#include "game/arena_script.hpp"
#include "sim/arena_hulls.hpp"
#include "sim/physics_world.hpp"

using namespace ra2::sim;
using ra2::test::fmtNote;
using ra2::test::iequals;
using ra2::test::toLowerAscii;

RA2_TEST(arena, flextop_and_custom_arenas, StockAssets) {
    namespace fs = std::filesystem;
    const fs::path baseRoot = ctx.env.decompOrStockRoot();
    RA2_SKIP_IF(baseRoot.empty(), "Stock/Decompiled Arenas directory not found");

    auto rotateY = [](Quat4 q) -> V3 {
        return {
            2.f * (q.x * q.y - q.w * q.z),
            1.f - 2.f * (q.x * q.x + q.z * q.z),
            2.f * (q.y * q.z + q.w * q.x)
        };
    };

    float tiltX = 0.f, holeY = 0.f, restUpY = 0.f;
    std::error_code ec;
    const fs::path flexPath = baseRoot / "Arenas" / "flextop" / "flextop.gmf";
    RA2_REQUIRE_MSG(fs::exists(flexPath, ec), "missing flextop.gmf: " << flexPath.string());

    {
        ra2::GmfModel fm = ra2::loadGmfFile(flexPath.string());
        const ra2::GmfBodyTm* floorBody = nullptr;
        const ra2::GmfBodyTm* planeBody = nullptr;
        for (const auto& b : fm.allBodies) {
            if (iequals(b.name, "floor_collision")) floorBody = &b;
            if (iequals(b.name, "Plane01")) planeBody = &b;
        }
        const ra2::GmfObject* floorObj = nullptr;
        for (const auto& o : fm.objects) {
            if ((o.type == 2 || o.type == 24) && iequals(o.name, "floor_collision")) { floorObj = &o; break; }
        }
        RA2_REQUIRE(floorBody && planeBody && floorObj);
        RA2_CHECK_GT(floorBody->mass, 300.f);
        RA2_CHECK(!floorBody->noCollision);
        RA2_CHECK(iequals(floorBody->dispproxy, "floor_display"));
        RA2_CHECK(planeBody->isInfinitePlane);
        RA2_REQUIRE_EQ(fm.pointConstraints.size(), size_t{1});
        RA2_CHECK(iequals(fm.pointConstraints[0].b1, "anchor03"));
        RA2_CHECK(iequals(fm.pointConstraints[0].b2, "floor_collision"));
        RA2_REQUIRE_GE(fm.dashpots.size(), size_t{2});
        RA2_CHECK_EQ(fm.dashpots[0].type, 49);
        RA2_CHECK_NEAR(fm.dashpots[0].strength, 1000.f, 1.f);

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
        RA2_REQUIRE_NE(bid, kInvalidBody);
        RA2_CHECK_GE(pcId, 0);
        RA2_CHECK_GE(hulls.size(), size_t{18});
        RA2_CHECK_NEAR(realMass, floorBody->mass, 5.f);

        for (int k = 0; k < 240; ++k) w.advance(1.f / 240.f);
        const V3 u0 = rotateY(w.orientation(bid));
        const V3 o0 = w.origin(bid);
        RA2_CHECK_GT(u0.y, 0.998f);
        RA2_CHECK_NEAR(o0.y, org0.y, 0.03f);

        const BodyId weight = w.addDynamicBox({0.6f, 0.3f, 0.6f}, {7.5f, 2.0f, 0.f}, 150.f);
        for (int k = 0; k < 480; ++k) w.advance(1.f / 240.f);
        const V3 u1 = rotateY(w.orientation(bid));
        const V3 o1 = w.origin(bid);
        tiltX = u1.x;
        RA2_CHECK_GT(u1.x, 0.08f);
        RA2_CHECK_LT(u1.x, 0.65f);
        RA2_CHECK_GT(u1.y, 0.70f);
        RA2_CHECK_LT(std::hypot(o1.x - org0.x, o1.z - org0.z), 0.3f);

        const BodyId probe = w.addDynamicBox({0.3f, 0.3f, 0.3f}, {0.f, 2.5f, 0.f}, 20.f);
        for (int k = 0; k < 360; ++k) w.advance(1.f / 240.f);
        holeY = w.position(probe).y;
        RA2_CHECK_LT(holeY, 0.0f);

        w.removeBody(weight);
        w.removeBody(probe);
        for (int k = 0; k < 720; ++k) w.advance(1.f / 240.f);
        const V3 u2 = rotateY(w.orientation(bid));
        restUpY = u2.y;
        RA2_CHECK_GT(u2.y, 0.98f);
    }

    std::vector<fs::path> customArenas;
    if (ctx.env.hasDsl()) {
        customArenas.push_back(ctx.env.dslRoot / "Arenas/lowlag/lowlag.gmf");
        customArenas.push_back(ctx.env.dslRoot / "Arenas/BATTLEBOX_2_0/arena.gmf");
        customArenas.push_back(ctx.env.dslRoot / "Arenas/infinity/infinity.gmf");
        customArenas.push_back(ctx.env.dslRoot / "Arenas/batman/batman_arena.gmf");
        customArenas.push_back(ctx.env.dslRoot / "Arenas/robotwarsseries2/robotwarsseries2.gmf");
    }
    if (ctx.env.hasStarcore()) {
        customArenas.push_back(ctx.env.starcoreRoot / "Arenas/lt_testarena/test.gmf");
    }

    int customChecked = 0;
    for (const fs::path& ap : customArenas) {
        if (!fs::exists(ap, ec)) continue;
        ++customChecked;
        const ra2::GmfModel m = ra2::loadGmfFile(ap.string());
        bool hasCol = false;
        for (const auto& b : m.allBodies) {
            if (b.noCollision) continue;
            if (b.isInfinitePlane || !b.geoproxy.empty()) { hasCol = true; break; }
            for (const auto& o : m.objects) {
                if ((o.type == 2 || o.type == 24) && !o.mesh.faces.empty() && iequals(o.name, b.name)) {
                    hasCol = true; break;
                }
            }
            if (hasCol) break;
        }
        if (!hasCol) {
            for (const auto& o : m.objects) {
                if ((o.type == 2 || o.type == 24) && !o.mesh.faces.empty()) { hasCol = true; break; }
            }
        }
        RA2_CHECK_MSG(hasCol, "custom arena yielded no colliders: " << ap.string());
    }

    if (ctx.env.hasDsl() && fs::exists(ctx.env.dslRoot / "Arenas/DSLCaveArena/DSLCaveArena.gmf", ec)) {
        const auto dslArenas = ra2::scanArenaEntries("", ctx.env.dslRoot.string());
        bool hasCaveNew = false, hasCaveOld = false;
        for (const auto& ae : dslArenas) {
            const std::string r = toLowerAscii(ae.rel);
            if (r == "dslcavearena/dslcavearena.gmf" && ae.stockSpawns == 4 && ae.name == "DSL Cave Arena")
                hasCaveNew = true;
            if (r == "dslcavearena/dslcavearenaold.gmf") hasCaveOld = true;
        }
        RA2_CHECK(hasCaveNew);
        RA2_CHECK(!hasCaveOld);
    }

    ctx.setNote(fmtNote("tilt=%.3f hole=%.2fm rest=%.4f custom=%d", tiltX, holeY, restUpY, customChecked));
}

RA2_TEST(arena, hinge_parsing, StockAssets) {
    namespace fs = std::filesystem;
    const fs::path baseRoot = ctx.env.decompOrStockRoot();
    RA2_SKIP_IF(baseRoot.empty(), "Stock/Decompiled Arenas directory not found");
    const fs::path arenas = baseRoot / "Arenas";

    auto findHinge = [](const ra2::GmfModel& m, const std::string& name) -> const ra2::GmfHinge* {
        for (const auto& h : m.hinges) {
            if (h.name == name) return &h;
        }
        return nullptr;
    };

    {
        const auto m = ra2::loadGmfFile((arenas / "half/half.gmf").string());
        const auto* h = findHinge(m, "Hinge01");
        RA2_CHECK_EQ(m.hinges.size(), size_t{1});
        RA2_REQUIRE(h != nullptr);
        RA2_CHECK_EQ(h->b1, std::string("Collision Box"));
        RA2_CHECK_EQ(h->b2, std::string("Hammer"));
        RA2_CHECK(h->isLimited);
        RA2_CHECK_NEAR(h->loLimit(), 0.0f, 0.01f);
        RA2_CHECK_NEAR(h->hiLimit(), 1.632f, 0.01f);
    }
    {
        const auto m = ra2::loadGmfFile((arenas / "compressor/compressor.gmf").string());
        RA2_CHECK_EQ(m.hinges.size(), size_t{4});
        for (const char* nm : {"Hinge01", "Hinge02", "Hinge03", "Hinge04"}) {
            const auto* h = findHinge(m, nm);
            RA2_REQUIRE(h != nullptr);
            RA2_CHECK(h->isLimited);
            RA2_CHECK_NEAR(h->loLimit(), 0.0f, 0.01f);
            RA2_CHECK_NEAR(h->hiLimit(), 0.271f, 0.01f);
        }
    }
    {
        const auto m = ra2::loadGmfFile((arenas / "octagon/octagon.gmf").string());
        const auto* h1 = findHinge(m, "Hinge01");
        const auto* h2 = findHinge(m, "Hinge02");
        const auto* hm1 = findHinge(m, "hammerhinge1");
        const auto* hm2 = findHinge(m, "hammerhinge2");
        RA2_CHECK_EQ(m.hinges.size(), size_t{4});
        RA2_REQUIRE(h1 && h2 && hm1 && hm2);
        RA2_CHECK(h1->isLimited && h2->isLimited && hm1->isLimited && hm2->isLimited);
        RA2_CHECK_NEAR(h1->loLimit(), 0.017f, 0.01f);
        RA2_CHECK_NEAR(h1->hiLimit(), 1.222f, 0.01f);
        RA2_CHECK_NEAR(h2->loLimit(), 0.017f, 0.01f);
        RA2_CHECK_NEAR(h2->hiLimit(), 1.222f, 0.01f);
        RA2_CHECK_NEAR(hm1->loLimit(), 0.0f, 0.01f);
        RA2_CHECK_NEAR(hm1->hiLimit(), 1.920f, 0.01f);
        RA2_CHECK_NEAR(hm2->loLimit(), 0.0f, 0.01f);
        RA2_CHECK_NEAR(hm2->hiLimit(), 1.920f, 0.01f);
    }
    {
        const auto m = ra2::loadGmfFile((arenas / "tabletop/clawtop.gmf").string());
        const auto* h1 = findHinge(m, "Hinge01");
        const auto* h2 = findHinge(m, "Hinge02");
        RA2_CHECK_EQ(m.hinges.size(), size_t{2});
        RA2_REQUIRE(h1 && h2);
        RA2_CHECK(!h1->isLimited && !h2->isLimited);
    }
    {
        const auto m = ra2::loadGmfFile((arenas / "parkinglot/parkinglot.gmf").string());
        const auto* h1 = findHinge(m, "Hinge01");
        const auto* h2 = findHinge(m, "Hinge02");
        RA2_CHECK_EQ(m.hinges.size(), size_t{2});
        RA2_REQUIRE(h1 && h2);
        RA2_CHECK(h1->isLimited && h2->isLimited);
        RA2_CHECK_NEAR(h1->loLimit(), -1.571f, 0.01f);
        RA2_CHECK_NEAR(h1->hiLimit(), 1.571f, 0.01f);
        RA2_CHECK_NEAR(h2->loLimit(), -1.571f, 0.01f);
        RA2_CHECK_NEAR(h2->hiLimit(), 1.571f, 0.01f);
    }

    bool bbChecked = false;
    std::error_code ec;
    const fs::path bbPath = ctx.env.dslRoot / "Arenas/BATTLEBOX_2_0/arena.gmf";
    if (ctx.env.hasDsl() && fs::exists(bbPath, ec)) {
        bbChecked = true;
        const auto m = ra2::loadGmfFile(bbPath.string());
        const auto* sh = findHinge(m, "saw_hinge");
        const auto* ss = findHinge(m, "saws_spin");
        const auto* sp = findHinge(m, "spinner");
        const auto* hm1 = findHinge(m, "hammerhinge1");
        RA2_CHECK_EQ(m.hinges.size(), size_t{20});
        RA2_REQUIRE(sh && ss && sp && hm1);
        RA2_CHECK(!sh->b2.empty() && sh->b2 == ss->b1);
        RA2_CHECK(sh->isLimited && sh->minLimit > sh->maxLimit);
        RA2_CHECK_NEAR(sh->loLimit(), 0.0f, 0.01f);
        RA2_CHECK_NEAR(sh->hiLimit(), 0.70f, 0.01f);
        RA2_CHECK(!ss->isLimited);
    }
    ctx.setNote(fmtNote("bb=%s", bbChecked ? "20" : "skip"));
}

RA2_TEST(arena, hazard_physics_primitives, Unit) {
    auto mkBoxHull = [](float x0, float x1, float y0, float y1, float z0, float z1, float m, int compIdx = -1) {
        PhysicsWorld::HullPart h;
        h.mass = m; h.friction = 0.4f; h.compIndex = compIdx;
        h.xyz = {x0, y0, z0, x1, y0, z0, x1, y1, z0, x0, y1, z0,
                 x0, y0, z1, x1, y0, z1, x1, y1, z1, x0, y1, z1};
        return h;
    };

    bool hamsterChecked = false;
    {
        PhysicsWorld w;
        w.addStaticBox({80.f, 0.5f, 80.f}, {0.f, -3.6f, 0.f});
        ra2::GmfObject drumObj;
        drumObj.type = 2; drumObj.name = "hollow_drum";
        const float R = 3.0f;
        const int kSides = 12;
        constexpr float kPi = 3.14159265359f;
        for (int i = 0; i < kSides; ++i) {
            const float a = (2.f * kPi * i) / kSides;
            drumObj.mesh.verts.push_back({R * std::cos(a), R * std::sin(a), -R});
        }
        for (int i = 0; i < kSides; ++i) {
            const float a = (2.f * kPi * i) / kSides;
            drumObj.mesh.verts.push_back({R * std::cos(a), R * std::sin(a), R});
        }
        drumObj.mesh.verts.push_back({0.f, 0.f, -R});
        drumObj.mesh.verts.push_back({0.f, 0.f, R});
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
        RA2_CHECK_GE(shellHulls.size(), size_t{12});
        RA2_CHECK_LT(bot0.y, -0.5f);
        RA2_CHECK_LT(relDist, R - 0.1f);
        RA2_CHECK_GT(shell1.x - shell0.x, 0.2f);
        RA2_CHECK_GT(rotAng, 0.15f);

        std::error_code ec;
        const auto hamPath = ctx.env.dslRoot / "Arenas/Hamster/test2.gmf";
        if (ctx.env.hasDsl() && std::filesystem::exists(hamPath, ec)) {
            hamsterChecked = true;
            const auto gm = ra2::loadGmfFile(hamPath.string());
            const ra2::GmfObject* ballObj = nullptr;
            const ra2::GmfBodyTm* ballBody = nullptr;
            for (const auto& bt : gm.allBodies) if (bt.name == "ball") { ballBody = &bt; break; }
            for (const auto& o : gm.objects) if (o.name == "ball") { ballObj = &o; break; }
            RA2_REQUIRE(ballObj && ballBody && !ballObj->mesh.verts.empty());
            float minX = 1e9f, maxX = -1e9f, minY = 1e9f, maxY = -1e9f, minZ = 1e9f, maxZ = -1e9f;
            for (const auto& v : ballObj->mesh.verts) {
                const float wx = v.x * ballBody->tm.m[0][0] + v.y * ballBody->tm.m[1][0] + v.z * ballBody->tm.m[2][0] + ballBody->tm.m[3][0];
                const float wy = v.x * ballBody->tm.m[0][1] + v.y * ballBody->tm.m[1][1] + v.z * ballBody->tm.m[2][1] + ballBody->tm.m[3][1];
                const float wz = -(v.x * ballBody->tm.m[0][2] + v.y * ballBody->tm.m[1][2] + v.z * ballBody->tm.m[2][2] + ballBody->tm.m[3][2]);
                minX = std::min(minX, wx); maxX = std::max(maxX, wx);
                minY = std::min(minY, wy); maxY = std::max(maxY, wy);
                minZ = std::min(minZ, wz); maxZ = std::max(maxZ, wz);
            }
            const float cx = 0.5f * (minX + maxX), cy = 0.5f * (minY + maxY), cz = 0.5f * (minZ + maxZ);
            const float ballR = 0.5f * std::max({maxX - minX, maxY - minY, maxZ - minZ});
            PhysicsWorld hw;
            hw.addStaticBox({150.f, 0.5f, 150.f}, {cx, minY - 0.52f, cz});
            const V3 orig{ballBody->tm.m[3][0], ballBody->tm.m[3][1], -ballBody->tm.m[3][2]};
            const auto hHulls = buildDynamicArenaHulls(*ballObj, ballBody->tm, orig, 0.5f, true);
            const BodyId hb = hw.addDynamicArenaBody(hHulls, orig, ballBody->mass, 0.5f, 0.1f);
            const BodyId hBot = hw.addDynamicCompound({mkBoxHull(-0.4f, 0.4f, -0.25f, 0.25f, -0.4f, 0.4f, 40.f, 0)},
                                                      {cx, cy, cz}, 100.f, 0, 0, 40.f);
            for (int i = 0; i < 240; ++i) hw.advance(PhysicsWorld::kStep);
            const V3 bp = hw.position(hBot), hp = hw.position(hb);
            const float ballD = std::sqrt((bp.x - hp.x) * (bp.x - hp.x) + (bp.y - hp.y) * (bp.y - hp.y) + (bp.z - hp.z) * (bp.z - hp.z));
            RA2_CHECK_NE(hb, kInvalidBody);
            RA2_CHECK_GE(hHulls.size(), size_t{8});
            RA2_CHECK_LT(bp.y, cy);
            RA2_CHECK_LT(ballD, ballR);
        }
    }

    // noCollision dynamic body + disabled pair collision
    {
        PhysicsWorld w;
        w.addStaticBox({20.f, 0.5f, 20.f}, {0.f, -0.5f, 0.f});
        w.addStaticBox({1.f, 1.f, 1.f}, {0.f, 1.f, 0.f});
        PhysicsWorld::ArenaBodyOptions ncOpts; ncOpts.noCollision = true;
        const BodyId ncBody = w.addDynamicArenaBody({mkBoxHull(-1.f, 1.f, -0.5f, 0.5f, -1.f, 1.f, 20.f)},
                                                    {0.f, 1.f, 0.f}, 20.f, ncOpts);
        const auto ncHinge = w.addArenaHinge(kInvalidBody, ncBody, {0.f, 1.f, 0.f}, {0.f, 1.f, 0.f}, false);
        w.setArenaHingePower(ncHinge, 4.f, 100.f);
        w.setArenaHingeDirection(ncHinge, 100);
        w.addDynamicBox({0.4f, 0.4f, 0.4f}, {0.f, 1.f, 0.f}, 10.f);
        for (int i = 0; i < 120; ++i) w.advance(PhysicsWorld::kStep);
        for (const auto& ev : w.drainImpacts()) {
            RA2_CHECK(ev.bodyA != ncBody && ev.bodyB != ncBody);
        }
        RA2_CHECK_GT(std::fabs(w.hingeAngle(ncHinge)), 0.5f);

        const BodyId da = w.addDynamicArenaBody({mkBoxHull(-0.5f, 0.5f, -0.5f, 0.5f, -0.5f, 0.5f, 20.f)},
                                                {6.f, 3.0f, 0.f}, 20.f, 0.4f, 0.05f);
        const BodyId db = w.addDynamicArenaBody({mkBoxHull(-0.5f, 0.5f, -0.5f, 0.5f, -0.5f, 0.5f, 20.f)},
                                                {6.f, 1.5f, 0.f}, 20.f, 0.4f, 0.05f);
        w.disableBodyPairCollision(da, db);
        for (int i = 0; i < 480; ++i) w.advance(PhysicsWorld::kStep);
        for (const auto& ev : w.drainImpacts()) {
            RA2_CHECK(!((ev.bodyA == da && ev.bodyB == db) || (ev.bodyA == db && ev.bodyB == da)));
        }
        RA2_CHECK_NEAR(w.position(da).y, 0.5f, 0.05f);
        RA2_CHECK_NEAR(w.position(db).y, 0.5f, 0.05f);
    }

    // setBodyActive & setBodyPinned
    {
        PhysicsWorld w;
        w.addStaticBox({20.f, 0.5f, 20.f}, {0.f, -0.5f, 0.f});
        PhysicsWorld::ArenaBodyOptions sOpts; sOpts.startInactive = true;
        const BodyId bid = w.addDynamicArenaBody({mkBoxHull(-0.5f, 0.5f, -0.5f, 0.5f, -0.5f, 0.5f, 20.f)},
                                                 {0.f, 5.f, 0.f}, 20.f, sOpts);
        for (int i = 0; i < 120; ++i) w.advance(PhysicsWorld::kStep);
        const float ySleep = w.position(bid).y;
        RA2_CHECK(!w.isBodyActive(bid));
        RA2_CHECK_NEAR(ySleep, 5.f, 1e-3f);
        w.setBodyActive(bid, true);
        for (int i = 0; i < 96; ++i) w.advance(PhysicsWorld::kStep);
        const float yAwake = w.position(bid).y;
        RA2_CHECK_LT(yAwake, 4.5f);
        w.setBodyPinned(bid, true);
        for (int i = 0; i < 120; ++i) w.advance(PhysicsWorld::kStep);
        const float yPinned = w.position(bid).y;
        RA2_CHECK_NEAR(yPinned, yAwake, 1e-3f);
        w.setBodyPinned(bid, false);
        for (int i = 0; i < 96; ++i) w.advance(PhysicsWorld::kStep);
        RA2_CHECK_LT(w.position(bid).y, yPinned - 0.5f);
    }

    // Arena Hinge + Chained Dynamic-to-Dynamic Hinge + Torque + Power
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
        RA2_CHECK_NEAR(w.hingeAngle(hArm), 0.f, 0.05f);
        w.setArenaHingeLock(hArm, false);
        for (int i = 0; i < 120; ++i) w.advance(PhysicsWorld::kStep);
        RA2_CHECK_NEAR(w.hingeAngle(hArm), 0.70f, 0.06f);
        RA2_CHECK_GT(std::fabs(w.angularVelocity(saw).x), 5.0f);

        const BodyId td = w.addDynamicArenaBody({mkBoxHull(-1.f, 1.f, -0.1f, 0.1f, -1.f, 1.f, 100.f)},
                                                {10.f, 2.f, 0.f}, 100.f);
        const auto hTd = w.addArenaHinge(kInvalidBody, td, {10.f, 2.f, 0.f}, {0.f, 0.f, 1.f}, true, -1.57f, 1.57f);
        w.applyArenaHingeTorque(hTd, 300.f);
        for (int i = 0; i < 240; ++i) w.advance(PhysicsWorld::kStep);
        RA2_CHECK_GT(std::fabs(w.hingeAngle(hTd)), 0.1f);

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
        for (int i = 0; i < 84; ++i) { wp.advance(PhysicsWorld::kStep); maxBotY = std::max(maxBotY, wp.position(bot).y); }

        const BodyId ham = wp.addDynamicArenaBody({mkBoxHull(0.f, 3.0f, -0.25f, 0.25f, -0.35f, 0.35f, 250.f)},
                                                  {12.f, 0.f, 0.f}, 250.f);
        const auto hHam = wp.addArenaHinge(kInvalidBody, ham, {12.f, 0.f, 0.f}, {0.f, 0.f, 1.f}, true, 0.f, 2.2f);
        wp.setArenaHingePower(hHam, 95.f, 1200.f);
        wp.setArenaHingeDirection(hHam, -100);
        float peakHamVel = 0.f;
        for (int i = 0; i < 60; ++i) { wp.advance(PhysicsWorld::kStep); peakHamVel = std::max(peakHamVel, std::fabs(wp.angularVelocity(ham).z)); }
        RA2_CHECK_GT(maxBotY, startBotY + 0.8f);
        RA2_CHECK_GT(peakHamVel, 10.0f);
    }

    // Arena Prismatic
    {
        PhysicsWorld w;
        const BodyId sp = w.addDynamicArenaBody({mkBoxHull(-0.5f, 0.5f, 0.f, 0.3f, -0.5f, 0.5f, 40.f)},
                                                {0.f, 0.f, 0.f}, 40.f);
        const auto cSp = w.addArenaPrismatic(kInvalidBody, sp, {0.f, 1.f, 0.f}, 0.f, 0.5f, 0.f);
        w.applyArenaPrismaticForce(cSp, 40000.f);
        float maxSp = 0.f;
        for (int i = 0; i < 72; ++i) { w.advance(PhysicsWorld::kStep); maxSp = std::max(maxSp, w.sliderPosition(cSp)); }
        for (int i = 0; i < 192; ++i) w.advance(PhysicsWorld::kStep);
        RA2_CHECK_GE(maxSp, 0.42f);
        RA2_CHECK_LT(w.sliderPosition(cSp), 0.15f);

        const BodyId saw = w.addDynamicArenaBody({mkBoxHull(-0.5f, 0.5f, -0.2f, 0.f, -0.5f, 0.5f, 100.f)},
                                                 {5.f, 0.f, 0.f}, 100.f);
        const auto cSaw = w.addArenaPrismatic(kInvalidBody, saw, {0.f, 1.f, 0.f}, 0.f, 0.36f, 0.f);
        w.setArenaPrismaticPower(cSaw, 2.0f, -2000.f);
        w.setArenaPrismaticDirection(cSaw, 1);
        for (int i = 0; i < 120; ++i) w.advance(PhysicsWorld::kStep);
        RA2_CHECK_GE(w.sliderPosition(cSaw), 0.32f);
        w.setArenaPrismaticDirection(cSaw, -1);
        for (int i = 0; i < 120; ++i) w.advance(PhysicsWorld::kStep);
        RA2_CHECK_LE(w.sliderPosition(cSaw), 0.06f);

        const BodyId step = w.addDynamicArenaBody({mkBoxHull(-1.f, 1.f, -0.2f, 0.f, -1.f, 1.f, 400000.f)},
                                                  {10.f, 10.f, 0.f}, 400000.f);
        const auto cStep = w.addArenaPrismatic(kInvalidBody, step, {0.f, 1.f, 0.f}, 1.f, -30.f, 0.f);
        w.setArenaPrismaticAutoLock(cStep, true);
        w.setArenaPrismaticPower(cStep, 0.002f, 20.f);
        for (int i = 0; i < 120; ++i) w.advance(PhysicsWorld::kStep);
        RA2_CHECK_NEAR(w.sliderPosition(cStep), 0.f, 0.02f);
        w.setArenaPrismaticLock(cStep, false);
        w.setArenaPrismaticDirection(cStep, 1);
        for (int i = 0; i < 120; ++i) w.advance(PhysicsWorld::kStep);
        RA2_CHECK_LT(w.sliderPosition(cStep), -0.5f);

        const BodyId unlim = w.addDynamicArenaBody({mkBoxHull(-0.5f, 0.5f, -0.2f, 0.2f, -0.5f, 0.5f, 20.f)},
                                                   {15.f, 5.f, 0.f}, 20.f);
        (void)w.addArenaPrismatic(kInvalidBody, unlim, {0.f, 1.f, 0.f}, 0.f, 0.f, 1.0f);
        RA2_CHECK_NEAR(w.origin(unlim).y, 6.0f, 0.02f);
        for (int i = 0; i < 240; ++i) w.advance(PhysicsWorld::kStep);
        RA2_CHECK_LT(w.origin(unlim).y, 3.0f);
    }

    // applyBodyWorldForce + raycastBots + setArenaBodySubMaterial
    {
        PhysicsWorld w;
        w.addStaticBox({30.f, 0.5f, 30.f}, {0.f, -0.5f, 0.f});
        const BodyId b = w.addDynamicBox({0.5f, 0.5f, 0.5f}, {0.f, 0.5f, 0.f}, 100.f);
        for (int t = 0; t < 3; ++t) {
            w.applyBodyWorldForce(b, {0.f, 240.f * 100.f, 0.f});
            for (int i = 0; i < 60; ++i) w.advance(PhysicsWorld::kStep);
        }
        RA2_CHECK_GT(w.position(b).y, 1.0f);

        (void)w.addDynamicCompound({mkBoxHull(-0.5f, 0.5f, 0.f, 0.8f, -0.5f, 0.5f, 30.f, 5)},
                                   {0.f, 0.5f, 8.f}, 100.f, 2, 0, 30.f);
        const auto hit1 = w.raycastBots({0.f, 0.9f, 4.f}, {0.f, 0.9f, 12.f});
        w.addStaticBox({2.f, 2.f, 0.2f}, {0.f, 1.f, 6.f});
        const auto hit2 = w.raycastBots({0.f, 0.9f, 4.f}, {0.f, 0.9f, 12.f});
        RA2_CHECK_EQ(hit1.botSlot, 2);
        RA2_CHECK_EQ(hit1.compIndex, 5);
        RA2_CHECK_EQ(hit2.botSlot, -1);

        const BodyId haz = w.addDynamicArenaBody({mkBoxHull(-0.5f, 0.5f, 0.f, 1.f, -0.5f, 0.5f, 100.f)},
                                                 {10.f, 0.f, 0.f}, 100.f);
        w.setBodyPinned(haz, true);
        w.setArenaBodySubMaterial(haz, {true, 1, 0.8f, 42});
        const BodyId striker = w.addDynamicCompound({mkBoxHull(-0.4f, 0.4f, 0.f, 0.6f, -0.4f, 0.4f, 40.f, 0)},
                                                    {6.f, 0.f, 0.f}, 100.f, 0, 0, 40.f);
        w.setLinearVelocity(striker, {8.f, 0.f, 0.f});
        w.drainImpacts();
        for (int i = 0; i < 144; ++i) w.advance(PhysicsWorld::kStep);
        bool subMatOk = false;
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
        RA2_CHECK(subMatOk);
    }

    ctx.setNote(fmtNote("hollow=%s", hamsterChecked ? "ball+synth" : "synth"));
}

RA2_TEST(arena, script_runtime, StockAssets) {
    namespace fs = std::filesystem;
    using namespace ra2::script;

    const fs::path baseRoot = ctx.env.decompOrStockRoot();
    RA2_SKIP_IF(baseRoot.empty(), "Stock/Decompiled Arenas directory not found");
    const std::string stockRoot = baseRoot.string();
    const std::string dslRoot = ctx.env.dslRoot.string();
    std::error_code ec;
    const bool hasDsl = ctx.env.hasDsl() && fs::exists(ctx.env.dslRoot / "Arenas", ec);

    struct TestScriptHost : ArenaScriptHost {
        PhysicsWorld world;
        std::vector<std::string> roots;
        std::unordered_map<std::string, BodyId> bodies;
        std::unordered_map<std::string, PhysicsWorld::ConstraintId> hinges;
        std::unordered_map<std::string, PhysicsWorld::ConstraintId> prims;
        std::unordered_map<std::string, int> zoneCb;
        std::unordered_map<std::string, std::vector<int>> zoneOcc;
        std::string gameType = "DEATHMATCH";
        float elapsed = 0.f;
        int dmgCalls = 0, forceCalls = 0, zapCalls = 0, ptsCalls = 0, lastPts = 0, elimCalls = 0;
        float lastDmg = 0.f;
        V3 botPos[2] = {{0.f, 0.5f, 0.f}, {5.f, 0.5f, 0.f}};

        static std::string lowStr(std::string s) { return toLowerAscii(std::move(s)); }
        std::string resolveAssetPath(const std::string& relPath) const override {
            std::string n = relPath;
            for (char& c : n) if (c == '\\') c = '/';
            std::error_code lec;
            for (const std::string& r : roots) {
                fs::path p1 = fs::path(r) / n;
                if (fs::is_regular_file(p1, lec)) return p1.string();
                fs::path p2 = fs::path(r) / "Arenas" / n;
                if (fs::is_regular_file(p2, lec)) return p2.string();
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
        int registerSoundTag(const std::string& rel) override { return rel.empty() ? -1 : 1; }
        PhysicsWorld::ConstraintId getOrCreateArenaHinge(const std::string& name) override {
            const std::string lk = lowStr(name);
            auto it = hinges.find(lk);
            if (it != hinges.end()) return it->second;
            PhysicsWorld::HullPart p;
            p.mass = 20.f; p.friction = 0.5f;
            p.xyz = {-0.5f,-0.1f,-0.1f, 0.5f,-0.1f,-0.1f, 0.5f,0.1f,-0.1f, -0.5f,0.1f,-0.1f,
                     -0.5f,-0.1f,0.1f, 0.5f,-0.1f,0.1f, 0.5f,0.1f,0.1f, -0.5f,0.1f,0.1f};
            const BodyId b = world.addDynamicArenaBody({p}, {0.f, 3.f, 0.f}, 20.f);
            const auto cid = world.addArenaHinge(kInvalidBody, b, {0.f, 3.f, 0.f}, {0.f, 0.f, 1.f}, true, -1.5f, 1.5f);
            hinges[lk] = cid;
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
        bool raycastBots(V3, V3, int&, int&, V3&) const override { return false; }
        int createSound(const std::string&, bool, V3) override { return 1; }
        void playSound(int) override {}
        void loopSound(int) override {}
        void stopSound(int) override {}
        void removeSound(int) override {}
        void fadeInSound(int, int, int) override {}
        void fadeOutSound(int, int) override {}
        void setSoundVolume(int, int, int) override {}
    };

    int stockOkCnt = 0, stockTotal = 0;
    const char* stockMods[] = {
        "box", "Bridge", "clawtop", "compressor", "electric", "flextop",
        "half", "hilltop", "king", "octagon", "parkinglot", "Skull"
    };
    for (const char* mod : stockMods) {
        ++stockTotal;
        TestScriptHost h; h.roots = {stockRoot};
        ArenaScriptRuntime rt;
        if (!rt.loadModule(&h, mod, true)) {
            RA2_CHECK_MSG(false, "stock script '" << mod << "': " << rt.lastError());
            continue;
        }
        rt.activate(true);
        for (int t = 0; t < 4; ++t) {
            if (!rt.tickNow()) {
                RA2_CHECK_MSG(false, "stock tick '" << mod << "': " << rt.lastError());
                break;
            }
        }
        if (rt.lastError().empty()) ++stockOkCnt;
    }

    int dslOkCnt = 0, dslTotal = 0;
    if (hasDsl) {
        RA2_CHECK_EQ(findArenaScriptModule(dslRoot + "/Arenas/AON2/aon2.gmf", {dslRoot, stockRoot}), std::string("AON2"));
        RA2_CHECK_EQ(findArenaScriptModule(dslRoot + "/Arenas/BATTLEBOX_2_0/arena.gmf", {dslRoot, stockRoot}), std::string("BATTLEBOX_2_0"));
        RA2_CHECK_EQ(findArenaScriptModule(dslRoot + "/Arenas/DSLDrumArena/DSLDrum.gmf", {dslRoot, stockRoot}), std::string("DSLDrumArena"));

        const char* dslMods[] = {
            "AON2", "BATTLEBOX_2_0", "DSLCaveArena", "DSLDrumArena",
            "DSLLavaArena", "DSLobsarena", "bbeans", "bbeans2", "DSLspinner", "small"
        };
        for (const char* mod : dslMods) {
            ++dslTotal;
            TestScriptHost h; h.roots = {dslRoot, stockRoot};
            ArenaScriptRuntime rt;
            if (!rt.loadModule(&h, mod, true)) {
                RA2_CHECK_MSG(false, "dsl script '" << mod << "': " << rt.lastError());
                continue;
            }
            rt.activate(true);
            for (int t = 0; t < 4; ++t) {
                if (!rt.tickNow()) {
                    RA2_CHECK_MSG(false, "dsl tick '" << mod << "': " << rt.lastError());
                    break;
                }
            }
            if (rt.lastError().empty()) ++dslOkCnt;
        }
    }

    // Live box.py
    {
        TestScriptHost h; h.roots = {stockRoot};
        ArenaScriptRuntime rt;
        RA2_REQUIRE(rt.loadModule(&h, "box", true));
        rt.activate(true);
        const auto cSp1 = h.prims["spikes1"];
        const auto cSaw = h.prims["floorsaw"];
        const float ySp0 = h.world.sliderPosition(cSp1);
        const float ySaw0 = h.world.sliderPosition(cSaw);
        rt.sendZoneEvent(1, h.zoneCb["spike_zone1"], 1, true);
        rt.sendZoneEvent(1, h.zoneCb["saw_zone"], 1, true);
        float maxSp = 0.f, maxSaw = 0.f;
        for (int step = 0; step < 180; ++step) {
            h.world.advance(PhysicsWorld::kStep);
            rt.step(PhysicsWorld::kStep);
            maxSp = std::max(maxSp, h.world.sliderPosition(cSp1));
            maxSaw = std::max(maxSaw, h.world.sliderPosition(cSaw));
        }
        const auto spMat = h.world.arenaBodySubMaterial(h.bodies["spikes1"]);
        RA2_CHECK_LT(ySp0, 0.05f);
        RA2_CHECK_GT(maxSp, 0.35f);
        RA2_CHECK_GT(maxSaw - ySaw0, 0.20f);
        RA2_CHECK(spMat.hasOverride);
        RA2_CHECK_NEAR(spMat.damageScale, 0.7f, 0.05f);
    }

    // Live electric.py
    {
        TestScriptHost h; h.roots = {stockRoot};
        ArenaScriptRuntime rt;
        RA2_REQUIRE(rt.loadModule(&h, "electric", true));
        rt.activate(true);
        rt.sendZoneEvent(1, h.zoneCb["center zone"], 1, true);
        rt.sendZoneEvent(1, h.zoneCb["button zone 1"], 1, true);
        for (int t = 0; t < 25; ++t) rt.tickNow();
        RA2_CHECK_GE(h.zapCalls, 1);
        RA2_CHECK_GE(h.dmgCalls, 1);
        RA2_CHECK_GE(h.lastDmg, 24.f);
        RA2_CHECK_GE(h.forceCalls, 1);
    }

    // Live king.py
    {
        TestScriptHost h; h.roots = {stockRoot};
        h.gameType = "KING OF THE HILL";
        h.zoneOcc["kingzone"] = {1};
        ArenaScriptRuntime rt;
        RA2_REQUIRE(rt.loadModule(&h, "king", true));
        rt.activate(true);
        for (int t = 0; t < 10; ++t) rt.tickNow();
        RA2_CHECK_GE(h.ptsCalls, 1);
        RA2_CHECK_GE(h.lastPts, 10);
    }

    // Live octagon.gmf + octagon.py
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
            PhysicsWorld::ArenaBodyOptions opts; opts.friction = b.friction;
            h.bodies[OctHost::lowStr(b.name)] = h.world.addDynamicArenaBody(hulls, org, b.mass, opts);
        }

        ArenaScriptRuntime rt;
        RA2_REQUIRE(rt.loadModule(&h, "octagon", true));
        rt.activate(true);
        const BodyId hell1 = h.bodies["hellraiser1"];
        const float hellY0 = h.world.position(hell1).y;
        const auto cPit1 = h.prims["startblock1"];
        rt.sendZoneEvent(1, h.zoneCb["hellzone1"], 1, true);
        float hellMaxY = hellY0, hellMinY = hellY0;
        for (int step = 0; step < 27 * 240; ++step) {
            h.world.advance(PhysicsWorld::kStep);
            rt.step(PhysicsWorld::kStep);
            const float hy = h.world.position(hell1).y;
            hellMaxY = std::max(hellMaxY, hy);
            hellMinY = std::min(hellMinY, hy);
        }
        const float pitPos = h.world.sliderPosition(cPit1);
        RA2_CHECK_GT(hellMaxY, hellY0 + 0.12f);
        RA2_CHECK_GE(hellMinY, hellY0 - 0.06f);
        RA2_CHECK_LT(pitPos, -0.50f);
    }

    ctx.setNote(fmtNote("stock=%d/%d dsl=%d/%d", stockOkCnt, stockTotal, dslOkCnt, dslTotal));
}
