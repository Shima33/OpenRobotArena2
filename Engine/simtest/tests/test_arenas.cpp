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

RA2_TEST(arena, dsl_rigidbody_instancing_and_stock_parity, StockAssets) {
    namespace fs = std::filesystem;
    const fs::path baseRoot = ctx.env.decompOrStockRoot();
    RA2_SKIP_IF(baseRoot.empty(), "Stock/Decompiled Arenas directory not found");

    auto countByName = [](const ra2::GmfModel& m, const std::vector<ra2::GmfVisualInstance>& vis, const char* name) {
        int n = 0;
        for (const auto& v : vis) {
            if (iequals(m.objects[v.objectIndex].name, name)) ++n;
        }
        return n;
    };

    // 1. Stock flextop.gmf: floor_display children attach to floor_collision, main_display children attach to anchor03.
    {
        std::error_code ec;
        const fs::path p = baseRoot / "Arenas" / "flextop" / "flextop.gmf";
        if (fs::exists(p, ec)) {
            const auto m = ra2::loadGmfFile(p.string());
            const auto vis = ra2::resolveArenaVisualInstances(m);
            RA2_CHECK_EQ(countByName(m, vis, "floor_collision"), 0);
            bool sawFloorChild = false, sawMainChild = false;
            for (const auto& v : vis) {
                const auto& o = m.objects[v.objectIndex];
                if (v.bodyIndex >= 0) {
                    const auto& b = m.allBodies[v.bodyIndex];
                    if (iequals(o.name, "floor") && iequals(b.name, "floor_collision")) sawFloorChild = true;
                    if (iequals(o.name, "Box05") && iequals(b.name, "anchor03")) sawMainChild = true;
                }
            }
            RA2_CHECK(sawFloorChild);
            RA2_CHECK(sawMainChild);
        }
    }

    // 2. Stock half.gmf: dummy Arena (0 faces) skipped; child Arena (147 faces) lands at ~0,0,0; invisible zones emit 0 visuals.
    {
        std::error_code ec;
        const fs::path p = baseRoot / "Arenas" / "half" / "half.gmf";
        if (fs::exists(p, ec)) {
            const auto m = ra2::loadGmfFile(p.string());
            const auto vis = ra2::resolveArenaVisualInstances(m);
            RA2_CHECK_EQ(countByName(m, vis, "Spike1_Zone"), 0);
            RA2_CHECK_EQ(countByName(m, vis, "Hammer Zone"), 0);
            int arenaMeshCount = 0;
            for (const auto& v : vis) {
                const auto& o = m.objects[v.objectIndex];
                if (iequals(o.name, "Arena")) {
                    ++arenaMeshCount;
                    RA2_CHECK_NEAR(v.worldTm.m[3][0], 0.f, 0.05f);
                    RA2_CHECK_NEAR(v.worldTm.m[3][1], 0.f, 0.05f);
                    RA2_CHECK_NEAR(v.worldTm.m[3][2], 0.f, 0.05f);
                }
            }
            RA2_CHECK_EQ(arenaMeshCount, 1);
        }
    }

    // 3. DSL 2.1 instanced arenas (bbeans, bbeans2, electric2, DSLObsArena)
    int dslChecked = 0;
    if (ctx.env.hasDsl()) {
        std::error_code ec;
        const fs::path bb1 = ctx.env.dslRoot / "Arenas" / "bbeans" / "bbeans.gmf";
        if (fs::exists(bb1, ec)) {
            const auto m = ra2::loadGmfFile(bb1.string());
            const auto vis = ra2::resolveArenaVisualInstances(m);
            RA2_CHECK_EQ(countByName(m, vis, "fence"), 4);
            RA2_CHECK_EQ(countByName(m, vis, "fencecorner"), 4);
            RA2_CHECK_EQ(countByName(m, vis, "outerfloor"), 4);
            RA2_CHECK_EQ(countByName(m, vis, "lexan"), 4);
            RA2_CHECK_EQ(countByName(m, vis, "audience"), 4);
            RA2_CHECK_EQ(countByName(m, vis, "floor"), 1);
            RA2_CHECK_EQ(countByName(m, vis, "ceiling"), 1);
            for (const auto& v : vis) {
                const auto& nm = m.objects[v.objectIndex].name;
                if (iequals(nm, "floor") || iequals(nm, "fence") || iequals(nm, "bladewall")) {
                    RA2_CHECK_NEAR(v.worldTm.m[3][1], -2.0f, 0.05f);
                } else if (iequals(nm, "ceiling")) {
                    RA2_CHECK_NEAR(v.worldTm.m[3][1], 8.0f, 0.05f);
                } else if (iequals(nm, "blade")) {
                    RA2_CHECK_NEAR(v.worldTm.m[3][1], -1.65f, 0.05f);
                }
            }
            ++dslChecked;
        }
        const fs::path bb2 = ctx.env.dslRoot / "Arenas" / "bbeans" / "bbeans2.gmf";
        if (fs::exists(bb2, ec)) {
            const auto m = ra2::loadGmfFile(bb2.string());
            const auto vis = ra2::resolveArenaVisualInstances(m);
            RA2_CHECK_EQ(countByName(m, vis, "flippit"), 4);
            RA2_CHECK_EQ(countByName(m, vis, "floor"), 1);
            RA2_CHECK_EQ(countByName(m, vis, "fence"), 4);
            RA2_CHECK_EQ(countByName(m, vis, "fencecorner"), 4);
            RA2_CHECK_EQ(countByName(m, vis, "lexan"), 4);
            RA2_CHECK_EQ(countByName(m, vis, "audience"), 4);
            RA2_CHECK_EQ(countByName(m, vis, "neflipper"), 1);
            RA2_CHECK_EQ(countByName(m, vis, "seflipper"), 1);
            RA2_CHECK_EQ(countByName(m, vis, "swflipper"), 1);
            RA2_CHECK_EQ(countByName(m, vis, "nwflipper"), 1);
            for (const auto& v : vis) {
                const auto& nm = m.objects[v.objectIndex].name;
                if (iequals(nm, "flippit") || iequals(nm, "floor")) {
                    RA2_CHECK_NEAR(v.worldTm.m[3][1], -2.0f, 0.05f);
                }
            }
            ++dslChecked;
        }
        const fs::path el2 = ctx.env.dslRoot / "Arenas" / "electric2" / "electric2.gmf";
        if (fs::exists(el2, ec)) {
            const auto m = ra2::loadGmfFile(el2.string());
            const auto vis = ra2::resolveArenaVisualInstances(m);
            RA2_CHECK_EQ(countByName(m, vis, "plate"), 9);
            for (const auto& v : vis) {
                if (iequals(m.objects[v.objectIndex].name, "plate")) {
                    RA2_CHECK_NEAR(v.worldTm.m[3][1], -2.0f, 0.05f);
                }
            }
            ++dslChecked;
        }
        const fs::path obs = ctx.env.dslRoot / "Arenas" / "DSLObsArena" / "obsarena.gmf";
        if (fs::exists(obs, ec)) {
            const auto m = ra2::loadGmfFile(obs.string());
            const auto vis = ra2::resolveArenaVisualInstances(m);
            std::set<int> brickBodies;
            for (const auto& v : vis) {
                if (iequals(m.objects[v.objectIndex].name, "brick_display")) {
                    brickBodies.insert(v.bodyIndex);
                }
            }
            RA2_CHECK_EQ(brickBodies.size(), size_t{56});
            ++dslChecked;
        }
    }
    ctx.setNote(fmtNote("dsl=%d", dslChecked));
}

RA2_TEST(arena, bbeans2_xtra_lights_and_flippers, StockAssets) {
    namespace fs = std::filesystem;
    using namespace ra2::script;

    std::error_code ec;
    const fs::path bb2Path = ctx.env.dslRoot / "Arenas" / "bbeans" / "bbeans2.gmf";
    const fs::path redPath = ctx.env.dslRoot / "Arenas" / "bbeans" / "redlights.gmf";
    const fs::path greenPath = ctx.env.dslRoot / "Arenas" / "bbeans" / "greenlights.gmf";
    RA2_SKIP_IF(!ctx.env.hasDsl() || !fs::exists(bb2Path, ec) ||
                !fs::exists(redPath, ec) || !fs::exists(greenPath, ec),
                "DSL 2.1 bbeans2 assets not found");

    // 1. Verify redlights.gmf / greenlights.gmf instance to 4 corners at (+-11.05, 0, +-11.05).
    for (const fs::path& lp : {redPath, greenPath}) {
        const auto lm = ra2::loadGmfFile(lp.string());
        const auto vis = ra2::resolveArenaVisualInstances(lm);
        RA2_CHECK_EQ(vis.size(), size_t{4});
        for (const auto& v : vis) {
            RA2_CHECK_NEAR(std::fabs(v.worldTm.m[3][0]), 11.05f, 0.05f);
            RA2_CHECK_NEAR(v.worldTm.m[3][1], 0.0f, 0.05f);
            RA2_CHECK_NEAR(std::fabs(v.worldTm.m[3][2]), 11.05f, 0.05f);
        }
    }

    // 2. Verify bbeans2.py AddXtra/RemoveXtra sequence & Hinge02 (neflipper) activation past tick 329.
    const auto gm = ra2::loadGmfFile(bb2Path.string());
    struct XtraRec { std::string tagLow; std::string pathLow; };
    struct Bb2Host final : ArenaScriptHost {
        PhysicsWorld world;
        std::vector<std::string> roots;
        std::unordered_map<std::string, BodyId> bodies;
        std::unordered_map<std::string, PhysicsWorld::ConstraintId> hinges;
        std::unordered_map<std::string, ra2::GmfHinge> hingeDefs;
        std::unordered_map<std::string, ra2::Mat4> bodyTms;
        std::vector<XtraRec> activeXtras;
        V3 bot6Ra2{0.f, -1.8f, 0.f};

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
            if (auto it = hinges.find(lk); it != hinges.end()) return it->second;
            auto dit = hingeDefs.find(lk);
            if (dit == hingeDefs.end()) return -1;
            const auto& hg = dit->second;
            const BodyId ba = findArenaBody(hg.b1);
            const BodyId bb = findArenaBody(hg.b2);
            if (bb == kInvalidBody) return -1;
            bool negAxisB = false;
            if (auto tit = bodyTms.find(lowStr(hg.b2)); tit != bodyTms.end()) {
                const auto& tm = tit->second;
                const float bx = hg.axis.x * tm.m[0][0] + hg.axis.y * tm.m[0][1] + hg.axis.z * tm.m[0][2];
                const float by = hg.axis.x * tm.m[1][0] + hg.axis.y * tm.m[1][1] + hg.axis.z * tm.m[1][2];
                const float bz = hg.axis.x * tm.m[2][0] + hg.axis.y * tm.m[2][1] + hg.axis.z * tm.m[2][2];
                negAxisB = (bx < -0.5f || by < -0.5f || bz < -0.5f);
            }
            const auto cid = world.addArenaHinge(
                ba, bb,
                ra2PointToPhys({hg.point.x, hg.point.y, hg.point.z}),
                ra2AxisToPhys({hg.axis.x, hg.axis.y, hg.axis.z}),
                hg.isLimited, hg.loLimit(), hg.hiLimit(), hg.friction, negAxisB);
            hinges[lk] = cid;
            return cid;
        }
        PhysicsWorld::ConstraintId createArenaPrismatic(
            const std::string&, const std::string&, V3, float, float, float) override { return -1; }
        void setHingePower(PhysicsWorld::ConstraintId c, float v, float g) override { world.setArenaHingePower(c, v, g); }
        void setHingeDirection(PhysicsWorld::ConstraintId c, int d) override { world.setArenaHingeDirection(c, d); }
        void setHingeLock(PhysicsWorld::ConstraintId c, bool l) override { world.setArenaHingeLock(c, l); }
        void setHingeAutoLocks(PhysicsWorld::ConstraintId c, bool mn, bool mx) override { world.setArenaHingeAutoLocks(c, mn, mx); }
        void setHingeLimits(PhysicsWorld::ConstraintId c, float lo, float hi) override { world.setArenaHingeLimits(c, lo, hi); }
        void applyHingeTorque(PhysicsWorld::ConstraintId c, float t) override { world.applyArenaHingeTorque(c, t); }
        void setPrismaticPower(PhysicsWorld::ConstraintId, float, float) override {}
        void setPrismaticDirection(PhysicsWorld::ConstraintId, int) override {}
        void setPrismaticLock(PhysicsWorld::ConstraintId, bool) override {}
        void setPrismaticAutoLock(PhysicsWorld::ConstraintId, bool) override {}
        void applyPrismaticForce(PhysicsWorld::ConstraintId, float) override {}
        void registerZoneCallback(const std::string&, int) override {}
        std::vector<int> getRobotsInZone(const std::string&) const override { return {}; }
        void addArenaXtra(const std::string& tag, const std::string& gmfRelPath,
                          const std::string&, const std::string&) override {
            activeXtras.push_back({lowStr(tag), lowStr(gmfRelPath)});
        }
        void removeArenaXtra(const std::string& tag) override {
            const std::string tl = lowStr(tag);
            auto it = std::find_if(activeXtras.begin(), activeXtras.end(),
                                   [&](const XtraRec& r) { return r.tagLow == tl; });
            if (it != activeXtras.end()) activeXtras.erase(it);
        }
        std::vector<int> getActivePlayers() const override { return {0, 1, 2, 3, 4, 5, 6, 7}; }
        bool isMatchOver() const override { return false; }
        bool isMatchPaused() const override { return false; }
        bool isEliminated(int) const override { return false; }
        bool isDefeated(int) const override { return false; }
        void eliminatePlayer(int) override {}
        void addPoints(int, int) override {}
        V3 getBotLocationPhys(int idx) const override {
            if (idx == 6) return ra2PointToPhys({bot6Ra2.x, bot6Ra2.y, bot6Ra2.z});
            return ra2PointToPhys({0.f, -1.8f, idx < 4 ? 0.f : 4.f});
        }
        float getBotHeadingRad(int) const override { return 0.f; }
        float getBotWeightKg(int idx) const override { return idx == 7 ? 700.f : 100.f; }
        float getBotCompHealthRatio(int, int) const override { return 1.f; }
        std::string getGameTypeName() const override { return "DEATHMATCH"; }
        float getTimeElapsedSec() const override { return 0.f; }
        void applyBotDamage(int, int, float, V3) override {}
        void applyBotForce(int, V3) override {}
        void applyBotZap(int, int, float) override {}
        bool raycastBots(V3, V3, int&, int&, V3&) const override { return false; }
        int createSound(const std::string&, bool, V3) override { return 1; }
        void playSound(int) override {}
        void loopSound(int) override {}
        void stopSound(int) override {}
        void removeSound(int) override {}
        void fadeInSound(int, int, int) override {}
        void fadeOutSound(int, int) override {}
        void setSoundVolume(int, int, int) override {}
    } h;
    h.roots = {ctx.env.dslRoot.string()};
    const fs::path baseRoot = ctx.env.decompOrStockRoot();
    if (!baseRoot.empty()) h.roots.push_back(baseRoot.string());

    for (const auto& hg : gm.hinges) h.hingeDefs[Bb2Host::lowStr(hg.name)] = hg;
    for (const auto& b : gm.allBodies) {
        if (!iequals(b.name, "neflipper")) continue;
        const ra2::GmfObject* col = nullptr;
        for (const auto& o : gm.objects) {
            if ((o.type == 2 || o.type == 24) && !o.mesh.faces.empty() &&
                (iequals(o.name, b.geoproxy) || iequals(o.name, b.name))) { col = &o; break; }
        }
        RA2_REQUIRE(col != nullptr);
        const V3 org{b.tm.m[3][0], b.tm.m[3][1], -b.tm.m[3][2]};
        auto hulls = buildDynamicArenaHulls(*col, b.tm, org, b.friction > 0.f ? b.friction : 0.3f, false);
        PhysicsWorld::ArenaBodyOptions opts;
        opts.friction = b.friction;
        h.bodies["neflipper"] = h.world.addDynamicArenaBody(hulls, org, b.mass, opts);
        h.bodyTms["neflipper"] = b.tm;
    }
    RA2_REQUIRE(h.bodies.count("neflipper") == 1);

    ArenaScriptRuntime rt;
    RA2_REQUIRE_MSG(rt.loadModule(&h, "bbeans2", true), "bbeans2 load failed: " << rt.lastError());
    rt.activate(true);

    RA2_REQUIRE_EQ(h.activeXtras.size(), size_t{1});
    RA2_CHECK(h.activeXtras[0].pathLow.find("redlights.gmf") != std::string::npos);

    for (int t = 0; t < 309; ++t) RA2_REQUIRE_MSG(rt.tickNow(), "bbeans2 tick " << t << ": " << rt.lastError());
    RA2_REQUIRE_EQ(h.activeXtras.size(), size_t{2});
    RA2_CHECK(h.activeXtras[0].pathLow.find("redlights.gmf") != std::string::npos);
    RA2_CHECK(h.activeXtras[1].pathLow.find("greenlights.gmf") != std::string::npos);

    for (int t = 0; t < 20; ++t) RA2_REQUIRE_MSG(rt.tickNow(), "bbeans2 tick " << (309 + t) << ": " << rt.lastError());
    RA2_REQUIRE_EQ(h.activeXtras.size(), size_t{1});
    RA2_CHECK(h.activeXtras[0].pathLow.find("greenlights.gmf") != std::string::npos);

    const BodyId ne = h.bodies["neflipper"];
    const float y0 = h.world.position(ne).y;
    h.bot6Ra2 = {10.0f, -1.8f, 10.0f};
    float maxY = y0;
    for (int step = 0; step < 2 * 240; ++step) {
        h.world.advance(PhysicsWorld::kStep);
        RA2_REQUIRE_MSG(rt.step(PhysicsWorld::kStep), "bbeans2 step: " << rt.lastError());
        maxY = std::max(maxY, h.world.position(ne).y);
    }
    RA2_CHECK(rt.lastError().empty());
    RA2_CHECK_GT(maxY, y0 + 0.25f);
    ctx.setNote(fmtNote("slot6 ne_y0=%.3f ne_maxY=%.3f delta=+%.3f", y0, maxY, maxY - y0));
}

RA2_TEST(arena, dsl_rumble_patches_drum_ocean_stunt, StockAssets) {
    namespace fs = std::filesystem;
    using namespace ra2::script;

    RA2_SKIP_IF(!ctx.env.hasDsl(), "DSL 2.1 not found");

    struct RumbleMockHost final : ArenaScriptHost {
        std::vector<std::string> roots;
        float botY[8] = {0.5f, 0.5f, 0.5f, 0.5f, 0.5f, 0.5f, 0.5f, 0.5f};
        std::vector<std::pair<int, V3>> forceLog;
        std::vector<std::pair<BodyId, bool>> activeLog;
        std::vector<std::pair<int, float>> damageLog;
        std::vector<int> eliminated;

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
            const std::string ln = toLowerAscii(name);
            if (ln.rfind("boulder", 0) == 0 && ln.size() > 7) {
                const int idx = std::atoi(ln.c_str() + 7);
                if (idx >= 11 && idx < 31) return static_cast<BodyId>(100 + idx);
            }
            return kInvalidBody;
        }
        void setBodyPinned(BodyId, bool) override {}
        void setBodyActive(BodyId body, bool active) override { activeLog.push_back({body, active}); }
        void setBodySubMaterial(BodyId, const PhysicsWorld::ArenaSubMaterial&) override {}
        int registerSoundTag(const std::string& rel) override { return rel.empty() ? -1 : 1; }
        PhysicsWorld::ConstraintId getOrCreateArenaHinge(const std::string&) override { return -1; }
        PhysicsWorld::ConstraintId createArenaPrismatic(
            const std::string&, const std::string&, V3, float, float, float) override { return -1; }
        void setHingePower(PhysicsWorld::ConstraintId, float, float) override {}
        void setHingeDirection(PhysicsWorld::ConstraintId, int) override {}
        void setHingeLock(PhysicsWorld::ConstraintId, bool) override {}
        void setHingeAutoLocks(PhysicsWorld::ConstraintId, bool, bool) override {}
        void setHingeLimits(PhysicsWorld::ConstraintId, float, float) override {}
        void applyHingeTorque(PhysicsWorld::ConstraintId, float) override {}
        void setPrismaticPower(PhysicsWorld::ConstraintId, float, float) override {}
        void setPrismaticDirection(PhysicsWorld::ConstraintId, int) override {}
        void setPrismaticLock(PhysicsWorld::ConstraintId, bool) override {}
        void setPrismaticAutoLock(PhysicsWorld::ConstraintId, bool) override {}
        void applyPrismaticForce(PhysicsWorld::ConstraintId, float) override {}
        void registerZoneCallback(const std::string&, int) override {}
        std::vector<int> getRobotsInZone(const std::string&) const override { return {}; }
        std::vector<int> getActivePlayers() const override { return {0, 1, 2, 3, 4, 5, 6, 7}; }
        bool isMatchOver() const override { return false; }
        bool isMatchPaused() const override { return false; }
        bool isEliminated(int) const override { return false; }
        bool isDefeated(int) const override { return false; }
        void eliminatePlayer(int idx) override { eliminated.push_back(idx); }
        void addPoints(int, int) override {}
        V3 getBotLocationPhys(int idx) const override {
            const float y = (idx >= 0 && idx < 8) ? botY[idx] : 0.5f;
            return {0.f, y, 0.f};
        }
        float getBotHeadingRad(int) const override { return 0.f; }
        float getBotWeightKg(int) const override { return 100.f; }
        float getBotCompHealthRatio(int, int) const override { return 1.f; }
        std::string getGameTypeName() const override { return "DEATHMATCH"; }
        float getTimeElapsedSec() const override { return 0.f; }
        void applyBotDamage(int idx, int, float dmg, V3) override { damageLog.push_back({idx, dmg}); }
        void applyBotForce(int idx, V3 f) override { forceLog.push_back({idx, f}); }
        void applyBotZap(int, int, float) override {}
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

    std::vector<std::string> roots = {ctx.env.dslRoot.string()};
    const fs::path baseRoot = ctx.env.decompOrStockRoot();
    if (!baseRoot.empty()) roots.push_back(baseRoot.string());

    auto countForce = [](const std::vector<std::pair<int, V3>>& log, int slot) {
        int n = 0;
        for (const auto& [s, f] : log) if (s == slot) ++n;
        return n;
    };
    auto findForceY = [](const std::vector<std::pair<int, V3>>& log, int slot) {
        for (const auto& [s, f] : log) if (s == slot) return f.y;
        return 0.f;
    };

    // 1. DSLDrumArena: flyzone upward lift (240 * weight) for slot >= 4 and slot 0
    {
        RumbleMockHost h;
        h.roots = roots;
        ArenaScriptRuntime rt;
        RA2_REQUIRE_MSG(rt.loadModule(&h, "DSLDrumArena", true), "DSLDrumArena load failed: " << rt.lastError());
        rt.activate(true);

        RA2_REQUIRE_MSG(rt.sendZoneEvent(1, 1, 6, true), "drum zone enter 6: " << rt.lastError());
        RA2_REQUIRE_MSG(rt.sendZoneEvent(1, 1, 1, true), "drum zone enter 1: " << rt.lastError());
        RA2_REQUIRE_MSG(rt.tickNow(), "drum tick 1: " << rt.lastError());
        RA2_CHECK_EQ(countForce(h.forceLog, 5), 1);
        RA2_CHECK_NEAR(findForceY(h.forceLog, 5), 24000.f, 1.f);
        RA2_CHECK_EQ(countForce(h.forceLog, 0), 1);
        RA2_CHECK_NEAR(findForceY(h.forceLog, 0), 24000.f, 1.f);

        h.forceLog.clear();
        RA2_REQUIRE_MSG(rt.sendZoneEvent(-1, 1, 6, true), "drum zone exit 6: " << rt.lastError());
        RA2_REQUIRE_MSG(rt.sendZoneEvent(-1, 1, 1, true), "drum zone exit 1: " << rt.lastError());
        RA2_REQUIRE_MSG(rt.tickNow(), "drum tick 2: " << rt.lastError());
        RA2_CHECK_EQ(countForce(h.forceLog, 5), 0);
        RA2_CHECK_EQ(countForce(h.forceLog, 0), 0);
    }

    // 2. oceanarena: water buoyancy (170 * weight) and elimination for slot >= 4 without doubling slot 2
    {
        RumbleMockHost h;
        h.roots = roots;
        h.botY[6] = -5.0f;
        h.botY[2] = -5.0f;
        ArenaScriptRuntime rt;
        RA2_REQUIRE_MSG(rt.loadModule(&h, "oceanarena", true), "oceanarena load failed: " << rt.lastError());
        rt.activate(true);

        RA2_REQUIRE_MSG(rt.tickNow(), "ocean tick: " << rt.lastError());
        const bool elim6 = std::find(h.eliminated.begin(), h.eliminated.end(), 6) != h.eliminated.end();
        RA2_CHECK(elim6);
        RA2_CHECK_EQ(countForce(h.forceLog, 6), 1);
        RA2_CHECK_NEAR(findForceY(h.forceLog, 6), 17000.f, 1.f);
        RA2_CHECK_EQ(countForce(h.forceLog, 2), 1);
        RA2_CHECK_NEAR(findForceY(h.forceLog, 2), 17000.f, 1.f);
    }

    // 3. stuntarena: 0z (183 * weight) and airblaster (3000 * weight) for slots >= 4
    {
        RumbleMockHost h;
        h.roots = roots;
        ArenaScriptRuntime rt;
        RA2_REQUIRE_MSG(rt.loadModule(&h, "stuntarena", true), "stuntarena load failed: " << rt.lastError());
        rt.activate(true);

        RA2_REQUIRE_MSG(rt.sendZoneEvent(1, 1, 7, true), "stunt z1 enter 7: " << rt.lastError());
        RA2_REQUIRE_MSG(rt.sendZoneEvent(1, 2, 8, true), "stunt z2 enter 8: " << rt.lastError());
        RA2_REQUIRE_MSG(rt.tickNow(), "stunt tick 1: " << rt.lastError());
        RA2_CHECK_EQ(countForce(h.forceLog, 6), 1);
        RA2_CHECK_NEAR(findForceY(h.forceLog, 6), 18300.f, 1.f);
        RA2_CHECK_EQ(countForce(h.forceLog, 7), 1);
        RA2_CHECK_NEAR(findForceY(h.forceLog, 7), 300000.f, 1.f);

        h.forceLog.clear();
        RA2_REQUIRE_MSG(rt.sendZoneEvent(-1, 1, 7, true), "stunt z1 exit 7: " << rt.lastError());
        RA2_REQUIRE_MSG(rt.sendZoneEvent(-1, 2, 8, true), "stunt z2 exit 8: " << rt.lastError());
        RA2_REQUIRE_MSG(rt.tickNow(), "stunt tick 2: " << rt.lastError());
        RA2_CHECK_EQ(countForce(h.forceLog, 6), 0);
        RA2_CHECK_EQ(countForce(h.forceLog, 7), 0);
    }

    // 4. DSLCaveArena: boulder launches (id==1) and zone2 damage (id==2) for robot >= 5
    {
        auto hasActive = [](const std::vector<std::pair<BodyId, bool>>& log, int boulderNum, bool state) {
            const BodyId want = static_cast<BodyId>(100 + boulderNum);
            for (const auto& [b, a] : log) if (b == want && a == state) return true;
            return false;
        };

        RumbleMockHost h;
        h.roots = roots;
        ArenaScriptRuntime rt;
        RA2_REQUIRE_MSG(rt.loadModule(&h, "DSLCaveArena", true), "DSLCaveArena load failed: " << rt.lastError());
        rt.activate(true);
        h.activeLog.clear();

        for (int t = 0; t < 20; ++t) RA2_REQUIRE_MSG(rt.tickNow(), "cave tick " << t << ": " << rt.lastError());
        RA2_REQUIRE_MSG(rt.sendZoneEvent(1, 1, 7, true), "cave z1 robot 7: " << rt.lastError());
        RA2_CHECK(hasActive(h.activeLog, 11, true));

        // Cooldown guard: immediate trigger before 20 more ticks must not launch boulder12.
        h.activeLog.clear();
        RA2_REQUIRE_MSG(rt.sendZoneEvent(1, 1, 8, true), "cave z1 cooldown robot 8: " << rt.lastError());
        RA2_CHECK(!hasActive(h.activeLog, 12, true));

        for (int t = 0; t < 20; ++t) RA2_REQUIRE_MSG(rt.tickNow(), "cave tick2 " << t << ": " << rt.lastError());
        RA2_REQUIRE_MSG(rt.sendZoneEvent(1, 1, 8, true), "cave z1 robot 8: " << rt.lastError());
        RA2_CHECK(hasActive(h.activeLog, 12, true));

        h.activeLog.clear();
        for (int t = 0; t < 20; ++t) RA2_REQUIRE_MSG(rt.tickNow(), "cave tick3 " << t << ": " << rt.lastError());
        RA2_REQUIRE_MSG(rt.sendZoneEvent(1, 1, 2, true), "cave z1 robot 2: " << rt.lastError());
        RA2_CHECK(hasActive(h.activeLog, 13, true));
        // Delay deactivation from nextrock - 2 (10 s) to nextrock - 5 (25 s) for all robots.
        RA2_CHECK(!hasActive(h.activeLog, 11, false));

        for (int r : {6, 1}) {
            h.activeLog.clear();
            for (int t = 0; t < 20; ++t) RA2_REQUIRE_MSG(rt.tickNow(), "cave tick4 " << t << ": " << rt.lastError());
            RA2_REQUIRE_MSG(rt.sendZoneEvent(1, 1, r, true), "cave z1 robot " << r << ": " << rt.lastError());
            RA2_CHECK(!hasActive(h.activeLog, 11, false));
        }
        h.activeLog.clear();
        for (int t = 0; t < 20; ++t) RA2_REQUIRE_MSG(rt.tickNow(), "cave tick5 " << t << ": " << rt.lastError());
        RA2_REQUIRE_MSG(rt.sendZoneEvent(1, 1, 7, true), "cave z1 robot 7b: " << rt.lastError());
        RA2_CHECK(hasActive(h.activeLog, 16, true));
        RA2_CHECK(hasActive(h.activeLog, 11, false));

        // Hazards off + id==2 damages robot - 1 (slot 6) for 25000.
        RumbleMockHost hOff;
        hOff.roots = roots;
        ArenaScriptRuntime rtOff;
        RA2_REQUIRE_MSG(rtOff.loadModule(&hOff, "DSLCaveArena", false), "DSLCaveArena off load failed: " << rtOff.lastError());
        rtOff.activate(true);
        RA2_REQUIRE_MSG(rtOff.sendZoneEvent(1, 2, 7, true), "cave z2 robot 7: " << rtOff.lastError());
        RA2_REQUIRE_EQ(hOff.damageLog.size(), size_t{1});
        RA2_CHECK_EQ(hOff.damageLog[0].first, 6);
        RA2_CHECK_NEAR(hOff.damageLog[0].second, 25000.f, 1.f);
    }
}

RA2_TEST(arena, cube_hammerzone_body_transform_and_cycle, StockAssets) {
    namespace fs = std::filesystem;
    using namespace ra2::script;

    const fs::path cubeGmf = ctx.env.dslRoot / "Arenas" / "cube" / "cube.gmf";
    RA2_SKIP_IF(!ctx.env.hasDsl() || !fs::is_regular_file(cubeGmf), "DSL 2.1 cube.gmf not found");

    // 1. Verify hammerzone resolves to its rigid-body transform (-12.5, -4.0, 0.0), not stale o.tm (0, 0, 0).
    const ra2::GmfModel gm = ra2::loadGmfFile(cubeGmf.string());
    const ra2::GmfObject* hz = nullptr;
    for (const auto& o : gm.objects) {
        if (iequals(o.name, "hammerzone")) { hz = &o; break; }
    }
    RA2_REQUIRE(hz != nullptr);
    const ra2::Mat4 ztm = gm.resolveObjectTm(*hz);
    float minX = 1e9f, maxX = -1e9f, minY = 1e9f, maxY = -1e9f, minZ = 1e9f, maxZ = -1e9f;
    for (const auto& v : hz->mesh.verts) {
        const ra2::Vec3 p{
            v.x * ztm.m[0][0] + v.y * ztm.m[1][0] + v.z * ztm.m[2][0] + ztm.m[3][0],
            v.x * ztm.m[0][1] + v.y * ztm.m[1][1] + v.z * ztm.m[2][1] + ztm.m[3][1],
            v.x * ztm.m[0][2] + v.y * ztm.m[1][2] + v.z * ztm.m[2][2] + ztm.m[3][2],
        };
        minX = std::min(minX, p.x); maxX = std::max(maxX, p.x);
        minY = std::min(minY, p.y); maxY = std::max(maxY, p.y);
        minZ = std::min(minZ, p.z); maxZ = std::max(maxZ, p.z);
    }
    RA2_CHECK_NEAR(0.5f * (minX + maxX), -12.5f, 0.05f);
    RA2_CHECK_NEAR(minY, -3.90f, 0.05f);
    RA2_CHECK_NEAR(maxY, -2.90f, 0.05f);
    RA2_CHECK_NEAR(0.5f * (minZ + maxZ), 0.0f, 0.05f);

    // 2. Verify cube.py fires Hinge02 down (dir < 0), retracts on ticks 4..11 (dir > 0), and re-locks at tick 12.
    struct CubeMockHost final : ArenaScriptHost {
        std::vector<std::string> roots;
        int lastHammerDir = 0;
        float lastHammerSpeed = 0.f;
        bool hammerLocked = true;
        int fireCount = 0;
        int retractCount = 0;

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
        BodyId findArenaBody(const std::string&) const override { return kInvalidBody; }
        void setBodyPinned(BodyId, bool) override {}
        void setBodyActive(BodyId, bool) override {}
        void setBodySubMaterial(BodyId, const PhysicsWorld::ArenaSubMaterial&) override {}
        int registerSoundTag(const std::string& rel) override { return rel.empty() ? -1 : 1; }
        PhysicsWorld::ConstraintId getOrCreateArenaHinge(const std::string& name) override {
            if (iequals(name, "Hinge01")) return 1;
            if (iequals(name, "Hinge02")) return 2;
            return -1;
        }
        PhysicsWorld::ConstraintId createArenaPrismatic(
            const std::string&, const std::string&, V3, float, float, float) override { return -1; }
        void setHingePower(PhysicsWorld::ConstraintId c, float v, float) override {
            if (c == 2) lastHammerSpeed = v;
        }
        void setHingeDirection(PhysicsWorld::ConstraintId c, int d) override {
            if (c != 2) return;
            lastHammerDir = d;
            if (d < 0) ++fireCount;
            else if (d > 0) ++retractCount;
        }
        void setHingeLock(PhysicsWorld::ConstraintId c, bool l) override {
            if (c == 2) hammerLocked = l;
        }
        void setHingeAutoLocks(PhysicsWorld::ConstraintId, bool, bool) override {}
        void setHingeLimits(PhysicsWorld::ConstraintId, float, float) override {}
        void applyHingeTorque(PhysicsWorld::ConstraintId, float) override {}
        void setPrismaticPower(PhysicsWorld::ConstraintId, float, float) override {}
        void setPrismaticDirection(PhysicsWorld::ConstraintId, int) override {}
        void setPrismaticLock(PhysicsWorld::ConstraintId, bool) override {}
        void setPrismaticAutoLock(PhysicsWorld::ConstraintId, bool) override {}
        void applyPrismaticForce(PhysicsWorld::ConstraintId, float) override {}
        void registerZoneCallback(const std::string&, int) override {}
        std::vector<int> getRobotsInZone(const std::string&) const override { return {}; }
        std::vector<int> getActivePlayers() const override { return {0, 1}; }
        bool isMatchOver() const override { return false; }
        bool isMatchPaused() const override { return false; }
        bool isEliminated(int) const override { return false; }
        bool isDefeated(int) const override { return false; }
        void eliminatePlayer(int) override {}
        void addPoints(int, int) override {}
        V3 getBotLocationPhys(int) const override { return {0.f, -3.5f, 0.f}; }
        float getBotHeadingRad(int) const override { return 0.f; }
        float getBotWeightKg(int) const override { return 100.f; }
        float getBotCompHealthRatio(int, int) const override { return 1.f; }
        std::string getGameTypeName() const override { return "DEATHMATCH"; }
        float getTimeElapsedSec() const override { return 0.f; }
        void applyBotDamage(int, int, float, V3) override {}
        void applyBotForce(int, V3) override {}
        void applyBotZap(int, int, float) override {}
        bool raycastBots(V3, V3, int&, int&, V3&) const override { return false; }
        int createSound(const std::string&, bool, V3) override { return 1; }
        void playSound(int) override {}
        void loopSound(int) override {}
        void stopSound(int) override {}
        void removeSound(int) override {}
        void fadeInSound(int, int, int) override {}
        void fadeOutSound(int, int) override {}
        void setSoundVolume(int, int, int) override {}
    } h;
    h.roots = {ctx.env.dslRoot.string()};
    const fs::path baseRoot = ctx.env.decompOrStockRoot();
    if (!baseRoot.empty()) h.roots.push_back(baseRoot.string());

    ArenaScriptRuntime rt;
    RA2_REQUIRE_MSG(rt.loadModule(&h, "cube", true), "cube load failed: " << rt.lastError());
    rt.activate(true);

    // Trigger hammerzone enter, tick once -> hammer unlocks and swings down (dir=-100, speed=20).
    RA2_REQUIRE_MSG(rt.sendZoneEvent(1, 1, 1, true), "cube zone enter: " << rt.lastError());
    RA2_REQUIRE_MSG(rt.tickNow(), "cube tick 0: " << rt.lastError());
    RA2_CHECK(!h.hammerLocked);
    RA2_CHECK_LT(h.lastHammerDir, 0);
    RA2_CHECK_NEAR(h.lastHammerSpeed, 20.f, 0.1f);

    // Exit zone and run through retract window (ticks 4..11) to re-lock at tick 12.
    RA2_REQUIRE_MSG(rt.sendZoneEvent(-1, 1, 1, true), "cube zone exit: " << rt.lastError());
    for (int t = 1; t <= 12; ++t) RA2_REQUIRE_MSG(rt.tickNow(), "cube tick " << t << ": " << rt.lastError());
    RA2_CHECK_GT(h.retractCount, 0);
    RA2_CHECK(h.hammerLocked);
    ctx.setNote(fmtNote("hz center=(%.2f,%.2f..%.2f,%.2f) fire=%d retract=%d locked=%d",
                        0.5f * (minX + maxX), minY, maxY, 0.5f * (minZ + maxZ),
                        h.fireCount, h.retractCount, h.hammerLocked ? 1 : 0));
}

RA2_TEST(arena, ice_arena_zero_mass_inactive_stays_static, StockAssets) {
    namespace fs = std::filesystem;
    const fs::path iceGmf = ctx.env.dslRoot / "Arenas" / "ice" / "ice_arena.gmf";
    RA2_SKIP_IF(!ctx.env.hasDsl() || !fs::is_regular_file(iceGmf), "DSL 2.1 ice_arena.gmf not found");

    const ra2::GmfModel gm = ra2::loadGmfFile(iceGmf.string());
    int zeroMassInactive = 0;
    bool sawSpikesDyn = false;
    for (const auto& b : gm.allBodies) {
        if (b.isInfinitePlane || b.noCollision) continue;
        bool hasDynConstraint = false;
        bool isHingeChild = false;
        for (const auto& pc : gm.pointConstraints)
            if (iequals(pc.b1, b.name) || iequals(pc.b2, b.name)) { hasDynConstraint = true; break; }
        for (const auto& dp : gm.dashpots)
            if (iequals(dp.b1, b.name) || iequals(dp.b2, b.name)) { hasDynConstraint = true; break; }
        for (const auto& hg : gm.hinges)
            if (iequals(hg.b2, b.name)) { isHingeChild = true; break; }
        const bool isMovable = (b.mass > 0.f) || hasDynConstraint || isHingeChild;
        if (b.mass <= 0.f && b.inactive) {
            ++zeroMassInactive;
            RA2_CHECK(!isMovable);
        }
        if (iequals(b.name, "spikes") && isMovable) sawSpikesDyn = true;
    }
    RA2_CHECK_EQ(zeroMassInactive, 6);
    RA2_CHECK(sawSpikesDyn);
    ctx.setNote(fmtNote("zeroMassInactiveStatic=%d spikesDyn=%d", zeroMassInactive, sawSpikesDyn ? 1 : 0));
}

RA2_TEST(arena, dsltourney_open_floor_winding, StockAssets) {
    namespace fs = std::filesystem;
    const fs::path tourneyGmf = ctx.env.dslRoot / "Arenas" / "DSLTourney" / "DSLTourney.gmf";
    RA2_SKIP_IF(!ctx.env.hasDsl() || !fs::is_regular_file(tourneyGmf), "DSL 2.1 DSLTourney.gmf not found");

    const ra2::GmfModel gm = ra2::loadGmfFile(tourneyGmf.string());
    const ra2::GmfObject* col = nullptr;
    for (const auto& o : gm.objects) {
        if (iequals(o.name, "arena_collision")) { col = &o; break; }
    }
    RA2_REQUIRE(col != nullptr);
    int upwardFloorTris = 0;
    for (size_t fi = 0; fi < col->mesh.faces.size() && fi < col->mesh.normals.size(); ++fi) {
        const auto& f = col->mesh.faces[fi];
        const float avgY = (col->mesh.verts[f[0]].y + col->mesh.verts[f[1]].y + col->mesh.verts[f[2]].y) / 3.f;
        const float ny = col->mesh.normals[fi][0].y;
        if (avgY > 2.0f && avgY < 2.8f && ny > 0.7f) ++upwardFloorTris;
    }
    std::map<std::pair<int, int>, int> edgeCnt;
    for (const auto& f : col->mesh.faces) {
        for (int e = 0; e < 3; ++e) {
            int u = f[e], v = f[(e + 1) % 3];
            if (u > v) std::swap(u, v);
            ++edgeCnt[{u, v}];
        }
    }
    int openEdges = 0;
    for (const auto& kv : edgeCnt) if (kv.second == 1) ++openEdges;
    RA2_CHECK_GT(openEdges, 0);
    RA2_CHECK_GE(upwardFloorTris, 2);
    ctx.setNote(fmtNote("openEdges=%d upwardFloorTris=%d", openEdges, upwardFloorTris));
}

RA2_TEST(arena, schoolyard_thin_open_fence_components, StockAssets) {
    namespace fs = std::filesystem;
    const fs::path syGmf = ctx.env.dslRoot / "Arenas" / "DSLSchoolYard" / "schoolyardarena.gmf";
    RA2_SKIP_IF(!ctx.env.hasDsl() || !fs::is_regular_file(syGmf), "DSL 2.1 schoolyardarena.gmf not found");

    const ra2::GmfModel gm = ra2::loadGmfFile(syGmf.string());
    const ra2::GmfObject* col = nullptr;
    for (const auto& o : gm.objects) {
        if (iequals(o.name, "arena_collision")) { col = &o; break; }
    }
    RA2_REQUIRE(col != nullptr);
    const size_t nv = col->mesh.verts.size();
    std::vector<int> uf(nv);
    for (size_t i = 0; i < nv; ++i) uf[i] = static_cast<int>(i);
    auto ufFind = [&](int x) { while (uf[x] != x) { uf[x] = uf[uf[x]]; x = uf[x]; } return x; };
    auto ufUnion = [&](int a, int b) { a = ufFind(a); b = ufFind(b); if (a != b) uf[a] = b; };
    std::map<std::pair<int, int>, int> edgeCnt;
    for (const auto& f : col->mesh.faces) {
        ufUnion(f[0], f[1]);
        ufUnion(f[0], f[2]);
        for (int e = 0; e < 3; ++e) {
            int u = f[e], v = f[(e + 1) % 3];
            if (u > v) std::swap(u, v);
            ++edgeCnt[{u, v}];
        }
    }
    std::map<int, int> compOpenE;
    for (const auto& kv : edgeCnt) if (kv.second == 1) ++compOpenE[ufFind(kv.first.first)];
    std::map<int, ra2::Vec3> compRef;
    std::map<int, double> compVol6;
    std::map<int, int> compVertWalls;
    for (const auto& f : col->mesh.faces) {
        const int r = ufFind(f[0]);
        if (compRef.find(r) == compRef.end()) compRef[r] = col->mesh.verts[f[0]];
        const auto& ref = compRef[r];
        const auto &pa = col->mesh.verts[f[0]], &pb = col->mesh.verts[f[1]], &pc = col->mesh.verts[f[2]];
        const double ax = pa.x - ref.x, ay = pa.y - ref.y, az = pa.z - ref.z;
        const double bx = pb.x - ref.x, by = pb.y - ref.y, bz = pb.z - ref.z;
        const double cx = pc.x - ref.x, cy = pc.y - ref.y, cz = pc.z - ref.z;
        compVol6[r] += ax * (by * cz - bz * cy) + ay * (bz * cx - bx * cz) + az * (bx * cy - by * cx);
        const double nx = (pb.y - pa.y) * (pc.z - pa.z) - (pb.z - pa.z) * (pc.y - pa.y);
        const double ny = (pb.z - pa.z) * (pc.x - pa.x) - (pb.x - pa.x) * (pc.z - pa.z);
        const double nz = (pb.x - pa.x) * (pc.y - pa.y) - (pb.y - pa.y) * (pc.x - pa.x);
        const double lenSq = nx * nx + ny * ny + nz * nz;
        if (lenSq > 1e-12 && ny * ny <= 0.25 * lenSq) ++compVertWalls[r];
    }
    int openVertSheets = 0;
    for (const auto& [r, oe] : compOpenE) {
        if (oe > 0 && std::fabs(compVol6[r]) < 1e-2 && compVertWalls[r] > 0) ++openVertSheets;
    }
    RA2_CHECK_EQ(openVertSheets, 2);
    ctx.setNote(fmtNote("openVertSheets=%d", openVertSheets));
}

RA2_TEST(arena, elbite_wall_drop, StockAssets) {
    namespace fs = std::filesystem;
    using namespace ra2::script;

    const fs::path elbiteGmf = ctx.env.dslRoot / "Arenas" / "elbite" / "elbite.gmf";
    RA2_SKIP_IF(!ctx.env.hasDsl() || !fs::is_regular_file(elbiteGmf), "DSL 2.1 elbite.gmf not found");

    const ra2::GmfModel gm = ra2::loadGmfFile(elbiteGmf.string());
    struct ElbiteHost final : ArenaScriptHost {
        PhysicsWorld world;
        std::vector<std::string> roots;
        std::unordered_map<std::string, BodyId> bodies;
        BodyId floorBody = kInvalidBody;
        BodyId wallsBody = kInvalidBody;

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
        void setBodySubMaterial(BodyId, const PhysicsWorld::ArenaSubMaterial&) override {}
        int registerSoundTag(const std::string& rel) override { return rel.empty() ? -1 : 1; }
        PhysicsWorld::ConstraintId getOrCreateArenaHinge(const std::string&) override { return -1; }
        PhysicsWorld::ConstraintId createArenaPrismatic(
            const std::string& b1, const std::string& b2,
            V3 physAxis, float loLimit, float hiLimit, float initOffset) override {
            const BodyId ba = findArenaBody(b1);
            const BodyId bb = findArenaBody(b2);
            if (bb == kInvalidBody || ba == bb) return -1;
            return world.addArenaPrismatic(ba, bb, physAxis, loLimit, hiLimit, initOffset);
        }
        void setHingePower(PhysicsWorld::ConstraintId, float, float) override {}
        void setHingeDirection(PhysicsWorld::ConstraintId, int) override {}
        void setHingeLock(PhysicsWorld::ConstraintId, bool) override {}
        void setHingeAutoLocks(PhysicsWorld::ConstraintId, bool, bool) override {}
        void setHingeLimits(PhysicsWorld::ConstraintId, float, float) override {}
        void applyHingeTorque(PhysicsWorld::ConstraintId, float) override {}
        void setPrismaticPower(PhysicsWorld::ConstraintId c, float v, float g) override { world.setArenaPrismaticPower(c, v, g); }
        void setPrismaticDirection(PhysicsWorld::ConstraintId c, int d) override { world.setArenaPrismaticDirection(c, d); }
        void setPrismaticLock(PhysicsWorld::ConstraintId c, bool l) override { world.setArenaPrismaticLock(c, l); }
        void setPrismaticAutoLock(PhysicsWorld::ConstraintId c, bool a) override { world.setArenaPrismaticAutoLock(c, a); }
        void applyPrismaticForce(PhysicsWorld::ConstraintId c, float f) override { world.applyArenaPrismaticForce(c, f); }
        void registerZoneCallback(const std::string&, int) override {}
        std::vector<int> getRobotsInZone(const std::string&) const override { return {}; }
        std::vector<int> getActivePlayers() const override { return {0, 1}; }
        bool isMatchOver() const override { return false; }
        bool isMatchPaused() const override { return false; }
        bool isEliminated(int) const override { return false; }
        bool isDefeated(int) const override { return false; }
        void eliminatePlayer(int) override {}
        void addPoints(int, int) override {}
        V3 getBotLocationPhys(int) const override { return {0.f, 0.f, 0.f}; }
        float getBotHeadingRad(int) const override { return 0.f; }
        float getBotWeightKg(int) const override { return 100.f; }
        float getBotCompHealthRatio(int, int) const override { return 1.f; }
        std::string getGameTypeName() const override { return "DEATHMATCH"; }
        float getTimeElapsedSec() const override { return 0.f; }
        void applyBotDamage(int, int, float, V3) override {}
        void applyBotForce(int, V3) override {}
        void applyBotZap(int, int, float) override {}
        bool raycastBots(V3, V3, int&, int&, V3&) const override { return false; }
        int createSound(const std::string&, bool, V3) override { return 1; }
        void playSound(int) override {}
        void loopSound(int) override {}
        void stopSound(int) override {}
        void removeSound(int) override {}
        void fadeInSound(int, int, int) override {}
        void fadeOutSound(int, int) override {}
        void setSoundVolume(int, int, int) override {}
    } h;
    h.roots = {ctx.env.dslRoot.string()};
    const fs::path baseRoot = ctx.env.decompOrStockRoot();
    if (!baseRoot.empty()) h.roots.push_back(baseRoot.string());

    // Static floor and crate01 + dynamic walls (matching loadArenaScene).
    h.floorBody = h.world.addStaticBox({80.f, 0.2f, 80.f}, {0.f, -6.3f, 0.f});
    h.bodies["floor"] = h.floorBody;
    const BodyId crate = h.world.addStaticBox({16.f, 0.1f, 16.f}, {0.f, -2.1f, 0.f});
    h.bodies["crate01"] = crate;
    for (const auto& b : gm.allBodies) {
        if (!iequals(b.name, "walls")) continue;
        const ra2::GmfObject* col = nullptr;
        for (const auto& o : gm.objects) {
            if ((o.type == 2 || o.type == 24) && !o.mesh.faces.empty() && iequals(o.name, b.name)) {
                col = &o;
                break;
            }
        }
        RA2_REQUIRE(col != nullptr);
        const V3 org{b.tm.m[3][0], b.tm.m[3][1], -b.tm.m[3][2]};
        auto hulls = buildDynamicArenaHulls(*col, b.tm, org, b.friction > 0.f ? b.friction : 0.3f, b.shapeType == 5);
        PhysicsWorld::ArenaBodyOptions opts;
        opts.friction = b.friction > 0.f ? b.friction : 0.3f;
        opts.restitution = std::clamp(b.elasticity, 0.f, 0.9f);
        h.wallsBody = h.world.addDynamicArenaBody(hulls, org, b.mass > 0.f ? b.mass : 10000.f, opts);
        h.bodies["walls"] = h.wallsBody;
    }
    RA2_REQUIRE(h.wallsBody != kInvalidBody);
    h.world.disableBodyPairCollision(crate, h.wallsBody);
    h.world.disableBodyPairCollision(h.floorBody, h.wallsBody);

    ArenaScriptRuntime rt;
    RA2_REQUIRE_MSG(rt.loadModule(&h, "elbite", true), "elbite load failed: " << rt.lastError());
    rt.activate(true);

    const float yStart = h.world.origin(h.wallsBody).y;
    // Run 29.5 s (118 ticks) -> walls must still be pinned at yStart.
    for (int step = 0; step < 118 * 60; ++step) {
        h.world.advance(PhysicsWorld::kStep);
        RA2_REQUIRE_MSG(rt.step(PhysicsWorld::kStep), "elbite pre-30s step: " << rt.lastError());
    }
    const float yPre = h.world.origin(h.wallsBody).y;
    // Run 6.0 s more (through ticks 120..140 -> 35.5 s total) -> walls drop to yStart - 4.0 and re-pin.
    for (int step = 0; step < 24 * 60; ++step) {
        h.world.advance(PhysicsWorld::kStep);
        RA2_REQUIRE_MSG(rt.step(PhysicsWorld::kStep), "elbite drop step: " << rt.lastError());
    }
    const float yAfter = h.world.origin(h.wallsBody).y;
    RA2_CHECK_NEAR(yPre, yStart, 0.05f);
    RA2_CHECK_LT(yAfter, yStart - 3.5f);
    RA2_CHECK_GT(yAfter, yStart - 4.2f);
    ctx.setNote(fmtNote("yStart=%.3f yPre=%.3f yAfter=%.3f drop=%.3f", yStart, yPre, yAfter, yStart - yAfter));
}

RA2_TEST(arena, scai_arena_script_and_hammers, StockAssets) {
    namespace fs = std::filesystem;
    using namespace ra2::script;
    const fs::path starcoreRoot = ctx.env.repoRoot / "Robot Arena 2 v1.4 - Starcore";
    std::error_code ec;
    RA2_SKIP_IF(starcoreRoot.empty() || !fs::is_directory(starcoreRoot, ec),
                "Starcore asset pack not found");
    const fs::path gmfPath = starcoreRoot / "Arenas" / "SCAIArena" / "SCAIArena.gmf";
    RA2_REQUIRE_MSG(fs::exists(gmfPath, ec), "missing SCAIArena.gmf");
    ra2::GmfModel gm = ra2::loadGmfFile(gmfPath.string());

    struct ScaiHost final : ArenaScriptHost {
        PhysicsWorld world;
        ra2::GmfModel* model = nullptr;
        std::vector<std::string> roots;
        std::unordered_map<std::string, BodyId> bodies;
        std::unordered_map<std::string, PhysicsWorld::ConstraintId> hinges;
        BodyId staticArena = kInvalidBody;

        static std::string lowStr(std::string s) {
            for (char& c : s) c = static_cast<char>(std::tolower(static_cast<unsigned char>(c)));
            return s;
        }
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
        void setBodySubMaterial(BodyId, const PhysicsWorld::ArenaSubMaterial&) override {}
        int registerSoundTag(const std::string& rel) override { return rel.empty() ? -1 : 1; }
        PhysicsWorld::ConstraintId getOrCreateArenaHinge(const std::string& name) override {
            const std::string ln = lowStr(name);
            auto hit = hinges.find(ln);
            if (hit != hinges.end()) return hit->second;
            for (const auto& hg : model->hinges) {
                if (lowStr(hg.name) != ln) continue;
                BodyId ba = findArenaBody(hg.b1);
                BodyId bb = findArenaBody(hg.b2);
                const bool reversedStatic = (bb == kInvalidBody && ba != kInvalidBody);
                if (reversedStatic) std::swap(ba, bb);
                if (bb == kInvalidBody || ba == bb) break;
                V3 pt{hg.point.x, hg.point.y, -hg.point.z};
                V3 ax{hg.axis.x, hg.axis.y, -hg.axis.z};
                float lo = hg.minLimit, hi = hg.maxLimit;
                if (reversedStatic) { ax = {-ax.x, -ax.y, -ax.z}; std::swap(lo, hi); lo = -lo; hi = -hi; }
                const std::string& childName = reversedStatic ? hg.b1 : hg.b2;
                bool negAxisB = false;
                for (const auto& b : model->allBodies) {
                    if (lowStr(b.name) == lowStr(childName)) {
                        const auto& tm = b.tm;
                        const float bx = hg.axis.x * tm.m[0][0] + hg.axis.y * tm.m[0][1] + hg.axis.z * tm.m[0][2];
                        const float by = hg.axis.x * tm.m[1][0] + hg.axis.y * tm.m[1][1] + hg.axis.z * tm.m[1][2];
                        const float bz = hg.axis.x * tm.m[2][0] + hg.axis.y * tm.m[2][1] + hg.axis.z * tm.m[2][2];
                        negAxisB = (bx < -0.5f || by < -0.5f || bz < -0.5f);
                        break;
                    }
                }
                auto cid = world.addArenaHinge(ba, bb, pt, ax, hg.isLimited, lo, hi, hg.friction, negAxisB);
                if (cid >= 0 && ba == kInvalidBody && staticArena != kInvalidBody) {
                    world.disableBodyPairCollision(staticArena, bb);
                }
                hinges[ln] = cid;
                return cid;
            }
            return -1;
        }
        PhysicsWorld::ConstraintId createArenaPrismatic(const std::string&, const std::string&, V3, float, float, float) override { return -1; }
        void setHingePower(PhysicsWorld::ConstraintId c, float v, float g) override { world.setArenaHingePower(c, v, g); }
        void setHingeDirection(PhysicsWorld::ConstraintId c, int d) override { world.setArenaHingeDirection(c, d); }
        void setHingeLock(PhysicsWorld::ConstraintId c, bool l) override { world.setArenaHingeLock(c, l); }
        void setHingeAutoLocks(PhysicsWorld::ConstraintId c, bool mn, bool mx) override { world.setArenaHingeAutoLocks(c, mn, mx); }
        void setHingeLimits(PhysicsWorld::ConstraintId c, float lo, float hi) override { world.setArenaHingeLimits(c, lo, hi); }
        void applyHingeTorque(PhysicsWorld::ConstraintId c, float t) override { world.applyArenaHingeTorque(c, t); }
        void setPrismaticPower(PhysicsWorld::ConstraintId, float, float) override {}
        void setPrismaticDirection(PhysicsWorld::ConstraintId, int) override {}
        void setPrismaticLock(PhysicsWorld::ConstraintId, bool) override {}
        void setPrismaticAutoLock(PhysicsWorld::ConstraintId, bool) override {}
        void applyPrismaticForce(PhysicsWorld::ConstraintId, float) override {}
        void registerZoneCallback(const std::string&, int) override {}
        std::vector<int> getRobotsInZone(const std::string&) const override { return {}; }
        std::vector<int> getActivePlayers() const override { return {0, 1}; }
        bool isMatchOver() const override { return false; }
        bool isMatchPaused() const override { return false; }
        bool isEliminated(int) const override { return false; }
        bool isDefeated(int) const override { return false; }
        void eliminatePlayer(int) override {}
        void addPoints(int, int) override {}
        V3 getBotLocationPhys(int) const override { return {0.f, 0.f, 0.f}; }
        float getBotHeadingRad(int) const override { return 0.f; }
        float getBotWeightKg(int) const override { return 100.f; }
        float getBotCompHealthRatio(int, int) const override { return 1.f; }
        std::string getGameTypeName() const override { return "DEATHMATCH"; }
        float getTimeElapsedSec() const override { return 0.f; }
        void applyBotDamage(int, int, float, V3) override {}
        void applyBotForce(int, V3) override {}
        void applyBotZap(int, int, float) override {}
        bool raycastBots(V3, V3, int&, int&, V3&) const override { return false; }
        int createSound(const std::string&, bool, V3) override { return 1; }
        void playSound(int) override {}
        void loopSound(int) override {}
        void stopSound(int) override {}
        void removeSound(int) override {}
        void fadeInSound(int, int, int) override {}
        void fadeOutSound(int, int) override {}
        void setSoundVolume(int, int, int) override {}
    } h;
    h.model = &gm;
    h.roots = {starcoreRoot.string()};
    h.staticArena = h.world.addStaticBox({80.f, 0.2f, 80.f}, {0.f, -0.1f, 0.f});

    for (const auto& b : gm.allBodies) {
        if (b.mass <= 0.f) continue;
        const ra2::GmfObject* col = nullptr;
        for (const auto& o : gm.objects) {
            if ((o.type == 2 || o.type == 24) && !o.mesh.faces.empty() && iequals(o.name, b.name)) {
                col = &o;
                break;
            }
        }
        RA2_REQUIRE(col != nullptr);
        const V3 org{b.tm.m[3][0], b.tm.m[3][1], -b.tm.m[3][2]};
        auto hulls = buildDynamicArenaHulls(*col, b.tm, org, b.friction > 0.f ? b.friction : 0.3f, b.shapeType == 5);
        PhysicsWorld::ArenaBodyOptions opts;
        opts.friction = b.friction > 0.f ? b.friction : 0.3f;
        opts.restitution = std::clamp(b.elasticity, 0.f, 0.9f);
        h.bodies[ScaiHost::lowStr(b.name)] = h.world.addDynamicArenaBody(hulls, org, b.mass, opts);
    }
    const BodyId ham1 = h.findArenaBody("hammer1");
    const BodyId ham2 = h.findArenaBody("hammer2");
    RA2_REQUIRE(ham1 != kInvalidBody && ham2 != kInvalidBody);

    ArenaScriptRuntime rt;
    RA2_REQUIRE_MSG(rt.loadModule(&h, "SCAIArena", true), "SCAIArena load failed: " << rt.lastError());
    rt.activate(true);

    const float h1StartY = h.world.origin(ham1).y;
    const float h2StartY = h.world.origin(ham2).y;
    for (int i = 0; i < 2 * 240; ++i) {
        h.world.advance(PhysicsWorld::kStep);
        if ((i % 4) == 0) RA2_REQUIRE_MSG(rt.step(PhysicsWorld::kStep * 4.f), "scai rest step: " << rt.lastError());
    }
    const float h1RestY = h.world.origin(ham1).y;
    const float h2RestY = h.world.origin(ham2).y;

    // Fire both hammers via ZoneEvent and step through smash/retract/shutdown.
    const Quat4 h1RestQ = h.world.orientation(ham1);
    const Quat4 h2RestQ = h.world.orientation(ham2);
    float h1MaxAngle = 0.f, h2MaxAngle = 0.f;
    auto quatAngle = [](Quat4 a, Quat4 b) {
        const float d = std::min(1.f, std::fabs(a.x * b.x + a.y * b.y + a.z * b.z + a.w * b.w));
        return 2.f * std::acos(d);
    };
    rt.sendZoneEvent(1, 1, 1, true);
    rt.sendZoneEvent(1, 2, 1, true);
    float h1MinY = h1RestY, h2MinY = h2RestY;
    for (int i = 0; i < 3 * 240; ++i) {
        h.world.advance(PhysicsWorld::kStep);
        if ((i % 4) == 0) RA2_REQUIRE_MSG(rt.step(PhysicsWorld::kStep * 4.f), "scai fire step: " << rt.lastError());
        h1MinY = std::min(h1MinY, h.world.origin(ham1).y);
        h2MinY = std::min(h2MinY, h.world.origin(ham2).y);
        h1MaxAngle = std::max(h1MaxAngle, quatAngle(h1RestQ, h.world.orientation(ham1)));
        h2MaxAngle = std::max(h2MaxAngle, quatAngle(h2RestQ, h.world.orientation(ham2)));
    }
    rt.sendZoneEvent(-1, 1, 1, true);
    rt.sendZoneEvent(-1, 2, 1, true);
    for (int i = 0; i < 3 * 240; ++i) {
        h.world.advance(PhysicsWorld::kStep);
        if ((i % 4) == 0) RA2_REQUIRE_MSG(rt.step(PhysicsWorld::kStep * 4.f), "scai stop step: " << rt.lastError());
        h1MinY = std::min(h1MinY, h.world.origin(ham1).y);
        h2MinY = std::min(h2MinY, h.world.origin(ham2).y);
    }

    RA2_CHECK_NEAR(h1RestY, h1StartY, 0.05f);
    RA2_CHECK_NEAR(h2RestY, h2StartY, 0.05f);
    RA2_CHECK_GT(h1MinY, 0.5f);
    RA2_CHECK_GT(h2MinY, 0.5f);
    RA2_CHECK_GT(h1MaxAngle, 0.5f);
    RA2_CHECK_GT(h2MaxAngle, 0.5f);
    RA2_CHECK_GE(h.hinges.size(), size_t{4});
    ctx.setNote(fmtNote("h1=%.3f->%.3f(min %.3f ang %.2f) h2=%.3f->%.3f(min %.3f ang %.2f) hinges=%zu",
                        h1StartY, h1RestY, h1MinY, h1MaxAngle, h2StartY, h2RestY, h2MinY, h2MaxAngle, h.hinges.size()));
}

RA2_TEST(arena, rwarena_wall_floor_seam, StockAssets) {
    namespace fs = std::filesystem;
    const fs::path gmfPath = ctx.env.dslRoot / "Arenas" / "lt_rwarena" / "rwarena.gmf";
    std::error_code ec;
    RA2_SKIP_IF(ctx.env.dslRoot.empty() || !fs::exists(gmfPath, ec), "DSL 2.1 rwarena.gmf not found");
    ra2::GmfModel gm = ra2::loadGmfFile(gmfPath.string());
    const ra2::GmfObject* colObj = nullptr;
    for (const auto& o : gm.objects) {
        if ((o.type == 2 || o.type == 24) && iequals(o.name, "arena_collision")) {
            colObj = &o;
            break;
        }
    }
    RA2_REQUIRE(colObj != nullptr);

    std::vector<float> verts;
    std::vector<std::uint32_t> idx;
    verts.reserve(colObj->mesh.verts.size() * 3);
    for (const auto& v : colObj->mesh.verts) {
        verts.push_back(v.x);
        verts.push_back(v.y);
        verts.push_back(-v.z);
    }
    idx.reserve(colObj->mesh.faces.size() * 3);
    for (size_t fi = 0; fi < colObj->mesh.faces.size(); ++fi) {
        const auto& f = colObj->mesh.faces[fi];
        std::uint32_t i0 = static_cast<std::uint32_t>(f[0]);
        std::uint32_t i1 = static_cast<std::uint32_t>(f[1]);
        std::uint32_t i2 = static_cast<std::uint32_t>(f[2]);
        if (fi < colObj->mesh.normals.size()) {
            const float ax = verts[i1 * 3] - verts[i0 * 3];
            const float ay = verts[i1 * 3 + 1] - verts[i0 * 3 + 1];
            const float az = verts[i1 * 3 + 2] - verts[i0 * 3 + 2];
            const float bx = verts[i2 * 3] - verts[i0 * 3];
            const float by = verts[i2 * 3 + 1] - verts[i0 * 3 + 1];
            const float bz = verts[i2 * 3 + 2] - verts[i0 * 3 + 2];
            const float cx = ay * bz - az * by, cy = az * bx - ax * bz, cz = ax * by - ay * bx;
            const auto fn0 = colObj->mesh.normals[fi][3];
            if (cx * fn0.x + cy * fn0.y + cz * (-fn0.z) < 0.f) std::swap(i1, i2);
        }
        idx.push_back(i0);
        idx.push_back(i1);
        idx.push_back(i2);
    }

    int floatingBefore = 0;
    for (size_t i = 0; i + 2 < verts.size(); i += 3) {
        if (verts[i + 1] > 0.01f && verts[i + 1] < 0.035f && std::fabs(verts[i + 2]) > 15.8f) ++floatingBefore;
    }
    RA2_CHECK_GT(floatingBefore, 0);

    const size_t idxBefore = idx.size();
    patchRwarenaWallSeams(verts, idx);
    int floatingAfter = 0;
    for (size_t i = 0; i + 2 < verts.size(); i += 3) {
        if (verts[i + 1] > 0.01f && verts[i + 1] < 0.035f && std::fabs(verts[i + 2]) > 15.8f) ++floatingAfter;
    }
    RA2_CHECK_EQ(floatingAfter, 0);
    // 18 panel gaps * 2 triangles * 3 indices = 108 filler indices.
    RA2_CHECK_EQ(idx.size() - idxBefore, size_t{108});

    // Drive a bot with a 4.7 mm dragging skirt into BOTH the Z+ wall panel (x=3.0) and the gap (x=0.0).
    auto runSkirtProbe = [&](float startX, float& outMaxZ, float& outRevZ) {
        PhysicsWorld w;
        RA2_REQUIRE_NE(w.addStaticMesh(verts, idx), kInvalidBody);
        PhysicsWorld::HullPart ch;
        ch.mass = 80.f; ch.friction = 0.05f;
        ch.xyz = {
            -0.5f, -0.20f, -0.5f,  0.5f, -0.20f, -0.5f,  0.5f, 0.20f, -0.5f,  -0.5f, 0.20f, -0.5f,
            -0.5f, -0.20f,  0.5f,  0.5f, -0.20f,  0.5f,  0.5f, 0.20f,  0.5f,  -0.5f, 0.20f,  0.5f,
        };
        PhysicsWorld::HullPart sk;
        sk.mass = 16.f; sk.friction = 0.20f;
        // 4.7 mm thick skirt tip positioned right at the floor level (y = 0.005..0.0097 in world).
        sk.xyz = {
            -0.25f, -0.195f, 0.50f,  0.25f, -0.195f, 0.50f,  0.25f, -0.195f, 1.00f,  -0.25f, -0.195f, 1.00f,
            -0.25f, -0.1903f, 0.50f, 0.25f, -0.1903f, 0.50f, 0.25f, -0.1903f, 1.00f, -0.25f, -0.1903f, 1.00f,
        };
        BodyId bot = w.addDynamicCompound({ch, sk}, {startX, 0.20f, 13.5f}, 1.f, 0, 0);
        PhysicsWorld::HullPart whp;
        whp.mass = 10.f; whp.friction = 0.05f;
        whp.xyz = {
            -0.1f, -0.20f, -0.2f,  0.1f, -0.20f, -0.2f,  0.1f, 0.20f, -0.2f,  -0.1f, 0.20f, -0.2f,
            -0.1f, -0.20f,  0.2f,  0.1f, -0.20f,  0.2f,  0.1f, 0.20f,  0.2f,  -0.1f, 0.20f,  0.2f,
        };
        BodyId wl = w.addDynamicCompound({whp}, {startX - 0.6f, 0.20f, 13.5f}, 1.f, 0, 1);
        BodyId wr = w.addDynamicCompound({whp}, {startX + 0.6f, 0.20f, 13.5f}, 1.f, 0, 2);
        auto hl = w.addHinge(bot, wl, {startX - 0.6f, 0.20f, 13.5f}, {-1.f, 0.f, 0.f});
        auto hr = w.addHinge(bot, wr, {startX + 0.6f, 0.20f, 13.5f}, {-1.f, 0.f, 0.f});
        auto mwl = w.addMagicWheel(bot, wl, {startX - 0.6f, 0.20f, 13.5f}, {-1.f, 0.f, 0.f}, hl, 1.5f, true);
        auto mwr = w.addMagicWheel(bot, wr, {startX + 0.6f, 0.20f, 13.5f}, {-1.f, 0.f, 0.f}, hr, 1.5f, true);
        w.setWheelDrive(mwl, 600.f, 1.f);
        w.setWheelDrive(mwr, 600.f, 1.f);
        outMaxZ = -1e9f;
        for (int i = 0; i < 480; ++i) {
            w.advance(1.f / 240.f);
            outMaxZ = std::max(outMaxZ, w.position(bot).z);
        }
        w.setWheelDrive(mwl, -600.f, -1.f);
        w.setWheelDrive(mwr, -600.f, -1.f);
        for (int i = 0; i < 360; ++i) w.advance(1.f / 240.f);
        outRevZ = w.position(bot).z;
    };

    float panelMaxZ = 0.f, panelRevZ = 0.f;
    float gapMaxZ = 0.f, gapRevZ = 0.f;
    runSkirtProbe(3.0f, panelMaxZ, panelRevZ);
    runSkirtProbe(0.0f, gapMaxZ, gapRevZ);
    // Wall inner face is at z = 15.92; skirt extends 1.00 m ahead of COM, so COM must stay < 15.05.
    RA2_CHECK_LT(panelMaxZ, 15.05f);
    RA2_CHECK_LT(panelRevZ, panelMaxZ - 0.5f);
    RA2_CHECK_LT(gapMaxZ, 15.05f);
    RA2_CHECK_LT(gapRevZ, gapMaxZ - 0.5f);
    ctx.setNote(fmtNote("float=%d->%d panelZ=%.3f->%.3f gapZ=%.3f->%.3f",
                        floatingBefore, floatingAfter, panelMaxZ, panelRevZ, gapMaxZ, gapRevZ));
}

RA2_TEST(arena, battlebox_hammers_saws_and_hellraisers, StockAssets) {
    namespace fs = std::filesystem;
    const fs::path gmfPath = ctx.env.dslRoot / "Arenas" / "BATTLEBOX_2_0" / "arena.gmf";
    std::error_code ec;
    RA2_SKIP_IF(ctx.env.dslRoot.empty() || !fs::exists(gmfPath, ec), "DSL 2.1 BATTLEBOX_2_0/arena.gmf not found");

    // 1. Path scoping guard: must match Battlebox only.
    RA2_CHECK(isBattleboxArenaPath("Arenas/BATTLEBOX_2_0/arena.gmf"));
    RA2_CHECK(isBattleboxArenaPath("v:\\foo\\BATTLEBOX_2_0\\arena.gmf"));
    RA2_CHECK(!isBattleboxArenaPath("Arenas/parkinglot/parkinglot.gmf"));
    RA2_CHECK(!isBattleboxArenaPath("Arenas/DSLLavaArena/DSLLavaArena.gmf"));
    RA2_CHECK(!isBattleboxArenaPath("Arenas/robotwars2016/robotwars2016.gmf"));

    ra2::GmfModel gm = ra2::loadGmfFile(gmfPath.string());
    patchBattleboxHinges(gm.hinges, gm.objects, gm.allBodies);

    auto findHinge = [&](const char* nm) -> const ra2::GmfHinge* {
        for (const auto& hg : gm.hinges) {
            if (iequals(hg.name, nm)) return &hg;
        }
        return nullptr;
    };
    const auto* h1 = findHinge("hammerhinge1");
    const auto* h2 = findHinge("hammerhinge2");
    const auto* h3 = findHinge("hammerhinge3");
    const auto* h4 = findHinge("hammerhinge4");
    const auto* sh0 = findHinge("saw_hinge");
    const auto* hr1 = findHinge("Hinge01");
    const auto* hr2 = findHinge("Hinge02");
    RA2_REQUIRE(h1 && h2 && h3 && h4 && sh0 && hr1 && hr2);
    RA2_CHECK_EQ(h1->b1, std::string("Box37"));
    RA2_CHECK_EQ(h2->b1, std::string("Box252"));
    RA2_CHECK_EQ(h3->b1, std::string("Box254"));
    RA2_CHECK_EQ(h4->b1, std::string("Box256"));
    // Verify anchor points were projected onto the hinge line closest to each child (R_par ~= 0 instead of ~65 m).
    auto findBodyTm = [&](const char* nm) -> const ra2::GmfBodyTm* {
        for (const auto& b : gm.allBodies) if (iequals(b.name, nm)) return &b;
        return nullptr;
    };
    auto findObj = [&](const char* nm) -> const ra2::GmfObject* {
        for (const auto& o : gm.objects) if ((o.type == 2 || o.type == 24) && iequals(o.name, nm)) return &o;
        return nullptr;
    };
    auto distToBody = [&](const ra2::GmfHinge* hg) {
        const auto* b = findBodyTm(hg->b2.c_str());
        return std::sqrt(std::pow(hg->point.x - b->tm.m[3][0], 2) +
                         std::pow(hg->point.y - b->tm.m[3][1], 2) +
                         std::pow(hg->point.z - b->tm.m[3][2], 2));
    };
    RA2_CHECK_LT(distToBody(hr1), 3.0f);
    RA2_CHECK_LT(distToBody(hr2), 3.0f);
    RA2_CHECK_LT(distToBody(sh0), 3.0f);

    // 2. Live Jolt test for all 4 hammers + real hinged saw lift (Box277+Cylinder06) + real hinged hellraiser (Box33).
    PhysicsWorld w;
    auto addStaticSub = [&](const char* nm) -> BodyId {
        const auto* b = findBodyTm(nm);
        const auto* o = findObj(nm);
        if (!b || !o) return kInvalidBody;
        std::vector<float> sv;
        std::vector<std::uint32_t> si;
        const auto& tm = b->tm;
        for (const auto& v : o->mesh.verts) {
            const float wx = v.x * tm.m[0][0] + v.y * tm.m[1][0] + v.z * tm.m[2][0] + tm.m[3][0];
            const float wy = v.x * tm.m[0][1] + v.y * tm.m[1][1] + v.z * tm.m[2][1] + tm.m[3][1];
            const float wz = -(v.x * tm.m[0][2] + v.y * tm.m[1][2] + v.z * tm.m[2][2] + tm.m[3][2]);
            sv.insert(sv.end(), {wx, wy, wz});
        }
        for (const auto& f : o->mesh.faces) {
            si.insert(si.end(), {static_cast<std::uint32_t>(f[0]),
                                 static_cast<std::uint32_t>(f[1]),
                                 static_cast<std::uint32_t>(f[2])});
        }
        return w.addStaticMesh(sv, si);
    };
    auto addDynBody = [&](const char* nm) -> BodyId {
        const auto* b = findBodyTm(nm);
        const auto* o = findObj(nm);
        if (!b || !o) return kInvalidBody;
        const V3 org{b->tm.m[3][0], b->tm.m[3][1], -b->tm.m[3][2]};
        auto hulls = buildDynamicArenaHulls(*o, b->tm, org, 0.5f, false);
        PhysicsWorld::ArenaBodyOptions opts;
        opts.friction = 0.5f;
        return w.addDynamicArenaBody(hulls, org, b->mass > 0.f ? b->mass : 100.f, opts);
    };
    auto addRealHinge = [&](const ra2::GmfHinge* hg, BodyId ba, BodyId bb) -> PhysicsWorld::ConstraintId {
        const V3 pt{hg->point.x, hg->point.y, -hg->point.z};
        const V3 ax{hg->axis.x, hg->axis.y, -hg->axis.z};
        const auto* btm = findBodyTm(hg->b2.c_str());
        const float bx = hg->axis.x * btm->tm.m[0][0] + hg->axis.y * btm->tm.m[0][1] + hg->axis.z * btm->tm.m[0][2];
        const float by = hg->axis.x * btm->tm.m[1][0] + hg->axis.y * btm->tm.m[1][1] + hg->axis.z * btm->tm.m[1][2];
        const float bz = hg->axis.x * btm->tm.m[2][0] + hg->axis.y * btm->tm.m[2][1] + hg->axis.z * btm->tm.m[2][2];
        const bool negAxisB = (bx < -0.5f || by < -0.5f || bz < -0.5f);
        return w.addArenaHinge(ba, bb, pt, ax, hg->isLimited, hg->minLimit, hg->maxLimit, 0.f, negAxisB);
    };

    const BodyId floorId = addStaticSub("Floor");
    RA2_REQUIRE(floorId != kInvalidBody);

    // Check all 4 hammers swing > 0.5 rad once b1 matches their real pedestal.
    const char* hamNames[4] = {"hammerhinge1", "hammerhinge2", "hammerhinge3", "hammerhinge4"};
    std::vector<std::pair<BodyId, Quat4>> hamStates;
    for (int i = 0; i < 4; ++i) {
        const auto* hg = findHinge(hamNames[i]);
        const BodyId ped = addStaticSub(hg->b1.c_str());
        const BodyId ham = addDynBody(hg->b2.c_str());
        RA2_REQUIRE(ped != kInvalidBody && ham != kInvalidBody);
        const auto cid = addRealHinge(hg, ped, ham);
        RA2_REQUIRE_GE(cid, 0);
        w.setArenaHingePower(cid, 95.f, 1200.f);
        w.setArenaHingeDirection(cid, 100);
        hamStates.push_back({ham, w.orientation(ham)});
    }

    // Real hinged hellraiser (Box33) & saw carrier (Box277) + spinning saw blade (Cylinder06).
    const BodyId hellBody = addDynBody("Box33");
    const BodyId sawBody = addDynBody("Box277");
    const BodyId bladeBody = addDynBody("Cylinder06");
    RA2_REQUIRE(hellBody != kInvalidBody && sawBody != kInvalidBody && bladeBody != kInvalidBody);
    w.disableBodyPairCollision(floorId, bladeBody);
    const auto hellCid = addRealHinge(hr1, floorId, hellBody);
    const auto sawCid = addRealHinge(sh0, floorId, sawBody);
    const auto* ss0 = findHinge("saws_spin");
    RA2_REQUIRE(ss0 != nullptr);
    const auto spinCid = addRealHinge(ss0, sawBody, bladeBody);
    RA2_REQUIRE(hellCid >= 0 && sawCid >= 0 && spinCid >= 0);
    w.setArenaHingeAutoLocks(hellCid, false, false);
    w.setArenaHingeLock(hellCid, true);
    w.setArenaHingeAutoLocks(sawCid, false, false);
    w.setArenaHingeLock(sawCid, true);
    w.setArenaHingeAutoLocks(spinCid, false, true);
    w.setArenaHingePower(spinCid, 20.f, 1000.f);
    w.setArenaHingeDirection(spinCid, -100);

    const float hellY0 = w.origin(hellBody).y;
    const float sawY0 = w.origin(sawBody).y;
    const float sawX0 = w.origin(sawBody).x;
    const Quat4 hellQ0 = w.orientation(hellBody);

    // Rest check (0.5 s): zero wobble while locked at rest.
    float hellMaxRestDrift = 0.f, sawMaxRestDrift = 0.f;
    for (int k = 0; k < 120; ++k) {
        w.advance(PhysicsWorld::kStep);
        hellMaxRestDrift = std::max(hellMaxRestDrift, std::fabs(w.origin(hellBody).y - hellY0));
        sawMaxRestDrift = std::max(sawMaxRestDrift, std::fabs(w.origin(sawBody).y - sawY0));
    }
    RA2_CHECK_LT(hellMaxRestDrift, 0.02f);
    RA2_CHECK_LT(sawMaxRestDrift, 0.02f);

    // Fire real hinges UP (0.5 s, exact Hazards2.py parameters).
    w.setArenaHingePower(hellCid, 80.f, 1500.f);
    w.setArenaHingeLock(hellCid, false);
    w.setArenaHingeDirection(hellCid, 100);
    w.setArenaHingePower(sawCid, 80.f, 1000.f);
    w.setArenaHingeLock(sawCid, false);
    w.setArenaHingeDirection(sawCid, 100);

    float hellMaxAng = 0.f, sawPeak = 0.f, sawMaxDx = 0.f;
    float hamMaxAng[4] = {};
    auto quatAngle = [](Quat4 a, Quat4 b) {
        const float d = std::min(1.f, std::fabs(a.x * b.x + a.y * b.y + a.z * b.z + a.w * b.w));
        return 2.f * std::acos(d);
    };
    for (int k = 0; k < 120; ++k) {
        w.advance(PhysicsWorld::kStep);
        hellMaxAng = std::max(hellMaxAng, quatAngle(hellQ0, w.orientation(hellBody)));
        sawPeak = std::max(sawPeak, w.origin(sawBody).y - sawY0);
        sawMaxDx = std::max(sawMaxDx, std::fabs(w.origin(sawBody).x - sawX0));
        for (int i = 0; i < 4; ++i) {
            hamMaxAng[i] = std::max(hamMaxAng[i], quatAngle(hamStates[i].second, w.orientation(hamStates[i].first)));
        }
    }
    for (int i = 0; i < 4; ++i) {
        RA2_CHECK_GT(hamMaxAng[i], 0.5f);
    }
    // Hellraiser must ACTUALLY ROTATE (flip away from center), not translate flat upward!
    RA2_CHECK_GT(hellMaxAng, 0.10f);
    // Saw must stay inside its slot (no lateral X drift) and never float metres above the floor!
    RA2_CHECK_LT(sawMaxDx, 0.05f);
    RA2_CHECK_GT(sawPeak, 0.2f);
    RA2_CHECK_LT(sawPeak, 1.8f);

    ctx.setNote(fmtNote("ham=[%.2f %.2f %.2f %.2f] hellAng=%.3f sawPeak=%.2f sawDx=%.4f drift=%.4f",
                        hamMaxAng[0], hamMaxAng[1], hamMaxAng[2], hamMaxAng[3],
                        hellMaxAng, sawPeak, sawMaxDx, std::max(hellMaxRestDrift, sawMaxRestDrift)));
}

RA2_TEST(arena, rwarena_pit_winding_and_cover_flush, StockAssets) {
    namespace fs = std::filesystem;
    const fs::path gmfPath = ctx.env.dslRoot / "Arenas" / "lt_rwarena" / "rwarena.gmf";
    std::error_code ec;
    RA2_SKIP_IF(ctx.env.dslRoot.empty() || !fs::exists(gmfPath, ec), "DSL 2.1 rwarena.gmf not found");

    ra2::GmfModel gm = ra2::loadGmfFile(gmfPath.string());
    const ra2::GmfObject* colObj = nullptr;
    const ra2::GmfObject* pitCoverObj = nullptr;
    for (const auto& o : gm.objects) {
        if ((o.type == 2 || o.type == 24) && !o.mesh.faces.empty()) {
            if (iequals(o.name, "arena_collision")) colObj = &o;
            else if (iequals(o.name, "pitcover")) pitCoverObj = &o;
        }
    }
    RA2_REQUIRE(colObj && pitCoverObj);

    const ra2::GmfBodyTm* pitCoverBody = nullptr;
    for (const auto& b : gm.allBodies) {
        if (iequals(b.name, "pitcover")) { pitCoverBody = &b; break; }
    }
    RA2_REQUIRE(pitCoverBody);

    // Build Jolt RH arena_collision mesh (z negated, matching appendArenaColMesh).
    std::vector<float> verts;
    std::vector<uint32_t> idx;
    verts.reserve(colObj->mesh.verts.size() * 3);
    for (const auto& v : colObj->mesh.verts) {
        const auto& m = colObj->tm.m;
        const float wx = v.x * m[0][0] + v.y * m[1][0] + v.z * m[2][0] + m[3][0];
        const float wy = v.x * m[0][1] + v.y * m[1][1] + v.z * m[2][1] + m[3][1];
        const float wz = -(v.x * m[0][2] + v.y * m[1][2] + v.z * m[2][2] + m[3][2]);
        verts.insert(verts.end(), {wx, wy, wz});
    }
    for (size_t fi = 0; fi < colObj->mesh.faces.size(); ++fi) {
        const auto& f = colObj->mesh.faces[fi];
        uint32_t i0 = static_cast<uint32_t>(f[0]);
        uint32_t i1 = static_cast<uint32_t>(f[1]);
        uint32_t i2 = static_cast<uint32_t>(f[2]);
        if (fi < colObj->mesh.normals.size()) {
            const auto& m = colObj->tm.m;
            const auto& fn0 = colObj->mesh.normals[fi][0];
            const float fnx = fn0.x * m[0][0] + fn0.y * m[1][0] + fn0.z * m[2][0];
            const float fny = fn0.x * m[0][1] + fn0.y * m[1][1] + fn0.z * m[2][1];
            const float fnz = -(fn0.x * m[0][2] + fn0.y * m[1][2] + fn0.z * m[2][2]);
            const float ax = verts[i0 * 3], ay = verts[i0 * 3 + 1], az = verts[i0 * 3 + 2];
            const float bx = verts[i1 * 3], by = verts[i1 * 3 + 1], bz = verts[i1 * 3 + 2];
            const float cx = verts[i2 * 3], cy = verts[i2 * 3 + 1], cz = verts[i2 * 3 + 2];
            const float ux = bx - ax, uy = by - ay, uz = bz - az;
            const float vx = cx - ax, vy = cy - ay, vz = cz - az;
            const float nx = uy * vz - uz * vy, ny = uz * vx - ux * vz, nz = ux * vy - uy * vx;
            if (fnx * fnx + fny * fny + fnz * fnz > 1e-12f && (nx * fnx + ny * fny + nz * fnz) < 0.f) {
                std::swap(i1, i2);
            }
        }
        idx.insert(idx.end(), {i0, i1, i2});
    }

    patchRwarenaWallSeams(verts, idx);

    int pitFloorTris = 0, pitWallTris = 0;
    for (size_t t = 0; t + 2 < idx.size(); t += 3) {
        const uint32_t i0 = idx[t], i1 = idx[t + 1], i2 = idx[t + 2];
        const V3 a{verts[i0 * 3], verts[i0 * 3 + 1], verts[i0 * 3 + 2]};
        const V3 b{verts[i1 * 3], verts[i1 * 3 + 1], verts[i1 * 3 + 2]};
        const V3 c{verts[i2 * 3], verts[i2 * 3 + 1], verts[i2 * 3 + 2]};
        auto inPitXZ = [](const V3& p) {
            return p.x >= 7.95f && p.x <= 12.05f && p.z >= -6.05f && p.z <= -1.95f;
        };
        if (!inPitXZ(a) || !inPitXZ(b) || !inPitXZ(c)) continue;
        if (std::min({a.y, b.y, c.y}) >= -0.5f) continue;
        const float ux = b.x - a.x, uy = b.y - a.y, uz = b.z - a.z;
        const float vx = c.x - a.x, vy = c.y - a.y, vz = c.z - a.z;
        const float nx = uy * vz - uz * vy;
        const float ny = uz * vx - ux * vz;
        const float nz = ux * vy - uy * vx;
        const float nl = std::sqrt(nx * nx + ny * ny + nz * nz);
        if (nl < 1e-6f) continue;
        if (std::fabs(ny) > 0.7f * nl) {
            RA2_CHECK_GT(ny, 0.f);
            ++pitFloorTris;
        } else if (std::fabs(ny) < 0.3f * nl) {
            const float mx = (a.x + b.x + c.x) / 3.f;
            const float mz = (a.z + b.z + c.z) / 3.f;
            RA2_CHECK_GT(nx * (9.99f - mx) + nz * (-4.0f - mz), 0.f);
            ++pitWallTris;
        }
    }
    RA2_CHECK_EQ(pitFloorTris, 2);
    RA2_CHECK_EQ(pitWallTris, 8);

    // Verify pitcover extrudes 5 cm downward so its top face stays flush at y = 0.0.
    const V3 pitOrigin{pitCoverBody->tm.m[3][0], pitCoverBody->tm.m[3][1], -pitCoverBody->tm.m[3][2]};
    const auto hulls = buildDynamicArenaHulls(*pitCoverObj, pitCoverBody->tm, pitOrigin, 0.4f, false);
    RA2_REQUIRE(!hulls.empty());
    float minY = 1e9f, maxY = -1e9f;
    for (const auto& hp : hulls) {
        for (size_t k = 1; k < hp.xyz.size(); k += 3) {
            minY = std::min(minY, hp.xyz[k]);
            maxY = std::max(maxY, hp.xyz[k]);
        }
    }
    RA2_CHECK_LE(maxY, 0.001f);
    RA2_CHECK_LE(minY, -0.045f);
    ctx.setNote(fmtNote("pitFloor=%d pitWall=%d coverY=[%.3f,%.3f]", pitFloorTris, pitWallTris, minY, maxY));
}

RA2_TEST(arena, dsltourney_unyield_saws_stay_static, StockAssets) {
    namespace fs = std::filesystem;
    const fs::path gmfPath = ctx.env.dslRoot / "Arenas" / "DSLTourney" / "DSLTourney.gmf";
    std::error_code ec;
    RA2_SKIP_IF(ctx.env.dslRoot.empty() || !fs::exists(gmfPath, ec), "DSL 2.1 DSLTourney.gmf not found");

    ra2::GmfModel gm = ra2::loadGmfFile(gmfPath.string());
    const ra2::GmfBodyTm* sawsBody = nullptr;
    for (const auto& b : gm.allBodies) {
        if (iequals(b.name, "saws")) { sawsBody = &b; break; }
    }
    RA2_REQUIRE(sawsBody);
    RA2_CHECK_GT(sawsBody->mass, 0.f);
    RA2_CHECK(sawsBody->unyield);
    bool hasConstraint = false;
    for (const auto& hg : gm.hinges) {
        if (iequals(hg.b1, "saws") || iequals(hg.b2, "saws")) hasConstraint = true;
    }
    for (const auto& pc : gm.pointConstraints) {
        if (iequals(pc.b1, "saws") || iequals(pc.b2, "saws")) hasConstraint = true;
    }
    for (const auto& dp : gm.dashpots) {
        if (iequals(dp.b1, "saws") || iequals(dp.b2, "saws")) hasConstraint = true;
    }
    RA2_CHECK(!hasConstraint);
    ctx.setNote(fmtNote("saws mass=%.1f unyield=%d constrained=%d", sawsBody->mass, sawsBody->unyield ? 1 : 0, hasConstraint ? 1 : 0));
}

RA2_TEST(arena, closed_solid_slab_and_room_winding, Unit) {
    using ra2::Mat4;
    using ra2::Vec3;
    using ra2::sim::shouldFlipArenaShellInward;

    struct MeshTmp {
        std::vector<Vec3> pv;
        std::vector<std::array<std::uint32_t, 3>> tris;
        void addOutwardBox(float x0, float y0, float z0, float x1, float y1, float z1) {
            const std::uint32_t base = static_cast<std::uint32_t>(pv.size());
            const Vec3 c{(x0 + x1) * 0.5f, (y0 + y1) * 0.5f, (z0 + z1) * 0.5f};
            pv.insert(pv.end(), {
                {x0, y0, z0}, {x1, y0, z0}, {x1, y1, z0}, {x0, y1, z0},
                {x0, y0, z1}, {x1, y0, z1}, {x1, y1, z1}, {x0, y1, z1},
            });
            const std::array<std::array<std::uint32_t, 3>, 12> faces = {{
                {0, 1, 2}, {0, 2, 3}, {4, 6, 5}, {4, 7, 6},
                {0, 4, 5}, {0, 5, 1}, {2, 6, 7}, {2, 7, 3},
                {0, 3, 7}, {0, 7, 4}, {1, 5, 6}, {1, 6, 2},
            }};
            for (auto f : faces) {
                const Vec3 &a = pv[base + f[0]], &b = pv[base + f[1]], &d = pv[base + f[2]];
                const Vec3 e1{b.x - a.x, b.y - a.y, b.z - a.z};
                const Vec3 e2{d.x - a.x, d.y - a.y, d.z - a.z};
                const Vec3 n{e1.y * e2.z - e1.z * e2.y, e1.z * e2.x - e1.x * e2.z, e1.x * e2.y - e1.y * e2.x};
                const Vec3 toF{(a.x + b.x + d.x) / 3.f - c.x, (a.y + b.y + d.y) / 3.f - c.y, (a.z + b.z + d.z) / 3.f - c.z};
                if (n.x * toF.x + n.y * toF.y + n.z * toF.z < 0.f) std::swap(f[1], f[2]);
                tris.push_back({base + f[0], base + f[1], base + f[2]});
            }
        }
        void boundsAndVol(Vec3& lo, Vec3& hi, double& vol6) const {
            lo = {1e9f, 1e9f, 1e9f};
            hi = {-1e9f, -1e9f, -1e9f};
            for (const Vec3& p : pv) {
                lo = {std::min(lo.x, p.x), std::min(lo.y, p.y), std::min(lo.z, p.z)};
                hi = {std::max(hi.x, p.x), std::max(hi.y, p.y), std::max(hi.z, p.z)};
            }
            const Vec3 ctr{(lo.x + hi.x) * 0.5f, (lo.y + hi.y) * 0.5f, (lo.z + hi.z) * 0.5f};
            vol6 = 0.0;
            for (const auto& t : tris) {
                const Vec3 &pa = pv[t[0]], &pb = pv[t[1]], &pc = pv[t[2]];
                const double ax = pa.x - ctr.x, ay = pa.y - ctr.y, az = pa.z - ctr.z;
                const double bx = pb.x - ctr.x, by = pb.y - ctr.y, bz = pb.z - ctr.z;
                const double cx = pc.x - ctr.x, cy = pc.y - ctr.y, cz = pc.z - ctr.z;
                vol6 += ax * (by * cz - bz * cy) + ay * (bz * cx - bx * cz) + az * (bx * cy - by * cx);
            }
        }
    };

    auto makeSpawn = [](float x, float y, float zJolt) {
        Mat4 m{};
        m.m[3][0] = x; m.m[3][1] = y; m.m[3][2] = -zJolt;
        return m;
    };

    // 1) Synthetic outward-wound hollow room box -> MUST flip inward.
    {
        MeshTmp room;
        room.addOutwardBox(-10.f, 0.f, -10.f, 10.f, 10.f, 10.f);
        Vec3 lo, hi; double vol6 = 0.0;
        room.boundsAndVol(lo, hi, vol6);
        RA2_CHECK_GT(vol6, 0.0);
        const std::vector<Mat4> spawns = {makeSpawn(0.f, 2.f, 0.f)};
        RA2_CHECK(shouldFlipArenaShellInward(room.pv, room.tris, lo, hi, vol6, &spawns));
    }
    // 2) Synthetic solid floor slab + solid raised perimeter wall -> MUST NOT flip.
    {
        MeshTmp slab;
        slab.addOutwardBox(-10.f, 0.f, -10.f, 10.f, 4.f, 10.f);
        slab.addOutwardBox(8.f, 4.f, -10.f, 10.f, 12.f, 10.f);
        Vec3 lo, hi; double vol6 = 0.0;
        slab.boundsAndVol(lo, hi, vol6);
        RA2_CHECK_GT(vol6, 0.0);
        const std::vector<Mat4> spawns = {makeSpawn(0.f, 6.f, 0.f)};
        RA2_CHECK(!shouldFlipArenaShellInward(slab.pv, slab.tris, lo, hi, vol6, &spawns));
    }
    // 3) Synthetic wall-only ring of 4 solid closed boxes (no floor under spawn) -> MUST NOT flip.
    {
        MeshTmp ring;
        ring.addOutwardBox(-10.f, 4.f, -10.f, -8.f, 12.f, 10.f);
        ring.addOutwardBox( 8.f, 4.f, -10.f, 10.f, 12.f, 10.f);
        ring.addOutwardBox(-8.f, 4.f, -10.f,  8.f, 12.f, -8.f);
        ring.addOutwardBox(-8.f, 4.f,   8.f,  8.f, 12.f, 10.f);
        Vec3 lo, hi; double vol6 = 0.0;
        ring.boundsAndVol(lo, hi, vol6);
        RA2_CHECK_GT(vol6, 0.0);
        const std::vector<Mat4> spawns = {makeSpawn(0.f, 6.f, 0.f)};
        RA2_CHECK(!shouldFlipArenaShellInward(ring.pv, ring.tris, lo, hi, vol6, &spawns));
    }

    // 4) Real arena checks (skipped gracefully if pack is absent on disk).
    auto checkRealArena = [&](const std::filesystem::path& gmfPath, const char* colName, bool expectedFlip) {
        std::error_code ec;
        if (!std::filesystem::is_regular_file(gmfPath, ec)) return;
        const ra2::GmfModel gm = ra2::loadGmfFile(gmfPath.string());
        std::vector<Mat4> spawns;
        for (const ra2::GmfObject& o : gm.objects) {
            if (o.type == 21 && iequals(o.attachType, "startpoint")) spawns.push_back(o.tm);
        }
        RA2_REQUIRE(!spawns.empty());
        const ra2::GmfBodyTm* body = nullptr;
        for (const auto& b : gm.allBodies) {
            if ((!b.geoproxy.empty() && iequals(b.geoproxy, colName)) || iequals(b.name, colName)) {
                body = &b;
                break;
            }
        }
        const ra2::GmfObject* col = nullptr;
        for (const auto& o : gm.objects) {
            if ((o.type == 2 || o.type == 24) && !o.mesh.faces.empty() && iequals(o.name, colName)) {
                col = &o;
                break;
            }
        }
        RA2_REQUIRE(body != nullptr && col != nullptr);
        const Mat4 w = body->tm;
        std::vector<Vec3> pv;
        pv.reserve(col->mesh.verts.size());
        Vec3 lo{1e9f, 1e9f, 1e9f}, hi{-1e9f, -1e9f, -1e9f};
        for (const Vec3& v : col->mesh.verts) {
            Vec3 p{
                v.x * w.m[0][0] + v.y * w.m[1][0] + v.z * w.m[2][0] + w.m[3][0],
                v.x * w.m[0][1] + v.y * w.m[1][1] + v.z * w.m[2][1] + w.m[3][1],
                -(v.x * w.m[0][2] + v.y * w.m[1][2] + v.z * w.m[2][2] + w.m[3][2]),
            };
            pv.push_back(p);
            lo = {std::min(lo.x, p.x), std::min(lo.y, p.y), std::min(lo.z, p.z)};
            hi = {std::max(hi.x, p.x), std::max(hi.y, p.y), std::max(hi.z, p.z)};
        }
        const bool trustNormals = ra2::sim::meshFaceNormalsCollinear(*col, w, pv);
        std::vector<std::array<std::uint32_t, 3>> tris;
        tris.reserve(col->mesh.faces.size());
        for (size_t fi = 0; fi < col->mesh.faces.size(); ++fi) {
            const auto& f = col->mesh.faces[fi];
            std::uint32_t i0 = static_cast<std::uint32_t>(f[0]);
            std::uint32_t i1 = static_cast<std::uint32_t>(f[1]);
            std::uint32_t i2 = static_cast<std::uint32_t>(f[2]);
            const Vec3 &a = pv[i0], &b = pv[i1], &c = pv[i2];
            const float cx = (b.y - a.y) * (c.z - a.z) - (b.z - a.z) * (c.y - a.y);
            const float cy = (b.z - a.z) * (c.x - a.x) - (b.x - a.x) * (c.z - a.z);
            const float cz = (b.x - a.x) * (c.y - a.y) - (b.y - a.y) * (c.x - a.x);
            if (cx * cx + cy * cy + cz * cz < 1e-12f) continue;
            if (trustNormals && fi < col->mesh.normals.size()) {
                const Vec3& fn0 = col->mesh.normals[fi][0];
                const Vec3 fn{
                    fn0.x * w.m[0][0] + fn0.y * w.m[1][0] + fn0.z * w.m[2][0],
                    fn0.x * w.m[0][1] + fn0.y * w.m[1][1] + fn0.z * w.m[2][1],
                    -(fn0.x * w.m[0][2] + fn0.y * w.m[1][2] + fn0.z * w.m[2][2]),
                };
                const float cLen = std::sqrt(cx * cx + cy * cy + cz * cz);
                const float fLen = std::sqrt(fn.x * fn.x + fn.y * fn.y + fn.z * fn.z);
                if (fLen > 1e-6f && (cx * fn.x + cy * fn.y + cz * fn.z) < -0.9f * cLen * fLen)
                    std::swap(i1, i2);
            }
            tris.push_back({i0, i1, i2});
        }
        const Vec3 ctr{(lo.x + hi.x) * 0.5f, (lo.y + hi.y) * 0.5f, (lo.z + hi.z) * 0.5f};
        double vol6 = 0.0;
        for (const auto& t : tris) {
            const Vec3 &pa = pv[t[0]], &pb = pv[t[1]], &pc = pv[t[2]];
            const double ax = pa.x - ctr.x, ay = pa.y - ctr.y, az = pa.z - ctr.z;
            const double bx = pb.x - ctr.x, by = pb.y - ctr.y, bz = pb.z - ctr.z;
            const double cx = pc.x - ctr.x, cy = pc.y - ctr.y, cz = pc.z - ctr.z;
            vol6 += ax * (by * cz - bz * cy) + ay * (bz * cx - bx * cz) + az * (bx * cy - by * cx);
        }
        RA2_CHECK_EQ(shouldFlipArenaShellInward(pv, tris, lo, hi, vol6, &spawns), expectedFlip);
    };

    checkRealArena(ctx.env.stockRoot / "Arenas" / "box" / "boxarena.gmf", "arena_collision", true);
    checkRealArena(ctx.env.stockRoot / "Arenas" / "compressor" / "compressor.gmf", "Collision Box", true);
    const std::filesystem::path rwRoot = ctx.env.repoRoot / "Robot Wars RA2 Mod+";
    checkRealArena(rwRoot / "Arenas" / "subway" / "sub.gmf", "ring_collision", false);
    checkRealArena(rwRoot / "Arenas" / "rwstudio7" / "rwstudio7.gmf", "ring_collision", false);
    checkRealArena(rwRoot / "Arenas" / "rwstudio7" / "rwstudio7.gmf", "arena_collision", false);
    checkRealArena(rwRoot / "Arenas" / "tokyo" / "tokyorooftoparena.gmf", "ring_collision", false);
    checkRealArena(rwRoot / "Arenas" / "tokyo" / "tokyorooftoparena.gmf", "arena_collision", false);
    ctx.setNote("synthetic + Stock/RWRA2 shell winding checks passed");
}

RA2_TEST(arena, reject_zup_rotated_gmf_normals, Unit) {
    using ra2::GmfBodyTm;
    using ra2::GmfModel;
    using ra2::GmfObject;
    using ra2::Mat4;
    using ra2::Vec3;
    using ra2::sim::meshFaceNormalsCollinear;

    auto makeBoxObj = [](bool rotateNormalsZUp) {
        GmfObject o;
        o.type = 2;
        o.mesh.verts = {
            {-1.f, -1.f, -1.f}, {1.f, -1.f, -1.f}, {1.f, 1.f, -1.f}, {-1.f, 1.f, -1.f},
            {-1.f, -1.f,  1.f}, {1.f, -1.f,  1.f}, {1.f, 1.f,  1.f}, {-1.f, 1.f,  1.f},
        };
        const std::array<std::array<int, 3>, 12> faces = {{
            {0, 1, 2}, {0, 2, 3}, {4, 6, 5}, {4, 7, 6},
            {0, 4, 5}, {0, 5, 1}, {2, 6, 7}, {2, 7, 3},
            {0, 3, 7}, {0, 7, 4}, {1, 5, 6}, {1, 6, 2},
        }};
        for (auto f : faces) {
            const Vec3 &a = o.mesh.verts[f[0]], &b = o.mesh.verts[f[1]], &c = o.mesh.verts[f[2]];
            const Vec3 e1{b.x - a.x, b.y - a.y, b.z - a.z};
            const Vec3 e2{c.x - a.x, c.y - a.y, c.z - a.z};
            Vec3 n{e1.y * e2.z - e1.z * e2.y, e1.z * e2.x - e1.x * e2.z, e1.x * e2.y - e1.y * e2.x};
            const Vec3 fc{(a.x + b.x + c.x) / 3.f, (a.y + b.y + c.y) / 3.f, (a.z + b.z + c.z) / 3.f};
            if (n.x * fc.x + n.y * fc.y + n.z * fc.z < 0.f) {
                std::swap(f[1], f[2]);
                n = {-n.x, -n.y, -n.z};
            }
            const float L = std::sqrt(n.x * n.x + n.y * n.y + n.z * n.z);
            n = {n.x / L, n.y / L, n.z / L};
            if (rotateNormalsZUp) {
                // Simulate 3ds Max Z-up normal export rotated 90 deg around X.
                n = {n.x, -n.z, n.y};
            } else {
                // Valid Y-up face normals pointing strictly opposite (triggers valid flip).
                n = {-n.x, -n.y, -n.z};
            }
            o.mesh.faces.push_back({f[0], f[1], f[2], 0});
            o.mesh.normals.push_back({n, n, n, n});
        }
        return o;
    };
    auto toJoltVerts = [](const GmfObject& o, const Mat4& w) {
        std::vector<Vec3> pv;
        pv.reserve(o.mesh.verts.size());
        for (const Vec3& v : o.mesh.verts) {
            pv.push_back({
                v.x * w.m[0][0] + v.y * w.m[1][0] + v.z * w.m[2][0] + w.m[3][0],
                v.x * w.m[0][1] + v.y * w.m[1][1] + v.z * w.m[2][1] + w.m[3][1],
                -(v.x * w.m[0][2] + v.y * w.m[1][2] + v.z * w.m[2][2] + w.m[3][2]),
            });
        }
        return pv;
    };

    const Mat4 id{};
    const GmfObject validBox = makeBoxObj(false);
    RA2_CHECK(meshFaceNormalsCollinear(validBox, id, toJoltVerts(validBox, id)));
    const GmfObject zupBox = makeBoxObj(true);
    RA2_CHECK(!meshFaceNormalsCollinear(zupBox, id, toJoltVerts(zupBox, id)));

    auto findBodyCol = [](const GmfModel& gm, const char* colName, const GmfBodyTm*& outB, const GmfObject*& outO) {
        outB = nullptr; outO = nullptr;
        for (const auto& b : gm.allBodies) {
            if ((!b.geoproxy.empty() && iequals(b.geoproxy, colName)) || iequals(b.name, colName)) { outB = &b; break; }
        }
        for (const auto& o : gm.objects) {
            if ((o.type == 2 || o.type == 24) && !o.mesh.faces.empty() && iequals(o.name, colName)) { outO = &o; break; }
        }
    };

    std::error_code ec;
    const std::filesystem::path rw2016 = ctx.env.repoRoot / "RA2 RW2004" / "Arenas" / "robotwars2016" / "robotwars2016.gmf";
    if (std::filesystem::is_regular_file(rw2016, ec)) {
        const GmfModel gm = ra2::loadGmfFile(rw2016.string());
        const GmfBodyTm* b = nullptr;
        const GmfObject* o = nullptr;
        findBodyCol(gm, "arena_collision", b, o);
        RA2_REQUIRE(b != nullptr && o != nullptr);
        RA2_CHECK(!meshFaceNormalsCollinear(*o, b->tm, toJoltVerts(*o, b->tm)));

        findBodyCol(gm, "ring_collision", b, o);
        RA2_REQUIRE(b != nullptr && o != nullptr);
        const std::vector<Vec3> pv = toJoltVerts(*o, b->tm);
        RA2_CHECK(!meshFaceNormalsCollinear(*o, b->tm, pv));

        // Every connected component of ring_collision must keep positive outward volume with raw winding.
        std::vector<int> uf(pv.size());
        for (size_t i = 0; i < pv.size(); ++i) uf[i] = static_cast<int>(i);
        auto find = [&](int x) { while (uf[x] != x) { uf[x] = uf[uf[x]]; x = uf[x]; } return x; };
        for (const auto& f : o->mesh.faces) {
            const int r0 = find(f[0]), r1 = find(f[1]), r2 = find(f[2]);
            uf[r1] = r0; uf[r2] = r0;
        }
        std::map<int, std::vector<std::array<int, 3>>> comps;
        for (const auto& f : o->mesh.faces) comps[find(f[0])].push_back({f[0], f[1], f[2]});
        RA2_CHECK_EQ(comps.size(), size_t{28});
        for (const auto& kv : comps) {
            const Vec3& ref = pv[kv.second[0][0]];
            double vol6 = 0.0;
            for (const auto& t : kv.second) {
                const Vec3 &pa = pv[t[0]], &pb = pv[t[1]], &pc = pv[t[2]];
                const double ax = pa.x - ref.x, ay = pa.y - ref.y, az = pa.z - ref.z;
                const double bx = pb.x - ref.x, by = pb.y - ref.y, bz = pb.z - ref.z;
                const double cx = pc.x - ref.x, cy = pc.y - ref.y, cz = pc.z - ref.z;
                vol6 += ax * (by * cz - bz * cy) + ay * (bz * cx - bx * cz) + az * (bx * cy - by * cx);
            }
            RA2_CHECK_GT(vol6, 0.0);
        }
    }

    const std::filesystem::path cave = ctx.env.dslRoot / "Arenas" / "DSLCaveArena" / "DSLCaveArena.gmf";
    if (!ctx.env.dslRoot.empty() && std::filesystem::is_regular_file(cave, ec)) {
        const GmfModel gm = ra2::loadGmfFile(cave.string());
        const GmfBodyTm* b = nullptr;
        const GmfObject* o = nullptr;
        findBodyCol(gm, "arena_collision", b, o);
        RA2_REQUIRE(b != nullptr && o != nullptr);
        RA2_CHECK(meshFaceNormalsCollinear(*o, b->tm, toJoltVerts(*o, b->tm)));
    }
    ctx.setNote("synthetic + RW2016 Z-up rejection + DSLCaveArena Y-up trust passed");
}

RA2_TEST(arena, catalog_top_level_py_and_no_cross_dir_hijack, ModAssets) {
    namespace fs = std::filesystem;
    std::error_code ec;
    const fs::path rw2004Root = ctx.env.repoRoot / "RA2 RW2004";
    const fs::path stockRoot = ctx.env.decompOrStockRoot();
    const bool hasRw2004 = fs::is_directory(rw2004Root / "Arenas", ec);
    const bool hasStock = !stockRoot.empty() && fs::is_directory(stockRoot / "Arenas", ec);
    RA2_SKIP_IF(!hasRw2004 && !hasStock, "Neither RA2 RW2004 nor Stock Arenas directory found");

    size_t rwCount = 0;
    size_t stockCount = 0;

    if (hasRw2004) {
        const auto entries = ra2::scanArenaEntries("", rw2004Root.string());
        rwCount = entries.size();
        RA2_CHECK_GT(entries.size(), size_t{0});

        int ebDirCount = 0;
        int awTourneyCount = 0;
        int rwSeries1Count = 0;
        for (const auto& ae : entries) {
            const std::string relLow = toLowerAscii(ae.rel);
            if (relLow.rfind("eb_games_australia/", 0) == 0) {
                ++ebDirCount;
                RA2_CHECK_EQ(relLow, std::string("eb_games_australia/ebgames.gmf"));
                RA2_CHECK_EQ(ae.name, std::string("Robot Wars at EB Games"));
            }
            const std::string ebTail = "eb_games_australia.gmf";
            const std::string rwEbTail = "rw_ebgames.gmf";
            RA2_CHECK(relLow.size() < ebTail.size() || relLow.compare(relLow.size() - ebTail.size(), ebTail.size(), ebTail) != 0);
            RA2_CHECK(relLow.size() < rwEbTail.size() || relLow.compare(relLow.size() - rwEbTail.size(), rwEbTail.size(), rwEbTail) != 0);
            RA2_CHECK_NE(ae.name, std::string("EB Games Australia"));
            RA2_CHECK(relLow.find("/backup/") == std::string::npos);

            if (ae.name == "AW Tournament Arena") {
                ++awTourneyCount;
                RA2_CHECK_EQ(relLow, std::string("tourney_aw/tourneyaw.gmf"));
            }
            if (ae.name == "Robot Wars Series 1") {
                ++rwSeries1Count;
                RA2_CHECK(relLow.rfind("urlclassic/", 0) != 0);
            }
        }
        RA2_CHECK_EQ(ebDirCount, 1);
        RA2_CHECK_EQ(awTourneyCount, 1);
        RA2_CHECK_LE(rwSeries1Count, 1);
    }

    if (hasStock) {
        const auto stockEntries = ra2::scanArenaEntries("", stockRoot.string());
        stockCount = stockEntries.size();
        RA2_CHECK_GT(stockEntries.size(), size_t{0});
    }

    ctx.setNote(fmtNote("rw2004=", rwCount, " stock=", stockCount));
}

RA2_TEST(arena, search_filter_matching, Unit) {
    ra2::ArenaEntry a;
    a.name = "Robot Wars at EB Games";
    a.rel = "eb_games_australia/ebgames.gmf";
    ra2::ArenaEntry b;
    b.name = "Abandoned Subway";
    b.rel = "subway/sub.gmf";

    RA2_CHECK(ra2::matchesArenaSearch(a, ""));
    RA2_CHECK(ra2::matchesArenaSearch(a, "eb games"));
    RA2_CHECK(ra2::matchesArenaSearch(a, "AUSTRALIA robot"));
    RA2_CHECK(ra2::matchesArenaSearch(a, "ebgames.gmf"));
    RA2_CHECK(!ra2::matchesArenaSearch(a, "subway"));
    RA2_CHECK(ra2::matchesArenaSearch(b, "sub"));
    RA2_CHECK(!ra2::matchesArenaSearch(b, "eb games"));
}

RA2_TEST(arena, rwarena3_wall_normals_and_containment, ModAssets) {
    using namespace ra2;
    using namespace ra2::sim;

    auto makeBoxWithMode = [](int mode) {
        // mode 0: all matching (+1), mode 1: Z inverted only (mixed sign), mode 2: all inverted (-1)
        GmfObject o;
        o.type = 2;
        o.mesh.verts = {
            {-1, -1, -1}, { 1, -1, -1}, { 1,  1, -1}, {-1,  1, -1},
            {-1, -1,  1}, { 1, -1,  1}, { 1,  1,  1}, {-1,  1,  1},
        };
        o.mesh.faces = {
            {0, 2, 1, 0}, {0, 3, 2, 0}, // -Z
            {4, 5, 6, 0}, {4, 6, 7, 0}, // +Z
            {0, 1, 5, 0}, {0, 5, 4, 0}, // -Y
            {3, 6, 2, 0}, {3, 7, 6, 0}, // +Y
            {0, 4, 7, 0}, {0, 7, 3, 0}, // -X
            {1, 2, 6, 0}, {1, 6, 5, 0}, // +X
        };
        const Vec3 fn[6] = {
            {0, 0, -1}, {0, 0, 1}, {0, -1, 0}, {0, 1, 0}, {-1, 0, 0}, {1, 0, 0},
        };
        for (size_t fi = 0; fi < o.mesh.faces.size(); ++fi) {
            const Vec3 base = fn[fi / 2];
            Vec3 n = base;
            if (mode == 1 && (fi / 2) < 2) n = {-base.x, -base.y, -base.z};
            else if (mode == 2) n = {-base.x, -base.y, -base.z};
            o.mesh.normals.push_back({n, n, n});
        }
        return o;
    };
    auto toJoltVerts = [](const GmfObject& o, const Mat4& w) {
        std::vector<Vec3> pv;
        pv.reserve(o.mesh.verts.size());
        for (const Vec3& v : o.mesh.verts) {
            pv.push_back({
                v.x * w.m[0][0] + v.y * w.m[1][0] + v.z * w.m[2][0] + w.m[3][0],
                v.x * w.m[0][1] + v.y * w.m[1][1] + v.z * w.m[2][1] + w.m[3][1],
                -(v.x * w.m[0][2] + v.y * w.m[1][2] + v.z * w.m[2][2] + w.m[3][2]),
            });
        }
        return pv;
    };
    auto findBodyCol = [](const GmfModel& gm, const char* colName, const GmfBodyTm*& outB, const GmfObject*& outO) {
        outB = nullptr; outO = nullptr;
        for (const auto& b : gm.allBodies) {
            if ((!b.geoproxy.empty() && iequals(b.geoproxy, colName)) || iequals(b.name, colName)) { outB = &b; break; }
        }
        for (const auto& o : gm.objects) {
            if ((o.type == 2 || o.type == 24) && !o.mesh.faces.empty() && iequals(o.name, colName)) { outO = &o; break; }
        }
    };

    const Mat4 id{};
    const GmfObject goodBox = makeBoxWithMode(0);
    const GmfObject mixedZBox = makeBoxWithMode(1);
    const GmfObject allNegBox = makeBoxWithMode(2);
    RA2_CHECK(meshFaceNormalsCollinear(goodBox, id, toJoltVerts(goodBox, id)));
    RA2_CHECK(!meshFaceNormalsCollinear(mixedZBox, id, toJoltVerts(mixedZBox, id)));
    RA2_CHECK(meshFaceNormalsCollinear(allNegBox, id, toJoltVerts(allNegBox, id)));

    std::error_code ec;
    const std::filesystem::path rw3Path = ctx.env.repoRoot / "RA2 RW2004" / "Arenas" / "lt_rwarena" / "rwarena3.gmf";
    const std::filesystem::path rw1Path = ctx.env.dslRoot / "Arenas" / "lt_rwarena" / "rwarena.gmf";
    RA2_SKIP_IF(!std::filesystem::is_regular_file(rw3Path, ec), "RA2 RW2004 rwarena3.gmf not found");

    const GmfModel gm3 = ra2::loadGmfFile(rw3Path.string());
    const GmfBodyTm* b3 = nullptr;
    const GmfObject* o3 = nullptr;
    findBodyCol(gm3, "arena_collision", b3, o3);
    RA2_REQUIRE(b3 != nullptr && o3 != nullptr);

    const std::vector<Vec3> pv3 = toJoltVerts(*o3, b3->tm);
    RA2_CHECK(!meshFaceNormalsCollinear(*o3, b3->tm, pv3));

    if (!ctx.env.dslRoot.empty() && std::filesystem::is_regular_file(rw1Path, ec)) {
        const GmfModel gm1 = ra2::loadGmfFile(rw1Path.string());
        const GmfBodyTm* b1 = nullptr;
        const GmfObject* o1 = nullptr;
        findBodyCol(gm1, "arena_collision", b1, o1);
        RA2_REQUIRE(b1 != nullptr && o1 != nullptr);
        RA2_CHECK(meshFaceNormalsCollinear(*o1, b1->tm, toJoltVerts(*o1, b1->tm)));
    }

    // Build Jolt static mesh with raw winding (since trustFaceNormals == false) + patchRwarenaWallSeams.
    std::vector<float> colVerts;
    std::vector<std::uint32_t> colIdx;
    Vec3 lo{1e9f, 1e9f, 1e9f}, hi{-1e9f, -1e9f, -1e9f};
    colVerts.reserve(pv3.size() * 3);
    for (const Vec3& p : pv3) {
        lo = {std::min(lo.x, p.x), std::min(lo.y, p.y), std::min(lo.z, p.z)};
        hi = {std::max(hi.x, p.x), std::max(hi.y, p.y), std::max(hi.z, p.z)};
        colVerts.insert(colVerts.end(), {p.x, p.y, p.z});
    }
    std::vector<std::array<std::uint32_t, 3>> proxyTris;
    for (const auto& f : o3->mesh.faces) {
        const std::uint32_t i0 = static_cast<std::uint32_t>(f[0]);
        const std::uint32_t i1 = static_cast<std::uint32_t>(f[1]);
        const std::uint32_t i2 = static_cast<std::uint32_t>(f[2]);
        if (i0 >= pv3.size() || i1 >= pv3.size() || i2 >= pv3.size()) continue;
        proxyTris.push_back({i0, i1, i2});
    }
    const Vec3 ctr{(lo.x + hi.x) * 0.5f, (lo.y + hi.y) * 0.5f, (lo.z + hi.z) * 0.5f};
    double vol6 = 0.0;
    for (const auto& t : proxyTris) {
        const Vec3 &pa = pv3[t[0]], &pb = pv3[t[1]], &pc = pv3[t[2]];
        const double ax = pa.x - ctr.x, ay = pa.y - ctr.y, az = pa.z - ctr.z;
        const double bx = pb.x - ctr.x, by = pb.y - ctr.y, bz = pb.z - ctr.z;
        const double cx = pc.x - ctr.x, cy = pc.y - ctr.y, cz = pc.z - ctr.z;
        vol6 += ax * (by * cz - bz * cy) + ay * (bz * cx - bx * cz) + az * (bx * cy - by * cx);
    }
    std::vector<Mat4> spawns;
    for (const GmfObject& o : gm3.objects) {
        if (o.type == 21 && iequals(o.attachType, "startpoint")) {
            spawns.push_back(o.tm);
        }
    }
    if (spawns.empty()) {
        Mat4 sp{};
        sp.m[3][1] = 0.5f;
        spawns.push_back(sp);
    }
    RA2_CHECK(!shouldFlipArenaShellInward(pv3, proxyTris, lo, hi, vol6, &spawns));
    for (const auto& t : proxyTris) {
        colIdx.insert(colIdx.end(), {t[0], t[1], t[2]});
    }
    patchRwarenaWallSeams(colVerts, colIdx);

    PhysicsWorld world;
    world.addStaticMesh(colVerts, colIdx);

    auto testWallPush = [&](V3 start, V3 vel) -> V3 {
        const BodyId bid = world.addDynamicBox({0.4f, 0.35f, 0.4f}, start, 80.f);
        for (int i = 0; i < 120; ++i) {
            world.setLinearVelocity(bid, vel);
            world.advance(PhysicsWorld::kStep);
        }
        return world.position(bid);
    };

    const V3 northEnd = testWallPush({ 3.0f, 0.5f,  13.0f}, {  0.f, 0.f,  18.f});
    const V3 southEnd = testWallPush({ 3.0f, 0.5f, -13.0f}, {  0.f, 0.f, -18.f});
    const V3 eastEnd  = testWallPush({ 17.0f, 0.5f,  0.0f}, { 18.f, 0.f,   0.f});
    const V3 westEnd  = testWallPush({-17.0f, 0.5f,  0.0f}, {-18.f, 0.f,   0.f});
    RA2_CHECK_LT(northEnd.z,  16.0f);
    RA2_CHECK_GT(southEnd.z, -16.0f);
    RA2_CHECK_LT(eastEnd.x,   20.0f);
    RA2_CHECK_GT(westEnd.x,  -20.0f);

    // Pit floor & shaft containment (Z-mirrored pit at x in [7.99, 11.99], z in [2.00, 5.99]).
    const BodyId pitBox = world.addDynamicBox({0.4f, 0.35f, 0.4f}, {10.0f, -0.5f, 4.0f}, 80.f);
    for (int i = 0; i < 240; ++i) {
        world.advance(PhysicsWorld::kStep);
    }
    const V3 pitEnd = world.position(pitBox);
    RA2_CHECK_GT(pitEnd.y, -4.1f);
    RA2_CHECK_LT(pitEnd.y, -3.0f);
    RA2_CHECK_GT(pitEnd.x,  7.9f);
    RA2_CHECK_LT(pitEnd.x, 12.1f);
    RA2_CHECK_GT(pitEnd.z,  1.9f);
    RA2_CHECK_LT(pitEnd.z,  6.1f);

    ctx.setNote("mixed-sign rejected + rwarena3 N/S/E/W walls & pit contained");
}

RA2_TEST(arena, rw_series1_fencecorner_solid_winding, ModAssets) {
    namespace fs = std::filesystem;
    using namespace ra2::sim;
    const fs::path rw2004 = fs::path(ctx.env.stockRoot).parent_path() / "RA2 RW2004";
    const fs::path gmfPath = rw2004 / "Arenas" / "robotwarsseries1" / "robotwars1.gmf";
    std::error_code ec;
    RA2_SKIP_IF(!fs::is_regular_file(gmfPath, ec), "RA2 RW2004 robotwars1.gmf not installed");

    const ra2::GmfModel gm = ra2::loadGmfFile(gmfPath.string());
    const ra2::GmfObject* fcObj = nullptr;
    for (const ra2::GmfObject& o : gm.objects) {
        if ((o.type == 2 || o.type == 24) && iequals(o.name, "fencecorner")) {
            fcObj = &o;
            break;
        }
    }
    RA2_REQUIRE(fcObj != nullptr);

    std::vector<float> colVerts;
    std::vector<std::uint32_t> colIdx;
    int instanceCount = 0;
    for (const ra2::GmfBodyTm& b : gm.allBodies) {
        if (!iequals(b.name, "fencecorner")) continue;
        std::vector<ra2::Vec3> pv;
        pv.reserve(fcObj->mesh.verts.size());
        ra2::Vec3 ctr{0.f, 0.f, 0.f};
        for (const ra2::Vec3& v : fcObj->mesh.verts) {
            ra2::Vec3 p{
                v.x * b.tm.m[0][0] + v.y * b.tm.m[1][0] + v.z * b.tm.m[2][0] + b.tm.m[3][0],
                v.x * b.tm.m[0][1] + v.y * b.tm.m[1][1] + v.z * b.tm.m[2][1] + b.tm.m[3][1],
                -(v.x * b.tm.m[0][2] + v.y * b.tm.m[1][2] + v.z * b.tm.m[2][2] + b.tm.m[3][2]),
            };
            ctr.x += p.x; ctr.y += p.y; ctr.z += p.z;
            pv.push_back(p);
        }
        ctr.x /= static_cast<float>(pv.size());
        ctr.y /= static_cast<float>(pv.size());
        ctr.z /= static_cast<float>(pv.size());
        // Closed watertight frustum with inverted front-wall normals must NOT trigger selective face flipping.
        RA2_CHECK(!meshFaceNormalsCollinear(*fcObj, b.tm, pv));

        double vol6 = 0.0;
        const std::uint32_t base = static_cast<std::uint32_t>(colVerts.size() / 3);
        for (const ra2::Vec3& p : pv) colVerts.insert(colVerts.end(), {p.x, p.y, p.z});
        for (const auto& f : fcObj->mesh.faces) {
            const ra2::Vec3 &pa = pv[f[0]], &pb = pv[f[1]], &pc = pv[f[2]];
            const double ax = pa.x - ctr.x, ay = pa.y - ctr.y, az = pa.z - ctr.z;
            const double bx = pb.x - ctr.x, by = pb.y - ctr.y, bz = pb.z - ctr.z;
            const double cx = pc.x - ctr.x, cy = pc.y - ctr.y, cz = pc.z - ctr.z;
            vol6 += ax * (by * cz - bz * cy) + ay * (bz * cx - bx * cz) + az * (bx * cy - by * cx);
            colIdx.insert(colIdx.end(), {
                base + static_cast<std::uint32_t>(f[0]),
                base + static_cast<std::uint32_t>(f[1]),
                base + static_cast<std::uint32_t>(f[2]),
            });
        }
        RA2_CHECK_GT(vol6 / 6.0, 8.0);
        ++instanceCount;
    }
    RA2_CHECK_EQ(instanceCount, 4);

    // Ensure a physics box pushed into each fencecorner front face cannot clip inside.
    PhysicsWorld world;
    RA2_REQUIRE_NE(world.addStaticMesh(colVerts, colIdx), kInvalidBody);
    int blocked = 0;
    for (const ra2::GmfBodyTm& b : gm.allBodies) {
        if (!iequals(b.name, "fencecorner")) continue;
        const float cx = b.tm.m[3][0], cy = b.tm.m[3][1] + 0.5f, cz = -b.tm.m[3][2];
        const float dirToCorner = (cx > 0.f) ? 1.f : -1.f;
        const BodyId box = world.addDynamicBox({0.2f, 0.2f, 0.2f}, {cx - dirToCorner * 3.0f, cy, cz}, 40.f);
        for (int i = 0; i < 80; ++i) {
            world.setLinearVelocity(box, {dirToCorner * 12.f, 0.f, 0.f});
            world.advance(PhysicsWorld::kStep);
        }
        const float endX = world.position(box).x;
        const float distFromCenter = std::fabs(endX - cx);
        RA2_CHECK_GT(distFromCenter, 1.0f);
        if (distFromCenter > 1.0f) ++blocked;
    }
    ctx.setNote(fmtNote("instances=%d blocked=%d", instanceCount, blocked));
}
