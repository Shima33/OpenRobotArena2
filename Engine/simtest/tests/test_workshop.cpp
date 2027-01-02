#include "test_harness.hpp"

#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <iterator>
#include <set>
#include <sstream>
#include <string>
#include <vector>

#include "formats/bot.hpp"
#include "formats/gmf.hpp"
#include "game/chassis_builder.hpp"
#include "game/component_placer.hpp"
#include "game/paint_shop.hpp"
#include "game/team_hq.hpp"
#include "game/weight_class.hpp"
#include "game/wiring_editor.hpp"
#include "scene/bot_assembly.hpp"
#include "sim/arena_hulls.hpp"
#include "sim/physics_world.hpp"

using ra2::test::fmtNote;
using ra2::test::ScopedTempDir;

RA2_TEST(workshop, team_hq_unit, Unit) {
    namespace fs = std::filesystem;
    ScopedTempDir tmp("teamhq");
    std::error_code ec;

    // 1. Canonical blank .bot template & header/thumb round-trip (zero dependency on mutable Teams/).
    const fs::path blankP = tmp / "blank.bot";
    RA2_REQUIRE(ra2::writeBlankBotFile(blankP.string(), "SmokeBlank"));
    const ra2::Bot b0 = ra2::loadBotFile(blankP.string());
    RA2_CHECK_EQ(b0.version, std::string("1.12"));
    RA2_CHECK_EQ(b0.weightClass, 0);
    RA2_CHECK(!ra2::botHasChassisMesh(b0));
    RA2_CHECK(b0.thumbTga.empty());

    {
        std::string hName;
        int hCls = -1;
        std::vector<uint8_t> hThumb;
        RA2_CHECK(ra2::loadBotHeaderAndThumb(blankP.string(), hName, hCls, hThumb));
        RA2_CHECK_EQ(hName, std::string("SmokeBlank"));
        RA2_CHECK_EQ(hCls, 0);
        RA2_CHECK(hThumb.empty());
    }

    std::vector<uint8_t> rgba(128u * 128u * 4u, 200u);
    const auto fakeTga = ra2::encodeTga32TopDown(128, 128, rgba.data());
    RA2_REQUIRE(ra2::updateBotOverviewFile(blankP.string(), "RenamedBlank", 1, 1.57f, &fakeTga));
    const ra2::Bot b1 = ra2::loadBotFile(blankP.string());
    RA2_CHECK(!ra2::botHasChassisMesh(b0));
    RA2_CHECK_EQ(b1.name, std::string("RenamedBlank"));
    RA2_CHECK_EQ(b1.weightClass, 1);
    RA2_CHECK_NEAR(b1.orientation, 1.57f, 1e-3f);
    RA2_CHECK_EQ(b1.thumbTga.size(), fakeTga.size());

    // 2. Synthetic built bot with chassis + thumbnail + armor (used as an immutable import fixture).
    const fs::path builtFixture = tmp / "fixture_built.bot";
    RA2_REQUIRE(ra2::writeBlankBotFile(builtFixture.string(), "FixtureBot"));
    const auto rect = ra2::chassis::makeRectangleOutline(400.f, 300.f);
    const ra2::BotArmorSpec alum{1, 10.f, 200.f};
    RA2_REQUIRE(ra2::saveBotChassisStructureFile(builtFixture.string(), rect, rect, 0.50f, alum, 0));
    RA2_REQUIRE(ra2::updateBotOverviewFile(builtFixture.string(), "FixtureBot", 0, 0.25f, &fakeTga, &alum));
    {
        std::string hName;
        int hCls = -1;
        std::vector<uint8_t> hThumb;
        RA2_CHECK(ra2::loadBotHeaderAndThumb(builtFixture.string(), hName, hCls, hThumb));
        RA2_CHECK_EQ(hName, std::string("FixtureBot"));
        RA2_CHECK_EQ(hCls, 0);
        RA2_CHECK_EQ(hThumb.size(), 18u + 128u * 128u * 4u);
    }

    // 3. TeamHqStore full CRUD + reload + export + scrap + character-cap clamping.
    const fs::path fakeRetail = tmp / "retail_seed";
    fs::create_directories(fakeRetail / "Teams", ec);
    const fs::path storeDir = tmp / "teams";
    const fs::path exportDir = tmp / "exports";

    ra2::TeamHqStore st;
    RA2_REQUIRE(st.init(storeDir, fakeRetail));
    const int seededCount = static_cast<int>(st.teams().size());
    RA2_CHECK_GE(seededCount, 1);

    const int newIdx = st.createTeam("SmokeSquad", "Testing HQ", "orange_skull.bmp");
    RA2_REQUIRE_GE(newIdx, 0);
    RA2_CHECK(st.editTeam(newIdx, "SmokeSquad2", "Updated Motto", "alien head.bmp"));
    RA2_CHECK(st.ensureBlankBotInSlot(newIdx, 2));
    RA2_CHECK(st.importBotToSlot(newIdx, 0, builtFixture));

    fs::path exportedP;
    RA2_CHECK(st.exportBotFromSlot(newIdx, 0, exportDir, exportedP));
    RA2_CHECK(fs::is_regular_file(exportedP, ec));
    RA2_CHECK(st.scrapBotSlot(newIdx, 2));
    RA2_CHECK(!st.teams()[newIdx].hasSlot[2]);

    ra2::TeamHqStore st2;
    RA2_REQUIRE(st2.init(storeDir, fakeRetail));
    RA2_CHECK_EQ(static_cast<int>(st2.teams().size()), seededCount + 1);
    RA2_CHECK_EQ(st2.teams()[newIdx].name, std::string("SmokeSquad2"));
    RA2_CHECK_EQ(st2.teams()[newIdx].motto, std::string("Updated Motto"));
    RA2_CHECK(st2.teams()[newIdx].hasSlot[0]);
    RA2_CHECK(!st2.teams()[newIdx].hasSlot[2]);
    RA2_CHECK(st2.deleteTeam(newIdx));
    RA2_CHECK_EQ(static_cast<int>(st2.teams().size()), seededCount);

    // Character caps (30 / 80 / 30)
    RA2_CHECK_EQ(ra2::kMaxTeamNameLen, 30);
    RA2_CHECK_EQ(ra2::kMaxTeamMottoLen, 80);
    RA2_CHECK_EQ(ra2::kMaxBotNameLen, 30);
    const int capIdx = st2.createTeam(std::string(60, 'A'), std::string(150, 'B'), "orange_skull.bmp");
    RA2_REQUIRE_GE(capIdx, 0);
    RA2_CHECK_EQ(st2.teams()[capIdx].name.size(), size_t{30});
    RA2_CHECK_EQ(st2.teams()[capIdx].motto.size(), size_t{80});
    RA2_CHECK(st2.editTeam(capIdx, std::string(55, 'C'), std::string(140, 'D'), "orange_skull.bmp"));
    RA2_CHECK_EQ(st2.teams()[capIdx].name.size(), size_t{30});
    RA2_CHECK_EQ(st2.teams()[capIdx].motto.size(), size_t{80});
    RA2_CHECK(st2.deleteTeam(capIdx));

    const fs::path botCapP = tmp / "bot_cap.bot";
    RA2_REQUIRE(ra2::writeBlankBotFile(botCapP.string(), std::string(50, 'X')));
    RA2_REQUIRE(ra2::updateBotOverviewFile(botCapP.string(), std::string(50, 'Y'), 0, 0.f, nullptr));
    RA2_CHECK_EQ(ra2::loadBotFile(botCapP.string()).name.size(), size_t{30});
}

RA2_TEST(workshop, stock_bot_io, StockAssets) {
    namespace fs = std::filesystem;
    RA2_SKIP_IF(!ctx.env.hasStock(), "Stock assets not found");
    // Only use immutable shipped AI / Robot Designs bots — never mutable user Teams/.
    const fs::path fullStock = ctx.env.findImmutableStockBotWithThumb();
    RA2_SKIP_IF(fullStock.empty(), "No immutable stock .bot with 128x128 thumbnail found");

    ScopedTempDir tmp("stockbot");
    std::error_code ec;
    const fs::path fullCopy = tmp / "full.bot";
    fs::copy_file(fullStock, fullCopy, fs::copy_options::overwrite_existing, ec);
    RA2_REQUIRE(!ec);

    std::string hName;
    int hCls = -1;
    std::vector<uint8_t> hThumb;
    RA2_CHECK(ra2::loadBotHeaderAndThumb(fullStock.string(), hName, hCls, hThumb));
    RA2_CHECK_EQ(hThumb.size(), 18u + 128u * 128u * 4u);

    const ra2::Bot orig = ra2::loadBotFile(fullCopy.string());
    RA2_CHECK_EQ(orig.thumbTga.size(), 18u + 128u * 128u * 4u);

    std::vector<uint8_t> rgba(128u * 128u * 4u, 128u);
    const auto fakeTga = ra2::encodeTga32TopDown(128, 128, rgba.data());
    const ra2::BotArmorSpec steelArmor{2, 20.f, 350.f};
    RA2_REQUIRE(ra2::updateBotOverviewFile(fullCopy.string(), "StockRenamed", orig.weightClass, 2.25f, &fakeTga, &steelArmor));

    const ra2::Bot after = ra2::loadBotFile(fullCopy.string());
    const ra2::BotComponent* chAfter = nullptr;
    for (const auto& c : after.components) {
        if (c.type == "Chassis") { chAfter = &c; break; }
    }
    RA2_CHECK_EQ(after.name, std::string("StockRenamed"));
    RA2_CHECK_EQ(after.version, orig.version);
    RA2_CHECK_EQ(after.components.size(), orig.components.size());
    RA2_CHECK_EQ(after.controls.size(), orig.controls.size());
    RA2_CHECK_EQ(after.links.size(), orig.links.size());
    RA2_CHECK_NEAR(after.orientation, 2.25f, 1e-3f);
    RA2_CHECK_EQ(after.thumbTga.size(), fakeTga.size());
    RA2_REQUIRE(chAfter != nullptr);
    RA2_CHECK_EQ(chAfter->armorId, 2);
    RA2_CHECK_NEAR(chAfter->armorWeight, 20.f, 1e-3f);
    RA2_CHECK_NEAR(chAfter->armorStrength, 350.f, 1e-3f);

    // Armor default appearance BMP -> 256x256 TGA + lossless patch / preserve when nullptr.
    const std::string steelBmp = (ctx.env.stockRoot / "UI" / "armor" / "steel_tex.bmp").string();
    const std::vector<uint8_t> steelTga = ra2::chassis::loadBmpToChassisSkinTga(steelBmp);
    RA2_REQUIRE_EQ(steelTga.size(), size_t{18u + 256u * 256u * 4u});
    bool hasNonWhite = false;
    for (size_t i = 18; i + 3 < steelTga.size(); i += 4) {
        if (steelTga[i] != 255 || steelTga[i + 1] != 255 || steelTga[i + 2] != 255) { hasNonWhite = true; break; }
    }
    RA2_CHECK(hasNonWhite);
    RA2_REQUIRE(ra2::updateBotOverviewFile(fullCopy.string(), "StockRenamed", orig.weightClass, 2.25f, &fakeTga, &steelArmor, &steelTga));
    const ra2::Bot withSkin = ra2::loadBotFile(fullCopy.string());
    RA2_REQUIRE(!withSkin.components.empty());
    RA2_CHECK_EQ(withSkin.components.size(), orig.components.size());
    RA2_CHECK_EQ(withSkin.links.size(), orig.links.size());
    RA2_CHECK(withSkin.components[0].chassisTga == steelTga);
    // Patching with newChassisTga == nullptr (toggle OFF) preserves existing skin intact.
    RA2_REQUIRE(ra2::updateBotOverviewFile(fullCopy.string(), "StockRenamed2", orig.weightClass, 2.25f, &fakeTga, &steelArmor, nullptr));
    const ra2::Bot keepSkin = ra2::loadBotFile(fullCopy.string());
    RA2_REQUIRE(!keepSkin.components.empty());
    RA2_CHECK_EQ(keepSkin.name, std::string("StockRenamed2"));
    RA2_CHECK(keepSkin.components[0].chassisTga == steelTga);

    // Plastic armor default texture must be Texture Library\red_plastic.bmp (deep red, not orange UI swatch).
    {
        const std::string redPlasticBmp = (ctx.env.stockRoot / "Texture Library" / "red_plastic.bmp").string();
        const std::vector<uint8_t> redTga = ra2::chassis::loadBmpToChassisSkinTga(redPlasticBmp);
        RA2_REQUIRE_EQ(redTga.size(), size_t{18u + 256u * 256u * 4u});
        uint64_t sumR = 0, sumG = 0, pxCount = 0;
        for (size_t i = 18; i + 3 < redTga.size(); i += 4) {
            sumG += redTga[i + 1];
            sumR += redTga[i + 2];
            ++pxCount;
        }
        RA2_CHECK_MSG(pxCount > 0 && (sumR / pxCount) > (sumG / pxCount) * 2u,
                      "Expected deep red plastic texture, got avgR=" << (sumR / pxCount) << " avgG=" << (sumG / pxCount));
    }

    // Workshop SFX files exist in stock assets.
    for (const char* wav : {"point_plotted.wav", "snapshot.wav", "cmp_removal.wav"}) {
        RA2_CHECK_MSG(fs::is_regular_file(ctx.env.stockRoot / "Sounds" / wav, ec),
                      "Missing Workshop SFX: Sounds/" << wav);
    }

    // Clearing all non-chassis components + links (rebuilding chassis confirmation flow) round-trips cleanly.
    {
        ra2::Bot cleared = keepSkin;
        cleared.components.resize(1);
        cleared.links.clear();
        RA2_REQUIRE(ra2::saveBotComponentsFile(fullCopy.string(), cleared, 0));
        const ra2::Bot afterClear = ra2::loadBotFile(fullCopy.string());
        RA2_CHECK_EQ(afterClear.components.size(), size_t{1});
        RA2_CHECK(afterClear.links.empty());
        RA2_CHECK(afterClear.components[0].chassisTga == steelTga);
    }
    ctx.setNote(fmtNote("fixture=%s", fullStock.filename().string().c_str()));
}

RA2_TEST(workshop, chassis_builder, Unit) {
    using namespace ra2::chassis;
    auto checkWindingAndUv = [&](const BuiltChassis& bc, const char* label) {
        RA2_CHECK_MSG(!bc.mesh.points.empty() && !bc.mesh.indices.empty(), label << ": empty mesh");
        for (const float u : bc.mesh.uvs) {
            RA2_CHECK_MSG(u >= -1e-4f && u <= 1.0001f, label << ": UV out of range");
        }
        for (size_t i = 0; i + 2 < bc.mesh.indices.size(); i += 3) {
            const int i0 = bc.mesh.indices[i], i1 = bc.mesh.indices[i + 1], i2 = bc.mesh.indices[i + 2];
            const ra2::Vec3& p0 = bc.mesh.points[i0];
            const ra2::Vec3& p1 = bc.mesh.points[i1];
            const ra2::Vec3& p2 = bc.mesh.points[i2];
            const ra2::Vec3 e1{p1.x - p0.x, p1.y - p0.y, p1.z - p0.z};
            const ra2::Vec3 e2{p2.x - p0.x, p2.y - p0.y, p2.z - p0.z};
            const ra2::Vec3 cr{e1.y * e2.z - e1.z * e2.y, e1.z * e2.x - e1.x * e2.z, e1.x * e2.y - e1.y * e2.x};
            const ra2::Vec3& n = bc.mesh.normals[i0];
            RA2_CHECK_MSG(cr.x * n.x + cr.y * n.y + cr.z * n.z > 0.f, label << ": inverted RAW tri winding");
        }
        double aBp = 0.0;
        const size_t nb = bc.bottomBp.size();
        for (size_t i = 0; i < nb; ++i) {
            const auto& p = bc.bottomBp[i];
            const auto& q = bc.bottomBp[(i + 1) % nb];
            aBp += static_cast<double>(p.x) * q.y - static_cast<double>(q.x) * p.y;
        }
        RA2_CHECK_MSG(aBp > 0.0, label << ": expected signedAreaBp > 0");
        for (size_t i = 0; i < nb; ++i) {
            const size_t base = 2 * nb + 4 * i;
            RA2_REQUIRE_MSG(base + 1 < bc.mesh.points.size(), label << ": side wall index out of bounds");
            const float ex = bc.mesh.points[base + 1].x - bc.mesh.points[base].x;
            const float ez = bc.mesh.points[base + 1].z - bc.mesh.points[base].z;
            const ra2::Vec3& n = bc.mesh.normals[base];
            RA2_CHECK_MSG((-ez) * n.x + ex * n.z > 0.f, label << ": inward side wall normal");
        }
    };
    auto checkExtents = [&](const BuiltChassis& bc, float expX, float expY, float expZ, const char* label) {
        float x0 = 1e9f, x1 = -1e9f, y0 = 1e9f, y1 = -1e9f, z0 = 1e9f, z1 = -1e9f;
        for (const auto& p : bc.mesh.points) {
            x0 = std::min(x0, p.x); x1 = std::max(x1, p.x);
            y0 = std::min(y0, p.y); y1 = std::max(y1, p.y);
            z0 = std::min(z0, p.z); z1 = std::max(z1, p.z);
        }
        RA2_CHECK_NEAR(x1 - x0, expX, 1e-3f);
        RA2_CHECK_NEAR(y1 - y0, expY, 1e-3f);
        RA2_CHECK_NEAR(z1 - z0, expZ, 1e-3f);
        (void)label;
    };

    BuiltChassis tiny{}, giant{}, circMin{}, circMax{}, conc{};
    const auto tinyR = makeRectangleOutline(100.f, 100.f);
    const auto giantR = makeRectangleOutline(1000.f, 1000.f);
    const auto circMinR = makeCircleOutline(kMinCircleRadiusBp);
    const auto circMaxR = makeCircleOutline(kMaxCircleRadiusBp);
    const std::vector<ra2::BotPoint2> lShape = {
        {300, 300}, {700, 300}, {700, 500}, {500, 500}, {500, 700}, {300, 700}
    };
    std::vector<ra2::BotPoint2> lTop = lShape;
    lTop[1].x = 650.f; lTop[5].y = 650.f;

    RA2_REQUIRE(buildChassisGeometry(tinyR, tinyR, kMinHeightM, tiny));
    checkWindingAndUv(tiny, "tiny");
    checkExtents(tiny, 0.22f, kMinHeightM, 0.22f, "tiny");
    RA2_CHECK_EQ(tiny.mesh.indices.size(), size_t{36});

    RA2_REQUIRE(buildChassisGeometry(giantR, giantR, kMaxHeightM, giant));
    checkWindingAndUv(giant, "giant");
    checkExtents(giant, 2.20f, kMaxHeightM, 2.20f, "giant");
    RA2_CHECK_NEAR(giant.surfaceArea, 2.f * 2.2f * 2.2f + 4.f * 2.2f * 1.32f, 0.05f);

    RA2_CHECK_EQ(circMinR.size(), size_t{8});
    RA2_CHECK_EQ(circMaxR.size(), size_t{15});
    RA2_CHECK_NEAR(circMaxR[0].x, 0.f, 1e-3f);
    RA2_CHECK_NEAR(circMaxR[0].y, 500.f, 1e-3f);
    RA2_REQUIRE(buildChassisGeometry(circMinR, circMinR, 0.6f, circMin));
    checkWindingAndUv(circMin, "circMin");
    checkExtents(circMin, 0.88f, 0.6f, 0.88f, "circMin");
    RA2_REQUIRE(buildChassisGeometry(circMaxR, circMaxR, 0.6f, circMax));
    checkWindingAndUv(circMax, "circMax");

    RA2_REQUIRE(buildChassisGeometry(lShape, lTop, 0.55f, conc));
    checkWindingAndUv(conc, "concave");

    // Wedge side-wall conformal UV test: trapezoid side walls must keep top/bottom UV edge ratio ~ 1/3,
    // while rectangular sloped front face keeps top/bottom UV edge ratio ~ 1.0 (zero diagonal shear).
    {
        const std::vector<ra2::BotPoint2> wBot = {{200, 200}, {800, 200}, {800, 800}, {200, 800}};
        const std::vector<ra2::BotPoint2> wTop = {{200, 600}, {800, 600}, {800, 800}, {200, 800}};
        BuiltChassis wedge{};
        RA2_REQUIRE(buildChassisGeometry(wBot, wTop, 0.55f, wedge));
        checkWindingAndUv(wedge, "wedge_uv");
        auto edgeLen = [](const ra2::BotPoint2& a, const ra2::BotPoint2& b) {
            return std::hypot(b.x - a.x, b.y - a.y);
        };
        // Side wall indices: 2 + i (i=0 front sloped rect, i=1 & i=3 tapered trapezoid sides).
        const auto& frontPoly = wedge.uvPolys[2 + 0];
        RA2_REQUIRE_EQ(frontPoly.size(), size_t{4});
        const float frontBot = edgeLen(frontPoly[0], frontPoly[1]);
        const float frontTop = edgeLen(frontPoly[3], frontPoly[2]);
        RA2_CHECK_NEAR(frontTop / frontBot, 1.0f, 0.05f);

        const auto& sidePoly = wedge.uvPolys[2 + 1];
        RA2_REQUIRE_EQ(sidePoly.size(), size_t{4});
        const float sideBot = edgeLen(sidePoly[0], sidePoly[1]);
        const float sideTop = edgeLen(sidePoly[3], sidePoly[2]);
        RA2_CHECK_NEAR(sideTop / sideBot, 1.0f / 3.0f, 0.06f);
    }

    const std::vector<ra2::BotPoint2> bowTie = {{300, 300}, {700, 700}, {700, 300}, {300, 700}};
    const std::vector<ra2::BotPoint2> micro = {{490, 490}, {510, 490}, {510, 510}, {490, 510}};
    std::vector<ra2::BotPoint2> sixteenPts;
    for (int i = 0; i < 16; ++i) {
        const float a = (2.f * 3.14159265358979323846f * static_cast<float>(i)) / 16.f;
        sixteenPts.push_back({std::round(500.f + 300.f * std::cos(a)), std::round(500.f + 300.f * std::sin(a))});
    }
    RA2_CHECK(!validateOutline(bowTie));
    RA2_CHECK(!validateOutline(micro));
    RA2_CHECK(!validateOutline(sixteenPts));

    // Wedgebot parity: exact stock topplate shift limit (100 bp minimum clearance from opposite edge).
    {
        const std::vector<ra2::BotPoint2> wedgeB = {{1000, 1000}, {0, 1000}, {0, 0}, {1000, 0}};
        const std::vector<ra2::BotPoint2> wedgeT = {{1000, 100}, {0, 100}, {0, 0}, {1000, 0}};
        std::string reason;
        BuiltChassis wedge{};
        RA2_CHECK(validateOutlinePair(wedgeB, wedgeT, &reason));
        RA2_REQUIRE(buildChassisGeometry(wedgeB, wedgeT, kMinHeightM, wedge, &reason));
        checkWindingAndUv(wedge, "wedgebot");

        // Overhanging topplate (outside baseplate bbox, as seen in stock AI bots) remains valid.
        const std::vector<ra2::BotPoint2> ovB = {{100, 200}, {900, 200}, {900, 800}, {100, 800}};
        const std::vector<ra2::BotPoint2> ovT = {{100, 100}, {900, 100}, {900, 800}, {100, 800}};
        BuiltChassis ov{};
        RA2_CHECK(validateOutlinePair(ovB, ovT, &reason));
        RA2_REQUIRE(buildChassisGeometry(ovB, ovT, 0.55f, ov, &reason));
        checkWindingAndUv(ov, "overhang");

        // Freeform proximity & crossing checks.
        const std::vector<ra2::BotPoint2> openLine = {{0, 0}, {1000, 0}};
        RA2_CHECK(!canPlaceFreeformPoint(openLine, {50, 0}, &reason));
        RA2_CHECK_EQ(reason, std::string("Points should not be too close to other points or lines"));
        RA2_CHECK(!canPlaceFreeformPoint(openLine, {500, 50}, &reason));
        RA2_CHECK_EQ(reason, std::string("Points should not be too close to other points or lines"));
        RA2_CHECK(canPlaceFreeformPoint(openLine, {1000, 100}, &reason));

        const std::vector<ra2::BotPoint2> openU = {{0, 0}, {1000, 0}, {1000, 500}, {500, 500}};
        RA2_CHECK(!canPlaceFreeformPoint(openU, {500, -200}, &reason));
        RA2_CHECK_EQ(reason, std::string("Outline lines cannot cross"));

        // Single-corner drag clamping on 1000x1000 square stops cleanly at y=450 (atan(550/1000)=28.8 deg <= 30 deg).
        // Moving the corners alternately reaches exact wedgebot (0,100),(1000,100) cleanly.
        bool blocked = false;
        const auto clamped = clampDragPoint(wedgeB, 1, {0, 0}, true, &wedgeB, blocked, &reason);
        RA2_CHECK(blocked);
        RA2_CHECK_EQ(reason, std::string("Points should not be too close to other points or lines"));
        RA2_CHECK_NEAR(clamped.x, 0.f, 1e-3f);
        RA2_CHECK_NEAR(clamped.y, 450.f, 1e-3f);
        // Alternating drags reach exact wedgebot without hitting the 30-degree limit.
        std::vector<ra2::BotPoint2> stepW = wedgeB;
        stepW[1] = clamped;
        bool b2 = false, b3 = false;
        stepW[0] = clampDragPoint(stepW, 0, {1000, 100}, true, &wedgeB, b2, &reason);
        stepW[1] = clampDragPoint(stepW, 1, {0, 100}, true, &wedgeB, b3, &reason);
        RA2_CHECK(!b2 && !b3);
        RA2_CHECK_NEAR(stepW[0].y, 100.f, 1e-3f);
        RA2_CHECK_NEAR(stepW[1].y, 100.f, 1e-3f);

        // Inverted topplate winding is rejected.
        const std::vector<ra2::BotPoint2> invT = {{1000, 0}, {0, 0}, {0, 1000}, {1000, 1000}};
        RA2_CHECK(!validateOutlinePair(wedgeB, invT, &reason));
        RA2_CHECK_EQ(reason, std::string("Top outline cannot invert"));

        // Stock RA2 Image 2 side-wall bend boundary (26.6 deg valid, 30.3 deg blocked) & Image 1 twisted rejection.
        const std::vector<ra2::BotPoint2> sqB = {{0, 0}, {1000, 0}, {1000, 1000}, {0, 1000}};
        const std::vector<ra2::BotPoint2> img2ValidT = {{0, 0}, {1000, 0}, {700, 600}, {200, 600}};
        BuiltChassis img2{};
        RA2_CHECK(validateOutlinePair(sqB, img2ValidT, &reason));
        RA2_REQUIRE(buildChassisGeometry(sqB, img2ValidT, 0.55f, img2, &reason));
        checkWindingAndUv(img2, "img2Valid");

        const std::vector<ra2::BotPoint2> img2TooBentT = {{0, 0}, {1000, 0}, {650, 600}, {200, 600}};
        RA2_CHECK(!validateOutlinePair(sqB, img2TooBentT, &reason));
        RA2_CHECK_EQ(reason, std::string("Can't move that point because it will bend one side too much"));

        const std::vector<ra2::BotPoint2> img1TwistedT = {{0, 0}, {1000, 0}, {550, 600}, {650, 300}};
        RA2_CHECK(!validateOutlinePair(sqB, img1TwistedT, &reason));
        RA2_CHECK_EQ(reason, std::string("Can't move that point because it will bend one side too much"));

        bool bendBlocked = false;
        const auto bendClamped = clampDragPoint(img2ValidT, 2, {650, 600}, true, &sqB, bendBlocked, &reason);
        RA2_CHECK(bendBlocked);
        RA2_CHECK_EQ(reason, std::string("Can't move that point because it will bend one side too much"));
        RA2_CHECK_NEAR(bendClamped.x, 700.f, 1e-3f);
        RA2_CHECK_NEAR(bendClamped.y, 600.f, 1e-3f);

        // Step 1 base drag keeps paired (bottom, top) valid (small valid move succeeds, excessive bend clamps cleanly).
        bool baseBlocked = false;
        std::vector<ra2::BotPoint2> newTop;
        const auto baseClamped = clampDragBasePoint(sqB, img2ValidT, 2, {1000, 950}, true, newTop, baseBlocked, &reason);
        RA2_CHECK(!baseBlocked);
        std::vector<ra2::BotPoint2> updatedB = sqB;
        updatedB[2] = baseClamped;
        RA2_CHECK(validateOutlinePair(updatedB, newTop, &reason));

        bool baseBendBlocked = false;
        std::vector<ra2::BotPoint2> newTop2;
        const auto baseBendClamped = clampDragBasePoint(sqB, img2ValidT, 2, {900, 900}, true, newTop2, baseBendBlocked, &reason);
        RA2_CHECK(baseBendBlocked);
        RA2_CHECK_EQ(reason, std::string("Can't move that point because it will bend one side too much"));
        std::vector<ra2::BotPoint2> updatedB2 = sqB;
        updatedB2[2] = baseBendClamped;
        RA2_CHECK(validateOutlinePair(updatedB2, newTop2, &reason));

        // 10-degree stock angle lock (toggle ON) and 1-degree free step (toggle OFF).
        constexpr float kPi = 3.14159265358979323846f;
        RA2_CHECK_NEAR(kAngleLockStepDeg, 10.f, 1e-5f);
        RA2_CHECK_NEAR(kFreeAngleStepDeg, 1.f, 1e-5f);
        RA2_CHECK_NEAR(snapAngleDeg(12.4f), 10.f, 1e-4f);
        RA2_CHECK_NEAR(snapAngleDeg(16.0f), 20.f, 1e-4f);
        RA2_CHECK_NEAR(snapAngleDeg(-7.6f), -10.f, 1e-4f);
        RA2_CHECK_NEAR(snapAngleDeg(12.4f, kFreeAngleStepDeg), 12.f, 1e-4f);
        RA2_CHECK_NEAR(snapAngleDeg(12.6f, kFreeAngleStepDeg), 13.f, 1e-4f);
        RA2_CHECK_NEAR(snapAngleDeg(5.0f, kFreeAngleStepDeg), 5.f, 1e-4f);
        RA2_CHECK_NEAR(snapHeadingRad(0.f), 0.f, 1e-5f);
        RA2_CHECK_NEAR(snapHeadingRad(16.0f * (kPi / 180.f)), 20.f * (kPi / 180.f), 1e-5f);
        RA2_CHECK_NEAR(snapHeadingRad(23.2f * (kPi / 180.f), kFreeAngleStepDeg), 23.f * (kPi / 180.f), 1e-5f);
        RA2_CHECK_NEAR(snapHeadingRad(2.f * kPi), 2.f * kPi, 1e-5f);
    }

    // Round-trip save/reload + strict integer blueprint coordinate check (retail RA2 requirement).
    ScopedTempDir tmp("chassis");
    const auto bp = tmp / "built.bot";
    RA2_REQUIRE(ra2::writeBlankBotFile(bp.string(), "BuiltBot"));
    const ra2::BotArmorSpec arm{2, 20.f, 350.f};
    RA2_REQUIRE(ra2::saveBotChassisStructureFile(bp.string(), lShape, lTop, 0.55f, arm, 1));
    const ra2::Bot loaded = ra2::loadBotFile(bp.string());
    RA2_REQUIRE(!loaded.components.empty());
    const auto& ch = loaded.components[0];
    RA2_CHECK_EQ(loaded.name, std::string("BuiltBot"));
    RA2_CHECK_EQ(loaded.weightClass, 1);
    RA2_CHECK(ra2::botHasChassisMesh(loaded));
    RA2_CHECK_EQ(ch.bottomPlate.size(), lShape.size());
    RA2_CHECK_EQ(ch.topPlate.size(), lTop.size());
    RA2_CHECK_NEAR(ch.chassisHeight, 0.55f, 1e-3f);
    RA2_CHECK_EQ(ch.chassisTga.size(), size_t{262162});
    RA2_CHECK_EQ(ch.armorId, 2);
    RA2_CHECK_NEAR(ch.surfaceArea, conc.surfaceArea, 1e-2f);

    std::ifstream rf(bp, std::ios::binary);
    std::string raw((std::istreambuf_iterator<char>(rf)), std::istreambuf_iterator<char>());
    const size_t cPos = raw.find("\nChassis\n");
    RA2_REQUIRE_NE(cPos, std::string::npos);
    std::istringstream iss(raw.substr(cPos + 9));
    std::string ln;
    std::getline(iss, ln);
    std::getline(iss, ln);
    const int nb = std::atoi(ln.c_str());
    for (int i = 0; i < nb; ++i) {
        std::getline(iss, ln);
        RA2_CHECK_MSG(ln.find('.') == std::string::npos, "non-integer bottomPlate coord: " << ln);
    }
    std::getline(iss, ln);
    const int nt = std::atoi(ln.c_str());
    for (int i = 0; i < nt; ++i) {
        std::getline(iss, ln);
        RA2_CHECK_MSG(ln.find('.') == std::string::npos, "non-integer topPlate coord: " << ln);
    }
    ctx.setNote(fmtNote("giant=%.2fm2 circMin=%zu circMax=%zu", giant.surfaceArea, circMinR.size(), circMaxR.size()));
}

RA2_TEST(workshop, component_catalog_styles, StockAssets) {
    RA2_SKIP_IF(!ctx.env.hasStock(), "Stock assets not found");
    ra2::ComponentCatalog cat;
    RA2_REQUIRE(cat.loadCfz((ctx.env.stockRoot / "Components.cfz").string()));

    int totalVisible = 0;
    for (int c = 1; c <= 6; ++c) {
        const auto items = cat.catalogItemsForCategory(c);
        RA2_CHECK_MSG(!items.empty(), "Category " << c << " should be non-empty");
        totalVisible += static_cast<int>(items.size());
        for (const auto& it : items) {
            std::string low = it.key;
            for (char& ch : low) ch = static_cast<char>(std::tolower(static_cast<unsigned char>(ch)));
            RA2_CHECK_MSG(low.find("\\styles\\") == std::string::npos,
                          "Style variant leaked into top-level catalog: " << it.canonicalFile);
        }
    }

    const auto power = cat.catalogItemsForCategory(1);
    RA2_REQUIRE(!power.empty());
    RA2_CHECK_EQ(power[0].stats->base, std::string("ControlBoard"));
    RA2_CHECK(!power[0].stats->displayName.empty());
    RA2_CHECK(!power[0].stats->previewImage.empty());

    const ra2::ComponentStats* angler = cat.statsFor("Components\\angler1.txt");
    RA2_REQUIRE(angler != nullptr);
    RA2_CHECK_EQ(angler->styleOptions.size(), size_t{4});
    RA2_CHECK_EQ(angler->styleOptions[0].label, std::string("90 degree"));
    RA2_CHECK_EQ(angler->styleOptions[3].label, std::string("22.5 degree"));

    const ra2::ComponentStats* ztek = cat.statsFor("Components\\ztek1.txt");
    RA2_REQUIRE(ztek != nullptr);
    RA2_CHECK_EQ(ztek->styleOptions.size(), size_t{2});
    RA2_CHECK_EQ(ztek->styleOptions[0].label, std::string("Standard"));
    RA2_CHECK_EQ(ztek->styleOptions[1].label, std::string("High Power"));
    bool hasAxlePassthru = false;
    for (const std::string& pt : ztek->passthruMeshes) {
        if (pt == "axle_collision") hasAxlePassthru = true;
    }
    RA2_CHECK(hasAxlePassthru);
    ctx.setNote(fmtNote("visible=%d power0=%s", totalVisible, power[0].canonicalFile.c_str()));
}

RA2_TEST(workshop, component_placer_and_io, StockAssets) {
    using namespace ra2::placer;
    RA2_SKIP_IF(!ctx.env.hasStock(), "Stock assets not found");
    const std::string compDir = (ctx.env.stockRoot / "Components").string();
    ra2::ComponentCatalog cat;
    RA2_REQUIRE(cat.loadCfz((ctx.env.stockRoot / "Components.cfz").string()));

    // 1. AP flag & typo-safe compatibility checks.
    RA2_CHECK(canAttachToChassis(parseAttachFlags("Base_F")));
    RA2_CHECK(!canAttachToChassis(parseAttachFlags("Axle_F")));
    RA2_CHECK(attachPointsCompatible(parseAttachFlags("Axle_M"), parseAttachFlags("Axle_F")));
    RA2_CHECK(attachPointsCompatible(parseAttachFlags("Generic_F, Generic_MMass = 0.000000"), parseAttachFlags("Generic_F")));
    RA2_CHECK(!attachPointsCompatible(parseAttachFlags("Axle_M"), parseAttachFlags("Generic_F")));
    RA2_CHECK(!attachPointsCompatible(parseAttachFlags("Base_F"), parseAttachFlags("Base_F")));

    // 2. Build a sloped wedge chassis in temp dir.
    ScopedTempDir tmp("placer");
    const auto botPath = tmp / "wedge_test.bot";
    RA2_REQUIRE(ra2::writeBlankBotFile(botPath.string(), "PlacerBot"));
    const std::vector<ra2::BotPoint2> botBp = {{150, 150}, {850, 150}, {850, 850}, {150, 850}};
    const std::vector<ra2::BotPoint2> topBp = {{150, 450}, {850, 450}, {850, 850}, {150, 850}};
    const ra2::BotArmorSpec alum{1, 12.f, 200.f};
    RA2_REQUIRE(ra2::saveBotChassisStructureFile(botPath.string(), botBp, topBp, 0.55f, alum, 0));

    ra2::Bot bot = ra2::loadBotFile(botPath.string());
    RA2_REQUIRE_EQ(bot.components.size(), size_t{1});
    const size_t origSkinBytes = bot.components[0].chassisTga.size();

    auto loadMdl = [&](const std::string& cf) -> ra2::GmfModel {
        return ra2::loadGmfFile(compDir + "/" + cat.modelFor(cf));
    };

    const std::string cbFile = cat.canonicalFileFor("Components\\controlboard.txt");
    const std::string batFile = cat.canonicalFileFor("Components\\supervolt battery.txt");
    const std::string ztekFile = cat.canonicalFileFor("Components\\ztek1.txt");
    const std::string whlFile = cat.canonicalFileFor("Components\\miniwheel.txt");
    const ra2::GmfModel cbMdl = loadMdl(cbFile);
    const ra2::GmfModel batMdl = loadMdl(batFile);
    const ra2::GmfModel ztekMdl = loadMdl(ztekFile);
    const ra2::GmfModel whlMdl = loadMdl(whlFile);

    // Place Control Board inside deep rear-left corner (z < 0 in world => y > 500 in bp).
    ra2::AssembledBot asm0 = ra2::assembleBot(bot, cat, compDir);
    const auto cbCand = makeChassisPlacement("ControlBoard", cbFile, defaultMountId(cbMdl), {-0.45f, 0.f, -0.45f}, 0.f, 0.f);
    const auto cbVal = validateComponentPlacement(bot, asm0, cbCand, cbMdl, cat);
    RA2_CHECK_MSG(cbVal.valid, "ControlBoard should fit: " << cbVal.alert);
    bot.components.push_back(cbCand);

    // Duplicate Control Board must be rejected.
    ra2::AssembledBot asm1 = ra2::assembleBot(bot, cat, compDir);
    const auto cbDupVal = validateComponentPlacement(bot, asm1, cbCand, cbMdl, cat);
    RA2_CHECK(!cbDupVal.valid);

    // Place Battery clearly separated from Control Board on rear-right (valid).
    const auto batCand = makeChassisPlacement("Battery", batFile, defaultMountId(batMdl), {0.35f, 0.f, -0.45f}, 0.f, 0.f);
    const auto batVal = validateComponentPlacement(bot, asm1, batCand, batMdl, cat);
    RA2_CHECK_MSG(batVal.valid, "Battery should fit beside ControlBoard: " << batVal.alert);
    bot.components.push_back(batCand);

    // Overlapping second battery must be rejected with stock alert text.
    ra2::AssembledBot asm2 = ra2::assembleBot(bot, cat, compDir);
    const auto batOverlapVal = validateComponentPlacement(bot, asm2, batCand, batMdl, cat);
    RA2_CHECK(!batOverlapVal.valid);
    RA2_CHECK_EQ(batOverlapVal.alert, std::string("Components should not intersect the chassis or other components."));

    // Battery raised above chassis height limit must be rejected.
    const auto batHigh = makeChassisPlacement("Battery", batFile, defaultMountId(batMdl), {0.35f, 0.f, -0.45f}, 0.48f, 0.f);
    const auto batHighVal = validateComponentPlacement(bot, asm2, batHigh, batMdl, cat);
    RA2_CHECK(!batHighVal.valid);

    // Battery poking through the sloped front wedge roof (z > 0.45 => sloped ceiling) must be rejected.
    const auto batSlope = makeChassisPlacement("Battery", batFile, defaultMountId(batMdl), {0.f, 0.f, 0.50f}, 0.f, 0.f);
    const auto batSlopeVal = validateComponentPlacement(bot, asm2, batSlope, batMdl, cat);
    RA2_CHECK(!batSlopeVal.valid);

    // Motor axle clearance regression: Angle Motor flush inside right wall (x=0.77) with axle protruding outside MUST be valid,
    // while pushing the motor's solid body past the right wall MUST be rejected.
    {
        const std::string amFile = cat.canonicalFileFor("Components\\anglemotor1.txt");
        const ra2::GmfModel amMdl = loadMdl(amFile);
        const int amMount = defaultMountId(amMdl);
        const auto amFlush = makeChassisPlacement("SpinMotor", amFile, amMount, {0.66f, 0.f, -0.05f}, 0.f, 270.f);
        const auto amFlushVal = validateComponentPlacement(bot, asm2, amFlush, amMdl, cat);
        RA2_CHECK_MSG(amFlushVal.valid, "AngleMotor flush inside wall with protruding axle should fit: " << amFlushVal.alert);
        const auto amOut = makeChassisPlacement("SpinMotor", amFile, amMount, {0.78f, 0.f, -0.05f}, 0.f, 270.f);
        const auto amOutVal = validateComponentPlacement(bot, asm2, amOut, amMdl, cat);
        RA2_CHECK(!amOutVal.valid);
    }

    // Floating non-chassis part (MiniWheel with Axle_F) must still produce a finite world matrix for red ghost preview,
    // while validateComponentPlacement rejects it with the AP requirement alert.
    {
        const int whlFloatMount = defaultMountId(whlMdl);
        const auto whlFloat = makeChassisPlacement("Wheel", whlFile, whlFloatMount, {0.f, 0.f, -0.10f}, 0.f, 0.f);
        const ra2::Mat4 whlW = computeCandidateWorld(bot, asm2, whlFloat, whlMdl, cat);
        RA2_CHECK(std::isfinite(whlW.m[3][0]) && std::isfinite(whlW.m[3][1]) && std::isfinite(whlW.m[3][2]));
        const auto whlFloatVal = validateComponentPlacement(bot, asm2, whlFloat, whlMdl, cat);
        RA2_CHECK(!whlFloatVal.valid);
        RA2_CHECK_EQ(whlFloatVal.alert, std::string("This component must be attached to a compatible attachment point."));
    }

    // BurstMotor angle limits: start in [0, 360] and end travel arc clamped to [-180, +180],
    // supporting both 10 deg stock lock (default ON) and 1 deg free mode (toggle OFF).
    RA2_CHECK_NEAR(clampBurstStartDeg(-20.f), 0.f, 1e-4f);
    RA2_CHECK_NEAR(clampBurstStartDeg(380.f), 360.f, 1e-4f);
    RA2_CHECK_NEAR(clampBurstStartDeg(12.6f), 10.f, 1e-4f);
    RA2_CHECK_NEAR(clampBurstStartDeg(12.6f, ra2::chassis::kFreeAngleStepDeg), 13.f, 1e-4f);
    RA2_CHECK_NEAR(clampBurstEndDeg(200.f), 180.f, 1e-4f);
    RA2_CHECK_NEAR(clampBurstEndDeg(180.f), 180.f, 1e-4f);
    RA2_CHECK_NEAR(clampBurstEndDeg(135.f), 140.f, 1e-4f);
    RA2_CHECK_NEAR(clampBurstEndDeg(135.f, ra2::chassis::kFreeAngleStepDeg), 135.f, 1e-4f);
    RA2_CHECK_NEAR(clampBurstEndDeg(-200.f), -180.f, 1e-4f);
    RA2_CHECK_NEAR(clampBurstEndDeg(92.4f), 90.f, 1e-4f);
    RA2_CHECK_NEAR(clampBurstEndDeg(12.6f, ra2::chassis::kFreeAngleStepDeg), 13.f, 1e-4f);

    // Place Z-Tek motor at 5 deg in free 1-deg mode (verifies non-multiple-of-10 angles round-trip cleanly).
    const auto ztekCand = makeChassisPlacement("SpinMotor", ztekFile, defaultMountId(ztekMdl), {-0.35f, 0.f, 0.02f}, 0.f, 5.f,
                                               ra2::chassis::kFreeAngleStepDeg);
    const auto ztek23 = makeChassisPlacement("SpinMotor", ztekFile, defaultMountId(ztekMdl), {-0.35f, 0.f, 0.02f}, 0.f, 23.4f,
                                             ra2::chassis::kFreeAngleStepDeg);
    RA2_CHECK_NEAR(ztek23.angle, 23.f * (3.14159265358979323846f / 180.f), 1e-4f);
    const float expected5Rad = 5.f * (3.14159265358979323846f / 180.f);
    RA2_CHECK_NEAR(ztekCand.angle, expected5Rad, 1e-4f);
    bot.components.push_back(ztekCand);
    const int ztekIdx = static_cast<int>(bot.components.size()) - 1;

    ra2::AssembledBot asm3 = ra2::assembleBot(bot, cat, compDir);
    int axleMId = -1;
    for (const auto& ap : listAttachPoints(ztekMdl)) {
        if (ap.flags & kAttachAxleM) { axleMId = ap.id; break; }
    }
    RA2_REQUIRE_GE(axleMId, 0);
    int whlMountId = -1;
    for (const auto& ap : listAttachPoints(whlMdl)) {
        if (ap.flags & kAttachAxleF) { whlMountId = ap.id; break; }
    }
    RA2_REQUIRE_GE(whlMountId, 0);
    const auto whlCand = makeAttachedPlacement("Wheel", whlFile, ztekIdx, axleMId, whlMountId, 0.f);
    bot.components.push_back(whlCand);
    const int whlIdx = static_cast<int>(bot.components.size()) - 1;

    // Add a link referencing the motor so subtree removal remapping/pruning is verified.
    bot.links.push_back({ztekIdx, "Spin Clockwise", 0, 0, 0});
    bot.links.push_back({1, "Test Keep", 0, 0, 0});

    // Save & reload round-trip.
    RA2_REQUIRE(ra2::saveBotComponentsFile(botPath.string(), bot, 0));
    ra2::Bot reloaded = ra2::loadBotFile(botPath.string());
    RA2_REQUIRE_EQ(reloaded.components.size(), bot.components.size());
    RA2_CHECK_EQ(reloaded.components[0].chassisTga.size(), origSkinBytes);
    RA2_CHECK_NEAR(reloaded.components[ztekIdx].angle, expected5Rad, 1e-4f);
    RA2_CHECK_EQ(reloaded.components[whlIdx].parent, ztekIdx);
    RA2_CHECK_EQ(reloaded.links.size(), size_t{2});
    const ra2::AssembledBot asmReloaded = ra2::assembleBot(reloaded, cat, compDir);
    RA2_CHECK_EQ(asmReloaded.parts.size(), reloaded.components.size());

    // Subtree removal removes both Z-Tek motor and its attached wheel, pruning motor's link and keeping comp 1's link.
    const int rem = removeComponentSubtree(reloaded, ztekIdx);
    RA2_CHECK_EQ(rem, 2);
    RA2_CHECK_EQ(reloaded.components.size(), size_t{3});
    RA2_CHECK_EQ(reloaded.links.size(), size_t{1});
    RA2_CHECK_EQ(reloaded.links[0].component, 1);
    ctx.setNote(fmtNote("compsSaved=%zu removed=%d", bot.components.size(), rem));
}

RA2_TEST(workshop, component_mirroring, StockAssets) {
    using namespace ra2::placer;
    RA2_SKIP_IF(!ctx.env.hasStock(), "Stock assets not found");
    const std::string compDir = (ctx.env.stockRoot / "Components").string();
    ra2::ComponentCatalog cat;
    RA2_REQUIRE(cat.loadCfz((ctx.env.stockRoot / "Components.cfz").string()));

    // Off-center chassis: X in [300..900] => center X = (600-500)*0.0022 = +0.22m, Z = 0.0m.
    ScopedTempDir tmp("mirror");
    const auto botPath = tmp / "offcenter.bot";
    RA2_REQUIRE(ra2::writeBlankBotFile(botPath.string(), "MirrorBot"));
    const std::vector<ra2::BotPoint2> bp = {{300, 150}, {900, 150}, {900, 850}, {300, 850}};
    const ra2::BotArmorSpec alum{1, 12.f, 200.f};
    RA2_REQUIRE(ra2::saveBotChassisStructureFile(botPath.string(), bp, bp, 0.55f, alum, 0));

    ra2::Bot bot = ra2::loadBotFile(botPath.string());
    const ra2::Vec3 ctr = computeChassisCenterXZ(bot);
    RA2_CHECK_NEAR(ctr.x, 0.22f, 1e-4f);
    RA2_CHECK_NEAR(ctr.z, 0.0f, 1e-4f);

    auto loadMdl = [&](const std::string& cf) -> ra2::GmfModel {
        return ra2::loadGmfFile(compDir + "/" + cat.modelFor(cf));
    };
    const std::string cbFile = cat.canonicalFileFor("Components\\controlboard.txt");
    const std::string batFile = cat.canonicalFileFor("Components\\supervolt battery.txt");
    const std::string amFile = cat.canonicalFileFor("Components\\anglemotor1.txt");
    const std::string whlFile = cat.canonicalFileFor("Components\\miniwheel.txt");
    const ra2::GmfModel cbMdl = loadMdl(cbFile);
    const ra2::GmfModel batMdl = loadMdl(batFile);
    const ra2::GmfModel amMdl = loadMdl(amFile);
    const ra2::GmfModel whlMdl = loadMdl(whlFile);

    const ra2::AssembledBot asm0 = ra2::assembleBot(bot, cat, compDir);
    constexpr float kDeg = 180.f / 3.14159265358979323846f;

    // 1. Mirror X of SuperVolt Battery clearly separated from centerline => valid pair rotated 180 deg.
    {
        const auto pBat = makeChassisPlacement("Battery", batFile, defaultMountId(batMdl), {ctr.x - 0.35f, 0.f, 0.f}, 0.f, 0.f);
        const auto grp = buildAndValidateMirroredPlacement(bot, asm0, pBat, batMdl, cat, true, false);
        RA2_REQUIRE_EQ(grp.items.size(), size_t{2});
        RA2_CHECK_MSG(grp.allValid, "Expected valid Mirror X battery: " << grp.alert);
        RA2_CHECK_NEAR(grp.items[1].comp.pos.x, ctr.x + 0.35f, 1e-3f);
        RA2_CHECK_NEAR(grp.items[1].comp.angle * kDeg, 180.f, 1e-2f);
    }

    // 2. Self-mirror overlap: Battery straddling centerline => both items invalid.
    {
        const auto pBad = makeChassisPlacement("Battery", batFile, defaultMountId(batMdl), {ctr.x - 0.05f, 0.f, 0.f}, 0.f, 0.f);
        const auto grp = buildAndValidateMirroredPlacement(bot, asm0, pBad, batMdl, cat, true, false);
        RA2_REQUIRE_EQ(grp.items.size(), size_t{2});
        RA2_CHECK(!grp.allValid);
        RA2_CHECK(!grp.items[0].validation.valid);
        RA2_CHECK(!grp.items[1].validation.valid);
        RA2_CHECK_EQ(grp.alert, std::string("Components should not intersect the chassis or other components."));
    }

    // 3. ControlBoard cannot be mirrored.
    {
        const auto pCb = makeChassisPlacement("ControlBoard", cbFile, defaultMountId(cbMdl), {ctr.x - 0.30f, 0.f, 0.f}, 0.f, 0.f);
        const auto grp = buildAndValidateMirroredPlacement(bot, asm0, pCb, cbMdl, cat, true, false);
        RA2_REQUIRE_EQ(grp.items.size(), size_t{2});
        RA2_CHECK(!grp.allValid);
    }

    // 4a. Mirror X of asymmetric Angle Motor.
    {
        const auto pAm = makeChassisPlacement("SpinMotor", amFile, defaultMountId(amMdl), {ctr.x - 0.35f, 0.f, 0.f}, 0.f, 90.f);
        const auto amGrp = buildAndValidateMirroredPlacement(bot, asm0, pAm, amMdl, cat, true, false);
        RA2_REQUIRE_EQ(amGrp.items.size(), size_t{2});
        RA2_CHECK_MSG(amGrp.allValid, "Expected valid Mirror X AngleMotor: " << amGrp.alert);
        RA2_CHECK_NEAR(amGrp.items[1].comp.pos.x, ctr.x + 0.35f, 1e-3f);
        RA2_CHECK_NEAR(amGrp.items[1].comp.angle * kDeg, 270.f, 1e-2f);
    }

    // 4b. 4-way Mirror X+Z of symmetric Z-Tek drive motors + 4-way mirrored MiniWheels attached to all 4 motors.
    const std::string ztekFile = cat.canonicalFileFor("Components\\ztek1.txt");
    const ra2::GmfModel ztekMdl = loadMdl(ztekFile);
    const auto pMot = makeChassisPlacement("SpinMotor", ztekFile, defaultMountId(ztekMdl), {ctr.x - 0.50f, 0.f, -0.38f}, 0.f, 90.f);
    const auto motGrp = buildAndValidateMirroredPlacement(bot, asm0, pMot, ztekMdl, cat, true, true);
    RA2_REQUIRE_EQ(motGrp.items.size(), size_t{4});
    RA2_CHECK_MSG(motGrp.allValid, "Expected valid 4-way Z-Tek motor: " << motGrp.alert);
    RA2_CHECK_NEAR(motGrp.items[0].comp.angle * kDeg, 90.f, 1e-2f);
    RA2_CHECK_NEAR(motGrp.items[1].comp.angle * kDeg, 270.f, 1e-2f);
    RA2_CHECK_NEAR(motGrp.items[2].comp.angle * kDeg, 90.f, 1e-2f);
    RA2_CHECK_NEAR(motGrp.items[3].comp.angle * kDeg, 270.f, 1e-2f);
    for (const auto& it : motGrp.items) bot.components.push_back(it.comp);

    const ra2::AssembledBot asm4 = ra2::assembleBot(bot, cat, compDir);
    int axleMId = -1, whlMountId = -1;
    for (const auto& ap : listAttachPoints(ztekMdl)) if (ap.flags & kAttachAxleM) { axleMId = ap.id; break; }
    for (const auto& ap : listAttachPoints(whlMdl)) if (ap.flags & kAttachAxleF) { whlMountId = ap.id; break; }
    RA2_REQUIRE_GE(axleMId, 0);
    RA2_REQUIRE_GE(whlMountId, 0);
    const auto pWhl = makeAttachedPlacement("Wheel", whlFile, 1, axleMId, whlMountId, 0.f);
    const auto whlGrp = buildAndValidateMirroredPlacement(bot, asm4, pWhl, whlMdl, cat, true, true);
    RA2_REQUIRE_EQ(whlGrp.items.size(), size_t{4});
    RA2_CHECK_MSG(whlGrp.allValid, "Expected valid 4-way attached MiniWheel: " << whlGrp.alert);
    std::set<int> parents;
    for (const auto& it : whlGrp.items) parents.insert(it.comp.parent);
    RA2_CHECK_EQ(parents.size(), size_t{4});
    ctx.setNote(fmtNote("ctrX=%.2f motors=%zu wheels=%zu", ctr.x, motGrp.items.size(), whlGrp.items.size()));
}

RA2_TEST(workshop, spin_motor_torque_matches_arena, Unit) {
    // Bot Lab Test Drive SpinMotor torque per gain must match Arena (FUN_004810e0: gain * 40.0 N*m).
    RA2_CHECK_NEAR(ra2::wiring::kTorqueScale * ra2::wiring::kMotorPowerFrac, 40.f, 1e-4f);
    RA2_CHECK_NEAR(68.f * ra2::wiring::kTorqueScale * ra2::wiring::kMotorPowerFrac, 2720.f, 1e-2f);
}

RA2_TEST(workshop, wiring_editor_and_io, StockAssets) {
    using namespace ra2::wiring;
    using namespace ra2::placer;
    RA2_SKIP_IF(!ctx.env.hasStock(), "Stock assets not found");
    const std::string compDir = (ctx.env.stockRoot / "Components").string();
    ra2::ComponentCatalog cat;
    RA2_REQUIRE(cat.loadCfz((ctx.env.stockRoot / "Components.cfz").string()));

    ScopedTempDir tmp("wiring");
    const auto botPath = tmp / "wired.bot";
    RA2_REQUIRE(ra2::writeBlankBotFile(botPath.string(), "WireBot"));
    const std::vector<ra2::BotPoint2> bp = {{300, 200}, {700, 200}, {700, 800}, {300, 800}};
    const ra2::BotArmorSpec alum{1, 12.f, 200.f};
    RA2_REQUIRE(ra2::saveBotChassisStructureFile(botPath.string(), bp, bp, 0.55f, alum, 0));

    ra2::Bot bot = ra2::loadBotFile(botPath.string());
    const size_t origSkinBytes = bot.components[0].chassisTga.size();
    RA2_CHECK(!botHasControlBoard(bot));

    const std::string cbFile = cat.canonicalFileFor("Components\\controlboard.txt");
    const std::string ztekFile = cat.canonicalFileFor("Components\\ztek1.txt");
    const std::string flipFile = cat.canonicalFileFor("Components\\burst motor.txt");
    const ra2::GmfModel cbMdl = ra2::loadGmfFile(compDir + "/" + cat.modelFor(cbFile));
    const ra2::GmfModel ztekMdl = ra2::loadGmfFile(compDir + "/" + cat.modelFor(ztekFile));
    const ra2::GmfModel flipMdl = ra2::loadGmfFile(compDir + "/" + cat.modelFor(flipFile));

    bot.components.push_back(makeChassisPlacement("ControlBoard", cbFile, defaultMountId(cbMdl), {0.f, 0.f, 0.f}, 0.f, 0.f));
    bot.components.push_back(makeChassisPlacement("SpinMotor", ztekFile, defaultMountId(ztekMdl), {-0.2f, 0.f, 0.f}, 0.f, 90.f));
    const int spinIdx = static_cast<int>(bot.components.size()) - 1;
    bot.components.push_back(makeChassisPlacement("BurstMotor", flipFile, defaultMountId(flipMdl), {0.2f, 0.f, 0.f}, 0.f, 0.f));
    const int burstIdx = static_cast<int>(bot.components.size()) - 1;
    RA2_REQUIRE(ra2::saveBotComponentsFile(botPath.string(), bot, 0));

    RA2_CHECK(botHasControlBoard(bot));
    RA2_CHECK(isWireableComponentType("SpinMotor"));
    RA2_CHECK(isWireableComponentType("ServoMotor"));
    RA2_CHECK(isWireableComponentType("BurstMotor"));
    RA2_CHECK(isWireableComponentType("BurstPiston"));
    RA2_CHECK(isWireableComponentType("ServoPiston"));
    RA2_CHECK(isWireableComponentType("Steering"));
    RA2_CHECK(!isWireableComponentType("Battery"));
    RA2_CHECK(!isWireableComponentType("ControlBoard"));
    RA2_CHECK_EQ(validActionsFor("SpinMotor", kCtrlSwitch).size(), size_t{2});
    RA2_CHECK_EQ(validActionsFor("SpinMotor", kCtrlSwitch)[0], std::string("On/Off Clockwise"));
    RA2_CHECK_EQ(validActionsFor("SpinMotor", kCtrlButton)[0], std::string("On Clockwise"));
    RA2_CHECK_EQ(validActionsFor("SpinMotor", kCtrlAnalog)[0], std::string("Spin Clockwise"));
    RA2_CHECK_EQ(validActionsFor("BurstMotor", kCtrlButton)[0], std::string("Fire"));
    RA2_CHECK_EQ(validActionsFor("BurstPiston", kCtrlSwitch)[0], std::string("Fire"));
    RA2_CHECK_EQ(validActionsFor("ServoPiston", kCtrlAnalog).size(), size_t{2});
    RA2_CHECK_EQ(validActionsFor("Steering", kCtrlAnalog).size(), size_t{4});

    // Add Switch (0,0), Button (1,0), Analog (2,0); duplicate cell rejected.
    const int swIdx = addControl(bot, 0, 0, kCtrlSwitch, "Spinner", {44});
    const int btIdx = addControl(bot, 1, 0, kCtrlButton, "Flip", {45});
    const int anIdx = addControl(bot, 2, 0, kCtrlAnalog, "Drive", {200, 208});
    RA2_REQUIRE_EQ(swIdx, 0);
    RA2_REQUIRE_EQ(btIdx, 1);
    RA2_REQUIRE_EQ(anIdx, 2);
    RA2_CHECK_EQ(addControl(bot, 0, 0, kCtrlButton, "Dup", {57}), -1);

    // Wire components.
    setComponentControlLinks(bot, spinIdx, 0, 0, "On/Off Clockwise");
    setComponentControlLinks(bot, spinIdx, 2, 0, "Spin Clockwise", "Spin Counter-clockwise");
    setComponentControlLinks(bot, burstIdx, 1, 0, "Fire");
    RA2_CHECK_EQ(getLinkAction(bot, spinIdx, 0, 0, 0), std::string("On/Off Clockwise"));
    RA2_CHECK_EQ(getLinkAction(bot, spinIdx, 2, 0, 1), std::string("Spin Counter-clockwise"));

    // Move Switch from (0,0) to (0,1) => its BotLink must remap.
    RA2_REQUIRE(moveControlToCell(bot, swIdx, 0, 1));
    RA2_CHECK_EQ(findControlAtCell(bot, 0, 0), -1);
    RA2_CHECK_EQ(findControlAtCell(bot, 0, 1), swIdx);
    RA2_CHECK_EQ(getLinkAction(bot, spinIdx, 0, 1, 0), std::string("On/Off Clockwise"));
    RA2_CHECK_EQ(wiredComponentsForControl(bot, 0, 1).size(), size_t{1});

    // Save & reload lossless round-trip (skin bytes untouched).
    RA2_REQUIRE(ra2::saveBotWiringFile(botPath.string(), bot));
    ra2::Bot reloaded = ra2::loadBotFile(botPath.string());
    RA2_CHECK_EQ(reloaded.components[0].chassisTga.size(), origSkinBytes);
    RA2_REQUIRE_EQ(reloaded.controls.size(), size_t{3});
    RA2_CHECK_EQ(reloaded.controls[0].name, std::string("Spinner"));
    RA2_CHECK_EQ(reloaded.controls[0].kind[0], 0);
    RA2_CHECK_EQ(reloaded.controls[0].kind[1], 1);
    RA2_CHECK_EQ(reloaded.controls[0].kind[2], kCtrlSwitch);
    RA2_REQUIRE_EQ(reloaded.controls[0].keys.size(), size_t{1});
    RA2_CHECK_EQ(reloaded.controls[0].keys[0], 44);
    RA2_REQUIRE_EQ(reloaded.controls[2].keys.size(), size_t{2});
    RA2_CHECK_EQ(reloaded.controls[2].keys[0], 200);
    RA2_CHECK_EQ(reloaded.controls[2].keys[1], 208);
    RA2_REQUIRE_EQ(reloaded.links.size(), size_t{4});
    RA2_CHECK_EQ(getLinkAction(reloaded, spinIdx, 0, 1, 0), std::string("On/Off Clockwise"));
    RA2_CHECK_EQ(getLinkAction(reloaded, spinIdx, 2, 0, 0), std::string("Spin Clockwise"));
    RA2_CHECK_EQ(getLinkAction(reloaded, spinIdx, 2, 0, 1), std::string("Spin Counter-clockwise"));
    RA2_CHECK_EQ(getLinkAction(reloaded, burstIdx, 1, 0, 0), std::string("Fire"));

    // Delete Switch => prunes its 1 link while keeping Analog & Button links.
    const int pruned = removeControl(reloaded, 0);
    RA2_CHECK_EQ(pruned, 1);
    RA2_REQUIRE_EQ(reloaded.controls.size(), size_t{2});
    RA2_REQUIRE_EQ(reloaded.links.size(), size_t{3});
    RA2_REQUIRE(ra2::saveBotWiringFile(botPath.string(), reloaded));
    const ra2::Bot reloaded2 = ra2::loadBotFile(botPath.string());
    RA2_CHECK_EQ(reloaded2.controls.size(), size_t{2});
    RA2_CHECK_EQ(reloaded2.links.size(), size_t{3});
    ctx.setNote(fmtNote("ctrls=%zu links=%zu pruned=%d", reloaded.controls.size(), reloaded.links.size(), pruned));
}

RA2_TEST(workshop, wiring_live_preview, StockAssets) {
    using namespace ra2::wiring;
    using namespace ra2::placer;
    RA2_SKIP_IF(!ctx.env.hasStock(), "Stock assets not found");
    const std::string compDir = (ctx.env.stockRoot / "Components").string();
    ra2::ComponentCatalog cat;
    RA2_REQUIRE(cat.loadCfz((ctx.env.stockRoot / "Components.cfz").string()));

    ScopedTempDir tmp("wireprev");
    const auto botPath = tmp / "preview.bot";
    RA2_REQUIRE(ra2::writeBlankBotFile(botPath.string(), "PrevBot"));
    const std::vector<ra2::BotPoint2> bp = {{300, 200}, {700, 200}, {700, 800}, {300, 800}};
    const ra2::BotArmorSpec alum{1, 12.f, 200.f};
    RA2_REQUIRE(ra2::saveBotChassisStructureFile(botPath.string(), bp, bp, 0.55f, alum, 0));

    ra2::Bot bot = ra2::loadBotFile(botPath.string());
    const std::string cbFile = cat.canonicalFileFor("Components\\controlboard.txt");
    const std::string ztekFile = cat.canonicalFileFor("Components\\ztek1.txt");
    const std::string whlFile = cat.canonicalFileFor("Components\\miniwheel.txt");
    const std::string flipFile = cat.canonicalFileFor("Components\\burst motor.txt");
    const std::string pistFile = cat.canonicalFileFor("Components\\burstpiston1.txt");

    const ra2::GmfModel cbMdl = ra2::loadGmfFile(compDir + "/" + cat.modelFor(cbFile));
    const ra2::GmfModel ztekMdl = ra2::loadGmfFile(compDir + "/" + cat.modelFor(ztekFile));
    const ra2::GmfModel whlMdl = ra2::loadGmfFile(compDir + "/" + cat.modelFor(whlFile));
    const ra2::GmfModel flipMdl = ra2::loadGmfFile(compDir + "/" + cat.modelFor(flipFile));

    bot.components.push_back(makeChassisPlacement("ControlBoard", cbFile, defaultMountId(cbMdl), {0.f, 0.f, 0.f}, 0.f, 0.f));
    bot.components.push_back(makeChassisPlacement("SpinMotor", ztekFile, defaultMountId(ztekMdl), {-0.2f, 0.f, 0.f}, 0.f, 90.f));
    const int spinIdx = static_cast<int>(bot.components.size()) - 1;

    int axleMId = -1, whlMountId = -1;
    for (const auto& ap : listAttachPoints(ztekMdl)) if (ap.flags & kAttachAxleM) { axleMId = ap.id; break; }
    for (const auto& ap : listAttachPoints(whlMdl)) if (ap.flags & kAttachAxleF) { whlMountId = ap.id; break; }
    RA2_REQUIRE_GE(axleMId, 0);
    RA2_REQUIRE_GE(whlMountId, 0);
    bot.components.push_back(makeAttachedPlacement("Wheel", whlFile, spinIdx, axleMId, whlMountId, 0.f));
    const int whlIdx = static_cast<int>(bot.components.size()) - 1;

    auto flipComp = makeChassisPlacement("BurstMotor", flipFile, defaultMountId(flipMdl), {0.2f, 0.f, 0.f}, 0.f, 0.f);
    flipComp.hasBurstLimits = true;
    flipComp.burstStart = 0.f;
    flipComp.burstEnd = 1.0f;
    bot.components.push_back(std::move(flipComp));
    const int burstIdx = static_cast<int>(bot.components.size()) - 1;

    int pistIdx = -1;
    if (!cat.modelFor(pistFile).empty()) {
        const ra2::GmfModel pistMdl = ra2::loadGmfFile(compDir + "/" + cat.modelFor(pistFile));
        bot.components.push_back(makeChassisPlacement("BurstPiston", pistFile, defaultMountId(pistMdl), {0.f, 0.f, 0.25f}, 0.f, 0.f));
        pistIdx = static_cast<int>(bot.components.size()) - 1;
    }

    const ra2::AssembledBot asmBot = ra2::assembleBot(bot, cat, compDir);
    RA2_REQUIRE(addControl(bot, 0, 0, kCtrlSwitch, "SpinSw", {44}) == 0);
    RA2_REQUIRE(addControl(bot, 1, 0, kCtrlAnalog, "SpinAn", {200, 208}) == 1);
    RA2_REQUIRE(addControl(bot, 2, 0, kCtrlButton, "FlipBt", {45}) == 2);
    setComponentControlLinks(bot, spinIdx, 0, 0, "On/Off Clockwise");
    setComponentControlLinks(bot, spinIdx, 1, 0, "Spin Clockwise", "Spin Counter-clockwise");
    setComponentControlLinks(bot, burstIdx, 2, 0, "Fire");
    if (pistIdx >= 0) {
        RA2_REQUIRE(addControl(bot, 2, 1, kCtrlButton, "PistBt", {46}) == 3);
        setComponentControlLinks(bot, pistIdx, 2, 1, "Fire");
    }

    WiringPreviewPose pose;
    std::vector<ra2::Mat4> bodyD, moveD;
    std::vector<std::vector<ra2::Mat4>> hubD;
    auto matDiff = [](const ra2::Mat4& a, const ra2::Mat4& b) {
        float d = 0.f;
        for (int r = 0; r < 4; ++r)
            for (int c = 0; c < 4; ++c)
                d = std::max(d, std::fabs(a.m[r][c] - b.m[r][c]));
        return d;
    };

    // 1. Spin-up inertia & coasting: SpinMotor ramps smoothly to rated speed (not clamped to 18) and coasts on release.
    const ra2::ComponentStats* ztekSt = cat.statsFor(ztekFile);
    const float ratedSpin = (ztekSt && ztekSt->speed > 0.f) ? ztekSt->speed : 24.f;
    pose.prepare(bot, asmBot, cat);
    std::map<int, float> sig{{controlSignalKey(0, 0), 1.f}};
    pose.step(bot, asmBot, cat, sig, 1.f / 60.f);
    const float vEarly = pose.angVel[spinIdx];
    RA2_CHECK_GT(vEarly, 0.f);
    RA2_CHECK_LT(vEarly, ratedSpin);  // inertia prevents instantaneous jump to rated speed
    for (int i = 0; i < 150; ++i) pose.step(bot, asmBot, cat, sig, 1.f / 60.f);
    RA2_CHECK_GT(pose.angVel[spinIdx], vEarly);
    RA2_CHECK_NEAR(pose.angVel[spinIdx], ratedSpin, 0.25f);
    RA2_CHECK_GT(pose.angle[spinIdx], 0.5f);
    pose.computePartDeltas(bot, asmBot, cat, bodyD, moveD, hubD);
    RA2_CHECK_LT(matDiff(bodyD[spinIdx], ra2::Mat4{}), 1e-4f);
    RA2_CHECK_GT(matDiff(moveD[spinIdx], ra2::Mat4{}), 1e-2f);
    RA2_CHECK_LT(matDiff(bodyD[whlIdx], moveD[spinIdx]), 1e-4f);

    // Release Switch -> coasts down gradually rather than snapping immediately to zero.
    sig.clear();
    pose.step(bot, asmBot, cat, sig, 1.f / 60.f);
    RA2_CHECK_GT(pose.angVel[spinIdx], 0.1f);
    RA2_CHECK_LT(pose.angVel[spinIdx], ratedSpin);

    // 2. Analog -1 (Counter-clockwise) -> SpinMotor reverses direction.
    const float angAfterCw = pose.angle[spinIdx];
    sig = {{controlSignalKey(1, 0), -1.f}};
    for (int i = 0; i < 240; ++i) pose.step(bot, asmBot, cat, sig, 1.f / 60.f);
    RA2_CHECK_LT(pose.angVel[spinIdx], 0.f);
    RA2_CHECK_LT(pose.angle[spinIdx], angAfterCw);

    // 3. True one-shot BurstMotor cycle (Idle -> Firing -> Holding -> Retracting -> Idle) even if key is released after 1 frame.
    sig = {{controlSignalKey(2, 0), 1.f}};
    pose.step(bot, asmBot, cat, sig, 1.f / 60.f);
    RA2_CHECK(pose.justFired[burstIdx]);
    RA2_CHECK_EQ(static_cast<int>(pose.burstState[burstIdx]), static_cast<int>(PreviewBurstState::Firing));
    sig.clear();
    bool hitHolding = false, hitRetracting = false;
    for (int i = 0; i < 120; ++i) {
        pose.step(bot, asmBot, cat, sig, 1.f / 60.f);
        if (pose.burstState[burstIdx] == PreviewBurstState::Holding) hitHolding = true;
        if (pose.burstState[burstIdx] == PreviewBurstState::Retracting) hitRetracting = true;
    }
    RA2_CHECK(hitHolding);
    RA2_CHECK(hitRetracting);
    RA2_CHECK_EQ(static_cast<int>(pose.burstState[burstIdx]), static_cast<int>(PreviewBurstState::Idle));
    RA2_CHECK_NEAR(pose.angle[burstIdx], 0.0f, 1e-2f);

    // 4. True one-shot BurstPiston cycle with cooldown.
    RA2_REQUIRE_GE(pistIdx, 0);
    sig = {{controlSignalKey(2, 1), 1.f}};
    pose.step(bot, asmBot, cat, sig, 1.f / 60.f);
    RA2_CHECK(pose.justFired[pistIdx]);
    RA2_CHECK_EQ(static_cast<int>(pose.burstState[pistIdx]), static_cast<int>(PreviewBurstState::Firing));
    float maxSlide = 0.f;
    sig.clear();
    for (int i = 0; i < 120; ++i) {
        pose.step(bot, asmBot, cat, sig, 1.f / 60.f);
        maxSlide = std::max(maxSlide, pose.slidePos[pistIdx]);
    }
    RA2_CHECK_GT(maxSlide, 0.1f);
    RA2_CHECK_EQ(static_cast<int>(pose.burstState[pistIdx]), static_cast<int>(PreviewBurstState::Idle));
    RA2_CHECK_NEAR(pose.slidePos[pistIdx], 0.f, 1e-2f);

    ctx.setNote(fmtNote("I=%.3f ratedW=%.1f maxSlide=%.2f", pose.inertia[spinIdx], ratedSpin, maxSlide));
}

RA2_TEST(workshop, chassis_point_coords, Unit) {
    using namespace ra2::chassis;

    // 1. Open freeform polyline: valid edit succeeds; out-of-range, too-close, and self-crossing rejected.
    {
        std::vector<ra2::BotPoint2> bot = {{200, 200}, {600, 200}, {600, 500}, {300, 500}};
        std::vector<ra2::BotPoint2> top;
        std::string err;

        RA2_CHECK(trySetOutlinePoint(bot, top, false, false, 3, {250.4f, 520.6f}, &err));
        RA2_CHECK_NEAR(bot[3].x, 250.f, 1e-4f);
        RA2_CHECK_NEAR(bot[3].y, 521.f, 1e-4f);

        const auto snap = bot;
        err.clear();
        RA2_CHECK(!trySetOutlinePoint(bot, top, false, false, 0, {-10.f, 200.f}, &err));
        RA2_CHECK(!err.empty());
        RA2_CHECK_EQ(bot[0].x, snap[0].x);

        err.clear();
        RA2_CHECK(!trySetOutlinePoint(bot, top, false, false, 0, {1050.f, 200.f}, &err));
        RA2_CHECK(!err.empty());
        RA2_CHECK_EQ(bot[0].x, snap[0].x);

        // Too close to vertex 1 (600, 200).
        err.clear();
        RA2_CHECK(!trySetOutlinePoint(bot, top, false, false, 0, {550.f, 200.f}, &err));
        RA2_CHECK(!err.empty());
        RA2_CHECK_EQ(bot[0].x, snap[0].x);

        // Move vertex 3 across segment (0)-(1) to create a crossing open polyline.
        err.clear();
        RA2_CHECK(!trySetOutlinePoint(bot, top, false, false, 3, {400.f, 100.f}, &err));
        RA2_CHECK(!err.empty());
        RA2_CHECK_EQ(bot[3].x, snap[3].x);
        RA2_CHECK_EQ(bot[3].y, snap[3].y);
    }

    // 2. Closed Step 1 baseplate: valid edit shifts both bottomBp[i] and topBp[i]; invalid leaves both unchanged.
    {
        std::vector<ra2::BotPoint2> bot = {{300, 200}, {700, 200}, {700, 800}, {300, 800}};
        std::vector<ra2::BotPoint2> top = bot;
        std::string err;

        RA2_REQUIRE(trySetOutlinePoint(bot, top, true, false, 1, {760.f, 240.f}, &err));
        RA2_CHECK_NEAR(bot[1].x, 760.f, 1e-4f);
        RA2_CHECK_NEAR(bot[1].y, 240.f, 1e-4f);
        RA2_CHECK_NEAR(top[1].x, 760.f, 1e-4f);
        RA2_CHECK_NEAR(top[1].y, 240.f, 1e-4f);
        RA2_CHECK(validateOutlinePair(bot, top));

        const auto snapB = bot;
        const auto snapT = top;
        err.clear();
        // Self-crossing / invalid baseplate edit leaves both plates unchanged.
        RA2_CHECK(!trySetOutlinePoint(bot, top, true, false, 1, {100.f, 900.f}, &err));
        RA2_CHECK(!err.empty());
        for (size_t i = 0; i < bot.size(); ++i) {
            RA2_CHECK_NEAR(bot[i].x, snapB[i].x, 1e-4f);
            RA2_CHECK_NEAR(bot[i].y, snapB[i].y, 1e-4f);
            RA2_CHECK_NEAR(top[i].x, snapT[i].x, 1e-4f);
            RA2_CHECK_NEAR(top[i].y, snapT[i].y, 1e-4f);
        }
    }

    // 3. Closed Step 2 topplate: valid inward wedge edit moves only topBp; excessive twist/crossing/OOB rejected.
    {
        std::vector<ra2::BotPoint2> bot = {{300, 200}, {700, 200}, {700, 800}, {300, 800}};
        std::vector<ra2::BotPoint2> top = bot;
        std::string err;

        // Moving (300, 200) -> (300, 400) bends edge (0)-(1) by atan(200/400) = 26.57 deg (< 30 deg).
        RA2_REQUIRE(trySetOutlinePoint(bot, top, true, true, 0, {300.f, 400.f}, &err));
        RA2_CHECK_NEAR(top[0].x, 300.f, 1e-4f);
        RA2_CHECK_NEAR(top[0].y, 400.f, 1e-4f);
        RA2_CHECK_NEAR(bot[0].x, 300.f, 1e-4f);
        RA2_CHECK_NEAR(bot[0].y, 200.f, 1e-4f);

        const auto snapT = top;
        err.clear();
        // Excessive twist: atan(350/400) = 41.2 deg (> 30 deg).
        RA2_CHECK(!trySetOutlinePoint(bot, top, true, true, 0, {300.f, 550.f}, &err));
        RA2_CHECK(!err.empty());
        RA2_CHECK_NEAR(top[0].y, snapT[0].y, 1e-4f);

        err.clear();
        // Crossing top outline.
        RA2_CHECK(!trySetOutlinePoint(bot, top, true, true, 0, {800.f, 900.f}, &err));
        RA2_CHECK(!err.empty());
        RA2_CHECK_NEAR(top[0].x, snapT[0].x, 1e-4f);

        err.clear();
        // Out of bounds.
        RA2_CHECK(!trySetOutlinePoint(bot, top, true, true, 0, {300.f, -5.f}, &err));
        RA2_CHECK(!err.empty());
        RA2_CHECK_NEAR(top[0].y, snapT[0].y, 1e-4f);
    }

    ctx.setNote("open+step1+step2 verified");
}

RA2_TEST(workshop, paint_shop_core, StockAssets) {
    using namespace ra2::paint;
    RA2_SKIP_IF(!ctx.env.hasStock(), "Stock assets not found");

    // 1. Asset library scanning.
    const PaintLibrary lib = scanPaintLibrary(ctx.env.stockRoot);
    RA2_CHECK_GT(lib.textureFills.size(), size_t{10});
    RA2_CHECK_GT(lib.surfaceLayers.size(), size_t{4});
    RA2_CHECK_EQ(lib.edgeStyles.size(), size_t{9});
    RA2_CHECK_GT(lib.decals.size(), size_t{10});

    const EdgeStyle* notches = nullptr;
    for (const auto& es : lib.edgeStyles) {
        if (es.name == "notches.tga") { notches = &es; break; }
    }
    RA2_REQUIRE(notches != nullptr);
    RA2_CHECK_NEAR(notches->lengthRatio, 0.1f, 1e-4f);
    RA2_CHECK_NEAR(notches->widthPx, 5.f, 1e-4f);

    // 2. Stock Bot0.bot retains UV polygons, UV rects, and face groups.
    const std::filesystem::path bot0Path = ctx.env.stockRoot / "Teams" / "Team3" / "Bot0.bot";
    if (std::filesystem::exists(bot0Path)) {
        const ra2::Bot b0 = ra2::loadBotFile(bot0Path.string());
        RA2_REQUIRE(!b0.components.empty());
        RA2_CHECK_GT(b0.components[0].uvPolys.size(), size_t{2});
        RA2_CHECK_GT(b0.components[0].uvRects.size(), size_t{2});
        RA2_CHECK_GT(b0.components[0].faceGroups.size(), size_t{2});
    }

    // Freshly built chassis in temp dir.
    ScopedTempDir tmp("paintshop");
    const auto botPath = tmp / "paintbot.bot";
    RA2_REQUIRE(ra2::writeBlankBotFile(botPath.string(), "PaintBot"));
    const std::vector<ra2::BotPoint2> bp = {{300, 200}, {700, 200}, {700, 800}, {300, 800}};
    const ra2::BotArmorSpec alum{1, 12.f, 200.f};
    RA2_REQUIRE(ra2::saveBotChassisStructureFile(botPath.string(), bp, bp, 0.55f, alum, 0));

    ra2::Bot bot = ra2::loadBotFile(botPath.string());
    RA2_REQUIRE(!bot.components.empty());
    const ra2::BotComponent& ch = bot.components[0];
    RA2_REQUIRE_EQ(ch.uvPolys.size(), size_t{6});
    RA2_REQUIRE_EQ(ch.uvRects.size(), size_t{6});
    RA2_REQUIRE_GT(ch.faceGroups.size(), size_t{0});

    const ChassisPanelInfo panels = buildChassisPanels(ch);
    RA2_REQUIRE_EQ(panels.uvRects.size(), size_t{6});

    // 3. Raycast top panel (from above) and side panel (from +X side).
    const auto hitTop = raycastChassisMesh(ch, panels, {0.f, 3.f, 0.f}, {0.f, -1.f, 0.f});
    RA2_REQUIRE(hitTop.hit);
    RA2_CHECK_EQ(hitTop.panelIdx, 1);
    RA2_CHECK_GT(hitTop.u, 0.f);
    RA2_CHECK_LT(hitTop.u, 1.f);
    RA2_CHECK_GT(hitTop.v, 0.f);
    RA2_CHECK_LT(hitTop.v, 1.f);

    const auto hitSide = raycastChassisMesh(ch, panels, {3.f, 0.25f, 0.f}, {-1.f, 0.f, 0.f});
    RA2_REQUIRE(hitSide.hit);
    RA2_CHECK_GE(hitSide.panelIdx, 2);

    // 4. Color Fill modifies only the target panel; Texture Fill & Surface Layers load and apply cleanly.
    RgbaImage canvas = loadChassisCanvas(ch.chassisTga);
    RA2_REQUIRE_EQ(canvas.w, kChassisTexSize);
    RA2_REQUIRE_EQ(canvas.h, kChassisTexSize);
    RA2_CHECK_EQ(canvas.px[3], static_cast<uint8_t>(255));  // forced opaque from stock A=0

    const auto rcTop = panels.uvRects[1];
    const auto rcSide = panels.uvRects[hitSide.panelIdx];
    const int topCx = (rcTop[0] + rcTop[2]) / 2;
    const int topCy = (rcTop[1] + rcTop[3]) / 2;
    const int sideCx = (rcSide[0] + rcSide[2]) / 2;
    const int sideCy = (rcSide[1] + rcSide[3]) / 2;

    applyColorFillPanel(canvas, panels, 1, {200, 40, 20});
    const size_t topOff = (static_cast<size_t>(topCy) * canvas.w + topCx) * 4u;
    const size_t sideOff = (static_cast<size_t>(sideCy) * canvas.w + sideCx) * 4u;
    RA2_CHECK_EQ(canvas.px[topOff + 0], static_cast<uint8_t>(200));
    RA2_CHECK_EQ(canvas.px[topOff + 1], static_cast<uint8_t>(40));
    RA2_CHECK_EQ(canvas.px[topOff + 2], static_cast<uint8_t>(20));
    RA2_CHECK_EQ(canvas.px[sideOff + 0], static_cast<uint8_t>(255));  // untouched

    // Texture fill + surface layer on stock files.
    RgbaImage texImg, surfImg;
    RA2_REQUIRE(loadImageFile(lib.textureFills[0].fullPath, texImg));
    RA2_REQUIRE(loadImageFile(lib.surfaceLayers[0].fullPath, surfImg));
    applyTextureFillPanel(canvas, panels, hitSide.panelIdx, texImg);
    applySurfaceLayerPanel(canvas, panels, hitSide.panelIdx, surfImg);

    // 5. Edge Line (notches.tga) alters perimeter of panel 1 without modifying its interior center.
    RgbaImage notchImg;
    RA2_REQUIRE(loadImageFile(notches->tgaPath, notchImg));
    const RgbaImage beforeEdge = canvas;
    applyEdgeLinePanel(canvas, panels, 1, *notches, notchImg);
    RA2_CHECK_EQ(canvas.px[topOff + 0], beforeEdge.px[topOff + 0]);
    RA2_CHECK_EQ(canvas.px[topOff + 1], beforeEdge.px[topOff + 1]);
    RA2_CHECK_EQ(canvas.px[topOff + 2], beforeEdge.px[topOff + 2]);
    int edgeDiff = 0;
    for (int y = rcTop[1]; y <= rcTop[3]; ++y) {
        for (int x = rcTop[0]; x <= rcTop[2]; ++x) {
            const size_t o = (static_cast<size_t>(y) * canvas.w + x) * 4u;
            if (canvas.px[o] != beforeEdge.px[o] || canvas.px[o + 1] != beforeEdge.px[o + 1] ||
                canvas.px[o + 2] != beforeEdge.px[o + 2]) ++edgeDiff;
        }
    }
    RA2_CHECK_GT(edgeDiff, 20);

    // 6. Decal (Hexes.tga) stamps clipped strictly inside target panel's uvRect.
    const LibraryItem* hexes = nullptr;
    for (const auto& d : lib.decals) {
        if (d.name == "Hexes.tga") { hexes = &d; break; }
    }
    RA2_REQUIRE(hexes != nullptr);
    RgbaImage hexImg;
    RA2_REQUIRE(loadImageFile(hexes->fullPath, hexImg));
    const RgbaImage beforeDecal = canvas;
    applyDecal(canvas, panels, 1, static_cast<float>(rcTop[0]), static_cast<float>(rcTop[1]), 0.8f, hexImg, 0.f);
    int outsideDiff = 0, insideDiff = 0;
    for (int y = 0; y < canvas.h; ++y) {
        for (int x = 0; x < canvas.w; ++x) {
            const size_t o = (static_cast<size_t>(y) * canvas.w + x) * 4u;
            const bool diff = (canvas.px[o] != beforeDecal.px[o] || canvas.px[o + 1] != beforeDecal.px[o + 1] ||
                               canvas.px[o + 2] != beforeDecal.px[o + 2]);
            if (!diff) continue;
            const bool inRc = (x >= rcTop[0] && x <= rcTop[2] && y >= rcTop[1] && y <= rcTop[3]);
            if (inRc) ++insideDiff;
            else ++outsideDiff;
        }
    }
    RA2_CHECK_GT(insideDiff, 20);
    RA2_CHECK_EQ(outsideDiff, 0);

    // 7. Export Paint Template -> writeBmp24File -> importCustomPaint round-trip.
    const auto tmplPath = tmp / "template.bmp";
    RA2_REQUIRE(exportPaintTemplate(tmplPath.string(), panels, nullptr));
    RgbaImage reimp;
    RA2_REQUIRE(importCustomPaint(tmplPath.string(), reimp));
    RA2_CHECK_EQ(reimp.w, kChassisTexSize);
    RA2_CHECK_EQ(reimp.h, kChassisTexSize);
    int greenPx = 0, redPx = 0;
    for (size_t i = 0; i < reimp.px.size(); i += 4u) {
        if (reimp.px[i] > 200 && reimp.px[i + 1] < 40 && reimp.px[i + 2] < 40) ++redPx;
        if (reimp.px[i + 1] > 200 && reimp.px[i] < 40 && reimp.px[i + 2] < 40) ++greenPx;
    }
    RA2_CHECK_GT(redPx, 10000);
    RA2_CHECK_GT(greenPx, 500);

    // 8. Whole-canvas stretch parity vs per-panel stretch.
    {
        RgbaImage grad;
        grad.w = 2; grad.h = 2;
        grad.px = {
            255,   0,   0, 255,    0, 255,   0, 255,
              0,   0, 255, 255,  255, 255,   0, 255,
        };
        RgbaImage allCanvas = loadChassisCanvas({});
        applyColorFillAll(allCanvas, panels, {12, 34, 56});
        RA2_CHECK_EQ(allCanvas.px[0], static_cast<uint8_t>(12));
        RA2_CHECK_EQ(allCanvas.px[1], static_cast<uint8_t>(34));
        RA2_CHECK_EQ(allCanvas.px[2], static_cast<uint8_t>(56));
        const size_t lastOff = (static_cast<size_t>(allCanvas.h - 1) * allCanvas.w + (allCanvas.w - 1)) * 4u;
        RA2_CHECK_EQ(allCanvas.px[lastOff + 0], static_cast<uint8_t>(12));

        // applyTextureFillAll stretches full texture over 0..255 (corners match grad corners, including (0,0)).
        applyTextureFillAll(allCanvas, panels, grad);
        RA2_CHECK_EQ(allCanvas.px[0], static_cast<uint8_t>(255));
        RA2_CHECK_EQ(allCanvas.px[1], static_cast<uint8_t>(0));
        RA2_CHECK_EQ(allCanvas.px[lastOff + 0], static_cast<uint8_t>(255));
        RA2_CHECK_EQ(allCanvas.px[lastOff + 1], static_cast<uint8_t>(255));
        RA2_CHECK_EQ(allCanvas.px[lastOff + 2], static_cast<uint8_t>(0));

        // applyTextureFillPanel stretches full texture over only the panel's uvRect without altering (0,0).
        RgbaImage panelCanvas = loadChassisCanvas({});
        applyTextureFillPanel(panelCanvas, panels, 1, grad);
        RA2_CHECK_EQ(panelCanvas.px[0], static_cast<uint8_t>(255));
        RA2_CHECK_EQ(panelCanvas.px[1], static_cast<uint8_t>(255));
        RA2_CHECK_EQ(panelCanvas.px[2], static_cast<uint8_t>(255));
        const size_t pTL = (static_cast<size_t>(rcTop[1]) * panelCanvas.w + rcTop[0]) * 4u;
        const size_t pBR = (static_cast<size_t>(rcTop[3]) * panelCanvas.w + rcTop[2]) * 4u;
        RA2_CHECK_EQ(panelCanvas.px[pTL + 0], static_cast<uint8_t>(255));
        RA2_CHECK_EQ(panelCanvas.px[pTL + 1], static_cast<uint8_t>(0));
        RA2_CHECK_EQ(panelCanvas.px[pBR + 0], static_cast<uint8_t>(255));
        RA2_CHECK_EQ(panelCanvas.px[pBR + 1], static_cast<uint8_t>(255));
        RA2_CHECK_EQ(panelCanvas.px[pBR + 2], static_cast<uint8_t>(0));
    }

    // 9. Encode & persist painted skin into .bot via updateBotOverviewFile.
    const std::vector<uint8_t> newTga = encodeChassisTga(canvas);
    RA2_REQUIRE(ra2::updateBotOverviewFile(botPath.string(), "PaintBot", 0, 0.f, nullptr, nullptr, &newTga));
    const ra2::Bot reloaded = ra2::loadBotFile(botPath.string());
    const RgbaImage reloadedCanvas = loadChassisCanvas(reloaded.components[0].chassisTga);
    RA2_CHECK_EQ(reloadedCanvas.px[topOff + 0], canvas.px[topOff + 0]);
    RA2_CHECK_EQ(reloadedCanvas.px[topOff + 1], canvas.px[topOff + 1]);
    RA2_CHECK_EQ(reloadedCanvas.px[topOff + 2], canvas.px[topOff + 2]);

    ctx.setNote(fmtNote("edges=%zu edgeDiff=%d decalIn=%d green=%d", lib.edgeStyles.size(), edgeDiff, insideDiff, greenPx));
}

RA2_TEST(workshop, subtree_transform, StockAssets) {
    using namespace ra2::placer;
    RA2_SKIP_IF(!ctx.env.hasStock(), "Stock assets not found");
    const std::string compDir = (ctx.env.stockRoot / "Components").string();
    ra2::ComponentCatalog cat;
    RA2_REQUIRE(cat.loadCfz((ctx.env.stockRoot / "Components.cfz").string()));

    // Spacious chassis: X, Z in [-0.88..0.88], height 0.90m so a multi-level tower moves freely inside.
    ScopedTempDir tmp("subtreexf");
    const auto botPath = tmp / "super.bot";
    RA2_REQUIRE(ra2::writeBlankBotFile(botPath.string(), "SuperBot"));
    const std::vector<ra2::BotPoint2> bp = {{100, 100}, {900, 100}, {900, 900}, {100, 900}};
    const ra2::BotArmorSpec alum{1, 12.f, 200.f};
    RA2_REQUIRE(ra2::saveBotChassisStructureFile(botPath.string(), bp, bp, 0.90f, alum, 0));

    ra2::Bot bot = ra2::loadBotFile(botPath.string());
    auto loadMdl = [&](const std::string& cf) -> ra2::GmfModel {
        return ra2::loadGmfFile(compDir + "/" + cat.modelFor(cf));
    };

    const std::string ztekFile = cat.canonicalFileFor("Components\\ztek1.txt");
    const std::string whlFile = cat.canonicalFileFor("Components\\miniwheel.txt");
    const std::string batFile = cat.canonicalFileFor("Components\\supervolt battery.txt");
    const std::string braceFile = cat.canonicalFileFor("Components\\angle_bracket.txt");
    const ra2::GmfModel ztekMdl = loadMdl(ztekFile);
    const ra2::GmfModel whlMdl = loadMdl(whlFile);
    const ra2::GmfModel batMdl = loadMdl(batFile);

    // 1. Anchor (parent 0) -> child extender or motor -> grandchild wheel, plus obstacle battery elsewhere.
    const std::string extFile = cat.modelFor("Components\\short_extender.txt").empty()
        ? cat.canonicalFileFor("Components\\t_bar.txt")
        : cat.canonicalFileFor("Components\\short_extender.txt");
    int anchorIdx = -1, childIdx = -1, grandIdx = -1;

    // Place anchor Z-Tek at (-0.25, 0, -0.20) height 0.05, facing 0 deg.
    bot.components.push_back(makeChassisPlacement("SpinMotor", ztekFile, defaultMountId(ztekMdl), {-0.25f, 0.f, -0.20f}, 0.05f, 0.f));
    anchorIdx = static_cast<int>(bot.components.size()) - 1;

    // Attach wheel onto Z-Tek axle (child).
    int ztekAxleM = -1, whlAxleF = -1;
    for (const auto& ap : listAttachPoints(ztekMdl)) if (ap.flags & kAttachAxleM) { ztekAxleM = ap.id; break; }
    for (const auto& ap : listAttachPoints(whlMdl)) if (ap.flags & kAttachAxleF) { whlAxleF = ap.id; break; }
    RA2_REQUIRE_GE(ztekAxleM, 0);
    RA2_REQUIRE_GE(whlAxleF, 0);

    // Optional 3-level chain via an extender if available with both GenericF & GenericM (or AxleM).
    std::string chosenExtFile;
    int extMountF = -1, extMountOut = -1;
    for (const char* cand : {"Components\\angle_bracket.txt", "Components\\short_t.txt", "Components\\ext_short.txt", "Components\\rightangle_drive.txt"}) {
        const std::string cf = cat.canonicalFileFor(cand);
        if (cf.empty() || cat.modelFor(cf).empty()) continue;
        const ra2::GmfModel em = loadMdl(cf);
        int mf = -1, mo = -1;
        for (const auto& ap : listAttachPoints(em)) {
            if (mf < 0 && (ap.flags & kAttachGenericF)) mf = ap.id;
            if (mo < 0 && (ap.flags & (kAttachAxleM | kAttachGenericM))) mo = ap.id;
        }
        if (mf >= 0 && mo >= 0 && mf != mo) {
            chosenExtFile = cf; extMountF = mf; extMountOut = mo; break;
        }
    }
    if (!chosenExtFile.empty()) {
        int anchorGenM = -1;
        for (const auto& ap : listAttachPoints(ztekMdl)) if (ap.flags & kAttachGenericM) { anchorGenM = ap.id; break; }
        if (anchorGenM >= 0) {
            bot.components.push_back(makeAttachedPlacement("Extender", chosenExtFile, anchorIdx, anchorGenM, extMountF, 0.f));
            childIdx = static_cast<int>(bot.components.size()) - 1;
            const ra2::GmfModel em = loadMdl(chosenExtFile);
            int extOutFlag = -1;
            for (const auto& ap : listAttachPoints(em)) if (ap.id == extMountOut) extOutFlag = static_cast<int>(ap.flags);
            if (extOutFlag & kAttachAxleM) {
                bot.components.push_back(makeAttachedPlacement("Wheel", whlFile, childIdx, extMountOut, whlAxleF, 0.f));
                grandIdx = static_cast<int>(bot.components.size()) - 1;
            }
        }
    }
    if (childIdx < 0) {
        // Fallback 2-part motor+wheel tower (always available in Stock).
        bot.components.push_back(makeAttachedPlacement("Wheel", whlFile, anchorIdx, ztekAxleM, whlAxleF, 0.f));
        childIdx = static_cast<int>(bot.components.size()) - 1;
    }

    // Separate obstacle battery at (+0.55, 0, +0.45).
    bot.components.push_back(makeChassisPlacement("Battery", batFile, defaultMountId(batMdl), {0.55f, 0.f, 0.45f}, 0.f, 0.f));
    const int obsIdx = static_cast<int>(bot.components.size()) - 1;
    (void)braceFile; (void)extFile;

    const ra2::AssembledBot asm0 = ra2::assembleBot(bot, cat, compDir);
    const std::vector<int> sub = collectComponentSubtree(bot, anchorIdx);
    const size_t expectedSub = (grandIdx >= 0) ? size_t{3} : size_t{2};
    RA2_REQUIRE_EQ(sub.size(), expectedSub);
    RA2_CHECK_EQ(sub[0], anchorIdx);
    RA2_CHECK_EQ(sub[1], childIdx);
    if (grandIdx >= 0) RA2_CHECK_EQ(sub[2], grandIdx);

    // 2. Gizmo frame check.
    const ComponentGizmoFrame fAnchor = computeComponentGizmoFrame(bot, asm0, anchorIdx);
    RA2_REQUIRE(fAnchor.valid);
    RA2_CHECK(fAnchor.canTranslate);
    RA2_CHECK_NEAR(fAnchor.rotAxis.x, 0.f, 1e-4f);
    RA2_CHECK_NEAR(fAnchor.rotAxis.y, 1.f, 1e-4f);
    RA2_CHECK_NEAR(fAnchor.rotAxis.z, 0.f, 1e-4f);
    RA2_CHECK_EQ(fAnchor.subtreeCount, static_cast<int>(expectedSub));

    const ComponentGizmoFrame fChild = computeComponentGizmoFrame(bot, asm0, childIdx);
    RA2_REQUIRE(fChild.valid);
    RA2_CHECK(!fChild.canTranslate);

    auto worldPos = [](const ra2::AssembledBot& a, int idx) -> ra2::Vec3 {
        for (const auto& p : a.parts) {
            if (p.componentIndex == idx) return {p.world.m[3][0], p.world.m[3][1], p.world.m[3][2]};
        }
        return {};
    };
    auto worldMat = [](const ra2::AssembledBot& a, int idx) -> ra2::Mat4 {
        for (const auto& p : a.parts) if (p.componentIndex == idx) return p.world;
        return {};
    };

    const ra2::Vec3 anchor0 = worldPos(asm0, anchorIdx);
    const ra2::Vec3 child0 = worldPos(asm0, childIdx);
    const ra2::Vec3 grand0 = (grandIdx >= 0) ? worldPos(asm0, grandIdx) : ra2::Vec3{};
    const ra2::Vec3 obs0 = worldPos(asm0, obsIdx);

    // 3. Preview delta consistency check: origWorld * delta == previewWorld.
    const ra2::Vec3 dxVec{0.20f, 0.f, -0.15f};
    const float newH = 0.25f;
    const SubtreeTransformPreview pv = computeSubtreeTransformPreview(
        bot, asm0, anchorIdx, {-0.25f + dxVec.x, 0.f, -0.20f + dxVec.z}, newH, 0.f, cat);
    RA2_REQUIRE_MSG(pv.valid, "Expected valid translation preview: " << pv.alert);
    const ra2::Mat4 origM = worldMat(asm0, childIdx);
    const ra2::Mat4 prod = origM * pv.partDeltas[static_cast<size_t>(childIdx)];
    RA2_CHECK_NEAR(prod.m[3][0], child0.x + dxVec.x, 1e-3f);
    RA2_CHECK_NEAR(prod.m[3][1], child0.y + (newH - 0.05f), 1e-3f);
    RA2_CHECK_NEAR(prod.m[3][2], child0.z + dxVec.z, 1e-3f);

    // 4. Commit valid translation -> ALL subtree parts shift exactly, obstacle stays put.
    std::string err;
    RA2_REQUIRE_MSG(tryTransformComponentSubtree(
        bot, asm0, anchorIdx, {-0.25f + dxVec.x, 0.f, -0.20f + dxVec.z}, newH, 0.f, cat,
        ra2::chassis::kAngleLockStepDeg, &err), err);
    const ra2::AssembledBot asm1 = ra2::assembleBot(bot, cat, compDir);
    const ra2::Vec3 anchor1 = worldPos(asm1, anchorIdx);
    const ra2::Vec3 child1 = worldPos(asm1, childIdx);
    const ra2::Vec3 obs1 = worldPos(asm1, obsIdx);
    RA2_CHECK_NEAR(anchor1.x - anchor0.x, dxVec.x, 1e-3f);
    RA2_CHECK_NEAR(anchor1.y - anchor0.y, newH - 0.05f, 1e-3f);
    RA2_CHECK_NEAR(anchor1.z - anchor0.z, dxVec.z, 1e-3f);
    RA2_CHECK_NEAR(child1.x - child0.x, dxVec.x, 1e-3f);
    RA2_CHECK_NEAR(child1.y - child0.y, newH - 0.05f, 1e-3f);
    RA2_CHECK_NEAR(child1.z - child0.z, dxVec.z, 1e-3f);
    if (grandIdx >= 0) {
        const ra2::Vec3 grand1 = worldPos(asm1, grandIdx);
        RA2_CHECK_NEAR(grand1.x - grand0.x, dxVec.x, 1e-3f);
        RA2_CHECK_NEAR(grand1.y - grand0.y, newH - 0.05f, 1e-3f);
        RA2_CHECK_NEAR(grand1.z - grand0.z, dxVec.z, 1e-3f);
    }
    RA2_CHECK_NEAR(obs1.x, obs0.x, 1e-4f);
    RA2_CHECK_NEAR(obs1.z, obs0.z, 1e-4f);

    // 5. Valid +90 deg rotation preserves child distance from anchor pivot.
    const float distBefore = std::hypot(child1.x - bot.components[anchorIdx].pos.x,
                                        child1.z - bot.components[anchorIdx].pos.z);
    err.clear();
    RA2_REQUIRE_MSG(tryTransformComponentSubtree(
        bot, asm1, anchorIdx, bot.components[anchorIdx].pos, bot.components[anchorIdx].height, 90.f, cat,
        ra2::chassis::kAngleLockStepDeg, &err), err);
    const ra2::AssembledBot asm2 = ra2::assembleBot(bot, cat, compDir);
    const ra2::Vec3 child2 = worldPos(asm2, childIdx);
    const float distAfter = std::hypot(child2.x - bot.components[anchorIdx].pos.x,
                                       child2.z - bot.components[anchorIdx].pos.z);
    RA2_CHECK_NEAR(distAfter, distBefore, 1e-3f);

    // 6. Invalid transforms (outside chassis, height > chassisHeight, colliding with obstacle battery) rejected.
    const auto savedPos = bot.components[anchorIdx].pos;
    const float savedH = bot.components[anchorIdx].height;
    const float savedAng = bot.components[anchorIdx].angle;

    err.clear();
    RA2_CHECK(!tryTransformComponentSubtree(bot, asm2, anchorIdx, {2.5f, 0.f, 0.f}, savedH, 90.f, cat, 10.f, &err));
    RA2_CHECK(!err.empty());
    err.clear();
    RA2_CHECK(!tryTransformComponentSubtree(bot, asm2, anchorIdx, savedPos, 1.50f, 90.f, cat, 10.f, &err));
    RA2_CHECK(!err.empty());
    err.clear();
    RA2_CHECK(!tryTransformComponentSubtree(bot, asm2, anchorIdx, {0.55f, 0.f, 0.45f}, 0.f, 90.f, cat, 10.f, &err));
    RA2_CHECK(!err.empty());
    RA2_CHECK_NEAR(bot.components[anchorIdx].pos.x, savedPos.x, 1e-4f);
    RA2_CHECK_NEAR(bot.components[anchorIdx].height, savedH, 1e-4f);
    RA2_CHECK_NEAR(bot.components[anchorIdx].angle, savedAng, 1e-4f);

    // 7. Rotating host-attached child does not move anchor (50 deg respects 10 deg angle lock).
    err.clear();
    RA2_REQUIRE_MSG(tryTransformComponentSubtree(
        bot, asm2, childIdx, {99.f, 0.f, 99.f}, 99.f, 50.f, cat,
        ra2::chassis::kAngleLockStepDeg, &err), err);
    RA2_CHECK_NEAR(bot.components[anchorIdx].pos.x, savedPos.x, 1e-4f);
    RA2_CHECK_NEAR(bot.components[childIdx].angle, 50.f * (3.14159265358979323846f / 180.f), 1e-4f);

    // 8. Save & reload round-trip.
    RA2_REQUIRE(ra2::saveBotComponentsFile(botPath.string(), bot, 0));
    const ra2::Bot reloaded = ra2::loadBotFile(botPath.string());
    RA2_REQUIRE_EQ(reloaded.components.size(), bot.components.size());
    RA2_CHECK_NEAR(reloaded.components[anchorIdx].pos.x, savedPos.x, 1e-4f);
    RA2_CHECK_NEAR(reloaded.components[anchorIdx].height, savedH, 1e-4f);
    RA2_CHECK_NEAR(reloaded.components[anchorIdx].angle, savedAng, 1e-4f);
    ctx.setNote(fmtNote("sub=%zu dist=%.3f h=%.2f", sub.size(), distAfter, savedH));
}

RA2_TEST(workshop, test_robot_practice_arena, StockAssets) {
    namespace fs = std::filesystem;
    RA2_SKIP_IF(!ctx.env.hasStock(), "Stock assets not found");
    const fs::path assetsRoot = ctx.env.stockRoot;

    auto ieq = [](const std::string& a, const std::string& b) {
        if (a.size() != b.size()) return false;
        for (size_t i = 0; i < a.size(); ++i) {
            if (std::tolower(static_cast<unsigned char>(a[i])) !=
                std::tolower(static_cast<unsigned char>(b[i]))) return false;
        }
        return true;
    };
    auto xformPt = [](const ra2::Mat4& m, const ra2::Vec3& v) -> ra2::Vec3 {
        return {
            v.x * m.m[0][0] + v.y * m.m[1][0] + v.z * m.m[2][0] + m.m[3][0],
            v.x * m.m[0][1] + v.y * m.m[1][1] + v.z * m.m[2][1] + m.m[3][1],
            v.x * m.m[0][2] + v.y * m.m[1][2] + v.z * m.m[2][2] + m.m[3][2]
        };
    };
    auto appendStaticObj = [&](const ra2::GmfObject& o, const ra2::Mat4& tm,
                               const std::vector<ra2::Vec3>* spawns,
                               std::vector<float>& verts, std::vector<std::uint32_t>& idx) {
        if (o.mesh.verts.empty() || o.mesh.faces.empty()) return;
        const std::uint32_t base = static_cast<std::uint32_t>(verts.size() / 3);
        std::vector<ra2::Vec3> pv;
        pv.reserve(o.mesh.verts.size());
        ra2::Vec3 lo{1e9f, 1e9f, 1e9f}, hi{-1e9f, -1e9f, -1e9f};
        for (const ra2::Vec3& v : o.mesh.verts) {
            ra2::Vec3 p = xformPt(tm, v);
            p.z = -p.z;
            pv.push_back(p);
            lo = {std::min(lo.x, p.x), std::min(lo.y, p.y), std::min(lo.z, p.z)};
            hi = {std::max(hi.x, p.x), std::max(hi.y, p.y), std::max(hi.z, p.z)};
            verts.push_back(p.x);
            verts.push_back(p.y);
            verts.push_back(p.z);
        }
        const ra2::Vec3 ctr{(lo.x + hi.x) * 0.5f, (lo.y + hi.y) * 0.5f, (lo.z + hi.z) * 0.5f};
        std::vector<std::array<std::uint32_t, 3>> tris;
        tris.reserve(o.mesh.faces.size());
        for (size_t fi = 0; fi < o.mesh.faces.size(); ++fi) {
            const auto& f = o.mesh.faces[fi];
            std::uint32_t i0 = static_cast<std::uint32_t>(f[0]);
            std::uint32_t i1 = static_cast<std::uint32_t>(f[1]);
            std::uint32_t i2 = static_cast<std::uint32_t>(f[2]);
            if (i0 >= pv.size() || i1 >= pv.size() || i2 >= pv.size()) continue;
            const ra2::Vec3 &a = pv[i0], &b = pv[i1], &c = pv[i2];
            const float cx = (b.y - a.y) * (c.z - a.z) - (b.z - a.z) * (c.y - a.y);
            const float cy = (b.z - a.z) * (c.x - a.x) - (b.x - a.x) * (c.z - a.z);
            const float cz = (b.x - a.x) * (c.y - a.y) - (b.y - a.y) * (c.x - a.x);
            if (cx * cx + cy * cy + cz * cz < 1e-12f) continue;
            if (fi < o.mesh.normals.size()) {
                const ra2::Vec3& fn0 = o.mesh.normals[fi][0];
                const ra2::Vec3 fn{
                    fn0.x * tm.m[0][0] + fn0.y * tm.m[1][0] + fn0.z * tm.m[2][0],
                    fn0.x * tm.m[0][1] + fn0.y * tm.m[1][1] + fn0.z * tm.m[2][1],
                    -(fn0.x * tm.m[0][2] + fn0.y * tm.m[1][2] + fn0.z * tm.m[2][2]),
                };
                if (fn.x * fn.x + fn.y * fn.y + fn.z * fn.z > 1e-12f && (cx * fn.x + cy * fn.y + cz * fn.z) < 0.f)
                    std::swap(i1, i2);
            }
            tris.push_back({i0, i1, i2});
        }
        double vol6 = 0.0;
        for (const auto& t : tris) {
            const ra2::Vec3 &pa = pv[t[0]], &pb = pv[t[1]], &pc = pv[t[2]];
            const double ax = pa.x - ctr.x, ay = pa.y - ctr.y, az = pa.z - ctr.z;
            const double bx = pb.x - ctr.x, by = pb.y - ctr.y, bz = pb.z - ctr.z;
            const double cx = pc.x - ctr.x, cy = pc.y - ctr.y, cz = pc.z - ctr.z;
            vol6 += ax * (by * cz - bz * cy) + ay * (bz * cx - bx * cz) + az * (bx * cy - by * cx);
        }
        bool flipInward = spawns && !spawns->empty() && vol6 > 0.0;
        if (flipInward) {
            for (const ra2::Vec3& sp : *spawns) {
                if (sp.x < lo.x || sp.x > hi.x || sp.y < lo.y || sp.y > hi.y || sp.z < lo.z || sp.z > hi.z) {
                    flipInward = false;
                    break;
                }
            }
        }
        for (const auto& t : tris) {
            idx.push_back(base + t[0]);
            idx.push_back(base + (flipInward ? t[2] : t[1]));
            idx.push_back(base + (flipInward ? t[1] : t[2]));
        }
    };

    // 1. Practice arena base GMF.
    const fs::path arenaPath = assetsRoot / "Arenas" / "practice arena" / "practice_arena.gmf";
    RA2_REQUIRE(fs::is_regular_file(arenaPath));
    const ra2::GmfModel arenaMdl = ra2::loadGmfFile(arenaPath.string());
    std::vector<ra2::Vec3> startPts;
    for (const ra2::GmfObject& o : arenaMdl.objects) {
        if (o.type == 21 && ieq(o.attachType, "startpoint")) {
            startPts.push_back({o.tm.m[3][0], o.tm.m[3][1], -o.tm.m[3][2]});
        }
    }
    const int startCount = static_cast<int>(startPts.size());
    RA2_CHECK(startCount >= 1);

    std::vector<float> baseVerts;
    std::vector<std::uint32_t> baseIdx;
    for (const ra2::GmfBodyTm& b : arenaMdl.allBodies) {
        if (b.isInfinitePlane || b.noCollision) continue;
        const ra2::GmfObject* colObj = nullptr;
        for (const ra2::GmfObject& o : arenaMdl.objects) {
            if ((o.type == 2 || o.type == 24) && !o.mesh.faces.empty() &&
                (!b.geoproxy.empty() ? ieq(o.name, b.geoproxy) : ieq(o.name, b.name))) {
                colObj = &o;
                break;
            }
        }
        if (colObj) appendStaticObj(*colObj, b.tm, &startPts, baseVerts, baseIdx);
    }
    if (baseIdx.empty()) {
        for (const ra2::GmfObject& o : arenaMdl.objects) {
            if ((o.type == 2 || o.type == 24) && !o.mesh.faces.empty()) {
                appendStaticObj(o, o.tm, &startPts, baseVerts, baseIdx);
            }
        }
    }
    RA2_REQUIRE(!baseVerts.empty());
    RA2_REQUIRE(!baseIdx.empty());

    // 2. All 5 obstacle sets from Scripts/Practice.py.
    struct ObsExpect {
        const char* relGmf;
        int expectDyn;
        int expectStatic;
        bool expectInactive;
    };
    static constexpr ObsExpect kObs[5] = {
        {"Arenas/crates/crates.gmf",       3, 0, false},
        {"Arenas/cinderblocks/blocks.gmf", 14, 0, true},
        {"Arenas/barrels/barrels.gmf",     3, 0, true},
        {"Arenas/cones/cones.gmf",         3, 0, false},
        {"Arenas/ramps/ramps.gmf",         0, 2, false},
    };

    int totalDynTested = 0;
    for (int oi = 0; oi < 5; ++oi) {
        const ObsExpect& ex = kObs[oi];
        const fs::path obsPath = assetsRoot / ex.relGmf;
        RA2_REQUIRE_MSG(fs::is_regular_file(obsPath), ex.relGmf);
        const ra2::GmfModel obsMdl = ra2::loadGmfFile(obsPath.string());

        ra2::sim::PhysicsWorld world;
        const auto floorId = world.addStaticMesh(baseVerts, baseIdx);
        RA2_REQUIRE(floorId != ra2::sim::kInvalidBody);

        int dynCount = 0;
        int staticCount = 0;
        std::vector<ra2::sim::BodyId> dynIds;
        for (const ra2::GmfBodyTm& b : obsMdl.allBodies) {
            if (b.isInfinitePlane) continue;
            const ra2::GmfObject* colObj = nullptr;
            if (!b.geoproxy.empty()) {
                for (const ra2::GmfObject& o : obsMdl.objects) {
                    if ((o.type == 2 || o.type == 24) && !o.mesh.faces.empty() && ieq(o.name, b.geoproxy)) {
                        colObj = &o;
                        break;
                    }
                }
            }
            if (!colObj) {
                for (const ra2::GmfObject& o : obsMdl.objects) {
                    if ((o.type == 2 || o.type == 24) && !o.mesh.faces.empty() && ieq(o.name, b.name)) {
                        colObj = &o;
                        break;
                    }
                }
            }
            RA2_REQUIRE_MSG(colObj != nullptr, b.name);

            if (b.mass > 0.f || b.inactive) {
                RA2_CHECK_EQ(b.inactive, ex.expectInactive);
                const ra2::sim::V3 origin0{b.tm.m[3][0], b.tm.m[3][1], -b.tm.m[3][2]};
                const auto hulls = ra2::sim::buildDynamicArenaHulls(
                    *colObj, b.tm, origin0, b.friction > 0.f ? b.friction : 0.4f, b.shapeType == 5);
                RA2_REQUIRE_MSG(!hulls.empty(), b.name);

                ra2::sim::PhysicsWorld::ArenaBodyOptions opts;
                opts.friction = b.friction > 0.f ? b.friction : 0.4f;
                opts.restitution = std::clamp(b.elasticity, 0.f, 0.9f);
                opts.noCollision = b.noCollision;
                opts.startInactive = b.inactive;
                opts.allowSleeping = b.inactive;
                const auto bid = world.addDynamicArenaBody(hulls, origin0, b.mass, opts);
                RA2_REQUIRE_MSG(bid != ra2::sim::kInvalidBody, b.name);

                ra2::sim::PhysicsWorld::ArenaSubMaterial sub;
                sub.hasOverride = true;
                sub.materialKind = 0;
                sub.damageScale = 0.f;
                sub.soundTag = oi + 1;
                world.setArenaBodySubMaterial(bid, sub);

                if (ex.expectInactive) {
                    RA2_CHECK(world.isSleeping(bid));
                }
                dynIds.push_back(bid);
                ++dynCount;
            } else {
                std::vector<float> sv;
                std::vector<std::uint32_t> si;
                appendStaticObj(*colObj, b.tm, &startPts, sv, si);
                RA2_REQUIRE_MSG(!si.empty(), b.name);
                const auto sid = world.addStaticMesh(sv, si);
                RA2_REQUIRE_MSG(sid != ra2::sim::kInvalidBody, b.name);
                ++staticCount;
            }
        }
        RA2_CHECK_EQ(dynCount, ex.expectDyn);
        RA2_CHECK_EQ(staticCount, ex.expectStatic);

        for (int f = 0; f < 60; ++f) {
            world.advance(1.f / 60.f);
        }
        for (ra2::sim::BodyId bid : dynIds) {
            const auto p = world.position(bid);
            RA2_CHECK(std::isfinite(p.x) && std::isfinite(p.y) && std::isfinite(p.z));
            RA2_CHECK(p.y > -1.0f);
        }
        totalDynTested += dynCount;
    }
    ctx.setNote(fmtNote("starts=%d dynObs=%d", startCount, totalDynTested));
}

RA2_TEST(workshop, cheatbot2_unlock_and_physics, StockAssets) {
    namespace fs = std::filesystem;
    RA2_SKIP_IF(!ctx.env.hasStock(), "Stock assets not found");
    const fs::path assetsRoot = ctx.env.stockRoot;

    // 1. Verify hidden=2 Cheatbot2 unlock in catalog (hidden=1 SmartZone stays hidden).
    ra2::ComponentCatalog cat;
    RA2_REQUIRE(cat.loadCfz((assetsRoot / "Components.cfz").string()));
    const auto lockedItems = cat.catalogItemsForCategory(3, false);
    const auto unlockedItems = cat.catalogItemsForCategory(3, true);
    auto countBase = [](const std::vector<ra2::ComponentCatalog::CatalogItem>& list, const char* base) {
        int c = 0;
        for (const auto& it : list) if (it.stats && it.stats->base == base) ++c;
        return c;
    };
    RA2_CHECK_EQ(countBase(lockedItems, "Cannon"), 0);
    RA2_CHECK_EQ(countBase(lockedItems, "Flamethrower"), 0);
    RA2_CHECK_EQ(countBase(lockedItems, "Hovercraft"), 0);
    RA2_CHECK_EQ(countBase(lockedItems, "Magnet"), 0);
    RA2_CHECK_EQ(countBase(unlockedItems, "Cannon"), 1);
    RA2_CHECK_EQ(countBase(unlockedItems, "Flamethrower"), 1);
    RA2_CHECK_EQ(countBase(unlockedItems, "Hovercraft"), 1);
    RA2_CHECK_EQ(countBase(unlockedItems, "Magnet"), 1);
    RA2_CHECK_EQ(countBase(cat.catalogItemsForCategory(1, true), "SmartZone"), 0);

    // 2. Verify all 6 Misc_SinisterLaugh tracks & Cheatbot2 component sounds exist.
    std::error_code ec;
    for (int i = 1; i <= 6; ++i) {
        const fs::path lp = assetsRoot / "Sounds" / "announcers" / ("Misc_SinisterLaugh" + std::to_string(i) + ".wav");
        RA2_CHECK_MSG(fs::is_regular_file(lp, ec), lp.string());
    }
    for (const char* wav : {"cannon_fire.wav", "cannon_ball.wav", "flame_thrower.wav", "hovercraft.wav", "magnet.wav"}) {
        const fs::path wp = assetsRoot / "Sounds" / wav;
        RA2_CHECK_MSG(fs::is_regular_file(wp, ec), wp.string());
    }

    // 3. Verify retail-exact wiring action sets.
    RA2_CHECK(ra2::wiring::isWireableComponentType("Cannon"));
    RA2_CHECK(ra2::wiring::isWireableComponentType("Flamethrower"));
    RA2_CHECK(ra2::wiring::isWireableComponentType("Hovercraft"));
    RA2_CHECK(ra2::wiring::isWireableComponentType("Magnet"));
    RA2_CHECK_EQ(ra2::wiring::validActionsFor("Cannon", ra2::wiring::kCtrlButton).size(), size_t{1});
    RA2_CHECK_EQ(ra2::wiring::validActionsFor("Cannon", ra2::wiring::kCtrlButton)[0], std::string("Fire"));
    RA2_CHECK_EQ(ra2::wiring::validActionsFor("Flamethrower", ra2::wiring::kCtrlButton)[0], std::string("Fire burst"));
    RA2_CHECK_EQ(ra2::wiring::validActionsFor("Flamethrower", ra2::wiring::kCtrlAnalog)[0], std::string("Fire burst"));
    RA2_CHECK_EQ(ra2::wiring::validActionsFor("Hovercraft", ra2::wiring::kCtrlAnalog).size(), size_t{4});
    RA2_CHECK_EQ(ra2::wiring::validActionsFor("Magnet", ra2::wiring::kCtrlAnalog)[0], std::string("Attract"));
    RA2_CHECK_EQ(ra2::wiring::validActionsFor("Magnet", ra2::wiring::kCtrlSwitch)[0], std::string("Attract On/Off"));
    RA2_CHECK_EQ(ra2::wiring::validActionsFor("Magnet", ra2::wiring::kCtrlButton)[1], std::string("Repel On"));

    // 4. Hovercraft physics: lifts 60kg body, thrusts forward, drains air, drops when out of air.
    float hoverY = 0.f;
    float hoverZ = 0.f;
    {
        ra2::sim::PhysicsWorld pw;
        pw.addStaticBox({40.f, 0.5f, 40.f}, {0.f, -0.5f, 0.f});
        const auto hb = pw.addDynamicBox({0.6f, 0.2f, 0.6f}, {0.f, 0.25f, 0.f}, 60.f);
        pw.setBotPowerSources(0, 1000.f, 500.f, 2000.f, 500.f, true, true);
        const auto hid = pw.addHovercraft(hb, {0.f, 0.f, 0.f}, {0.f, 0.f, 1.f}, {0.f, 1.f, 0.f}, 14.f, 0, 20.f);
        pw.setHovercraftInput(hid, 1.f, 0.f);
        for (int f = 0; f < 90; ++f) pw.advance(1.f / 60.f);
        const auto p = pw.position(hb);
        hoverY = p.y;
        hoverZ = p.z;
        RA2_CHECK(p.y > 0.35f);
        RA2_CHECK(p.z > 0.50f);
        const auto st = pw.botPowerStatus(0);
        RA2_CHECK(st.airCharge < st.airMaxCharge);
        pw.updateBotPowerCapacity(0, 1000.f, 500.f, 0.f, 0.f, true, false);
        for (int f = 0; f < 60; ++f) pw.advance(1.f / 60.f);
        RA2_CHECK(pw.position(hb).y < hoverY - 0.1f);
    }

    // 5. Magnet physics: attracts (+1) and repels (-1) a nearby dynamic body inside its cone & drains battery.
    {
        ra2::sim::PhysicsWorld pw;
        pw.addStaticBox({40.f, 0.5f, 40.f}, {0.f, -0.5f, 0.f});
        const auto host = pw.addDynamicBox({0.6f, 0.3f, 0.6f}, {0.f, 0.3f, 0.f}, 200.f);
        const auto tgt = pw.addDynamicBox({0.4f, 0.3f, 0.4f}, {0.f, 0.3f, 3.0f}, 30.f);
        pw.setBotPowerSources(0, 5000.f, 2000.f, 0.f, 0.f, true, false);
        const auto mid = pw.addMagnet(host, {0.f, 0.f, 0.2f}, {0.f, 0.f, 1.f}, 0, 600.f);
        const float d0 = pw.position(tgt).z - pw.position(host).z;
        pw.setMagnetInput(mid, 1.f);
        for (int f = 0; f < 30; ++f) pw.advance(1.f / 60.f);
        const float dAttract = pw.position(tgt).z - pw.position(host).z;
        RA2_CHECK(dAttract < d0 - 0.05f);
        RA2_CHECK(pw.botPowerStatus(0).elecCharge < 5000.f);

        pw.setMagnetInput(mid, -1.f);
        for (int f = 0; f < 45; ++f) pw.advance(1.f / 60.f);
        const float dRepel = pw.position(tgt).z - pw.position(host).z;
        RA2_CHECK(dRepel > dAttract + 0.05f);
    }

    // 6. Cannon projectile: clears owner grace and delivers isCannonBallA/B impact event on hit.
    {
        ra2::sim::PhysicsWorld pw;
        pw.addStaticBox({40.f, 0.5f, 40.f}, {0.f, -0.5f, 0.f});
        const auto tgt = pw.addDynamicBox({0.6f, 0.6f, 0.6f}, {0.f, 0.6f, 3.5f}, 60.f);
        const auto ball = pw.addProjectileSphere(0.24f, {0.f, 0.6f, 0.f}, 25.f, {0.f, 0.f, 22.f}, 0, 1, 0.25f);
        RA2_REQUIRE(tgt != ra2::sim::kInvalidBody);
        RA2_REQUIRE(ball != ra2::sim::kInvalidBody);
        bool sawBallHit = false;
        for (int f = 0; f < 40; ++f) {
            pw.advance(1.f / 60.f);
            for (const auto& ev : pw.drainImpacts()) {
                if ((ev.isCannonBallA || ev.isCannonBallB) && !ev.staticA && !ev.staticB) {
                    sawBallHit = true;
                }
            }
        }
        RA2_CHECK(sawBallHit);
    }
    ctx.setNote(fmtNote("hoverY=%.2f hoverZ=%.2f unlocked=%zu", hoverY, hoverZ, unlockedItems.size()));
}

RA2_TEST(workshop, rule_of_7_and_component_freedom, StockAssets) {
    using namespace ra2::placer;
    RA2_SKIP_IF(!ctx.env.hasStock(), "Stock assets not found");
    const std::string compDir = (ctx.env.stockRoot / "Components").string();
    ra2::ComponentCatalog cat;
    RA2_REQUIRE(cat.loadCfz((ctx.env.stockRoot / "Components.cfz").string()));

    // 1. Verify "component freedom" announcer WAV exists on disk.
    const std::filesystem::path freedomWav = ctx.env.stockRoot / "Sounds" / "announcers" / "Intro_PowerIsAtYourFingertips.wav";
    RA2_CHECK_MSG(std::filesystem::exists(freedomWav), "Missing freedom WAV: " << freedomWav.string());

    // 2. Build a large flat square chassis in temp dir so a 7-part chain fits comfortably inside or cleanly outside.
    ScopedTempDir tmp("rule_of_7");
    const auto botPath = tmp / "r7_test.bot";
    RA2_REQUIRE(ra2::writeBlankBotFile(botPath.string(), "RuleOf7Bot"));
    const std::vector<ra2::BotPoint2> sq = {{100, 100}, {900, 100}, {900, 900}, {100, 900}};
    const ra2::BotArmorSpec alum{1, 12.f, 100.f};
    RA2_REQUIRE(ra2::saveBotChassisStructureFile(botPath.string(), sq, sq, 1.20f, alum, 0));

    ra2::Bot bot = ra2::loadBotFile(botPath.string());
    RA2_REQUIRE_EQ(bot.components.size(), size_t{1});

    auto loadMdl = [&](const std::string& cf) -> ra2::GmfModel {
        return ra2::loadGmfFile(compDir + "/" + cat.modelFor(cf));
    };

    // Find a stock (anchor, extender) pair (or self-mounting extender) that forms a collision-free 7-part chain.
    std::string anchorFile, extFile;
    ra2::GmfModel anchorMdl, extMdl;
    int baseMountId = -1;
    int anchorOutMount = -1;
    int extFirstMount = -1;
    int chainParentMount = -1;
    int chainChildMount = -1;
    float anchorHeight = 0.0f;

    const auto extItems = cat.catalogItemsForCategory(2, false);
    std::vector<std::pair<std::string, std::string>> anchorCandidates;
    for (const auto& item : extItems) {
        const std::string rel = cat.modelFor(item.canonicalFile);
        if (rel.empty()) continue;
        anchorCandidates.push_back({item.canonicalFile, item.stats ? item.stats->base : std::string("Extender")});
    }
    // Also explicitly include the stock anchor used in AI\Team1\Bot0.bot.
    const std::string stockAnchor5 = cat.canonicalFileFor("Components\\Styles\\anchor5.txt");
    if (!cat.modelFor(stockAnchor5).empty()) {
        anchorCandidates.insert(anchorCandidates.begin(), {stockAnchor5, "Extender"});
    }
    std::vector<std::pair<std::string, std::string>> linkCandidates;
    const std::string stockExt1 = cat.canonicalFileFor("Components\\extender1.txt");
    if (!cat.modelFor(stockExt1).empty()) {
        linkCandidates.push_back({stockExt1, "Extender"});
    }
    for (const auto& item : extItems) {
        if (!cat.modelFor(item.canonicalFile).empty()) {
            linkCandidates.push_back({item.canonicalFile, item.stats ? item.stats->base : std::string("Extender")});
        }
    }

    for (const auto& [aFile, aType] : anchorCandidates) {
        ra2::GmfModel am = loadMdl(aFile);
        const auto aAps = listAttachPoints(am);
        int bId = -1;
        for (const auto& ap : aAps) {
            if (canAttachToChassis(ap.flags)) { bId = ap.id; break; }
        }
        if (bId < 0) continue;
        for (float ah : {0.95f, 0.55f, 0.0f}) {
            ra2::Bot baseBot = bot;
            auto first = makeChassisPlacement(aType, aFile, bId, {0.f, 0.f, 0.f}, ah, 0.f);
            ra2::AssembledBot ba = ra2::assembleBot(baseBot, cat, compDir);
            if (!validateComponentPlacement(baseBot, ba, first, am, cat, false).valid) continue;
            baseBot.components.push_back(first);
            ra2::AssembledBot ba1 = ra2::assembleBot(baseBot, cat, compDir);

            for (const auto& [lFile, lType] : linkCandidates) {
                ra2::GmfModel lm = loadMdl(lFile);
                const auto lAps = listAttachPoints(lm);
                for (const auto& aOut : aAps) {
                    if (aOut.id == bId) continue;
                    for (const auto& lIn0 : lAps) {
                        if (!attachPointsCompatible(aOut.flags, lIn0.flags)) continue;
                        ra2::Bot probe2 = baseBot;
                        auto c2 = makeAttachedPlacement(lType, lFile, 1, aOut.id, lIn0.id, 0.f);
                        if (!validateComponentPlacement(probe2, ba1, c2, lm, cat, false).valid) continue;
                        probe2.components.push_back(c2);

                        // Try extending links 3..7 using compatible attach points on lFile.
                        for (const auto& lp : lAps) {
                            if (lp.id == lIn0.id) continue;
                            for (const auto& lc : lAps) {
                                if (lc.id == lp.id) continue;
                                if (!attachPointsCompatible(lp.flags, lc.flags)) continue;
                                ra2::Bot probe = probe2;
                                bool chainOk = true;
                                for (int depth = 3; depth <= kMaxChainDepth; ++depth) {
                                    ra2::AssembledBot da = ra2::assembleBot(probe, cat, compDir);
                                    const int parentIdx = static_cast<int>(probe.components.size()) - 1;
                                    auto cand = makeAttachedPlacement(lType, lFile, parentIdx, lp.id, lc.id, 0.f);
                                    if (!validateComponentPlacement(probe, da, cand, lm, cat, false).valid) {
                                        chainOk = false;
                                        break;
                                    }
                                    probe.components.push_back(cand);
                                }
                                if (chainOk) {
                                    anchorFile = aFile;
                                    extFile = lFile;
                                    anchorMdl = std::move(am);
                                    extMdl = std::move(lm);
                                    baseMountId = bId;
                                    anchorOutMount = aOut.id;
                                    extFirstMount = lIn0.id;
                                    chainParentMount = lp.id;
                                    chainChildMount = lc.id;
                                    anchorHeight = ah;
                                    break;
                                }
                            }
                            if (!extFile.empty()) break;
                        }
                        if (!extFile.empty()) break;
                    }
                    if (!extFile.empty()) break;
                }
                if (!extFile.empty()) break;
            }
            if (!extFile.empty()) break;
        }
        if (!extFile.empty()) break;
    }
    RA2_REQUIRE_MSG(!extFile.empty(), "No stock (anchor, extender) pair found capable of a collision-free 7-part chain");

    const ra2::ComponentStats* anchorStats = cat.statsFor(anchorFile);
    const std::string anchorType = (anchorStats && !anchorStats->base.empty()) ? anchorStats->base : std::string("Extender");
    const ra2::ComponentStats* extStats = cat.statsFor(extFile);
    const std::string extType = (extStats && !extStats->base.empty()) ? extStats->base : std::string("Extender");

    // 3. Build chain 1..7 and verify componentChainDepth + Rule of 7 enforcement on #8.
    RA2_CHECK_EQ(componentChainDepth(bot, 0), 0);
    {
        ra2::AssembledBot asm0 = ra2::assembleBot(bot, cat, compDir);
        const auto c1 = makeChassisPlacement(anchorType, anchorFile, baseMountId, {0.f, 0.f, 0.f}, anchorHeight, 0.f);
        const auto v1 = validateComponentPlacement(bot, asm0, c1, anchorMdl, cat, false);
        RA2_CHECK_MSG(v1.valid, "Chain link 1 should be valid: " << v1.alert);
        bot.components.push_back(c1);
        RA2_CHECK_EQ(componentChainDepth(bot, 1), 1);
    }
    {
        ra2::AssembledBot asm1 = ra2::assembleBot(bot, cat, compDir);
        const auto c2 = makeAttachedPlacement(extType, extFile, 1, anchorOutMount, extFirstMount, 0.f);
        const auto v2 = validateComponentPlacement(bot, asm1, c2, extMdl, cat, false);
        RA2_CHECK_MSG(v2.valid, "Chain link 2 should be valid: " << v2.alert);
        bot.components.push_back(c2);
        RA2_CHECK_EQ(componentChainDepth(bot, 2), 2);
    }
    for (int depth = 3; depth <= kMaxChainDepth; ++depth) {
        ra2::AssembledBot asmCur = ra2::assembleBot(bot, cat, compDir);
        const int parentIdx = static_cast<int>(bot.components.size()) - 1;
        const auto ck = makeAttachedPlacement(extType, extFile, parentIdx, chainParentMount, chainChildMount, 0.f);
        const auto vk = validateComponentPlacement(bot, asmCur, ck, extMdl, cat, false);
        RA2_CHECK_MSG(vk.valid, "Chain link " << depth << " should be valid: " << vk.alert);
        bot.components.push_back(ck);
        RA2_CHECK_EQ(componentChainDepth(bot, static_cast<int>(bot.components.size()) - 1), depth);
    }

    // Link #8 must be rejected under normal rules and allowed under componentFreedom.
    {
        ra2::AssembledBot asm7 = ra2::assembleBot(bot, cat, compDir);
        const int parentIdx = static_cast<int>(bot.components.size()) - 1;
        const auto c8 = makeAttachedPlacement(extType, extFile, parentIdx, chainParentMount, chainChildMount, 0.f);
        const auto v8Normal = validateComponentPlacement(bot, asm7, c8, extMdl, cat, false);
        RA2_CHECK(!v8Normal.valid);
        RA2_CHECK_MSG(v8Normal.alert.find('7') != std::string::npos, "Expected Rule of 7 alert, got: " << v8Normal.alert);
        const auto v8Free = validateComponentPlacement(bot, asm7, c8, extMdl, cat, true);
        RA2_CHECK_MSG(v8Free.valid, "Chain link 8 should pass with componentFreedom: " << v8Free.alert);
    }

    // 4. Overlap, out-of-bounds/height, mirror self-overlap, and subtree transform bypass under componentFreedom.
    const std::string batFile = cat.canonicalFileFor("Components\\supervolt battery.txt");
    const std::string cbFile = cat.canonicalFileFor("Components\\controlboard.txt");
    const ra2::GmfModel batMdl = loadMdl(batFile);
    const ra2::GmfModel cbMdl = loadMdl(cbFile);

    ra2::Bot freeBot = ra2::loadBotFile(botPath.string());
    const auto batA = makeChassisPlacement("Battery", batFile, defaultMountId(batMdl), {0.45f, 0.f, -0.45f}, 0.f, 0.f);
    freeBot.components.push_back(batA);
    ra2::AssembledBot freeAsm = ra2::assembleBot(freeBot, cat, compDir);

    // Exact overlap with existing battery.
    RA2_CHECK(!validateComponentPlacement(freeBot, freeAsm, batA, batMdl, cat, false).valid);
    RA2_CHECK(validateComponentPlacement(freeBot, freeAsm, batA, batMdl, cat, true).valid);

    // Completely outside chassis polygon is rejected even with componentFreedom = true (no floating parts in void).
    const auto batOut = makeChassisPlacement("Battery", batFile, defaultMountId(batMdl), {2.5f, 0.f, 2.5f}, 1.8f, 0.f);
    RA2_CHECK(!validateComponentPlacement(freeBot, freeAsm, batOut, batMdl, cat, false).valid);
    const PlacementValidation batOutFree = validateComponentPlacement(freeBot, freeAsm, batOut, batMdl, cat, true);
    RA2_CHECK(!batOutFree.valid);
    RA2_CHECK_MSG(batOutFree.alert.find("chassis") != std::string::npos, "Unexpected alert: " << batOutFree.alert);

    // Mount point on chassis edge overhanging walls / sticking above roof passes under componentFreedom = true.
    const auto batOverhang = makeChassisPlacement("Battery", batFile, defaultMountId(batMdl), {0.45f, 0.f, -0.45f}, 1.8f, 0.f);
    RA2_CHECK(!validateComponentPlacement(freeBot, freeAsm, batOverhang, batMdl, cat, false).valid);
    RA2_CHECK(validateComponentPlacement(freeBot, freeAsm, batOverhang, batMdl, cat, true).valid);

    // Regression: passthru chassis-mounted extenders (e.g. Multi-Extenders) cannot be placed or moved off-chassis
    // even when componentFreedom = false (previously skipped because all OBBs were marked passthru).
    std::string passExtFile;
    ra2::GmfModel passExtMdl;
    for (const auto& item : extItems) {
        if (cat.modelFor(item.canonicalFile).empty()) continue;
        ra2::GmfModel em = loadMdl(item.canonicalFile);
        const int mid = defaultMountId(em);
        const ra2::GmfObject* ap = em.attachPoint(mid);
        if (!ap || !canAttachToChassis(parseAttachFlags(ap->attachKind), false)) continue;
        const auto testCand = makeChassisPlacement("Extender", item.canonicalFile, mid, {0.f, 0.f, 0.f}, 0.f, 0.f);
        const ra2::Mat4 testWorld = computeCandidateWorld(freeBot, freeAsm, testCand, em, cat);
        const auto obbs = extractComponentObbs(em, testWorld, nullptr, item.stats);
        bool allPass = !obbs.empty();
        for (const Obb& o : obbs) {
            if (!o.passthru && !o.isMotorAxle) { allPass = false; break; }
        }
        if (allPass) {
            passExtFile = item.canonicalFile;
            passExtMdl = std::move(em);
            break;
        }
    }
    if (!passExtFile.empty()) {
        const int mid = defaultMountId(passExtMdl);
        const auto extIn = makeChassisPlacement("Extender", passExtFile, mid, {0.f, 0.f, 0.f}, 0.f, 0.f);
        const PlacementValidation vExtIn = validateComponentPlacement(freeBot, freeAsm, extIn, passExtMdl, cat, false);
        RA2_CHECK_MSG(vExtIn.valid, "Expected passthru extender inside chassis to pass: " << vExtIn.alert);

        // Inside max_sphere (~1.87m) but clearly outside chassis footprint ([-0.66, +0.66]).
        const auto extOut = makeChassisPlacement("Extender", passExtFile, mid, {1.2f, 0.f, 0.f}, 0.f, 0.f);
        const PlacementValidation vExtOutNormal = validateComponentPlacement(freeBot, freeAsm, extOut, passExtMdl, cat, false);
        const PlacementValidation vExtOutFree = validateComponentPlacement(freeBot, freeAsm, extOut, passExtMdl, cat, true);
        RA2_CHECK_MSG(!vExtOutNormal.valid, "Passthru extender outside chassis must fail with CF off");
        RA2_CHECK_MSG(!vExtOutFree.valid, "Passthru extender outside chassis must fail with CF on");

        ra2::Bot extBot = ra2::loadBotFile(botPath.string());
        extBot.components.push_back(extIn);
        ra2::AssembledBot extAsm = ra2::assembleBot(extBot, cat, compDir);
        std::string extErr;
        RA2_CHECK_MSG(!tryTransformComponentSubtree(extBot, extAsm, 1, {1.2f, 0.f, 0.f}, 0.f, 0.f, cat, 10.f, &extErr, false),
                      "Moving passthru extender outside chassis must fail with CF off");
    }

    // Mirrored self-overlap at chassis center (mirrorX = true).
    const auto batCenter = makeChassisPlacement("Battery", batFile, defaultMountId(batMdl), {0.f, 0.f, 0.f}, 0.f, 0.f);
    const auto mirNormal = buildAndValidateMirroredPlacement(freeBot, freeAsm, batCenter, batMdl, cat, true, false, 10.f, false);
    const auto mirFree = buildAndValidateMirroredPlacement(freeBot, freeAsm, batCenter, batMdl, cat, true, false, 10.f, true);
    RA2_CHECK(!mirNormal.allValid);
    RA2_CHECK_MSG(mirFree.allValid, "Mirror self-overlap should pass with componentFreedom: " << mirFree.alert);

    // Subtree transform moving battery outside bounds & above chassis height.
    std::string err;
    RA2_CHECK(!tryTransformComponentSubtree(freeBot, freeAsm, 1, {2.5f, 0.f, 2.5f}, 1.8f, 0.f, cat, 10.f, &err, false));
    RA2_CHECK(tryTransformComponentSubtree(freeBot, freeAsm, 1, {2.5f, 0.f, 2.5f}, 1.8f, 0.f, cat, 10.f, &err, true));
    RA2_CHECK_NEAR(freeBot.components[1].height, 1.8f, 1e-4f);
    RA2_CHECK_NEAR(freeBot.components[1].pos.x, 2.5f, 1e-4f);

    // 5. ControlBoard uniqueness is STILL enforced even with componentFreedom = true.
    const auto cbCand = makeChassisPlacement("ControlBoard", cbFile, defaultMountId(cbMdl), {-0.45f, 0.f, -0.45f}, 0.f, 0.f);
    freeBot.components.push_back(cbCand);
    ra2::AssembledBot freeAsmCb = ra2::assembleBot(freeBot, cat, compDir);
    RA2_CHECK(!validateComponentPlacement(freeBot, freeAsmCb, cbCand, cbMdl, cat, true).valid);

    ctx.setNote(fmtNote("ext=%s depth=%d", extFile.c_str(), kMaxChainDepth));
}

RA2_TEST(workshop, auto_wire, StockAssets) {
    using namespace ra2::wiring;
    using namespace ra2::placer;
    RA2_SKIP_IF(!ctx.env.hasStock(), "Stock assets not found");
    const std::string compDir = (ctx.env.stockRoot / "Components").string();
    ra2::ComponentCatalog cat;
    RA2_REQUIRE(cat.loadCfz((ctx.env.stockRoot / "Components.cfz").string()));

    auto loadMdl = [&](const std::string& cf) -> ra2::GmfModel {
        return ra2::loadGmfFile(compDir + "/" + cat.modelFor(cf));
    };

    auto findAxleSlot = [&](const ra2::GmfModel& m, std::uint32_t wantFlag) -> int {
        for (const auto& ap : listAttachPoints(m)) {
            if (ap.flags & wantFlag) return ap.id;
        }
        return -1;
    };

    const std::string cbFile = cat.canonicalFileFor("Components\\controlboard.txt");
    const std::string amFile = cat.canonicalFileFor("Components\\anglemotor1.txt");
    const std::string whlFile = cat.canonicalFileFor("Components\\miniwheel.txt");
    const std::string ztekFile = cat.canonicalFileFor("Components\\ztek1.txt");
    const std::string flipFile = cat.canonicalFileFor("Components\\burst motor.txt");
    const ra2::GmfModel cbMdl = loadMdl(cbFile);
    const ra2::GmfModel amMdl = loadMdl(amFile);
    const ra2::GmfModel whlMdl = loadMdl(whlFile);
    const ra2::GmfModel ztekMdl = loadMdl(ztekFile);
    const ra2::GmfModel flipMdl = loadMdl(flipFile);

    const int amAxleM = findAxleSlot(amMdl, kAttachAxleM);
    const int whlAxleF = findAxleSlot(whlMdl, kAttachAxleF);
    RA2_REQUIRE(amAxleM >= 0 && whlAxleF >= 0);

    // 1. Symmetric 2-wheel drive bot + weapon spinner + BurstMotor.
    ScopedTempDir tmp("auto_wire");
    const auto botPath = tmp / "autowire.bot";
    RA2_REQUIRE(ra2::writeBlankBotFile(botPath.string(), "AutoWireBot"));
    const std::vector<ra2::BotPoint2> sq = {{200, 200}, {800, 200}, {800, 800}, {200, 800}};
    const ra2::BotArmorSpec alum{1, 12.f, 100.f};
    RA2_REQUIRE(ra2::saveBotChassisStructureFile(botPath.string(), sq, sq, 0.55f, alum, 0));

    ra2::Bot bot = ra2::loadBotFile(botPath.string());
    bot.orientation = 0.f;
    bot.components.push_back(makeChassisPlacement("ControlBoard", cbFile, defaultMountId(cbMdl), {0.f, 0.f, 0.f}, 0.f, 0.f));

    // Add left & right drive motors oriented sideways (90 / 270 deg) so axles point along +/-X, and attach wheels onto their moving axles.
    const int rightMotor = static_cast<int>(bot.components.size());
    bot.components.push_back(makeChassisPlacement("SpinMotor", amFile, defaultMountId(amMdl), {0.45f, 0.f, 0.f}, 0.f, 270.f));
    bot.components.push_back(makeAttachedPlacement("Wheel", whlFile, rightMotor, amAxleM, whlAxleF, 0.f));

    const int leftMotor = static_cast<int>(bot.components.size());
    bot.components.push_back(makeChassisPlacement("SpinMotor", amFile, defaultMountId(amMdl), {-0.45f, 0.f, 0.f}, 0.f, 90.f));
    bot.components.push_back(makeAttachedPlacement("Wheel", whlFile, leftMotor, amAxleM, whlAxleF, 0.f));

    // Add weapon spinner (no wheel) and BurstMotor.
    const int wepSpin = static_cast<int>(bot.components.size());
    bot.components.push_back(makeChassisPlacement("SpinMotor", ztekFile, defaultMountId(ztekMdl), {0.f, 0.f, 0.35f}, 0.1f, 0.f));
    const int burstIdx = static_cast<int>(bot.components.size());
    bot.components.push_back(makeChassisPlacement("BurstMotor", flipFile, defaultMountId(flipMdl), {0.f, 0.f, -0.35f}, 0.1f, 0.f));

    // Pre-populate stale custom control to verify full replacement.
    addControl(bot, 2, 2, kCtrlButton, "OldCtrl", {44});
    RA2_REQUIRE_EQ(bot.controls.size(), size_t{1});

    ra2::AssembledBot asm0 = ra2::assembleBot(bot, cat, compDir);
    const AutoWireResult r0 = autoWireBot(bot, asm0, cat);
    RA2_CHECK_EQ(r0.driveComponents, 2);
    RA2_CHECK_EQ(r0.weaponComponents, 2);
    RA2_REQUIRE_EQ(bot.controls.size(), size_t{4});

    // Stock RA2 control names, types, cells, and DIK keys.
    RA2_CHECK_EQ(bot.controls[0].name, std::string("Forward"));
    RA2_CHECK_EQ(bot.controls[0].kind[0], 0);
    RA2_CHECK_EQ(bot.controls[0].kind[1], 0);
    RA2_CHECK_EQ(bot.controls[0].kind[2], kCtrlAnalog);
    RA2_REQUIRE_EQ(bot.controls[0].keys.size(), size_t{2});
    RA2_CHECK_EQ(bot.controls[0].keys[0], 17);  // W
    RA2_CHECK_EQ(bot.controls[0].keys[1], 31);  // S

    RA2_CHECK_EQ(bot.controls[1].name, std::string("LeftRight"));
    RA2_CHECK_EQ(bot.controls[1].kind[0], 1);
    RA2_CHECK_EQ(bot.controls[1].kind[1], 0);
    RA2_CHECK_EQ(bot.controls[1].kind[2], kCtrlAnalog);
    RA2_REQUIRE_EQ(bot.controls[1].keys.size(), size_t{2});
    RA2_CHECK_EQ(bot.controls[1].keys[0], 30);  // A
    RA2_CHECK_EQ(bot.controls[1].keys[1], 32);  // D

    RA2_CHECK_EQ(bot.controls[2].name, std::string("Spin"));
    RA2_CHECK_EQ(bot.controls[2].kind[2], kCtrlSwitch);
    RA2_REQUIRE_EQ(bot.controls[2].keys.size(), size_t{1});
    RA2_CHECK_EQ(bot.controls[2].keys[0], 57);  // Space
    RA2_CHECK_EQ(getLinkAction(bot, wepSpin, 2, 0, 0), std::string("On/Off Clockwise"));

    RA2_CHECK_EQ(bot.controls[3].name, std::string("Fire"));
    RA2_CHECK_EQ(bot.controls[3].kind[2], kCtrlButton);
    RA2_REQUIRE_EQ(bot.controls[3].keys.size(), size_t{1});
    RA2_CHECK(bot.controls[3].keys[0] != 57 && bot.controls[3].keys[0] != 0);
    RA2_CHECK_EQ(getLinkAction(bot, burstIdx, 0, 1, 0), std::string("Fire"));

    // Drive polarity check: left & right motors must get opposite Forward actions, and matching LeftRight actions.
    const std::string rightFwd0 = getLinkAction(bot, rightMotor, 0, 0, 0);
    const std::string leftFwd0  = getLinkAction(bot, leftMotor, 0, 0, 0);
    const std::string rightTurn0 = getLinkAction(bot, rightMotor, 1, 0, 0);
    const std::string leftTurn0  = getLinkAction(bot, leftMotor, 1, 0, 0);
    RA2_REQUIRE(!rightFwd0.empty() && !leftFwd0.empty());
    RA2_CHECK(rightFwd0 != leftFwd0);
    RA2_CHECK_EQ(rightTurn0, leftTurn0);
    // Physically right motor's Forward action == its LeftRight (turn left) action, while left motor's Forward != LeftRight.
    RA2_CHECK_EQ(rightFwd0, rightTurn0);
    RA2_CHECK(leftFwd0 != leftTurn0);

    // 2. Orientation = PI (bot built facing backwards): Forward polarity must flip, LeftRight stays turning left!
    bot.orientation = 3.14159265f;
    const AutoWireResult rPi = autoWireBot(bot, asm0, cat);
    RA2_CHECK_EQ(rPi.controlsCreated, 4);
    const std::string rightFwdPi = getLinkAction(bot, rightMotor, 0, 0, 0);
    const std::string leftFwdPi  = getLinkAction(bot, leftMotor, 0, 0, 0);
    const std::string rightTurnPi = getLinkAction(bot, rightMotor, 1, 0, 0);
    const std::string leftTurnPi  = getLinkAction(bot, leftMotor, 1, 0, 0);
    RA2_CHECK(rightFwdPi != rightFwd0);
    RA2_CHECK(leftFwdPi != leftFwd0);
    RA2_CHECK_EQ(rightTurnPi, leftTurnPi);
    // Now leftMotor (after 180 deg heading flip) is on the physical right side!
    RA2_CHECK_EQ(leftFwdPi, leftTurnPi);
    RA2_CHECK(rightFwdPi != rightTurnPi);

    // 3. Round-trip save & reload preserves all Auto-Wire controls and links.
    RA2_REQUIRE(ra2::saveBotComponentsFile(botPath.string(), bot, 0));
    RA2_REQUIRE(ra2::saveBotWiringFile(botPath.string(), bot));
    const ra2::Bot loaded = ra2::loadBotFile(botPath.string());
    RA2_CHECK_EQ(loaded.controls.size(), bot.controls.size());
    RA2_CHECK_EQ(loaded.links.size(), bot.links.size());

    // 4. Multi-type bot (Steering + BurstPiston + Cheatbot2 parts) wires with zero key collisions.
    ra2::Bot combo = ra2::loadBotFile(botPath.string());
    combo.orientation = 0.f;
    combo.components.resize(2);  // Chassis + ControlBoard
    auto pushTyped = [&](const char* type, const char* file) -> int {
        const std::string cf = cat.canonicalFileFor(file);
        const int idx = static_cast<int>(combo.components.size());
        ra2::BotComponent c;
        c.parent = 0; c.parentMount = 0; c.mount = 1;
        c.type = type; c.file = cf;
        combo.components.push_back(std::move(c));
        return idx;
    };
    const int stIdx = pushTyped("Steering", "Components\\carsteering1.txt");
    const int bpIdx = pushTyped("BurstPiston", "Components\\piston1.txt");
    const int cnIdx = pushTyped("Cannon", "Components\\cannon.txt");
    const int flIdx = pushTyped("Flamethrower", "Components\\flamethrower.txt");
    const int hvIdx = pushTyped("Hovercraft", "Components\\hovercraft.txt");
    const int mgIdx = pushTyped("Magnet", "Components\\magnet.txt");
    const ra2::AssembledBot comboAsm = ra2::assembleBot(combo, cat, compDir);
    const AutoWireResult rc = autoWireBot(combo, comboAsm, cat);
    RA2_CHECK_EQ(rc.driveComponents, 2);
    RA2_CHECK_EQ(rc.weaponComponents, 4);
    RA2_CHECK(combo.controls.size() <= 9);
    std::set<int> seenKeys;
    for (const auto& ctrl : combo.controls) {
        for (int k : ctrl.keys) {
            RA2_CHECK_MSG(k > 0 && seenKeys.insert(k).second, "Duplicate or zero DIK key: " << k);
        }
    }
    RA2_CHECK_EQ(getLinkAction(combo, stIdx, 0, 0, 0), std::string("Forward"));
    RA2_CHECK_EQ(getLinkAction(combo, hvIdx, 1, 0, 0), std::string("Left"));
    RA2_CHECK_EQ(getLinkAction(combo, bpIdx, 2, 0, 0), std::string("Fire"));
    RA2_CHECK_EQ(getLinkAction(combo, cnIdx, 0, 1, 0), std::string("Fire"));
    RA2_CHECK_EQ(getLinkAction(combo, flIdx, 1, 1, 0), std::string("Fire burst"));
    RA2_CHECK_EQ(getLinkAction(combo, mgIdx, 2, 1, 0), std::string("Attract"));
    RA2_CHECK_EQ(getLinkAction(combo, mgIdx, 2, 1, 1), std::string("Repel"));
    ctx.setNote(fmtNote("ctrls=%zu comboCtrls=%zu", bot.controls.size(), combo.controls.size()));
}

RA2_TEST(workshop, auto_wire_jolt_drive_polarity, StockAssets) {
    using namespace ra2::wiring;
    using namespace ra2::placer;
    namespace fs = std::filesystem;
    RA2_SKIP_IF(!ctx.env.hasStock(), "Stock assets not found");
    const std::string compDir = (ctx.env.stockRoot / "Components").string();
    ra2::ComponentCatalog cat;
    RA2_REQUIRE(cat.loadCfz((ctx.env.stockRoot / "Components.cfz").string()));

    auto verifyDriveBot = [&](const ra2::ComponentCatalog& useCat, const std::string& useCompDir,
                              const std::string& motorSpec, const std::string& wheelSpec, const char* tag,
                              bool& outRan) {
        outRan = false;
        const std::string cbFile = useCat.canonicalFileFor("Components\\controlboard.txt");
        const std::string mFile = useCat.canonicalFileFor(motorSpec);
        const std::string wFile = useCat.canonicalFileFor(wheelSpec);
        if (cbFile.empty() || mFile.empty() || wFile.empty()) return;
        const std::string mRel = useCat.modelFor(mFile);
        const std::string wRel = useCat.modelFor(wFile);
        if (mRel.empty() || wRel.empty()) return;
        const ra2::GmfModel cbMdl = ra2::loadGmfFile(useCompDir + "/" + useCat.modelFor(cbFile));
        const ra2::GmfModel mMdl = ra2::loadGmfFile(useCompDir + "/" + mRel);
        const ra2::GmfModel wMdl = ra2::loadGmfFile(useCompDir + "/" + wRel);
        int amAxleM = -1, whlAxleF = -1;
        for (const auto& ap : listAttachPoints(mMdl)) if (ap.flags & kAttachAxleM) { amAxleM = ap.id; break; }
        for (const auto& ap : listAttachPoints(wMdl)) if (ap.flags & kAttachAxleF) { whlAxleF = ap.id; break; }
        if (amAxleM < 0 || whlAxleF < 0 || mMdl.hinges.empty()) return;

        ScopedTempDir tmp(tag);
        const auto botPath = tmp / "drive.bot";
        RA2_REQUIRE(ra2::writeBlankBotFile(botPath.string(), tag));
        const std::vector<ra2::BotPoint2> sq = {{200, 200}, {800, 200}, {800, 800}, {200, 800}};
        const ra2::BotArmorSpec alum{1, 12.f, 100.f};
        RA2_REQUIRE(ra2::saveBotChassisStructureFile(botPath.string(), sq, sq, 0.55f, alum, 0));

        const float angles[4] = {0.f, 1.5707963f, 3.14159265f, 4.712389f};
        for (int ai = 0; ai < 4; ++ai) {
            const float ori = angles[ai];
            const bool zMounted = (ai == 1 || ai == 3);
            ra2::Bot b = ra2::loadBotFile(botPath.string());
            b.orientation = ori;
            b.components.push_back(makeChassisPlacement("ControlBoard", cbFile, defaultMountId(cbMdl), {0.f, 0.f, 0.f}, 0.f, 0.f));
            const int rMot = static_cast<int>(b.components.size());
            b.components.push_back(makeChassisPlacement(
                "SpinMotor", mFile, defaultMountId(mMdl),
                zMounted ? ra2::Vec3{0.f, 0.f, 0.5f} : ra2::Vec3{0.5f, 0.f, 0.f},
                0.f, zMounted ? 0.f : 270.f));
            const int rWhl = static_cast<int>(b.components.size());
            b.components.push_back(makeAttachedPlacement("Wheel", wFile, rMot, amAxleM, whlAxleF, 0.f));
            const int lMot = static_cast<int>(b.components.size());
            b.components.push_back(makeChassisPlacement(
                "SpinMotor", mFile, defaultMountId(mMdl),
                zMounted ? ra2::Vec3{0.f, 0.f, -0.5f} : ra2::Vec3{-0.5f, 0.f, 0.f},
                0.f, zMounted ? 180.f : 90.f));
            const int lWhl = static_cast<int>(b.components.size());
            b.components.push_back(makeAttachedPlacement("Wheel", wFile, lMot, amAxleM, whlAxleF, 0.f));

            const ra2::AssembledBot assembled = ra2::assembleBot(b, useCat, useCompDir);
            autoWireBot(b, assembled, useCat);
            // Compute exact scene_loader.cpp Axle_M + wheelAxisSign axes in Jolt space for Forward & LeftRight.
            const ra2::Mat4 noseTm = ra2::rotationAxisAngle({0.f, 1.f, 0.f}, -ori);
            auto evalMotorThrust = [&](int motIdx, int whlIdx, int ctrlCol, ra2::Vec3& outP, ra2::Vec3& outF) {
                const ra2::PlacedPart* pp = nullptr;
                const ra2::PlacedPart* wp = nullptr;
                for (const auto& p : assembled.parts) {
                    if (p.componentIndex == motIdx) pp = &p;
                    if (p.componentIndex == whlIdx) wp = &p;
                }
                RA2_REQUIRE(pp && pp->model && wp && wp->model);
                const ra2::GmfHinge& hg = pp->model->hinges[0];
                const auto* st = useCat.statsFor(b.components[motIdx].file);
                const std::string master = (st && !st->masterBody.empty()) ? st->masterBody : useCat.masterFor(b.components[motIdx].file);
                const bool onB2 = ra2::isHingedComponentMountedOnB2(*pp->model, master, hg);
                ra2::Vec3 localAx = pp->model->canonicalMotorAxis(hg, onB2, pp->world);
                for (const auto& o : pp->model->objects) {
                    if (o.type != 21 || o.attachKind.empty()) continue;
                    std::string lk = o.attachKind;
                    for (char& ch : lk) ch = static_cast<char>(std::tolower(static_cast<unsigned char>(ch)));
                    if (lk.find("axle_m") != std::string::npos) {
                        ra2::Vec3 axM = hg.axis;
                        const float dot = hg.axis.x * o.tm.m[2][0] + hg.axis.y * o.tm.m[2][1] + hg.axis.z * o.tm.m[2][2];
                        if (dot < -1e-4f) axM = {-hg.axis.x, -hg.axis.y, -hg.axis.z};
                        if (onB2) axM = {-axM.x, -axM.y, -axM.z};
                        if (localAx.x * axM.x + localAx.y * axM.y + localAx.z * axM.z < 0.f) localAx = {-localAx.x, -localAx.y, -localAx.z};
                        break;
                    }
                }
                float wSign = 1.f;
                if (const auto* wMount = wp->model->attachPoint(b.components[whlIdx].mount)) {
                    if (wMount->tm.m[2][2] < -0.5f) wSign = -1.f;
                }
                auto xform = [](const ra2::Mat4& m, ra2::Vec3 v) {
                    return ra2::Vec3{
                        v.x * m.m[0][0] + v.y * m.m[1][0] + v.z * m.m[2][0],
                        v.x * m.m[0][1] + v.y * m.m[1][1] + v.z * m.m[2][1],
                        v.x * m.m[0][2] + v.y * m.m[1][2] + v.z * m.m[2][2]};
                };
                auto xformPt = [](const ra2::Mat4& m, ra2::Vec3 v) {
                    return ra2::Vec3{
                        v.x * m.m[0][0] + v.y * m.m[1][0] + v.z * m.m[2][0] + m.m[3][0],
                        v.x * m.m[0][1] + v.y * m.m[1][1] + v.z * m.m[2][1] + m.m[3][1],
                        v.x * m.m[0][2] + v.y * m.m[1][2] + v.z * m.m[2][2] + m.m[3][2]};
                };
                const ra2::Vec3 pr = xformPt(noseTm, xformPt(pp->world, hg.point));
                const ra2::Vec3 dr = xform(noseTm, xform(pp->world, localAx));
                const ra2::Vec3 pJ{pr.x, pr.y, -pr.z};
                const ra2::Vec3 aJ{dr.x * wSign, dr.y * wSign, -dr.z * wSign};
                // motorSign = -1, dir = aJ x (0,1,0) = (-aJ.z, 0, aJ.x) -> thrustCw = (aJ.z, 0, -aJ.x)
                const std::string act = getLinkAction(b, motIdx, ctrlCol, 0, 0);
                const float cmd = (act == "Spin Clockwise") ? 1.f : (act == "Spin Counter-clockwise" ? -1.f : 0.f);
                outP = pJ;
                outF = {cmd * aJ.z, 0.f, -cmd * aJ.x};
            };
            ra2::Vec3 pR{}, fRFwd{}, pL{}, fLFwd{}, pRt{}, fRTurn{}, pLt{}, fLTurn{};
            evalMotorThrust(rMot, rWhl, 0, pR, fRFwd);
            evalMotorThrust(lMot, lWhl, 0, pL, fLFwd);
            const float netFwdZ = fRFwd.z + fLFwd.z;  // Jolt forward is -Z!
            RA2_CHECK_MSG(netFwdZ < -0.5f, tag << " ori=" << ori << " netFwdZ=" << netFwdZ);
            evalMotorThrust(rMot, rWhl, 1, pRt, fRTurn);
            evalMotorThrust(lMot, lWhl, 1, pLt, fLTurn);
            const float cx = 0.5f * (pRt.x + pLt.x), cz = 0.5f * (pRt.z + pLt.z);
            const float yawCw = (pRt.z - cz) * fRTurn.x - (pRt.x - cx) * fRTurn.z +
                                (pLt.z - cz) * fLTurn.x - (pLt.x - cx) * fLTurn.z;
            RA2_CHECK_MSG(yawCw > 0.1f, tag << " ori=" << ori << " yawCw=" << yawCw);
        }
        outRan = true;
    };

    bool ranStock = false;
    verifyDriveBot(cat, compDir, "Components\\anglemotor1.txt", "Components\\miniwheel.txt", "aw_stock_ori", ranStock);
    RA2_REQUIRE(ranStock);
    int packsChecked = 1;
    if (ctx.env.hasDsl()) {
        ra2::ComponentCatalog dslCat;
        if (dslCat.loadCfz((ctx.env.dslRoot / "Components.cfz").string())) {
            const std::string dslComp = (ctx.env.dslRoot / "Components").string();
            bool r1 = false, r2 = false, r3 = false;
            verifyDriveBot(dslCat, dslComp, "Components\\redbird1.txt", "Components\\miniwheel.txt", "aw_dsl_redbird", r1);
            verifyDriveBot(dslCat, dslComp, "Components\\Styles\\TWM3Rdrive.txt", "Components\\miniwheel.txt", "aw_dsl_twm", r2);
            verifyDriveBot(dslCat, dslComp, "Components\\Styles\\npc-t64fast.txt", "Components\\miniwheel.txt", "aw_dsl_npc", r3);
            packsChecked += (r1 ? 1 : 0) + (r2 ? 1 : 0) + (r3 ? 1 : 0);
        }
    }
    ctx.setNote(fmtNote("packsChecked=%d", packsChecked));
}

RA2_TEST(workshop, mass_cap_800kg_and_drop_shadow, StockAssets) {
    using namespace ra2::placer;
    RA2_SKIP_IF(!ctx.env.hasStock(), "Stock assets not found");
    const std::string compDir = (ctx.env.stockRoot / "Components").string();
    ra2::ComponentCatalog cat;
    RA2_REQUIRE(cat.loadCfz((ctx.env.stockRoot / "Components.cfz").string()));

    // 1. Build a square Steel chassis in temp dir with known surface area.
    ScopedTempDir tmp("mass_cap");
    const auto botPath = tmp / "heavy.bot";
    RA2_REQUIRE(ra2::writeBlankBotFile(botPath.string(), "HeavyBot"));
    const std::vector<ra2::BotPoint2> sq = {{100, 100}, {900, 100}, {900, 900}, {100, 900}};
    const ra2::BotArmorSpec steel{2, 20.f, 175.f};
    RA2_REQUIRE(ra2::saveBotChassisStructureFile(botPath.string(), sq, sq, 1.0f, steel, 0));

    ra2::Bot bot = ra2::loadBotFile(botPath.string());
    RA2_REQUIRE_EQ(bot.components.size(), size_t{1});

    // Pick the heaviest stock chassis-mountable component so we can approach 800 kg cleanly.
    std::string heavyFile;
    std::string heavyType = "Component";
    ra2::GmfModel heavyMdl;
    int heavyMount = 1;
    float heavyMass = 0.f;
    for (int catId = 1; catId <= 6; ++catId) {
        for (const auto& item : cat.catalogItemsForCategory(catId, false)) {
            const std::string rel = cat.modelFor(item.canonicalFile);
            if (rel.empty()) continue;
            ra2::GmfModel m = ra2::loadGmfFile(compDir + "/" + rel);
            int baseId = -1;
            for (const auto& ap : listAttachPoints(m)) {
                if (canAttachToChassis(ap.flags)) { baseId = ap.id; break; }
            }
            if (baseId < 0) continue;
            const float mm = computeGmfComponentMassKg(m, item.stats);
            if (mm > heavyMass && item.stats && item.stats->base != "ControlBoard") {
                heavyMass = mm;
                heavyFile = item.canonicalFile;
                heavyType = item.stats->base.empty() ? std::string("Component") : item.stats->base;
                heavyMdl = std::move(m);
                heavyMount = baseId;
            }
        }
    }
    RA2_REQUIRE_MSG(heavyMass > 10.f, "Expected heavy stock component > 10 kg");

    // 2. Artificially set chassis surface area so base mass sits just under 800 kg (800 - 1.5 * heavyMass).
    const float targetBaseMass = kMaxRobotMassKg - 1.5f * heavyMass;
    bot.components[0].armorWeight = 20.f;
    bot.components[0].surfaceArea = targetBaseMass / 20.f;
    ra2::AssembledBot asm0 = ra2::assembleBot(bot, cat, compDir);
    RA2_CHECK_NEAR(computeBotTotalMassKg(bot, asm0, cat), targetBaseMass, 0.1f);

    // First copy fits under 800 kg (valid under normal rules).
    const auto c1 = makeChassisPlacement(heavyType, heavyFile, heavyMount, {0.4f, 0.f, 0.f}, 0.f, 0.f);
    RA2_CHECK_MSG(computeBotTotalMassKg(bot, asm0, cat) + heavyMass < kMaxRobotMassKg, "Expected 1 copy to fit under 800kg");

    // Mirror X (2 copies) exceeds 800 kg -> rejected with exact alert unless componentFreedom = true.
    const auto mirNormal = buildAndValidateMirroredPlacement(bot, asm0, c1, heavyMdl, cat, true, false, 10.f, false);
    RA2_CHECK(!mirNormal.allValid);
    RA2_CHECK_EQ(mirNormal.alert, std::string(kOverweightAlertMsg));
    const auto mirFree = buildAndValidateMirroredPlacement(bot, asm0, c1, heavyMdl, cat, true, false, 10.f, true);
    RA2_CHECK_MSG(mirFree.allValid, "Expected mirrored overweight placement to pass under componentFreedom: " << mirFree.alert);

    // Add 1 copy (now total is 800 - 0.5 * heavyMass). A second copy pushes over 800 kg!
    bot.components.push_back(c1);
    ra2::AssembledBot asm1 = ra2::assembleBot(bot, cat, compDir);
    const auto c2 = makeChassisPlacement(heavyType, heavyFile, heavyMount, {-0.4f, 0.f, 0.f}, 0.f, 0.f);
    const auto v2Normal = validateComponentPlacement(bot, asm1, c2, heavyMdl, cat, false);
    RA2_CHECK(!v2Normal.valid);
    RA2_CHECK_EQ(v2Normal.alert, std::string(kOverweightAlertMsg));
    const auto v2Free = validateComponentPlacement(bot, asm1, c2, heavyMdl, cat, true);
    RA2_CHECK_MSG(v2Free.valid, "Expected overweight placement to pass under componentFreedom: " << v2Free.alert);

    // 3. Drop shadow gating: only baseplate-mounted components inside chassis & above floor.
    const auto insideBase = makeChassisPlacement(heavyType, heavyFile, heavyMount, {0.f, 0.f, 0.f}, 0.05f, 0.f);
    const auto outsideBase = makeChassisPlacement(heavyType, heavyFile, heavyMount, {2.5f, 0.f, 2.5f}, 0.05f, 0.f);
    const auto belowFloorBase = makeChassisPlacement(heavyType, heavyFile, heavyMount, {0.f, 0.f, 0.f}, -0.25f, 0.f);
    const auto externalAttached = makeAttachedPlacement(heavyType, heavyFile, 1, 1, heavyMount, 0.f);
    RA2_CHECK(shouldDrawPlacementDropShadow(bot, insideBase, 0.0f));
    RA2_CHECK(shouldDrawPlacementDropShadow(bot, insideBase, 0.2f));
    RA2_CHECK(!shouldDrawPlacementDropShadow(bot, insideBase, -0.15f));
    RA2_CHECK(!shouldDrawPlacementDropShadow(bot, outsideBase, 0.0f));
    RA2_CHECK(!shouldDrawPlacementDropShadow(bot, belowFloorBase, -0.25f));
    RA2_CHECK(!shouldDrawPlacementDropShadow(bot, externalAttached, 0.3f));
    RA2_CHECK(!shouldDrawPlacementDropShadow(bot, externalAttached, -0.4f));

    ctx.setNote(fmtNote("heavy=%s mass=%.1fkg", heavyFile.c_str(), heavyMass));
}

RA2_TEST(workshop, armor_definitions_loader, Unit) {
    namespace fs = std::filesystem;
    using namespace ra2::chassis;

    // 1. Built-in Stock v1.4 defaults.
    const auto defs = defaultArmorDefinitions();
    RA2_REQUIRE_EQ(defs.size(), size_t{4});
    RA2_CHECK_EQ(defs[0].id, 0);
    RA2_CHECK_NEAR(defs[0].weight, 8.f, 1e-3f);
    RA2_CHECK_NEAR(defs[0].strength, 80.f, 1e-3f);
    RA2_CHECK_EQ(defs[1].id, 1);
    RA2_CHECK_NEAR(defs[1].strength, 100.f, 1e-3f);
    RA2_CHECK_EQ(defs[2].id, 3);
    RA2_CHECK_NEAR(defs[2].strength, 150.f, 1e-3f);
    RA2_CHECK_EQ(defs[3].id, 2);
    RA2_CHECK_NEAR(defs[3].strength, 175.f, 1e-3f);

    // 2. Unit parse test: UTF-8 BOM, CRLF, blank lines, backslash normalization, 5-field tuples.
    const std::string sample =
        "\xEF\xBB\xBF"
        "Plastic 10\r\n"
        "\r\n"
        "Strong plastic.\r\n"
        "botlab\\armor_plastic10.tga\r\n"
        "0 25 0 0 2292\r\n"
        "\r\n"
        "Steel 10\r\n"
        "Nearly invincible.\r\n"
        "botlab\\armor_steel10.tga\r\n"
        "2 60 0 0 7600\r\n";
    const auto parsed = parseArmorDefinitions(sample);
    RA2_REQUIRE_EQ(parsed.size(), size_t{2});
    RA2_CHECK_EQ(parsed[0].name, std::string("Plastic 10"));
    RA2_CHECK_EQ(parsed[0].iconRel, std::string("botlab/armor_plastic10.tga"));
    RA2_CHECK_EQ(parsed[0].id, 0);
    RA2_CHECK_NEAR(parsed[0].weight, 25.f, 1e-3f);
    RA2_CHECK_NEAR(parsed[0].strength, 2292.f, 1e-3f);
    RA2_CHECK_EQ(parsed[1].name, std::string("Steel 10"));
    RA2_CHECK_EQ(parsed[1].id, 2);
    RA2_CHECK_NEAR(parsed[1].weight, 60.f, 1e-3f);
    RA2_CHECK_NEAR(parsed[1].strength, 7600.f, 1e-3f);

    // 3. Live pack checks across whichever packs exist under repoRoot.
    int packsChecked = 0;
    auto findByName = [](const std::vector<ArmorDefinition>& list, const std::string& name) -> const ArmorDefinition* {
        for (const auto& a : list) {
            if (a.name == name) return &a;
        }
        return nullptr;
    };

    const fs::path stockDir = ctx.env.repoRoot / "Robot Arena 2 v1.4 2022 - Stock";
    if (fs::is_directory(stockDir)) {
        const auto stock = loadArmorDefinitions(stockDir.string());
        RA2_REQUIRE_EQ(stock.size(), size_t{4});
        const auto* pl = findByName(stock, "Plastic");
        const auto* al = findByName(stock, "Aluminum");
        const auto* ti = findByName(stock, "Titanium");
        const auto* st = findByName(stock, "Steel");
        RA2_REQUIRE(pl && al && ti && st);
        RA2_CHECK_NEAR(pl->strength, 80.f, 1e-3f);
        RA2_CHECK_NEAR(al->strength, 100.f, 1e-3f);
        RA2_CHECK_NEAR(ti->strength, 150.f, 1e-3f);
        RA2_CHECK_NEAR(st->strength, 175.f, 1e-3f);
        ++packsChecked;
    }

    const fs::path starcoreDir = ctx.env.repoRoot / "Robot Arena 2 v1.4 - Starcore";
    if (fs::is_directory(starcoreDir)) {
        const auto sc = loadArmorDefinitions(starcoreDir.string());
        RA2_REQUIRE_EQ(sc.size(), size_t{5});
        const auto* al2 = findByName(sc, "Aluminum 2");
        RA2_REQUIRE(al2 != nullptr);
        RA2_CHECK_EQ(al2->id, 1);
        RA2_CHECK_NEAR(al2->weight, 12.f, 1e-3f);
        RA2_CHECK_NEAR(al2->strength, 200.f, 1e-3f);
        ++packsChecked;
    }

    const fs::path dsl21Dir = ctx.env.repoRoot / "DSL 2.1";
    if (fs::is_directory(dsl21Dir)) {
        const auto d21 = loadArmorDefinitions(dsl21Dir.string());
        RA2_REQUIRE_EQ(d21.size(), size_t{16});
        const auto* p10 = findByName(d21, "Plastic 10");
        const auto* s1 = findByName(d21, "Steel 1");
        RA2_REQUIRE(p10 && s1);
        RA2_CHECK_NEAR(p10->weight, 27.f, 1e-3f);
        RA2_CHECK_NEAR(p10->strength, 1600.f, 1e-3f);
        RA2_CHECK_NEAR(s1->weight, 7.f, 1e-3f);
        RA2_CHECK_NEAR(s1->strength, 350.f, 1e-3f);
        ++packsChecked;
    }

    const fs::path dsl22Dir = ctx.env.repoRoot / "DSL 2.2 Reference";
    if (fs::is_directory(dsl22Dir)) {
        const auto d22 = loadArmorDefinitions(dsl22Dir.string());
        RA2_REQUIRE_EQ(d22.size(), size_t{16});
        const auto* p10 = findByName(d22, "Plastic 10");
        const auto* s10 = findByName(d22, "Steel 10");
        const auto* s1 = findByName(d22, "Steel 1");
        RA2_REQUIRE(p10 && s10 && s1);
        RA2_CHECK_NEAR(p10->weight, 25.f, 1e-3f);
        RA2_CHECK_NEAR(p10->strength, 2292.f, 1e-3f);
        RA2_CHECK_NEAR(s10->weight, 60.f, 1e-3f);
        RA2_CHECK_NEAR(s10->strength, 7600.f, 1e-3f);
        RA2_CHECK_NEAR(s1->weight, 6.f, 1e-3f);
        RA2_CHECK_NEAR(s1->strength, 400.f, 1e-3f);
        ++packsChecked;
    }

    const fs::path dsl26Dir = ctx.env.repoRoot / "DSL-IRL 2.6";
    if (fs::is_directory(dsl26Dir)) {
        const auto d26 = loadArmorDefinitions(dsl26Dir.string());
        RA2_REQUIRE_EQ(d26.size(), size_t{16});
        const auto* p10 = findByName(d26, "Plastic 10");
        const auto* s10 = findByName(d26, "Steel 10");
        RA2_REQUIRE(p10 && s10);
        RA2_CHECK_NEAR(p10->weight, 25.f, 1e-3f);
        RA2_CHECK_NEAR(p10->strength, 3000.f, 1e-3f);
        RA2_CHECK_NEAR(s10->weight, 60.f, 1e-3f);
        RA2_CHECK_NEAR(s10->strength, 7200.f, 1e-3f);
        ++packsChecked;
    }

    ctx.setNote(fmtNote("unit ok; live packs checked=%d", packsChecked));
}

RA2_TEST(workshop, moving_body_attach_mount_resolution, Unit) {
    namespace fs = std::filesystem;

    // 1. Synthetic GMF checks for hinge + sub-body/geoproxy + piston host matching.
    {
        ra2::GmfModel m;
        ra2::GmfBodyTm ram; ram.name = "ramplate"; ram.isSubBody = false;
        ra2::GmfBodyTm ax; ax.name = "axle"; ax.geoproxy = "axle_col"; ax.isSubBody = false;
        ra2::GmfBodyTm axSub; axSub.name = "axle_collision"; axSub.isSubBody = true;
        m.allBodies = {ram, ax, axSub};

        ra2::GmfObject p1; p1.type = 21; p1.attachId = 1; p1.name = "Point01"; p1.attachKind = "Base_F";
        ra2::GmfObject p2; p2.type = 21; p2.attachId = 2; p2.name = "Point02"; p2.attachKind = "Axle_M"; p2.attachHost = "axle";
        ra2::GmfObject p3; p3.type = 21; p3.attachId = 3; p3.name = "Point03"; p3.attachKind = "Generic_M, Generic_F, Axle_F, Axle_M";
        ra2::GmfObject p4; p4.type = 21; p4.attachId = 4; p4.name = "Point04"; p4.attachKind = "Generic_M"; p4.attachHost = "ramplate";
        ra2::GmfObject p5; p5.type = 21; p5.attachId = 5; p5.name = "Point05"; p5.attachKind = "Axle_M"; p5.attachHost = "axle_collision";
        ra2::GmfObject p6; p6.type = 21; p6.attachId = 6; p6.name = "Point06"; p6.attachKind = "Axle_M"; p6.attachHost = "axle_col";
        m.objects = {p1, p2, p3, p4, p5, p6};

        RA2_CHECK(!ra2::isAttachPointOnMovingBody(m, 1, "axle"));
        RA2_CHECK(ra2::isAttachPointOnMovingBody(m, 2, "axle"));
        RA2_CHECK(!ra2::isAttachPointOnMovingBody(m, 3, "axle"));
        RA2_CHECK(!ra2::isAttachPointOnMovingBody(m, 4, "axle"));
        RA2_CHECK(ra2::isAttachPointOnMovingBody(m, 5, "axle"));
        RA2_CHECK(ra2::isAttachPointOnMovingBody(m, 6, "axle"));
        RA2_CHECK(!ra2::isAttachPointOnMovingBody(m, 99, "axle"));
        RA2_CHECK(!ra2::isAttachPointOnMovingBody(m, 2, ""));
    }
    {
        ra2::GmfModel pm;
        ra2::GmfBodyTm body; body.name = "housing"; body.isSubBody = false;
        ra2::GmfBodyTm shaft; shaft.name = "shaft"; shaft.isSubBody = false;
        pm.allBodies = {body, shaft};
        ra2::GmfObject s1; s1.type = 21; s1.attachId = 1; s1.name = "Point01"; s1.attachKind = "Base_F, Generic_F";
        ra2::GmfObject s2; s2.type = 21; s2.attachId = 2; s2.name = "Point02"; s2.attachKind = "Generic_M";
        ra2::GmfObject s3; s3.type = 21; s3.attachId = 3; s3.name = "Point03"; s3.attachKind = "Generic_M"; s3.attachHost = "shaft";
        pm.objects = {s1, s2, s3};
        RA2_CHECK(!ra2::isAttachPointOnMovingBody(pm, 1, "shaft"));
        RA2_CHECK(!ra2::isAttachPointOnMovingBody(pm, 2, "shaft"));
        RA2_CHECK(ra2::isAttachPointOnMovingBody(pm, 3, "shaft"));
    }

    // 2. Real DSL 2.2 assets (betamotor.gmf, vgo_wm.gmf, BB_Beta.bot).
    const fs::path dsl22Dir = ctx.env.repoRoot / "DSL 2.2 Reference";
    const fs::path betaMotorPath = dsl22Dir / "Components" / "betaburst" / "betamotor.gmf";
    const fs::path vgoPath = dsl22Dir / "Components" / "vertigo" / "vgo_wm.gmf";
    const fs::path betaBotPath = dsl22Dir / "Robot Designs" / "BB_Beta.bot";
    int realChecks = 0;

    if (fs::is_regular_file(betaMotorPath)) {
        const ra2::GmfModel bm = ra2::loadGmfFile(betaMotorPath.string());
        RA2_REQUIRE(!bm.hinges.empty());
        RA2_CHECK(!ra2::isAttachPointOnMovingBody(bm, 1, bm.hinges[0].b2));
        RA2_CHECK(ra2::isAttachPointOnMovingBody(bm, 2, bm.hinges[0].b2));
        RA2_CHECK(!ra2::isAttachPointOnMovingBody(bm, 3, bm.hinges[0].b2));
        ++realChecks;
    }
    if (fs::is_regular_file(vgoPath)) {
        const ra2::GmfModel vm = ra2::loadGmfFile(vgoPath.string());
        RA2_REQUIRE(!vm.hinges.empty());
        RA2_CHECK(!ra2::isAttachPointOnMovingBody(vm, 1, vm.hinges[0].b2));
        RA2_CHECK(ra2::isAttachPointOnMovingBody(vm, 2, vm.hinges[0].b2));
        ++realChecks;
    }
    if (fs::is_regular_file(betaBotPath)) {
        const std::string compDir = (dsl22Dir / "Components").string();
        ra2::ComponentCatalog cat;
        cat.loadStatsDir(compDir);
        const ra2::Bot beta = ra2::loadBotFile(betaBotPath.string());
        const ra2::AssembledBot asmBeta = ra2::assembleBot(beta, cat, compDir);

        ra2::wiring::WiringPreviewPose pose;
        pose.angle.assign(beta.components.size(), 0.f);
        auto isIdentity = [](const ra2::Mat4& mat) {
            for (int r = 0; r < 4; ++r) {
                for (int c = 0; c < 4; ++c) {
                    const float exp = (r == c) ? 1.f : 0.f;
                    if (std::fabs(mat.m[r][c] - exp) > 1e-4f) return false;
                }
            }
            return true;
        };

        for (size_t i = 0; i < beta.components.size(); ++i) {
            std::string low = beta.components[i].file;
            for (char& ch : low) ch = static_cast<char>(std::tolower(static_cast<unsigned char>(ch)));
            if (low.find("betamotor.txt") != std::string::npos) {
                pose.angle[i] = 1.25f;
            }
        }
        std::vector<ra2::Mat4> bodyDelta, movingDelta;
        std::vector<std::vector<ra2::Mat4>> hubDelta;
        pose.computePartDeltas(beta, asmBeta, cat, bodyDelta, movingDelta, hubDelta);

        int wheelsChecked = 0, topsChecked = 0;
        for (size_t i = 0; i < beta.components.size(); ++i) {
            std::string low = beta.components[i].file;
            for (char& ch : low) ch = static_cast<char>(std::tolower(static_cast<unsigned char>(ch)));
            if (low.find("betawheel.txt") != std::string::npos) {
                RA2_CHECK_MSG(!isIdentity(bodyDelta[i]), "betawheel comp " << i << " should rotate with betamotor axle");
                ++wheelsChecked;
            } else if (low.find("betatop.txt") != std::string::npos) {
                RA2_CHECK_MSG(isIdentity(bodyDelta[i]), "betatop comp " << i << " must stay stationary on housing");
                ++topsChecked;
            }
        }
        RA2_CHECK_EQ(wheelsChecked, 2);
        RA2_CHECK_EQ(topsChecked, 2);
        ++realChecks;
    }

    // 3. Synthetic & real DSL 2.1 hinged motors (flatmotor.gmf / Hypno-Disc).
    // Retail FUN_0045ebd0 always welds `master =` (FUN_0045d680) to the parent, never flipping
    // based on child.mount's Host=. Unhosted child mounts fall back to `attaching =`.
    {
        ra2::GmfModel fm;
        ra2::GmfHinge hg;
        hg.b1 = "base";
        hg.b2 = "axle";
        fm.hinges.push_back(hg);
        auto addAp = [&](int id, const char* host, const char* kind) {
            ra2::GmfObject o;
            o.type = 21;
            o.attachId = id;
            o.attachHost = host;
            o.attachKind = kind;
            fm.objects.push_back(std::move(o));
        };
        addAp(1, "axle", "Base_F, Base_M, Generic_F, Generic_M");
        addAp(2, "", "Base_F, Base_M, Generic_F, Generic_M");
        // master = "base" (hg.b1): hg.b2 ("axle") is free; both ID=1 (Host=axle) and unhosted ID=2 (attaching=axle) spin.
        RA2_CHECK(!ra2::isHingedComponentMountedOnB2(fm, "base", fm.hinges[0]));
        RA2_CHECK(ra2::isAttachPointOnFreeHingeBody(fm, "base", 1, fm.hinges[0], "axle"));
        RA2_CHECK(ra2::isAttachPointOnFreeHingeBody(fm, "base", 2, fm.hinges[0], "axle"));
        // Explicit master = "axle" (hg.b2): hg.b1 is the free/spinning body.
        RA2_CHECK(ra2::isHingedComponentMountedOnB2(fm, "axle", fm.hinges[0]));
        RA2_CHECK(!ra2::isAttachPointOnFreeHingeBody(fm, "axle", 1, fm.hinges[0]));
        RA2_CHECK(ra2::isAttachPointOnFreeHingeBody(fm, "axle", 2, fm.hinges[0]));
    }
    const fs::path dsl21Dir = ctx.env.repoRoot / "DSL 2.1";
    const fs::path flatMotorPath = dsl21Dir / "Components" / "flatmotor" / "flatmotor.gmf";
    const fs::path hypnoBotPath = dsl21Dir / "AI" / "Team6" / "Bot4.bot";
    if (fs::is_regular_file(flatMotorPath)) {
        const ra2::GmfModel fm = ra2::loadGmfFile(flatMotorPath.string());
        RA2_REQUIRE(!fm.hinges.empty());
        RA2_CHECK(!ra2::isHingedComponentMountedOnB2(fm, "base", fm.hinges[0]));
        RA2_CHECK(ra2::isAttachPointOnFreeHingeBody(fm, "base", 1, fm.hinges[0], "axle"));
        RA2_CHECK(ra2::isAttachPointOnFreeHingeBody(fm, "base", 2, fm.hinges[0], "axle"));
        ++realChecks;
    }
    if (fs::is_regular_file(hypnoBotPath)) {
        const std::string compDir = (dsl21Dir / "Components").string();
        ra2::ComponentCatalog cat;
        const fs::path cfz21 = dsl21Dir / "Components.cfz";
        if (fs::is_regular_file(cfz21)) cat.loadCfz(cfz21.string());
        cat.loadStatsDir(compDir);
        const ra2::Bot hypno = ra2::loadBotFile(hypnoBotPath.string());
        const ra2::AssembledBot asmHypno = ra2::assembleBot(hypno, cat, compDir);
        RA2_REQUIRE_GT(static_cast<int>(hypno.components.size()), 7);
        const ra2::PlacedPart* motorPart = nullptr;
        for (const auto& p : asmHypno.parts) {
            if (p.componentIndex == 6) { motorPart = &p; break; }
        }
        RA2_REQUIRE(motorPart != nullptr && motorPart->model && !motorPart->model->hinges.empty());
        const auto* motorSt = cat.statsFor(hypno.components[6].file);
        const std::string motorMaster = (motorSt && !motorSt->masterBody.empty())
            ? motorSt->masterBody
            : cat.masterFor(hypno.components[6].file);
        const std::string motorAttach = motorSt ? motorSt->attachingMesh : std::string{};
        RA2_CHECK(!ra2::isHingedComponentMountedOnB2(*motorPart->model, motorMaster, motorPart->model->hinges[0]));
        RA2_CHECK(ra2::isAttachPointOnFreeHingeBody(*motorPart->model, motorMaster,
                                                    hypno.components[7].parentMount, motorPart->model->hinges[0],
                                                    motorAttach));

        ra2::wiring::WiringPreviewPose pose;
        pose.angle.assign(hypno.components.size(), 0.f);
        pose.angle[6] = 1.25f;
        std::vector<ra2::Mat4> bodyDelta, movingDelta;
        std::vector<std::vector<ra2::Mat4>> hubDelta;
        pose.computePartDeltas(hypno, asmHypno, cat, bodyDelta, movingDelta, hubDelta);
        auto isIdentity = [](const ra2::Mat4& mat) {
            for (int r = 0; r < 4; ++r)
                for (int c = 0; c < 4; ++c)
                    if (std::fabs(mat.m[r][c] - ((r == c) ? 1.f : 0.f)) > 1e-4f) return false;
            return true;
        };
        RA2_CHECK_MSG(isIdentity(bodyDelta[6]), "Hypno-Disc comp 6 (flatmotor housing) must stay stationary");
        RA2_CHECK_MSG(!isIdentity(bodyDelta[7]), "Hypno-Disc comp 7 (hypodisc.TXT) must spin with flatmotor axle");
        ++realChecks;
    }

    ctx.setNote(fmtNote("synthetic ok; real DSL2.2 checks=%d", realChecks));
}

RA2_TEST(integration, arnold_unhosted_attaching_body_resolution, StockAssets) {
    namespace fs = std::filesystem;

    // 1. Synthetic 2-body motor matching smburstnm.gmf (Point01 ID=3 has no Host=, attaching=axle).
    {
        ra2::GmfModel m;
        ra2::GmfBodyTm housing; housing.name = "mount_display"; housing.isSubBody = false;
        ra2::GmfBodyTm axle; axle.name = "axle"; axle.isSubBody = false;
        m.allBodies = {housing, axle};
        ra2::GmfHinge hg; hg.b1 = "mount_display"; hg.b2 = "axle";
        m.hinges.push_back(hg);

        ra2::GmfObject p1; p1.type = 21; p1.attachId = 1; p1.name = "BasePoint2"; p1.attachKind = "Base_F, generic_F";
        ra2::GmfObject p2; p2.type = 21; p2.attachId = 2; p2.name = "Point02"; p2.attachKind = "Axle_M"; p2.attachHost = "Axle";
        ra2::GmfObject p3; p3.type = 21; p3.attachId = 3; p3.name = "Point01"; p3.attachKind = "Base_F, generic_F";
        m.objects = {p1, p2, p3};

        // Without defaultAttachingBody, unhosted ID=3 stays stationary.
        RA2_CHECK(ra2::isAttachPointOnFreeHingeBody(m, "mount_display", 2, hg));
        RA2_CHECK(!ra2::isAttachPointOnFreeHingeBody(m, "mount_display", 3, hg));
        // With retail `attaching = axle`, unhosted ID=3 welds onto the moving axle body.
        RA2_CHECK(ra2::isAttachPointOnFreeHingeBody(m, "mount_display", 2, hg, "axle"));
        RA2_CHECK(ra2::isAttachPointOnFreeHingeBody(m, "mount_display", 3, hg, "axle"));
        // Master body is mount_display (b1), so it is never treated as mountedOnB2.
        RA2_CHECK(!ra2::isHingedComponentMountedOnB2(m, "mount_display", hg));
        RA2_CHECK(ra2::isHingedComponentMountedOnB2(m, "axle", hg));
    }

    // 2. Live RA2 RW2004 Arnold A. Terminegger.bot check.
    std::error_code ec;
    const fs::path rwRoot = ctx.env.repoRoot / "RA2 RW2004";
    const fs::path botPath = rwRoot / "Robot Designs" / "Arnold A. Terminegger.bot";
    const fs::path dataDir = ctx.env.repoRoot / "Robot Arena 2 Decompiled" / "Engine" / "simtest" / "data";
    RA2_SKIP_IF(!fs::is_regular_file(botPath, ec), "RA2 RW2004/Robot Designs/Arnold A. Terminegger.bot not present");

    ra2::ComponentCatalog cat;
    cat.loadTsv((dataDir / "component_models.tsv").string());
    cat.loadStatsTsv((dataDir / "component_stats.tsv").string());
    cat.loadAllCfz(rwRoot.string());
    cat.loadStatsDir((rwRoot / "Components").string());

    const ra2::Bot arnold = ra2::loadBotFile(botPath.string());
    const ra2::AssembledBot ab = ra2::assembleBot(arnold, cat, (rwRoot / "Components").string());
    RA2_REQUIRE_GT(static_cast<int>(arnold.components.size()), 22);

    const auto* st11 = cat.statsFor(arnold.components[11].file);
    const auto* st17 = cat.statsFor(arnold.components[17].file);
    RA2_REQUIRE(st11 != nullptr && st17 != nullptr);
    RA2_CHECK_EQ(st11->attachingMesh, std::string("axle"));
    RA2_CHECK_EQ(st17->attachingMesh, std::string("axle"));

    const ra2::PlacedPart* p11 = nullptr;
    const ra2::PlacedPart* p17 = nullptr;
    for (const auto& pp : ab.parts) {
        if (pp.componentIndex == 11) p11 = &pp;
        if (pp.componentIndex == 17) p17 = &pp;
    }
    RA2_REQUIRE(p11 && p11->model && !p11->model->hinges.empty());
    RA2_REQUIRE(p17 && p17->model && !p17->model->hinges.empty());
    const std::string m11 = !st11->masterBody.empty() ? st11->masterBody : cat.masterFor(arnold.components[11].file);
    const std::string m17 = !st17->masterBody.empty() ? st17->masterBody : cat.masterFor(arnold.components[17].file);
    RA2_CHECK(ra2::isAttachPointOnFreeHingeBody(*p11->model, m11, 3,
                                                p11->model->hinges[0], st11->attachingMesh));
    RA2_CHECK(ra2::isAttachPointOnFreeHingeBody(*p17->model, m17, 3,
                                                p17->model->hinges[0], st17->attachingMesh));

    ra2::wiring::WiringPreviewPose pose;
    pose.angle.assign(arnold.components.size(), 0.f);
    pose.angle[11] = 0.85f;
    pose.angle[17] = -0.85f;
    std::vector<ra2::Mat4> bodyDelta, movingDelta;
    std::vector<std::vector<ra2::Mat4>> hubDelta;
    pose.computePartDeltas(arnold, ab, cat, bodyDelta, movingDelta, hubDelta);
    auto isIdentity = [](const ra2::Mat4& mat) {
        for (int r = 0; r < 4; ++r)
            for (int c = 0; c < 4; ++c)
                if (std::fabs(mat.m[r][c] - ((r == c) ? 1.f : 0.f)) > 1e-4f) return false;
        return true;
    };
    for (int movingComp : {15, 16, 18, 19, 20}) {
        RA2_CHECK_MSG(!isIdentity(bodyDelta[movingComp]), "Arnold comp " << movingComp << " must move with its BurstMotor");
    }
    for (int staticComp : {8, 22}) {
        RA2_CHECK_MSG(isIdentity(bodyDelta[staticComp]), "Arnold comp " << staticComp << " must stay stationary on chassis");
    }
}

RA2_TEST(integration, de_bunker_self_mount_on_axle_keeps_master_welded, StockAssets) {
    namespace fs = std::filesystem;
    std::error_code ec;
    const fs::path rwRoot = ctx.env.repoRoot / "RA2 RW2004";
    const fs::path botPath = rwRoot / "Robot Designs" / "De Bunker.bot";
    const fs::path dataDir = ctx.env.repoRoot / "Robot Arena 2 Decompiled" / "Engine" / "simtest" / "data";
    RA2_SKIP_IF(!fs::is_regular_file(botPath, ec), "RA2 RW2004/Robot Designs/De Bunker.bot not present");

    ra2::ComponentCatalog cat;
    cat.loadTsv((dataDir / "component_models.tsv").string());
    cat.loadStatsTsv((dataDir / "component_stats.tsv").string());
    cat.loadAllCfz(rwRoot.string());
    cat.loadStatsDir((rwRoot / "Components").string());

    const ra2::Bot bot = ra2::loadBotFile(botPath.string());
    const ra2::AssembledBot ab = ra2::assembleBot(bot, cat, (rwRoot / "Components").string());
    RA2_REQUIRE_GT(static_cast<int>(bot.components.size()), 12);

    const auto* st7 = cat.statsFor(bot.components[7].file);
    RA2_REQUIRE(st7 != nullptr);
    const std::string master7 = !st7->masterBody.empty() ? st7->masterBody : cat.masterFor(bot.components[7].file);
    RA2_CHECK_EQ(bot.components[7].mount, 3);
    RA2_CHECK_EQ(master7, std::string("motor"));
    RA2_CHECK_EQ(st7->attachingMesh, std::string("axle"));

    const ra2::PlacedPart* p7 = nullptr;
    for (const auto& pp : ab.parts) {
        if (pp.componentIndex == 7) { p7 = &pp; break; }
    }
    RA2_REQUIRE(p7 && p7->model && !p7->model->hinges.empty());
    const auto& hg7 = p7->model->hinges[0];
    RA2_CHECK(!ra2::isHingedComponentMountedOnB2(*p7->model, master7, hg7));
    RA2_CHECK(ra2::isAttachPointOnFreeHingeBody(*p7->model, master7, bot.components[8].parentMount, hg7,
                                                st7->attachingMesh));

    ra2::wiring::WiringPreviewPose pose;
    pose.angle.assign(bot.components.size(), 0.f);
    pose.angle[7] = 1.25f;
    std::vector<ra2::Mat4> bodyDelta, movingDelta;
    std::vector<std::vector<ra2::Mat4>> hubDelta;
    pose.computePartDeltas(bot, ab, cat, bodyDelta, movingDelta, hubDelta);
    auto isIdentity = [](const ra2::Mat4& mat) {
        for (int r = 0; r < 4; ++r)
            for (int c = 0; c < 4; ++c)
                if (std::fabs(mat.m[r][c] - ((r == c) ? 1.f : 0.f)) > 1e-4f) return false;
        return true;
    };
    RA2_CHECK_MSG(isIdentity(bodyDelta[7]), "De Bunker comp 7 (miniperm6 housing) must stay fixed on chassis");
    RA2_CHECK_MSG(!isIdentity(movingDelta[7]), "De Bunker comp 7 (miniperm6 axle) must spin");
    for (int wepComp : {8, 9, 10, 11, 12}) {
        RA2_CHECK_MSG(!isIdentity(bodyDelta[wepComp]), "De Bunker comp " << wepComp << " must spin with miniperm6 axle");
    }
}

RA2_TEST(workshop, base_class_canonicalization_and_dsl22_audit, Unit) {
    namespace fs = std::filesystem;

    // 1. Unit check: lowercase/mixed-case base= values canonicalize to PascalCase with retail combat defaults.
    {
        ra2::ComponentCatalog cat;
        cat.loadTxtMemory("Components\\lc_weapon.txt", "name = TestWep\nbase = weapon\n");
        cat.loadTxtMemory("Components\\lc_spin.txt", "name = TestSpin\nbase = spinmotor\n");
        cat.loadTxtMemory("Components\\lc_bat.txt", "name = TestBat\nbase = battery\n");
        cat.loadTxtMemory("Components\\lc_sz.txt", "name = TestSz\nbase = smartzone\n");
        cat.loadTxtMemory("Components\\lc_whl.txt", "name = TestWhl\nbase = wheel\n");
        cat.loadTxtMemory("Components\\custom_base.txt", "name = Custom\nbase = MyCustomBase\n");

        const auto* w = cat.statsFor("Components\\lc_weapon.txt");
        const auto* sm = cat.statsFor("Components\\lc_spin.txt");
        const auto* bt = cat.statsFor("Components\\lc_bat.txt");
        const auto* sz = cat.statsFor("Components\\lc_sz.txt");
        const auto* wh = cat.statsFor("Components\\lc_whl.txt");
        const auto* cu = cat.statsFor("Components\\custom_base.txt");
        RA2_REQUIRE(w && sm && bt && sz && wh && cu);
        RA2_CHECK_EQ(w->base, std::string("Weapon"));
        RA2_CHECK_NEAR(w->damageScale, 0.8f, 1e-4f);
        RA2_CHECK_EQ(sm->base, std::string("SpinMotor"));
        RA2_CHECK_EQ(bt->base, std::string("Battery"));
        RA2_CHECK_EQ(sz->base, std::string("SmartZone"));
        RA2_CHECK_EQ(wh->base, std::string("Wheel"));
        RA2_CHECK_EQ(cu->base, std::string("MyCustomBase"));
    }

    // 2. Live DSL 2.2 checks: 4 lowercase `base = weapon` files + battery3.txt fallback assembly.
    const fs::path dsl22Dir = ctx.env.repoRoot / "DSL 2.2 Reference";
    int realChecks = 0;
    if (fs::is_directory(dsl22Dir / "Components")) {
        const std::string compDir = (dsl22Dir / "Components").string();
        ra2::ComponentCatalog cat;
        cat.loadStatsDir(compDir);

        for (const char* rel : {
                 "Components\\sirclaw.TXT",
                 "Components\\sirdrill.TXT",
                 "Components\\tornadospike.TXT",
                 "Components\\styles\\s3disc.TXT",
             }) {
            const auto* st = cat.statsFor(rel);
            RA2_REQUIRE_MSG(st != nullptr, rel);
            RA2_CHECK_EQ(st->base, std::string("Weapon"));
            RA2_CHECK_NEAR(st->damageScale, 0.8f, 1e-4f);
        }
        ++realChecks;

        const fs::path botPath = dsl22Dir / "AI" / "Team12" / "Bot3.bot";
        if (fs::is_regular_file(botPath)) {
            const ra2::Bot b = ra2::loadBotFile(botPath.string());
            const ra2::AssembledBot ab = ra2::assembleBot(b, cat, compDir);
            RA2_CHECK_MSG(ab.warnings.empty(), "Team12/Bot3 warnings=" << ab.warnings.size()
                          << (ab.warnings.empty() ? "" : (": " + ab.warnings[0])));
            ++realChecks;
        }
    }

    ctx.setNote(fmtNote("unit ok; live DSL2.2 checks=%d", realChecks));
}

RA2_TEST(workshop, weight_tiers_cruiserweight, Unit) {
    RA2_CHECK_EQ(static_cast<int>(ra2::WeightTier7::Count), 9);
    RA2_CHECK_EQ(ra2::classifyMass7(125.f), static_cast<int>(ra2::WeightTier7::Ant));
    RA2_CHECK_EQ(ra2::classifyMass7(175.f), static_cast<int>(ra2::WeightTier7::Beetle));
    RA2_CHECK_EQ(ra2::classifyMass7(249.f), static_cast<int>(ra2::WeightTier7::Light));
    RA2_CHECK_EQ(ra2::classifyMass7(399.f), static_cast<int>(ra2::WeightTier7::Middle));
    RA2_CHECK_EQ(ra2::classifyMass7(400.f), static_cast<int>(ra2::WeightTier7::Cruiser));
    RA2_CHECK_EQ(ra2::classifyMass7(600.f), static_cast<int>(ra2::WeightTier7::Cruiser));
    RA2_CHECK_EQ(ra2::classifyMass7(601.f), static_cast<int>(ra2::WeightTier7::Heavy));
    RA2_CHECK_EQ(ra2::classifyMass7(800.f), static_cast<int>(ra2::WeightTier7::Heavy));
    RA2_CHECK_EQ(ra2::classifyMass7(801.f), static_cast<int>(ra2::WeightTier7::Super));
    RA2_CHECK_EQ(ra2::classifyMass7(1200.f), static_cast<int>(ra2::WeightTier7::Super));
    RA2_CHECK_EQ(ra2::classifyMass7(1201.f), static_cast<int>(ra2::WeightTier7::Giga));
    RA2_CHECK_EQ(ra2::classifyMass7(5000.f), static_cast<int>(ra2::WeightTier7::Giga));
    RA2_CHECK_EQ(ra2::classifyMass7(5001.f), static_cast<int>(ra2::WeightTier7::Open));

    RA2_CHECK_EQ(std::string(ra2::weightTier7Name(4)), std::string("Cruiserweight"));
    RA2_CHECK_EQ(std::string(ra2::weightTier7Short(4)), std::string("Cruiser"));
    RA2_CHECK_EQ(std::string(ra2::weightTier7Name(5)), std::string("Heavyweight"));
    RA2_CHECK_EQ(std::string(ra2::weightTier7Name(6)), std::string("Superheavyweight"));
    RA2_CHECK_EQ(std::string(ra2::weightTier7Name(7)), std::string("Gigaheavyweight"));
    RA2_CHECK_EQ(std::string(ra2::weightTier7Name(8)), std::string("Unlimited"));

    RA2_CHECK_EQ(ra2::fallbackTierFromStockClass(0), 2);
    RA2_CHECK_EQ(ra2::fallbackTierFromStockClass(1), 3);
    RA2_CHECK_EQ(ra2::fallbackTierFromStockClass(2), 5);
    RA2_CHECK_EQ(ra2::fallbackTierFromStockClass(-1), -1);

    ScopedTempDir tmp("weight_cache_v8");
    const auto cachePath = tmp / "openra2_botcache.tsv";
    {
        std::ofstream stale(cachePath);
        stale << "ORA2_BOTCACHE_V7\nfoo.bot\t10\t20\t2\t700\t5\tOldHeavy\n";
    }
    RA2_CHECK(ra2::loadBotMetaCache(cachePath).empty());

    std::unordered_map<std::string, ra2::BotMetaCacheEntry> cache;
    cache["cruiser.bot"] = {42u, 100, "CruiserBot", 2, 550.f, ra2::classifyMass7(550.f), false};
    cache["replica.bot"] = {99u, 200, "ReplicaBot", 2, 800.f, ra2::classifyMass7(800.f), true};
    ra2::saveBotMetaCache(cachePath, cache);
    const auto reloaded = ra2::loadBotMetaCache(cachePath);
    RA2_REQUIRE(reloaded.count("cruiser.bot") == 1);
    RA2_REQUIRE(reloaded.count("replica.bot") == 1);
    RA2_CHECK_EQ(reloaded.at("cruiser.bot").tier7, static_cast<int>(ra2::WeightTier7::Cruiser));
    RA2_CHECK(!reloaded.at("cruiser.bot").usesCheatbot2);
    RA2_CHECK(reloaded.at("replica.bot").usesCheatbot2);

    // Verify hidden=2 and Cheatbot2 base class detection in ComponentCatalog.
    ra2::ComponentCatalog cat;
    cat.loadTxtMemory("Components\\replica_part.txt", "name = Replica\nbase = Component\nhidden = 2\n");
    cat.loadTxtMemory("Components\\hover_part.txt", "name = Hover\nbase = Hovercraft\nhidden = 0\n");
    const auto* rp = cat.statsFor("Components\\replica_part.txt");
    const auto* hp = cat.statsFor("Components\\hover_part.txt");
    RA2_REQUIRE(rp != nullptr);
    RA2_REQUIRE(hp != nullptr);
    RA2_CHECK_EQ(rp->hiddenLevel, 2);
    RA2_CHECK_EQ(hp->base, std::string("Hovercraft"));
}

RA2_TEST(workshop, team_hq_per_install_isolation, Unit) {
    namespace fs = std::filesystem;
    ScopedTempDir tmp("teamhq_iso");
    std::error_code ec;
    const fs::path exeDir = tmp / "exe";

    // Distinct installs produce distinct store folders; slash/trailing-slash/case variants collapse.
    const fs::path dirStock = ra2::TeamHqStore::installStoreDir(exeDir, tmp / "Stock");
    const fs::path dirStockSlash = ra2::TeamHqStore::installStoreDir(exeDir, (tmp / "Stock").string() + "/");
    const fs::path dirDsl = ra2::TeamHqStore::installStoreDir(exeDir, tmp / "DSL 2.1");
    const fs::path dirSameName = ra2::TeamHqStore::installStoreDir(exeDir, tmp / "sub" / "DSL 2.1");
    RA2_CHECK_EQ(dirStock, dirStockSlash);
    RA2_CHECK_NE(dirStock, dirDsl);
    RA2_CHECK_NE(dirDsl, dirSameName);

    // Seed synthetic install A, mutate its ORA2 copy, and verify source install is untouched.
    const fs::path srcA = tmp / "InstallA";
    fs::create_directories(srcA / "Teams" / "Team0", ec);
    {
        std::ofstream ttxt(srcA / "Teams" / "Teams.txt");
        ttxt << "0 \nAlpha Squad\nFirst Motto\nTeams\\alpha_logo.bmp\nRobots: 0\n0\n0\n0\n";
    }
    const fs::path srcBotA = srcA / "Teams" / "Team0" / "Bot0.bot";
    RA2_REQUIRE(ra2::writeBlankBotFile(srcBotA.string(), "AlphaBot"));
    const auto origSize = fs::file_size(srcBotA, ec);
    {
        std::ofstream logo(srcA / "Teams" / "alpha_logo.bmp", std::ios::binary);
        logo << "BM00";
    }

    const fs::path storeA = ra2::TeamHqStore::installStoreDir(exeDir, srcA);
    ra2::TeamHqStore stA;
    RA2_REQUIRE(stA.init(storeA, srcA));
    RA2_REQUIRE_EQ(stA.teams().size(), size_t{1});
    RA2_CHECK_EQ(stA.teams()[0].name, std::string("Alpha Squad"));
    RA2_CHECK(fs::is_regular_file(storeA / "alpha_logo.bmp", ec));
    RA2_CHECK(stA.teams()[0].hasSlot[0]);
    RA2_CHECK(stA.editTeam(0, "Mutated Squad", "Changed", "alpha_logo.bmp"));
    RA2_CHECK(stA.scrapBotSlot(0, 0));

    // Base install must remain completely untouched.
    RA2_CHECK(fs::is_regular_file(srcBotA, ec));
    RA2_CHECK_EQ(fs::file_size(srcBotA, ec), origSize);
    RA2_CHECK_EQ(ra2::loadBotFile(srcBotA.string()).name, std::string("AlphaBot"));

    // Live check against Stock & DSL 2.1 (copied into temp exeDir, never touching source installs).
    if (ctx.env.hasStock() && ctx.env.hasDsl()) {
        ra2::TeamHqStore liveStock, liveDsl;
        const fs::path sStock = ra2::TeamHqStore::installStoreDir(exeDir, ctx.env.stockRoot);
        const fs::path sDsl = ra2::TeamHqStore::installStoreDir(exeDir, ctx.env.dslRoot);
        RA2_CHECK_NE(sStock, sDsl);
        RA2_REQUIRE(liveStock.init(sStock, ctx.env.stockRoot));
        RA2_REQUIRE(liveDsl.init(sDsl, ctx.env.dslRoot));
        RA2_CHECK_EQ(liveStock.teams().size(), size_t{4});
        RA2_CHECK_EQ(liveDsl.teams().size(), size_t{7});
        RA2_CHECK_EQ(liveStock.teams()[0].name, std::string("The Rookies"));
        RA2_CHECK_EQ(liveDsl.teams()[0].name, std::string("sa"));
        RA2_CHECK_EQ(liveDsl.teams()[2].name, std::string("BATMAN"));
        ctx.setNote(fmtNote("stock=%zu dsl21=%zu", liveStock.teams().size(), liveDsl.teams().size()));
    }
}

RA2_TEST(workshop, candidate_attach_points_preview, Unit) {
    using namespace ra2::placer;
    constexpr float kPiLocal = 3.14159265358979323846f;

    ra2::GmfModel mdl;
    auto addAp = [&](int id, const char* kind, ra2::Vec3 pos, ra2::Vec3 zAxis) {
        ra2::GmfObject o;
        o.type = 21;
        o.attachId = id;
        o.attachKind = kind;
        ra2::Mat4 tm;
        // Build orthonormal basis with row 2 = zAxis.
        const ra2::Vec3 z = zAxis;
        ra2::Vec3 x{0.f, 0.f, 0.f};
        if (std::fabs(z.z) > 0.9f) x = {1.f, 0.f, 0.f};
        else if (std::fabs(z.x) > 0.9f) x = {0.f, 1.f, 0.f};
        else x = {1.f, 0.f, 0.f};
        const ra2::Vec3 y{z.y * x.z - z.z * x.y, z.z * x.x - z.x * x.z, z.x * x.y - z.y * x.x};
        tm.m[0][0] = x.x; tm.m[0][1] = x.y; tm.m[0][2] = x.z;
        tm.m[1][0] = y.x; tm.m[1][1] = y.y; tm.m[1][2] = y.z;
        tm.m[2][0] = z.x; tm.m[2][1] = z.y; tm.m[2][2] = z.z;
        tm.m[3][0] = pos.x; tm.m[3][1] = pos.y; tm.m[3][2] = pos.z;
        o.tm = tm;
        mdl.objects.push_back(o);
    };
    addAp(3, "Axle_M", {0.f, 0.f, -0.3f}, {0.f, 0.f, -1.f});
    addAp(1, "Base_F", {0.f, 0.f, 0.f}, {0.f, 0.f, 1.f});
    addAp(2, "Generic_M, Generic_F, Axle_F", {0.2f, 0.f, 0.f}, {1.f, 0.f, 0.f});

    const auto pts0 = computeCandidateAttachPoints(mdl, "", ra2::Mat4{}, 1);
    RA2_REQUIRE_EQ(pts0.size(), size_t{3});
    RA2_CHECK_EQ(pts0[0].id, 1);
    RA2_CHECK(pts0[0].isSelectedMount);
    RA2_CHECK(!pts0[0].canHostChild);

    RA2_CHECK_EQ(pts0[1].id, 2);
    RA2_CHECK(!pts0[1].isSelectedMount);
    RA2_CHECK(pts0[1].canHostChild);
    RA2_CHECK(std::fabs(pts0[1].worldPos.x - 0.2f) < 1e-5f);
    RA2_CHECK(std::fabs(pts0[1].worldNormal.x - 1.f) < 1e-5f);

    RA2_CHECK_EQ(pts0[2].id, 3);
    RA2_CHECK(!pts0[2].isSelectedMount);
    RA2_CHECK(pts0[2].canHostChild);
    RA2_CHECK(std::fabs(pts0[2].worldPos.z + 0.3f) < 1e-5f);
    RA2_CHECK(std::fabs(pts0[2].worldNormal.z + 1.f) < 1e-5f);

    const ra2::Mat4 rot90 = ra2::rotationZ(kPiLocal * 0.5f);
    const auto ptsR = computeCandidateAttachPoints(mdl, "", rot90, 1);
    RA2_REQUIRE_EQ(ptsR.size(), size_t{3});
    const float nLen = std::sqrt(ptsR[1].worldNormal.x * ptsR[1].worldNormal.x +
                                 ptsR[1].worldNormal.y * ptsR[1].worldNormal.y +
                                 ptsR[1].worldNormal.z * ptsR[1].worldNormal.z);
    const float nDot = ptsR[1].worldNormal.x * pts0[1].worldNormal.x +
                       ptsR[1].worldNormal.y * pts0[1].worldNormal.y +
                       ptsR[1].worldNormal.z * pts0[1].worldNormal.z;
    RA2_CHECK(std::fabs(nLen - 1.f) < 1e-5f);
    RA2_CHECK(std::fabs(nDot) < 1e-4f);
    RA2_CHECK(std::fabs(ptsR[1].worldNormal.y - 1.f) < 1e-4f);

    if (ctx.env.hasStock()) {
        const std::string extPath = (ctx.env.stockRoot / "Components" / "extender_square" / "sq_extender1.gmf").string();
        if (std::filesystem::is_regular_file(extPath)) {
            const ra2::GmfModel extMdl = ra2::loadGmfFile(extPath);
            const auto e0 = computeCandidateAttachPoints(extMdl, "", ra2::Mat4{}, 1);
            const auto eR = computeCandidateAttachPoints(extMdl, "", rot90, 1);
            RA2_REQUIRE(e0.size() >= size_t{4});
            RA2_REQUIRE_EQ(e0.size(), eR.size());
            size_t hostCount = 0;
            for (size_t i = 0; i < e0.size(); ++i) {
                if (e0[i].canHostChild) ++hostCount;
                const float l0 = std::sqrt(e0[i].worldNormal.x * e0[i].worldNormal.x +
                                           e0[i].worldNormal.y * e0[i].worldNormal.y +
                                           e0[i].worldNormal.z * e0[i].worldNormal.z);
                const float lR = std::sqrt(eR[i].worldNormal.x * eR[i].worldNormal.x +
                                           eR[i].worldNormal.y * eR[i].worldNormal.y +
                                           eR[i].worldNormal.z * eR[i].worldNormal.z);
                RA2_CHECK(std::fabs(l0 - 1.f) < 1e-4f);
                RA2_CHECK(std::fabs(lR - 1.f) < 1e-4f);
            }
            RA2_CHECK(hostCount >= size_t{3});
            ctx.setNote(fmtNote("sq_extender1 aps=%zu hosts=%zu", e0.size(), hostCount));
        }
    }
}

RA2_TEST(workshop, burst_motor_attach_rotation, Unit) {
    using namespace ra2::placer;
    constexpr float kPiLocal = 3.14159265358979323846f;

    // Synthetic check: attach point hosted on bmotor_axle rotates with hingeDelta while unhosted point stays fixed.
    ra2::GmfModel mdl;
    {
        ra2::GmfObject unhosted;
        unhosted.type = 21;
        unhosted.attachId = 1;
        unhosted.attachKind = "Base_F";
        unhosted.tm = ra2::Mat4{};
        mdl.objects.push_back(unhosted);

        ra2::GmfObject hosted;
        hosted.type = 21;
        hosted.attachId = 4;
        hosted.attachKind = "Generic_M";
        hosted.attachHost = "bmotor_axle";
        hosted.tm.m[0][0] = 0.f; hosted.tm.m[0][1] = 1.f; hosted.tm.m[0][2] = 0.f;
        hosted.tm.m[1][0] = 0.f; hosted.tm.m[1][1] = 0.f; hosted.tm.m[1][2] = 1.f;
        hosted.tm.m[2][0] = 1.f; hosted.tm.m[2][1] = 0.f; hosted.tm.m[2][2] = 0.f;
        mdl.objects.push_back(hosted);
    }

    const auto pts0 = computeCandidateAttachPoints(mdl, "", ra2::Mat4{}, 1);
    const auto ptsRot = computeCandidateAttachPoints(
        mdl, "", ra2::Mat4{}, 1, "bmotor_axle", ra2::rotationZ(kPiLocal * 0.5f));
    RA2_REQUIRE_EQ(pts0.size(), size_t{2});
    RA2_REQUIRE_EQ(ptsRot.size(), size_t{2});
    // ID 1 (unhosted) stays at (0, 0, 1).
    RA2_CHECK(std::fabs(ptsRot[0].worldNormal.z - 1.f) < 1e-4f);
    // ID 4 (bmotor_axle) rotates from (1, 0, 0) to (0, 1, 0).
    RA2_CHECK(std::fabs(pts0[1].worldNormal.x - 1.f) < 1e-4f);
    RA2_CHECK(std::fabs(ptsRot[1].worldNormal.x) < 1e-4f);
    RA2_CHECK(std::fabs(ptsRot[1].worldNormal.y - 1.f) < 1e-4f);

    if (ctx.env.hasStock()) {
        ra2::ComponentCatalog cat;
        RA2_REQUIRE(cat.loadCfz((ctx.env.stockRoot / "Components.cfz").string()));
        const std::string bmFile = cat.canonicalFileFor("Components\\burstmotor.txt");
        if (!bmFile.empty() && !cat.modelFor(bmFile).empty()) {
            const std::string compDir = (ctx.env.stockRoot / "Components").string();
            ScopedTempDir tmp("bm_attach_rot");
            const auto botPath = tmp / "bm.bot";
            RA2_REQUIRE(ra2::writeBlankBotFile(botPath.string(), "BurstTest"));
            ra2::Bot bot = ra2::loadBotFile(botPath.string());
            ra2::BotComponent bm = makeChassisPlacement("BurstMotor", bmFile, 1, {0.f, 0.f, 0.f}, 0.f, 0.f);
            bm.hasBurstLimits = true;
            bm.burstStart = 0.f;
            bm.burstEnd = kPiLocal * 0.5f;
            bot.components.push_back(bm);

            const ra2::AssembledBot asm0 = ra2::assembleBot(bot, cat, compDir);
            const auto slots0 = findCompatibleHostSlots(bot, asm0, kAttachGenericF);

            bot.components[1].burstStart = kPiLocal * 0.5f;
            const ra2::AssembledBot asm90 = ra2::assembleBot(bot, cat, compDir);
            const auto slots90 = findCompatibleHostSlots(bot, asm90, kAttachGenericF);

            auto findSlot = [](const std::vector<HostAttachSlot>& sls, int pc, int pm) -> const HostAttachSlot* {
                for (const auto& s : sls) if (s.parentComp == pc && s.parentMount == pm) return &s;
                return nullptr;
            };
            const HostAttachSlot* s0 = findSlot(slots0, 1, 4);
            const HostAttachSlot* s90 = findSlot(slots90, 1, 4);
            RA2_REQUIRE(s0 != nullptr);
            RA2_REQUIRE(s90 != nullptr);
            const float l0 = std::sqrt(s0->worldNormal.x * s0->worldNormal.x +
                                       s0->worldNormal.y * s0->worldNormal.y +
                                       s0->worldNormal.z * s0->worldNormal.z);
            const float l90 = std::sqrt(s90->worldNormal.x * s90->worldNormal.x +
                                        s90->worldNormal.y * s90->worldNormal.y +
                                        s90->worldNormal.z * s90->worldNormal.z);
            const float dot = s0->worldNormal.x * s90->worldNormal.x +
                              s0->worldNormal.y * s90->worldNormal.y +
                              s0->worldNormal.z * s90->worldNormal.z;
            RA2_CHECK(std::fabs(l0 - 1.f) < 1e-4f);
            RA2_CHECK(std::fabs(l90 - 1.f) < 1e-4f);
            RA2_CHECK(std::fabs(dot) < 1e-3f);
            ctx.setNote(fmtNote("burstmotor mount4 dot=%.4f", dot));
        }
    }
}

RA2_TEST(workshop, max_sphere_bounds_and_rumble_default, StockAssets) {
    using namespace ra2::placer;
    RA2_SKIP_IF(!ctx.env.hasStock(), "Stock assets not found");
    const MaxSphereBounds ms = loadMaxSphereBounds(ctx.env.stockRoot.string());
    RA2_REQUIRE(ms.valid);
    RA2_CHECK_NEAR(ms.halfExtentXZ, 1.873f, 0.05f);
    RA2_CHECK_EQ(defaultRumbleClearanceTenthsFromMaxSphere(ms), 19);

    MaxSphereBounds largeMs = ms;
    largeMs.halfExtentXZ = 3.2f;
    RA2_CHECK_EQ(defaultRumbleClearanceTenthsFromMaxSphere(largeMs), 32);

    const std::string compDir = (ctx.env.stockRoot / "Components").string();
    ra2::ComponentCatalog cat;
    RA2_REQUIRE(cat.loadCfz((ctx.env.stockRoot / "Components.cfz").string()));
    const std::string cbFile = cat.canonicalFileFor("Components\\controlboard.txt");
    RA2_REQUIRE(!cbFile.empty());
    const ra2::GmfModel cbMdl = ra2::loadGmfFile(compDir + "/" + cat.modelFor(cbFile));

    ScopedTempDir tmp("max_sphere");
    const auto botPath = tmp / "ms.bot";
    RA2_REQUIRE(ra2::writeBlankBotFile(botPath.string(), "MaxSphereBot"));
    const std::vector<ra2::BotPoint2> sq = {{200, 200}, {800, 200}, {800, 800}, {200, 800}};
    const ra2::BotArmorSpec alum{1, 12.f, 100.f};
    RA2_REQUIRE(ra2::saveBotChassisStructureFile(botPath.string(), sq, sq, 0.55f, alum, 0));
    const ra2::Bot bot = ra2::loadBotFile(botPath.string());
    const ra2::AssembledBot assembled = ra2::assembleBot(bot, cat, compDir);

    // Normal placement at y = 0 inside max_sphere.gmf must pass (even though Box01.minY is +0.023 m).
    const ra2::BotComponent inside = makeChassisPlacement("ControlBoard", cbFile, defaultMountId(cbMdl), {0.f, 0.f, 0.f}, 0.f, 0.f);
    RA2_CHECK(validateComponentPlacement(bot, assembled, inside, cbMdl, cat, false, &ms).valid);

    // Placement outside X (off-chassis mount point) is rejected with kMaxSphereAlertMsg normally,
    // and still rejected under componentFreedom because the mount point is off the chassis.
    const ra2::BotComponent outsideX = makeChassisPlacement("ControlBoard", cbFile, defaultMountId(cbMdl), {3.5f, 0.f, 0.f}, 0.f, 0.f);
    const PlacementValidation vOutX = validateComponentPlacement(bot, assembled, outsideX, cbMdl, cat, false, &ms);
    RA2_CHECK(!vOutX.valid);
    RA2_CHECK_EQ(vOutX.alert, std::string(kMaxSphereAlertMsg));
    const PlacementValidation vOutXFree = validateComponentPlacement(bot, assembled, outsideX, cbMdl, cat, true, &ms);
    RA2_CHECK(!vOutXFree.valid);
    RA2_CHECK_MSG(vOutXFree.alert.find("chassis") != std::string::npos, "Unexpected alert: " << vOutXFree.alert);

    // Mount point inside chassis extending above maxSphere Y is rejected normally, allowed under componentFreedom.
    const ra2::BotComponent outsideY = makeChassisPlacement("ControlBoard", cbFile, defaultMountId(cbMdl), {0.f, 0.f, 0.f}, 3.5f, 0.f);
    const PlacementValidation vOutY = validateComponentPlacement(bot, assembled, outsideY, cbMdl, cat, false, &ms);
    RA2_CHECK(!vOutY.valid);
    RA2_CHECK_EQ(vOutY.alert, std::string(kMaxSphereAlertMsg));
    RA2_CHECK(validateComponentPlacement(bot, assembled, outsideY, cbMdl, cat, true, &ms).valid);

    // Overhanging/wide chassis mount extending past maxSphere X passes under componentFreedom = true.
    ra2::Bot wideBot = bot;
    const std::vector<ra2::BotPoint2> wideSq = {{200, 200}, {2600, 200}, {2600, 800}, {200, 800}};
    wideBot.components[0].bottomPlate = wideSq;
    wideBot.components[0].topPlate = wideSq;
    const ra2::BotComponent wideEdge = makeChassisPlacement("ControlBoard", cbFile, defaultMountId(cbMdl), {3.5f, 0.f, 0.f}, 0.f, 0.f);
    const PlacementValidation vWideNormal = validateComponentPlacement(wideBot, assembled, wideEdge, cbMdl, cat, false, &ms);
    RA2_CHECK(!vWideNormal.valid);
    RA2_CHECK_EQ(vWideNormal.alert, std::string(kMaxSphereAlertMsg));
    RA2_CHECK(validateComponentPlacement(wideBot, assembled, wideEdge, cbMdl, cat, true, &ms).valid);

    ctx.setNote(fmtNote("halfXZ=%.3f rumbleTenths=%d", ms.halfExtentXZ, defaultRumbleClearanceTenthsFromMaxSphere(ms)));
}

RA2_TEST(workshop, catalog_top_level_only_excludes_mesh_subdirs, Unit) {
    ra2::ComponentCatalog cat;
    cat.loadTxtMemory("Components\\sledgehammerblack.txt",
                      "name = Coloured sledgehammers\n"
                      "dir = sledgehammercoloured\n"
                      "model = sledgehammerblack.gmf\n"
                      "type = weapons\n"
                      "base = Weapon\n"
                      "hidden = 2\n"
                      "styles = Black, sledgehammerwhite.txt, White\n");
    cat.loadTxtMemory("Components\\styles\\sledgehammerwhite.txt",
                      "name = Coloured sledgehammers\n"
                      "dir = sledgehammercoloured\n"
                      "model = sledgehammerwhite.gmf\n"
                      "type = weapons\n"
                      "base = Weapon\n");
    cat.loadTxtMemory("Components\\sledgehammercoloured\\sledgehammeraqua.txt",
                      "name = Coloured sledgehammers\n"
                      "dir = sledgehammercoloured\n"
                      "model = sledgehammeraqua.gmf\n"
                      "type = weapons\n"
                      "base = Weapon\n");
    cat.loadTxtMemory("Components\\sledgehammercoloured\\sledgehammerblack.txt",
                      "name = Coloured sledgehammers\n"
                      "dir = sledgehammercoloured\n"
                      "model = sledgehammerblack.gmf\n"
                      "type = weapons\n"
                      "base = Weapon\n");
    cat.loadTxtMemory("Components\\sledgehammercoloured\\sledgehammerwhite.txt",
                      "name = Coloured sledgehammers\n"
                      "dir = sledgehammercoloured\n"
                      "model = sledgehammerwhite.gmf\n"
                      "type = weapons\n"
                      "base = Weapon\n");
    cat.loadTxtMemory("Components\\JDXReplicas\\panzer_part.txt",
                      "name = Panzer Part\n"
                      "dir = jdx\n"
                      "model = panzer.gmf\n"
                      "type = weapons\n"
                      "base = Weapon\n");

    const auto normalWeapons = cat.catalogItemsForCategory(5, false);
    RA2_CHECK_EQ(normalWeapons.size(), size_t{0});

    const auto cb2Weapons = cat.catalogItemsForCategory(5, true);
    RA2_REQUIRE(cb2Weapons.size() == 1);
    RA2_CHECK_EQ(cb2Weapons[0].canonicalFile, std::string("Components\\sledgehammerblack.txt"));
    RA2_CHECK_EQ(cb2Weapons[0].stats->hiddenLevel, 2);
    RA2_REQUIRE(cb2Weapons[0].stats->styleOptions.size() == 2);
    RA2_CHECK_EQ(cb2Weapons[0].stats->styleOptions[1].canonicalFile, std::string("Components\\styles\\sledgehammerwhite.txt"));

    RA2_CHECK(cat.statsFor("Components\\JDXReplicas\\panzer_part.txt") != nullptr);
    RA2_CHECK_EQ(cat.modelFor("Components\\JDXReplicas\\panzer_part.txt"), std::string("jdx/panzer.gmf"));
}

RA2_TEST(workshop, retail_directional_attach_rules_and_freedom_override, StockAssets) {
    using namespace ra2::placer;
    RA2_SKIP_IF(!ctx.env.hasStock(), "Stock assets not found");

    // 1. Strictly directional Male (_M) -> Female (_F) rules (FUN_0045c4c0), overridden by componentFreedom.
    RA2_CHECK(attachPointsCompatible(kAttachGenericM, kAttachGenericF, false));
    RA2_CHECK(!attachPointsCompatible(kAttachGenericF, kAttachGenericM, false));
    RA2_CHECK(attachPointsCompatible(kAttachAxleM, kAttachAxleF, false));
    RA2_CHECK(!attachPointsCompatible(kAttachAxleF, kAttachAxleM, false));
    RA2_CHECK(!attachPointsCompatible(kAttachGenericM, kAttachAxleF, false));
    RA2_CHECK(!attachPointsCompatible(kAttachAxleM, kAttachGenericF, false));
    RA2_CHECK(!canAttachToChassis(kAttachAxleF, false));

    RA2_CHECK(attachPointsCompatible(kAttachGenericM, kAttachGenericF, true));
    RA2_CHECK(attachPointsCompatible(kAttachGenericF, kAttachGenericM, true));
    RA2_CHECK(attachPointsCompatible(kAttachAxleM, kAttachAxleF, true));
    RA2_CHECK(attachPointsCompatible(kAttachAxleF, kAttachAxleM, true));
    RA2_CHECK(attachPointsCompatible(kAttachGenericM, kAttachAxleF, true));
    RA2_CHECK(attachPointsCompatible(kAttachAxleM, kAttachGenericF, true));
    RA2_CHECK(canAttachToChassis(kAttachAxleF, true));

    // 2. Preview mount selector excludes pure male points normally (FUN_0042e650), includes them under freedom.
    RA2_CHECK(!isSelectableChildMount(kAttachGenericM, false));
    RA2_CHECK(!isSelectableChildMount(kAttachAxleM, false));
    RA2_CHECK(isSelectableChildMount(kAttachBaseF, false));
    RA2_CHECK(isSelectableChildMount(kAttachGenericF, false));
    RA2_CHECK(isSelectableChildMount(kAttachAxleF, false));
    RA2_CHECK(isSelectableChildMount(kAttachGenericM, true));
    RA2_CHECK(isSelectableChildMount(kAttachAxleM, true));

    // 3. Stock assets check: Z-Tek SpinMotor (Axle_M) accepts Wheel (Axle_F), rejects pure Axle_M or Generic_F
    //    unless componentFreedom = true.
    const std::string compDir = (ctx.env.stockRoot / "Components").string();
    ra2::ComponentCatalog cat;
    RA2_REQUIRE(cat.loadCfz((ctx.env.stockRoot / "Components.cfz").string()));
    const std::string ztekFile = cat.canonicalFileFor("Components\\ztek1.txt");
    const std::string bladeFile = cat.canonicalFileFor("Components\\blade1.txt");
    RA2_REQUIRE(!ztekFile.empty() && !bladeFile.empty());
    const ra2::GmfModel ztekMdl = ra2::loadGmfFile(compDir + "/" + cat.modelFor(ztekFile));
    const ra2::GmfModel bladeMdl = ra2::loadGmfFile(compDir + "/" + cat.modelFor(bladeFile));

    const auto selNormal = listSelectableAttachPoints(ztekMdl, false);
    const auto selFree = listSelectableAttachPoints(ztekMdl, true);
    RA2_CHECK(selFree.size() >= selNormal.size());
    for (const auto& ap : selNormal) {
        RA2_CHECK(isSelectableChildMount(ap.flags, false));
    }

    int ztekAxleM = -1;
    for (const auto& ap : listAttachPoints(ztekMdl)) {
        if (ap.flags & kAttachAxleM) { ztekAxleM = ap.id; break; }
    }
    int bladeGenF = -1;
    for (const auto& ap : listAttachPoints(bladeMdl)) {
        if (ap.flags & kAttachGenericF) { bladeGenF = ap.id; break; }
    }
    RA2_REQUIRE(ztekAxleM >= 0 && bladeGenF >= 0);

    ScopedTempDir tmp("attach_rules");
    const auto botPath = tmp / "ar.bot";
    RA2_REQUIRE(ra2::writeBlankBotFile(botPath.string(), "AttachRulesBot"));
    const std::vector<ra2::BotPoint2> sq = {{200, 200}, {800, 200}, {800, 800}, {200, 800}};
    const ra2::BotArmorSpec alum{1, 12.f, 100.f};
    RA2_REQUIRE(ra2::saveBotChassisStructureFile(botPath.string(), sq, sq, 0.55f, alum, 0));
    ra2::Bot bot = ra2::loadBotFile(botPath.string());
    bot.components.push_back(makeChassisPlacement("SpinMotor", ztekFile, defaultMountId(ztekMdl), {0.f, 0.f, 0.f}, 0.f, 0.f));
    const ra2::AssembledBot asmBot = ra2::assembleBot(bot, cat, compDir);

    const auto slotsAxleF = findCompatibleHostSlots(bot, asmBot, kAttachAxleF, false);
    RA2_CHECK(!slotsAxleF.empty());
    const auto slotsPureMNormal = findCompatibleHostSlots(bot, asmBot, kAttachAxleM, false);
    const auto slotsPureMFree = findCompatibleHostSlots(bot, asmBot, kAttachAxleM, true);
    RA2_CHECK_EQ(slotsPureMNormal.size(), size_t{0});
    RA2_CHECK(!slotsPureMFree.empty());

    // Attaching blade (Generic_F) onto SpinMotor Axle_M must fail normally, pass under freedom.
    const auto badChild = makeAttachedPlacement("Weapon", bladeFile, 1, ztekAxleM, bladeGenF, 0.f);
    RA2_CHECK(!validateComponentPlacement(bot, asmBot, badChild, bladeMdl, cat, false).valid);
    RA2_CHECK(validateComponentPlacement(bot, asmBot, badChild, bladeMdl, cat, true).valid);
}

RA2_TEST(workshop, cross_tab_live_preview_placement, StockAssets) {
    using namespace ra2::placer;
    RA2_SKIP_IF(!ctx.env.hasStock(), "Stock assets not found");
    const std::string compDir = (ctx.env.stockRoot / "Components").string();
    ra2::ComponentCatalog cat;
    RA2_REQUIRE(cat.loadCfz((ctx.env.stockRoot / "Components.cfz").string()));
    const std::string cbFile = cat.canonicalFileFor("Components\\controlboard.txt");
    const std::string ztekFile = cat.canonicalFileFor("Components\\ztek1.txt");
    const std::string discFile = cat.canonicalFileFor("Components\\disc1.txt");
    const std::string bladeFile = cat.canonicalFileFor("Components\\blade1.txt");
    RA2_REQUIRE(!cbFile.empty() && !ztekFile.empty() && !discFile.empty() && !bladeFile.empty());

    const ra2::GmfModel cbMdl = ra2::loadGmfFile(compDir + "/" + cat.modelFor(cbFile));
    const ra2::GmfModel ztekMdl = ra2::loadGmfFile(compDir + "/" + cat.modelFor(ztekFile));
    const ra2::GmfModel discMdl = ra2::loadGmfFile(compDir + "/" + cat.modelFor(discFile));
    const ra2::GmfModel bladeMdl = ra2::loadGmfFile(compDir + "/" + cat.modelFor(bladeFile));

    int ztekAxleM = -1;
    for (const auto& ap : listAttachPoints(ztekMdl)) {
        if (ap.flags & kAttachAxleM) { ztekAxleM = ap.id; break; }
    }
    int discAxleF = -1;
    for (const auto& ap : listAttachPoints(discMdl)) {
        if (ap.flags & kAttachAxleF) { discAxleF = ap.id; break; }
    }
    int bladeGenF = -1;
    for (const auto& ap : listAttachPoints(bladeMdl)) {
        if (ap.flags & kAttachGenericF) { bladeGenF = ap.id; break; }
    }
    RA2_REQUIRE(ztekAxleM >= 0 && discAxleF >= 0 && bladeGenF >= 0);

    ScopedTempDir tmp("cross_tab_live");
    const auto botPath = tmp / "ct.bot";
    RA2_REQUIRE(ra2::writeBlankBotFile(botPath.string(), "CrossTabBot"));
    const std::vector<ra2::BotPoint2> sq = {{200, 200}, {800, 200}, {800, 800}, {200, 800}};
    const ra2::BotArmorSpec alum{1, 12.f, 100.f};
    RA2_REQUIRE(ra2::saveBotChassisStructureFile(botPath.string(), sq, sq, 0.55f, alum, 0));
    ra2::Bot bot = ra2::loadBotFile(botPath.string());
    bot.components.push_back(makeChassisPlacement("ControlBoard", cbFile, defaultMountId(cbMdl), {-0.35f, 0.f, -0.35f}, 0.f, 0.f));
    bot.components.push_back(makeChassisPlacement("SpinMotor", ztekFile, defaultMountId(ztekMdl), {0.f, 0.f, 0.45f}, 0.f, 0.f));
    const int motorIdx = 2;
    bot.components.push_back(makeAttachedPlacement("Component", discFile, motorIdx, ztekAxleM, discAxleF, 0.f));
    const int discIdx = 3;

    // Wire motor to a Switch control.
    ra2::BotControl sw;
    sw.name = "Spin";
    sw.kind[0] = 0; sw.kind[1] = 0; sw.kind[2] = ra2::wiring::kCtrlSwitch;
    sw.keys.push_back(57);  // DIK_SPACE
    bot.controls.push_back(sw);
    ra2::BotLink lk;
    lk.component = motorIdx; lk.function = "Spin Clockwise"; lk.control = 0; lk.axis = 0; lk.invert = 0;
    bot.links.push_back(lk);

    const ra2::AssembledBot restAsm = ra2::assembleBot(bot, cat, compDir);
    const auto restSlots = findCompatibleHostSlots(bot, restAsm, kAttachGenericF, false);
    RA2_REQUIRE(!restSlots.empty());

    // Spin motor in WiringPreviewPose until rotated ~180 deg (or at least > 2.5 rad).
    ra2::wiring::WiringPreviewPose pose;
    std::map<int, float> sigs;
    sigs[ra2::wiring::controlSignalKey(0, 0)] = 1.f;
    for (int step = 0; step < 300; ++step) {
        pose.step(bot, restAsm, cat, sigs, 1.f / 60.f);
        if (std::fabs(pose.angle[motorIdx]) >= 2.8f) break;
    }
    RA2_REQUIRE(std::fabs(pose.angle[motorIdx]) >= 2.5f);

    std::vector<ra2::Mat4> bDelta, mDelta;
    std::vector<std::vector<ra2::Mat4>> hDelta;
    pose.computePartDeltas(bot, restAsm, cat, bDelta, mDelta, hDelta);
    const ra2::AssembledBot liveAsm = ra2::wiring::buildLivePreviewAssembled(bot, restAsm, cat, bDelta, mDelta, hDelta);
    const auto liveSlots = findCompatibleHostSlots(bot, liveAsm, kAttachGenericF, false);
    RA2_REQUIRE_EQ(liveSlots.size(), restSlots.size());

    // Confirm disc's rim attach point actually moved significantly in liveAsm.
    float maxMove = 0.f;
    int testSlot = -1;
    for (const auto& rs : restSlots) {
        if (rs.parentComp != discIdx) continue;
        for (const auto& ls : liveSlots) {
            if (ls.parentComp == rs.parentComp && ls.parentMount == rs.parentMount) {
                const float d = std::sqrt(
                    (ls.worldPos.x - rs.worldPos.x) * (ls.worldPos.x - rs.worldPos.x) +
                    (ls.worldPos.y - rs.worldPos.y) * (ls.worldPos.y - rs.worldPos.y) +
                    (ls.worldPos.z - rs.worldPos.z) * (ls.worldPos.z - rs.worldPos.z));
                if (d > maxMove) { maxMove = d; testSlot = rs.parentMount; }
            }
        }
    }
    RA2_CHECK(maxMove > 0.15f);
    RA2_REQUIRE(testSlot >= 0);

    // Reprepare preserving pose keeps motor angle; reset snaps it back to 0.
    const float savedAngle = pose.angle[motorIdx];
    const auto wpn = makeAttachedPlacement("Weapon", bladeFile, discIdx, testSlot, bladeGenF, 0.f);
    bot.components.push_back(wpn);
    const ra2::AssembledBot newRestAsm = ra2::assembleBot(bot, cat, compDir);
    pose.repreparePreservingPose(bot, newRestAsm, cat);
    RA2_CHECK_NEAR(pose.angle[motorIdx], savedAngle, 1e-4f);
    pose.reset();
    RA2_CHECK_EQ(pose.angle.size(), size_t{0});
    ctx.setNote(fmtNote("angle=%.2f maxMove=%.3f", savedAngle, maxMove));
}
