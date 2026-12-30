#include "test_harness.hpp"

#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstdint>
#include <filesystem>
#include <string>
#include <vector>

#include "chassis_decals.hpp"
#include "chassis_deform.hpp"
#include "particles.hpp"
#include "formats/bot.hpp"
#include "formats/cfz.hpp"
#include "formats/gib.hpp"
#include "formats/gmf.hpp"
#include "game/combat.hpp"
#include "scene/bot_assembly.hpp"
#include "sim/physics_world.hpp"

using namespace ra2::sim;
using ra2::test::fmtNote;

RA2_TEST(combat, mass_calibration_impact, Unit) {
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

    RA2_CHECK_NEAR(joltM1, 30.f, 0.2f);
    RA2_CHECK_NEAR(ra2M1, 10.f, 0.01f);
    RA2_CHECK(attrOk);
    RA2_CHECK_GT(vDyn, 9.5f);
    RA2_CHECK_LT(vDyn, 10.5f);
    RA2_CHECK_NEAR(jDyn, expectedDynJ, expectedDynJ * 0.08f);
    RA2_CHECK_GT(vStat, 9.5f);
    RA2_CHECK_LT(vStat, 10.5f);
    RA2_CHECK_NEAR(jStat, expectedStatJ, expectedStatJ * 0.08f);
    ctx.setNote(fmtNote("ra2M=%.1f joltM=%.1f J=%.2f/%.2f", ra2M1, joltM1, jDyn, jStat));
}

RA2_TEST(combat, contact_spam_filter, Unit) {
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

    RA2_CHECK_GE(dropInitial, 1);
    RA2_CHECK_LE(dropInitial, 8);
    RA2_CHECK_EQ(dropSettled, 0);
    RA2_CHECK_GE(grindCount, 20);
    RA2_CHECK_LE(grindCount, 32);
    RA2_CHECK_GE(minStepDelta, static_cast<std::uint64_t>(4));
    ctx.setNote(fmtNote("drop=%d/%d grind=%d minDelta=%llu",
                        dropInitial, dropSettled, grindCount, static_cast<unsigned long long>(minStepDelta)));
}

RA2_TEST(combat, weapon_frequency_and_body_pair_cooldown, Unit) {
    // 1. ComponentCatalog parses Weapon .txt `frequency =` (Hz, default 1.0).
    ra2::ComponentCatalog cat;
    cat.loadTxtMemory("Components\\test_saw.txt", "base = Weapon\nfrequency = 5\n");
    cat.loadTxtMemory("Components\\test_razer.txt", "base = Weapon\nfrequency = 4\n");
    cat.loadTxtMemory("Components\\test_tdd.txt", "base = Weapon\nfrequency = 20\n");
    cat.loadTxtMemory("Components\\test_axe.txt", "base = Weapon\n");
    const auto* saw = cat.statsFor("Components\\test_saw.txt");
    const auto* raz = cat.statsFor("Components\\test_razer.txt");
    const auto* tdd = cat.statsFor("Components\\test_tdd.txt");
    const auto* axe = cat.statsFor("Components\\test_axe.txt");
    RA2_REQUIRE(saw && raz && tdd && axe);
    RA2_CHECK_NEAR(saw->hitFrequency, 5.f, 0.01f);
    RA2_CHECK_NEAR(raz->hitFrequency, 4.f, 0.01f);
    RA2_CHECK_NEAR(tdd->hitFrequency, 20.f, 0.01f);
    RA2_CHECK_NEAR(axe->hitFrequency, 1.f, 0.01f);

    if (std::filesystem::is_regular_file(ctx.env.repoRoot / "Robot Arena 2 v1.4 2022 - Stock" / "Components.cfz")) {
        ra2::ComponentCatalog stockCat;
        if (stockCat.loadCfz((ctx.env.repoRoot / "Robot Arena 2 v1.4 2022 - Stock" / "Components.cfz").string())) {
            const auto* ssaw = stockCat.statsFor("Components\\sawblade1.txt");
            const auto* saxe = stockCat.statsFor("Components\\battleaxe1.txt");
            if (ssaw) RA2_CHECK_NEAR(ssaw->hitFrequency, 5.f, 0.01f);
            if (saxe) RA2_CHECK_NEAR(saxe->hitFrequency, 1.f, 0.01f);
        }
    }

    auto makeBox = [](float hx, float hy, float hz, float ox, float oy, float mass, int compIdx,
                      float freq, bool isWep, float dmgScale = -1.f, float piercing = 0.f, float concussion = 1.f) {
        PhysicsWorld::HullPart p;
        p.mass = mass;
        p.friction = 0.2f;
        p.compIndex = compIdx;
        p.hitFrequency = freq;
        p.isWeapon = isWep;
        p.combatDamageScale = dmgScale;
        p.combatPiercing = piercing;
        p.combatConcussion = concussion;
        p.xyz = {
            ox - hx, oy - hy, -hz,   ox + hx, oy - hy, -hz,   ox + hx, oy + hy, -hz,  ox - hx, oy + hy, -hz,
            ox - hx, oy - hy,  hz,   ox + hx, oy - hy,  hz,   ox + hx, oy + hy,  hz,  ox - hx, oy + hy,  hz,
        };
        return p;
    };

    auto runPress = [&](const std::vector<PhysicsWorld::HullPart>& partsA, float freqB, bool wepB, int steps,
                        int& outTotalHits, std::uint64_t& outMinDelta) {
        PhysicsWorld w;
        w.setGravity({0.f, 0.f, 0.f});
        const BodyId a = w.addDynamicCompound(partsA, {0.f, 0.5f, 0.f}, 1.f, 0, 0);
        const BodyId b = w.addDynamicCompound({makeBox(0.5f, 1.5f, 1.5f, 0.f, 0.f, 20.f, 0, freqB, wepB)},
                                              {0.98f, 0.5f, 0.f}, 1.f, 1, 0);
        for (int i = 0; i < steps; ++i) {
            w.setLinearVelocity(a, {1.0f, 0.f, 0.f});
            w.setLinearVelocity(b, {-1.0f, 0.f, 0.f});
            w.advance(1.f / 240.f);
        }
        const auto imps = w.drainImpacts();
        outTotalHits = 0;
        outMinDelta = 9999;
        std::uint64_t lastStep = 0;
        bool hasAny = false;
        for (const auto& ev : imps) {
            RA2_CHECK(!ev.unidirectional);
            if ((ev.botA == 0 && ev.botB == 1) || (ev.botA == 1 && ev.botB == 0)) {
                ++outTotalHits;
                if (hasAny && ev.step >= lastStep) outMinDelta = std::min(outMinDelta, ev.step - lastStep);
                lastStep = ev.step;
                hasAny = true;
            }
        }
    };

    // 2. Multi-hull single component (3 overlapping hulls, same compIdx=0, 1 Hz) vs 1 Hz target over 1 s:
    //    Retail 0x0052d4f0 OR-gate + 0x0045ad10 bidir: A timer + B timer = 2 Hz (NOT 3x multiplied!).
    int h11 = 0, hMulti = 0, h51 = 0, h55 = 0;
    std::uint64_t d11 = 0, dMulti = 0, d51 = 0, d55 = 0;
    {
        std::vector<PhysicsWorld::HullPart> sameComp;
        for (int k = 0; k < 3; ++k) sameComp.push_back(makeBox(0.5f, 0.4f, 0.5f, 0.f, (k - 1) * 0.6f, 20.f / 3.f, 0, 1.f, false));
        runPress(sameComp, 1.f, false, 240, h11, d11);
    }
    // 3. Multi-component body (3 distinct components compIdx=0,1,2, 1 Hz) vs 1 Hz target over 1 s:
    //    3 distinct A timers + 1 B timer >= 4 hits.
    {
        std::vector<PhysicsWorld::HullPart> distinctComps;
        for (int k = 0; k < 3; ++k) distinctComps.push_back(makeBox(0.5f, 0.35f, 0.5f, 0.f, (k - 1) * 0.85f, 20.f / 3.f, k, 1.f, false));
        runPress(distinctComps, 1.f, false, 240, hMulti, dMulti);
    }
    // 4. Asymmetric 5 Hz weapon vs 1 Hz chassis over 1 s: 5 + 1 = 6 Hz (6..8 hits).
    runPress({makeBox(0.5f, 0.5f, 0.5f, 0.f, 0.f, 20.f, 0, 5.f, true)}, 1.f, false, 240, h51, d51);
    // 5. Symmetric 5 Hz vs 5 Hz over 1 s: 5 + 5 = 10 Hz (10..12 hits).
    runPress({makeBox(0.5f, 0.5f, 0.5f, 0.f, 0.f, 20.f, 0, 5.f, true)}, 5.f, true, 240, h55, d55);

    RA2_CHECK_GE(h11, 2);
    RA2_CHECK_LE(h11, 3);
    RA2_CHECK_GE(hMulti, 4);
    RA2_CHECK_GE(h51, 6);
    RA2_CHECK_LE(h51, 8);
    RA2_CHECK_GE(h55, 10);
    RA2_CHECK_LE(h55, 12);

    // 6. Sub-10 graze non-lockout: a 1 Hz weapon grazing lightly (< 10 dmg) must NOT consume its 1.0 s timer.
    bool grazeSuppressed = true;
    bool heavyLanded = false;
    float heavySpeed = 0.f;
    {
        PhysicsWorld w;
        w.setGravity({0.f, 0.f, 0.f});
        const BodyId a = w.addDynamicCompound({makeBox(0.5f, 0.5f, 0.5f, 0.f, 0.f, 50.f, 0, 1.f, true, 0.8f, 0.f, 3.f)},
                                              {0.f, 0.5f, 0.f}, 1.f, 0, 0, 50.f);
        const BodyId b = w.addDynamicCompound({makeBox(0.5f, 0.5f, 0.5f, 0.f, 0.f, 50.f, 0, 1.f, false, 0.1f, 0.f, 1.f)},
                                              {0.99f, 0.5f, 0.f}, 1.f, 1, 0, 50.f);
        // Light graze (0.08 m/s -> J ~= 1.0, maxDmg ~= 2.4 < 10.0)
        w.setLinearVelocity(a, {0.08f, 0.f, 0.f});
        w.setLinearVelocity(b, {0.f, 0.f, 0.f});
        for (int i = 0; i < 4; ++i) w.advance(1.f / 240.f);
        grazeSuppressed = true;
        for (const auto& ev : w.drainImpacts()) {
            if ((ev.botA == 0 && ev.botB == 1) || (ev.botA == 1 && ev.botB == 0)) grazeSuppressed = false;
        }
        // Heavy strike 10 steps later (15 m/s) must still land immediately.
        w.setLinearVelocity(a, {15.f, 0.f, 0.f});
        for (int i = 0; i < 12; ++i) w.advance(1.f / 240.f);
        for (const auto& ev : w.drainImpacts()) {
            if (((ev.botA == 0 && ev.botB == 1) || (ev.botA == 1 && ev.botB == 0)) && ev.closingSpeed >= 10.f) {
                heavyLanded = true;
                heavySpeed = ev.closingSpeed;
            }
        }
    }
    RA2_CHECK(grazeSuppressed);
    RA2_CHECK(heavyLanded);

    // 7. Judge single-target throttle: single 1 Hz weapon pressing into single 1 Hz chassis for 0.5 s (120 steps) -> <= 2 hits (>= 4 steps apart).
    int judgeHits = 0;
    std::uint64_t jd = 0;
    runPress({makeBox(0.5f, 0.5f, 0.5f, 0.f, 0.f, 20.f, 0, 1.f, true, 0.8f, 0.f, 3.f)},
             1.f, false, 120, judgeHits, jd);
    RA2_CHECK_GE(judgeHits, 1);
    RA2_CHECK_LE(judgeHits, 2);
    if (judgeHits > 1) RA2_CHECK_GE(jd, static_cast<std::uint64_t>(4));

    ctx.setNote(fmtNote("1v1=%d multi=%d 5v1=%d 5v5=%d graze=%d->%.1f judge=%d(d=%llu)",
                        h11, hMulti, h51, h55,
                        grazeSuppressed ? 1 : 0, heavySpeed,
                        judgeHits, static_cast<unsigned long long>(jd)));
}

RA2_TEST(combat, virtual_60hz_bite_punch_through, Unit) {
    auto mkHull = [](float x0, float x1, float hy, float hz, float mass, int compIdx,
                     float freq, bool isWep, float dmgScale, float piercing, float concussion, bool isInternal = false) {
        PhysicsWorld::HullPart p;
        p.mass = mass;
        p.friction = 0.2f;
        p.compIndex = compIdx;
        p.hitFrequency = freq;
        p.isWeapon = isWep;
        p.combatDamageScale = dmgScale;
        p.combatPiercing = piercing;
        p.combatConcussion = concussion;
        p.isInternal = isInternal;
        p.xyz = {
            x0, -hy, -hz,   x1, -hy, -hz,   x1,  hy, -hz,   x0,  hy, -hz,
            x0, -hy,  hz,   x1, -hy,  hz,   x1,  hy,  hz,   x0,  hy,  hz,
        };
        return p;
    };

    auto runStrike = [&](float speed, int steps, bool& hitSkirt, bool& hitTooth, bool& hitInternal, bool& hitChassis,
                         float& skirtSpd, float& toothSpd, float& chSpd, int& totalToothHits) {
        PhysicsWorld w;
        w.setGravity({0.f, 0.f, 0.f});
        // Bot 0: hammerhead weapon (dmgScale=0.8, P=0, C=3) moving +X toward Bot 1.
        const BodyId atk = w.addDynamicCompound(
            {mkHull(-0.20f, 0.20f, 0.25f, 0.25f, 70.f, 1, 1.f, true, 0.8f, 0.f, 3.f, false)},
            {-0.22f, 0.5f, 0.f}, 1.f, 0, 0, 70.f);
        // Bot 1: thin 2 cm outer skirt (c10) at [0.00, 0.02], external tooth (c11) at [0.06, 0.10],
        // internal motor (c2, isInternal=true) at [0.10, 0.14], chassis (c0) at [0.14, 0.40].
        const BodyId tgt = w.addDynamicCompound(
            {
                mkHull(0.00f, 0.02f, 0.40f, 0.40f, 10.f, 10, 1.f, false, 0.1f, 0.f, 1.f, false),
                mkHull(0.06f, 0.10f, 0.35f, 0.35f,  5.f, 11, 1.f, false, 0.1f, 0.f, 1.f, false),
                mkHull(0.10f, 0.14f, 0.30f, 0.30f, 15.f,  2, 1.f, false, 0.1f, 0.f, 1.f, true),
                mkHull(0.14f, 0.40f, 0.45f, 0.45f, 50.f,  0, 1.f, false, 0.1f, 0.f, 1.f, false),
            },
            {0.0f, 0.5f, 0.f}, 1.f, 1, 0, 80.f);
        (void)tgt;
        hitSkirt = hitTooth = hitInternal = hitChassis = false;
        skirtSpd = toothSpd = chSpd = 0.f;
        totalToothHits = 0;
        for (int i = 0; i < steps; ++i) {
            w.setLinearVelocity(atk, {speed, 0.f, 0.f});
            w.advance(PhysicsWorld::kStep);
        }
        for (const auto& ev : w.drainImpacts()) {
            const bool aIsAtk = (ev.botA == 0 && ev.botB == 1);
            const bool bIsAtk = (!ev.unidirectional && ev.botB == 0 && ev.botA == 1);
            if (!aIsAtk && !bIsAtk) continue;
            const int tc = aIsAtk ? ev.compB : ev.compA;
            if (tc == 10) { hitSkirt = true; skirtSpd = std::max(skirtSpd, ev.closingSpeed); }
            if (tc == 11) { hitTooth = true; ++totalToothHits; toothSpd = std::max(toothSpd, ev.closingSpeed); }
            if (tc == 2)  { hitInternal = true; }
            if (tc == 0)  { hitChassis = true; chSpd = std::max(chSpd, ev.closingSpeed); }
        }
    };

    // 1. Fast strike (15 m/s -> dBite = 18.75 cm) punches past 2 cm skirt into tooth, skipping internal c2 & chassis c0.
    bool fSkirt = false, fTooth = false, fInt = false, fCh = false;
    float fSkSpd = 0.f, fToSpd = 0.f, fChSpd = 0.f;
    int fToothHits = 0;
    runStrike(15.f, 12, fSkirt, fTooth, fInt, fCh, fSkSpd, fToSpd, fChSpd, fToothHits);
    RA2_CHECK(fSkirt);
    RA2_CHECK(fTooth);
    RA2_CHECK(!fCh);
    RA2_CHECK(!fInt);
    RA2_CHECK_LT(fToSpd, fSkSpd);

    // 2. Repeated high-speed contact over 0.5 s (120 steps): recessed tooth respects its 1.0 s cooldown (<= 1 bite hit).
    bool rSkirt = false, rTooth = false, rInt = false, rCh = false;
    float rSkSpd = 0.f, rToSpd = 0.f, rChSpd = 0.f;
    int rToothHits = 0;
    runStrike(15.f, 120, rSkirt, rTooth, rInt, rCh, rSkSpd, rToSpd, rChSpd, rToothHits);
    RA2_CHECK_EQ(rToothHits, 1);

    // 3. Slow bump (1.5 m/s < 3.0 m/s): no virtual bite into recessed tooth, internal, or chassis.
    bool sSkirt = false, sTooth = false, sInt = false, sCh = false;
    float sSkSpd = 0.f, sToSpd = 0.f, sChSpd = 0.f;
    int sToothHits = 0;
    runStrike(1.5f, 8, sSkirt, sTooth, sInt, sCh, sSkSpd, sToSpd, sChSpd, sToothHits);
    RA2_CHECK(sSkirt);
    RA2_CHECK(!sTooth);
    RA2_CHECK(!sInt);
    RA2_CHECK(!sCh);

    ctx.setNote(fmtNote("fast(sk=%.1f to=%.1f ch=%d int=%d) repTooth=%d slow(to=%d ch=%d)",
                        fSkSpd, fToSpd, fCh ? 1 : 0, fInt ? 1 : 0, rToothHits, sTooth ? 1 : 0, sCh ? 1 : 0));
}

RA2_TEST(combat, chassis_armor_area, Unit) {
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
    RA2_REQUIRE(!b.components.empty());
    const auto& ch = b.components[0];
    const float expectedArea = 2.f * (2.2f * 2.2f) + 4.f * (2.2f * 1.0f);
    const float mass = ch.armorWeight * ch.surfaceArea;
    const int maxHp = static_cast<int>(ch.armorStrength * ch.surfaceArea);

    RA2_CHECK_EQ(ch.armorId, 3);
    RA2_CHECK_NEAR(ch.armorWeight, 16.f, 1e-4f);
    RA2_CHECK_NEAR(ch.armorStrength, 300.f, 1e-4f);
    RA2_CHECK_NEAR(ch.surfaceArea, expectedArea, 1e-3f);
    RA2_CHECK_NEAR(mass, 16.f * expectedArea, 0.05f);
    RA2_CHECK_LE(std::abs(maxHp - static_cast<int>(300.f * expectedArea)), 1);
    ctx.setNote(fmtNote("area=%.2f mass=%.1f maxHp=%d", ch.surfaceArea, mass, maxHp));
}

RA2_TEST(combat, cfz_and_combat_stats, Unit) {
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
    RA2_REQUIRE(ch && pl && wh && bd);
    RA2_CHECK_EQ(cat.modelFor("Components\\child_axe.txt"), std::string("axe/axe.gmf"));
    RA2_CHECK_EQ(ch->base, std::string("Weapon"));
    RA2_CHECK_EQ(ch->category, 5);
    RA2_CHECK_NEAR(ch->damageScale, 0.8f, 1e-4f);
    RA2_CHECK_NEAR(ch->piercing, 0.4f, 1e-4f);
    RA2_CHECK_NEAR(ch->concussion, 0.9f, 1e-4f);
    RA2_CHECK_NEAR(ch->hitpoints, 1500.f, 1e-3f);
    RA2_CHECK(!ch->normalBothSides);
    RA2_CHECK_EQ(ch->edgeNormals.size(), size_t{2});
    RA2_CHECK(pl->material == ra2::MaterialKind::Metal);
    RA2_CHECK_NEAR(pl->damageScale, 0.4f, 1e-4f);
    RA2_CHECK_NEAR(pl->fracture, 40.f, 1e-3f);
    RA2_CHECK(wh->material == ra2::MaterialKind::Rubber);
    RA2_CHECK_NEAR(wh->damageScale, 0.0f, 1e-4f);
    RA2_CHECK_EQ(bd->category, 1);
    RA2_CHECK(!bd->damageable);
    RA2_CHECK_NEAR(bd->hitpoints, 400.f, 1e-3f);
    RA2_CHECK_NEAR(bd->fracture, 0.f, 1e-4f);
}

RA2_TEST(integration, cfz_archives, StockAssets) {
    namespace fs = std::filesystem;
    RA2_SKIP_IF(!ctx.env.hasStock(), "Stock Components.cfz not found");

    const fs::path stockCfz = ctx.env.stockRoot / "Components.cfz";
    const auto entries = ra2::loadCfzFile(stockCfz.string());
    RA2_CHECK_GE(static_cast<int>(entries.size()), 135);

    ra2::ComponentCatalog stockCat;
    RA2_REQUIRE(stockCat.loadCfz(stockCfz.string()));
    const auto* axe = stockCat.statsFor("Components\\axe.txt");
    const auto* ram = stockCat.statsFor("Components\\ramplate1.txt");
    const auto* cb = stockCat.statsFor("Components\\controlboard.txt");
    const auto* saw2 = stockCat.statsFor("Components\\styles\\sawblade2.txt");
    const auto* rt1 = stockCat.statsFor("Components\\razortip1.txt");
    RA2_REQUIRE(axe && ram && cb && saw2 && rt1);
    RA2_CHECK_EQ(axe->base, std::string("Weapon"));
    RA2_CHECK_NEAR(axe->damageScale, 0.8f, 1e-4f);
    RA2_CHECK(!axe->normalBothSides);
    RA2_CHECK_EQ(axe->edgeNormals.size(), size_t{1});
    RA2_CHECK_EQ(axe->decalFile, std::string("single_slash.tga"));
    RA2_CHECK_NEAR(ram->damageScale, 0.4f, 1e-4f);
    RA2_CHECK_NEAR(ram->fracture, 40.f, 1e-3f);
    RA2_CHECK(!cb->damageable);
    RA2_CHECK_EQ(cb->category, 1);
    RA2_CHECK_NEAR(saw2->massOverride, 18.f, 1e-3f);
    RA2_CHECK_NEAR(rt1->hitpoints, 500.f, 1e-3f);
    RA2_CHECK_EQ(stockCat.modelFor("Components\\Styles\\sawblade2.txt"), std::string("sawblade/sawblade2.gmf"));

    bool dslChecked = false;
    std::error_code ec;
    if (ctx.env.hasDsl() && fs::exists(ctx.env.dslRoot / "Components.cfz", ec)) {
        dslChecked = true;
        ra2::ComponentCatalog dslCat;
        RA2_REQUIRE(dslCat.loadCfz((ctx.env.dslRoot / "Components.cfz").string()));
        dslCat.loadStatsDir((ctx.env.dslRoot / "Components").string());
        const auto* night = dslCat.statsFor("Components\\Nightmare.txt");
        const auto* etek = dslCat.statsFor("Components\\etek.txt");
        const auto* z2 = dslCat.statsFor("Components\\styles\\ztek2.txt");
        RA2_REQUIRE(night && etek && z2);
        RA2_CHECK(!dslCat.modelFor("Components\\Nightmare.txt").empty());
        RA2_CHECK_NEAR(etek->massOverride, 50.f, 1e-3f);
        RA2_CHECK_EQ(z2->base, std::string("SpinMotor"));
        RA2_CHECK_EQ(dslCat.masterFor("Components\\styles\\ztek2.txt"), std::string("etek"));
    }
    ctx.setNote(fmtNote("stockEntries=%zu dsl=%s", entries.size(), dslChecked ? "ok" : "skip"));
}

RA2_TEST(combat, damage_pipeline, Unit) {
    using namespace ra2::combat;
    const float qId[4] = {0.f, 0.f, 0.f, 1.f};
    const float s45 = std::sqrt(0.5f);
    const float qYaw90[4] = {0.f, s45, 0.f, s45};

    AttackerSpec wep; wep.material = ra2::MaterialKind::Metal; wep.damageScale = 0.8f; wep.piercing = 1.f; wep.concussion = 0.5f;
    AttackerSpec ram; ram.material = ra2::MaterialKind::Metal; ram.damageScale = 0.4f; ram.piercing = 0.f; ram.concussion = 1.f;
    AttackerSpec met; met.material = ra2::MaterialKind::Metal; met.damageScale = 0.1f; met.piercing = 0.f; met.concussion = 1.f;
    AttackerSpec rub; rub.material = ra2::MaterialKind::Rubber; rub.damageScale = 0.f; rub.piercing = 0.f; rub.concussion = 1.f;
    AttackerSpec arena = AttackerSpec::arenium();

    RA2_CHECK_NEAR(computeImpactDamage(wep, ra2::MaterialKind::Metal, 10.f, 50.f, {1, 0, 0}, qId), 100.f, 1e-3f);
    RA2_CHECK_NEAR(computeImpactDamage(ram, ra2::MaterialKind::Metal, 10.f, 50.f, {1, 0, 0}, qId), 20.f, 1e-3f);
    RA2_CHECK_NEAR(computeImpactDamage(met, ra2::MaterialKind::Metal, 10.f, 50.f, {1, 0, 0}, qId), 5.f, 1e-3f);
    RA2_CHECK_EQ(computeImpactDamage(rub, ra2::MaterialKind::Metal, 10.f, 50.f, {1, 0, 0}, qId), 0.f);
    RA2_CHECK_EQ(computeImpactDamage(arena, ra2::MaterialKind::Rubber, 10.f, 50.f, {1, 0, 0}, qId), 0.f);
    RA2_CHECK_EQ(computeImpactDamage(wep, ra2::MaterialKind::Arenium, 10.f, 50.f, {1, 0, 0}, qId), 0.f);

    std::vector<ra2::Vec3> singleN = {{-1.f, 0.f, 0.f}};
    wep.bodyEdgeNormals = &singleN;
    wep.normalBothSides = false;
    RA2_CHECK_NEAR(computeImpactDamage(wep, ra2::MaterialKind::Metal, 10.f, 50.f, {-1, 0, 0}, qId), 100.f, 1e-3f);
    RA2_CHECK_EQ(computeImpactDamage(wep, ra2::MaterialKind::Metal, 10.f, 50.f, {1, 0, 0}, qId), 0.f);
    RA2_CHECK_EQ(computeImpactDamage(wep, ra2::MaterialKind::Metal, 10.f, 50.f, {0, 0, 1}, qId), 0.f);
    RA2_CHECK_NEAR(computeImpactDamage(wep, ra2::MaterialKind::Metal, 10.f, 50.f, {0, 0, 1}, qYaw90), 100.f, 1e-3f);
    wep.normalBothSides = true;
    RA2_CHECK_NEAR(computeImpactDamage(wep, ra2::MaterialKind::Metal, 10.f, 50.f, {1, 0, 0}, qId), 100.f, 1e-3f);
    std::vector<ra2::Vec3> multiN = {{1, 0, 0}, {0.8f, 0.6f, 0.f}};
    wep.bodyEdgeNormals = &multiN;
    RA2_CHECK_NEAR(computeImpactDamage(wep, ra2::MaterialKind::Metal, 10.f, 50.f, {1, 0, 0}, qId), 100.f, 1e-3f);

    BotCombatState bot;
    bot.comps.resize(4);
    bot.comps[0] = {true, 0, 100.f, 100.f, 0.f, true};
    bot.comps[1] = {false, 1, 400.f, 400.f, 0.f, false};
    bot.comps[2] = {false, 1, 400.f, 400.f, 0.f, true};
    bot.comps[3] = {false, 1, 400.f, 400.f, 0.f, true};
    auto posFn = [](int ci) -> ra2::Vec3 {
        if (ci == 2) return {0.5f, 0.f, 0.f};
        if (ci == 3) return {1.2f, 0.f, 0.f};
        return {0.f, 0.f, 0.f};
    };
    const auto rLow = applyDamageToBot(bot, 0, 9.99f, {0, 0, 0}, posFn);
    const auto rHit1 = applyDamageToBot(bot, 0, 60.f, {0, 0, 0}, posFn);
    const int critAfter1 = bot.critHits;
    const auto rHit2 = applyDamageToBot(bot, 0, 60.f, {0, 0, 0}, posFn);
    const int critAfter2 = bot.critHits;
    const float batHpAfterHit2 = bot.comps[2].curHp;
    const auto rSoft = applyDamageToBot(bot, 0, 35.f, {0, 0, 0}, posFn);
    const int critAfterSoft = bot.critHits;
    const auto rHit3 = applyDamageToBot(bot, 0, 50.f, {0, 0, 0}, posFn);
    const int critAfter3 = bot.critHits;
    const bool destroyedAfter3 = bot.destroyed;
    const auto rHit4 = applyDamageToBot(bot, 0, 41.f, {0, 0, 0}, posFn);
    const auto rPostChassis = applyDamageToBot(bot, 0, 60.f, {0, 0, 0}, posFn);
    bot.comps.push_back({false, 2, 50.f, 10.f, 20.f, true});
    const auto rPostComp1 = applyDamageToBot(bot, 4, 100.f, {0, 0, 0}, posFn);
    const auto rPostComp = applyDamageToBot(bot, 4, 25.f, {0, 0, 0}, posFn);

    RA2_CHECK_EQ(rLow.appliedDmg, 0.f);
    RA2_CHECK_EQ(rHit1.appliedDmg, 60.f);
    RA2_CHECK_EQ(critAfter1, 0);
    RA2_CHECK(rHit2.critTriggered);
    RA2_CHECK_EQ(critAfter2, 1);
    RA2_CHECK_NEAR(batHpAfterHit2, 382.f, 1e-2f);
    RA2_CHECK_NEAR(bot.comps[1].curHp, 400.f, 1e-3f);
    RA2_CHECK_LT(bot.comps[2].curHp, batHpAfterHit2);
    RA2_CHECK_NEAR(bot.comps[3].curHp, 400.f, 1e-3f);
    RA2_CHECK(!rSoft.critTriggered);
    RA2_CHECK_EQ(critAfterSoft, 1);
    RA2_CHECK(rHit3.critTriggered);
    RA2_CHECK_EQ(critAfter3, 2);
    RA2_CHECK(!destroyedAfter3);
    RA2_CHECK(rHit4.critTriggered);
    RA2_CHECK(rHit4.destroyedNow);
    RA2_CHECK_EQ(bot.critHits, 3);
    RA2_CHECK(bot.destroyed);
    RA2_CHECK(!rPostChassis.critTriggered);
    RA2_CHECK(!rPostChassis.destroyedNow);
    RA2_CHECK_EQ(rPostComp1.fracturedComp, -1);
    RA2_CHECK_NEAR(rPostComp1.appliedDmg, 10.f, 1e-3f);
    RA2_CHECK_EQ(rPostComp.fracturedComp, 4);
    RA2_CHECK_EQ(rPostComp.appliedDmg, 0.f);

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
    RA2_CHECK_GT(liveDmg, 50.f);
    RA2_CHECK_LT(simTgt.chassisHp(), 150.f);
    ctx.setNote(fmtNote("joltDmg=%.1f hp=%.1f", liveDmg, simTgt.chassisHp()));
}

RA2_TEST(combat, hp_degradation, Unit) {
    using namespace ra2::combat;
    RA2_CHECK_NEAR(scaleByHp(100.f, 100.f), 1.0f, 1e-4f);
    RA2_CHECK_NEAR(scaleByHp(50.f, 100.f), 0.75f, 1e-4f);
    RA2_CHECK_NEAR(scaleByHp(0.f, 100.f), 0.5f, 1e-4f);
    RA2_CHECK_NEAR(scaleByHp(-20.f, 100.f), 0.5f, 1e-4f);

    BotCombatState cb;
    cb.comps.push_back({true, 0, 100.f, 100.f, 0.f, true});
    cb.comps.push_back({false, 2, 100.f, 100.f, 0.f, true});
    applyDamageToBot(cb, 1, 50.f, {0, 0, 0}, nullptr);
    RA2_CHECK(cb.comps[1].smoking);
    RA2_CHECK_NEAR(cb.compHpScale(1), 0.75f, 1e-4f);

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
        RA2_CHECK_NEAR(fullSc, 1.0f, 1e-3f);
        RA2_CHECK_NEAR(halfSc, 0.5f, 0.02f);
    }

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
    RA2_CHECK_GT(hRatio, 0.45f);
    RA2_CHECK_LT(hRatio, 0.55f);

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
    RA2_CHECK_GT(wRatio, 0.43f);
    RA2_CHECK_LT(wRatio, 0.58f);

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
    RA2_CHECK_GT(bRatio, 0.42f);
    RA2_CHECK_LT(bRatio, 0.58f);
    ctx.setNote(fmtNote("hinge=%.2f wheel=%.2f burst=%.2f", hRatio, wRatio, bRatio));
}

RA2_TEST(combat, fracture_detachment, Unit) {
    using namespace ra2::combat;
    ra2::Bot bot;
    bot.components.resize(5);
    bot.components[0].parent = -1;
    bot.components[1].parent = 0;
    bot.components[2].parent = 1;
    bot.components[3].parent = 2;
    bot.components[4].parent = 3;

    BotCombatState cb;
    cb.comps.push_back({true,  0, 500.f, 500.f,  0.f, true});
    cb.comps.push_back({false, 1, 100.f, 100.f,  0.f, false});
    cb.comps.push_back({false, 2, 100.f, 100.f, 15.f, true});
    cb.comps.push_back({false, 2,  80.f,  80.f, 10.f, true});
    cb.comps.push_back({false, 2,  60.f,  60.f, 10.f, true});

    const auto r1 = applyDamageToBot(cb, 2, 70.f, {0, 0, 0}, nullptr);
    const float hpAfter1 = cb.comps[2].curHp;
    const bool smokeAfter1 = cb.comps[2].smoking;
    // Retail FUN_0045f2b0: massive hit from positive HP zeroes HP without one-shotting.
    const auto r2 = applyDamageToBot(cb, 2, 100.f, {0, 0, 0}, nullptr);
    const float hpAfter2 = cb.comps[2].curHp;
    const auto r2b = applyDamageToBot(cb, 2, 15.f, {0, 0, 0}, nullptr);
    const auto r3 = applyDamageToBot(cb, 2, 16.f, {0, 0, 0}, nullptr);
    RA2_CHECK_EQ(r1.fracturedComp, -1);
    RA2_CHECK_NEAR(hpAfter1, 30.f, 1e-3f);
    RA2_CHECK(smokeAfter1);
    RA2_CHECK_EQ(r1.appliedDmg, 70.f);
    RA2_CHECK_EQ(r2.fracturedComp, -1);
    RA2_CHECK_NEAR(hpAfter2, 0.f, 1e-3f);
    RA2_CHECK_EQ(r2.appliedDmg, 30.f);
    RA2_CHECK_EQ(r2b.fracturedComp, -1);
    RA2_CHECK_EQ(r2b.appliedDmg, 0.f);
    RA2_CHECK_EQ(r3.fracturedComp, 2);
    RA2_CHECK_NEAR(cb.comps[2].curHp, 0.f, 1e-3f);
    RA2_CHECK_EQ(r3.appliedDmg, 0.f);

    const std::vector<int> detached = detachSubtree(bot, cb, 2);
    RA2_REQUIRE_EQ(detached.size(), size_t{3});
    RA2_CHECK_EQ(detached[0], 2);
    RA2_CHECK_EQ(detached[1], 3);
    RA2_CHECK_EQ(detached[2], 4);
    RA2_CHECK_EQ(cb.comps[0].detachState, 0);
    RA2_CHECK_EQ(cb.comps[1].detachState, 0);
    RA2_CHECK_EQ(cb.comps[2].detachState, 1);
    RA2_CHECK_EQ(cb.comps[3].detachState, 2);
    RA2_CHECK_EQ(cb.comps[4].detachState, 2);
    RA2_CHECK(!cb.comps[2].smoking && !cb.comps[3].smoking && !cb.comps[4].smoking);
    RA2_CHECK_EQ(cb.compHpScale(2), 0.f);
    RA2_CHECK_EQ(cb.compHpScale(3), 0.f);
    RA2_CHECK_EQ(cb.compHpScale(4), 0.f);

    for (int ci : {2, 3, 4}) {
        const auto d = applyDamageToBot(cb, ci, 50.f, {0, 0, 0}, nullptr);
        RA2_CHECK_EQ(d.appliedDmg, 0.f);
        RA2_CHECK_EQ(d.fracturedComp, -1);
    }

    auto mkHull = [](float x0, float x1, float y0, float y1, float z0, float z1, float m, int compIdx) {
        PhysicsWorld::HullPart h;
        h.mass = m; h.friction = 0.4f; h.compIndex = compIdx;
        h.xyz = {x0, y0, z0, x1, y0, z0, x1, y1, z0, x0, y1, z0,
                 x0, y0, z1, x1, y0, z1, x1, y1, z1, x0, y1, z1};
        return h;
    };

    float maxSpeed = 0.f, angleBefore = 0.f, angleAfter = 0.f;
    V3 dPos{};
    {
        PhysicsWorld w;
        w.setGravity({0, -9.81f, 0});
        w.addStaticBox({10.f, 0.5f, 10.f}, {0.f, -0.5f, 0.f});
        const auto hCore = mkHull(-0.4f, 0.4f, 0.0f, 0.4f, -0.4f, 0.4f, 20.f, 0);
        const auto hWing = mkHull(0.45f, 1.05f, 0.0f, 0.4f, -0.2f, 0.2f, 4.f, 2);
        const BodyId chassis = w.addDynamicCompound({hCore, hWing}, {0.f, 1.0f, 0.f}, 100.f, 0, 0, 24.f);
        const BodyId child = w.addDynamicCompound({mkHull(-0.2f, 0.2f, -0.2f, 0.2f, -0.2f, 0.2f, 2.f, 3)},
                                                  {-0.6f, 1.2f, 0.f}, 100.f, 0, 1, 2.f);
        const auto hinge = w.addHinge(chassis, child, {-0.4f, 1.2f, 0.f}, {0.f, 0.f, 1.f}, 0, 0.f);
        w.setHingeMotor(hinge, 4.0f, 50.f);
        for (int i = 0; i < 48; ++i) w.advance(PhysicsWorld::kStep);

        angleBefore = w.hingeAngle(hinge);
        const auto cOrig = w.origin(chassis);
        const auto cVel = w.linearVelocity(chassis);
        const auto cAng = w.angularVelocity(chassis);
        RA2_CHECK(w.rebuildDynamicCompound(chassis, {hCore}, 100.f, 20.f));
        const BodyId debris = w.addDebrisCompound({mkHull(-0.3f, 0.3f, -0.2f, 0.2f, -0.2f, 0.2f, 4.f, 2)},
                                                  {cOrig.x + 0.75f, cOrig.y + 0.2f, cOrig.z}, 100.f,
                                                  cVel, cAng, 0, 0.25f, 4.f);
        RA2_REQUIRE_NE(debris, kInvalidBody);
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
                maxSpeed = std::max(maxSpeed, std::sqrt(v.x * v.x + v.y * v.y + v.z * v.z));
            }
        }
        angleAfter = w.hingeAngle(hinge);
        dPos = w.position(debris);
        RA2_CHECK(finiteOk);
        RA2_CHECK_LT(maxSpeed, 20.f);
        RA2_CHECK(std::isfinite(angleAfter));
        RA2_CHECK_GT(std::fabs(angleAfter - angleBefore), 0.1f);
        RA2_CHECK_GT(dPos.y, -0.2f);
        RA2_CHECK_LT(dPos.y, 0.6f);
    }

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
        RA2_CHECK(w2.rebuildDynamicCompound(axle2, {hAxle}, 100.f, 10.f));
        w2.setHingeMotor(hinge2, 6.0f, 50.f);
        for (int i = 0; i < 96; ++i) w2.advance(PhysicsWorld::kStep);

        const float angAfter = w2.hingeAngle(hinge2);
        const auto cp = w2.position(c2);
        const auto ap = w2.position(axle2);
        const float distCA = std::sqrt((ap.x - cp.x) * (ap.x - cp.x) + (ap.y - cp.y) * (ap.y - cp.y) + (ap.z - cp.z) * (ap.z - cp.z));
        const auto rh = w2.raycastBots({ap.x, ap.y + 1.0f, ap.z}, {ap.x, ap.y - 1.0f, ap.z}, true);
        BotCombatState cb2;
        cb2.comps.push_back({true,  0, 500.f, 500.f,  0.f, true});
        cb2.comps.push_back({false, 1, 400.f, 400.f, 20.f, true});
        cb2.comps.push_back({false, 2, 400.f, 400.f, 20.f, true});
        cb2.comps[2].detachState = 1;
        const auto axleHit = applyDamageToBot(cb2, rh.compIndex, 250.f, {ap.x, ap.y, ap.z}, nullptr);

        RA2_CHECK_LT(distCA, 1.2f);
        RA2_CHECK_GT(std::fabs(angAfter - angBefore), 0.2f);
        RA2_CHECK_EQ(rh.botSlot, 0);
        RA2_CHECK_EQ(rh.compIndex, 1);
        RA2_CHECK_NEAR(cb2.comps[1].curHp, 150.f, 1e-3f);
        RA2_CHECK(cb2.comps[1].smoking);
        RA2_CHECK_EQ(axleHit.fracturedComp, -1);
    }

    ctx.setNote(fmtNote("maxV=%.2f dy=%.2f dAng=%.2f", maxSpeed, dPos.y, std::fabs(angleAfter - angleBefore)));
}

RA2_TEST(combat, particle_pool, Unit) {
    ra2fx::ParticlePool pool;
    pool.emitImpactSparks(0.f, 0.25f, 0.f, 0.f, 1.f, 0.f, 60.f, false);
    pool.emitImpactSparks(0.f, 0.25f, 0.f, 1.f, 0.f, 0.f, 40.f, true);
    pool.emitCritBurst(0.f, 0.4f, 0.f, 2);
    pool.emitDetachBurst(0.f, 0.5f, 0.f);
    const size_t initialCount = pool.count();
    for (size_t i = 0; i < ra2fx::ParticlePool::kMaxParticles + 200; ++i) {
        pool.emitSmokePuff(0.f, 0.2f, 0.f, 1.f, 0.f, -0.5f, (i & 1) != 0);
    }
    RA2_CHECK_GT(initialCount, size_t{30});
    RA2_CHECK_EQ(pool.count(), ra2fx::ParticlePool::kMaxParticles);

    bool finiteOk = true, floorOk = true;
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
    RA2_CHECK(finiteOk);
    RA2_CHECK(floorOk);
    RA2_CHECK_EQ(pool.count(), size_t{0});

    ra2fx::DamagePopupPool popPool;
    popPool.addHit(1, 0.f, 0.2f, 0.f, 45.f, false, false);
    popPool.step(0.10f);
    popPool.addHit(1, 0.3f, 0.2f, 0.2f, 35.f, true, false);
    RA2_CHECK_EQ(popPool.count(), size_t{1});
    RA2_CHECK_NEAR(popPool.popups[0].amount, 80.f, 1e-4f);
    RA2_CHECK(popPool.popups[0].isCrit);
    popPool.addHit(2, 0.f, 0.2f, 0.f, 25.f, false, false);
    popPool.addHit(1, 3.0f, 0.2f, 0.f, 30.f, false, false);
    RA2_CHECK_EQ(popPool.count(), size_t{3});
    const float yBefore = popPool.popups[0].y;
    popPool.step(0.1f);
    RA2_CHECK_GT(popPool.popups[0].y, yBefore);
    for (size_t i = 0; i < ra2fx::DamagePopupPool::kMaxPopups + 16; ++i) {
        popPool.addHit(static_cast<int>(i) + 10, static_cast<float>(i * 3), 0.2f, 0.f, 15.f, false, false);
    }
    RA2_CHECK_EQ(popPool.count(), ra2fx::DamagePopupPool::kMaxPopups);
    for (int s = 0; s < 30; ++s) popPool.step(0.05f);
    RA2_CHECK_EQ(popPool.count(), size_t{0});

    ra2fx::ElectricArcPool arcPool;
    arcPool.emitChassisCritArcs(0, 1, 12, 0.5f, 0.25f, 0.5f);
    RA2_CHECK_EQ(arcPool.count(), size_t{4});
    arcPool.emitChassisCritArcs(0, 2, 12, 0.5f, 0.25f, 0.5f);
    RA2_CHECK_EQ(arcPool.count(), size_t{11});
    arcPool.emitWorldArc(0.f, 0.f, 0.f, 2.f, 0.f, 0.f, 0.5f, 0.2f);
    RA2_CHECK_EQ(arcPool.count(), size_t{12});

    float poly[(ra2fx::ElectricArcPool::kSegments + 1) * 3] = {};
    const auto seedBefore = arcPool.arcs[0].seed;
    ra2fx::ElectricArcPool::buildPolyline(0.f, 0.f, 0.f, 2.f, 0.f, 0.f, 0.2f, seedBefore,
                                          ra2fx::ElectricArcPool::kSegments, poly);
    RA2_CHECK_NEAR(poly[0], 0.f, 1e-5f);
    RA2_CHECK_NEAR(poly[1], 0.f, 1e-5f);
    RA2_CHECK_NEAR(poly[2], 0.f, 1e-5f);
    RA2_CHECK_NEAR(poly[ra2fx::ElectricArcPool::kSegments * 3], 2.f, 1e-5f);
    float midDisp = 0.f;
    for (int i = 0; i <= ra2fx::ElectricArcPool::kSegments; ++i) {
        RA2_CHECK(std::isfinite(poly[i * 3]) && std::isfinite(poly[i * 3 + 1]) && std::isfinite(poly[i * 3 + 2]));
        if (i > 0 && i < ra2fx::ElectricArcPool::kSegments) {
            midDisp = std::max(midDisp, std::hypot(poly[i * 3 + 1], poly[i * 3 + 2]));
        }
    }
    RA2_CHECK_GT(midDisp, 1e-4f);
    arcPool.step(0.05f);
    RA2_CHECK(!arcPool.arcs.empty() && arcPool.arcs[0].seed != seedBefore);
    for (int i = 0; i < 270; ++i) arcPool.emitWorldArc(0.f, 0.f, 0.f, 1.f, 0.f, 0.f, 0.5f, 0.2f);
    RA2_CHECK_EQ(arcPool.count(), ra2fx::ElectricArcPool::kMaxArcs);
    for (int s = 0; s < 25; ++s) arcPool.step(0.05f);
    RA2_CHECK_EQ(arcPool.count(), size_t{0});
    ctx.setNote(fmtNote("init=%zu", initialCount));
}

RA2_TEST(combat, chassis_denting, Unit) {
    using ra2fx::ChassisDeform;
    RA2_CHECK_NEAR(ChassisDeform::maxDentForArmor(80.f), 0.4f, 1e-4f);
    RA2_CHECK_NEAR(ChassisDeform::maxDentForArmor(100.f), 0.32f, 1e-4f);
    RA2_CHECK_NEAR(ChassisDeform::maxDentForArmor(150.f), 0.4f * 80.f / 150.f, 1e-4f);
    RA2_CHECK_NEAR(ChassisDeform::maxDentForArmor(175.f), 0.4f * 80.f / 175.f, 1e-4f);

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
    RA2_CHECK_GT(dPl, dAl);
    RA2_CHECK_GT(dAl, dTi);
    RA2_CHECK_GT(dTi, dSt);
    RA2_CHECK_GT(dSt, 0.05f);

    ChassisDeform df;
    df.initFromTriangles(baseVerts.data(), baseNorms.data(), 9, 80.f);
    RA2_CHECK(df.applyHit({0.5f, 0.2f, 0.0f}, {-1.f, 0.f, 0.f}, 80.f));
    std::vector<float> v = baseVerts, n = baseNorms;
    df.writeToMesh(v.data(), n.data(), 9);
    RA2_CHECK_NEAR(v[0], v[9], 1e-6f);
    RA2_CHECK_NEAR(v[1], v[10], 1e-6f);
    RA2_CHECK_NEAR(v[2], v[11], 1e-6f);
    RA2_CHECK_NEAR(v[6], v[12], 1e-6f);
    RA2_CHECK_NEAR(v[7], v[13], 1e-6f);
    RA2_CHECK_NEAR(v[8], v[14], 1e-6f);
    RA2_CHECK_NEAR(v[18], baseVerts[18], 1e-6f);
    RA2_CHECK_NEAR(v[19], baseVerts[19], 1e-6f);
    RA2_CHECK_NEAR(v[20], baseVerts[20], 1e-6f);
    const float depth1 = 0.5f - v[6];

    for (int k = 0; k < 10; ++k) df.applyHit({0.5f, 0.2f, 0.0f}, {-1.f, -1.f, 0.f}, 100.f);
    df.writeToMesh(v.data(), n.data(), 9);
    const float dx = v[6] - baseVerts[6], dy = v[7] - baseVerts[7], dz = v[8] - baseVerts[8];
    const float totalDisp = std::sqrt(dx * dx + dy * dy + dz * dz);
    const float maxTotal = std::max(ChassisDeform::maxDentForArmor(80.f) * ChassisDeform::kCumulativeMult, 0.45f);
    for (int bc : {0, 1, 3}) {
        RA2_CHECK_NEAR(v[bc * 3], baseVerts[bc * 3], 1e-6f);
        RA2_CHECK_NEAR(v[bc * 3 + 1], baseVerts[bc * 3 + 1], 1e-6f);
        RA2_CHECK_NEAR(v[bc * 3 + 2], baseVerts[bc * 3 + 2], 1e-6f);
    }
    for (int uc : {2, 4, 5}) {
        RA2_CHECK_GE(v[uc * 3 + 1], df.minRestY + 0.01f - 1e-5f);
    }
    for (int k = 0; k < 9; ++k) {
        RA2_CHECK(std::isfinite(n[k * 3]) && std::isfinite(n[k * 3 + 1]) && std::isfinite(n[k * 3 + 2]));
        RA2_CHECK_GT(n[k * 3], 0.f);
    }
    RA2_CHECK_GT(0.5f - v[6], depth1);
    RA2_CHECK_LE(totalDisp, maxTotal + 1e-4f);

    RA2_CHECK(df.reset());
    RA2_CHECK(!df.hasDents && df.dirty);
    df.writeToMesh(v.data(), n.data(), 9);
    for (size_t i = 0; i < v.size(); ++i) {
        RA2_CHECK_NEAR(v[i], baseVerts[i], 1e-6f);
        RA2_CHECK_NEAR(n[i], baseNorms[i], 1e-6f);
    }

    constexpr float W = 1.1f, H = 0.85f;
    std::vector<float> boxV, boxN, boxUv;
    auto pushTri = [&](float ax, float ay, float az, float bx, float by, float bz, float cx, float cy, float cz,
                       float nx, float ny, float nz,
                       float ua, float va, float ub, float vb, float uc, float vc) {
        boxV.insert(boxV.end(), {ax, ay, az, bx, by, bz, cx, cy, cz});
        boxN.insert(boxN.end(), {nx, ny, nz, nx, ny, nz, nx, ny, nz});
        boxUv.insert(boxUv.end(), {ua, va, ub, vb, uc, vc});
    };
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
    RA2_CHECK_GT(subTris, 12);
    RA2_CHECK_LE(subTris, 384);
    RA2_CHECK(hasInteriorTop && hasMidWall && uvsOk && subNormsOk);

    ChassisDeform popDf;
    popDf.initFromTriangles(subV.data(), subN.data(), subVertCount, 100.f);
    RA2_CHECK(popDf.applyHit({0.f, 0.f, 0.f}, {0.f, 1.f, 0.f}, 100.f));
    float maxTopPuff1 = 0.f;
    bool popBaseLocked = true;
    for (size_t u = 0; u < popDf.curVerts.size(); ++u) {
        if (popDf.restVerts[u].y <= 0.015f) {
            const float dx2 = popDf.curVerts[u].x - popDf.restVerts[u].x;
            const float dy2 = popDf.curVerts[u].y - popDf.restVerts[u].y;
            const float dz2 = popDf.curVerts[u].z - popDf.restVerts[u].z;
            if (dx2 * dx2 + dy2 * dy2 + dz2 * dz2 > 1e-12f) popBaseLocked = false;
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

    ChassisDeform axeDf;
    axeDf.initFromTriangles(subV.data(), subN.data(), subVertCount, 100.f);
    axeDf.applyHit({0.f, H, 0.f}, {0.f, -1.f, 0.f}, 100.f);
    float minTopDent = 0.f;
    for (size_t u = 0; u < axeDf.curVerts.size(); ++u) {
        if (axeDf.restVerts[u].y > H - 0.05f) {
            minTopDent = std::min(minTopDent, axeDf.curVerts[u].y - axeDf.restVerts[u].y);
        }
    }
    RA2_CHECK(popBaseLocked);
    RA2_CHECK_GT(maxTopPuff1, 0.05f);
    RA2_CHECK_GT(maxTopPuff3, maxTopPuff1 + 0.05f);
    RA2_CHECK(topNormsUp);
    RA2_CHECK_LT(minTopDent, -0.05f);
    ctx.setNote(fmtNote("armor=%.3f>%.3f>%.3f>%.3f cum=%.3f/%.3f", dPl, dAl, dTi, dSt, totalDisp, maxTotal));
}

RA2_TEST(combat, chassis_decals, Unit) {
    using ra2fx::ChassisDecals;
    using ra2fx::DecalBitmap;

    ra2::ComponentCatalog cat;
    cat.loadTxtMemory("Components\\test_axe.txt",
                      "base = Weapon\ntype = weapons\npiercing = 2\ndecal = single_slash.tga 0 0 1 .5 .5 1\n");
    const auto* tst = cat.statsFor("Components\\test_axe.txt");
    RA2_REQUIRE(tst != nullptr);
    RA2_CHECK_EQ(tst->decalFile, std::string("single_slash.tga"));
    RA2_CHECK_NEAR(tst->decalSx, 0.5f, 1e-4f);
    RA2_CHECK_NEAR(tst->decalSy, 0.5f, 1e-4f);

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
    RA2_CHECK(cd.valid() && cd.curPixels.empty() && cd.pixelIsland.empty());

    RA2_CHECK(cd.applyStamp(srcTga, stamp, {0.5f, 0.25f, 0.0f}, {-1.f, 0.f, 0.f}, 0.55f, 0.55f, 1.0f));
    int redCount0 = 0, bleedCount1 = 0;
    RA2_REQUIRE_EQ(cd.curPixels.size(), static_cast<size_t>(W * H * 4));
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
    RA2_CHECK(cd.hasStamps && cd.dirty);
    RA2_CHECK_GT(redCount0, 20);
    RA2_CHECK_EQ(bleedCount1, 0);

    RA2_CHECK(!cd.applyStamp(srcTga, stamp, {0.5f, 0.25f, 0.0f}, {-1.f, 0.f, 0.f}, 0.4f, 0.4f, 1.02f));
    RA2_CHECK(cd.applyStamp(srcTga, stamp, {0.5f, 0.25f, 0.0f}, {-1.f, 0.f, 0.f}, 0.4f, 0.4f, 1.10f));
    for (int k = 0; k < 70; ++k) {
        cd.applyStamp(srcTga, stamp, {0.5f, 0.25f, 0.0f}, {-1.f, 0.f, 0.f}, 0.4f, 0.4f, 1.20f + k * 0.10f);
    }
    RA2_CHECK_EQ(cd.stampCount, ChassisDecals::kMaxStampsPerBot);

    RA2_CHECK(cd.reset(srcTga));
    RA2_CHECK(!cd.hasStamps && cd.dirty && cd.curPixels.size() == static_cast<size_t>(W * H * 4));
    bool allWhite = true;
    for (uint8_t px : cd.curPixels) {
        if (px != 255) { allWhite = false; break; }
    }
    RA2_CHECK(allWhite);
    cd.dirty = false;
    cd.releaseCpuCache();
    RA2_CHECK(cd.curPixels.empty() && cd.pixelIsland.empty());
    ctx.setNote(fmtNote("stampPx=%d bleed=%d cap=%d", redCount0, bleedCount1, cd.stampCount));
}

RA2_TEST(integration, motor_axis_canonicalization, StockAssets) {
    namespace fs = std::filesystem;
    RA2_SKIP_IF(!ctx.env.hasStock(), "Stock Components directory not found");

    const fs::path stockComp = ctx.env.stockRoot / "Components";
    const auto mAng = ra2::loadGmfFile((stockComp / "anglemotor" / "anglemotor1.gmf").string());
    const auto mZ1 = ra2::loadGmfFile((stockComp / "ztek" / "ztek1.gmf").string());
    const auto mZ2 = ra2::loadGmfFile((stockComp / "ztek" / "ztek2.gmf").string());
    const auto mRed = ra2::loadGmfFile((stockComp / "redbird" / "redbird1.gmf").string());

    // Retail HingeController::Tick() (0x00481450): negate when any component of the hinge axis
    // transformed into Body2's (hg.b2) local rigid-body frame is < -0.5f.
    RA2_REQUIRE(!mAng.hinges.empty());
    RA2_CHECK_LT(mAng.hinges[0].axis.z, -0.9f);
    RA2_CHECK_LT(mAng.canonicalMotorAxis(mAng.hinges[0]).z, -0.9f);  // inB2 = (0, +1, 0) -> keep

    RA2_REQUIRE(!mZ1.hinges.empty());
    RA2_CHECK_GT(mZ1.hinges[0].axis.z, 0.9f);
    RA2_CHECK_LT(mZ1.canonicalMotorAxis(mZ1.hinges[0]).z, -0.9f);   // inB2 = (0, -1, 0) -> flip

    RA2_REQUIRE(!mZ2.hinges.empty());
    RA2_CHECK_GT(mZ2.hinges[0].axis.z, 0.9f);
    RA2_CHECK_LT(mZ2.canonicalMotorAxis(mZ2.hinges[0]).z, -0.9f);   // inB2 = (0, -1, 0) -> flip

    RA2_REQUIRE(!mRed.hinges.empty());
    RA2_CHECK_LT(mRed.hinges[0].axis.z, -0.9f);
    RA2_CHECK_LT(mRed.canonicalMotorAxis(mRed.hinges[0]).z, -0.9f);  // inB2 = (0, +1, 0) -> keep

    // Live Stock bot check: Ripblade (comp 23 ztek1, On/Off CCW) must upwardcut at front edge (-Z RA2 / +Z Jolt),
    // and Backyard Ripper (comp 10 ztek1) must align with outward Axle_M (-Z).
    {
        std::error_code stockEc;
        const fs::path pRip = ctx.env.stockRoot / "AI" / "Team14" / "Bot1.bot";
        const fs::path pByd = ctx.env.stockRoot / "AI" / "Team14" / "Bot2.bot";
        const fs::path stockCfz = ctx.env.stockRoot / "Components.cfz";
        if (fs::is_regular_file(pRip, stockEc) && fs::is_regular_file(pByd, stockEc) &&
            fs::is_regular_file(stockCfz, stockEc)) {
            ra2::ComponentCatalog stockCat;
            stockCat.loadCfz(stockCfz.string());

            const ra2::Bot bRip = ra2::loadBotFile(pRip.string());
            const ra2::AssembledBot aRip = ra2::assembleBot(bRip, stockCat, stockComp.string());
            const ra2::PlacedPart* zRip = nullptr;
            for (const auto& pp : aRip.parts) {
                if (pp.componentIndex == 23) { zRip = &pp; break; }
            }
            RA2_REQUIRE(zRip != nullptr && zRip->model && !zRip->model->hinges.empty());
            const auto& hgRip = zRip->model->hinges[0];
            const auto* stRip = stockCat.statsFor(bRip.components[23].file);
            const std::string mRip = (stRip && !stRip->masterBody.empty()) ? stRip->masterBody : stockCat.masterFor(bRip.components[23].file);
            const bool b2Rip = ra2::isHingedComponentMountedOnB2(*zRip->model, mRip, hgRip);
            const ra2::Vec3 localAx = zRip->model->canonicalMotorAxis(hgRip, b2Rip, zRip->world);
            const ra2::Vec3 axRa2{
                localAx.x * zRip->world.m[0][0] + localAx.y * zRip->world.m[1][0] + localAx.z * zRip->world.m[2][0],
                localAx.x * zRip->world.m[0][1] + localAx.y * zRip->world.m[1][1] + localAx.z * zRip->world.m[2][1],
                localAx.x * zRip->world.m[0][2] + localAx.y * zRip->world.m[1][2] + localAx.z * zRip->world.m[2][2],
            };
            // Z-reflection to Jolt space; Ripblade comp 23 is wired "On/Off Counter-clockwise" (t = -1), motorSign = -1 => omega = +speed * axJ.
            const ra2::Vec3 axJ{axRa2.x, axRa2.y, -axRa2.z};
            const ra2::Vec3 rFront{0.f, 0.f, 1.f};  // front edge of disc (RA2 -Z => Jolt +Z)
            const float vy = axJ.z * rFront.x - axJ.x * rFront.z;
            RA2_CHECK_GT(vy, 0.5f);

            const ra2::Bot bByd = ra2::loadBotFile(pByd.string());
            const ra2::AssembledBot aByd = ra2::assembleBot(bByd, stockCat, stockComp.string());
            const ra2::PlacedPart* zByd = nullptr;
            for (const auto& pp : aByd.parts) {
                if (pp.componentIndex == 10) { zByd = &pp; break; }
            }
            RA2_REQUIRE(zByd != nullptr && zByd->model && !zByd->model->hinges.empty());
            RA2_CHECK_LT(zByd->model->canonicalMotorAxis(zByd->model->hinges[0]).z, -0.9f);
        }
    }

    bool dslChecked = false;
    bool rwChecked = false;
    std::error_code ec;
    const fs::path dslComp = ctx.env.dslRoot / "Components";
    if (ctx.env.hasDsl() && fs::exists(dslComp / "npcmotors" / "npc-t64.gmf", ec)) {
        dslChecked = true;
        const auto mNpc = ra2::loadGmfFile((dslComp / "npcmotors" / "npc-t64.gmf").string());
        const auto mWm = ra2::loadGmfFile((dslComp / "wheelmotor" / "wheelmotor.GMF").string());
        RA2_REQUIRE(!mNpc.hinges.empty());
        RA2_CHECK_LT(mNpc.hinges[0].axis.z, -0.9f);
        RA2_CHECK_GT(mNpc.canonicalMotorAxis(mNpc.hinges[0]).z, 0.9f);

        RA2_REQUIRE(!mWm.hinges.empty());
        RA2_CHECK_LT(mWm.hinges[0].axis.y, -0.9f);
        RA2_CHECK_GT(mWm.canonicalMotorAxis(mWm.hinges[0]).y, 0.9f);
    }

    const fs::path rwRoot = ctx.env.repoRoot / "RA2 RW2004";
    const fs::path rwComp = rwRoot / "Components";
    if (fs::is_directory(rwComp, ec)) {
        rwChecked = true;
        const auto mEel = ra2::loadGmfFile((rwComp / "TWMmotors" / "TWM3R4straightEEL.gmf").string());
        const auto mL = ra2::loadGmfFile((rwComp / "TWMmotors" / "TWM3R4straightL.gmf").string());
        const auto mMp = ra2::loadGmfFile((rwComp / "miniperm" / "miniperm6r.gmf").string());
        const auto mP = ra2::loadGmfFile((rwComp / "perm" / "perm132_EL.gmf").string());
        RA2_REQUIRE(!mEel.hinges.empty() && !mL.hinges.empty() && !mMp.hinges.empty() && !mP.hinges.empty());
        RA2_CHECK_GT(mEel.hinges[0].axis.z, 0.9f);
        RA2_CHECK_GT(mEel.canonicalMotorAxis(mEel.hinges[0]).z, 0.9f);
        RA2_CHECK_GT(mL.hinges[0].axis.z, 0.9f);
        RA2_CHECK_GT(mL.canonicalMotorAxis(mL.hinges[0]).z, 0.9f);
        RA2_CHECK_GT(mMp.canonicalMotorAxis(mMp.hinges[0]).y, 0.9f);
        RA2_CHECK_GT(mP.canonicalMotorAxis(mP.hinges[0]).y, 0.9f);

        const fs::path p259 = rwRoot / "Robot Designs" / "259.bot";
        const fs::path pHypno = rwRoot / "Robot Designs" / "Hypno-Disc.bot";
        if (fs::is_regular_file(p259, ec) && fs::is_regular_file(pHypno, ec)) {
            ra2::ComponentCatalog cat;
            const fs::path cfz = rwRoot / "Components.cfz";
            if (fs::is_regular_file(cfz, ec)) cat.loadCfz(cfz.string());
            cat.loadStatsDir(rwComp.string());
            auto axisBOf = [](const ra2::Vec3& ax, const ra2::Mat4& w) -> ra2::Vec3 {
                return {
                    ax.x * w.m[0][0] + ax.y * w.m[1][0] + ax.z * w.m[2][0],
                    ax.x * w.m[0][1] + ax.y * w.m[1][1] + ax.z * w.m[2][1],
                    ax.x * w.m[0][2] + ax.y * w.m[1][2] + ax.z * w.m[2][2],
                };
            };

            const ra2::Bot b259 = ra2::loadBotFile(p259.string());
            const ra2::AssembledBot a259 = ra2::assembleBot(b259, cat, rwComp.string());
            const ra2::PlacedPart* fm259 = nullptr;
            for (const auto& pp : a259.parts) {
                if (pp.componentIndex == 3) { fm259 = &pp; break; }
            }
            RA2_REQUIRE(fm259 != nullptr && fm259->model && !fm259->model->hinges.empty());
            const auto& hg259 = fm259->model->hinges[0];
            const auto* st259 = cat.statsFor(b259.components[3].file);
            const std::string m259 = (st259 && !st259->masterBody.empty()) ? st259->masterBody : cat.masterFor(b259.components[3].file);
            RA2_CHECK(!ra2::isHingedComponentMountedOnB2(*fm259->model, m259, hg259));
            RA2_CHECK_GT(fm259->model->canonicalMotorAxis(hg259, false, fm259->world).y, 0.9f);

            const ra2::Bot bHyp = ra2::loadBotFile(pHypno.string());
            const ra2::AssembledBot aHyp = ra2::assembleBot(bHyp, cat, rwComp.string());
            const ra2::PlacedPart* fmHyp = nullptr;
            for (const auto& pp : aHyp.parts) {
                if (pp.componentIndex == 2) { fmHyp = &pp; break; }
            }
            RA2_REQUIRE(fmHyp != nullptr && fmHyp->model && !fmHyp->model->hinges.empty());
            const auto& hgHyp = fmHyp->model->hinges[0];
            const auto* stHyp = cat.statsFor(bHyp.components[2].file);
            const std::string mHyp = (stHyp && !stHyp->masterBody.empty()) ? stHyp->masterBody : cat.masterFor(bHyp.components[2].file);
            RA2_CHECK(!ra2::isHingedComponentMountedOnB2(*fmHyp->model, mHyp, hgHyp));
            RA2_CHECK_GT(fmHyp->model->canonicalMotorAxis(hgHyp, false, fmHyp->world).y, 0.9f);
        }
    }
    ctx.setNote(fmtNote("dsl=%s rw=%s", dslChecked ? "ok" : "skip", rwChecked ? "ok" : "skip"));
}

RA2_TEST(integration, cassius2_missing_burstmotor_fallback, StockAssets) {
    namespace fs = std::filesystem;
    std::error_code ec;
    const fs::path rwRoot = ctx.env.repoRoot / "RA2 RW2004";
    const fs::path botPath = rwRoot / "AI" / "Cassius 2.bot";
    const fs::path dataDir = ctx.env.repoRoot / "Robot Arena 2 Decompiled" / "Engine" / "simtest" / "data";
    if (!fs::is_regular_file(botPath, ec)) {
        ctx.skip("RA2 RW2004/AI/Cassius 2.bot not present");
        return;
    }

    ra2::ComponentCatalog cat;
    cat.loadTsv((dataDir / "component_models.tsv").string());
    cat.loadStatsTsv((dataDir / "component_stats.tsv").string());
    cat.loadAllCfz(rwRoot.string());
    cat.loadStatsDir((rwRoot / "Components").string());

    const ra2::Bot bot = ra2::loadBotFile(botPath.string());
    const ra2::AssembledBot ab = ra2::assembleBot(bot, cat, (rwRoot / "Components").string());
    RA2_REQUIRE_EQ(ab.parts.size(), size_t{27});

    const ra2::PlacedPart* p11 = nullptr;
    const ra2::PlacedPart* p12 = nullptr;
    for (const auto& pp : ab.parts) {
        if (pp.componentIndex == 11) p11 = &pp;
        if (pp.componentIndex == 12) p12 = &pp;
        if (pp.componentIndex >= 12 && pp.componentIndex <= 24) {
            RA2_CHECK_GT(pp.world.m[3][1], 0.10f);
        }
    }
    RA2_REQUIRE(p11 != nullptr && p11->model != nullptr);
    RA2_CHECK(!p11->model->hinges.empty());
    std::string rfLow = p11->resolvedFile;
    std::transform(rfLow.begin(), rfLow.end(), rfLow.begin(),
                   [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
    RA2_CHECK(rfLow.find("snapper2.txt") != std::string::npos);

    RA2_REQUIRE(p12 != nullptr);
    RA2_CHECK_LT(std::fabs(p12->world.m[3][0]), 0.02f);
    RA2_CHECK_GT(p12->world.m[3][1], 0.15f);
}

RA2_TEST(combat, gib_hud_layouts_and_alert_blink, Unit) {
    namespace fs = std::filesystem;

    // 1. Synthetic .gib parse check: Position/Size override stale _Position/_Size, backslashes normalized,
    //    and trailing wrapper block after NumChildren does not clobber green dot.
    const std::string synth =
        "T 1.09\n"
        "[Background]\n"
        "Widget true\n"
        "[Group]\n"
        "Name status group\n"
        "Position 0 0 0 0\n"
        "Size 180 0 48 0\n"
        "NumChildren 2\n"
        "[Image]\n"
        "_Filename common\\greenbar.bmp\n"
        "_Size 99 0 99 0\n"
        "_ForeColor 1 1 1 0.85\n"
        "_Position 1 0 1 0\n"
        "Name battery bar\n"
        "Position 16 0 8 0\n"
        "Size 52 0 8 0\n"
        "NumChildren 0\n"
        "[Image]\n"
        "_Filename common\\greendot.tga\n"
        "_Position 69 0 0 0\n"
        "Name green dot\n"
        "Position 75 0 0 0\n"
        "Size 21 0 48 0\n"
        "NumChildren 0\n"
        "Name \n"
        "Position 0 0 0 0\n"
        "Size 180 0 48 0\n"
        "NumChildren 1\n"
        "[Image]\n"
        "_Filename common\\status_meters.tga\n"
        "_Size 160 0 48 0\n"
        "Name main background\n"
        "Position 0 0 0 0\n"
        "Size 1 1 1 1\n"
        "NumChildren 0\n";
    const auto sDoc = ra2::gib::parseGibText(synth);
    const auto sLay = ra2::gib::parseStatusMeterLayout(sDoc);
    RA2_CHECK_NEAR(sLay.width, 180.f, 1e-3f);
    RA2_CHECK_NEAR(sLay.height, 48.f, 1e-3f);
    RA2_CHECK_EQ(sLay.bgFilename, std::string("common/status_meters.tga"));
    RA2_CHECK_NEAR(sLay.batteryBar.x, 16.f, 1e-3f);
    RA2_CHECK_NEAR(sLay.batteryBar.y, 8.f, 1e-3f);
    RA2_CHECK_NEAR(sLay.batteryBar.h, 8.f, 1e-3f);
    RA2_CHECK_NEAR(sLay.batteryBar.alpha, 0.85f, 1e-3f);
    RA2_CHECK_EQ(sLay.batteryBar.filename, std::string("common/greenbar.bmp"));
    RA2_CHECK_NEAR(sLay.greenDot.x, 75.f, 1e-3f);
    RA2_CHECK_NEAR(sLay.greenDot.w, 21.f, 1e-3f);
    RA2_CHECK_NEAR(sLay.greenDot.h, 48.f, 1e-3f);
    RA2_CHECK_EQ(sLay.greenDot.filename, std::string("common/greendot.tga"));

    // 2. Real Stock RA2 .gib files
    std::error_code ec;
    int checked = 0;
    const fs::path stockCommon = ctx.env.stockRoot / "UI" / "common";
    if (fs::exists(stockCommon / "statusmeters.gib", ec)) {
        const auto lay = ra2::gib::loadStatusMeterLayout((stockCommon / "statusmeters.gib").string());
        RA2_CHECK_NEAR(lay.width, 84.f, 1e-3f);
        RA2_CHECK_NEAR(lay.height, 64.f, 1e-3f);
        RA2_CHECK_NEAR(lay.batteryBar.x, 23.f, 1e-3f);
        RA2_CHECK_NEAR(lay.batteryBar.y, 19.f, 1e-3f);
        RA2_CHECK_NEAR(lay.batteryBar.h, 4.f, 1e-3f);
        RA2_CHECK_NEAR(lay.airBar.x, 23.f, 1e-3f);
        RA2_CHECK_NEAR(lay.airBar.y, 29.f, 1e-3f);
        RA2_CHECK_NEAR(lay.armorBar.x, 49.f, 1e-3f);
        RA2_CHECK_NEAR(lay.armorBar.y, 39.f, 1e-3f);
        RA2_CHECK_EQ(lay.greenDot.filename, std::string("common/greendot.bmp"));
        RA2_CHECK_NEAR(lay.greenDot.x, 29.f, 1e-3f);
        RA2_CHECK_NEAR(lay.yellowDot.x, 24.f, 1e-3f);
        RA2_CHECK_NEAR(lay.redDot.x, 19.f, 1e-3f);
        ++checked;
    }
    if (fs::exists(stockCommon / "immobility_countdown.gib", ec)) {
        const auto il = ra2::gib::loadImmobilityCountdownLayout((stockCommon / "immobility_countdown.gib").string());
        RA2_CHECK_NEAR(il.width, 80.f, 1e-3f);
        RA2_CHECK_NEAR(il.height, 32.f, 1e-3f);
        RA2_CHECK_NEAR(il.textX, 54.f, 1e-3f);
        RA2_CHECK_NEAR(il.textY, 15.f, 1e-3f);
        RA2_CHECK_NEAR(il.textW, 18.f, 1e-3f);
        RA2_CHECK_NEAR(il.textH, 12.f, 1e-3f);
        RA2_CHECK_EQ(il.textAlign, 18);
        ++checked;
    }

    // 3. Real DSL 2.1 / 2.2 / 2.6 .gib files
    for (const char* dirName : {"DSL 2.1", "DSL 2.2 Reference", "DSL-IRL 2.6"}) {
        const fs::path dslCommon = ctx.env.stockRoot.parent_path() / dirName / "UI" / "common";
        if (fs::exists(dslCommon / "statusmeters.gib", ec)) {
            const auto lay = ra2::gib::loadStatusMeterLayout((dslCommon / "statusmeters.gib").string());
            RA2_CHECK_NEAR(lay.width, 180.f, 1e-3f);
            RA2_CHECK_NEAR(lay.height, 48.f, 1e-3f);
            RA2_CHECK_NEAR(lay.name.x, 95.f, 1e-3f);
            RA2_CHECK_NEAR(lay.name.y, 7.f, 1e-3f);
            RA2_CHECK_NEAR(lay.points.x, 109.f, 1e-3f);
            RA2_CHECK_NEAR(lay.points.y, 25.f, 1e-3f);
            RA2_CHECK_NEAR(lay.batteryBar.x, 16.f, 1e-3f);
            RA2_CHECK_NEAR(lay.batteryBar.y, 8.f, 1e-3f);
            RA2_CHECK_NEAR(lay.batteryBar.h, 8.f, 1e-3f);
            RA2_CHECK_NEAR(lay.airBar.x, 16.f, 1e-3f);
            RA2_CHECK_NEAR(lay.airBar.y, 20.f, 1e-3f);
            RA2_CHECK_NEAR(lay.airBar.h, 8.f, 1e-3f);
            RA2_CHECK_NEAR(lay.armorBar.x, 16.5f, 1e-3f);
            RA2_CHECK_NEAR(lay.armorBar.y, 32.f, 1e-3f);
            RA2_CHECK_NEAR(lay.armorBar.h, 8.f, 1e-3f);
            RA2_CHECK_EQ(lay.greenDot.filename, std::string("common/greendot.tga"));
            RA2_CHECK_EQ(lay.yellowDot.filename, std::string("common/yellowdot.tga"));
            RA2_CHECK_EQ(lay.redDot.filename, std::string("common/reddot.tga"));
            RA2_CHECK_NEAR(lay.greenDot.x, 75.f, 1e-3f);
            RA2_CHECK_NEAR(lay.greenDot.w, 21.f, 1e-3f);
            RA2_CHECK_NEAR(lay.greenDot.h, 48.f, 1e-3f);
            ++checked;
        }
        if (fs::exists(dslCommon / "immobility_countdown.gib", ec)) {
            const auto il = ra2::gib::loadImmobilityCountdownLayout((dslCommon / "immobility_countdown.gib").string());
            RA2_CHECK_NEAR(il.width, 57.f, 1e-3f);
            RA2_CHECK_NEAR(il.height, 48.f, 1e-3f);
            RA2_CHECK_NEAR(il.textX, 18.f, 1e-3f);
            RA2_CHECK_NEAR(il.textY, 28.f, 1e-3f);
            RA2_CHECK_NEAR(il.textW, 18.f, 1e-3f);
            RA2_CHECK_NEAR(il.textH, 12.f, 1e-3f);
            RA2_CHECK_EQ(il.textAlign, 18);
            ++checked;
        }
    }

    // 4. Retail ALERT blink timing (0x004B3A6F–0x004B3B1D)
    ra2::combat::BotCombatState cs;
    cs.comps.resize(1);
    cs.comps[0].isChassis = true;
    cs.comps[0].maxHp = 100.f;

    cs.comps[0].curHp = 100.f;
    cs.stepHudBlinks(1.0f, false);
    RA2_CHECK(!cs.showArmorAlert(false));

    cs.comps[0].curHp = 50.f;
    cs.stepHudBlinks(1.0f, false);
    RA2_CHECK(!cs.showArmorAlert(false));

    // At 40% armor: ON = 0.2 s, OFF = 0.8 s
    cs.comps[0].curHp = 40.f;
    cs.stepHudBlinks(0.15f, false);
    RA2_CHECK(cs.showArmorAlert(false));
    cs.stepHudBlinks(0.10f, false);  // crosses 0.2 s -> OFF
    RA2_CHECK(!cs.showArmorAlert(false));
    cs.stepHudBlinks(0.70f, false);  // 0.75 s into OFF (needs 0.8 s) -> still OFF
    RA2_CHECK(!cs.showArmorAlert(false));
    cs.stepHudBlinks(0.10f, false);  // crosses 0.8 s -> ON
    RA2_CHECK(cs.showArmorAlert(false));

    // At 0% armor: ON = 0.1 s, OFF = 0.1 s (clamped floor)
    cs.comps[0].curHp = 0.f;
    cs.alertVisible = true;
    cs.alertBlinkT = 0.f;
    cs.stepHudBlinks(0.05f, false);
    RA2_CHECK(cs.showArmorAlert(false));
    cs.stepHudBlinks(0.06f, false);  // crosses 0.1 s -> OFF
    RA2_CHECK(!cs.showArmorAlert(false));
    cs.stepHudBlinks(0.11f, false);  // crosses 0.1 s -> ON
    RA2_CHECK(cs.showArmorAlert(false));

    // Eliminated stops alert blinking immediately
    const float prevBlinkT = cs.alertBlinkT;
    const bool prevVis = cs.alertVisible;
    cs.stepHudBlinks(0.5f, true);
    RA2_CHECK(!cs.showArmorAlert(true));
    RA2_CHECK_NEAR(cs.alertBlinkT, prevBlinkT, 1e-6f);
    RA2_CHECK_EQ(cs.alertVisible, prevVis);

    ctx.setNote(fmtNote("gibFiles=%d", checked));
}
