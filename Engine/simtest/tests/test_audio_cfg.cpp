#include "test_harness.hpp"

#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <iterator>
#include <limits>
#include <string>
#include <vector>

#include "audio/announcer.hpp"
#include "audio/audio_dsp.hpp"
#include "audio/audio_engine.hpp"
#include "audio/crowd_director.hpp"
#include "audio/music_playlist.hpp"
#include "formats/cfz.hpp"
#include "game/install_scan.hpp"
#include "game/ra2_config.hpp"
#include "scene/bot_assembly.hpp"

using ra2::test::fmtNote;
using ra2::test::ScopedTempDir;
using ra2::test::toLowerAscii;

RA2_TEST(audio, dsp_and_compressor, Unit) {
    using namespace ra2::audio;
    MasterCompressor comp;
    comp.sampleRate = 48000.f;

    std::vector<float> buf(960 * 2);
    for (int i = 0; i < 960; ++i) {
        const float s = 0.20f * std::sin(2.0f * 3.14159265f * 440.f * i / 48000.f);
        buf[2 * i] = s; buf[2 * i + 1] = s;
    }
    comp.processInterleavedStereo(buf.data(), 960);
    RA2_CHECK_NEAR(comp.lastPeakOut.load(), 0.20f, 1e-3f);
    RA2_CHECK_GT(comp.lastGain.load(), 0.99f);

    for (int i = 0; i < 960; ++i) {
        const float s = 2.0f * std::sin(2.0f * 3.14159265f * 440.f * i / 48000.f);
        buf[2 * i] = s; buf[2 * i + 1] = s;
    }
    comp.processInterleavedStereo(buf.data(), 960);
    RA2_CHECK_LE(comp.lastPeakOut.load(), comp.ceiling + 1e-5f);
    RA2_CHECK_LT(comp.lastGain.load(), 0.6f);

    for (int i = 0; i < 960; ++i) {
        const float s = 100.0f * std::sin(2.0f * 3.14159265f * 220.f * i / 48000.f);
        buf[2 * i] = s; buf[2 * i + 1] = -s;
    }
    buf[10] = std::numeric_limits<float>::quiet_NaN();
    buf[11] = std::numeric_limits<float>::infinity();
    comp.processInterleavedStereo(buf.data(), 960);
    for (float x : buf) {
        RA2_CHECK(std::isfinite(x));
        RA2_CHECK_LE(std::fabs(x), comp.ceiling + 1e-5f);
    }

    const SpatialParams spCenter = computeSpatial({0, 0, -6}, {0, 0, 0}, {1, 0, 0}, 1.0f);
    const SpatialParams spRight  = computeSpatial({8, 0, -2}, {0, 0, 0}, {1, 0, 0}, 1.0f);
    const SpatialParams spLeft   = computeSpatial({-8, 0, -2}, {0, 0, 0}, {1, 0, 0}, 1.0f);
    const SpatialParams spFar    = computeSpatial({0, 0, -18}, {0, 0, 0}, {1, 0, 0}, 1.0f);
    const SpatialParams spOut    = computeSpatial({0, 0, -80}, {0, 0, 0}, {1, 0, 0}, 1.0f);
    RA2_CHECK(spCenter.audible);
    RA2_CHECK_NEAR(spCenter.pan, 0.5f, 1e-3f);
    RA2_CHECK(spRight.audible && spRight.pan < 0.15f);
    RA2_CHECK(spLeft.audible && spLeft.pan > 0.85f);
    RA2_CHECK_GT(spCenter.volume, spFar.volume);
    RA2_CHECK(!spOut.audible && spOut.volume == 0.0f);

    ra2::ComponentCatalog motorCat;
    motorCat.loadTxtMemory("Components\\parent_motor.txt",
                           "base = SpinMotor\ntype = mechanics\npower = 36 24\n"
                           "motorsound = sounds\\bigmotor_loop.wav\nfiresound = sounds\\burst_trigger.wav\n"
                           "damagesounds = sounds\\a.wav, sounds\\b.wav\n");
    motorCat.loadTxtMemory("Components\\Styles\\child_motor.txt",
                           "master = Components\\parent_motor.txt\npower = 36 48\n");
    const auto* mParent = motorCat.statsFor("Components\\parent_motor.txt");
    const auto* mChild = motorCat.statsFor("Components\\Styles\\child_motor.txt");
    RA2_REQUIRE(mParent && mChild);
    RA2_CHECK_EQ(toLowerAscii(mParent->motorSound), std::string("sounds\\bigmotor_loop.wav"));
    RA2_CHECK_EQ(toLowerAscii(mParent->fireSound), std::string("sounds\\burst_trigger.wav"));
    RA2_REQUIRE_EQ(mParent->damageSounds.size(), size_t{2});
    RA2_CHECK_EQ(toLowerAscii(mParent->damageSounds[0]), std::string("sounds\\a.wav"));
    RA2_CHECK_EQ(toLowerAscii(mParent->damageSounds[1]), std::string("sounds\\b.wav"));
    RA2_CHECK_EQ(toLowerAscii(mChild->motorSound), std::string("sounds\\bigmotor_loop.wav"));
    RA2_CHECK_EQ(toLowerAscii(mChild->fireSound), std::string("sounds\\burst_trigger.wav"));
    RA2_CHECK_EQ(mChild->damageSounds.size(), size_t{2});

    const MotorAudioParams maStop = computeMotorAudio(0.0f, 1.0f, false, false, 20.0f, 24.0f);
    const MotorAudioParams maSpinUp = computeMotorAudio(2.0f, 1.0f, true, true, 68.0f, 147.2f);
    const MotorAudioParams maAng  = computeMotorAudio(18.0f, 1.0f, true, false, 14.0f, 18.0f);
    const MotorAudioParams maRed  = computeMotorAudio(26.0f, 1.0f, true, false, 20.0f, 26.0f);
    const MotorAudioParams maZtek = computeMotorAudio(36.0f, 1.0f, true, true, 24.0f, 36.0f);
    const MotorAudioParams maDualPerm = computeMotorAudio(147.2f, 1.0f, true, true, 68.0f, 147.2f);
    const MotorAudioParams maHalf = computeMotorAudio(18.0f, 1.0f, true, true, 24.0f, 36.0f);
    const MotorAudioParams maLow  = computeMotorAudio(9.0f, 0.25f, true, true, 24.0f, 36.0f);
    const MotorAudioParams maWepCoast = computeMotorAudio(15.0f, 1.0f, false, true, 24.0f, 36.0f);
    const MotorAudioParams maWhlCoast = computeMotorAudio(15.0f, 1.0f, false, false, 24.0f, 36.0f);
    RA2_CHECK(!maStop.active && maStop.volume == 0.0f);
    // Retail 0x004f5b50: pitch = 0.50 + 0.50 * (omega / ratedMaxSpeed).
    RA2_CHECK_NEAR(maSpinUp.pitch, 0.50f + 0.50f * (2.0f / 147.2f), 1e-3f);
    RA2_CHECK_NEAR(maHalf.pitch, 0.75f, 1e-3f);
    RA2_CHECK_NEAR(maAng.pitch, 1.00f, 1e-3f);
    RA2_CHECK_NEAR(maRed.pitch, 1.00f, 1e-3f);
    RA2_CHECK_NEAR(maZtek.pitch, 1.00f, 1e-3f);
    RA2_CHECK_NEAR(maDualPerm.pitch, 1.00f, 1e-3f);
    RA2_CHECK_NEAR(maLow.pitch, 0.625f, 1e-3f);
    RA2_CHECK(maLow.pitch < maZtek.pitch && maLow.volume < maZtek.volume);
    RA2_CHECK(maZtek.volume >= 0.78f);
    RA2_CHECK(maWepCoast.active && maWepCoast.volume > maWhlCoast.volume);

    const DamageAudioParams daIdle = computeDamageAudio(0.0f, 0.5f, false, false, 0.5f);
    const DamageAudioParams daBump = computeDamageAudio(0.0f, 4.0f, false, false, 0.5f);
    const DamageAudioParams daMin  = computeDamageAudio(10.0f, 4.0f, false, false, 0.5f);
    const DamageAudioParams da15   = computeDamageAudio(15.0f, 5.0f, false, false, 0.5f);
    const DamageAudioParams da60   = computeDamageAudio(60.0f, 8.0f, false, false, 0.5f);
    const DamageAudioParams da150  = computeDamageAudio(150.0f, 12.0f, false, false, 0.5f);
    const DamageAudioParams da350  = computeDamageAudio(350.0f, 18.0f, false, false, 0.5f);
    RA2_CHECK(!daIdle.audible && daIdle.volume == 0.0f);
    RA2_CHECK(daBump.audible && daBump.volume < daMin.volume);
    RA2_CHECK(da15.volume < da60.volume && da60.volume < da150.volume && da150.volume < da350.volume);
    RA2_CHECK_GE(da60.volume, 0.70f);
    RA2_CHECK_GT(da350.volume, 2.5f * daMin.volume);
    RA2_CHECK_LT(da350.pitch, daMin.pitch);
}

RA2_TEST(integration, stock_sound_metadata, StockAssets) {
    RA2_SKIP_IF(!ctx.env.hasStock(), "Stock Components.cfz not found");

    ra2::ComponentCatalog stockCat;
    RA2_REQUIRE(stockCat.loadCfz((ctx.env.stockRoot / "Components.cfz").string()));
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
    RA2_REQUIRE(am && rb && zt && z2 && cs && bm && bp && bs && hm && ca && cSt && ct && cp && mw);

    RA2_CHECK_EQ(toLowerAscii(am->motorSound), std::string("sounds\\motorloop2.wav"));
    RA2_CHECK_EQ(toLowerAscii(rb->motorSound), std::string("sounds\\motorloop.wav"));
    RA2_CHECK_EQ(toLowerAscii(zt->motorSound), std::string("sounds\\bigmotor_loop.wav"));
    RA2_CHECK_EQ(toLowerAscii(z2->motorSound), std::string("sounds\\bigmotor_loop.wav"));
    RA2_CHECK_EQ(toLowerAscii(cs->motorSound), std::string("sounds\\motorloop.wav"));
    RA2_CHECK_EQ(toLowerAscii(bm->fireSound), std::string("sounds\\burst_trigger.wav"));
    RA2_CHECK_EQ(toLowerAscii(bp->fireSound), std::string("sounds\\air_trigger.wav"));
    RA2_CHECK_EQ(toLowerAscii(bs->fireSound), std::string("sounds\\burstmotor_fire.wav"));
    RA2_REQUIRE_EQ(hm->damageSounds.size(), size_t{1});
    RA2_CHECK_EQ(toLowerAscii(hm->damageSounds[0]), std::string("sounds\\hammer_hit.wav"));
    RA2_CHECK_EQ(ca->damageSounds.size(), size_t{3});
    RA2_CHECK_EQ(cSt->damageSounds.size(), size_t{2});
    RA2_CHECK_EQ(ct->damageSounds.size(), size_t{2});
    RA2_CHECK_EQ(cp->damageSounds.size(), size_t{2});
    RA2_CHECK_EQ(mw->damageSounds.size(), size_t{2});
}

RA2_TEST(config, ra2_cfg_roundtrip, Unit) {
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
    RA2_CHECK(defCfg.vsync);
    RA2_CHECK_EQ(defCfg.frameCap, 0);
    RA2_CHECK_EQ(defCfg.soundVolumeDb, -2000);
    RA2_CHECK_EQ(defCfg.musicVolumeDb, -2000);
    RA2_CHECK_EQ(defCfg.crowdVolumeDb, -2000);
    RA2_CHECK_EQ(defCfg.announcerVolumeDb, -2000);
    RA2_CHECK_NEAR(ra2::RA2Config::dbToSlider01(defCfg.soundVolumeDb), 0.5f, 1e-5f);

    const ra2::RA2Config p1 = ra2::parseRA2Config(stockSample);
    RA2_CHECK(!p1.borderless && p1.graphicEffects && p1.statusMessages && !p1.arenaIntros);
    RA2_CHECK_EQ(p1.soundVolumeDb, -2578);
    RA2_CHECK_EQ(p1.musicVolumeDb, -4000);
    RA2_CHECK(!p1.soundMuted && p1.musicMuted);
    RA2_CHECK_EQ(p1.defaultCamera, std::string("orbit"));
    RA2_CHECK_EQ(p1.splitScreen, std::string("off"));

    RA2_CHECK_NEAR(ra2::RA2Config::dbToSlider01(-4000), 0.0f, 1e-5f);
    RA2_CHECK_NEAR(ra2::RA2Config::dbToSlider01(0), 1.0f, 1e-5f);
    const float uMid = ra2::RA2Config::dbToSlider01(-2578);
    RA2_CHECK_LE(std::abs(ra2::RA2Config::slider01ToDb(uMid) - (-2578)), 1);
    RA2_CHECK_EQ(ra2::RA2Config::slider01ToGain(0.0f), 0.0f);
    RA2_CHECK_NEAR(ra2::RA2Config::slider01ToGain(1.0f), 1.0f, 1e-5f);

    ra2::RA2Config mod = p1;
    mod.borderless = true;
    mod.vsync = false;
    mod.frameCap = 240;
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
    mod.splitScreen = "vertical";

    // Round-trip through temp file on disk as well as string updater.
    ScopedTempDir tmp("ra2cfg");
    const auto cfgPath = tmp / "ra2.cfg";
    {
        std::ofstream f(cfgPath, std::ios::binary);
        f << ra2::updateRA2ConfigText(stockSample, mod);
    }
    std::ifstream rf(cfgPath, std::ios::binary);
    const std::string updated((std::istreambuf_iterator<char>(rf)), std::istreambuf_iterator<char>());
    const ra2::RA2Config p2 = ra2::parseRA2Config(updated);

    RA2_CHECK(p2.borderless && !p2.vsync && !p2.graphicEffects && !p2.statusMessages && p2.arenaIntros);
    RA2_CHECK(updated.find("VSync=0") != std::string::npos);
    RA2_CHECK_EQ(p2.frameCap, 240);
    RA2_CHECK(updated.find("FrameCap=240") != std::string::npos);
    RA2_CHECK_EQ(ra2::RA2Config::normalizeFrameCap(-5), 0);
    RA2_CHECK_EQ(ra2::RA2Config::normalizeFrameCap(0), 0);
    RA2_CHECK_EQ(ra2::RA2Config::normalizeFrameCap(10), 30);
    RA2_CHECK_EQ(ra2::RA2Config::normalizeFrameCap(2000), 1000);
    RA2_CHECK_EQ(p2.soundVolumeDb, -600);
    RA2_CHECK_EQ(p2.musicVolumeDb, -1200);
    RA2_CHECK_EQ(p2.crowdVolumeDb, -850);
    RA2_CHECK_EQ(p2.announcerVolumeDb, -400);
    RA2_CHECK(!p2.musicMuted && p2.soundMuted && p2.crowdMuted && p2.announcerMuted);
    RA2_CHECK_EQ(p2.defaultCamera, std::string("watch"));
    RA2_CHECK_EQ(p2.splitScreen, std::string("vertical"));
    RA2_CHECK(updated.find("SplitScreen=vertical") != std::string::npos);
    RA2_CHECK_EQ(ra2::RA2Config::normalizeSplitScreenName("HORIZONTAL"), std::string("horizontal"));
    RA2_CHECK_EQ(ra2::RA2Config::normalizeSplitScreenName("vert"), std::string("vertical"));
    RA2_CHECK_EQ(ra2::RA2Config::normalizeSplitScreenName("bogus"), std::string("off"));
    RA2_CHECK(updated.find("FSDisplayWidth=1600") != std::string::npos);
    RA2_CHECK(updated.find("EventNumBots=4") != std::string::npos);
    RA2_CHECK(updated.find("device0 = guid 1234; deadzone 500") != std::string::npos);
    RA2_CHECK_EQ(ra2::RA2Config::normalizeCameraName("driver"), std::string("driver"));
    RA2_CHECK_EQ(ra2::RA2Config::normalizeCameraName("Cinematic"), std::string("cinematic"));
    RA2_CHECK_EQ(ra2::RA2Config::normalizeCameraName("Helicopter"), std::string("helicopter"));
    RA2_CHECK_EQ(ra2::RA2Config::normalizeCameraName("unknown"), std::string("orbit"));
}

RA2_TEST(audio, crowd_director, Unit) {
    using namespace ra2::audio;
    CrowdAudioDirector dir;
    dir.reset();
    std::vector<OneShotCmd> cmds;

    const auto initOut = dir.step(0.1f, false);
    RA2_CHECK(initOut.tier == CrowdTier::Normal);
    RA2_CHECK_EQ(std::string(initOut.bedClip), std::string("sounds\\crowd\\normal_loop.wav"));
    RA2_CHECK(initOut.chantLoopClip == nullptr && initOut.chantLoopVolume == 0.0f);

    bool nonLoudCleanOk = true;
    auto hasChantClip = [](const char* p) -> bool {
        return p && (std::string(p) == "sounds\\crowd\\chant.wav" ||
                     std::string(p) == "sounds\\crowd\\stompstompclap.wav");
    };
    dir.onDamageHit(55.f, false, false, cmds);
    for (const auto& c : cmds) if (dir.tier() != CrowdTier::LoudCheer && hasChantClip(c.clip)) nonLoudCleanOk = false;
    cmds.clear();
    for (int i = 0; i < 18; ++i) dir.step(0.25f, false);

    dir.onDamageHit(140.f, false, true, cmds);
    dir.onDamageHit(320.f, true, false, cmds);
    dir.onElimination(false, cmds);
    RA2_CHECK(dir.tier() == CrowdTier::LoudCheer && !cmds.empty());

    bool chantTriggeredInLoud = false;
    for (int i = 0; i < 120; ++i) {
        if (i % 15 == 0) dir.onDamageHit(80.f, false, false, cmds);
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
    RA2_CHECK(chantTriggeredInLoud);
    RA2_CHECK(leftLoudStoppedChant);
    RA2_CHECK(nonLoudCleanOk);
    RA2_CHECK(finalTier == CrowdTier::Bored);
    RA2_CHECK(heckledOk);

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
    RA2_CHECK(upgradeWav8To16IfNeeded(wav8));
    RA2_CHECK(!upgradeWav8To16IfNeeded(wav8));
    auto rd16s = [&](size_t o) -> std::int16_t {
        return static_cast<std::int16_t>(wav8[o] | (static_cast<std::uint16_t>(wav8[o + 1]) << 8));
    };
    RA2_CHECK_EQ(wav8.size(), size_t{44 + 6});
    RA2_CHECK_EQ(wav8[34] | (wav8[35] << 8), 16);
    RA2_CHECK_EQ(rd16s(44), -32768);
    RA2_CHECK_EQ(rd16s(46), 0);
    RA2_CHECK_EQ(rd16s(48), 32512);

    const auto stockWav = ctx.env.stockOrDecompFile("Sounds/crowd/normal_loop.wav");
    if (!stockWav.empty()) {
        std::ifstream f(stockWav, std::ios::binary);
        std::vector<unsigned char> sb((std::istreambuf_iterator<char>(f)), std::istreambuf_iterator<char>());
        RA2_CHECK(upgradeWav8To16IfNeeded(sb));
        RA2_CHECK_EQ(sb[34] | (sb[35] << 8), 16);
    }
}

RA2_TEST(audio, announcer_queue, Unit) {
    using namespace ra2::audio;
    AnnouncerQueue q;

    q.enqueue("low.wav", AnnouncerPriority::Low, 0.8f, 6.0f, false);
    q.enqueue("low.wav", AnnouncerPriority::Low, 0.8f, 6.0f, false);
    q.enqueue("high.wav", AnnouncerPriority::High, 0.9f, 6.0f, false);
    RA2_CHECK_EQ(q.pendingCount(), size_t{2});
    const auto a1 = q.step(0.01f, false);
    RA2_CHECK(!a1.stopCurrent && a1.playClip == "high.wav");
    const auto aWait = q.step(0.05f, true);
    const auto aGap0 = q.step(0.05f, false);
    const auto aGap1 = q.step(0.15f, false);
    RA2_CHECK(aWait.playClip.empty() && aGap0.playClip.empty() && aGap1.playClip == "low.wav");

    q.enqueue("crit.wav", AnnouncerPriority::Critical, 0.95f, 5.0f, true);
    const auto aInt = q.step(0.01f, true);
    RA2_CHECK(aInt.stopCurrent && aInt.playClip == "crit.wav");

    q.enqueue("stale.wav", AnnouncerPriority::Normal, 0.9f, 0.5f, false);
    (void)q.step(0.30f, true);
    (void)q.step(0.30f, true);
    const auto aAfter = q.step(0.30f, false);
    RA2_CHECK(aAfter.playClip.empty() && !q.isBusy());

    RA2_CHECK(!readyLines().empty());
    RA2_CHECK(!beginLines().empty());
    RA2_CHECK(!endLines().empty());
    RA2_CHECK(!introMusicTracks().empty());
    RA2_CHECK_EQ(std::string(matchEndMusicTrack()), std::string("sounds\\intro_music\\hopp_club.wav"));
    RA2_CHECK(!arenaWelcomeLines("electric").empty());
    RA2_CHECK(!arenaFlavorIntroLines("skull").empty());

    int verifiedFiles = 0;
    namespace fs = std::filesystem;
    std::error_code ec;
    if (ctx.env.hasStock() && fs::is_directory(ctx.env.stockRoot / "Sounds" / "announcers", ec)) {
        auto checkList = [&](const std::vector<std::string>& list) {
            for (const std::string& rel : list) {
                std::string norm = rel;
                std::replace(norm.begin(), norm.end(), '\\', '/');
                RA2_CHECK_MSG(fs::is_regular_file(ctx.env.stockRoot / norm, ec), "missing stock audio: " << rel);
                if (fs::is_regular_file(ctx.env.stockRoot / norm, ec)) ++verifiedFiles;
            }
        };
        checkList(readyLines());
        checkList(beginLines());
        checkList(endLines());
        checkList(introMusicTracks());
        checkList({std::string(matchEndMusicTrack())});
        for (const char* ar : {"bridge", "clawtop", "combat", "compressor", "electric",
                               "flextop", "half", "hilltop", "lumazone", "octagon",
                               "parkinglot", "skull", "custom_fallback"}) {
            checkList(arenaWelcomeLines(ar));
            checkList(arenaFlavorIntroLines(ar));
        }
        const fs::path mainMusic = ctx.env.stockRoot / "Music" / "Main UI" / "Enter the Battlefield.mp3";
        RA2_CHECK_MSG(fs::is_regular_file(mainMusic, ec), "missing Main UI music");
        if (fs::is_regular_file(mainMusic, ec)) ++verifiedFiles;
    }
    ctx.setNote(fmtNote("catalogFiles=%d", verifiedFiles));
}

RA2_TEST(audio, music_playlist, Unit) {
    namespace fs = std::filesystem;
    ScopedTempDir tmp("music");
    std::error_code ec;
    fs::create_directories(tmp / "Music" / "Main UI", ec);
    auto touch = [&](const char* name) {
        std::FILE* f = std::fopen((tmp / "Music" / "Main UI" / name).string().c_str(), "wb");
        if (f) std::fclose(f);
    };
    touch("Zeta.mp3");
    touch("alpha.mp3");
    touch("Beta.MP3");
    touch("vssver.scc");
    touch("Thumbs.db");

    const auto res = ra2::audio::scanMusicFolder(tmp.path().string(), "Main UI");
    RA2_REQUIRE_EQ(res.size(), size_t{3});
    RA2_CHECK_EQ(res[0], std::string("Music/Main UI/alpha.mp3"));
    RA2_CHECK_EQ(res[1], std::string("Music/Main UI/Beta.MP3"));
    RA2_CHECK_EQ(res[2], std::string("Music/Main UI/Zeta.mp3"));
    RA2_CHECK(ra2::audio::scanMusicFolder(tmp.path().string(), "DoesNotExist").empty());
}

RA2_TEST(integration, music_folders, StockAssets) {
    namespace fs = std::filesystem;
    const fs::path root = ctx.env.decompOrStockRoot();
    RA2_SKIP_IF(root.empty(), "Stock/Decompiled Music directory not found");
    std::error_code ec;
    RA2_SKIP_IF(!fs::is_directory(root / "Music" / "Main UI", ec), "Music/Main UI missing");

    const std::string stockRoot = root.string();
    const auto stockMain = ra2::audio::scanMusicFolder(stockRoot, "Main UI");
    const auto stockHq = ra2::audio::scanMusicFolder(stockRoot, "Team HQ");
    const auto stockWork = ra2::audio::scanMusicFolder(stockRoot, "Workshop");
    RA2_REQUIRE_EQ(stockMain.size(), size_t{1});
    RA2_CHECK_EQ(stockMain[0], std::string("Music/Main UI/Enter the Battlefield.mp3"));
    RA2_REQUIRE_EQ(stockHq.size(), size_t{1});
    RA2_CHECK_EQ(stockHq[0], std::string("Music/Team HQ/Robot Tribal Dance.mp3"));
    RA2_REQUIRE_EQ(stockWork.size(), size_t{1});
    RA2_CHECK_EQ(stockWork[0], std::string("Music/Workshop/Deep inside the Bot Lab.mp3"));
    RA2_CHECK(ra2::audio::scanMusicFolder(stockRoot, "DoesNotExist").empty());

    bool dslChecked = false;
    if (ctx.env.hasDsl() && fs::is_directory(ctx.env.dslRoot / "Music" / "Main UI", ec)) {
        dslChecked = true;
        const std::string dslRoot = ctx.env.dslRoot.string();
        const auto dslMain = ra2::audio::scanMusicFolder(dslRoot, "Main UI");
        const auto dslHq = ra2::audio::scanMusicFolder(dslRoot, "Team HQ");
        const auto dslWork = ra2::audio::scanMusicFolder(dslRoot, "Workshop");
        RA2_REQUIRE_EQ(dslMain.size(), size_t{3});
        RA2_CHECK_EQ(dslMain[0], std::string("Music/Main UI/ADSLTC.mp3"));
        RA2_CHECK_EQ(dslMain[1], std::string("Music/Main UI/dsl-DiE oXide.mp3"));
        RA2_CHECK_EQ(dslMain[2], std::string("Music/Main UI/Enter the Battlefield.mp3"));
        RA2_REQUIRE_EQ(dslHq.size(), size_t{2});
        RA2_CHECK_EQ(dslHq[0], std::string("Music/Team HQ/a DiE.oXide-NoNameRMX.mp3"));
        RA2_CHECK_EQ(dslHq[1], std::string("Music/Team HQ/Robot Tribal Dance.mp3"));
        RA2_REQUIRE_EQ(dslWork.size(), size_t{2});
        RA2_CHECK_EQ(dslWork[0], std::string("Music/Workshop/a_DiE.oXide.mp3"));
        RA2_CHECK_EQ(dslWork[1], std::string("Music/Workshop/Deep inside the Bot Lab.mp3"));

        ra2::audio::MusicPlaylist pl;
        RA2_CHECK(pl.startFolder(dslRoot, "main ui", 0.42f));
        RA2_CHECK(pl.isFolderActive("Main UI"));
        RA2_CHECK(!pl.isSingleTrackLooping());
        RA2_CHECK_EQ(pl.currentTrack(), std::string("Music/Main UI/ADSLTC.mp3"));
        RA2_CHECK_EQ(pl.advance(), std::string("Music/Main UI/dsl-DiE oXide.mp3"));
        RA2_CHECK_EQ(pl.advance(), std::string("Music/Main UI/Enter the Battlefield.mp3"));
        RA2_CHECK_EQ(pl.advance(), std::string("Music/Main UI/ADSLTC.mp3"));
        RA2_CHECK(pl.startFolder(dslRoot, "Main UI", 0.50f));
        RA2_CHECK_EQ(pl.currentTrack(), std::string("Music/Main UI/ADSLTC.mp3"));

        ra2::audio::MusicPlaylist spl;
        RA2_CHECK(spl.startFolder(stockRoot, "Main UI", 0.42f));
        RA2_CHECK(spl.isSingleTrackLooping());
    }
    ctx.setNote(fmtNote("dsl=%s", dslChecked ? "3/2/2" : "skip"));
}

RA2_TEST(config, install_scan_unicode_and_safety, Unit) {
    namespace fs = std::filesystem;
    ScopedTempDir tmp("ra2_install_scan");
    std::error_code ec;

    const fs::path root = tmp.path();
    const fs::path mockRa2 = root / "MockRA2";
    const fs::path exeDir = mockRa2 / "RA2_Simtest";
    const fs::path unicodeSibling = root / std::filesystem::path(u8"\u65E5\u672C\u8A9E_\u0422\u0435\u0441\u0442_\U0001F3AE");
    const fs::path partialDir = root / "IncompleteRA2";

    fs::create_directories(mockRa2 / "Components", ec);
    fs::create_directories(mockRa2 / "AI", ec);
    fs::create_directories(mockRa2 / "Arenas", ec);
    fs::create_directories(exeDir, ec);
    fs::create_directories(unicodeSibling, ec);
    fs::create_directories(partialDir / "Components", ec);
    fs::create_directories(partialDir / "AI", ec);

    RA2_CHECK(ra2::looksLikeGameRoot(mockRa2));
    RA2_CHECK(!ra2::looksLikeGameRoot(partialDir));
    RA2_CHECK(!ra2::looksLikeGameRoot(unicodeSibling));

    // Pass exeDir with a trailing separator (matches GetApplicationDirectory()).
    const fs::path exeDirWithSlash = fs::path(exeDir.wstring() + L"\\");
    std::vector<fs::path> autoFound;
    const auto found = ra2::scanGameRootCandidates(exeDirWithSlash, exeDirWithSlash, {}, &autoFound);
    RA2_REQUIRE_EQ(found.size(), size_t{1});
    RA2_REQUIRE_EQ(autoFound.size(), size_t{1});
    std::error_code eqEc;
    RA2_CHECK(fs::equivalent(found[0], mockRa2, eqEc) && !eqEc);

    // Calling safePathToString on the Unicode sibling must never throw.
    const std::string uniStr = ra2::safePathToString(unicodeSibling);
    RA2_CHECK(!uniStr.empty());

    // Passing exeDir as a child of cwd must deduplicate overlapping ancestor/sibling scans cleanly.
    std::vector<fs::path> autoDedup;
    const auto foundDedup = ra2::scanGameRootCandidates(exeDirWithSlash, mockRa2, {}, &autoDedup);
    RA2_REQUIRE_EQ(foundDedup.size(), size_t{1});
    RA2_REQUIRE_EQ(autoDedup.size(), size_t{1});
    RA2_CHECK(fs::equivalent(foundDedup[0], mockRa2, eqEc) && !eqEc);
}

RA2_TEST(config, cfz_index_names_matches_full_load, Unit) {
    if (!ctx.env.hasStock()) {
        ctx.skip("stock Components.cfz not present");
        return;
    }
    const std::filesystem::path cfzPath = ctx.env.stockRoot / "Components.cfz";
    const auto fullEntries = ra2::loadCfzFile(cfzPath.string());
    const auto indexNames = ra2::loadCfzIndexNames(cfzPath);
    RA2_CHECK_GE(static_cast<int>(indexNames.size()), 135);
    RA2_REQUIRE_EQ(indexNames.size(), fullEntries.size());
    for (size_t i = 0; i < indexNames.size(); ++i) {
        RA2_REQUIRE_EQ(indexNames[i], fullEntries[i].name);
    }
}

RA2_TEST(config, cfz_uncompressed_index, Unit) {
    // Minimal synthetic CFL3 archive with flag == 0 (uncompressed index) and 1 empty entry ("readme.txt").
    const std::string entryName = "readme.txt";
    std::vector<std::uint8_t> bytes;
    auto pushU16 = [&](std::uint16_t v) {
        bytes.push_back(static_cast<std::uint8_t>(v & 0xFFu));
        bytes.push_back(static_cast<std::uint8_t>((v >> 8) & 0xFFu));
    };
    auto pushU32 = [&](std::uint32_t v) {
        bytes.push_back(static_cast<std::uint8_t>(v & 0xFFu));
        bytes.push_back(static_cast<std::uint8_t>((v >> 8) & 0xFFu));
        bytes.push_back(static_cast<std::uint8_t>((v >> 16) & 0xFFu));
        bytes.push_back(static_cast<std::uint8_t>((v >> 24) & 0xFFu));
    };
    const std::uint32_t entryOffset = 12u;
    const std::uint32_t indexOffset = 20u;  // 12-byte header + 8-byte empty entry header
    const std::uint32_t indexUsize = static_cast<std::uint32_t>(14u + entryName.size());
    bytes.insert(bytes.end(), {'C', 'F', 'L', '3'});
    pushU32(indexOffset);
    pushU32(indexUsize);
    // Entry at offset 12: csize=0, usize=0 (empty file)
    pushU32(0u);
    pushU32(0u);
    // Uncompressed index at offset 20: flag=0, usize=indexUsize, record
    pushU32(0u);
    pushU32(indexUsize);
    pushU32(0u);            // entry usize
    pushU32(entryOffset);   // entry offset
    pushU32(0u);            // entry flag
    pushU16(static_cast<std::uint16_t>(entryName.size()));
    bytes.insert(bytes.end(), entryName.begin(), entryName.end());
    pushU32(indexOffset);   // footer offset (matches real CFZ layout)
    bytes.insert(bytes.end(), {'3', 'C', 'F', 'L'});

    const auto synthEntries = ra2::loadCfz(bytes);
    RA2_REQUIRE_EQ(synthEntries.size(), size_t{1});
    RA2_REQUIRE_EQ(synthEntries[0].name, entryName);
    RA2_CHECK(synthEntries[0].data.empty());

    namespace fs = std::filesystem;
    std::error_code ec;
    const fs::path rwCfz = ctx.env.repoRoot / "RA2 RW2004" / "Components.cfz";
    if (fs::is_regular_file(rwCfz, ec)) {
        const auto entries = ra2::loadCfzFile(rwCfz.string());
        const auto names = ra2::loadCfzIndexNames(rwCfz);
        RA2_REQUIRE_EQ(entries.size(), size_t{1});
        RA2_REQUIRE_EQ(names.size(), size_t{1});
        RA2_REQUIRE_EQ(entries[0].name, std::string("readme.txt"));
        RA2_REQUIRE_EQ(names[0], std::string("readme.txt"));
        RA2_CHECK(!entries[0].data.empty());
    }
}

RA2_TEST(audio, long_sound_routes_to_music_bus, Unit) {
    using ra2::audio::AudioBus;
    using ra2::audio::resolveAudioBusForDuration;

    RA2_CHECK(resolveAudioBusForDuration(AudioBus::Sfx, 19.9f) == AudioBus::Sfx);
    RA2_CHECK(resolveAudioBusForDuration(AudioBus::Sfx, 20.0f) == AudioBus::Sfx);
    RA2_CHECK(resolveAudioBusForDuration(AudioBus::Sfx, 20.1f) == AudioBus::Music);
    RA2_CHECK(resolveAudioBusForDuration(AudioBus::Sfx, 185.0f) == AudioBus::Music);
    RA2_CHECK(resolveAudioBusForDuration(AudioBus::Crowd, 18.6f) == AudioBus::Crowd);
    RA2_CHECK(resolveAudioBusForDuration(AudioBus::Crowd, 119.8f) == AudioBus::Music);
    RA2_CHECK(resolveAudioBusForDuration(AudioBus::Music, 5.0f) == AudioBus::Music);

    // Synthetic RIFF/WAVE header: 44100 Hz, 2ch, 16-bit PCM (byteRate = 176400), 25s data payload.
    unsigned char hdr[44]{};
    auto wr16 = [&](size_t o, std::uint16_t v) {
        hdr[o + 0] = static_cast<unsigned char>(v & 0xFFu);
        hdr[o + 1] = static_cast<unsigned char>((v >> 8) & 0xFFu);
    };
    auto wr32 = [&](size_t o, std::uint32_t v) {
        hdr[o + 0] = static_cast<unsigned char>(v & 0xFFu);
        hdr[o + 1] = static_cast<unsigned char>((v >> 8) & 0xFFu);
        hdr[o + 2] = static_cast<unsigned char>((v >> 16) & 0xFFu);
        hdr[o + 3] = static_cast<unsigned char>((v >> 24) & 0xFFu);
    };
    std::memcpy(hdr + 0, "RIFF", 4);
    wr32(4, 36u + 4410000u);
    std::memcpy(hdr + 8, "WAVE", 4);
    std::memcpy(hdr + 12, "fmt ", 4);
    wr32(16, 16u);
    wr16(20, 1u);
    wr16(22, 2u);
    wr32(24, 44100u);
    wr32(28, 176400u);
    wr16(32, 4u);
    wr16(34, 16u);
    std::memcpy(hdr + 36, "data", 4);
    wr32(40, 4410000u);
    RA2_CHECK_NEAR(ra2::audio::probeWavDurationFromHeader(hdr, sizeof(hdr)), 25.0f, 1e-3f);

    namespace fs = std::filesystem;
    std::error_code ec;
    const fs::path rwStomp = ctx.env.repoRoot / "RA2 RW2004" / "Sounds" / "crowd" / "stompstompclap.wav";
    const fs::path rwNormal = ctx.env.repoRoot / "RA2 RW2004" / "Sounds" / "crowd" / "normal_loop.wav";
    if (fs::is_regular_file(rwStomp, ec)) {
        RA2_CHECK_GT(ra2::audio::probeWavFileDurationSec(rwStomp.string()), 20.0f);
    }
    if (fs::is_regular_file(rwNormal, ec)) {
        const float normalDur = ra2::audio::probeWavFileDurationSec(rwNormal.string());
        RA2_CHECK_GT(normalDur, 1.0f);
        RA2_CHECK_LT(normalDur, 20.0f);
    }
    RA2_CHECK(!ra2::audio::isLongSingleCountdownClip(0.232f));  // Stock
    RA2_CHECK(!ra2::audio::isLongSingleCountdownClip(0.901f));  // DSL
    RA2_CHECK(!ra2::audio::isLongSingleCountdownClip(1.295f));  // slightly > 1s
    RA2_CHECK(ra2::audio::isLongSingleCountdownClip(5.170f));   // RW2004 / RW Mod+
}
