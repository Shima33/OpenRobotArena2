// ArenaScriptHost adapter implementation extracted from simtest/main.cpp.
#include "sim_script_host.hpp"

#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstdio>
#include <filesystem>
#include <string>
#include <vector>

#include "ui_widgets.hpp"

namespace fs = std::filesystem;
using namespace ra2;

std::string SimArenaScriptHost::lowStr(std::string s) {
    std::transform(s.begin(), s.end(), s.begin(), [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
    return s;
}

std::string SimArenaScriptHost::resolveAssetPath(const std::string& relPath) const {
    std::string n = relPath;
    for (char& c : n) if (c == '\\') c = '/';
    std::error_code ec;
    for (const std::string& r : moduleSearchRoots()) {
        fs::path p1 = fs::path(r) / n;
        if (fs::is_regular_file(p1, ec)) return p1.string();
        fs::path p2 = fs::path(r) / "Arenas" / n;
        if (fs::is_regular_file(p2, ec)) return p2.string();
    }
    return {};
}

ra2::sim::BodyId SimArenaScriptHost::findArenaBody(const std::string& name) const {
    const std::string ln = lowStr(name);
    for (size_t i = 0; i < arena.dynBodies.size() && i < arenaDynBodies.size(); ++i) {
        if (lowStr(arena.dynBodies[i].name) == ln) return arenaDynBodies[i];
    }
    for (size_t i = 0; i < arena.staticSubBodies.size() && i < arenaStaticSubBodies.size(); ++i) {
        if (lowStr(arena.staticSubBodies[i].name) == ln) return arenaStaticSubBodies[i];
    }
    return ra2::sim::kInvalidBody;
}

void SimArenaScriptHost::setBodyPinned(ra2::sim::BodyId body, bool pinned) {
    if (physics) physics->setBodyPinned(body, pinned);
}

void SimArenaScriptHost::setBodyActive(ra2::sim::BodyId body, bool active) {
    if (physics) physics->setBodyActive(body, active);
}

void SimArenaScriptHost::setBodySubMaterial(ra2::sim::BodyId body, const ra2::sim::PhysicsWorld::ArenaSubMaterial& mat) {
    if (physics) physics->setArenaBodySubMaterial(body, mat);
}

int SimArenaScriptHost::registerSoundTag(const std::string& relPath) {
    if (relPath.empty()) return -1;
    std::string norm = relPath;
    for (char& c : norm) if (c == '/') c = '\\';
    const std::string ln = lowStr(norm);
    for (size_t i = 0; i < soundTags.size(); ++i) {
        if (lowStr(soundTags[i]) == ln) return static_cast<int>(i);
    }
    soundTags.push_back(std::move(norm));
    return static_cast<int>(soundTags.size()) - 1;
}

ra2::sim::PhysicsWorld::ConstraintId SimArenaScriptHost::getOrCreateArenaHinge(const std::string& hingeName) {
    if (!physics) return -1;
    const std::string ln = lowStr(hingeName);
    auto it = hingeCache.find(ln);
    if (it != hingeCache.end()) return it->second;
    for (const GmfHinge& hg : arena.hinges) {
        if (lowStr(hg.name) != ln) continue;
        ra2::sim::BodyId ba = findArenaBody(hg.b1);
        ra2::sim::BodyId bb = findArenaBody(hg.b2);
        const bool reversedStatic = (bb == ra2::sim::kInvalidBody && ba != ra2::sim::kInvalidBody);
        if (reversedStatic) std::swap(ba, bb);
        if (bb == ra2::sim::kInvalidBody || ba == bb) break;
        const ra2::sim::V3 pt = ra2::script::ra2PointToPhys({hg.point.x, hg.point.y, hg.point.z});
        ra2::sim::V3 ax = ra2::script::ra2AxisToPhys({hg.axis.x, hg.axis.y, hg.axis.z});
        float lo = hg.minLimit;
        float hi = hg.maxLimit;
        if (reversedStatic) {
            ax = {-ax.x, -ax.y, -ax.z};
            std::swap(lo, hi);
            lo = -lo;
            hi = -hi;
        }
        const std::string& childName = reversedStatic ? hg.b1 : hg.b2;
        bool negAxisB = false;
        for (const auto& d : arena.dynBodies) {
            if (lowStr(d.name) == lowStr(childName)) {
                const Mat4& tm = d.gmfTm;
                const float bx = hg.axis.x * tm.m[0][0] + hg.axis.y * tm.m[0][1] + hg.axis.z * tm.m[0][2];
                const float by = hg.axis.x * tm.m[1][0] + hg.axis.y * tm.m[1][1] + hg.axis.z * tm.m[1][2];
                const float bz = hg.axis.x * tm.m[2][0] + hg.axis.y * tm.m[2][1] + hg.axis.z * tm.m[2][2];
                negAxisB = (bx < -0.5f || by < -0.5f || bz < -0.5f);
                break;
            }
        }
        const auto cid = physics->addArenaHinge(ba, bb, pt, ax, hg.isLimited, lo, hi, hg.friction, negAxisB);
        const std::string& staticParentName = reversedStatic ? hg.b2 : hg.b1;
        if (cid >= 0 && ba == ra2::sim::kInvalidBody && !staticParentName.empty() &&
            arenaStaticBody != ra2::sim::kInvalidBody) {
            physics->disableBodyPairCollision(arenaStaticBody, bb);
        }
        hingeCache[ln] = cid;
        return cid;
    }
    return -1;
}

void SimArenaScriptHost::setHingePower(ra2::sim::PhysicsWorld::ConstraintId c, float v, float g) {
    if (physics) physics->setArenaHingePower(c, v, g);
}

void SimArenaScriptHost::setHingeDirection(ra2::sim::PhysicsWorld::ConstraintId c, int d) {
    if (physics) physics->setArenaHingeDirection(c, d);
}

void SimArenaScriptHost::setHingeLock(ra2::sim::PhysicsWorld::ConstraintId c, bool l) {
    if (physics) physics->setArenaHingeLock(c, l);
}

void SimArenaScriptHost::setHingeAutoLocks(ra2::sim::PhysicsWorld::ConstraintId c, bool mn, bool mx) {
    if (physics) physics->setArenaHingeAutoLocks(c, mn, mx);
}

void SimArenaScriptHost::setHingeLimits(ra2::sim::PhysicsWorld::ConstraintId c, float lo, float hi) {
    if (physics) physics->setArenaHingeLimits(c, lo, hi);
}

void SimArenaScriptHost::applyHingeTorque(ra2::sim::PhysicsWorld::ConstraintId c, float t) {
    if (physics) physics->applyArenaHingeTorque(c, t);
}

void SimArenaScriptHost::setPrismaticPower(ra2::sim::PhysicsWorld::ConstraintId c, float v, float g) {
    if (physics) physics->setArenaPrismaticPower(c, v, g);
}

void SimArenaScriptHost::setPrismaticDirection(ra2::sim::PhysicsWorld::ConstraintId c, int d) {
    if (physics) physics->setArenaPrismaticDirection(c, d);
}

void SimArenaScriptHost::setPrismaticLock(ra2::sim::PhysicsWorld::ConstraintId c, bool l) {
    if (physics) physics->setArenaPrismaticLock(c, l);
}

void SimArenaScriptHost::setPrismaticAutoLock(ra2::sim::PhysicsWorld::ConstraintId c, bool a) {
    if (physics) physics->setArenaPrismaticAutoLock(c, a);
}

void SimArenaScriptHost::applyPrismaticForce(ra2::sim::PhysicsWorld::ConstraintId c, float f) {
    if (physics) physics->applyArenaPrismaticForce(c, f);
}

void SimArenaScriptHost::registerZoneCallback(const std::string& zoneName, int callbackId) {
    const std::string ln = lowStr(zoneName);
    for (auto& z : arena.zones) {
        if (lowStr(z.name) == ln) z.callbackId = callbackId;
    }
}

void SimArenaScriptHost::removeArenaXtra(const std::string& tag) {
    pendingXtraOps.push_back({false, tag, {}, {}, {}});
}

bool SimArenaScriptHost::isEliminated(int botIdx) const {
    return botIdx < 0 || botIdx >= static_cast<int>(sim.size()) || sim[botIdx].eliminated;
}

void SimArenaScriptHost::eliminatePlayer(int botIdx) {
    if (botIdx >= 0 && botIdx < static_cast<int>(sim.size())) pendingElims.push_back(botIdx);
}

void SimArenaScriptHost::addPoints(int botIdx, int pts) {
    if (botIdx >= 0 && botIdx < static_cast<int>(sim.size())) pendingPts.emplace_back(botIdx, pts);
}

ra2::sim::V3 SimArenaScriptHost::getBotLocationPhys(int botIdx) const {
    if (!physics || botIdx < 0 || botIdx >= static_cast<int>(sim.size()) ||
        sim[botIdx].dropBody == ra2::sim::kInvalidBody) return {};
    return physics->position(sim[botIdx].dropBody);
}

float SimArenaScriptHost::getBotHeadingRad(int botIdx) const {
    if (botIdx < 0 || botIdx >= static_cast<int>(sim.size())) return 0.f;
    return std::atan2(-sim[botIdx].nfx, -sim[botIdx].nfz);
}

float SimArenaScriptHost::getBotWeightKg(int botIdx) const {
    if (!physics || botIdx < 0 || botIdx >= static_cast<int>(sim.size())) return 0.f;
    float sum = 0.f;
    for (ra2::sim::BodyId bid : sim[botIdx].simBodies) {
        if (bid != ra2::sim::kInvalidBody) sum += physics->ra2Mass(bid);
    }
    return sum;
}

float SimArenaScriptHost::getBotCompHealthRatio(int botIdx, int compIdx) const {
    if (botIdx < 0 || botIdx >= static_cast<int>(sim.size())) return 1.f;
    const auto& cs = sim[botIdx].combat.comps;
    if (compIdx < 0 || compIdx >= static_cast<int>(cs.size())) return 1.f;
    return std::clamp(cs[compIdx].curHp / std::max(1.f, cs[compIdx].maxHp), 0.f, 1.f);
}

std::string SimArenaScriptHost::getGameTypeName() const {
    switch (matchType) {
        case MatchType::KingOfTheHill: return "KING OF THE HILL";
        case MatchType::BattleRoyal:
        case MatchType::Rumble:
        case MatchType::Annihilator: return "BATTLE ROYAL";
        case MatchType::TeamMatch: return "TEAM MATCH";
        case MatchType::Tabletop: return "TABLETOP";
        case MatchType::Deathmatch:
        default: return "DEATHMATCH";
    }
}

void SimArenaScriptHost::applyBotDamage(int botIdx, int compIdx, float amount, ra2::sim::V3 physHitPt) {
    if (botIdx >= 0 && botIdx < static_cast<int>(sim.size())) {
        pendingDmg.push_back({botIdx, compIdx, amount, physHitPt});
    }
}

void SimArenaScriptHost::applyBotForce(int botIdx, ra2::sim::V3 physForce) {
    if (physics && botIdx >= 0 && botIdx < static_cast<int>(sim.size()) &&
        sim[botIdx].dropBody != ra2::sim::kInvalidBody) {
        physics->applyBodyWorldForce(sim[botIdx].dropBody, physForce);
    }
}

void SimArenaScriptHost::applyBotZap(int botIdx, int arcCount, float durationSec) {
    if (botIdx >= 0 && botIdx < static_cast<int>(sim.size())) {
        pendingZaps.push_back({botIdx, arcCount, durationSec});
    }
}

int SimArenaScriptHost::createSound(const std::string& relPath, bool threeD, ra2::sim::V3 physPos) {
    std::string p = relPath;
    for (char& c : p) if (c == '/') c = '\\';
    scriptSounds.push_back({std::move(p), threeD, physPos, ra2::audio::AudioEngine::kInvalidLoop, false, threeD ? 0.55f : 0.35f});
    return static_cast<int>(scriptSounds.size());
}

void SimArenaScriptHost::playSound(int handle) {
    if (!audio.isEnabled() || isMatchPaused() || handle <= 0 || handle > static_cast<int>(scriptSounds.size())) return;
    const auto& e = scriptSounds[handle - 1];
    if (e.threeD) audio.play3D(e.path, {e.pos.x, e.pos.y, e.pos.z}, 0.72f, 1.f, 6.f, 55.f);
    else audio.play2D(e.path, 0.55f, 1.f, ra2::audio::AudioBus::Sfx);
}

void SimArenaScriptHost::loopSound(int handle) {
    if (handle <= 0 || handle > static_cast<int>(scriptSounds.size())) return;
    auto& e = scriptSounds[handle - 1];
    e.active = true;
    e.baseGain = e.threeD ? 0.55f : 0.35f;
}

void SimArenaScriptHost::stopSound(int handle) {
    if (handle <= 0 || handle > static_cast<int>(scriptSounds.size())) return;
    auto& e = scriptSounds[handle - 1];
    e.active = false;
    if (e.loopId != ra2::audio::AudioEngine::kInvalidLoop) {
        audio.setLoopState(e.loopId, false, 0.f, 1.f, 0.5f);
    }
}

void SimArenaScriptHost::removeSound(int handle) {
    if (handle <= 0 || handle > static_cast<int>(scriptSounds.size())) return;
    auto& e = scriptSounds[handle - 1];
    e.active = false;
    if (e.loopId != ra2::audio::AudioEngine::kInvalidLoop) {
        audio.destroyLoop(e.loopId);
        e.loopId = ra2::audio::AudioEngine::kInvalidLoop;
    }
}

void SimArenaScriptHost::fadeInSound(int handle, int volMb, int ms) {
    (void)ms;
    if (handle <= 0 || handle > static_cast<int>(scriptSounds.size())) return;
    auto& e = scriptSounds[handle - 1];
    e.baseGain = std::clamp(std::pow(10.f, static_cast<float>(volMb) / 2000.f) * 0.5f, 0.05f, 0.85f);
    e.active = true;
}

void SimArenaScriptHost::fadeOutSound(int handle, int ms) {
    (void)ms;
    if (handle <= 0 || handle > static_cast<int>(scriptSounds.size())) return;
    auto& e = scriptSounds[handle - 1];
    e.active = false;
    if (e.loopId != ra2::audio::AudioEngine::kInvalidLoop) {
        audio.setLoopState(e.loopId, false, 0.f, 1.f, 0.5f);
    }
}

void SimArenaScriptHost::setSoundVolume(int handle, int volMb, int ms) {
    (void)ms;
    if (handle <= 0 || handle > static_cast<int>(scriptSounds.size())) return;
    auto& e = scriptSounds[handle - 1];
    e.baseGain = std::clamp(std::pow(10.f, static_cast<float>(volMb) / 2000.f) * 0.5f, 0.f, 0.85f);
    e.active = (e.baseGain > 1e-3f);
    if (!e.active && e.loopId != ra2::audio::AudioEngine::kInvalidLoop) {
        audio.setLoopState(e.loopId, false, 0.f, 1.f, 0.5f);
    }
}

void SimArenaScriptHost::updateLoops(bool activeMatch, bool matchOver, bool paused, float timeScale, float dt) {
    musicFadingOut = false;
    const float pitch = std::clamp(timeScale, 0.25f, 2.0f);
    const float cdt = std::clamp(dt, 0.0f, 0.1f);
    constexpr float kMusicFadeOutSec = 1.5f;
    for (auto& e : scriptSounds) {
        if (!audio.isEnabled() || paused) {
            if (e.loopId != ra2::audio::AudioEngine::kInvalidLoop) {
                audio.setLoopState(e.loopId, false, 0.f, pitch, 0.5f);
            }
        } else if (activeMatch && !matchOver && e.active) {
            e.fadeMult = 1.0f;
            if (e.loopId == ra2::audio::AudioEngine::kInvalidLoop) {
                e.loopId = audio.createLoop(e.path, 0.f, ra2::audio::AudioBus::Sfx);
            }
            if (e.loopId != ra2::audio::AudioEngine::kInvalidLoop) {
                if (e.threeD) audio.setLoop3D(e.loopId, true, {e.pos.x, e.pos.y, e.pos.z}, e.baseGain, pitch, 6.f, 55.f);
                else audio.setLoopState(e.loopId, true, e.baseGain, pitch, 0.5f);
            }
        } else if (activeMatch && matchOver && e.active && e.loopId != ra2::audio::AudioEngine::kInvalidLoop) {
            const bool isMusic = (audio.clipDurationSec(e.path) > ra2::audio::kLongSoundMusicThresholdSec);
            if (isMusic && e.fadeMult > 0.f) {
                e.fadeMult = std::max(0.f, e.fadeMult - cdt / kMusicFadeOutSec);
                const float fadedGain = e.baseGain * e.fadeMult * e.fadeMult;
                if (e.fadeMult > 0.01f && fadedGain > 1e-3f) {
                    musicFadingOut = true;
                    if (e.threeD) audio.setLoop3D(e.loopId, true, {e.pos.x, e.pos.y, e.pos.z}, fadedGain, pitch, 6.f, 55.f);
                    else audio.setLoopState(e.loopId, true, fadedGain, pitch, 0.5f);
                } else {
                    e.fadeMult = 0.f;
                    audio.setLoopState(e.loopId, false, 0.f, pitch, 0.5f);
                }
            } else {
                audio.setLoopState(e.loopId, false, 0.f, pitch, 0.5f);
            }
        } else {
            e.fadeMult = 1.0f;
            if (e.loopId != ra2::audio::AudioEngine::kInvalidLoop) {
                audio.setLoopState(e.loopId, false, 0.f, pitch, 0.5f);
            }
        }
    }
}

void SimArenaScriptHost::destroyAll() {
    musicFadingOut = false;
    for (auto& e : scriptSounds) {
        if (e.loopId != ra2::audio::AudioEngine::kInvalidLoop) {
            audio.destroyLoop(e.loopId);
            e.loopId = ra2::audio::AudioEngine::kInvalidLoop;
        }
    }
    scriptSounds.clear();
    hingeCache.clear();
    soundTags.clear();
    pendingDmg.clear();
    pendingZaps.clear();
    pendingXtraOps.clear();
    pendingPts.clear();
    pendingElims.clear();
}
