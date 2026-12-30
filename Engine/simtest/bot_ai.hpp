// Port of the stock game's movement AI (AI\__init__.py SuperAI + AI\Tactics.py), driven by the .bot bindings.
// The brain ticks at 8 Hz, picks the best-scoring tactic once a second and outputs throttle / turn in [-100, 100].
// Not ported yet: weapon firing, smart zones, path-finding (straight lines), hazards, edge avoidance, unstick / invert.
#pragma once
#include <algorithm>
#include <atomic>
#include <cmath>
#include <memory>
#include <string>
#include <vector>

#include "nav_grid.hpp"

namespace botai {

struct Vec { float x = 0, z = 0; };
inline Vec operator-(Vec a, Vec b) { return {a.x - b.x, a.z - b.z}; }
inline Vec operator+(Vec a, Vec b) { return {a.x + b.x, a.z + b.z}; }
inline Vec operator*(Vec a, float s) { return {a.x * s, a.z * s}; }
inline float length(Vec a) { return std::hypot(a.x, a.z); }

struct Enemy { int id = 0; Vec pos; bool human = false; float y = 0.f; Vec vel{0.f, 0.f}; };
struct HazardZone { Vec lo, hi; };

// What the bot can sense this tick. fwd is the unit vector the bot drives along for positive throttle.
struct Self {
    Vec pos, fwd;
    float speed = 0;     // signed, along fwd (m/s)
    float yawRate = 0;   // + = turning toward positive heading (rad/s)
    float time = 0;      // match time (s)
    float immobileFor = -1.f;  // seconds the immobility warning has been active; < 0 when no warning
    bool inSmartZone = false;  // true while any opponent overlaps this bot's weapon SmartZone
    bool inverted = false;     // true while chassis up vector points downward (up.y < 0)
    float y = 0;
};

struct Params {
    float topSpeed = 20.f, maxThrottle = 100.f, maxTurnSpeed = 2.5f, maxTurn = 60.f, radius = 1.f;
    float bodyRadius = 1.0f;  // physical XZ extent (half-width / arm reach) for NavGrid wall clearance
    float spinRange = 12.f;    // Spinner / DirectionalSpinner: spin up when an enemy is closer than this
    bool invertible = false;   // from Bindings.py / bot_bindings.tsv: if true, bot can drive upside-down
    bool whipAround = false;   // Whipper: continuous spin ("around") vs back-and-forth
    bool hasFlipper = false;   // True for Flipper AI or Rammer with a burst flipper/lifter
    bool carSteering = false;  // True for CarSteering / Steering rack bots ('car': True)
    bool useProfile = false;   // Data-driven flags extracted from AI/*.py class profile
    bool profNoBrain = false;
    bool profEngage = false;
    bool profCharge = false;
    bool profReorient = false;
    bool profSpinner = false;
    bool profWhipper = false;
    bool profFlipper = false;
    bool profWhipAnalog = false;  // Frenzy-style oscillating analog weapon channel instead of Turn(+-100)
    bool profFbs = false;
    float fbsRange = 12.f;
    bool fbsClockwise = false;
    float fbsChaseTime = 60.f;
};

struct KothInfo {
    bool active = false;
    Vec center{};
    float y = 0.f;
    float radius = 2.0f;
    bool selfInZone = false;
    int soleKingId = -1;
};

struct Output { float throttle = 0, turn = 0; bool spin = false; bool fire = false; bool selfRight = false; bool whipping = false; float whipAnalog = 0.f; };

class Brain {
public:
    static constexpr float kTickInterval = 1.f / 8.f;

    Brain(const std::string& aiName, const Params& p) : p_(p) {
        boostThrottle_ = p.maxThrottle;
        boostTurn_ = p.maxTurn;
        if (p.useProfile) {
            spinner_ = p.profSpinner;
            whipper_ = p.profWhipper;
            flipper_ = p.profFlipper || p.hasFlipper;
            fbs_ = p.profFbs;
            if (p.profNoBrain) return;
            if (p.profEngage) tactics_.push_back({kEngage});
            if (p.profReorient) tactics_.push_back({kReorient});
            if (p.profCharge || (!p.profEngage && !p.profReorient)) tactics_.push_back({kCharge});
            return;
        }
        spinner_ = aiName == "Spinner" || aiName == "DirectionalSpinner";
        whipper_ = aiName == "Whipper";
        flipper_ = (aiName == "Flipper") || p.hasFlipper;
        // Which tactics each AI class starts with (stock AI\*.py).
        const bool weaponClass = aiName == "Poker" || aiName == "Chopper" || aiName == "Flipper" || aiName == "Spinner" ||
                                 aiName == "DirectionalSpinner" || aiName == "Whipper";
        if (aiName == "NoBrain" || aiName == "SimpleWeapon") return;
        if (weaponClass) tactics_.push_back({kEngage});
        if (aiName == "Chopper") tactics_.push_back({kReorient});
        if (!weaponClass) tactics_.push_back({kCharge});
    }

    void setTickPhase(float phaseSecs) {
        acc_ = phaseSecs;
        orbitBreakStagger_ = std::fmod(std::fabs(phaseSecs) * 6.0f, 0.75f);
    }

    // Advances by dt; call every frame / physics step.
    Output step(float dt, const Self& self, const std::vector<Enemy>& enemies,
                const std::vector<HazardZone>& hazards = {}, const NavGrid* nav = nullptr,
                const KothInfo* koth = nullptr, std::atomic<int>* repathBudget = nullptr) {
        hazards_ = &hazards;
        nav_ = nav;
        koth_ = koth;
        repathBudget_ = repathBudget;
        invertedFor_ = self.inverted ? (invertedFor_ + dt) : 0.f;
        // Pulse self-right / immobile flip attempts so burst motors reset from Holding -> Idle cleanly.
        const bool wantSelfRight = !p_.invertible && invertedFor_ >= 0.25f &&
                                   (std::fmod(invertedFor_ - 0.25f, 1.5f) < 0.45f);
        if (self.immobileFor >= 0.f) {
            // Immobility warning: drop the current tactic, back out, and clear reorient state so we don't re-ram the same wall.
            Output o = out_;
            o.throttle = (static_cast<int>(self.immobileFor / 2.f) % 2 == 0) ? -p_.maxThrottle : p_.maxThrottle;
            o.turn = -std::clamp(self.yawRate * 20.f, -p_.maxTurn, p_.maxTurn);
            s_ = self;
            enemies_ = &enemies;
            bool escapedWall = false;
            if (nav_ && !nav_->empty()) {
                const int sIdx = nav_->findNearestNode(self.pos.x, self.y, self.pos.z);
                float ex = 0.f, ez = 0.f;
                if (sIdx >= 0 && nav_->nodes[sIdx].clearance < desiredClearanceCells() &&
                    nav_->wallEscapeDir(sIdx, ex, ez)) {
                    const float h = headingTo({self.pos.x + ex * 3.f, self.pos.z + ez * 3.f}, o.throttle < 0.f);
                    o.turn = std::clamp((h < 0.f ? -1.f : 1.f) * p_.maxTurn, -100.f, 100.f);
                    escapedWall = true;
                }
            }
            if (!escapedWall && !enemies.empty()) {
                float d = 0.f;
                if (const Enemy* e = nearestEnemy(d)) {
                    const float h = headingTo(e->pos, false);
                    o.turn = std::clamp((h < 0.f ? -1.f : 1.f) * p_.maxTurn, -100.f, 100.f);
                }
            }
            wallSnagT_ = 0.f;
            wallUnhookT_ = 0.f;
            orbitT_ = 0.f;
            orbitBreakUntil_ = -1.f;
            prevOrbitDist_ = -1.f;
            countdown_ = 0;
            lastKind_ = -1;
            timeOfLastGoodHit_ = self.time;
            for (Tactic& tc : tactics_) if (tc.kind == kReorient) { tc.hasDest = false; tc.timeStarted = self.time; }
            whipTimer_ = 0;
            path_.clear();
            pathIdx_ = 0;
            out_.throttle = 0; out_.turn = 0; out_.fire = false; out_.selfRight = false; out_.whipping = false;
            const bool immobileFlip = flipper_ && (std::fmod(self.immobileFor, 1.5f) < 0.45f);
            o.selfRight = wantSelfRight || immobileFlip;
            o.fire = self.inSmartZone || o.selfRight;
            o.whipping = false;
            if (p_.carSteering && o.throttle < -1.f) o.turn = -o.turn;
            return o;
        }
        // Early wall-unhook before the 3s immobility timer when a wide bot/arm snags against a wall.
        if (wallUnhookT_ > 0.f) {
            bool clearNow = self.inSmartZone;
            if (!clearNow && nav_ && !nav_->empty()) {
                const int sIdx = nav_->findNearestNode(self.pos.x, self.y, self.pos.z);
                if (sIdx >= 0 && nav_->nodes[sIdx].clearance >= desiredClearanceCells()) clearNow = true;
            }
            if (clearNow) {
                wallUnhookT_ = 0.f;
            } else {
                wallUnhookT_ = std::max(0.f, wallUnhookT_ - dt);
                s_ = self;
                const float fwdDot = self.fwd.x * wallEscapeVec_.x + self.fwd.z * wallEscapeVec_.z;
                const bool rev = (fwdDot <= 0.65f);
                const float h = headingTo(self.pos + wallEscapeVec_ * 3.f, rev);
                Output o = out_;
                o.throttle = rev ? -p_.maxThrottle : (p_.maxThrottle * 0.7f);
                o.turn = std::clamp((h < 0.f ? -1.f : 1.f) * p_.maxTurn, -100.f, 100.f);
                if (p_.carSteering && rev) o.turn = -o.turn;
                o.selfRight = wantSelfRight;
                o.fire = self.inSmartZone || wantSelfRight;
                o.whipping = false;
                return o;
            }
        } else if (nav_ && !nav_->empty() && !self.inSmartZone && !self.inverted &&
                   self.time >= wallUnhookCooldownUntil_ &&
                   (std::fabs(out_.throttle) > 25.f || std::fabs(out_.turn) > 25.f) &&
                   std::fabs(self.speed) < 0.35f && std::fabs(self.yawRate) < 0.25f) {
            const int sIdx = nav_->findNearestNode(self.pos.x, self.y, self.pos.z);
            float ex = 0.f, ez = 0.f;
            if (sIdx >= 0 && nav_->nodes[sIdx].clearance < desiredClearanceCells() &&
                nav_->wallEscapeDir(sIdx, ex, ez)) {
                wallSnagT_ += dt;
                if (wallSnagT_ >= 0.80f) {
                    wallUnhookT_ = 0.70f;
                    wallUnhookCooldownUntil_ = self.time + 2.5f;
                    wallSnagT_ = 0.f;
                    orbitT_ = 0.f;
                    orbitBreakUntil_ = -1.f;
                    prevOrbitDist_ = -1.f;
                    wallEscapeVec_ = {ex, ez};
                    path_.clear();
                    pathIdx_ = 0;
                    s_ = self;
                    const float fwdDot = self.fwd.x * ex + self.fwd.z * ez;
                    const bool rev = (fwdDot <= 0.65f);
                    const float h = headingTo(self.pos + wallEscapeVec_ * 3.f, rev);
                    Output o = out_;
                    o.throttle = rev ? -p_.maxThrottle : (p_.maxThrottle * 0.7f);
                    o.turn = std::clamp((h < 0.f ? -1.f : 1.f) * p_.maxTurn, -100.f, 100.f);
                    if (p_.carSteering && rev) o.turn = -o.turn;
                    o.selfRight = wantSelfRight;
                    o.fire = self.inSmartZone || wantSelfRight;
                    o.whipping = false;
                    return o;
                }
            } else {
                wallSnagT_ = 0.f;
            }
        } else {
            wallSnagT_ = 0.f;
        }
        acc_ += dt;
        while (acc_ >= kTickInterval) {
            acc_ -= kTickInterval;
            tick(self, enemies);
            if (p_.carSteering) {
                if (std::fabs(out_.turn) > 10.f && std::fabs(out_.throttle) < 45.f) {
                    float ed = 0.f;
                    const Enemy* ne = nearestEnemy(ed);
                    const bool revTurn = ne && ed < 4.5f && std::fabs(headingTo(ne->pos, false)) > 2.15f;
                    out_.throttle = revTurn ? -std::clamp(p_.maxThrottle * 0.75f, 65.f, 100.f)
                                            : std::clamp(p_.maxThrottle * 0.70f, 65.f, 100.f);
                }
                if (out_.throttle < -1.f) out_.turn = -out_.turn;
            }
            if (whipper_) {
                if (p_.profWhipAnalog && !p_.whipAround) {
                    if (self.inSmartZone) whipTimer_ = 8;
                    if (whipTimer_ > 0) {
                        out_.whipAnalog = (whipDir_ > 0) ? -1.f : 1.f;
                        throttle(0.f);
                        if (--whipDirCount_ < 0) {
                            whipDirCount_ = 4;
                            whipDir_ = -whipDir_;
                        }
                        --whipTimer_;
                        out_.whipping = true;
                    } else {
                        out_.whipAnalog = 0.f;
                        out_.whipping = false;
                    }
                } else if (p_.whipAround) {
                    if (self.inSmartZone) whipTimer_ = 4;
                    else if (whipTimer_ == 0) whipDir_ = -whipDir_;
                    if (whipTimer_ > 0) {
                        turn(whipDir_ > 0 ? 100.f : -100.f);
                        throttle(0.f);
                        --whipTimer_;
                        out_.whipping = true;
                    } else {
                        out_.whipping = false;
                    }
                } else {
                    if (self.inSmartZone) whipTimer_ = 4;
                    if (whipTimer_ > 0) {
                        turn(whipDir_ > 0 ? 100.f : -100.f);
                        throttle(0.f);
                        if (--whipDirCount_ < 0) {
                            whipDirCount_ = 2;
                            whipDir_ = -whipDir_;
                        }
                        --whipTimer_;
                        out_.whipping = true;
                    } else {
                        out_.whipping = false;
                    }
                }
            }
            if (fbs_) {
                float d = 0.f;
                const bool near = nearestEnemy(d) != nullptr;
                if (near && d < p_.fbsRange && self.time >= fbsChaseUntil_) {
                    turn(p_.fbsClockwise ? 100.f : -100.f);
                    fbsSpinElapsed_ += kTickInterval;
                    if (fbsSpinElapsed_ > p_.fbsChaseTime) {
                        fbsChaseUntil_ = self.time + 3.0f;
                        fbsSpinElapsed_ = 0.f;
                    }
                } else if (self.time >= fbsChaseUntil_) {
                    fbsSpinElapsed_ = 0.f;
                }
            }
            if (spinner_) {
                float d = 0.f;
                const bool near = nearestEnemy(d) != nullptr;
                out_.spin = near && d < p_.spinRange;
            }
        }
        out_.fire = self.inSmartZone || wantSelfRight;
        out_.selfRight = wantSelfRight;
        if (p_.profWhipAnalog && wantSelfRight && out_.whipAnalog == 0.f) {
            out_.whipAnalog = (static_cast<int>(invertedFor_ / 0.5f) % 2 == 0) ? -1.f : 1.f;
        }
        return out_;
    }

private:
    bool spinner_ = false;
    bool whipper_ = false;
    bool flipper_ = false;
    bool fbs_ = false;
    float fbsSpinElapsed_ = 0.f;
    float fbsChaseUntil_ = -1.f;
    int whipTimer_ = 0;
    int whipDir_ = 1;
    int whipDirCount_ = 2;
    float invertedFor_ = 0.f;
    enum Kind { kCharge, kEngage, kReorient };
    struct Tactic {
        Kind kind;
        float priority = 0;
        int targetId = -1;
        bool hasTarget = false;
        // Charge
        bool hasRegroup = false;
        Vec regroupPos;
        bool regroupDir = true;
        int regroupTime = 0;
        float regroupUntil = -1.f;
        float regroupCooldownUntil = -1.f;
        // Reorient
        bool hasDest = false;
        Vec dest;
        bool inReverse = false;
        float timeStarted = 0;
    };

    Params p_;
    std::vector<Tactic> tactics_;
    Output out_;
    float acc_ = 0;
    int countdown_ = 0;
    int lastKind_ = -1;
    float boostThrottle_ = 100, boostTurn_ = 60;
    float timeOfLastGoodHit_ = 0;

    // Per-tick sense data.
    Self s_;
    const std::vector<Enemy>* enemies_ = nullptr;
    const std::vector<HazardZone>* hazards_ = nullptr;
    const NavGrid* nav_ = nullptr;
    const KothInfo* koth_ = nullptr;
    std::atomic<int>* repathBudget_ = nullptr;
    std::vector<NavPoint> path_;
    size_t pathIdx_ = 0;
    float nextRepathT_ = 0.f;
    float lastRepathT_ = -1.f;
    Vec pathGoal_{};
    float pathGoalY_ = 0.f;

    float wallSnagT_ = 0.f;
    float wallUnhookT_ = 0.f;
    float wallUnhookCooldownUntil_ = -1.f;
    Vec wallEscapeVec_{0.f, 0.f};

    float orbitT_ = 0.f;
    float prevOrbitDist_ = -1.f;
    int prevOrbitTargetId_ = -1;
    float orbitBreakUntil_ = -1.f;
    float orbitBreakStart_ = -1.f;
    float orbitBreakCooldownUntil_ = -1.f;
    float orbitBreakStagger_ = 0.f;

    int desiredClearanceCells() const {
        if (!nav_ || nav_->empty() || p_.bodyRadius <= 1.25f) return 1;
        return std::clamp(static_cast<int>(std::ceil(p_.bodyRadius / std::max(0.25f, nav_->cellSize))), 1, 3);
    }

    static float wrap(float a) {
        const float pi = 3.14159265f;
        while (a > pi) a -= 2 * pi;
        while (a < -pi) a += 2 * pi;
        return a;
    }

    float headingTo(Vec to, bool reverse) const {
        const Vec t = to - s_.pos;
        const Vec f = reverse ? Vec{-s_.fwd.x, -s_.fwd.z} : s_.fwd;
        return std::atan2(f.z * t.x - f.x * t.z, f.x * t.x + f.z * t.z);
    }
    float bearing() const { return std::atan2(s_.fwd.x, s_.fwd.z); }
    float distanceTo(Vec to) const { return length(to - s_.pos); }

    const Enemy* nearestEnemy(float& dist) const {
        const Enemy* best = nullptr;
        float bestW = 9999.f;
        dist = 9999.f;
        for (const Enemy& e : *enemies_) {
            const float d = distanceTo(e.pos);
            const float w = d + (e.human ? 0.f : 3.f);
            if (w < bestW) { bestW = w; best = &e; dist = d; }
        }
        return best;
    }
    const Enemy* enemyById(int id) const {
        for (const Enemy& e : *enemies_) if (e.id == id) return &e;
        return nullptr;
    }

    // Stand-in for the weapon smart zone: (something in reach, chassis in reach).
    std::pair<bool, bool> inRange(const Enemy& e) const {
        if (std::fabs(e.y - s_.y) >= 0.85f) return {false, false};
        const float d = distanceTo(e.pos);
        return {d < p_.radius * 1.6f, d < p_.radius * 1.1f};
    }

    void throttle(float t) { out_.throttle = std::clamp(t, -100.f, 100.f); }
    void turn(float t) { out_.turn = std::clamp(t, -100.f, 100.f); }

    bool aimToHeading(float heading) {
        heading = wrap(heading);
        if (p_.carSteering) {
            if (std::abs(heading) <= 0.04f) { turn(0); return false; }
            const float mag = std::clamp(std::abs(heading) / 0.45f, 0.25f, 1.f) * 100.f;
            turn(heading < 0.f ? -mag : mag);
            return true;
        }
        const float kThreshold = 0.05f;
        const float absH = std::abs(heading);
        if (absH > kThreshold) {
            const float dir = heading < 0.f ? -1.f : 1.f;
            if (std::abs(s_.yawRate) < p_.maxTurnSpeed) {
                const float h = std::min(absH, 1.5f);
                const float targetRps = dir * std::min(1.f, h / 0.9f) * p_.maxTurnSpeed;
                if ((heading > 0.f && s_.yawRate * kTickInterval > heading) ||
                    (heading < 0.f && s_.yawRate * kTickInterval < heading)) {
                    boostTurn_ = p_.maxTurn;
                    turn(0.f);
                    return true;
                }
                if ((dir > 0.f && s_.yawRate < targetRps) || (dir < 0.f && s_.yawRate > targetRps)) {
                    boostTurn_ = std::min(100.f, boostTurn_ + std::max(15.f, p_.maxTurn * 0.35f));
                }
                const float rawTurn = (h / 0.85f) * boostTurn_;
                const float mag = std::clamp(rawTurn, 18.f, 100.f);
                turn(dir * mag);
            } else {
                boostTurn_ = p_.maxTurn;
                turn(0.f);
            }
            return true;
        }
        boostTurn_ = p_.maxTurn;
        turn(0.f);
        return false;
    }

    // Predictive intercept point cutting across orbital motion, rejected if it crosses hazards or walls.
    Vec interceptPoint(const Enemy& e) const {
        const float dist = distanceTo(e.pos);
        if (dist <= 1.35f || length(e.vel) < 0.3f) return e.pos;
        const float approachSpd = std::max(4.5f, std::fabs(s_.speed) + 3.0f);
        const float closeFade = std::clamp((dist - 1.35f) / 1.5f, 0.f, 1.f);
        const float leadT = std::clamp((dist / approachSpd) * 0.65f, 0.f, 0.45f) * closeFade;
        const Vec lead = e.pos + e.vel * leadT;
        const float pad = hazardPad();
        if (hazards_ && !hazards_->empty()) {
            if (pointInAnyHazard(lead, pad) >= 0 || segmentHitsAnyHazard(s_.pos, lead, pad) >= 0) {
                return e.pos;
            }
        }
        if (nav_ && !nav_->empty()) {
            const int eIdx = nav_->findNearestNode(e.pos.x, e.y, e.pos.z);
            const int lIdx = nav_->findNearestNode(lead.x, e.y, lead.z);
            if (lIdx < 0 || eIdx < 0 || !nav_->isStraightClear(eIdx, lIdx, 1)) {
                return e.pos;
            }
        }
        return lead;
    }

    float hazardPad() const { return std::max(0.75f, p_.radius * 0.85f); }
    static bool pointInBox(Vec p, Vec lo, Vec hi) {
        return p.x >= lo.x && p.x <= hi.x && p.z >= lo.z && p.z <= hi.z;
    }
    static bool segmentHitsBox(Vec a, Vec b, Vec lo, Vec hi, float& tEnter) {
        float t0 = 0.f, t1 = 1.f;
        const float d[2] = {b.x - a.x, b.z - a.z};
        const float s[2] = {a.x, a.z};
        const float l[2] = {lo.x, lo.z};
        const float h[2] = {hi.x, hi.z};
        for (int axis = 0; axis < 2; ++axis) {
            if (std::fabs(d[axis]) < 1e-6f) {
                if (s[axis] < l[axis] || s[axis] > h[axis]) return false;
            } else {
                const float inv = 1.f / d[axis];
                float u0 = (l[axis] - s[axis]) * inv;
                float u1 = (h[axis] - s[axis]) * inv;
                if (u0 > u1) std::swap(u0, u1);
                t0 = std::max(t0, u0);
                t1 = std::min(t1, u1);
                if (t0 > t1) return false;
            }
        }
        tEnter = t0;
        return true;
    }
    int pointInAnyHazard(Vec p, float pad) const {
        if (!hazards_) return -1;
        for (int i = 0; i < static_cast<int>(hazards_->size()); ++i) {
            const HazardZone& h = (*hazards_)[i];
            if (pointInBox(p, {h.lo.x - pad, h.lo.z - pad}, {h.hi.x + pad, h.hi.z + pad})) return i;
        }
        return -1;
    }
    int segmentHitsAnyHazard(Vec a, Vec b, float pad) const {
        if (!hazards_) return -1;
        int bestIdx = -1;
        float bestT = 2.f;
        for (int i = 0; i < static_cast<int>(hazards_->size()); ++i) {
            const HazardZone& h = (*hazards_)[i];
            float tEnter = 0.f;
            if (segmentHitsBox(a, b, {h.lo.x - pad, h.lo.z - pad}, {h.hi.x + pad, h.hi.z + pad}, tEnter) &&
                tEnter < bestT) {
                bestT = tEnter;
                bestIdx = i;
            }
        }
        return bestIdx;
    }
    bool escapeHazard() {
        if (nav_ && !nav_->empty()) {
            const int sIdx = nav_->findNearestNode(s_.pos.x, s_.y, s_.pos.z);
            if (sIdx < 0 || !nav_->nodes[sIdx].hazard) return false;
            NavPoint esc{};
            if (nav_->findEscapeTarget(sIdx, esc)) {
                const Vec bestExit{esc.x, esc.z};
                const bool rev = std::abs(headingTo(bestExit, false)) > 1.75f;
                driveToLocationRaw(bestExit, rev, 0.25f);
                return true;
            }
        }
        const int hi = pointInAnyHazard(s_.pos, 0.25f);
        if (hi < 0) return false;
        const HazardZone& hz = (*hazards_)[hi];
        const float outMargin = hazardPad() + 1.0f;
        const Vec exits[4] = {
            {hz.lo.x - outMargin, s_.pos.z},
            {hz.hi.x + outMargin, s_.pos.z},
            {s_.pos.x, hz.lo.z - outMargin},
            {s_.pos.x, hz.hi.z + outMargin},
        };
        Vec bestExit = exits[0];
        float bestScore = 1e9f;
        for (const Vec& ex : exits) {
            const bool blocked = pointInAnyHazard(ex, 0.25f) >= 0;
            const float score = distanceTo(ex) + (blocked ? 100.f : 0.f);
            if (score < bestScore) { bestScore = score; bestExit = ex; }
        }
        const bool rev = std::abs(headingTo(bestExit, false)) > 1.75f;
        driveToLocationRaw(bestExit, rev);
        return true;
    }

    // Straight-line stand-in for the stock path-finder: one waypoint, the destination itself.
    bool driveToLocationRaw(Vec dest, bool reverse = false, float stopDist = 1.0f) {
        const float dist = distanceTo(dest);
        if (dist <= stopDist) {
            throttle(0);
            turn(0);
            return false;
        }
        const float dir = reverse ? -1.f : 1.f;
        float h = headingTo(dest, reverse);
        aimToHeading(h);
        float th = 0;
        const float speed = s_.speed;
        boostThrottle_ = std::min(boostThrottle_, 100.f);
        if (!p_.carSteering && !reverse && std::abs(h) > 0.85f && dist < 9.0f) {
            // Pivot in place rather than driving forward into a wide circle.
            th = 0.f;
            boostThrottle_ = p_.maxThrottle;
        } else if (dist < std::abs(speed) && (h > 0.4f || h < -0.4f)) {
            th = 0;
            boostThrottle_ = p_.maxThrottle;
        } else if (speed * dir < p_.topSpeed) {
            float align = 1.f;
            if (!p_.carSteering) {
                align = std::clamp(1.0f - std::max(0.f, std::abs(h) - 0.15f) * 1.15f, 0.15f, 1.0f);
            } else {
                const float ch = std::clamp(h, -0.4f, 0.4f);
                align = std::clamp(1.0f - std::abs(ch) * 2.0f, 0.35f, 1.0f);
            }
            const float mps = dir * align * p_.topSpeed;
            if ((dir > 0 && speed < mps) || (dir < 0 && speed > mps)) {
                boostThrottle_ = std::min(100.f, boostThrottle_ + p_.maxThrottle * 0.1f);
            }
            th = dir * align * boostThrottle_;
        } else {
            th = 0;
            boostThrottle_ = p_.maxThrottle;
        }
        throttle(th);
        return true;
    }

    bool driveToLocation(Vec dest, bool reverse = false, float destY = 1e9f, float stopDist = 1.0f) {
        if (destY > 1e8f) destY = s_.y;
        const float pad = hazardPad();
        if (!reverse && nav_ && !nav_->empty()) {
            const int sIdx = nav_->findNearestNode(s_.pos.x, s_.y, s_.pos.z);
            const int gIdx = nav_->findNearestNode(dest.x, destY, dest.z);
            if (sIdx >= 0 && gIdx >= 0) {
                const int wantClr = desiredClearanceCells();
                const int straightClr =
                    (nav_->nodes[sIdx].clearance >= wantClr && nav_->nodes[gIdx].clearance >= wantClr) ? wantClr : 1;
                if (!nav_->isStraightClear(sIdx, gIdx, straightClr)) {
                    bool pathBlocked = false;
                    if (nav_->hasDynObstacles && pathIdx_ + 1 < path_.size() && (s_.time - lastRepathT_) >= 0.25f) {
                        const size_t checkEnd = std::min(path_.size() - 1, pathIdx_ + 4);
                        for (size_t k = pathIdx_; k < checkEnd; ++k) {
                            const int wn = nav_->findNearestNode(path_[k].x, path_[k].y, path_[k].z);
                            if (wn >= 0 && nav_->nodeDynPenalty(wn) > 0.f) {
                                pathBlocked = true;
                                break;
                            }
                        }
                    }
                    const bool wantRepath =
                        (pathIdx_ >= path_.size() || s_.time >= nextRepathT_ || pathBlocked ||
                         length(dest - pathGoal_) > 1.0f || std::fabs(destY - pathGoalY_) > 0.5f);
                    if (wantRepath) {
                        const bool canRepath = !repathBudget_ ||
                                               (repathBudget_->fetch_sub(1, std::memory_order_relaxed) > 0);
                        if (canRepath) {
                            path_ = nav_->findPath(s_.pos.x, s_.y, s_.pos.z, dest.x, destY, dest.z, wantClr);
                            pathIdx_ = 0;
                            lastRepathT_ = s_.time;
                            nextRepathT_ = s_.time + ((enemies_ && enemies_->size() > 24) ? 0.85f : 0.5f);
                            pathGoal_ = dest;
                            pathGoalY_ = destY;
                        } else if (pathIdx_ >= path_.size()) {
                            return driveToLocationRaw(dest, false, stopDist);
                        }
                    }
                    while (pathIdx_ + 1 < path_.size() &&
                           length(Vec{path_[pathIdx_].x, path_[pathIdx_].z} - s_.pos) < 1.25f &&
                           std::fabs(path_[pathIdx_].y - s_.y) < 0.85f) {
                        ++pathIdx_;
                    }
                    if (pathIdx_ < path_.size()) {
                        const float stopD = (pathIdx_ + 1 < path_.size()) ? 0.25f : stopDist;
                        return driveToLocationRaw({path_[pathIdx_].x, path_[pathIdx_].z}, false, stopD);
                    }
                    throttle(0);
                    aimToHeading(headingTo(dest, false));
                    return true;
                }
                path_.clear();
                pathIdx_ = 0;
                return driveToLocationRaw(dest, false, stopDist);
            }
        }
        if (!reverse && hazards_ && !hazards_->empty()) {
            const int inIdx = pointInAnyHazard(dest, pad);
            if (inIdx >= 0) {
                const HazardZone& hz = (*hazards_)[inIdx];
                const Vec elo{hz.lo.x - pad - 0.2f, hz.lo.z - pad - 0.2f};
                const Vec ehi{hz.hi.x + pad + 0.2f, hz.hi.z + pad + 0.2f};
                const float cx = std::clamp(s_.pos.x, elo.x, ehi.x);
                const float cz = std::clamp(s_.pos.z, elo.z, ehi.z);
                const Vec perim[4] = {{elo.x, cz}, {ehi.x, cz}, {cx, elo.z}, {cx, ehi.z}};
                Vec safeDest = perim[0];
                float bestD = distanceTo(perim[0]);
                for (int k = 1; k < 4; ++k) {
                    const float d = distanceTo(perim[k]);
                    if (d < bestD) { bestD = d; safeDest = perim[k]; }
                }
                if (bestD < 1.0f) {
                    throttle(0);
                    aimToHeading(headingTo(dest, false));
                    return true;
                }
                dest = safeDest;
            }
            const int hitIdx = segmentHitsAnyHazard(s_.pos, dest, pad);
            if (hitIdx >= 0) {
                const HazardZone& hz = (*hazards_)[hitIdx];
                const float cPad = pad + 0.4f;
                const float vPad = std::max(0.1f, pad - 0.1f);
                const Vec blo{hz.lo.x - vPad, hz.lo.z - vPad}, bhi{hz.hi.x + vPad, hz.hi.z + vPad};
                const Vec corners[4] = {
                    {hz.lo.x - cPad, hz.lo.z - cPad},
                    {hz.hi.x + cPad, hz.lo.z - cPad},
                    {hz.lo.x - cPad, hz.hi.z + cPad},
                    {hz.hi.x + cPad, hz.hi.z + cPad},
                };
                Vec bestCorner = dest;
                float bestCost = 1e9f;
                for (const Vec& c : corners) {
                    float dummyT = 0.f;
                    if (segmentHitsBox(s_.pos, c, blo, bhi, dummyT)) continue;
                    if (hazards_->size() > 1 && pointInAnyHazard(c, 0.25f) >= 0) continue;
                    const float cost = length(c - s_.pos) + length(dest - c) + 1.2f * std::abs(headingTo(c, false));
                    if (cost < bestCost) { bestCost = cost; bestCorner = c; }
                }
                if (bestCost < 1e8f) dest = bestCorner;
            }
        } else if (reverse && hazards_ && !hazards_->empty()) {
            const Vec revEnd = s_.pos - s_.fwd * 2.5f;
            if (segmentHitsAnyHazard(s_.pos, revEnd, pad) >= 0) {
                throttle(0);
                turn(0);
                return false;
            }
        }
        return driveToLocationRaw(dest, reverse, stopDist);
    }

    void evaluate(Tactic& t) {
        float range = 0;
        switch (t.kind) {
        case kCharge: {
            t.priority = 0;
            const Enemy* e = nearestEnemy(range);
            t.hasTarget = e != nullptr;
            if (e) {
                t.targetId = e->id;
                t.priority = 100 - std::abs(headingTo(e->pos, false)) * 20;
                if (range < 3) t.priority -= 75 * (3 - range);
            }
            break;
        }
        case kEngage: {
            const Enemy* e = nearestEnemy(range);
            t.hasTarget = e != nullptr;
            if (e) { t.targetId = e->id; t.priority = 80; } else t.priority = -100;
            break;
        }
        case kReorient: {
            const float cur = s_.time;
            if (cur - t.timeStarted > 5 && cur - t.timeStarted < 10) t.priority = 0;
            else t.priority = std::min(150.f, (cur - timeOfLastGoodHit_) * 10.f);
            break;
        }
        }
    }

    bool execute(Tactic& t) {
        switch (t.kind) {
        case kCharge: return executeCharge(t);
        case kEngage: return executeEngage(t);
        case kReorient: return executeReorient(t);
        }
        return false;
    }

    bool executeCharge(Tactic& t) {
        const Enemy* e = t.hasTarget ? enemyById(t.targetId) : nullptr;
        if (!e) return false;
        throttle(0);
        turn(0);
        const Vec aimPt = interceptPoint(*e);
        const float heading = headingTo(e->pos, false);
        const float aimH = headingTo(aimPt, false);
        const float distance = distanceTo(e->pos);
        const float speed = s_.speed;
        if (t.hasRegroup && s_.time >= t.regroupUntil) {
            t.hasRegroup = false;
            t.regroupCooldownUntil = s_.time + 2.5f;
        }
        if (!t.hasRegroup && s_.time >= t.regroupCooldownUntil &&
            ((distance < 2.2f && speed < 0.6f && std::abs(heading) < 0.6f) || (distance < 4.0f && speed < -0.5f))) {
            const float angle = bearing();
            t.regroupPos = e->pos - Vec{std::sin(angle), std::cos(angle)} * 5.f;
            t.regroupDir = true;
            t.regroupUntil = s_.time + 1.2f;
            t.hasRegroup = true;
        }
        if (t.hasRegroup && hazards_ && !hazards_->empty() &&
            segmentHitsAnyHazard(s_.pos, s_.pos - s_.fwd * 2.5f, hazardPad()) >= 0) {
            t.hasRegroup = false;
        }
        bool navBlocked = false;
        if (nav_ && !nav_->empty()) {
            if (std::fabs(e->y - s_.y) > 0.5f) {
                navBlocked = true;
            } else {
                const int sIdx = nav_->findNearestNode(s_.pos.x, s_.y, s_.pos.z);
                const int gIdx = nav_->findNearestNode(e->pos.x, e->y, e->pos.z);
                const int wantClr = desiredClearanceCells();
                const int straightClr =
                    (sIdx >= 0 && gIdx >= 0 && nav_->nodes[sIdx].clearance >= wantClr &&
                     nav_->nodes[gIdx].clearance >= wantClr) ? wantClr : 1;
                if (sIdx >= 0 && gIdx >= 0 && !nav_->isStraightClear(sIdx, gIdx, straightClr)) navBlocked = true;
            }
        }
        if (t.hasRegroup) {
            // Reverse straight for a fixed duration while damping yaw rate so post-impact bumps don't trigger 360-degree spinouts.
            const float rh = headingTo(t.regroupPos, true);
            if (std::abs(rh) > 0.6f) {
                throttle(-p_.maxThrottle);
                turn(-std::clamp(s_.yawRate * 20.f, -p_.maxTurn, p_.maxTurn));
            } else {
                driveToLocation(t.regroupPos, t.regroupDir);
            }
        } else if (!navBlocked && !p_.carSteering && distance < 5.0f && std::abs(aimH) > 0.85f) {
            throttle(0.f);
            aimToHeading(aimH);
        } else if (navBlocked || (distance > 3 && std::abs(aimH) > 0.35f) ||
                   ((!nav_ || nav_->empty()) && hazards_ && !hazards_->empty() &&
                    (pointInAnyHazard(e->pos, hazardPad()) >= 0 || segmentHitsAnyHazard(s_.pos, e->pos, hazardPad()) >= 0))) {
            driveToLocation(navBlocked ? e->pos : aimPt, false, e->y, 0.35f);
        } else {
            aimToHeading(aimH);
            throttle(100);
        }
        return true;
    }

    bool executeEngage(Tactic& t) {
        const Enemy* e = t.hasTarget ? enemyById(t.targetId) : nullptr;
        if (!e) return false;
        throttle(0);
        turn(0);
        const auto range = inRange(*e);
        const Vec aimPt = interceptPoint(*e);
        const float d = distanceTo(e->pos);
        const float h = headingTo(aimPt, false);
        if (s_.inSmartZone || range.second) timeOfLastGoodHit_ = s_.time;
        if (d <= 0.45f) {
            aimToHeading(headingTo(e->pos, false));
            throttle(60.f);
        } else if (!p_.carSteering && d < 4.5f && std::abs(h) > 0.85f) {
            throttle(0.f);
            aimToHeading(h);
        } else {
            driveToLocation(aimPt, false, e->y, 0.25f);
        }
        return true;
    }

    bool executeReorient(Tactic& t) {
        if (lastKind_ != kReorient) {
            float range = 0;
            const Enemy* e = nearestEnemy(range);
            t.timeStarted = s_.time;
            t.hasDest = false;
            t.inReverse = false;
            if (e) {
                Vec dir = e->pos - s_.pos;
                const float len = length(dir);
                if (len > 1e-4f) dir = dir * (1.f / len);
                std::swap(dir.x, dir.z);
                dir.x = -dir.x;
                const Vec c1 = e->pos + dir * 3.0f;
                const Vec c2 = e->pos - dir * 3.0f;
                // Prefer flanks outside arena hazards before breaking ties by distance to arena center.
                const float pad = hazardPad();
                const bool h1 = hazards_ && !hazards_->empty() && pointInAnyHazard(c1, pad) >= 0;
                const bool h2 = hazards_ && !hazards_->empty() && pointInAnyHazard(c2, pad) >= 0;
                t.dest = (h1 != h2) ? (h1 ? c2 : c1) : (length(c1) <= length(c2) ? c1 : c2);
                if (length(t.dest) > 8.f) t.dest = t.dest * (8.f / length(t.dest));
                t.hasDest = true;
            }
        }
        if (t.hasDest) {
            if (s_.time - t.timeStarted > 1.8f || distanceTo(t.dest) <= 1.2f) return false;
            driveToLocation(t.dest, t.inReverse);
            return true;
        }
        return false;
    }

    void think() {
        for (Tactic& t : tactics_) evaluate(t);
        std::stable_sort(tactics_.begin(), tactics_.end(), [](const Tactic& a, const Tactic& b) { return a.priority > b.priority; });
        countdown_ = 8;
    }

    void tick(const Self& self, const std::vector<Enemy>& enemies) {
        s_ = self;
        enemies_ = &enemies;
        if (tactics_.empty()) return;
        if (escapeHazard()) {
            orbitT_ = 0.f;
            orbitBreakUntil_ = -1.f;
            prevOrbitDist_ = -1.f;
            return;
        }
        if (koth_ && koth_->active) {
            orbitT_ = 0.f;
            orbitBreakUntil_ = -1.f;
            prevOrbitDist_ = -1.f;
            const Enemy* zoneThreat = nullptr;
            float bestThreatD = 1e9f;
            for (const Enemy& e : *enemies_) {
                const float td = length(e.pos - koth_->center);
                if (td < bestThreatD) { bestThreatD = td; zoneThreat = &e; }
            }
            if (!koth_->selfInZone) {
                const Enemy* blocker = nullptr;
                float bestB = 1e9f;
                const float blockDist = std::max(1.8f, p_.radius * 2.2f);
                for (const Enemy& e : *enemies_) {
                    const float d = distanceTo(e.pos);
                    if (d < blockDist && std::fabs(e.y - s_.y) < 0.85f &&
                        std::abs(headingTo(e.pos, false)) < 0.7f && d < bestB) {
                        bestB = d;
                        blocker = &e;
                    }
                }
                if (blocker) {
                    aimToHeading(headingTo(blocker->pos, false));
                    throttle(100.f);
                } else {
                    driveToLocation(koth_->center, false, koth_->y);
                }
                return;
            }
            const float keepR = std::max(0.75f, koth_->radius * 0.85f);
            if (zoneThreat && bestThreatD <= koth_->radius + 2.5f && std::fabs(zoneThreat->y - koth_->y) < 1.2f) {
                Vec tgt = zoneThreat->pos;
                const Vec off = tgt - koth_->center;
                const float offLen = length(off);
                if (offLen > keepR) tgt = koth_->center + off * (keepR / offLen);
                if (distanceTo(zoneThreat->pos) <= p_.radius * 1.6f) {
                    const float h = headingTo(zoneThreat->pos, false);
                    aimToHeading(h);
                    if (length(s_.pos - koth_->center) < keepR && std::abs(h) < 0.7f) throttle(80.f);
                    else throttle(0.f);
                } else {
                    driveToLocation(tgt, false, koth_->y);
                }
            } else if (distanceTo(koth_->center) > std::max(0.6f, koth_->radius * 0.45f)) {
                driveToLocation(koth_->center, false, koth_->y);
            } else {
                throttle(0.f);
                float r = 0.f;
                if (const Enemy* ne = nearestEnemy(r)) aimToHeading(headingTo(ne->pos, false));
                else turn(0.f);
            }
            return;
        }
        // Orbit / circle-dance stalemate breaker: if moving around an enemy for ~2 s without closing,
        // pivot cleanly toward its intercept point and commit to a straight ram.
        if (!fbs_ && whipTimer_ <= 0) {
            float ed = 0.f;
            const Enemy* ne = nearestEnemy(ed);
            const bool orbiting = ne && !s_.inSmartZone && ed >= 1.35f && ed <= 8.5f &&
                                  std::fabs(ne->y - s_.y) < 0.85f &&
                                  (std::fabs(s_.speed) > 0.35f || std::fabs(s_.yawRate) > 0.3f);
            if (orbiting && ne->id == prevOrbitTargetId_ && prevOrbitDist_ > 0.f) {
                const float closingRate = (prevOrbitDist_ - ed) / kTickInterval;
                if (closingRate < 0.35f) orbitT_ += kTickInterval;
                else if (closingRate > 1.2f) orbitT_ = std::max(0.f, orbitT_ - kTickInterval * 2.f);
            } else if (!ne || s_.inSmartZone || ed < 1.35f) {
                orbitT_ = 0.f;
                orbitBreakUntil_ = -1.f;
            }
            prevOrbitDist_ = ne ? ed : -1.f;
            prevOrbitTargetId_ = ne ? ne->id : -1;

            auto directPathClear = [&](const Enemy& tgt) -> bool {
                if (hazards_ && !hazards_->empty()) {
                    if (pointInAnyHazard(tgt.pos, hazardPad()) >= 0 ||
                        segmentHitsAnyHazard(s_.pos, tgt.pos, hazardPad()) >= 0) {
                        return false;
                    }
                }
                if (nav_ && !nav_->empty()) {
                    const int sIdx = nav_->findNearestNode(s_.pos.x, s_.y, s_.pos.z);
                    const int gIdx = nav_->findNearestNode(tgt.pos.x, tgt.y, tgt.pos.z);
                    if (sIdx < 0 || gIdx < 0 || !nav_->isStraightClear(sIdx, gIdx, 1)) return false;
                }
                return true;
            };

            if (ne && s_.time >= orbitBreakCooldownUntil_ && orbitBreakUntil_ < s_.time &&
                orbitT_ >= (2.0f + orbitBreakStagger_) && directPathClear(*ne)) {
                orbitBreakStart_ = s_.time;
                orbitBreakUntil_ = s_.time + 2.2f;
                orbitT_ = 0.f;
            }
            if (ne && s_.time < orbitBreakUntil_) {
                if (ed < 1.15f || !directPathClear(*ne)) {
                    orbitBreakUntil_ = -1.f;
                    orbitBreakCooldownUntil_ = s_.time + 2.5f;
                } else {
                    const Vec tgt = interceptPoint(*ne);
                    const float h = headingTo(tgt, false);
                    const float elapsed = s_.time - orbitBreakStart_;
                    if (!p_.carSteering && std::abs(h) > 0.25f && elapsed < 0.9f) {
                        throttle(0.f);
                        turn(h < 0.f ? -100.f : 100.f);
                    } else {
                        aimToHeading(h);
                        throttle(100.f);
                    }
                    if (s_.time + kTickInterval >= orbitBreakUntil_) {
                        orbitBreakCooldownUntil_ = s_.time + 2.5f;
                    }
                    return;
                }
            }
        }
        if (countdown_ <= 0) think();
        --countdown_;
        const bool running = execute(tactics_[0]);
        lastKind_ = tactics_[0].kind;
        if (!running || countdown_ <= 0) think();
    }
};

}  // namespace botai
