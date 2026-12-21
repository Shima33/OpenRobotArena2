#pragma once
// Lightweight pooled CPU particle simulation for impact sparks, material chips, critical bursts, and component smoke.
// Pure C++ (no raylib dependency) so headless builds skip rendering and jolt_smoke can unit-test emitters cleanly.

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <vector>

namespace ra2fx {

enum class ParticleTex : std::uint8_t {
    Spark = 0,
    Smoke0,
    Smoke1,
    Smoke2,
    Metal0,
    Metal1,
    Metal2,
    Metal3,
    Rubber0,
    Rubber1,
    Fire,
    Count
};

struct Particle {
    float x = 0.f, y = 0.f, z = 0.f;
    float vx = 0.f, vy = 0.f, vz = 0.f;
    float gravity = 0.f;
    float drag = 0.f;
    float size0 = 0.1f, size1 = 0.1f;
    float rot = 0.f, rotVel = 0.f;
    float age = 0.f, life = 0.5f;
    std::uint8_t r = 255, g = 255, b = 255, a0 = 255;
    ParticleTex tex = ParticleTex::Spark;
    bool additive = false;
    bool streak = false;
};

class ParticlePool {
public:
    static constexpr size_t kMaxParticles = 4096;

    ParticlePool() { active_.reserve(kMaxParticles); }

    void clear() {
        active_.clear();
        overwriteCursor_ = 0;
    }

    size_t count() const { return active_.size(); }
    const std::vector<Particle>& particles() const { return active_; }

    void emit(const Particle& p) {
        if (active_.size() < kMaxParticles) {
            active_.push_back(p);
        } else {
            active_[overwriteCursor_ % kMaxParticles] = p;
            ++overwriteCursor_;
        }
    }

    void step(float dt, float floorY = -1e9f) {
        dt = std::clamp(dt, 0.f, 0.1f);
        if (dt <= 0.f || active_.empty()) return;

        size_t i = 0;
        while (i < active_.size()) {
            Particle& p = active_[i];
            p.age += dt;
            if (p.age >= p.life) {
                active_[i] = active_.back();
                active_.pop_back();
                continue;
            }
            p.vy += p.gravity * dt;
            const float damp = std::max(0.f, 1.f - p.drag * dt);
            p.vx *= damp;
            p.vy *= damp;
            p.vz *= damp;
            p.x += p.vx * dt;
            p.y += p.vy * dt;
            p.z += p.vz * dt;
            p.rot += p.rotVel * dt;
            if (p.gravity < -1.f && p.y < floorY + 0.03f && p.vy < 0.f) {
                p.y = floorY + 0.03f;
                p.vy = -p.vy * 0.35f;
                p.vx *= 0.65f;
                p.vz *= 0.65f;
            }
            ++i;
        }
    }

    void emitImpactSparks(float x, float y, float z, float nx, float ny, float nz,
                          float dmg, bool isRubberTarget) {
        const int nSparks = (dmg >= 10.f) ? std::clamp(static_cast<int>(dmg / 8.f), 3, 24) : 2;
        const float nl = std::sqrt(nx * nx + ny * ny + nz * nz);
        const float bnx = nl > 1e-4f ? nx / nl : 0.f;
        const float bny = nl > 1e-4f ? ny / nl : 1.f;
        const float bnz = nl > 1e-4f ? nz / nl : 0.f;

        for (int i = 0; i < nSparks; ++i) {
            float dx = bnx + randRange(-0.9f, 0.9f);
            float dy = bny + randRange(0.05f, 1.15f);
            float dz = bnz + randRange(-0.9f, 0.9f);
            const float dl = std::sqrt(dx * dx + dy * dy + dz * dz);
            if (dl > 1e-4f) { dx /= dl; dy /= dl; dz /= dl; }
            const float spd = randRange(3.0f, 9.0f);
            Particle p;
            p.x = x; p.y = y; p.z = z;
            p.vx = dx * spd; p.vy = dy * spd; p.vz = dz * spd;
            p.gravity = -9.8f;
            p.drag = 0.4f;
            p.size0 = randRange(0.07f, 0.12f);
            p.size1 = 0.02f;
            p.life = randRange(0.18f, 0.42f);
            p.r = 255;
            p.g = static_cast<std::uint8_t>(randRange(190.f, 245.f));
            p.b = static_cast<std::uint8_t>(randRange(90.f, 180.f));
            p.a0 = 255;
            p.tex = ParticleTex::Spark;
            p.additive = true;
            p.streak = true;
            emit(p);
        }

        if (dmg >= 25.f) {
            const int nChips = std::clamp(static_cast<int>(dmg / 25.f), 1, 6);
            for (int i = 0; i < nChips; ++i) {
                float dx = bnx + randRange(-1.0f, 1.0f);
                float dy = std::max(0.2f, bny + randRange(0.2f, 1.2f));
                float dz = bnz + randRange(-1.0f, 1.0f);
                const float dl = std::sqrt(dx * dx + dy * dy + dz * dz);
                if (dl > 1e-4f) { dx /= dl; dy /= dl; dz /= dl; }
                const float spd = randRange(2.0f, 6.5f);
                Particle p;
                p.x = x; p.y = y; p.z = z;
                p.vx = dx * spd; p.vy = dy * spd; p.vz = dz * spd;
                p.gravity = -11.0f;
                p.drag = 0.35f;
                p.size0 = randRange(0.08f, 0.14f);
                p.size1 = randRange(0.06f, 0.10f);
                p.rot = randRange(0.f, 6.283185f);
                p.rotVel = randRange(-10.f, 10.f);
                p.life = randRange(0.45f, 0.85f);
                p.r = 255; p.g = 255; p.b = 255; p.a0 = 235;
                p.tex = isRubberTarget
                            ? static_cast<ParticleTex>(static_cast<int>(ParticleTex::Rubber0) + (randInt() & 1))
                            : static_cast<ParticleTex>(static_cast<int>(ParticleTex::Metal0) + (randInt() & 3));
                p.additive = false;
                p.streak = false;
                emit(p);
            }
        }
    }

    void emitCritBurst(float x, float y, float z, int critHits) {
        const int hits = std::clamp(critHits, 1, 3);
        const int nSparks = hits * 10;
        for (int i = 0; i < nSparks; ++i) {
            float dx = randRange(-1.f, 1.f);
            float dy = randRange(0.15f, 1.4f);
            float dz = randRange(-1.f, 1.f);
            const float dl = std::sqrt(dx * dx + dy * dy + dz * dz);
            if (dl > 1e-4f) { dx /= dl; dy /= dl; dz /= dl; }
            const float spd = randRange(4.0f, 11.0f);
            Particle p;
            p.x = x; p.y = y; p.z = z;
            p.vx = dx * spd; p.vy = dy * spd; p.vz = dz * spd;
            p.gravity = -9.8f;
            p.drag = 0.4f;
            p.size0 = randRange(0.10f, 0.16f);
            p.size1 = 0.025f;
            p.life = randRange(0.35f, 0.75f);
            p.r = 255;
            p.g = static_cast<std::uint8_t>(randRange(180.f, 235.f));
            p.b = static_cast<std::uint8_t>(randRange(50.f, 130.f));
            p.a0 = 255;
            p.tex = ParticleTex::Spark;
            p.additive = true;
            p.streak = true;
            emit(p);
        }
        const int nChips = 4 * hits;
        for (int i = 0; i < nChips; ++i) {
            float dx = randRange(-1.f, 1.f);
            float dy = randRange(0.3f, 1.4f);
            float dz = randRange(-1.f, 1.f);
            const float dl = std::sqrt(dx * dx + dy * dy + dz * dz);
            if (dl > 1e-4f) { dx /= dl; dy /= dl; dz /= dl; }
            const float spd = randRange(2.5f, 7.5f);
            Particle p;
            p.x = x; p.y = y; p.z = z;
            p.vx = dx * spd; p.vy = dy * spd; p.vz = dz * spd;
            p.gravity = -11.0f;
            p.drag = 0.35f;
            p.size0 = randRange(0.09f, 0.15f);
            p.size1 = randRange(0.07f, 0.11f);
            p.rot = randRange(0.f, 6.283185f);
            p.rotVel = randRange(-11.f, 11.f);
            p.life = randRange(0.50f, 0.90f);
            p.r = 255; p.g = 255; p.b = 255; p.a0 = 240;
            p.tex = static_cast<ParticleTex>(static_cast<int>(ParticleTex::Metal0) + (randInt() & 3));
            emit(p);
        }
        for (int i = 0; i < 4; ++i) {
            emitSmokePuff(x + randRange(-0.15f, 0.15f), y + 0.05f, z + randRange(-0.15f, 0.15f),
                          0.f, 0.f, 0.f, true);
        }
    }

    void emitDetachBurst(float x, float y, float z) {
        for (int i = 0; i < 14; ++i) {
            float dx = randRange(-1.f, 1.f);
            float dy = randRange(0.1f, 1.3f);
            float dz = randRange(-1.f, 1.f);
            const float dl = std::sqrt(dx * dx + dy * dy + dz * dz);
            if (dl > 1e-4f) { dx /= dl; dy /= dl; dz /= dl; }
            const float spd = randRange(3.5f, 9.5f);
            Particle p;
            p.x = x; p.y = y; p.z = z;
            p.vx = dx * spd; p.vy = dy * spd; p.vz = dz * spd;
            p.gravity = -9.8f;
            p.drag = 0.4f;
            p.size0 = randRange(0.08f, 0.14f);
            p.size1 = 0.02f;
            p.life = randRange(0.22f, 0.50f);
            p.r = 255;
            p.g = static_cast<std::uint8_t>(randRange(195.f, 245.f));
            p.b = static_cast<std::uint8_t>(randRange(80.f, 165.f));
            p.a0 = 255;
            p.tex = ParticleTex::Spark;
            p.additive = true;
            p.streak = true;
            emit(p);
        }
        for (int i = 0; i < 6; ++i) {
            float dx = randRange(-1.f, 1.f);
            float dy = randRange(0.3f, 1.3f);
            float dz = randRange(-1.f, 1.f);
            const float dl = std::sqrt(dx * dx + dy * dy + dz * dz);
            if (dl > 1e-4f) { dx /= dl; dy /= dl; dz /= dl; }
            const float spd = randRange(2.0f, 6.5f);
            Particle p;
            p.x = x; p.y = y; p.z = z;
            p.vx = dx * spd; p.vy = dy * spd; p.vz = dz * spd;
            p.gravity = -11.0f;
            p.drag = 0.35f;
            p.size0 = randRange(0.09f, 0.15f);
            p.size1 = randRange(0.07f, 0.11f);
            p.rot = randRange(0.f, 6.283185f);
            p.rotVel = randRange(-10.f, 10.f);
            p.life = randRange(0.45f, 0.85f);
            p.r = 255; p.g = 255; p.b = 255; p.a0 = 235;
            p.tex = (i & 1) ? ParticleTex::Metal3 : ParticleTex::Metal2;
            emit(p);
        }
        for (int i = 0; i < 3; ++i) {
            emitSmokePuff(x + randRange(-0.1f, 0.1f), y, z + randRange(-0.1f, 0.1f), 0.f, 0.f, 0.f, false);
        }
    }

    void emitSmokePuff(float x, float y, float z, float vxBase, float vyBase, float vzBase, bool dark = false) {
        const std::uint32_t ri = randInt() % 3u;
        Particle p;
        p.x = x + randRange(-0.04f, 0.04f);
        p.y = y + 0.05f;
        p.z = z + randRange(-0.04f, 0.04f);
        p.vx = 0.25f * vxBase + randRange(-0.25f, 0.25f);
        p.vy = 0.25f * vyBase + randRange(0.55f, 1.15f);
        p.vz = 0.25f * vzBase + randRange(-0.25f, 0.25f);
        p.gravity = 0.65f;
        p.drag = 1.4f;
        p.size0 = dark ? 0.24f : 0.16f;
        p.size1 = dark ? 0.78f : 0.54f;
        p.rot = randRange(0.f, 6.283185f);
        p.rotVel = randRange(-1.2f, 1.2f);
        p.life = dark ? randRange(1.1f, 1.7f) : randRange(0.85f, 1.35f);
        if (dark) {
            p.r = 70; p.g = 70; p.b = 75; p.a0 = 210;
        } else {
            p.r = 165; p.g = 165; p.b = 175; p.a0 = 195;
        }
        p.tex = static_cast<ParticleTex>(static_cast<int>(ParticleTex::Smoke0) + static_cast<int>(ri));
        p.additive = false;
        p.streak = false;
        emit(p);
    }

    void emitFlameJet(float x, float y, float z, float vx, float vy, float vz,
                      float varX = 0.2f, float varY = 0.4f, float varZ = 0.2f) {
        Particle p;
        p.x = x + randRange(-0.08f, 0.08f);
        p.y = y + randRange(-0.06f, 0.06f);
        p.z = z + randRange(-0.08f, 0.08f);
        p.vx = vx + randRange(-varX, varX);
        p.vy = vy + randRange(-varY, varY);
        p.vz = vz + randRange(-varZ, varZ);
        // Upward jets get warm buoyancy; downward jets (e.g. Bridge of Doom) punch down cleanly before curling.
        p.gravity = (vy >= 0.f) ? 1.8f : 0.6f;
        p.drag = 1.6f;
        p.size0 = randRange(0.24f, 0.36f);
        p.size1 = randRange(0.58f, 0.90f);
        p.rot = randRange(0.f, 6.283185f);
        p.rotVel = randRange(-2.5f, 2.5f);
        p.life = randRange(0.28f, 0.48f);
        p.r = 255;
        p.g = static_cast<std::uint8_t>(randRange(180.f, 235.f));
        p.b = static_cast<std::uint8_t>(randRange(60.f, 120.f));
        p.a0 = 230;
        p.tex = ParticleTex::Fire;
        p.additive = true;
        p.streak = false;
        emit(p);
    }

private:
    std::vector<Particle> active_;
    size_t overwriteCursor_ = 0;
    std::uint32_t rng_ = 0x51a7c3d9u;

    std::uint32_t randInt() {
        std::uint32_t x = rng_;
        x ^= x << 13;
        x ^= x >> 17;
        x ^= x << 5;
        rng_ = x ? x : 0x51a7c3d9u;
        return rng_;
    }

    float rand01() { return static_cast<float>(randInt() & 0xFFFFFFu) / static_cast<float>(0x1000000u); }
    float randRange(float lo, float hi) { return lo + (hi - lo) * rand01(); }
};

// Coalesced world-space floating damage numbers (mirrors FUN_00417940 nearby-hit coalescing).
struct DamagePopup {
    float x = 0.f, y = 0.f, z = 0.f;
    float amount = 0.f;
    float age = 0.f, life = 1.0f;
    int targetBot = -1;
    bool isCrit = false;
    bool isBreak = false;
    bool fromArena = false;
};

struct DamagePopupPool {
    static constexpr size_t kMaxPopups = 512;
    static constexpr float kCoalesceWindow = 0.30f;
    static constexpr float kCoalesceRadiusSq = 1.44f;

    std::vector<DamagePopup> popups;

    void clear() { popups.clear(); }
    size_t count() const { return popups.size(); }

    void addHit(int targetBot, float x, float y, float z, float dmg, bool crit = false, bool broke = false,
                bool fromArena = false) {
        if (dmg < 1.f) return;
        const float coalWin = fromArena ? 0.05f : kCoalesceWindow;
        for (DamagePopup& p : popups) {
            if (p.targetBot != targetBot || p.fromArena != fromArena || p.age > coalWin) continue;
            const float dx = p.x - x, dy = p.y - y, dz = p.z - z;
            if (dx * dx + dy * dy + dz * dz <= kCoalesceRadiusSq) {
                p.amount += dmg;
                p.x = 0.5f * (p.x + x);
                p.y = std::max(p.y, y + 0.15f);
                p.z = 0.5f * (p.z + z);
                p.age = std::min(p.age, 0.08f);
                p.isCrit = p.isCrit || crit;
                p.isBreak = p.isBreak || broke;
                if (p.isCrit) p.life = std::max(p.life, 1.35f);
                return;
            }
        }
        if (popups.size() >= kMaxPopups) {
            // Prefer evicting oldest non-arena popup before evicting arena damage numbers.
            size_t victim = 0;
            for (size_t i = 0; i < popups.size(); ++i) {
                if (!popups[i].fromArena) { victim = i; break; }
            }
            popups.erase(popups.begin() + static_cast<ptrdiff_t>(victim));
        }
        popups.push_back({x, y + 0.25f, z, dmg, 0.f, crit ? 1.35f : 1.0f, targetBot, crit, broke, fromArena});
    }

    void step(float dt) {
        dt = std::clamp(dt, 0.f, 0.1f);
        if (dt <= 0.f || popups.empty()) return;
        size_t i = 0;
        while (i < popups.size()) {
            DamagePopup& p = popups[i];
            p.age += dt;
            if (p.age >= p.life) {
                popups[i] = popups.back();
                popups.pop_back();
                continue;
            }
            p.y += 0.85f * dt;
            ++i;
        }
    }
};

// Procedural multi-segment electric arc / lightning bolt for chassis critical hits (M3) & Electric Arena (M5).
struct ElectricArc {
    int botSlot = -1;     // >= 0 anchors to botSlot's live chassis pose; < 0 uses world-space endpoints
    int vertA = -1, vertB = -1;
    float ax = 0.f, ay = 0.f, az = 0.f;
    float bx = 0.f, by = 0.f, bz = 0.f;
    float age = 0.f, life = 0.55f;
    float jitterAmp = 0.14f;
    std::uint32_t seed = 1u;
    float reseedAcc = 0.f;
};

struct ElectricArcPool {
    static constexpr size_t kMaxArcs = 256;
    static constexpr int kSegments = 7;

    std::vector<ElectricArc> arcs;
    std::uint32_t rng_ = 0x73e1b92du;

    void clear() { arcs.clear(); }
    size_t count() const { return arcs.size(); }

    void emitWorldArc(float x0, float y0, float z0, float x1, float y1, float z1,
                      float life = 0.5f, float jitterAmp = 0.22f) {
        if (arcs.size() >= kMaxArcs) arcs.erase(arcs.begin());
        ElectricArc a;
        a.botSlot = -1;
        a.ax = x0; a.ay = y0; a.az = z0;
        a.bx = x1; a.by = y1; a.bz = z1;
        a.life = std::max(0.05f, life);
        a.jitterAmp = jitterAmp;
        a.seed = randInt();
        arcs.push_back(a);
    }

    void emitChassisCritArcs(int botSlot, int critHits, size_t numChassisVerts,
                             float halfX, float halfY, float halfZ) {
        const int hits = std::clamp(critHits, 1, 3);
        const int nBolts = (hits == 1) ? 4 : (hits == 2 ? 7 : 12);
        const float baseLife = (hits == 1) ? 0.45f : (hits == 2 ? 0.65f : 0.90f);
        const float hx = std::max(0.25f, halfX);
        const float hy = std::max(0.25f, 2.f * halfY);
        const float hz = std::max(0.25f, halfZ);

        for (int i = 0; i < nBolts; ++i) {
            if (arcs.size() >= kMaxArcs) arcs.erase(arcs.begin());
            ElectricArc a;
            a.botSlot = botSlot;
            a.life = baseLife * randRange(0.85f, 1.15f);
            a.jitterAmp = 0.13f + 0.03f * static_cast<float>(hits);
            a.seed = randInt();
            if (numChassisVerts >= 2) {
                const int nv = static_cast<int>(numChassisVerts);
                a.vertA = static_cast<int>(randInt() % static_cast<std::uint32_t>(nv));
                a.vertB = static_cast<int>(randInt() % static_cast<std::uint32_t>(nv));
                if (a.vertB == a.vertA) a.vertB = (a.vertA + 1) % nv;
            } else {
                a.ax = randRange(-hx, hx); a.ay = randRange(0.f, hy); a.az = randRange(-hz, hz);
                a.bx = randRange(-hx, hx); a.by = randRange(0.f, hy); a.bz = randRange(-hz, hz);
            }
            arcs.push_back(a);
        }
    }

    void step(float dt) {
        dt = std::clamp(dt, 0.f, 0.1f);
        if (dt <= 0.f || arcs.empty()) return;
        size_t i = 0;
        while (i < arcs.size()) {
            ElectricArc& a = arcs[i];
            a.age += dt;
            if (a.age >= a.life) {
                arcs[i] = arcs.back();
                arcs.pop_back();
                continue;
            }
            a.reseedAcc += dt;
            while (a.reseedAcc >= 0.04f) {
                a.reseedAcc -= 0.04f;
                a.seed = randInt();
            }
            ++i;
        }
    }

    static void buildPolyline(float x0, float y0, float z0, float x1, float y1, float z1,
                              float jitterAmp, std::uint32_t seed, int segments, float* outPts3,
                              float bowX = 0.f, float bowY = 0.f, float bowZ = 0.f) {
        if (!outPts3 || segments < 1) return;
        outPts3[0] = x0; outPts3[1] = y0; outPts3[2] = z0;
        outPts3[segments * 3 + 0] = x1;
        outPts3[segments * 3 + 1] = y1;
        outPts3[segments * 3 + 2] = z1;
        if (segments == 1) return;

        const float dx = x1 - x0, dy = y1 - y0, dz = z1 - z0;
        const float len = std::sqrt(dx * dx + dy * dy + dz * dz);
        if (len <= 1e-5f) {
            for (int i = 1; i < segments; ++i) {
                outPts3[i * 3 + 0] = x0;
                outPts3[i * 3 + 1] = y0;
                outPts3[i * 3 + 2] = z0;
            }
            return;
        }
        const float nx = dx / len, ny = dy / len, nz = dz / len;
        const float rx = (std::fabs(ny) > 0.9f) ? 1.f : 0.f;
        const float ry = (std::fabs(ny) > 0.9f) ? 0.f : 1.f;
        const float rz = 0.f;
        float ux = ny * rz - nz * ry;
        float uy = nz * rx - nx * rz;
        float uz = nx * ry - ny * rx;
        const float ul = std::max(1e-5f, std::sqrt(ux * ux + uy * uy + uz * uz));
        ux /= ul; uy /= ul; uz /= ul;
        const float vx = ny * uz - nz * uy;
        const float vy = nz * ux - nx * uz;
        const float vz = nx * uy - ny * ux;

        const float ampScale = jitterAmp * std::clamp(len, 0.25f, 2.5f);
        for (int i = 1; i < segments; ++i) {
            const float t = static_cast<float>(i) / static_cast<float>(segments);
            const float env = std::sin(t * 3.14159265f);
            std::uint32_t s = seed ^ (static_cast<std::uint32_t>(i) * 0x9e3779b9u);
            if (s == 0u) s = 0x9e3779b9u;
            s ^= s << 13; s ^= s >> 17; s ^= s << 5;
            const float ju = (static_cast<float>(s & 0xFFFFu) / 32767.5f) - 1.f;
            s ^= s << 13; s ^= s >> 17; s ^= s << 5;
            const float jv = (static_cast<float>(s & 0xFFFFu) / 32767.5f) - 1.f;
            const float amp = ampScale * env;
            outPts3[i * 3 + 0] = x0 + dx * t + ux * (ju * amp) + vx * (jv * amp) + bowX * env;
            outPts3[i * 3 + 1] = y0 + dy * t + uy * (ju * amp) + vy * (jv * amp) + bowY * env;
            outPts3[i * 3 + 2] = z0 + dz * t + uz * (ju * amp) + vz * (jv * amp) + bowZ * env;
        }
    }

private:
    std::uint32_t randInt() {
        std::uint32_t x = rng_;
        x ^= x << 13;
        x ^= x >> 17;
        x ^= x << 5;
        rng_ = x ? x : 0x73e1b92du;
        return rng_;
    }

    float randRange(float lo, float hi) {
        return lo + (hi - lo) * (static_cast<float>(randInt() & 0xFFFFFFu) / static_cast<float>(0x1000000u));
    }
};

}  // namespace ra2fx
