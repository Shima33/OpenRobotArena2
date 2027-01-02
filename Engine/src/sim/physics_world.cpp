#include "sim/physics_world.hpp"

#include <Jolt/Jolt.h>

#include <Jolt/Core/Factory.h>
#include <Jolt/Core/JobSystemThreadPool.h>
#include <Jolt/Core/TempAllocator.h>
#include <Jolt/Physics/Body/BodyCreationSettings.h>
#include <Jolt/Physics/Collision/Shape/BoxShape.h>
#include <Jolt/Physics/Collision/Shape/ConvexHullShape.h>
#include <Jolt/Physics/Collision/Shape/CylinderShape.h>
#include <Jolt/Physics/Collision/Shape/MeshShape.h>
#include <Jolt/Physics/Collision/Shape/SphereShape.h>
#include <Jolt/Physics/Collision/Shape/RotatedTranslatedShape.h>
#include <Jolt/Physics/Collision/Shape/StaticCompoundShape.h>
#include <Jolt/Physics/Collision/ContactListener.h>
#include <Jolt/Physics/Collision/Shape/CompoundShape.h>
#include <Jolt/Physics/Body/BodyLock.h>
#include <Jolt/Physics/Body/BodyLockMulti.h>
#include <Jolt/Physics/Collision/GroupFilter.h>
#include <Jolt/Physics/Collision/GroupFilterTable.h>
#include <Jolt/Physics/Collision/RayCast.h>
#include <Jolt/Physics/Collision/CastResult.h>
#include <Jolt/Physics/Collision/CollideShape.h>
#include <Jolt/Physics/Collision/ShapeCast.h>
#include <Jolt/Physics/Collision/CollisionCollectorImpl.h>
#include <Jolt/Physics/Collision/BroadPhase/BroadPhaseLayer.h>
#include <Jolt/Physics/Collision/ObjectLayer.h>
#include <Jolt/Physics/Constraints/HingeConstraint.h>
#include <Jolt/Physics/Constraints/PointConstraint.h>
#include <Jolt/Physics/Constraints/SliderConstraint.h>
#include <Jolt/Physics/Constraints/TwoBodyConstraint.h>
#include <Jolt/Physics/PhysicsSettings.h>
#include <Jolt/Physics/PhysicsSystem.h>
#include <Jolt/RegisterTypes.h>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cstdlib>
#include <cstring>
#include <map>
#include <mutex>
#include <thread>
#include <unordered_map>
#include <unordered_set>

using namespace JPH;

namespace ra2::sim {
namespace {

namespace Layers {
constexpr ObjectLayer kStatic = 0;
constexpr ObjectLayer kMoving = 1;
constexpr ObjectLayer kNoCollide = 2;
}  // namespace Layers

namespace BroadLayers {
constexpr BroadPhaseLayer kStatic(0);
constexpr BroadPhaseLayer kMoving(1);
constexpr uint kCount = 2;
}  // namespace BroadLayers

class ObjectLayerPairFilterImpl final : public ObjectLayerPairFilter {
public:
    bool ShouldCollide(ObjectLayer a, ObjectLayer b) const override {
        if (a == Layers::kNoCollide || b == Layers::kNoCollide) return false;
        // Static never collides with static.
        return a == Layers::kMoving || b == Layers::kMoving;
    }
};

class BroadPhaseLayerInterfaceImpl final : public BroadPhaseLayerInterface {
public:
    uint GetNumBroadPhaseLayers() const override { return BroadLayers::kCount; }
    BroadPhaseLayer GetBroadPhaseLayer(ObjectLayer l) const override {
        return l == Layers::kStatic ? BroadLayers::kStatic : BroadLayers::kMoving;
    }
#if defined(JPH_EXTERNAL_PROFILE) || defined(JPH_PROFILE_ENABLED)
    const char* GetBroadPhaseLayerName(BroadPhaseLayer l) const override {
        return l == BroadLayers::kStatic ? "STATIC" : "MOVING";
    }
#endif
};

class ObjectVsBroadPhaseLayerFilterImpl final : public ObjectVsBroadPhaseLayerFilter {
public:
    bool ShouldCollide(ObjectLayer l, BroadPhaseLayer b) const override {
        if (l == Layers::kNoCollide) return false;
        return l == Layers::kMoving || b == BroadLayers::kMoving;
    }
};

constexpr CollisionGroup::GroupID kArenaCollisionGroup = 65000u;

class ArenaPairFilter final : public GroupFilter {
public:
    static constexpr size_t kFastCap = 64;
    std::mutex mutex;
    std::atomic<uint64_t> fastMask[kFastCap]{};
    std::atomic<bool> hasOverflow{false};
    std::unordered_set<std::uint64_t> disabledPairs;

    static std::uint64_t makeKey(CollisionGroup::SubGroupID a, CollisionGroup::SubGroupID b) {
        const std::uint32_t lo = std::min(a, b);
        const std::uint32_t hi = std::max(a, b);
        return (static_cast<std::uint64_t>(lo) << 32) | hi;
    }

    void disablePair(CollisionGroup::SubGroupID a, CollisionGroup::SubGroupID b) {
        if (a < kFastCap && b < kFastCap) {
            fastMask[a].fetch_or(1ULL << b, std::memory_order_release);
            fastMask[b].fetch_or(1ULL << a, std::memory_order_release);
            return;
        }
        std::lock_guard<std::mutex> lk(mutex);
        disabledPairs.insert(makeKey(a, b));
        hasOverflow.store(true, std::memory_order_release);
    }

    bool CanCollide(const CollisionGroup& g1, const CollisionGroup& g2) const override {
        if (g1.GetGroupID() != g2.GetGroupID()) return true;
        if (g1.GetGroupFilter() != g2.GetGroupFilter()) return true;
        const auto s1 = g1.GetSubGroupID();
        const auto s2 = g2.GetSubGroupID();
        if (s1 == s2) return false;
        if (s1 < kFastCap && s2 < kFastCap) {
            return (fastMask[s1].load(std::memory_order_acquire) & (1ULL << s2)) == 0;
        }
        if (!hasOverflow.load(std::memory_order_acquire)) return true;
        return disabledPairs.find(makeKey(s1, s2)) == disabledPairs.end();
    }
};

// Jolt's global registration is process-wide; do it once and keep it alive.
struct JoltRuntime {
    JoltRuntime() {
        RegisterDefaultAllocator();
        Factory::sInstance = new Factory();
        RegisterTypes();
    }
    ~JoltRuntime() {
        UnregisterTypes();
        delete Factory::sInstance;
        Factory::sInstance = nullptr;
    }
};

std::atomic<int> gRuntimeUsers{0};
JoltRuntime* gRuntime = nullptr;

// Safety ceilings strictly above every Stock RA2 value to prevent solver impulse overflow in large DSL rumbles.
constexpr float kMaxHullFriction = 5.0f;
constexpr float kMaxUnlimitedSpinVel = 600.f;
constexpr float kMaxLimitedHingeVel = 16.f;
constexpr float kMaxLimitedHingeTorque = 4000.f;
constexpr float kMaxLimitedHingeHoldTorque = 4000.f;
constexpr float kMaxServoVel = 100.f;
constexpr float kMaxServoActiveTorque = 100000.f;
constexpr float kMaxServoHoldTorque = 150000.f;
constexpr float kMaxBurstSpeed = 120.f;
constexpr float kMaxBurstTorque = 100000.f;
constexpr float kMaxBurstRetractTorque = 50000.f;
constexpr float kMaxSliderVel = 500.f;
constexpr float kMaxSliderForce = 150000.f;
constexpr float kMaxWheelDrive = 100000.f;
constexpr float kMaxBotLinVel = 200.f;
constexpr float kMaxBotAngVel = 300.f;

Vec3 toJ(V3 v) { return Vec3(v.x, v.y, v.z); }
V3 fromJ(Vec3 v) { return V3{v.GetX(), v.GetY(), v.GetZ()}; }

// A body has one friction/restitution value, but a bot's hulls differ, so each hull carries its own.
struct FrictionMaterial : PhysicsMaterial {
    FrictionMaterial(float f, float r = -1.f) : friction(f), restitution(r) {}
    float friction;
    float restitution;  // < 0 means fall back to Body::GetRestitution()
};

float shapeFriction(const Body& b, const SubShapeID& id) {
    const PhysicsMaterial* m = b.GetShape()->GetMaterial(id);
    if (m == nullptr || m == PhysicsMaterial::sDefault.GetPtr()) return b.GetFriction();
    return static_cast<const FrictionMaterial*>(m)->friction;
}

float combineFriction(const Body& b1, const SubShapeID& s1, const Body& b2, const SubShapeID& s2) {
    return std::sqrt(shapeFriction(b1, s1) * shapeFriction(b2, s2));
}

float shapeRestitution(const Body& b, const SubShapeID& id) {
    const PhysicsMaterial* m = b.GetShape()->GetMaterial(id);
    if (m != nullptr && m != PhysicsMaterial::sDefault.GetPtr()) {
        const float r = static_cast<const FrictionMaterial*>(m)->restitution;
        if (r >= 0.f) return r;
    }
    return b.GetRestitution();
}

float combineRestitution(const Body& b1, const SubShapeID& s1, const Body& b2, const SubShapeID& s2) {
    return std::sqrt(std::max(0.f, shapeRestitution(b1, s1)) * std::max(0.f, shapeRestitution(b2, s2)));
}

}  // namespace

struct CachedSubShape {
    std::uint64_t geomHash = 0;
    size_t vertFloatCount = 0;
    int compIndex = -1;
    float mass = 0.f;
    float friction = 0.f;
    float restitution = -1.f;
    RefConst<Shape> shape;
};

static std::uint64_t hashHullGeom(const std::vector<float>& xyz) {
    std::uint64_t h = 14695981039346656037ULL;
    const std::uint64_t sz = xyz.size();
    h ^= sz;
    h *= 1099511628211ULL;
    for (float v : xyz) {
        std::uint32_t bits = 0;
        std::memcpy(&bits, &v, sizeof(bits));
        h ^= bits;
        h *= 1099511628211ULL;
    }
    return h;
}

static float estMaxContactDmg(bool isBall, int botAtk, float arenaScaleAtk, float dmgScaleAtk,
                              float piercingAtk, float concussionAtk, float dmgScaleTgt,
                              float closingSpeed, float impulseJ) {
    if (isBall) return impulseJ * 0.8f + 2.0f * closingSpeed;
    if (botAtk < 0 && arenaScaleAtk >= 0.f) return impulseJ * arenaScaleAtk;
    if (botAtk < 0) return (dmgScaleTgt >= 0.f) ? (impulseJ * 0.5f) : -1.f;
    if (dmgScaleAtk >= 0.f) return (10.f * piercingAtk * closingSpeed + concussionAtk * impulseJ) * dmgScaleAtk;
    return -1.f;
}

int resolvePhysWorkerCount() {
    const int defWorkers = static_cast<int>(std::max(1u, std::thread::hardware_concurrency()) - 1);
    if (const char* env = std::getenv("RA2_PHYS_WORKERS")) {
        const int parsed = std::atoi(env);
        if (parsed >= 0) return std::clamp(parsed, 0, 64);
    }
    return defWorkers;
}

struct PhysicsWorld::Impl {
    BroadPhaseLayerInterfaceImpl broadPhase;
    ObjectVsBroadPhaseLayerFilterImpl objVsBroad;
    ObjectLayerPairFilterImpl objPair;
    TempAllocatorImplWithMallocFallback temp{128 * 1024 * 1024};
    JobSystemThreadPool jobs{cMaxPhysicsJobs, cMaxPhysicsBarriers, resolvePhysWorkerCount()};
    JobSystem::Barrier* parallelBarrier = nullptr;
    PhysicsSystem system;
    float accumulator = 0.f;
    std::uint64_t steps = 0;
    int bodies = 0;
    std::map<int, Ref<GroupFilterTable>> groupFilters;
    Ref<ArenaPairFilter> arenaPairFilter = new ArenaPairFilter();
    std::unordered_map<BodyId, CollisionGroup::SubGroupID> arenaSubIds;
    CollisionGroup::SubGroupID nextArenaSubId = 1;
    std::vector<Ref<Constraint>> constraints;
    std::map<std::uint32_t, std::vector<Vec3>> hullPoints;  // per body, body-local
    std::vector<RVec3> prevPos;
    std::vector<Quat> prevRot;
    std::vector<std::uint8_t> prevPoseValid;
    BodyIDVector activeBodiesScratch;

    struct BodyImpactMeta {
        int botSlot = -1;
        bool isStatic = true;
        float ra2Mass = 0.f;         // un-inflated RA2 mass (0 for static -> invMass 0.08)
        float inertiaInvScale = 1.f; // joltMass / ra2Mass to recover un-inflated I^-1
        std::vector<int> subShapeComp;
        ArenaSubMaterial arenaSubMat{};
        bool isCannonBall = false;
        std::vector<float> subShapeFreq;
        std::vector<std::uint8_t> subShapeIsWeapon;
        std::vector<float> subShapeDmgScale;
        std::vector<float> subShapePiercing;
        std::vector<float> subShapeConcussion;
        std::vector<std::uint8_t> subShapeIsInternal;
        std::vector<CachedSubShape> cachedSubShapes;
        bool isSpinSubBody = false;  // moving body of an unlimited SpinMotor hinge
        bool isWheelBody = false;    // body registered as a MagicMobility wheel
    };
    std::vector<BodyImpactMeta> bodyMeta;
    struct DebrisGrace {
        BodyId body = kInvalidBody;
        float timer = 0.f;
    };
    std::vector<DebrisGrace> debrisGrace;
    struct RawImpact {
        ImpactEvent ev;
        float freqA = 1.f;
        float freqB = 1.f;
        bool hasWeapon = false;
        float dmgScaleA = -1.f;
        float piercingA = 0.f;
        float concussionA = 1.f;
        float dmgScaleB = -1.f;
        float piercingB = 0.f;
        float concussionB = 1.f;
        int subIdxA = -1;
        int subIdxB = -1;
    };
    struct CompPairKey {
        std::uint64_t lo = 0;
        std::uint64_t hi = 0;
        bool operator<(const CompPairKey& o) const {
            return lo != o.lo ? lo < o.lo : hi < o.hi;
        }
        bool operator==(const CompPairKey& o) const {
            return lo == o.lo && hi == o.hi;
        }
    };
    struct CompPairEntry {
        CompPairKey key;
        RawImpact raw;
    };
    struct BiteCand {
        std::uint64_t key = 0;
        BodyId body = kInvalidBody;
        int comp = -1;
        float frac = 1.f;
        float freq = 1.f;
        V3 point{};
    };
    static constexpr int kMaxImpactShards = 64;
    struct alignas(64) ImpactShard {
        std::vector<RawImpact> items;
    };
    ImpactShard impactShards[kMaxImpactShards];
    std::atomic<int> numImpactShards{0};
    std::vector<RawImpact> stepRawImpacts;
    std::atomic<std::uint64_t> impactOwnerEpoch{0};
    std::mutex overflowImpactMutex;

    void pushRawImpact(const RawImpact& raw) {
        // Assign each worker thread a dedicated cache-line-aligned shard on first contact
        // so OnContactAdded/OnContactPersisted avoid cross-thread mutex contention.
        thread_local const Impl* tlsOwner = nullptr;
        thread_local std::uint64_t tlsEpoch = 0;
        thread_local int tlsShard = -1;
        const std::uint64_t ep = impactOwnerEpoch.load(std::memory_order_relaxed);
        if (tlsOwner != this || tlsEpoch != ep) {
            tlsOwner = this;
            tlsEpoch = ep;
            const int s = numImpactShards.fetch_add(1, std::memory_order_release);
            tlsShard = (s < kMaxImpactShards) ? s : -1;
        }
        if (tlsShard >= 0) {
            impactShards[tlsShard].items.push_back(raw);
            return;
        }
        std::lock_guard<std::mutex> lk(overflowImpactMutex);
        stepRawImpacts.push_back(raw);
    }
    std::vector<std::pair<std::uint64_t, RawImpact>> pairImpactScratch;
    std::vector<CompPairEntry> compPairScratch;
    std::vector<BiteCand> biteScratch;
    std::vector<std::uint64_t> biteCastSeenScratch;
    std::vector<ImpactEvent> emittedImpacts;
    std::unordered_map<std::uint64_t, std::uint64_t> lastImpactStep;
    std::unordered_map<std::uint64_t, std::uint64_t> lastSubShapeImpactStep;
    std::unordered_map<std::uint64_t, std::uint64_t> lastCompPairStep;
    std::unordered_map<std::uint64_t, std::uint64_t> lastBumpStep;
    int impactCooldownOverrideSteps = 0;  // 0 = retail 0x0052d4f0 OR-gate + 0x0045ad10 bidirectional dispatch

    struct PhysProf {
        bool enabled = (std::getenv("RA2_PHYS_PROF") != nullptr);
        std::uint64_t winSteps = 0;
        double prevPoseMs = 0.0, debrisMs = 0.0, powerMs = 0.0, magicMs = 0.0;
        double hoverMs = 0.0, magnetMs = 0.0, burstMs = 0.0, pistonMs = 0.0;
        double dashpotMs = 0.0, arenaJointMs = 0.0, flatDragMs = 0.0;
        double joltMs = 0.0, flushMs = 0.0;
        double magicP1Ms = 0.0, magicP3Ms = 0.0;
        std::atomic<std::uint64_t> cAdded{0}, cPersisted{0}, cPassSpd{0}, cPassGate{0};
        std::uint64_t cEmitted = 0, cBiteCasts = 0, cCompPairs = 0;
    } prof;

    struct RA2ContactListener final : public JPH::ContactListener {
        Impl* owner = nullptr;
        static int resolveSubIdx(const Body& b, const BodyImpactMeta& meta, SubShapeID sid) {
            if (meta.subShapeComp.empty()) return -1;
            if (meta.subShapeComp.size() == 1) return 0;
            const Shape* s = b.GetShape();
            if (!s || s->GetType() != EShapeType::Compound) return 0;
            SubShapeID rem;
            const uint32 idx = static_cast<const CompoundShape*>(s)->GetSubShapeIndexFromID(sid, rem);
            return idx < meta.subShapeComp.size() ? static_cast<int>(idx) : -1;
        }
        void recordContact(const Body& b1, const Body& b2, const ContactManifold& manifold, bool isPersisted) const {
            if (!owner) return;
            if (owner->prof.enabled) {
                if (isPersisted) owner->prof.cPersisted.fetch_add(1, std::memory_order_relaxed);
                else owner->prof.cAdded.fetch_add(1, std::memory_order_relaxed);
            }
            const uint32_t idx1 = b1.GetID().GetIndex();
            const uint32_t idx2 = b2.GetID().GetIndex();
            if (idx1 >= owner->bodyMeta.size() || idx2 >= owner->bodyMeta.size()) return;
            const BodyImpactMeta& m1 = owner->bodyMeta[idx1];
            const BodyImpactMeta& m2 = owner->bodyMeta[idx2];
            if (m1.isStatic && m2.isStatic) return;
            if (!(m1.isCannonBall || m2.isCannonBall) && m1.botSlot >= 0 && m1.botSlot == m2.botSlot) return;

            const uint nPts = static_cast<uint>(manifold.mRelativeContactPointsOn1.size());
            RVec3 contactPt = manifold.mBaseOffset;
            if (nPts > 0) {
                Vec3 sumRel = Vec3::sZero();
                const uint nPts2 = static_cast<uint>(manifold.mRelativeContactPointsOn2.size());
                for (uint pi = 0; pi < nPts; ++pi) {
                    Vec3 p = manifold.mRelativeContactPointsOn1[pi];
                    if (pi < nPts2) p = 0.5f * (p + manifold.mRelativeContactPointsOn2[pi]);
                    sumRel += p;
                }
                contactPt = manifold.mBaseOffset + RVec3(sumRel / static_cast<float>(nPts));
            }
            const Vec3 normal = manifold.mWorldSpaceNormal.NormalizedOr(Vec3::sAxisY());
            const Vec3 v1 = b1.GetPointVelocity(contactPt);
            const Vec3 v2 = b2.GetPointVelocity(contactPt);
            const float closingSpeed = std::fabs((v1 - v2).Dot(normal));

            // Suppress resting solver jitter only; retail 0x0052d740 uses minSpeed=0 and relies on 1/freq + >=10 dmg gate.
            (void)isPersisted;
            if (closingSpeed < 0.05f) return;
            if (owner->prof.enabled) owner->prof.cPassSpd.fetch_add(1, std::memory_order_relaxed);

            const bool useRetailGate = (owner->impactCooldownOverrideSteps == 0);
            const bool isStandaloneTestPair = (m1.subShapeDmgScale.empty() && m2.subShapeDmgScale.empty() &&
                                               !m1.arenaSubMat.hasOverride && !m2.arenaSubMat.hasOverride &&
                                               !m1.isCannonBall && !m2.isCannonBall);
            if (useRetailGate && !isStandaloneTestPair && m1.botSlot < 0 && m2.botSlot < 0) {
                if (closingSpeed < 1.6f || (m1.arenaSubMat.soundTag < 0 && m2.arenaSubMat.soundTag < 0)) return;
            }

            // Calibrated RA2 rigid-body impulse J (FUN_0045a5a0): static=0.08 invMass, dynamic>=0.01 (100 kg cap), 0.5 factor.
            const float invM1 = (m1.isStatic || m1.ra2Mass <= 0.f) ? 0.08f : std::max(1.f / m1.ra2Mass, 0.01f);
            const float invM2 = (m2.isStatic || m2.ra2Mass <= 0.f) ? 0.08f : std::max(1.f / m2.ra2Mass, 0.01f);
            float rot1 = 0.f, rot2 = 0.f;
            if (!m1.isStatic && b1.GetMotionType() == EMotionType::Dynamic) {
                const Vec3 r1 = Vec3(contactPt - b1.GetCenterOfMassPosition());
                const Vec3 r1xn = r1.Cross(normal);
                const Vec3 invI1_r1xn = b1.GetInverseInertia().Multiply3x3(r1xn) * m1.inertiaInvScale;
                rot1 = std::max(0.f, r1xn.Dot(invI1_r1xn));
            }
            if (!m2.isStatic && b2.GetMotionType() == EMotionType::Dynamic) {
                const Vec3 r2 = Vec3(contactPt - b2.GetCenterOfMassPosition());
                const Vec3 r2xn = r2.Cross(normal);
                const Vec3 invI2_r2xn = b2.GetInverseInertia().Multiply3x3(r2xn) * m2.inertiaInvScale;
                rot2 = std::max(0.f, r2xn.Dot(invI2_r2xn));
            }
            const float denom = invM1 + invM2 + rot1 + rot2;
            const float impulseJ = denom > 1e-6f ? (closingSpeed / denom) * 0.5f : 0.f;

            const int siA = resolveSubIdx(b1, m1, manifold.mSubShapeID1);
            const int siB = resolveSubIdx(b2, m2, manifold.mSubShapeID2);
            const float freqA = (siA >= 0 && static_cast<size_t>(siA) < m1.subShapeFreq.size()) ? m1.subShapeFreq[siA] : 1.0f;
            const float freqB = (siB >= 0 && static_cast<size_t>(siB) < m2.subShapeFreq.size()) ? m2.subShapeFreq[siB] : 1.0f;
            const bool wepA = (siA >= 0 && static_cast<size_t>(siA) < m1.subShapeIsWeapon.size() && m1.subShapeIsWeapon[siA] != 0);
            const bool wepB = (siB >= 0 && static_cast<size_t>(siB) < m2.subShapeIsWeapon.size() && m2.subShapeIsWeapon[siB] != 0);
            const float dmgScaleA = (siA >= 0 && static_cast<size_t>(siA) < m1.subShapeDmgScale.size()) ? m1.subShapeDmgScale[siA] : -1.f;
            const float piercingA = (siA >= 0 && static_cast<size_t>(siA) < m1.subShapePiercing.size()) ? m1.subShapePiercing[siA] : 0.f;
            const float concussionA = (siA >= 0 && static_cast<size_t>(siA) < m1.subShapeConcussion.size()) ? m1.subShapeConcussion[siA] : 1.f;
            const float dmgScaleB = (siB >= 0 && static_cast<size_t>(siB) < m2.subShapeDmgScale.size()) ? m2.subShapeDmgScale[siB] : -1.f;
            const float piercingB = (siB >= 0 && static_cast<size_t>(siB) < m2.subShapePiercing.size()) ? m2.subShapePiercing[siB] : 0.f;
            const float concussionB = (siB >= 0 && static_cast<size_t>(siB) < m2.subShapeConcussion.size()) ? m2.subShapeConcussion[siB] : 1.f;

            // Pre-filter non-actionable contacts before taking impactMutex (matches flushStepImpacts() gate).
            if (useRetailGate && !(m1.botSlot < 0 && m2.botSlot < 0)) {
                const float arenaScaleA = m1.arenaSubMat.hasOverride ? m1.arenaSubMat.damageScale : -1.f;
                const float arenaScaleB = m2.arenaSubMat.hasOverride ? m2.arenaSubMat.damageScale : -1.f;
                const float maxDmgAB = estMaxContactDmg(m1.isCannonBall, m1.botSlot, arenaScaleA,
                                                        dmgScaleA, piercingA, concussionA, dmgScaleB,
                                                        closingSpeed, impulseJ);
                const float maxDmgBA = estMaxContactDmg(m2.isCannonBall, m2.botSlot, arenaScaleB,
                                                        dmgScaleB, piercingB, concussionB, dmgScaleA,
                                                        closingSpeed, impulseJ);
                const bool damagePossible = (maxDmgAB < 0.f || maxDmgAB >= 10.0f) ||
                                            (maxDmgBA < 0.f || maxDmgBA >= 10.0f);
                if (!damagePossible) {
                    const bool wantArenaFxA = (m1.botSlot < 0 && arenaScaleA >= 0.f &&
                                               (maxDmgAB > 0.5f || (arenaScaleA == 0.f && closingSpeed >= 1.2f)));
                    const bool wantArenaFxB = (m2.botSlot < 0 && arenaScaleB >= 0.f &&
                                               (maxDmgBA > 0.5f || (arenaScaleB == 0.f && closingSpeed >= 1.2f)));
                    if (!(closingSpeed >= 2.5f || wantArenaFxA || wantArenaFxB)) return;
                }
            }

            ImpactEvent ev;
            ev.bodyA = b1.GetID().GetIndexAndSequenceNumber();
            ev.bodyB = b2.GetID().GetIndexAndSequenceNumber();
            ev.botA = m1.botSlot;
            ev.compA = (siA >= 0) ? m1.subShapeComp[siA] : -1;
            ev.botB = m2.botSlot;
            ev.compB = (siB >= 0) ? m2.subShapeComp[siB] : -1;
            ev.staticA = m1.isStatic;
            ev.staticB = m2.isStatic;
            if (m1.arenaSubMat.hasOverride) {
                ev.arenaMatKindA = m1.arenaSubMat.materialKind;
                ev.arenaDamageScaleA = m1.arenaSubMat.damageScale;
                ev.arenaSoundTagA = m1.arenaSubMat.soundTag;
            }
            if (m2.arenaSubMat.hasOverride) {
                ev.arenaMatKindB = m2.arenaSubMat.materialKind;
                ev.arenaDamageScaleB = m2.arenaSubMat.damageScale;
                ev.arenaSoundTagB = m2.arenaSubMat.soundTag;
            }
            ev.isCannonBallA = m1.isCannonBall;
            ev.isCannonBallB = m2.isCannonBall;
            ev.point = V3{static_cast<float>(contactPt.GetX()), static_cast<float>(contactPt.GetY()), static_cast<float>(contactPt.GetZ())};
            ev.normal = fromJ(normal);
            ev.closingSpeed = closingSpeed;
            ev.impulseJ = impulseJ;

            if (owner->prof.enabled) owner->prof.cPassGate.fetch_add(1, std::memory_order_relaxed);
            owner->pushRawImpact(RawImpact{ev, freqA, freqB, wepA || wepB,
                                           dmgScaleA, piercingA, concussionA,
                                           dmgScaleB, piercingB, concussionB,
                                           siA, siB});
        }
        void applySurfaceFrictionOverrides(const Body& b1, const Body& b2, const ContactManifold& manifold,
                                           ContactSettings& ioSettings) const {
            if (b1.IsStatic() == b2.IsStatic()) return;  // only dynamic-vs-static contacts
            if (std::fabs(manifold.mWorldSpaceNormal.GetY()) < 0.45f) {
                ioSettings.mCombinedFriction = std::min(ioSettings.mCombinedFriction, 0.18f);
            } else if (owner && owner->surfaceGripScale < 0.99f) {
                ioSettings.mCombinedFriction *= owner->surfaceGripScale;
            }
        }
        void applySpinnerContactOverrides(const Body& b1, const Body& b2, ContactSettings& ioSettings) const {
            if (!owner || b1.IsStatic() || b2.IsStatic()) return;
            const uint32_t idx1 = b1.GetID().GetIndex();
            const uint32_t idx2 = b2.GetID().GetIndex();
            if (idx1 >= owner->bodyMeta.size() || idx2 >= owner->bodyMeta.size()) return;
            const BodyImpactMeta& m1 = owner->bodyMeta[idx1];
            const BodyImpactMeta& m2 = owner->bodyMeta[idx2];
            if (m1.botSlot >= 0 && m1.botSlot == m2.botSlot) return;  // never self-collision

            const bool spin1 = m1.isSpinSubBody && !m1.isWheelBody;
            const bool spin2 = m2.isSpinSubBody && !m2.isWheelBody;
            if (!spin1 && !spin2) return;

            constexpr float kMinSpinOmega = 15.f;
            const float w1 = spin1 ? b1.GetAngularVelocity().Length() : 0.f;
            const float w2 = spin2 ? b2.GetAngularVelocity().Length() : 0.f;
            const float maxW = std::max(w1, w2);
            if (maxW <= kMinSpinOmega) return;

            // Cap tangential sliding friction on fast-spinning weapon impacts so consecutive 240 Hz
            // substeps don't act like a Coulomb disc brake against the spinner.
            const float fricT = std::clamp((maxW - kMinSpinOmega) / 25.f, 0.f, 1.f);
            const float fricCap = 0.45f - 0.33f * fricT;  // ramps smoothly down to 0.12 at >= 40 rad/s
            ioSettings.mCombinedFriction = std::min(ioSettings.mCombinedFriction, fricCap);
        }
        void OnContactAdded(const Body& inBody1, const Body& inBody2, const ContactManifold& inManifold,
                            ContactSettings& ioSettings) override {
            applySurfaceFrictionOverrides(inBody1, inBody2, inManifold, ioSettings);
            applySpinnerContactOverrides(inBody1, inBody2, ioSettings);
            recordContact(inBody1, inBody2, inManifold, false);
        }
        void OnContactPersisted(const Body& inBody1, const Body& inBody2, const ContactManifold& inManifold,
                                ContactSettings& ioSettings) override {
            applySurfaceFrictionOverrides(inBody1, inBody2, inManifold, ioSettings);
            applySpinnerContactOverrides(inBody1, inBody2, ioSettings);
            recordContact(inBody1, inBody2, inManifold, true);
        }
    };
    RA2ContactListener contactListener;
    struct MagicWheel {
        BodyId chassis, wheel;
        Vec3 localPoint, localAxis;
        float radius;
        float drive = 0.f;
        float spin = 0.f;
        float grip = 1.f;
        float gripRaw = 1.f;
        float resistance = 0.2f;
        float shaftSpeed = 36.f;
        int hinge = -1;
        bool driven = true;
        bool grounded = false;
        bool steered = false;
        int steerHinge = -1;
        float maxSteer = 0.61f;
        int chassisIdx = -1;
        int botSlot = -1;
        float elecRate = 0.f;
        float hpScale = 1.f;
        bool disabled = false;
        bool noSpin = false;
        float rollAngle = 0.f;
        RefConst<Shape> gripShape;
    };
    std::vector<MagicWheel> wheels;
    std::vector<BodyId> chassisIds;
    std::vector<bool> chassisIsCar;
    struct WheelContact {
        Vec3 center = Vec3::sZero();
        Vec3 axis = Vec3::sAxisX();
        Vec3 normal = Vec3::sAxisY();
        Vec3 supportVel = Vec3::sZero();
        BodyId supportId = kInvalidBody;
        RVec3 supportPt = RVec3::sZero();
        bool grounded = false;
        bool dynamicSupport = false;
    };
    std::vector<WheelContact> wheelContacts;
    struct ChassisAgg {
        BodyId id = kInvalidBody;
        Vec3 allWheelPosSum = Vec3::sZero();
        Vec3 groundedPosSum = Vec3::sZero();
        Vec3 supportVelSum = Vec3::sZero();
        Vec3 com = Vec3::sZero();
        Vec3 pv = Vec3::sZero();
        Vec3 av = Vec3::sZero();
        Vec3 driveTorqueSum = Vec3::sZero();
        Vec3 accumForce = Vec3::sZero();
        Vec3 accumTorque = Vec3::sZero();
        int allWheelCount = 0;
        int groundedCount = 0;
        float mass = 1.f;
        float invMass = 0.f;
        float invIy = 0.f;
        float invImax = 0.f;
        bool isCar = false;
        bool hasSteered = false;
        bool anyDrive = false;
    };
    std::vector<ChassisAgg> chassisAggs;
    std::vector<float> botMassCache;
    bool botMassDirty = true;
    float maxSpeed = 24.f;
    float surfaceGripScale = 1.f;
    struct Zone {
        RefConst<Shape> shape;
        BodyId hostBody = kInvalidBody;
        Vec3 localOffset = Vec3::sZero();
        int ignoreGroup = -1;
        bool disabled = false;
        std::vector<std::pair<int, bool>> active;  // (robotGroup, hitChassis)
        std::vector<std::pair<int, bool>> scratchCurrent;
    };
    std::vector<Zone> zones;
    struct BurstActuator {
        ConstraintId constraint = -1;
        BodyId bodyA = kInvalidBody, bodyB = kInvalidBody;
        float target = 0.f;
        float fireSpeed = 20.f, fireLimit = 2000.f;
        float retractSpeed = 5.f, retractLimit = 500.f;
        float holdSecs = 0.5f;
        BurstState state = BurstState::Idle;
        float timer = 0.f;
        bool fireRequested = false;
        bool locked = false;
        float cooldownSecs = 0.f;
        float cooldownTimer = 0.f;
        float drainWindow = 0.f;
        float drainTimer = 0.f;
        int botSlot = -1;
        float powerRate = 0.f;
        float hpScale = 1.f;
        bool lifeless = false;
        bool disabled = false;
        float retractCheckT = 0.f;
        float retractBestAbs = 0.f;
        bool isInvertedThruster = false;
        Vec3 localThrustPoint = Vec3::sZero();
        Vec3 localThrustDir = Vec3::sZero();
    };
    std::vector<BurstActuator> bursts;
    std::vector<BurstActuator> pistons;
    struct BotPowerPool {
        float elecCharge = 0.f, elecMaxCharge = 0.f, elecMaxOut = 0.f, elecDemand = 0.f, elecScale = 1.f;
        float airCharge = 0.f, airMaxCharge = 0.f, airMaxOut = 0.f, airDemand = 0.f, airScale = 1.f;
        float extraElecDemand = 0.f, extraAirDemand = 0.f;
        float elecSupplyHpScale = 1.f, airSupplyHpScale = 1.f;
        bool hasBattery = false, hasAirTank = false;
        bool configured = false;
    };
    std::vector<BotPowerPool> botPowers;
    struct PoweredJoint {
        int botSlot = -1;
        float rate = 0.f;
        float cmdVel = 0.f;
        float cmdLimit = 0.f;
        float demandFrac = 0.f;
        float hpScale = 1.f;
        bool disabled = false;
        bool isServo = false;
        bool oneWayAssist = false;
        bool holding = false;
        float holdTarget = 0.f;
        float holdLimit = 0.f;
        bool isLimited = false;
        bool isLocked = false;
        bool managedByBurst = false;
        float limitMin = -JPH_PI;
        float limitMax = JPH_PI;
    };
    static void applyHingeMotorCmd(HingeConstraint* h, const PoweredJoint& hp, float elecSc, float hpSc = 1.f) {
        MotorSettings& ms = h->GetMotorSettings();
        if (hp.isLocked) {
            ms.mMinTorqueLimit = 0.f;
            ms.mMaxTorqueLimit = 0.f;
            h->SetMotorState(EMotorState::Off);
            return;
        }
        const float velSc = elecSc * hpSc;
        // Stock RA2 SpinMotor scales commanded velocity by HP (100% -> 50%) while keeping maxTorque (gain * 40) intact
        // unless battery supply (elecSc) drops.
        const float torqueSc = (!hp.isServo && !hp.isLimited && hpSc > 0.f) ? elecSc : velSc;
        float effVel = hp.cmdVel * velSc;
        float effTorque = hp.cmdLimit * torqueSc;
        if (hp.isLimited) {
            effVel = std::clamp(effVel, -kMaxLimitedHingeVel, kMaxLimitedHingeVel);
            effTorque = std::min(effTorque, kMaxLimitedHingeTorque);
        } else if (!hp.isServo) {
            constexpr float kMaxUnlimitedTorque = 100000.f;
            effVel = std::clamp(effVel, -kMaxUnlimitedSpinVel, kMaxUnlimitedSpinVel);
            effTorque = std::min(effTorque, kMaxUnlimitedTorque);
        }
        if (effTorque <= 1e-4f || (hp.isLimited && !hp.isServo && std::fabs(effVel) <= 1e-3f)) {
            ms.mMinTorqueLimit = 0.f;
            ms.mMaxTorqueLimit = 0.f;
            h->SetMotorState(EMotorState::Off);
            return;
        }
        if (hp.isLimited) {
            const float cur = h->GetCurrentAngle();
            constexpr float kStopTol = 0.04f;
            if ((effVel > 0.f && cur >= hp.limitMax - kStopTol) ||
                (effVel < 0.f && cur <= hp.limitMin + kStopTol)) {
                const float holdT = std::min(effTorque, 600.f);
                ms.mMinTorqueLimit = -holdT;
                ms.mMaxTorqueLimit = holdT;
                h->SetMotorState(EMotorState::Velocity);
                h->SetTargetAngularVelocity(0.f);
                return;
            }
        }
        if (hp.isServo && hp.oneWayAssist && std::fabs(effVel) > 1e-3f) {
            if (effVel > 0.f) {
                ms.mMinTorqueLimit = 0.f;
                ms.mMaxTorqueLimit = effTorque;
            } else {
                ms.mMinTorqueLimit = -effTorque;
                ms.mMaxTorqueLimit = 0.f;
            }
        } else {
            ms.mMinTorqueLimit = -effTorque;
            ms.mMaxTorqueLimit = effTorque;
        }
        h->SetMotorState(EMotorState::Velocity);
        h->SetTargetAngularVelocity(effVel);
    }
    std::vector<PoweredJoint> hingePowers;
    std::vector<PoweredJoint> sliderPowers;
    float botElecScale(int botSlot) const {
        if (botSlot < 0 || botSlot >= static_cast<int>(botPowers.size())) return 1.f;
        return botPowers[botSlot].configured ? botPowers[botSlot].elecScale : 1.f;
    }
    float botLiveOutRatio(int botSlot, float demand) const {
        if (botSlot < 0 || botSlot >= static_cast<int>(botPowers.size())) return 1.f;
        const BotPowerPool& p = botPowers[botSlot];
        if (!p.configured) return 1.f;
        if (!p.hasBattery || p.elecMaxCharge <= 0.f || p.elecMaxOut <= 0.f || p.elecCharge <= 0.f) return 0.f;
        if (demand <= 0.f) return 1.f;
        const float frac = std::clamp(p.elecCharge / p.elecMaxCharge, 0.f, 1.f);
        return std::clamp((p.elecMaxOut * frac * p.elecSupplyHpScale) / demand, 0.f, 1.f);
    }
    float botAirScale(int botSlot) const {
        if (botSlot < 0 || botSlot >= static_cast<int>(botPowers.size())) return 1.f;
        return botPowers[botSlot].configured ? botPowers[botSlot].airScale : 1.f;
    }
    bool botCanFireAir(int botSlot) const {
        if (botSlot < 0 || botSlot >= static_cast<int>(botPowers.size())) return true;
        const BotPowerPool& p = botPowers[botSlot];
        if (!p.configured) return true;
        return p.hasAirTank && p.airMaxOut > 0.f && p.airCharge > 0.f;
    }
    struct AngularDashpot {
        BodyId body = kInvalidBody;
        float stiffness = 0.f;
        float dampingRatio = 0.45f;
        float yawStiffness = 0.f;
        float maxTiltRad = 0.66f;
        Quat restRot = Quat::sIdentity();
    };
    std::vector<AngularDashpot> angularDashpots;
    struct ArenaHinge {
        ConstraintId cid = -1;
        BodyId bodyA = kInvalidBody;
        BodyId bodyB = kInvalidBody;
        Vec3 localAxis1 = Vec3::sAxisY();
        bool isLimited = false;
        float origMin = -JPH_PI;
        float origMax = JPH_PI;
        bool negAxisB = false;
        bool reversedLimits = false;
        float maxVel = 0.f;
        float gain = 0.f;
        int dir = 0;
        bool locked = false;
        float lockAngle = 0.f;
        bool autoLockMin = false;
        bool autoLockMax = false;
        float motorTargetAngle = 0.f;
        bool motorTargetInit = false;
        int lastEffSign = 0;
        // Exact stock HingeController::Step (0x00481450) sign & truncation rule.
        float effectiveMotorVel() const {
            if (dir == 0 || std::fabs(maxVel) <= 1e-6f) return 0.f;
            float v = -(static_cast<float>(dir) * 0.01f * maxVel);
            if (std::fabs(v) >= 1.f) v = std::trunc(v);
            if (negAxisB) v = -v;
            if (reversedLimits) v = -v;
            return v;
        }
    };
    std::vector<ArenaHinge> arenaHinges;
    struct ArenaPrismatic {
        ConstraintId cid = -1;
        BodyId bodyA = kInvalidBody;
        BodyId bodyB = kInvalidBody;
        Vec3 unitAxis = Vec3::sAxisY();
        bool hasLimits = false;
        float origMin = 0.f;
        float origMax = 0.f;
        float maxVel = 0.f;
        float gain = 0.f;
        int dir = 0;
        bool locked = false;
        float lockPos = 0.f;
        bool autoLock = false;
    };
    std::vector<ArenaPrismatic> arenaPrismatics;
    void applyArenaHingeMotor(ArenaHinge& ah);
    void applyArenaPrismaticMotor(ArenaPrismatic& ap);
    ArenaHinge* findArenaHinge(ConstraintId c);
    ArenaPrismatic* findArenaPrismatic(ConstraintId c);
    struct HovercraftActuator {
        BodyId hostBody = kInvalidBody;
        Vec3 localPos = Vec3::sZero();
        Vec3 localFwd = Vec3(0.f, 0.f, 1.f);
        Vec3 localUp = Vec3::sAxisY();
        float power = 14.f;
        int botSlot = -1;
        float airRate = 20.f;
        float fwd = 0.f;
        float turn = 0.f;
        float hpScale = 1.f;
        bool disabled = false;
    };
    std::vector<HovercraftActuator> hovercrafts;
    struct MagnetActuator {
        BodyId hostBody = kInvalidBody;
        Vec3 localPos = Vec3::sZero();
        Vec3 localAxis = Vec3(0.f, 0.f, 1.f);
        int botSlot = -1;
        float elecRate = 600.f;
        float strength = 0.f;
        float hpScale = 1.f;
        bool disabled = false;
    };
    std::vector<MagnetActuator> magnets;
    std::vector<BodyID> flatDragBodies;
    std::vector<std::pair<BodyID, EMotionQuality>> motionQualityFlips;
    void parallelFor(int count, int minChunk, const std::function<void(int, int)>& fn);
    void stepPowerPools();
    void applyMagicDrive();
    void stepHovercrafts();
    void stepMagnets();
    void stepBurstMotors();
    void stepBurstPistons();
    void stepAngularDashpots();
    void stepArenaJoints();
    void stepFlatDrag();
    void stepDebrisGrace();
    void flushStepImpacts();
};

void PhysicsWorld::Impl::parallelFor(int count, int minChunk, const std::function<void(int, int)>& fn) {
    if (count <= 0) return;
    const int nWorkers = std::max(1, jobs.GetMaxConcurrency());
    const int chunk = std::max(1, minChunk);
    const int nJobs = std::min({64, nWorkers, (count + chunk - 1) / chunk});
    if (nJobs <= 1 || !parallelBarrier) {
        fn(0, count);
        return;
    }
    JobHandle handles[64];
    int nCreated = 0;
    const int perJob = (count + nJobs - 1) / nJobs;
    for (int j = 0; j < nJobs; ++j) {
        const int b = j * perJob;
        if (b >= count) break;
        const int e = std::min(count, b + perJob);
        handles[nCreated++] = jobs.CreateJob(
            "RA2Parallel", Color::sGreen,
            [&fn, b, e]() { fn(b, e); },
            1);
    }
    if (nCreated == 0) return;
    parallelBarrier->AddJobs(handles, static_cast<uint>(nCreated));
    JobHandle::sRemoveDependencies(handles, static_cast<uint>(nCreated), 1);
    jobs.WaitForJobs(parallelBarrier);
}

void PhysicsWorld::Impl::applyMagicDrive() {
    Impl& im = *this;
    if (im.wheels.empty()) return;
    BodyInterface& bi = im.system.GetBodyInterface();
    // Phase 1 runs strictly read-only before system.Update() with no concurrent body mutations,
    // so the lockless query/body-lock interfaces eliminate cross-thread read-lock contention.
    const NarrowPhaseQuery& nq = im.system.GetNarrowPhaseQueryNoLock();
    const BodyLockInterface& bli = im.system.GetBodyLockInterfaceNoLock();
    const int nWheels = static_cast<int>(im.wheels.size());
    im.wheelContacts.resize(nWheels);
    const auto mT0 = im.prof.enabled ? std::chrono::steady_clock::now() : std::chrono::steady_clock::time_point{};

    // Phase 1: Parallel read-only wheel ground contact detection across Jolt's thread pool.
    im.parallelFor(nWheels, 8, [&](int b, int e) {
        struct CollidableObjFilter final : public ObjectLayerFilter {
            bool ShouldCollide(ObjectLayer l) const override { return l != Layers::kNoCollide; }
        } objFilter;
        CollideShapeSettings csBase;
        csBase.mBackFaceMode = EBackFaceMode::IgnoreBackFaces;
        for (int wi = b; wi < e; ++wi) {
            const MagicWheel& w = im.wheels[wi];
            WheelContact& wc = im.wheelContacts[wi];
            wc.grounded = false;
            wc.dynamicSupport = false;
            wc.supportId = kInvalidBody;
            if (w.disabled) continue;

            const BodyID wid(w.wheel), cid(w.chassis);
            RefConst<Shape> wheelShape;
            RMat44 wheelTm;
            Quat rot = Quat::sIdentity();
            CollisionGroup::GroupID myGroup = CollisionGroup::cInvalidGroup;
            {
                BodyLockRead lock(bli, wid);
                if (!lock.Succeeded()) continue;
                const Body& wb = lock.GetBody();
                if (w.gripShape) {
                    wheelShape = w.gripShape;
                    wheelTm = wb.GetWorldTransform() * Mat44::sTranslation(w.gripShape->GetCenterOfMass());
                } else {
                    wheelShape = wb.GetShape();
                    wheelTm = wb.GetCenterOfMassTransform();
                }
                rot = wb.GetRotation();
                myGroup = wb.GetCollisionGroup().GetGroupID();
            }
            // Use the actual wheel traction mesh center (or wheel body COM), not the motor's inner hinge anchor,
            // so lever arms match the real track width on offset-axle motors (e.g. slim body, awcopal).
            wc.center = Vec3(wheelTm.GetTranslation());
            wc.axis = (rot * w.localAxis).Normalized();

            struct WheelSupportFilter final : public BodyFilter {
                BodyID selfWheel, selfChassis;
                CollisionGroup::GroupID group;
                WheelSupportFilter(BodyID wId, BodyID cId, CollisionGroup::GroupID g)
                    : selfWheel(wId), selfChassis(cId), group(g) {}
                bool ShouldCollide(const BodyID& inBodyID) const override {
                    return inBodyID != selfWheel && inBodyID != selfChassis;
                }
                bool ShouldCollideLocked(const Body& inBody) const override {
                    if (inBody.GetID() == selfWheel || inBody.GetID() == selfChassis) return false;
                    if (group != CollisionGroup::cInvalidGroup && inBody.GetCollisionGroup().GetGroupID() == group) return false;
                    return true;
                }
            } bodyFilter(wid, cid, myGroup);

            struct BestSupportCollector final : public CollideShapeCollector {
                float bestY = 0.2f;
                bool grounded = false;
                Vec3 normal = Vec3::sAxisY();
                BodyID bestSup;
                RVec3 supportPt = RVec3::sZero();
                void AddHit(const CollideShapeResult& hit) override {
                    const Vec3 hn = -hit.mPenetrationAxis.Normalized();
                    if (hn.GetY() >= bestY) {
                        bestY = hn.GetY();
                        normal = hn;
                        bestSup = hit.mBodyID2;
                        supportPt = RVec3(hit.mContactPointOn2);
                        grounded = true;
                    }
                }
            } col;

            csBase.mMaxSeparationDistance = w.gripShape ? 0.01f : 0.04f;
            nq.CollideShape(wheelShape, Vec3::sReplicate(1.f), wheelTm, csBase, RVec3::sZero(), col, {}, objFilter, bodyFilter);
            if (col.grounded) {
                wc.grounded = true;
                wc.normal = col.normal;
                wc.supportPt = col.supportPt;
                if (!col.bestSup.IsInvalid()) {
                    wc.supportId = col.bestSup.GetIndexAndSequenceNumber();
                    BodyLockRead sl(bli, col.bestSup);
                    if (sl.Succeeded() && sl.GetBody().GetMotionType() == EMotionType::Dynamic) {
                        wc.dynamicSupport = true;
                        wc.supportVel = sl.GetBody().GetPointVelocity(wc.supportPt);
                    } else {
                        wc.supportVel = Vec3::sZero();
                    }
                }
            }
        }
    });

    const auto mT1 = im.prof.enabled ? std::chrono::steady_clock::now() : std::chrono::steady_clock::time_point{};
    if (im.prof.enabled) {
        im.prof.magicP1Ms += std::chrono::duration<double, std::milli>(mT1 - mT0).count();
    }
    // Phase 2: O(W) + O(C) chassis centroid & cached total attached robot mass gather
    // (sums all currently-attached bodies per botSlot only when botMassDirty; detached debris has botSlot == -1).
    const size_t nChassis = im.chassisIds.size();
    if (im.botMassDirty) {
        im.botMassCache.assign(im.botMassCache.size(), 0.f);
        for (const BodyID& bid : im.flatDragBodies) {
            const uint32_t idx = bid.GetIndex();
            if (idx >= im.bodyMeta.size()) continue;
            const int slot = im.bodyMeta[idx].botSlot;
            if (slot < 0 || slot >= 1024) continue;
            BodyLockRead bl(bli, bid);
            if (!bl.Succeeded()) continue;
            const float invM = bl.GetBody().GetMotionProperties()->GetInverseMass();
            if (invM > 0.f) {
                if (static_cast<size_t>(slot) >= im.botMassCache.size()) {
                    im.botMassCache.resize(static_cast<size_t>(slot) + 1, 0.f);
                }
                im.botMassCache[slot] += 1.f / invM;
            }
        }
        im.botMassDirty = false;
    }
    im.chassisAggs.resize(nChassis);
    for (size_t c = 0; c < nChassis; ++c) {
        ChassisAgg& ag = im.chassisAggs[c];
        ag = ChassisAgg{};
        ag.id = im.chassisIds[c];
        ag.isCar = im.chassisIsCar[c];
        BodyLockRead cl(bli, BodyID(ag.id));
        if (cl.Succeeded()) {
            const Body& cb = cl.GetBody();
            if (cb.GetMotionProperties()->GetInverseMass() > 0.f)
                ag.mass = 1.f / cb.GetMotionProperties()->GetInverseMass();
            const uint32_t cIdx = BodyID(ag.id).GetIndex();
            if (cIdx < im.bodyMeta.size()) {
                const int slot = im.bodyMeta[cIdx].botSlot;
                if (slot >= 0 && static_cast<size_t>(slot) < im.botMassCache.size() &&
                    im.botMassCache[slot] > ag.mass) {
                    ag.mass = im.botMassCache[slot];
                }
            }
            ag.com = Vec3(cb.GetCenterOfMassPosition());
            ag.pv = cb.GetLinearVelocity();
            ag.av = cb.GetAngularVelocity();
            const MotionProperties* mp = cb.GetMotionProperties();
            const Vec3 invIDiag = mp->GetInverseInertiaDiagonal();
            ag.invMass = mp->GetInverseMass();
            ag.invIy = cb.GetInverseInertia()(1, 1);
            ag.invImax = std::max({invIDiag.GetX(), invIDiag.GetY(), invIDiag.GetZ()});
        }
    }
    for (int wi = 0; wi < nWheels; ++wi) {
        const MagicWheel& w = im.wheels[wi];
        const WheelContact& wc = im.wheelContacts[wi];
        if (w.disabled) continue;
        if (w.chassisIdx < 0 || static_cast<size_t>(w.chassisIdx) >= nChassis) continue;
        ChassisAgg& ag = im.chassisAggs[w.chassisIdx];
        ag.allWheelPosSum += wc.center;
        ++ag.allWheelCount;
        if (w.steered && wc.grounded) ag.hasSteered = true;
    }

    const float surfGrip = im.surfaceGripScale;
    const float gMag = std::max(0.1f, im.system.GetGravity().Length());
    // Phase 3: O(W) + O(C) deterministic force application.
    for (int wi = 0; wi < nWheels; ++wi) {
        MagicWheel& w = im.wheels[wi];
        if (w.disabled) continue;
        const WheelContact& wc = im.wheelContacts[wi];
        w.grounded = wc.grounded;
        if (!wc.grounded) {
            if (w.steered && w.radius > 0.f && std::fabs(w.spin) > 1e-3f) {
                const float eScale = ((w.botSlot >= 0 && w.elecRate > 0.f) ? im.botElecScale(w.botSlot) : 1.f) * w.hpScale;
                w.rollAngle = std::fmod(w.rollAngle + (w.spin * w.shaftSpeed * eScale) * kStep, 2000.f * JPH_PI);
            }
            continue;
        }
        if (w.chassisIdx < 0 || static_cast<size_t>(w.chassisIdx) >= nChassis) continue;
        ChassisAgg& gc = im.chassisAggs[w.chassisIdx];
        const BodyID wid(w.wheel), cid(w.chassis);

        if (w.hinge >= 0) {
            auto* hc = static_cast<HingeConstraint*>(im.constraints[w.hinge].GetPtr());
            MotorSettings& ms = hc->GetMotorSettings();
            ms.mMinTorqueLimit = 0.f;
            ms.mMaxTorqueLimit = 0.f;
            hc->SetMotorState(EMotorState::Off);
        }
        Vec3 dir = wc.axis.Cross(wc.normal);
        if (dir.LengthSq() < 1e-6f) continue;
        dir = dir.Normalized();

        const Vec3 cen = gc.allWheelCount > 0 ? (gc.allWheelPosSum / static_cast<float>(gc.allWheelCount)) : wc.center;
        const Vec3 supportVel = wc.dynamicSupport ? wc.supportVel : Vec3::sZero();
        gc.supportVelSum += supportVel;
        gc.groundedPosSum += wc.center;
        if (w.drive != 0.f) gc.anyDrive = true;
        ++gc.groundedCount;

        const float nTotal = static_cast<float>(std::max(1, gc.allWheelCount));
        const float wheelLoad = gc.mass / nTotal;
        const Vec3 relPv = gc.pv - supportVel;
        const Vec3 contactV = relPv + gc.av.Cross(wc.center - gc.com);
        if (w.radius > 0.f && !w.noSpin) {
            const float roll = contactV.Dot(dir) / w.radius;
            if (w.steered) {
                w.rollAngle = std::fmod(w.rollAngle + roll * kStep, 2000.f * JPH_PI);
            } else {
                bi.SetAngularVelocity(wid, gc.av + wc.axis * roll);
            }
        }
        const Vec3 cenOff(cen.GetX() - gc.com.GetX(), 0.f, cen.GetZ() - gc.com.GetZ());
        const Vec3 relCenV = relPv + gc.av.Cross(cenOff);
        const bool isCar = gc.isCar;
        Vec3 fwd = dir;
        Vec3 side = wc.axis - wc.normal * wc.axis.Dot(wc.normal);
        side = side.LengthSq() > 1e-6f ? side.Normalized() : wc.axis;
        const float maxF = w.grip * gMag * wheelLoad;
        const float eScale = ((w.botSlot >= 0 && w.elecRate > 0.f) ? im.botElecScale(w.botSlot) : 1.f) * w.hpScale;
        const float latMaxF = maxF * surfGrip;
        Vec3 force = Vec3::sZero();
        if (isCar) {
            const float latRate = 12.5f * w.grip;
            const float latF = std::clamp(-contactV.Dot(side) * wheelLoad * latRate * surfGrip, -latMaxF, latMaxF);
            force = side * latF;
            gc.accumTorque += Vec3(0.f, (wc.center - cen).Cross(force).GetY(), 0.f);
        } else {
            // Retail RA2 MagicMobility (0x00485987 -> 0x00485C04 applyImpulseAtCOM):
            // 1) Centroid sideways drift cancellation kills mecanum/tail-out sliding.
            const float latRate = std::min(20.0f * w.gripRaw, 80.0f);
            const float latF = std::clamp(-relCenV.Dot(side) * wheelLoad * latRate * surfGrip, -latMaxF, latMaxF);
            force = side * latF;
            // 2) Light per-wheel yaw-scrub damping prevents high-speed turn power-sliding
            //    without bogging down modest-torque 4WD bots (259, Judge Shred 2, Razer).
            const float scrubVel = (contactV - relCenV).Dot(side);
            const float scrubRate = std::clamp(w.resistance * 6.0f, 0.8f, 2.5f);
            const float scrubF = std::clamp(-scrubVel * wheelLoad * scrubRate * surfGrip, -latMaxF, latMaxF);
            gc.accumTorque += Vec3(0.f, (wc.center - cen).Cross(side * scrubF).GetY(), 0.f);
        }
        // Retail RA2 velocity-proportional rolling resistance (0x00485AA1) along wheel forward axis,
        // using wheel contact velocity and applying arm x F torque (0x00485AF4 - 0x00485B26).
        const float fwdVel = contactV.Dot(fwd);
        float fwdDragMag = -fwdVel * (gc.mass / nTotal) * (6.0f * w.resistance) * surfGrip;
        if (w.drive == 0.f && w.driven) {
            fwdDragMag += -fwdVel * (gc.mass / nTotal) * (5.5f * w.gripRaw) * surfGrip;
        }
        const Vec3 fwdDrag = fwd * fwdDragMag;
        force += fwdDrag;
        gc.accumTorque += Vec3(0.f, (wc.center - cen).Cross(fwdDrag).GetY(), 0.f);
        Vec3 push = Vec3::sZero();
        if (w.drive != 0.f) {
            const float sgn = w.drive < 0.f ? -1.f : 1.f;
            const Vec3 d = fwd * sgn;
            // Retail MagicMobility::ApplyAction (0x004858F4): drive force uses grip * drive only.
            const float driveEff = eScale;
            push = d * (std::abs(w.drive) * w.gripRaw * driveEff);
            const Vec3 arm = (wc.center - cen) + (cen - gc.com) * 0.25f;
            const Vec3 torque = arm.Cross(push);
            gc.accumForce += push;
            gc.driveTorqueSum += torque;
        }
        gc.accumForce += force;
        if (wc.dynamicSupport) bi.AddForce(BodyID(wc.supportId), -(push + force), wc.supportPt);
    }

    // Retail RA2 MagicMobility per-chassis terms (0x00485C32 - 0x00485E8C):
    // turn deadzone (145 N*m), grounded quadratic angular brake, mass-scaled ground/air drag,
    // speed-proportional downforce (-2 * |v| * |g|), and 10 rad/s grounded angular speed limiter.
    for (size_t ci = 0; ci < nChassis; ++ci) {
        ChassisAgg& gc = im.chassisAggs[ci];
        const BodyID cid(gc.id);
        Vec3 totalF = gc.accumForce;
        Vec3 totalT = gc.accumTorque;
        const float maxKAng = (gc.invImax > 0.f) ? (0.5f / (gc.invImax * kStep)) : 0.f;
        const float maxKLin = (gc.invMass > 0.f) ? (0.5f / (gc.invMass * kStep)) : 0.f;
        // 1) Turn torque deadzone (0x00485C32, 145 N*m) + grounded quadratic angular brake (0x00485CB5 -> 0x00485EC0, 0.05 * 60 = 3.0).
        if (gc.driveTorqueSum.Length() > 145.f) {
            totalT += gc.driveTorqueSum;
            const float driveYaw = gc.driveTorqueSum.GetY();
            const float wy = gc.av.GetY();
            if (gc.groundedCount > 0 && gc.allWheelCount > 0 &&
                std::fabs(driveYaw) > 145.f && wy * driveYaw < 0.f && std::fabs(wy) > 1e-4f) {
                const float wMag = gc.av.Length();
                const float gFrac = static_cast<float>(gc.groundedCount) / static_cast<float>(gc.allWheelCount);
                float rawYaw = (wMag * 3.0f + 4.0f) * gc.mass * gFrac * surfGrip * std::fabs(wy);
                if (gc.invIy > 0.f) {
                    const float maxYaw = 0.5f * std::fabs(wy) / (gc.invIy * kStep);
                    rawYaw = std::min(rawYaw, maxYaw);
                }
                totalT += Vec3(0.f, -std::copysign(rawYaw, wy), 0.f);
            }
        } else if (gc.groundedCount > 0) {
            const float wMag = gc.av.Length();
            if (wMag > 1e-4f && gc.allWheelCount > 0) {
                const float gFrac = static_cast<float>(gc.groundedCount) / static_cast<float>(gc.allWheelCount);
                // Cap explicit-Euler gain so eigenvalues of (I - k*dt*I^-1) stay in [0.5, 1) even for
                // heavy-shell/light-chassis bots (Tempest) and small AW/BW chassis (BW-Robokilase).
                const float kBrake = std::min((wMag * 3.0f + 4.0f) * gc.mass * gFrac * surfGrip, maxKAng);
                totalT += -gc.av * kBrake;
            }
        }

        // 2) Linear drag (0x00485D0C - 0x00485D69): -1.0*mass*v grounded (all axes), -0.10*mass*v airborne.
        if (gc.groundedCount > 0) {
            const Vec3 avgCen = gc.groundedPosSum / static_cast<float>(gc.groundedCount);
            const Vec3 cenOff(avgCen.GetX() - gc.com.GetX(), 0.f, avgCen.GetZ() - gc.com.GetZ());
            const Vec3 avgSup = gc.supportVelSum / static_cast<float>(gc.groundedCount);
            const Vec3 v = gc.pv + gc.av.Cross(cenOff) - avgSup;
            const float kLinX = std::min(gc.mass * surfGrip, maxKLin);
            const float kLinY = std::min(gc.mass, maxKLin);
            totalF += Vec3(-v.GetX() * kLinX, -v.GetY() * kLinY, -v.GetZ() * kLinX);
        } else {
            totalF += -gc.pv * std::min(0.10f * gc.mass, maxKLin);
        }

        // 3) Speed downforce (0x00485D6E - 0x00485DF3): F_y = -2.0 * |v| * |g|.
        const float spd = gc.pv.Length();
        if (spd > 1e-4f) {
            totalF += Vec3(0.f, -2.0f * spd * gMag, 0.f);
        }

        // 4) Grounded chassis angular velocity limiter (0x00485DFF - 0x00485E8C -> 0x00485EC0, 0.10 * 60 = 6.0): 10 rad/s cap.
        if (gc.groundedCount > 0) {
            const float wMag = gc.av.Length();
            if (wMag > 10.f) {
                const Vec3 excess = gc.av - gc.av * (10.f / wMag);
                const float kLim = std::min(6.0f * gc.mass, maxKAng);
                totalT += -excess * kLim;
            }
        }

        // Single BodyLockWrite per chassis instead of 6-10 separate BodyInterface locks.
        // Call bi.ActivateBody strictly outside the BodyLockWrite scope (it locks cid internally).
        if (totalF.LengthSq() > 0.f || totalT.LengthSq() > 0.f) {
            bool needActivate = false;
            {
                BodyLockWrite cl(im.system.GetBodyLockInterface(), cid);
                if (cl.Succeeded()) {
                    Body& cb = cl.GetBody();
                    if (cb.IsDynamic()) {
                        if (totalF.LengthSq() > 0.f) cb.AddForce(totalF);
                        if (totalT.LengthSq() > 0.f) cb.AddTorque(totalT);
                        needActivate = !cb.IsActive();
                    }
                }
            }
            if (needActivate) bi.ActivateBody(cid);
        }
    }
    if (im.prof.enabled) {
        const auto mT2 = std::chrono::steady_clock::now();
        im.prof.magicP3Ms += std::chrono::duration<double, std::milli>(mT2 - mT1).count();
    }
}

PhysicsWorld::PhysicsWorld() {
    if (gRuntimeUsers.fetch_add(1) == 0) gRuntime = new JoltRuntime();
    m = std::make_unique<Impl>();
    m->parallelBarrier = m->jobs.CreateBarrier();
    static constexpr JPH::uint kMaxBodies = 65536;
    static constexpr JPH::uint kMaxBodyPairs = 262144;
    static constexpr JPH::uint kMaxContactConstraints = 262144;
    m->system.Init(kMaxBodies, /*mutexes*/ 0, kMaxBodyPairs, kMaxContactConstraints, m->broadPhase, m->objVsBroad,
                   m->objPair);
    m->system.SetGravity(Vec3(0, -12.0f, 0));
    m->system.SetCombineFriction(combineFriction);
    m->system.SetCombineRestitution(combineRestitution);
    // Bots are ~0.5 units tall, so Jolt's default 2 cm slop/contact margin is visible as sinking.
    PhysicsSettings ps = m->system.GetPhysicsSettings();
    ps.mPenetrationSlop = 0.002f;
    ps.mSpeculativeContactDistance = 0.004f;
    ps.mNumVelocitySteps = 15;
    ps.mNumPositionSteps = 3;
    ps.mMaxPenetrationDistance = 0.2f;
    m->system.SetPhysicsSettings(ps);
    m->bodyMeta.resize(kMaxBodies);
    m->prevPos.assign(kMaxBodies, RVec3::sZero());
    m->prevRot.assign(kMaxBodies, Quat::sIdentity());
    m->prevPoseValid.assign(kMaxBodies, 0);
    // Guard against address reuse across PhysicsWorld instances in the same process.
    static std::atomic<std::uint64_t> gNextImpactEpoch{1};
    m->impactOwnerEpoch.store(gNextImpactEpoch.fetch_add(1, std::memory_order_relaxed), std::memory_order_relaxed);
    m->contactListener.owner = m.get();
    m->system.SetContactListener(&m->contactListener);
}

PhysicsWorld::~PhysicsWorld() {
    if (m) m->system.SetContactListener(nullptr);
    if (m && m->parallelBarrier) {
        m->jobs.DestroyBarrier(m->parallelBarrier);
        m->parallelBarrier = nullptr;
    }
    m.reset();
    if (gRuntimeUsers.fetch_sub(1) == 1) {
        delete gRuntime;
        gRuntime = nullptr;
    }
}

int PhysicsWorld::workerCount() const { return std::max(1, m->jobs.GetMaxConcurrency()); }

void PhysicsWorld::parallelFor(int count, int minChunk, const std::function<void(int, int)>& fn) const {
    m->parallelFor(count, minChunk, fn);
}

int PhysicsWorld::advance(float dt, int maxSteps) {
    const int cap = std::max(1, maxSteps);
    m->accumulator += std::max(0.f, dt);
    const int estSteps = std::min(cap, static_cast<int>(std::floor(m->accumulator / kStep)));
    int n = 0;
    while (m->accumulator >= kStep && n < cap) {
        auto tNow = []() { return std::chrono::steady_clock::now(); };
        auto tMs = [](auto a, auto b) { return std::chrono::duration<double, std::milli>(b - a).count(); };
        const bool doProf = m->prof.enabled;
        auto p0 = doProf ? tNow() : std::chrono::steady_clock::time_point{};
        if (n == estSteps - 1) {
            m->activeBodiesScratch.clear();
            m->system.GetActiveBodies(EBodyType::RigidBody, m->activeBodiesScratch);
            const BodyLockInterfaceNoLock& bli = m->system.GetBodyLockInterfaceNoLock();
            for (const BodyID& bid : m->activeBodiesScratch) {
                const uint32_t idx = bid.GetIndex();
                if (idx >= m->prevPoseValid.size()) continue;
                if (const Body* b = bli.TryGetBody(bid)) {
                    m->prevPos[idx] = b->GetCenterOfMassPosition();
                    m->prevRot[idx] = b->GetRotation();
                    m->prevPoseValid[idx] = 1;
                }
            }
        }
        if (doProf) {
            auto p1 = tNow(); m->prof.prevPoseMs += tMs(p0, p1); p0 = p1;
            m->stepDebrisGrace(); p1 = tNow(); m->prof.debrisMs += tMs(p0, p1); p0 = p1;
            m->stepPowerPools(); p1 = tNow(); m->prof.powerMs += tMs(p0, p1); p0 = p1;
            m->applyMagicDrive(); p1 = tNow(); m->prof.magicMs += tMs(p0, p1); p0 = p1;
            m->stepHovercrafts(); p1 = tNow(); m->prof.hoverMs += tMs(p0, p1); p0 = p1;
            m->stepMagnets(); p1 = tNow(); m->prof.magnetMs += tMs(p0, p1); p0 = p1;
            m->stepBurstMotors(); p1 = tNow(); m->prof.burstMs += tMs(p0, p1); p0 = p1;
            m->stepBurstPistons(); p1 = tNow(); m->prof.pistonMs += tMs(p0, p1); p0 = p1;
            m->stepAngularDashpots(); p1 = tNow(); m->prof.dashpotMs += tMs(p0, p1); p0 = p1;
            m->stepArenaJoints(); p1 = tNow(); m->prof.arenaJointMs += tMs(p0, p1); p0 = p1;
            m->stepFlatDrag(); p1 = tNow(); m->prof.flatDragMs += tMs(p0, p1); p0 = p1;
            m->system.Update(kStep, 1, &m->temp, &m->jobs); p1 = tNow(); m->prof.joltMs += tMs(p0, p1); p0 = p1;
            m->accumulator -= kStep;
            ++m->steps;
            m->flushStepImpacts(); p1 = tNow(); m->prof.flushMs += tMs(p0, p1);
            ++m->prof.winSteps;
            if (m->prof.winSteps >= 120u) {
                const double inv = 1.0 / static_cast<double>(m->prof.winSteps);
                const double tot = m->prof.prevPoseMs + m->prof.debrisMs + m->prof.powerMs + m->prof.magicMs +
                                   m->prof.hoverMs + m->prof.magnetMs + m->prof.burstMs + m->prof.pistonMs +
                                   m->prof.dashpotMs + m->prof.arenaJointMs + m->prof.flatDragMs +
                                   m->prof.joltMs + m->prof.flushMs;
                const auto cA = m->prof.cAdded.exchange(0, std::memory_order_relaxed);
                const auto cP = m->prof.cPersisted.exchange(0, std::memory_order_relaxed);
                const auto cS = m->prof.cPassSpd.exchange(0, std::memory_order_relaxed);
                const auto cG = m->prof.cPassGate.exchange(0, std::memory_order_relaxed);
                std::fprintf(stderr,
                    "[PHYS_PROF] steps=%llu..%llu tot=%.2fms/step | jolt=%.2f magic=%.2f(p1=%.2f,p3=%.2f) flush=%.2f power=%.2f drag=%.2f burst=%.2f piston=%.2f pose=%.2f | added=%.0f pers=%.0f spd=%.0f gate=%.0f emitted=%.1f bite=%.1f\n",
                    static_cast<unsigned long long>(m->steps - m->prof.winSteps + 1),
                    static_cast<unsigned long long>(m->steps),
                    tot * inv, m->prof.joltMs * inv, m->prof.magicMs * inv, m->prof.magicP1Ms * inv, m->prof.magicP3Ms * inv, m->prof.flushMs * inv,
                    m->prof.powerMs * inv, m->prof.flatDragMs * inv, m->prof.burstMs * inv, m->prof.pistonMs * inv,
                    m->prof.prevPoseMs * inv,
                    cA * inv, cP * inv, cS * inv, cG * inv,
                    m->prof.cEmitted * inv, m->prof.cBiteCasts * inv);
                m->prof.winSteps = 0;
                m->prof.prevPoseMs = m->prof.debrisMs = m->prof.powerMs = m->prof.magicMs = 0.0;
                m->prof.magicP1Ms = m->prof.magicP3Ms = 0.0;
                m->prof.hoverMs = m->prof.magnetMs = m->prof.burstMs = m->prof.pistonMs = 0.0;
                m->prof.dashpotMs = m->prof.arenaJointMs = m->prof.flatDragMs = 0.0;
                m->prof.joltMs = m->prof.flushMs = 0.0;
                m->prof.cEmitted = m->prof.cBiteCasts = m->prof.cCompPairs = 0;
            }
        } else {
            m->stepDebrisGrace();
            m->stepPowerPools();
            m->applyMagicDrive();
            m->stepHovercrafts();
            m->stepMagnets();
            m->stepBurstMotors();
            m->stepBurstPistons();
            m->stepAngularDashpots();
            m->stepArenaJoints();
            m->stepFlatDrag();
            m->system.Update(kStep, 1, &m->temp, &m->jobs);
            m->accumulator -= kStep;
            ++m->steps;
            m->flushStepImpacts();
        }
        ++n;
    }
    if (n == cap) m->accumulator = 0.f;  // fell behind: drop the backlog
    return n;
}

bool PhysicsWorld::willStep(float dt) const {
    return (m->accumulator + std::max(0.f, dt)) >= kStep;
}

float PhysicsWorld::interpAlpha() const {
    return std::clamp(m->accumulator / kStep, 0.f, 1.f);
}

void PhysicsWorld::interpolatedPose(BodyId id, float alpha, V3& outOrigin, Quat4& outOrient) const {
    if (id == kInvalidBody) {
        outOrigin = {};
        outOrient = {0.f, 0.f, 0.f, 1.f};
        return;
    }
    const BodyID bid(id);
    const Body* b = m->system.GetBodyLockInterfaceNoLock().TryGetBody(bid);
    if (!b) {
        outOrigin = {};
        outOrient = {0.f, 0.f, 0.f, 1.f};
        return;
    }
    RVec3 curPos = b->GetPosition();
    Quat curRot = b->GetRotation();
    const uint32_t idx = bid.GetIndex();
    if (alpha < 0.999f && idx < m->prevPoseValid.size() && m->prevPoseValid[idx]) {
        // Interpolate in center-of-mass space so offset compound bodies (e.g. spinners whose
        // shape origin sits at the chassis origin) rotate smoothly around their pivot instead
        // of cutting across a straight chord between physics steps.
        const RVec3 curCom = b->GetCenterOfMassPosition();
        const RVec3 diff = curCom - m->prevPos[idx];
        if (diff.LengthSq() < 4.0) {
            const float a = std::clamp(alpha, 0.f, 1.f);
            const RVec3 comInterp = m->prevPos[idx] + diff * static_cast<double>(a);
            Quat q0 = m->prevRot[idx];
            if (q0.Dot(curRot) < 0.f) q0 = -q0;
            curRot = (q0 * (1.f - a) + curRot * a).Normalized();
            const Vec3 localCom = b->GetShape() ? b->GetShape()->GetCenterOfMass() : Vec3::sZero();
            curPos = comInterp - RVec3(curRot * localCom);
        }
    }
    outOrigin = {static_cast<float>(curPos.GetX()), static_cast<float>(curPos.GetY()), static_cast<float>(curPos.GetZ())};
    outOrient = {curRot.GetX(), curRot.GetY(), curRot.GetZ(), curRot.GetW()};
}

std::uint64_t PhysicsWorld::stepCount() const { return m->steps; }

void PhysicsWorld::setGravity(V3 g) { m->system.SetGravity(toJ(g)); }

void PhysicsWorld::optimizeBroadPhase() { m->system.OptimizeBroadPhase(); }

namespace {
void logBodyAllocFailure(const char* fn, int currentBodies) {
    static std::atomic<int> failCount{0};
    const int n = failCount.fetch_add(1, std::memory_order_relaxed) + 1;
    if (n == 1 || (n % 256) == 0) {
        std::fprintf(stderr, "[PHYS] %s: CreateBody failed (bodies=%d, failures=%d)\n", fn, currentBodies, n);
    }
}
}  // namespace

BodyId PhysicsWorld::addStaticBox(V3 he, V3 pos) {
    BodyInterface& bi = m->system.GetBodyInterface();
    BodyCreationSettings s(new BoxShape(toJ(he)), RVec3(pos.x, pos.y, pos.z), Quat::sIdentity(), EMotionType::Static,
                           Layers::kStatic);
    s.mRestitution = 0.2f;
    Body* b = bi.CreateBody(s);
    if (!b) {
        logBodyAllocFailure("addStaticBox", m->bodies);
        return kInvalidBody;
    }
    bi.AddBody(b->GetID(), EActivation::DontActivate);
    if (b->GetID().GetIndex() < m->bodyMeta.size()) m->bodyMeta[b->GetID().GetIndex()] = {-1, true, 0.f, 1.f, {}};
    ++m->bodies;
    return b->GetID().GetIndexAndSequenceNumber();
}

BodyId PhysicsWorld::addStaticMesh(const std::vector<float>& xyz, const std::vector<std::uint32_t>& indices) {
    VertexList verts;
    verts.reserve(xyz.size() / 3);
    for (size_t i = 0; i + 2 < xyz.size(); i += 3) verts.push_back(Float3(xyz[i], xyz[i + 1], xyz[i + 2]));
    IndexedTriangleList tris;
    tris.reserve(indices.size() / 3);
    // Preserve caller-oriented winding for all non-degenerate triangles (+Y floors, -Y ceilings, and inward walls).
    // Open thin 0-thickness barriers are explicitly double-sided by the loader in main.cpp, so closed arena shells
    // never emit outward-facing wall twins that can pull thin protruding forks/wedges into wall-floor seams.
    for (size_t i = 0; i + 2 < indices.size(); i += 3) {
        const uint32 i0 = indices[i], i1 = indices[i + 1], i2 = indices[i + 2];
        const Vec3 a(verts[i0]), b(verts[i1]), c(verts[i2]);
        const Vec3 n = (b - a).Cross(c - a);
        if (n.LengthSq() > 1e-12f) tris.push_back(IndexedTriangle(i0, i1, i2));
    }
    if (tris.empty()) return kInvalidBody;
    MeshShapeSettings ms(std::move(verts), std::move(tris));
    ShapeSettings::ShapeResult sr = ms.Create();
    if (sr.HasError()) return kInvalidBody;
    BodyInterface& bi = m->system.GetBodyInterface();
    BodyCreationSettings s(sr.Get(), RVec3::sZero(), Quat::sIdentity(), EMotionType::Static, Layers::kStatic);
    s.mFriction = 0.5f;
    s.mRestitution = 0.2f;
    Body* b = bi.CreateBody(s);
    if (!b) {
        logBodyAllocFailure("addStaticMesh", m->bodies);
        return kInvalidBody;
    }
    bi.AddBody(b->GetID(), EActivation::DontActivate);
    if (b->GetID().GetIndex() < m->bodyMeta.size()) m->bodyMeta[b->GetID().GetIndex()] = {-1, true, 0.f, 1.f, {}};
    ++m->bodies;
    return b->GetID().GetIndexAndSequenceNumber();
}

BodyId PhysicsWorld::addDynamicBox(V3 he, V3 pos, float massKg, float yaw) {
    BodyInterface& bi = m->system.GetBodyInterface();
    BodyCreationSettings s(new BoxShape(toJ(he)), RVec3(pos.x, pos.y, pos.z), Quat::sRotation(Vec3::sAxisY(), yaw),
                           EMotionType::Dynamic, Layers::kMoving);
    s.mOverrideMassProperties = EOverrideMassProperties::CalculateInertia;
    s.mMassPropertiesOverride.mMass = massKg;
    Body* b = bi.CreateBody(s);
    if (!b) {
        logBodyAllocFailure("addDynamicBox", m->bodies);
        return kInvalidBody;
    }
    bi.AddBody(b->GetID(), EActivation::Activate);
    if (b->GetID().GetIndex() < m->bodyMeta.size()) m->bodyMeta[b->GetID().GetIndex()] = {-1, false, massKg, 1.f, {}};
    if (b->GetID().GetIndex() < m->prevPoseValid.size()) m->prevPoseValid[b->GetID().GetIndex()] = 0;
    ++m->bodies;
    return b->GetID().GetIndexAndSequenceNumber();
}

namespace {
bool buildCompoundShape(const std::vector<PhysicsWorld::HullPart>& parts, float defaultDensity,
                        RefConst<Shape>& outShape, std::vector<int>& outSubShapeComp,
                        std::vector<float>& outSubShapeFreq, std::vector<std::uint8_t>& outSubShapeIsWeapon,
                        std::vector<float>& outSubShapeDmgScale, std::vector<float>& outSubShapePiercing,
                        std::vector<float>& outSubShapeConcussion, std::vector<std::uint8_t>& outSubShapeIsInternal,
                        std::vector<Vec3>& outHullPts, float& outFriction,
                        const std::vector<CachedSubShape>* reuseCache = nullptr,
                        std::vector<CachedSubShape>* outCache = nullptr,
                        float* outRestitution = nullptr) {
    StaticCompoundShapeSettings compound;
    int added = 0;
    outFriction = 0.f;
    if (outRestitution) *outRestitution = -1.f;
    outSubShapeComp.clear();
    outSubShapeFreq.clear();
    outSubShapeIsWeapon.clear();
    outSubShapeDmgScale.clear();
    outSubShapePiercing.clear();
    outSubShapeConcussion.clear();
    outSubShapeIsInternal.clear();
    outHullPts.clear();
    if (outCache) outCache->clear();
    for (const PhysicsWorld::HullPart& part : parts) {
        std::vector<Vec3> pts;
        pts.reserve(part.xyz.size() / 3);
        Vec3 lo(1e9f, 1e9f, 1e9f), hi(-1e9f, -1e9f, -1e9f);
        for (size_t i = 0; i + 2 < part.xyz.size(); i += 3) {
            Vec3 p(part.xyz[i], part.xyz[i + 1], part.xyz[i + 2]);
            pts.push_back(p);
            lo = Vec3::sMin(lo, p);
            hi = Vec3::sMax(hi, p);
        }
        if (pts.size() < 4) continue;

        const float partFriction = std::clamp(part.friction > 0.f ? part.friction : 0.5f, 0.01f, kMaxHullFriction);
        const float partRestitution = (part.restitution >= 0.f) ? std::clamp(part.restitution, 0.f, 0.9f) : -1.f;
        const std::uint64_t geomHash = (reuseCache || outCache) ? hashHullGeom(part.xyz) : 0ULL;
        RefConst<Shape> builtShape;
        if (reuseCache) {
            for (const CachedSubShape& c : *reuseCache) {
                const bool massMatch = (part.mass <= 0.f && c.mass <= 0.f) ||
                                       (part.mass > 0.f && c.mass > 0.f && std::fabs(part.mass - c.mass) <= 1e-4f);
                if (c.compIndex == part.compIndex && c.vertFloatCount == part.xyz.size() &&
                    c.geomHash == geomHash && massMatch && std::fabs(partFriction - c.friction) <= 1e-4f &&
                    std::fabs(partRestitution - c.restitution) <= 1e-4f && c.shape) {
                    builtShape = c.shape;
                    break;
                }
            }
        }
        if (!builtShape) {
            // Single QuickHull build at density=1.0, then SetDensity() once volume is known (eliminates double Create()).
            // Flat/zero-thickness hulls (e.g. DSL-IRL 2.6's 1.4 cm x 0.0000 m invisible chassis squares) produce
            // ConvexHullShape::mInnerRadius == 0, which violates Jolt's LinearCast invariant and triggers bogus CCD.
            const Vec3 sz = hi - lo;
            const bool tooFlat = (sz.GetX() < 0.002f || sz.GetY() < 0.002f || sz.GetZ() < 0.002f);
            if (!tooFlat) {
                ConvexHullShapeSettings hull(pts.data(), static_cast<int>(pts.size()), 0.005f);
                hull.mDensity = 1.f;
                hull.mMaterial = new FrictionMaterial(partFriction, partRestitution);
                ShapeSettings::ShapeResult r = hull.Create();
                if (!r.HasError()) {
                    Ref<Shape> sh = r.Get();
                    if (sh->GetInnerRadius() >= 0.001f) {
                        const float volume = std::max(sh->GetVolume(), 1e-5f);
                        const float mass = std::clamp(part.mass > 0.f ? part.mass : volume * defaultDensity, 0.25f, 2000.f);
                        const float density = std::clamp(mass / volume, 1.f, 250000.f);
                        static_cast<ConvexShape*>(sh.GetPtr())->SetDensity(density);
                        builtShape = sh;
                    }
                }
            }
            if (!builtShape) {
                Vec3 he = Vec3::sMax((hi - lo) * 0.5f, Vec3::sReplicate(0.01f));
                BoxShapeSettings box(he, 0.005f);
                box.mDensity = 1.f;
                box.mMaterial = new FrictionMaterial(partFriction, partRestitution);
                Ref<Shape> b = box.Create().Get();
                const float volume = std::max(b->GetVolume(), 1e-5f);
                const float mass = std::clamp(part.mass > 0.f ? part.mass : volume * defaultDensity, 0.25f, 2000.f);
                const float density = std::clamp(mass / volume, 1.f, 250000.f);
                static_cast<ConvexShape*>(b.GetPtr())->SetDensity(density);
                builtShape = new RotatedTranslatedShape((lo + hi) * 0.5f, Quat::sIdentity(), b);
            }
        }
        for (const Vec3& p : pts) outHullPts.push_back(p);
        compound.AddShape(Vec3::sZero(), Quat::sIdentity(), builtShape);
        if (outCache) {
            outCache->push_back(CachedSubShape{geomHash, part.xyz.size(), part.compIndex, part.mass, partFriction, partRestitution, builtShape});
        }
        outSubShapeComp.push_back(part.compIndex);
        outSubShapeFreq.push_back(std::max(1.f, part.hitFrequency));
        outSubShapeIsWeapon.push_back(static_cast<std::uint8_t>(part.isWeapon ? 1 : 0));
        outSubShapeDmgScale.push_back(part.combatDamageScale);
        outSubShapePiercing.push_back(part.combatPiercing);
        outSubShapeConcussion.push_back(part.combatConcussion);
        outSubShapeIsInternal.push_back(static_cast<std::uint8_t>(part.isInternal ? 1 : 0));
        outFriction = std::clamp(std::max(outFriction, partFriction), 0.01f, kMaxHullFriction);
        if (outRestitution && partRestitution >= 0.f) {
            *outRestitution = std::max(*outRestitution, partRestitution);
        }
        ++added;
    }
    if (added == 0) return false;
    ShapeSettings::ShapeResult sr = compound.Create();
    if (sr.HasError()) return false;
    outShape = sr.Get();
    return true;
}

void sanitizeDynamicBodySettings(BodyCreationSettings& s, const Shape* shape) {
    s.mMaxLinearVelocity = kMaxBotLinVel;
    s.mMaxAngularVelocity = kMaxBotAngVel;
    s.mFriction = std::clamp(s.mFriction, 0.01f, kMaxHullFriction);
    if (shape && s.mOverrideMassProperties == EOverrideMassProperties::CalculateMassAndInertia) {
        MassProperties mp = shape->GetMassProperties();
        const bool badMass = mp.mMass < 0.5f || !std::isfinite(mp.mMass);
        const bool badInertia = !std::isfinite(mp.mInertia(0, 0)) || !std::isfinite(mp.mInertia(1, 1)) ||
                                !std::isfinite(mp.mInertia(2, 2)) || mp.mInertia(0, 0) < 1e-3f ||
                                mp.mInertia(1, 1) < 1e-3f || mp.mInertia(2, 2) < 1e-3f;
        if (badMass || badInertia) {
            mp.mMass = std::isfinite(mp.mMass) ? std::max(mp.mMass, 0.5f) : 0.5f;
            const float minI = std::max(0.01f, mp.mMass * 0.002f);
            for (int k = 0; k < 3; ++k) {
                if (!std::isfinite(mp.mInertia(k, k)) || mp.mInertia(k, k) < minI) {
                    mp.mInertia(k, k) = minI;
                }
            }
            s.mOverrideMassProperties = EOverrideMassProperties::MassAndInertiaProvided;
            s.mMassPropertiesOverride = mp;
        }
    }
}
}  // namespace

BodyId PhysicsWorld::addDynamicCompound(const std::vector<HullPart>& parts, V3 origin, float defaultDensity, int group,
                                        int subGroup, float ra2MassOverride) {
    RefConst<Shape> shape;
    std::vector<int> subShapeComp;
    std::vector<float> subShapeFreq;
    std::vector<std::uint8_t> subShapeIsWeapon;
    std::vector<float> subShapeDmgScale, subShapePiercing, subShapeConcussion;
    std::vector<std::uint8_t> subShapeIsInternal;
    std::vector<Vec3> hullPts;
    std::vector<CachedSubShape> cachedSubShapes;
    float friction = 0.f;
    float restitution = -1.f;
    if (!buildCompoundShape(parts, defaultDensity, shape, subShapeComp, subShapeFreq, subShapeIsWeapon,
                            subShapeDmgScale, subShapePiercing, subShapeConcussion, subShapeIsInternal, hullPts, friction,
                            nullptr, &cachedSubShapes, &restitution)) return kInvalidBody;

    BodyInterface& bi = m->system.GetBodyInterface();
    BodyCreationSettings s(shape, RVec3(origin.x, origin.y, origin.z), Quat::sIdentity(), EMotionType::Dynamic,
                           Layers::kMoving);
    s.mFriction = friction > 0.f ? friction : 0.5f;
    s.mRestitution = restitution >= 0.f ? restitution : 0.2f;
    s.mLinearDamping = 0.f;
    s.mAngularDamping = 0.f;
    s.mAllowSleeping = false;
    // Preserve per-SubShapeID contacts only when this body actually contains multiple distinct components.
    bool hasMultiComp = false;
    if (subShapeComp.size() > 1) {
        const int c0 = subShapeComp[0];
        for (size_t i = 1; i < subShapeComp.size(); ++i) {
            if (subShapeComp[i] != c0) { hasMultiComp = true; break; }
        }
    }
    s.mUseManifoldReduction = !hasMultiComp;
    // Start in Discrete for normal-speed spawns; stepFlatDrag() promotes bodies to LinearCast
    // (outside all body locks) whenever |v| >= 6.0 m/s (2.5 cm/step) and demotes below 4.5 m/s.
    // This eliminates catastrophic false CCD sweeps caused by thin IRLEXT plates lowering
    // StaticCompoundShape::mInnerRadius to ~0-2 mm while preserving full CCD for fast impacts.
    s.mMotionQuality = EMotionQuality::Discrete;
    sanitizeDynamicBodySettings(s, shape.GetPtr());
    if (group >= 0) {
        constexpr int kMaxSub = 32;
        auto& filter = m->groupFilters[group];
        if (!filter) {
            filter = new GroupFilterTable(kMaxSub);
            for (int i = 0; i < kMaxSub; ++i)
                for (int j = i + 1; j < kMaxSub; ++j) filter->DisableCollision(i, j);
        }
        // Reserve subGroup 31 (kMaxSub - 1) exclusively for detaching debris during its parent-ignore grace period.
        s.mCollisionGroup = CollisionGroup(filter, static_cast<CollisionGroup::GroupID>(group),
                                           static_cast<CollisionGroup::SubGroupID>(std::min(subGroup, kMaxSub - 2)));
    }
    Body* b = bi.CreateBody(s);
    if (!b) {
        logBodyAllocFailure("addDynamicCompound", m->bodies);
        return kInvalidBody;
    }
    bi.AddBody(b->GetID(), EActivation::Activate);
    m->flatDragBodies.push_back(b->GetID());
    if (b->GetID().GetIndex() < m->prevPoseValid.size()) m->prevPoseValid[b->GetID().GetIndex()] = 0;
    if (b->GetID().GetIndex() < m->bodyMeta.size()) {
        const float jInvM = b->GetMotionProperties()->GetInverseMass();
        const float jMass = jInvM > 0.f ? (1.f / jInvM) : 0.f;
        const float ra2M = ra2MassOverride > 0.f ? ra2MassOverride : jMass;
        const float invScale = (ra2M > 0.f && jMass > 0.f) ? (jMass / ra2M) : 1.f;
        m->bodyMeta[b->GetID().GetIndex()] = {group, false, ra2M, invScale, std::move(subShapeComp), {}, false,
                                              std::move(subShapeFreq), std::move(subShapeIsWeapon),
                                              std::move(subShapeDmgScale), std::move(subShapePiercing), std::move(subShapeConcussion),
                                              std::move(subShapeIsInternal), std::move(cachedSubShapes)};
    }
    m->botMassDirty = true;
    ++m->bodies;
    m->hullPoints[b->GetID().GetIndexAndSequenceNumber()] = std::move(hullPts);
    return b->GetID().GetIndexAndSequenceNumber();
}

bool PhysicsWorld::rebuildDynamicCompound(BodyId id, const std::vector<HullPart>& parts, float defaultDensity,
                                          float ra2MassOverride) {
    if (id == kInvalidBody) return false;
    BodyInterface& bi = m->system.GetBodyInterface();
    if (!bi.IsAdded(BodyID(id))) return false;

    const uint32_t bodyIdx = BodyID(id).GetIndex();
    const std::vector<CachedSubShape>* reuseCache =
        (bodyIdx < m->bodyMeta.size()) ? &m->bodyMeta[bodyIdx].cachedSubShapes : nullptr;
    RefConst<Shape> newShape;
    std::vector<int> subShapeComp;
    std::vector<float> subShapeFreq;
    std::vector<std::uint8_t> subShapeIsWeapon;
    std::vector<float> subShapeDmgScale, subShapePiercing, subShapeConcussion;
    std::vector<std::uint8_t> subShapeIsInternal;
    std::vector<Vec3> hullPts;
    std::vector<CachedSubShape> newCachedSubShapes;
    float friction = 0.f;
    if (!buildCompoundShape(parts, defaultDensity, newShape, subShapeComp, subShapeFreq, subShapeIsWeapon,
                            subShapeDmgScale, subShapePiercing, subShapeConcussion, subShapeIsInternal, hullPts, friction,
                            reuseCache, &newCachedSubShapes)) return false;

    Vec3 oldCom = Vec3::sZero();
    {
        BodyLockRead lock(m->system.GetBodyLockInterface(), BodyID(id));
        if (!lock.Succeeded()) return false;
        oldCom = lock.GetBody().GetShape()->GetCenterOfMass();
    }
    const Vec3 deltaCom = newShape->GetCenterOfMass() - oldCom;
    bi.SetShape(BodyID(id), newShape, true, EActivation::Activate);
    if (BodyID(id).GetIndex() < m->prevPoseValid.size()) m->prevPoseValid[BodyID(id).GetIndex()] = 0;

    const BodyID bid(id);
    for (Ref<Constraint>& c : m->constraints) {
        if (!c) continue;
        c->NotifyShapeChanged(bid, deltaCom);
        c->ResetWarmStart();
    }
    for (Impl::Zone& z : m->zones) {
        if (!z.disabled && z.hostBody == id) z.localOffset -= deltaCom;
    }
    for (Impl::BurstActuator& bp : m->pistons) {
        if (!bp.disabled && bp.isInvertedThruster && bp.bodyA == id) bp.localThrustPoint -= deltaCom;
    }

    const uint32_t idx = bid.GetIndex();
    if (idx < m->bodyMeta.size()) {
        BodyLockRead lock(m->system.GetBodyLockInterface(), bid);
        if (lock.Succeeded() && lock.GetBody().GetMotionProperties()) {
            const float jInvM = lock.GetBody().GetMotionProperties()->GetInverseMass();
            const float jMass = jInvM > 0.f ? (1.f / jInvM) : 0.f;
            const float ra2M = ra2MassOverride > 0.f ? ra2MassOverride : jMass;
            const float invScale = (ra2M > 0.f && jMass > 0.f) ? (jMass / ra2M) : 1.f;
            m->bodyMeta[idx].ra2Mass = ra2M;
            m->bodyMeta[idx].inertiaInvScale = invScale;
            m->bodyMeta[idx].subShapeComp = std::move(subShapeComp);
            m->bodyMeta[idx].subShapeFreq = std::move(subShapeFreq);
            m->bodyMeta[idx].subShapeIsWeapon = std::move(subShapeIsWeapon);
            m->bodyMeta[idx].subShapeDmgScale = std::move(subShapeDmgScale);
            m->bodyMeta[idx].subShapePiercing = std::move(subShapePiercing);
            m->bodyMeta[idx].subShapeConcussion = std::move(subShapeConcussion);
            m->bodyMeta[idx].subShapeIsInternal = std::move(subShapeIsInternal);
            m->bodyMeta[idx].cachedSubShapes = std::move(newCachedSubShapes);
        }
    }
    m->botMassDirty = true;
    m->hullPoints[id] = std::move(hullPts);
    return true;
}

void PhysicsWorld::removeBody(BodyId id) {
    if (id == kInvalidBody) return;
    const BodyID bid(id);
    for (size_t ci = 0; ci < m->constraints.size(); ++ci) {
        if (!m->constraints[ci]) continue;
        const auto* tb = static_cast<const TwoBodyConstraint*>(m->constraints[ci].GetPtr());
        if (tb->GetBody1()->GetID() == bid || tb->GetBody2()->GetID() == bid) {
            disableConstraint(static_cast<ConstraintId>(ci));
        }
    }
    for (auto& w : m->wheels) {
        if (w.chassis == id || w.wheel == id) w.disabled = true;
    }
    for (auto& bm : m->bursts) {
        if (bm.bodyA == id || bm.bodyB == id) bm.disabled = true;
    }
    for (auto& bp : m->pistons) {
        if (bp.bodyA == id || bp.bodyB == id) bp.disabled = true;
    }
    for (auto& hc : m->hovercrafts) {
        if (hc.hostBody == id) hc.disabled = true;
    }
    for (auto& mg : m->magnets) {
        if (mg.hostBody == id) mg.disabled = true;
    }
    for (auto& z : m->zones) {
        if (z.hostBody == id) {
            z.disabled = true;
            z.active.clear();
            z.scratchCurrent.clear();
        }
    }
    if (auto it = std::find(m->flatDragBodies.begin(), m->flatDragBodies.end(), bid); it != m->flatDragBodies.end()) {
        *it = m->flatDragBodies.back();
        m->flatDragBodies.pop_back();
    }
    m->botMassDirty = true;
    m->debrisGrace.erase(
        std::remove_if(m->debrisGrace.begin(), m->debrisGrace.end(),
                       [id](const Impl::DebrisGrace& g) { return g.body == id; }),
        m->debrisGrace.end());
    m->angularDashpots.erase(
        std::remove_if(m->angularDashpots.begin(), m->angularDashpots.end(),
                       [id](const Impl::AngularDashpot& dp) { return dp.body == id; }),
        m->angularDashpots.end());
    m->arenaHinges.erase(
        std::remove_if(m->arenaHinges.begin(), m->arenaHinges.end(),
                       [id](const Impl::ArenaHinge& h) { return h.bodyA == id || h.bodyB == id; }),
        m->arenaHinges.end());
    m->arenaPrismatics.erase(
        std::remove_if(m->arenaPrismatics.begin(), m->arenaPrismatics.end(),
                       [id](const Impl::ArenaPrismatic& p) { return p.bodyA == id || p.bodyB == id; }),
        m->arenaPrismatics.end());
    m->arenaSubIds.erase(id);

    BodyInterface& bi = m->system.GetBodyInterface();
    if (bi.IsAdded(bid)) {
        bi.RemoveBody(bid);
        bi.DestroyBody(bid);
        if (m->bodies > 0) --m->bodies;
    }
    if (bid.GetIndex() < m->bodyMeta.size()) {
        m->bodyMeta[bid.GetIndex()].cachedSubShapes.clear();
        m->bodyMeta[bid.GetIndex()] = {-1, true, 0.f, 1.f, {}};
    }
    if (bid.GetIndex() < m->prevPoseValid.size()) m->prevPoseValid[bid.GetIndex()] = 0;
    m->hullPoints.erase(id);
}

BodyId PhysicsWorld::addDebrisCompound(const std::vector<HullPart>& parts, V3 origin, float defaultDensity,
                                       V3 linearVel, V3 angularVel, int ignoreGroup, float ignoreSecs,
                                       float ra2MassOverride) {
    RefConst<Shape> shape;
    std::vector<int> subShapeComp;
    std::vector<float> subShapeFreq;
    std::vector<std::uint8_t> subShapeIsWeapon;
    std::vector<float> subShapeDmgScale, subShapePiercing, subShapeConcussion;
    std::vector<std::uint8_t> subShapeIsInternal;
    std::vector<Vec3> hullPts;
    float friction = 0.f;
    if (!buildCompoundShape(parts, defaultDensity, shape, subShapeComp, subShapeFreq, subShapeIsWeapon,
                            subShapeDmgScale, subShapePiercing, subShapeConcussion, subShapeIsInternal, hullPts, friction)) return kInvalidBody;

    BodyInterface& bi = m->system.GetBodyInterface();
    BodyCreationSettings s(shape, RVec3(origin.x, origin.y, origin.z), Quat::sIdentity(), EMotionType::Dynamic,
                           Layers::kMoving);
    s.mFriction = friction > 0.f ? friction : 0.6f;
    s.mRestitution = 0.1f;
    s.mAllowSleeping = true;
    s.mLinearDamping = 0.08f;
    s.mAngularDamping = 0.08f;
    s.mMotionQuality = EMotionQuality::Discrete;
    sanitizeDynamicBodySettings(s, shape.GetPtr());
    if (ignoreGroup >= 0 && ignoreSecs > 0.f) {
        constexpr int kMaxSub = 32;
        auto& filter = m->groupFilters[ignoreGroup];
        if (!filter) {
            filter = new GroupFilterTable(kMaxSub);
            for (int i = 0; i < kMaxSub; ++i)
                for (int j = i + 1; j < kMaxSub; ++j) filter->DisableCollision(i, j);
        }
        s.mCollisionGroup = CollisionGroup(filter, static_cast<CollisionGroup::GroupID>(ignoreGroup),
                                           static_cast<CollisionGroup::SubGroupID>(kMaxSub - 1));
    }
    Body* b = bi.CreateBody(s);
    if (!b) {
        logBodyAllocFailure("addDebrisCompound", m->bodies);
        return kInvalidBody;
    }
    const BodyId id = b->GetID().GetIndexAndSequenceNumber();
    bi.AddBody(b->GetID(), EActivation::Activate);
    if (b->GetID().GetIndex() < m->prevPoseValid.size()) m->prevPoseValid[b->GetID().GetIndex()] = 0;
    bi.SetLinearVelocity(b->GetID(), toJ(linearVel));
    bi.SetAngularVelocity(b->GetID(), toJ(angularVel));
    if (b->GetID().GetIndex() < m->bodyMeta.size()) {
        const float jInvM = b->GetMotionProperties()->GetInverseMass();
        const float jMass = jInvM > 0.f ? (1.f / jInvM) : 0.f;
        const float ra2M = ra2MassOverride > 0.f ? ra2MassOverride : jMass;
        const float invScale = (ra2M > 0.f && jMass > 0.f) ? (jMass / ra2M) : 1.f;
        // botSlot = -1 -> Arenium debris (damageable=false against *->Arenium, 0.5 scale vs enemy metal/chassis).
        m->bodyMeta[b->GetID().GetIndex()] = {-1, false, ra2M, invScale, std::move(subShapeComp), {}, false,
                                              std::move(subShapeFreq), std::move(subShapeIsWeapon),
                                              std::move(subShapeDmgScale), std::move(subShapePiercing), std::move(subShapeConcussion),
                                              std::move(subShapeIsInternal)};
    }
    if (ignoreGroup >= 0 && ignoreSecs > 0.f) {
        m->debrisGrace.push_back({id, ignoreSecs});
    }
    ++m->bodies;
    m->hullPoints[id] = std::move(hullPts);
    return id;
}

BodyId PhysicsWorld::addDynamicArenaBody(const std::vector<HullPart>& parts, V3 origin, float totalMassKg,
                                         const ArenaBodyOptions& opts) {
    RefConst<Shape> shape;
    std::vector<int> subShapeComp;
    std::vector<float> subShapeFreq;
    std::vector<std::uint8_t> subShapeIsWeapon;
    std::vector<float> subShapeDmgScale, subShapePiercing, subShapeConcussion;
    std::vector<std::uint8_t> subShapeIsInternal;
    std::vector<Vec3> hullPts;
    float shapeFric = 0.f;
    if (!buildCompoundShape(parts, 1.0f, shape, subShapeComp, subShapeFreq, subShapeIsWeapon,
                            subShapeDmgScale, subShapePiercing, subShapeConcussion, subShapeIsInternal, hullPts, shapeFric)) return kInvalidBody;

    BodyInterface& bi = m->system.GetBodyInterface();
    BodyCreationSettings s(shape, RVec3(origin.x, origin.y, origin.z), Quat::sIdentity(), EMotionType::Dynamic,
                           opts.noCollision ? Layers::kNoCollide : Layers::kMoving);
    if (totalMassKg > 0.f) {
        MassProperties mp = shape->GetMassProperties();
        if (mp.mMass > 1e-6f) {
            mp.ScaleToMass(totalMassKg);
            s.mOverrideMassProperties = EOverrideMassProperties::MassAndInertiaProvided;
            s.mMassPropertiesOverride = mp;
        } else {
            s.mOverrideMassProperties = EOverrideMassProperties::CalculateInertia;
            s.mMassPropertiesOverride.mMass = totalMassKg;
        }
    }
    s.mFriction = opts.friction > 0.f ? opts.friction : (shapeFric > 0.f ? shapeFric : 0.5f);
    s.mRestitution = std::clamp(opts.restitution, 0.f, 0.9f);
    s.mAllowSleeping = opts.allowSleeping || opts.startInactive;
    s.mLinearDamping = 0.02f;
    s.mAngularDamping = 0.04f;
    s.mMotionQuality = (opts.allowSleeping || opts.startInactive)
                           ? EMotionQuality::Discrete
                           : EMotionQuality::LinearCast;
    Body* b = bi.CreateBody(s);
    if (!b) {
        logBodyAllocFailure("addDynamicArenaBody", m->bodies);
        return kInvalidBody;
    }
    bi.AddBody(b->GetID(), opts.startInactive ? EActivation::DontActivate : EActivation::Activate);
    if (b->GetID().GetIndex() < m->prevPoseValid.size()) m->prevPoseValid[b->GetID().GetIndex()] = 0;
    if (b->GetID().GetIndex() < m->bodyMeta.size()) {
        const float jInvM = b->GetMotionProperties() ? b->GetMotionProperties()->GetInverseMass() : 0.f;
        const float jMass = jInvM > 0.f ? (1.f / jInvM) : totalMassKg;
        const float ra2M = totalMassKg > 0.f ? totalMassKg : jMass;
        const float invScale = (ra2M > 0.f && jMass > 0.f) ? (jMass / ra2M) : 1.f;
        m->bodyMeta[b->GetID().GetIndex()] = {-1, false, ra2M, invScale, std::move(subShapeComp), {}, false,
                                              std::move(subShapeFreq), std::move(subShapeIsWeapon),
                                              std::move(subShapeDmgScale), std::move(subShapePiercing), std::move(subShapeConcussion),
                                              std::move(subShapeIsInternal)};
    }
    ++m->bodies;
    m->hullPoints[b->GetID().GetIndexAndSequenceNumber()] = std::move(hullPts);
    return b->GetID().GetIndexAndSequenceNumber();
}

BodyId PhysicsWorld::addDynamicArenaBody(const std::vector<HullPart>& parts, V3 origin, float totalMassKg,
                                         float friction, float restitution) {
    ArenaBodyOptions opts;
    opts.friction = friction;
    opts.restitution = restitution;
    return addDynamicArenaBody(parts, origin, totalMassKg, opts);
}

void PhysicsWorld::disableBodyPairCollision(BodyId a, BodyId b) {
    if (a == kInvalidBody || b == kInvalidBody || a == b) return;
    auto ensureSubId = [&](BodyId bid) -> CollisionGroup::SubGroupID {
        auto it = m->arenaSubIds.find(bid);
        if (it != m->arenaSubIds.end()) return it->second;
        BodyLockWrite lock(m->system.GetBodyLockInterface(), BodyID(bid));
        if (!lock.Succeeded()) return 0;
        const auto curGrp = lock.GetBody().GetCollisionGroup().GetGroupID();
        if (curGrp != CollisionGroup::cInvalidGroup && curGrp != kArenaCollisionGroup) return 0;
        const CollisionGroup::SubGroupID sub = m->nextArenaSubId++;
        lock.GetBody().SetCollisionGroup(CollisionGroup(m->arenaPairFilter, kArenaCollisionGroup, sub));
        m->arenaSubIds[bid] = sub;
        return sub;
    };
    const auto sa = ensureSubId(a);
    const auto sb = ensureSubId(b);
    if (sa == 0 || sb == 0) return;
    m->arenaPairFilter->disablePair(sa, sb);
}

void PhysicsWorld::setBodyActive(BodyId id, bool active) {
    if (id == kInvalidBody) return;
    const BodyID bid(id);
    BodyInterface& bi = m->system.GetBodyInterface();
    if (!bi.IsAdded(bid)) return;
    if (active) {
        {
            BodyLockWrite lock(m->system.GetBodyLockInterface(), bid);
            if (lock.Succeeded() && lock.GetBody().IsDynamic()) {
                lock.GetBody().SetAllowSleeping(false);
            }
        }
        bi.ActivateBody(bid);
        return;
    }
    {
        BodyLockWrite lock(m->system.GetBodyLockInterface(), bid);
        if (lock.Succeeded() && lock.GetBody().IsDynamic()) {
            Body& b = lock.GetBody();
            b.SetAllowSleeping(true);
            b.SetLinearVelocity(Vec3::sZero());
            b.SetAngularVelocity(Vec3::sZero());
        }
    }
    bi.DeactivateBody(bid);
}

void PhysicsWorld::setBodyPinned(BodyId id, bool pinned) {
    if (id == kInvalidBody) return;
    const BodyID bid(id);
    BodyInterface& bi = m->system.GetBodyInterface();
    if (!bi.IsAdded(bid)) return;
    const EMotionType want = pinned ? EMotionType::Static : EMotionType::Dynamic;
    if (bi.GetMotionType(bid) == want) {
        if (!pinned) bi.ActivateBody(bid);
        return;
    }
    if (pinned) {
        bi.SetLinearAndAngularVelocity(bid, Vec3::sZero(), Vec3::sZero());
        bi.SetMotionType(bid, EMotionType::Static, EActivation::DontActivate);
    } else {
        bi.SetLinearAndAngularVelocity(bid, Vec3::sZero(), Vec3::sZero());
        bi.SetMotionType(bid, EMotionType::Dynamic, EActivation::Activate);
    }
}

bool PhysicsWorld::isBodyActive(BodyId id) const {
    if (id == kInvalidBody) return false;
    const BodyID bid(id);
    if (!m->system.GetBodyInterface().IsAdded(bid)) return false;
    return m->system.GetBodyInterface().IsActive(bid);
}

PhysicsWorld::ConstraintId PhysicsWorld::addPointConstraint(BodyId a, BodyId b, V3 worldPivot) {
    if (b == kInvalidBody) return -1;
    PointConstraintSettings ps;
    ps.mSpace = EConstraintSpace::WorldSpace;
    ps.mPoint1 = ps.mPoint2 = RVec3(worldPivot.x, worldPivot.y, worldPivot.z);
    Constraint* c = nullptr;
    if (a == kInvalidBody) {
        BodyLockWrite lock(m->system.GetBodyLockInterface(), BodyID(b));
        if (!lock.Succeeded()) return -1;
        c = ps.Create(Body::sFixedToWorld, lock.GetBody());
    } else {
        const BodyID ids[2] = {BodyID(a), BodyID(b)};
        BodyLockMultiWrite lock(m->system.GetBodyLockInterface(), ids, 2);
        Body* ba = lock.GetBody(0);
        Body* bb = lock.GetBody(1);
        if (!ba || !bb) return -1;
        c = ps.Create(*ba, *bb);
    }
    if (!c) return -1;
    m->system.AddConstraint(c);
    m->constraints.push_back(Ref<Constraint>(c));
    return static_cast<ConstraintId>(m->constraints.size()) - 1;
}

void PhysicsWorld::addAngularDashpot(BodyId body, float stiffness, float dampingRatio, float yawStiffness,
                                     float maxTiltRad) {
    if (body == kInvalidBody || stiffness <= 0.f) return;
    const Quat q = m->system.GetBodyInterface().GetRotation(BodyID(body));
    Impl::AngularDashpot dp;
    dp.body = body;
    dp.stiffness = stiffness;
    dp.dampingRatio = std::clamp(dampingRatio, 0.05f, 3.0f);
    dp.yawStiffness = yawStiffness;
    dp.maxTiltRad = std::clamp(maxTiltRad, 0.1f, 1.35f);
    dp.restRot = q;
    m->angularDashpots.push_back(dp);
}

PhysicsWorld::ConstraintId PhysicsWorld::addSteerHinge(BodyId a, BodyId b, V3 point, V3 steerAxis, float maxSteerRad) {
    if (a == kInvalidBody || b == kInvalidBody) return -1;
    const Vec3 axRaw = toJ(steerAxis);
    const float axLen = axRaw.Length();
    if (axLen < 1e-6f) return -1;
    const Vec3 ax = axRaw / axLen;
    HingeConstraintSettings hs;
    hs.mSpace = EConstraintSpace::WorldSpace;
    hs.mPoint1 = hs.mPoint2 = RVec3(point.x, point.y, point.z);
    hs.mHingeAxis1 = hs.mHingeAxis2 = ax;
    hs.mNormalAxis1 = hs.mNormalAxis2 = ax.GetNormalizedPerpendicular();
    const float lim = std::clamp(std::fabs(maxSteerRad), 0.05f, JPH_PI * 0.49f);
    hs.mLimitsMin = -lim;
    hs.mLimitsMax = lim;
    hs.mMotorSettings.mSpringSettings.mMode = ESpringMode::FrequencyAndDamping;
    hs.mMotorSettings.mSpringSettings.mFrequency = 10.f;
    hs.mMotorSettings.mSpringSettings.mDamping = 1.0f;
    hs.mMotorSettings.mMinTorqueLimit = -800.f;
    hs.mMotorSettings.mMaxTorqueLimit = 800.f;
    const BodyID ids[2] = {BodyID(a), BodyID(b)};
    BodyLockMultiWrite lock(m->system.GetBodyLockInterface(), ids, 2);
    Body* ba = lock.GetBody(0);
    Body* bb = lock.GetBody(1);
    if (!ba || !bb) return -1;
    auto* hc = static_cast<HingeConstraint*>(hs.Create(*ba, *bb));
    hc->SetMotorState(EMotorState::Position);
    hc->SetTargetAngle(0.f);
    m->system.AddConstraint(hc);
    m->constraints.push_back(Ref<Constraint>(hc));
    return static_cast<ConstraintId>(m->constraints.size()) - 1;
}

PhysicsWorld::WheelId PhysicsWorld::addMagicWheel(BodyId chassis, BodyId wheel, V3 point, V3 axis, ConstraintId hinge,
                                                  float grip, bool driven, float shaftSpeed, ConstraintId steerHinge,
                                                  float maxSteerRad, float resistance, int botSlot, float elecRate,
                                                  bool noSpin) {
    if (chassis == kInvalidBody || wheel == kInvalidBody) return -1;
    BodyInterface& bi = m->system.GetBodyInterface();
    const Quat inv = bi.GetRotation(BodyID(wheel)).Conjugated();
    Impl::MagicWheel w;
    w.driven = driven;
    w.gripRaw = std::clamp(std::fabs(grip), 0.25f, 3.5f);
    w.grip = w.gripRaw * 2.5f;  // tyre grip tuning; rigid-body (hull) friction is unchanged
    w.resistance = std::clamp(resistance, 0.f, 1.f);
    w.shaftSpeed = shaftSpeed;
    w.hinge = hinge;
    w.steered = steerHinge >= 0;
    w.steerHinge = steerHinge;
    w.maxSteer = std::clamp(std::fabs(maxSteerRad), 0.05f, JPH_PI * 0.49f);
    w.chassis = chassis;
    w.wheel = wheel;
    w.botSlot = botSlot;
    w.elecRate = std::max(0.f, elecRate);
    w.noSpin = noSpin;
    w.localPoint = inv * (Vec3(point.x, point.y, point.z) - Vec3(bi.GetPosition(BodyID(wheel))));
    w.localAxis = (inv * toJ(axis)).Normalized();
    // Wheel radius = farthest hull point from the spin axis.
    float r = 0.f;
    for (const Vec3& p : m->hullPoints[wheel]) {
        const Vec3 d = p - w.localPoint;
        r = std::max(r, (d - w.localAxis * d.Dot(w.localAxis)).Length());
    }
    w.radius = r;
    int cIdx = -1;
    for (size_t i = 0; i < m->chassisIds.size(); ++i) {
        if (m->chassisIds[i] == chassis) { cIdx = static_cast<int>(i); break; }
    }
    if (cIdx < 0) {
        cIdx = static_cast<int>(m->chassisIds.size());
        m->chassisIds.push_back(chassis);
        m->chassisIsCar.push_back(false);
    }
    if (w.steered) m->chassisIsCar[cIdx] = true;
    w.chassisIdx = cIdx;
    m->wheels.push_back(w);
    if (BodyID(wheel).GetIndex() < m->bodyMeta.size()) {
        m->bodyMeta[BodyID(wheel).GetIndex()].isWheelBody = true;
    }
    return static_cast<WheelId>(m->wheels.size()) - 1;
}

void PhysicsWorld::setWheelGripShape(WheelId w, const std::vector<std::vector<float>>& hullVerts) {
    if (w < 0 || w >= static_cast<int>(m->wheels.size())) return;
    if (hullVerts.empty()) {
        m->wheels[w].gripShape = nullptr;
        return;
    }
    StaticCompoundShapeSettings compound;
    int added = 0;
    for (const auto& xyz : hullVerts) {
        std::vector<Vec3> pts;
        pts.reserve(xyz.size() / 3);
        Vec3 lo(1e9f, 1e9f, 1e9f), hi(-1e9f, -1e9f, -1e9f);
        for (size_t i = 0; i + 2 < xyz.size(); i += 3) {
            Vec3 p(xyz[i], xyz[i + 1], xyz[i + 2]);
            pts.push_back(p);
            lo = Vec3::sMin(lo, p);
            hi = Vec3::sMax(hi, p);
        }
        if (pts.size() < 4) continue;
        ConvexHullShapeSettings hull(pts.data(), static_cast<int>(pts.size()), 0.005f);
        ShapeSettings::ShapeResult r = hull.Create();
        RefConst<Shape> sh;
        if (!r.HasError()) {
            sh = r.Get();
        } else {
            Vec3 he = Vec3::sMax((hi - lo) * 0.5f, Vec3::sReplicate(0.01f));
            BoxShapeSettings box(he, 0.005f);
            ShapeSettings::ShapeResult br = box.Create();
            if (br.HasError()) continue;
            sh = new RotatedTranslatedShape((lo + hi) * 0.5f, Quat::sIdentity(), br.Get());
        }
        compound.AddShape(Vec3::sZero(), Quat::sIdentity(), sh);
        ++added;
    }
    if (added == 0) return;
    ShapeSettings::ShapeResult sr = compound.Create();
    if (!sr.HasError()) m->wheels[w].gripShape = sr.Get();
}

void PhysicsWorld::setWheelDrive(WheelId w, float drive, float spin) {
    if (w < 0 || w >= static_cast<int>(m->wheels.size())) return;
    auto& mw = m->wheels[w];
    if (mw.disabled) return;
    mw.drive = std::clamp(drive, -kMaxWheelDrive, kMaxWheelDrive);
    mw.spin = std::clamp(spin, -10.f, 10.f);
    // Wheels keep turning with the throttle even when they slip, so they never look frozen while the bot moves.
    if (mw.hinge >= 0) {
        if (mw.grounded || mw.noSpin) setHingeMotor(mw.hinge, 0.f, 0.f, 0.f);
        else if (mw.radius > 0.f) {
            const float sc = ((mw.botSlot >= 0 && mw.elecRate > 0.f) ? m->botElecScale(mw.botSlot) : 1.f) * mw.hpScale;
            setHingeMotor(mw.hinge, spin * mw.shaftSpeed * sc, spin == 0.f ? 0.f : 15.f * sc, 0.f);
        }
    }
}

float PhysicsWorld::wheelRollAngle(WheelId w) const {
    if (w < 0 || w >= static_cast<int>(m->wheels.size())) return 0.f;
    return m->wheels[w].rollAngle;
}

bool PhysicsWorld::wheelGrounded(WheelId w) const {
    if (w < 0 || w >= static_cast<int>(m->wheels.size())) return false;
    return m->wheels[w].grounded;
}

void PhysicsWorld::setBotPowerSources(int botSlot, float elecMaxCharge, float elecMaxOut,
                                      float airMaxCharge, float airMaxOut, bool hasBattery, bool hasAirTank) {
    if (botSlot < 0) return;
    if (botSlot >= static_cast<int>(m->botPowers.size())) m->botPowers.resize(botSlot + 1);
    Impl::BotPowerPool& p = m->botPowers[botSlot];
    p.elecMaxCharge = std::max(0.f, elecMaxCharge);
    p.elecMaxOut = std::max(0.f, elecMaxOut);
    p.elecCharge = p.elecMaxCharge;
    p.elecDemand = 0.f;
    p.elecSupplyHpScale = 1.f;
    p.hasBattery = hasBattery && p.elecMaxCharge > 0.f && p.elecMaxOut > 0.f;
    p.elecScale = p.hasBattery ? 1.f : 0.f;
    p.airMaxCharge = std::max(0.f, airMaxCharge);
    p.airMaxOut = std::max(0.f, airMaxOut);
    p.airCharge = p.airMaxCharge;
    p.airDemand = 0.f;
    p.airSupplyHpScale = 1.f;
    p.hasAirTank = hasAirTank && p.airMaxCharge > 0.f && p.airMaxOut > 0.f;
    p.airScale = p.hasAirTank ? 1.f : 0.f;
    p.configured = true;
}

void PhysicsWorld::setBotPowerHpScale(int botSlot, float elecHpScale, float airHpScale) {
    if (botSlot < 0 || botSlot >= static_cast<int>(m->botPowers.size())) return;
    Impl::BotPowerPool& p = m->botPowers[botSlot];
    p.elecSupplyHpScale = std::clamp(elecHpScale, 0.f, 1.f);
    p.airSupplyHpScale = std::clamp(airHpScale, 0.f, 1.f);
}

void PhysicsWorld::updateBotPowerCapacity(int botSlot, float elecMaxCharge, float elecMaxOut,
                                          float airMaxCharge, float airMaxOut, bool hasBattery, bool hasAirTank) {
    if (botSlot < 0 || botSlot >= static_cast<int>(m->botPowers.size())) return;
    Impl::BotPowerPool& p = m->botPowers[botSlot];
    p.elecMaxCharge = std::max(0.f, elecMaxCharge);
    p.elecMaxOut = std::max(0.f, elecMaxOut);
    p.elecCharge = std::min(p.elecCharge, p.elecMaxCharge);
    p.hasBattery = hasBattery && p.elecMaxCharge > 0.f && p.elecMaxOut > 0.f;
    if (!p.hasBattery) p.elecScale = 0.f;
    p.airMaxCharge = std::max(0.f, airMaxCharge);
    p.airMaxOut = std::max(0.f, airMaxOut);
    p.airCharge = std::min(p.airCharge, p.airMaxCharge);
    p.hasAirTank = hasAirTank && p.airMaxCharge > 0.f && p.airMaxOut > 0.f;
    if (!p.hasAirTank) p.airScale = 0.f;
}

void PhysicsWorld::setHingeHpScale(ConstraintId c, float hpScale) {
    if (c < 0 || c >= static_cast<int>(m->hingePowers.size()) || c >= static_cast<int>(m->constraints.size())) return;
    if (!m->constraints[c]) return;
    Impl::PoweredJoint& hp = m->hingePowers[c];
    if (hp.disabled) return;
    hp.hpScale = std::clamp(hpScale, 0.f, 1.f);
    const float elecSc = (hp.botSlot >= 0 && hp.rate > 0.f) ? m->botElecScale(hp.botSlot) : 1.f;
    const float sc = elecSc * hp.hpScale;
    auto* h = static_cast<HingeConstraint*>(m->constraints[c].GetPtr());
    MotorSettings& ms = h->GetMotorSettings();
    if (hp.isServo && hp.holding) {
        ms.mMinTorqueLimit = -hp.holdLimit * sc;
        ms.mMaxTorqueLimit = hp.holdLimit * sc;
        h->SetMotorState(EMotorState::Position);
        h->SetTargetAngle(hp.holdTarget);
    } else {
        Impl::applyHingeMotorCmd(h, hp, elecSc, hp.hpScale);
    }
}

void PhysicsWorld::setSliderHpScale(ConstraintId c, float hpScale) {
    if (c < 0 || c >= static_cast<int>(m->sliderPowers.size()) || c >= static_cast<int>(m->constraints.size())) return;
    if (!m->constraints[c]) return;
    Impl::PoweredJoint& sp = m->sliderPowers[c];
    if (sp.disabled) return;
    sp.hpScale = std::clamp(hpScale, 0.f, 1.f);
    const float sc = ((sp.botSlot >= 0 && sp.rate > 0.f) ? m->botAirScale(sp.botSlot) : 1.f) * sp.hpScale;
    auto* s = static_cast<SliderConstraint*>(m->constraints[c].GetPtr());
    MotorSettings& ms = s->GetMotorSettings();
    if (sp.isServo && sp.holding) {
        ms.mMinForceLimit = -sp.holdLimit * sc;
        ms.mMaxForceLimit = sp.holdLimit * sc;
        s->SetMotorState(EMotorState::Position);
        s->SetTargetPosition(sp.holdTarget);
    } else {
        ms.mMinForceLimit = -sp.cmdLimit * sc;
        ms.mMaxForceLimit = sp.cmdLimit * sc;
        s->SetTargetVelocity(sp.cmdVel * sc);
    }
}

void PhysicsWorld::setWheelHpScale(WheelId w, float hpScale) {
    if (w < 0 || w >= static_cast<int>(m->wheels.size())) return;
    m->wheels[w].hpScale = std::clamp(hpScale, 0.f, 1.f);
}

void PhysicsWorld::setBurstMotorHpScale(BurstId id, float hpScale) {
    if (id < 0 || id >= static_cast<int>(m->bursts.size())) return;
    m->bursts[id].hpScale = std::clamp(hpScale, 0.f, 1.f);
}

void PhysicsWorld::setBurstPistonHpScale(PistonId id, float hpScale) {
    if (id < 0 || id >= static_cast<int>(m->pistons.size())) return;
    m->pistons[id].hpScale = std::clamp(hpScale, 0.f, 1.f);
}

void PhysicsWorld::disableConstraint(ConstraintId c) {
    if (c < 0 || c >= static_cast<int>(m->constraints.size())) return;
    if (m->constraints[c]) {
        m->system.RemoveConstraint(m->constraints[c]);
        m->constraints[c] = nullptr;
    }
    if (c < static_cast<int>(m->hingePowers.size())) m->hingePowers[c].disabled = true;
    if (c < static_cast<int>(m->sliderPowers.size())) m->sliderPowers[c].disabled = true;
}

void PhysicsWorld::disableWheel(WheelId w, bool disableHinges) {
    if (w < 0 || w >= static_cast<int>(m->wheels.size())) return;
    auto& mw = m->wheels[w];
    mw.disabled = true;
    mw.drive = 0.f;
    mw.spin = 0.f;
    mw.grounded = false;
    if (disableHinges) {
        if (mw.hinge >= 0) disableConstraint(mw.hinge);
        if (mw.steerHinge >= 0) disableConstraint(mw.steerHinge);
    }
}

void PhysicsWorld::disableBurstMotor(BurstId id) {
    if (id < 0 || id >= static_cast<int>(m->bursts.size())) return;
    m->bursts[id].disabled = true;
    m->bursts[id].fireRequested = false;
    if (m->bursts[id].constraint >= 0) disableConstraint(m->bursts[id].constraint);
}

void PhysicsWorld::disableBurstPiston(PistonId id) {
    if (id < 0 || id >= static_cast<int>(m->pistons.size())) return;
    m->pistons[id].disabled = true;
    m->pistons[id].fireRequested = false;
    if (m->pistons[id].constraint >= 0) disableConstraint(m->pistons[id].constraint);
}

void PhysicsWorld::disableZone(ZoneId zone) {
    if (zone < 0 || zone >= static_cast<int>(m->zones.size())) return;
    m->zones[zone].disabled = true;
    m->zones[zone].active.clear();
    m->zones[zone].scratchCurrent.clear();
}

PhysicsWorld::BotPowerStatus PhysicsWorld::botPowerStatus(int botSlot) const {
    BotPowerStatus s{};
    if (botSlot < 0 || botSlot >= static_cast<int>(m->botPowers.size())) return s;
    const Impl::BotPowerPool& p = m->botPowers[botSlot];
    s.elecCharge = p.elecCharge;
    s.elecMaxCharge = p.elecMaxCharge;
    s.elecMaxOut = p.elecMaxOut;
    s.elecDemand = p.elecDemand;
    s.elecScale = p.elecScale;
    s.airCharge = p.airCharge;
    s.airMaxCharge = p.airMaxCharge;
    s.airMaxOut = p.airMaxOut;
    s.airDemand = p.airDemand;
    s.airScale = p.airScale;
    s.hasBattery = p.hasBattery;
    s.hasAirTank = p.hasAirTank;
    return s;
}

void PhysicsWorld::setWheelSteer(WheelId w, float angleRad) {
    if (w < 0 || w >= static_cast<int>(m->wheels.size())) return;
    const auto& mw = m->wheels[w];
    if (mw.disabled || mw.steerHinge < 0 || mw.steerHinge >= static_cast<int>(m->constraints.size()) || !m->constraints[mw.steerHinge]) return;
    const float clamped = std::clamp(angleRad, -mw.maxSteer, mw.maxSteer);
    auto* hc = static_cast<HingeConstraint*>(m->constraints[mw.steerHinge].GetPtr());
    if (std::fabs(clamped) > 1e-3f) {
        BodyInterface& bi = m->system.GetBodyInterface();
        bi.ActivateBody(BodyID(mw.chassis));
        bi.ActivateBody(BodyID(mw.wheel));
    }
    const float eScale = (mw.botSlot >= 0 && mw.elecRate > 0.f) ? m->botElecScale(mw.botSlot) : 1.f;
    const float sc = eScale * mw.hpScale;
    MotorSettings& ms = hc->GetMotorSettings();
    ms.mMinTorqueLimit = -800.f * sc;
    ms.mMaxTorqueLimit = 800.f * sc;
    hc->SetMotorState(EMotorState::Position);
    hc->SetTargetAngle(clamped);
}

void PhysicsWorld::setMagicMaxSpeed(float v) { m->maxSpeed = std::max(v, 0.1f); }
void PhysicsWorld::setArenaSurfaceGripScale(float s) { m->surfaceGripScale = std::clamp(s, 0.f, 1.f); }

PhysicsWorld::ZoneId PhysicsWorld::addZone(const std::vector<float>& xyz, BodyId hostBody, int ignoreGroup) {
    if (xyz.size() < 9) return -1;
    Vec3 lo(1e9f, 1e9f, 1e9f), hi(-1e9f, -1e9f, -1e9f);
    for (size_t i = 0; i + 2 < xyz.size(); i += 3) {
        Vec3 p(xyz[i], xyz[i + 1], xyz[i + 2]);
        lo = Vec3::sMin(lo, p);
        hi = Vec3::sMax(hi, p);
    }
    const Vec3 center = 0.5f * (lo + hi);
    Array<Vec3> pts;
    pts.reserve(xyz.size() / 3);
    for (size_t i = 0; i + 2 < xyz.size(); i += 3) {
        pts.push_back(Vec3(xyz[i], xyz[i + 1], xyz[i + 2]) - center);
    }
    ShapeSettings::ShapeResult sr = ConvexHullShapeSettings(pts, 0.01f).Create();
    if (sr.HasError()) {
        const Vec3 he = Vec3::sMax(0.5f * (hi - lo), Vec3::sReplicate(0.05f));
        sr = BoxShapeSettings(he).Create();
        if (sr.HasError()) return -1;
    }
    Impl::Zone z;
    z.shape = sr.Get();
    z.hostBody = hostBody;
    z.localOffset = center;
    z.ignoreGroup = ignoreGroup;
    if (hostBody != kInvalidBody) {
        BodyLockRead lock(m->system.GetBodyLockInterface(), BodyID(hostBody));
        if (lock.Succeeded()) {
            z.localOffset -= lock.GetBody().GetShape()->GetCenterOfMass();
        }
    }
    m->zones.push_back(std::move(z));
    return static_cast<ZoneId>(m->zones.size() - 1);
}

std::vector<PhysicsWorld::ZoneEvent> PhysicsWorld::updateZones() {
    std::vector<ZoneEvent> events;
    const int nZones = static_cast<int>(m->zones.size());
    if (nZones == 0) return events;
    const NarrowPhaseQuery& nq = m->system.GetNarrowPhaseQuery();
    const BodyLockInterface& bli = m->system.GetBodyLockInterface();

    // Phase 1: Parallel read-only zone CollideShape queries.
    m->parallelFor(nZones, 4, [&](int b, int e) {
        for (int zoneId = b; zoneId < e; ++zoneId) {
            Impl::Zone& z = m->zones[zoneId];
            z.scratchCurrent.clear();
            if (z.disabled) continue;
            RMat44 zoneTm = RMat44::sTranslation(RVec3(z.localOffset));
            if (z.hostBody != kInvalidBody) {
                BodyLockRead lock(bli, BodyID(z.hostBody));
                if (!lock.Succeeded()) continue;
                zoneTm = lock.GetBody().GetCenterOfMassTransform() * Mat44::sTranslation(z.localOffset);
            }
            struct ZoneBodyFilter final : public BodyFilter {
                int ignoreGroup;
                explicit ZoneBodyFilter(int ig) : ignoreGroup(ig) {}
                bool ShouldCollideLocked(const Body& inBody) const override {
                    if (ignoreGroup < 0) return true;
                    const auto grp = inBody.GetCollisionGroup().GetGroupID();
                    return grp == CollisionGroup::cInvalidGroup || static_cast<int>(grp) != ignoreGroup;
                }
            } bodyFilter(z.ignoreGroup);
            AllHitCollisionCollector<CollideShapeCollector> col;
            nq.CollideShape(z.shape, Vec3::sReplicate(1.f), zoneTm, CollideShapeSettings{}, RVec3::sZero(), col,
                            SpecifiedBroadPhaseLayerFilter(BroadLayers::kMoving),
                            SpecifiedObjectLayerFilter(Layers::kMoving), bodyFilter);
            for (const CollideShapeResult& hit : col.mHits) {
                int grp = -1;
                bool isChassis = false;
                {
                    BodyLockRead lock(bli, hit.mBodyID2);
                    if (!lock.Succeeded()) continue;
                    const CollisionGroup& cg = lock.GetBody().GetCollisionGroup();
                    if (cg.GetGroupID() == CollisionGroup::cInvalidGroup ||
                        cg.GetGroupID() >= kArenaCollisionGroup ||
                        cg.GetSubGroupID() >= 31) continue;
                    grp = static_cast<int>(cg.GetGroupID());
                    isChassis = cg.GetSubGroupID() == 0;
                }
                bool found = false;
                for (auto& p : z.scratchCurrent) {
                    if (p.first == grp) {
                        p.second = p.second || isChassis;
                        found = true;
                        break;
                    }
                }
                if (!found) z.scratchCurrent.push_back({grp, isChassis});
            }
        }
    });

    // Phase 2: Sequential deterministic enter/exit diff.
    // Emit strictly 1-to-1 balanced ENTER/EXIT per (zoneId, robotGroup) so refcount-based hazards
    // (Flame, Spikes, TrapDoor, Smasher) never drift negative. Electric Arena ignores `chassis` in
    // its in-memory patch so overhanging wheels/small bots never latch or miss the grate.
    for (int zoneId = 0; zoneId < nZones; ++zoneId) {
        Impl::Zone& z = m->zones[zoneId];
        for (const auto& cur : z.scratchCurrent) {
            bool wasActive = false;
            for (const auto& prev : z.active) {
                if (prev.first == cur.first) { wasActive = true; break; }
            }
            if (!wasActive) events.push_back({zoneId, 1, cur.first, cur.second});
        }
        for (const auto& prev : z.active) {
            bool stillActive = false;
            for (const auto& cur : z.scratchCurrent) {
                if (cur.first == prev.first) { stillActive = true; break; }
            }
            if (!stillActive) events.push_back({zoneId, -1, prev.first, prev.second});
        }
        std::swap(z.active, z.scratchCurrent);
    }
    return events;
}

bool PhysicsWorld::isZoneOccupied(ZoneId zone) const {
    return zone >= 0 && zone < static_cast<int>(m->zones.size()) && !m->zones[zone].active.empty();
}

std::vector<int> PhysicsWorld::zoneOccupants(ZoneId zone) const {
    std::vector<int> out;
    if (zone < 0 || zone >= static_cast<int>(m->zones.size())) return out;
    out.reserve(m->zones[zone].active.size());
    for (const auto& p : m->zones[zone].active) out.push_back(p.first);
    return out;
}

PhysicsWorld::ConstraintId PhysicsWorld::addHinge(BodyId a, BodyId b, V3 point, V3 axis, int botSlot, float elecRate,
                                                 bool isLimited, float minLimitRad, float maxLimitRad, float friction) {
    if (a == kInvalidBody || b == kInvalidBody) return -1;
    const Vec3 ax = toJ(axis).Normalized();
    const bool isLocked = isLimited && std::fabs(maxLimitRad - minLimitRad) < 0.02f;
    HingeConstraintSettings hs;
    hs.mSpace = EConstraintSpace::WorldSpace;
    hs.mPoint1 = hs.mPoint2 = RVec3(point.x, point.y, point.z);
    hs.mHingeAxis1 = hs.mHingeAxis2 = ax;
    hs.mNormalAxis1 = hs.mNormalAxis2 = ax.GetNormalizedPerpendicular();
    hs.mMaxFrictionTorque = std::max(0.f, friction);
    if (isLocked) {
        hs.mLimitsMin = 0.f;
        hs.mLimitsMax = 0.f;
    } else if (isLimited) {
        const float lo = std::clamp(std::min(minLimitRad, maxLimitRad), -JPH_PI + 0.005f, 0.f);
        const float hi = std::clamp(std::max(minLimitRad, maxLimitRad), 0.f, JPH_PI - 0.005f);
        hs.mLimitsMin = lo;
        hs.mLimitsMax = hi;
        hs.mLimitsSpringSettings.mMode = ESpringMode::FrequencyAndDamping;
        hs.mLimitsSpringSettings.mFrequency = 25.f;
        hs.mLimitsSpringSettings.mDamping = 1.0f;
    }
    hs.mMotorSettings.mMinTorqueLimit = 0.f;
    hs.mMotorSettings.mMaxTorqueLimit = 0.f;
    const BodyID ids[2] = {BodyID(a), BodyID(b)};
    BodyLockMultiWrite lock(m->system.GetBodyLockInterface(), ids, 2);
    Body* ba = lock.GetBody(0);
    Body* bb = lock.GetBody(1);
    if (!ba || !bb) return -1;
    Constraint* c = hs.Create(*ba, *bb);
    m->system.AddConstraint(c);
    m->constraints.push_back(Ref<Constraint>(c));
    const ConstraintId cid = static_cast<ConstraintId>(m->constraints.size()) - 1;
    if (cid >= static_cast<int>(m->hingePowers.size())) m->hingePowers.resize(cid + 1);
    Impl::PoweredJoint pj;
    pj.botSlot = botSlot;
    pj.rate = std::max(0.f, elecRate);
    pj.isLimited = isLimited;
    pj.isLocked = isLocked;
    pj.limitMin = hs.mLimitsMin;
    pj.limitMax = hs.mLimitsMax;
    m->hingePowers[cid] = pj;
    if (!isLimited && !isLocked && BodyID(b).GetIndex() < m->bodyMeta.size()) {
        m->bodyMeta[BodyID(b).GetIndex()].isSpinSubBody = true;
    }
    return cid;
}

void PhysicsWorld::setHingeMotor(ConstraintId c, float w, float maxTorque, float throttleFrac) {
    if (c < 0 || c >= static_cast<int>(m->constraints.size()) || !m->constraints[c]) return;
    float elecSc = 1.f;
    auto* h = static_cast<HingeConstraint*>(m->constraints[c].GetPtr());
    if (c < static_cast<int>(m->hingePowers.size())) {
        Impl::PoweredJoint& hp = m->hingePowers[c];
        if (hp.disabled) return;
        hp.cmdVel = w;
        hp.cmdLimit = maxTorque;
        hp.demandFrac = (throttleFrac >= 0.f) ? std::clamp(throttleFrac, 0.f, 1.f)
                                              : ((std::fabs(w) > 1e-3f && maxTorque > 0.f) ? 1.f : 0.f);
        if (hp.botSlot >= 0 && hp.rate > 0.f) elecSc = m->botElecScale(hp.botSlot);
        Impl::applyHingeMotorCmd(h, hp, elecSc, hp.hpScale);
        return;
    }
    Impl::PoweredJoint tmp;
    tmp.cmdVel = w;
    tmp.cmdLimit = maxTorque;
    Impl::applyHingeMotorCmd(h, tmp, 1.f, 1.f);
}

void PhysicsWorld::setHingeServo(ConstraintId c, float targetVel, float activeTorque, float holdTorque,
                                 float throttleFrac, bool oneWayAssist) {
    if (c < 0 || c >= static_cast<int>(m->constraints.size()) || !m->constraints[c]) return;
    if (c >= static_cast<int>(m->hingePowers.size())) m->hingePowers.resize(c + 1);
    Impl::PoweredJoint& hp = m->hingePowers[c];
    if (hp.disabled) return;

    targetVel = std::clamp(targetVel, -kMaxServoVel, kMaxServoVel);
    activeTorque = std::clamp(activeTorque, 0.f, kMaxServoActiveTorque);
    holdTorque = std::clamp(holdTorque, 0.f, kMaxServoHoldTorque);
    if (hp.isLimited) {
        targetVel = std::clamp(targetVel, -kMaxLimitedHingeVel, kMaxLimitedHingeVel);
        activeTorque = std::min(activeTorque, kMaxLimitedHingeTorque);
        holdTorque = std::min(holdTorque, kMaxLimitedHingeHoldTorque);
    }

    const bool wasServo = hp.isServo;
    hp.isServo = true;
    hp.oneWayAssist = oneWayAssist;
    hp.cmdVel = targetVel;
    hp.cmdLimit = activeTorque;
    hp.holdLimit = holdTorque;

    float elecSc = 1.f;
    if (hp.botSlot >= 0 && hp.rate > 0.f) elecSc = m->botElecScale(hp.botSlot);
    const float sc = elecSc * hp.hpScale;

    auto* h = static_cast<HingeConstraint*>(m->constraints[c].GetPtr());
    MotorSettings& ms = h->GetMotorSettings();
    ms.mSpringSettings.mMode = ESpringMode::FrequencyAndDamping;
    ms.mSpringSettings.mFrequency = 24.f;
    ms.mSpringSettings.mDamping = 1.0f;

    if (std::fabs(targetVel) > 1e-3f) {
        BodyInterface& bi = m->system.GetBodyInterface();
        if (h->GetBody1()) bi.ActivateBody(h->GetBody1()->GetID());
        if (h->GetBody2()) bi.ActivateBody(h->GetBody2()->GetID());
        hp.holding = false;
        hp.holdTarget = h->GetCurrentAngle();
        hp.demandFrac = (throttleFrac >= 0.f) ? std::clamp(throttleFrac, 0.f, 1.f) : 1.f;
        Impl::applyHingeMotorCmd(h, hp, elecSc, hp.hpScale);
    } else {
        if (!wasServo || !hp.holding) {
            hp.holdTarget = h->GetCurrentAngle();
            hp.holding = true;
        }
        hp.demandFrac = (throttleFrac >= 0.f) ? std::clamp(throttleFrac, 0.f, 1.f) : 0.f;
        ms.mMinTorqueLimit = -holdTorque * sc;
        ms.mMaxTorqueLimit = holdTorque * sc;
        h->SetMotorState(EMotorState::Position);
        h->SetTargetAngle(hp.holdTarget);
    }
}

PhysicsWorld::BurstId PhysicsWorld::addBurstMotor(ConstraintId hinge, BodyId bodyA, BodyId bodyB, float sweep,
                                                  float fireSpeed, float fireTorque, float retractSpeed,
                                                  float retractTorque, float holdSecs, int botSlot, float elecRate) {
    if (hinge < 0 || hinge >= static_cast<int>(m->constraints.size())) return -1;
    sweep = std::clamp(sweep, -JPH_PI + 0.01f, JPH_PI - 0.01f);
    auto* h = static_cast<HingeConstraint*>(m->constraints[hinge].GetPtr());
    h->SetLimits(0.f, 0.f);
    h->SetMotorState(EMotorState::Off);
    if (hinge < static_cast<int>(m->hingePowers.size())) m->hingePowers[hinge].managedByBurst = true;
    Impl::BurstActuator bm;
    bm.constraint = hinge;
    bm.bodyA = bodyA;
    bm.bodyB = bodyB;
    bm.target = sweep;
    bm.fireSpeed = std::clamp(fireSpeed, 0.1f, kMaxBurstSpeed);
    bm.fireLimit = std::clamp(fireTorque, 0.f, kMaxBurstTorque);
    bm.retractSpeed = std::clamp(retractSpeed, 0.1f, kMaxBurstSpeed);
    bm.retractLimit = std::clamp(retractTorque, 0.f, kMaxBurstRetractTorque);
    bm.holdSecs = std::max(0.f, holdSecs);
    bm.drainWindow = 0.60f;  // RA2 BurstMotor::vt[2] (0x446810) active draw timer = 0.6s
    bm.locked = true;
    bm.botSlot = botSlot;
    bm.powerRate = std::max(0.f, elecRate);
    m->bursts.push_back(bm);
    return static_cast<BurstId>(m->bursts.size()) - 1;
}

void PhysicsWorld::triggerBurstMotor(BurstId id, bool fire) {
    if (id < 0 || id >= static_cast<int>(m->bursts.size())) return;
    Impl::BurstActuator& bm = m->bursts[id];
    if (bm.disabled || bm.constraint < 0 || bm.constraint >= static_cast<int>(m->constraints.size()) || !m->constraints[bm.constraint]) return;
    const float readyTol = std::clamp(std::fabs(bm.target) * 0.06f, 0.03f, 0.08f);
    const bool nearStart = bm.locked || std::fabs(hingeAngle(bm.constraint)) <= readyTol;
    if (fire && bm.state == BurstState::Idle && nearStart) bm.fireRequested = true;
}

PhysicsWorld::BurstState PhysicsWorld::burstMotorState(BurstId id) const {
    if (id < 0 || id >= static_cast<int>(m->bursts.size()) || m->bursts[id].disabled) return BurstState::Idle;
    return m->bursts[id].state;
}

float PhysicsWorld::hingeAngle(ConstraintId c) const {
    if (c < 0 || c >= static_cast<int>(m->constraints.size()) || !m->constraints[c]) return 0.f;
    return static_cast<const HingeConstraint*>(m->constraints[c].GetPtr())->GetCurrentAngle();
}

PhysicsWorld::ConstraintId PhysicsWorld::addSlider(BodyId a, BodyId b, V3 axis, float lo, float hi,
                                                   float maxFrictionForce, int botSlot, float airRate) {
    if (a == kInvalidBody || b == kInvalidBody) return -1;
    const Vec3 axRaw = toJ(axis);
    const float axLen = axRaw.Length();
    if (axLen < 1e-6f) return -1;
    const Vec3 ax = axRaw / axLen;
    SliderConstraintSettings ss;
    ss.mSpace = EConstraintSpace::WorldSpace;
    ss.mAutoDetectPoint = true;
    ss.mSliderAxis1 = ss.mSliderAxis2 = ax;
    ss.mNormalAxis1 = ss.mNormalAxis2 = ax.GetNormalizedPerpendicular();
    ss.mLimitsMin = std::min(0.f, lo);
    ss.mLimitsMax = std::max(0.f, hi);
    ss.mMaxFrictionForce = std::max(0.f, maxFrictionForce);
    ss.mMotorSettings.mMinForceLimit = 0.f;
    ss.mMotorSettings.mMaxForceLimit = 0.f;
    const BodyID ids[2] = {BodyID(a), BodyID(b)};
    BodyLockMultiWrite lock(m->system.GetBodyLockInterface(), ids, 2);
    Body* ba = lock.GetBody(0);
    Body* bb = lock.GetBody(1);
    if (!ba || !bb) return -1;
    Constraint* c = ss.Create(*ba, *bb);
    m->system.AddConstraint(c);
    m->constraints.push_back(Ref<Constraint>(c));
    const ConstraintId cid = static_cast<ConstraintId>(m->constraints.size()) - 1;
    if (cid >= static_cast<int>(m->sliderPowers.size())) m->sliderPowers.resize(cid + 1);
    m->sliderPowers[cid] = {botSlot, std::max(0.f, airRate), 0.f, 0.f, 0.f};
    return cid;
}

void PhysicsWorld::setSliderMotor(ConstraintId c, float velocity, float maxForce, float throttleFrac) {
    if (c < 0 || c >= static_cast<int>(m->constraints.size()) || !m->constraints[c]) return;
    velocity = std::clamp(velocity, -kMaxSliderVel, kMaxSliderVel);
    maxForce = std::clamp(maxForce, 0.f, kMaxSliderForce);
    float sc = 1.f;
    if (c < static_cast<int>(m->sliderPowers.size())) {
        Impl::PoweredJoint& sp = m->sliderPowers[c];
        if (sp.disabled) return;
        sp.cmdVel = velocity;
        sp.cmdLimit = maxForce;
        sp.demandFrac = (throttleFrac >= 0.f) ? std::clamp(throttleFrac, 0.f, 1.f)
                                              : ((std::fabs(velocity) > 1e-3f && maxForce > 0.f) ? 1.f : 0.f);
        if (sp.botSlot >= 0 && sp.rate > 0.f) sc = m->botAirScale(sp.botSlot);
        sc *= sp.hpScale;
    }
    auto* s = static_cast<SliderConstraint*>(m->constraints[c].GetPtr());
    MotorSettings& ms = s->GetMotorSettings();
    ms.mMinForceLimit = -maxForce * sc;
    ms.mMaxForceLimit = maxForce * sc;
    s->SetMotorState(EMotorState::Velocity);
    s->SetTargetVelocity(velocity * sc);
}

void PhysicsWorld::setSliderServo(ConstraintId c, float targetVel, float activeForce, float holdForce, float throttleFrac) {
    if (c < 0 || c >= static_cast<int>(m->constraints.size()) || !m->constraints[c]) return;
    targetVel = std::clamp(targetVel, -kMaxSliderVel, kMaxSliderVel);
    activeForce = std::clamp(activeForce, 0.f, kMaxSliderForce);
    holdForce = std::clamp(holdForce, 0.f, kMaxSliderForce);
    if (c >= static_cast<int>(m->sliderPowers.size())) m->sliderPowers.resize(c + 1);
    Impl::PoweredJoint& sp = m->sliderPowers[c];
    if (sp.disabled) return;

    const bool wasServo = sp.isServo;
    sp.isServo = true;
    sp.cmdVel = targetVel;
    sp.cmdLimit = activeForce;
    sp.holdLimit = holdForce;

    float sc = 1.f;
    if (sp.botSlot >= 0 && sp.rate > 0.f) sc = m->botAirScale(sp.botSlot);
    sc *= sp.hpScale;

    auto* s = static_cast<SliderConstraint*>(m->constraints[c].GetPtr());
    MotorSettings& ms = s->GetMotorSettings();
    ms.mSpringSettings.mMode = ESpringMode::FrequencyAndDamping;
    ms.mSpringSettings.mFrequency = 24.f;
    ms.mSpringSettings.mDamping = 1.0f;

    if (std::fabs(targetVel) > 1e-3f) {
        BodyInterface& bi = m->system.GetBodyInterface();
        if (s->GetBody1()) bi.ActivateBody(s->GetBody1()->GetID());
        if (s->GetBody2()) bi.ActivateBody(s->GetBody2()->GetID());
        sp.holding = false;
        sp.holdTarget = s->GetCurrentPosition();
        sp.demandFrac = (throttleFrac >= 0.f) ? std::clamp(throttleFrac, 0.f, 1.f) : 1.f;
        ms.mMinForceLimit = -activeForce * sc;
        ms.mMaxForceLimit = activeForce * sc;
        s->SetMotorState(EMotorState::Velocity);
        s->SetTargetVelocity(targetVel * sc);
    } else {
        if (!wasServo || !sp.holding) {
            sp.holdTarget = s->GetCurrentPosition();
            sp.holding = true;
        }
        sp.demandFrac = (throttleFrac >= 0.f) ? std::clamp(throttleFrac, 0.f, 1.f) : 0.f;
        ms.mMinForceLimit = -holdForce * sc;
        ms.mMaxForceLimit = holdForce * sc;
        s->SetMotorState(EMotorState::Position);
        s->SetTargetPosition(sp.holdTarget);
    }
}

float PhysicsWorld::sliderPosition(ConstraintId c) const {
    if (c < 0 || c >= static_cast<int>(m->constraints.size()) || !m->constraints[c]) return 0.f;
    return static_cast<const SliderConstraint*>(m->constraints[c].GetPtr())->GetCurrentPosition();
}

PhysicsWorld::PistonId PhysicsWorld::addBurstPiston(ConstraintId slider, BodyId bodyA, BodyId bodyB, float stroke,
                                                    float fireSpeed, float fireForce, float retractSpeed,
                                                    float retractForce, float holdSecs, float cooldownSecs,
                                                    int botSlot, float airRate,
                                                    bool invertedThruster, V3 thrusterWorldPoint, V3 thrusterWorldAxis) {
    if (slider < 0 || slider >= static_cast<int>(m->constraints.size())) return -1;
    stroke = std::max(0.f, stroke);
    auto* s = static_cast<SliderConstraint*>(m->constraints[slider].GetPtr());
    Impl::BurstActuator bp;
    bp.constraint = slider;
    bp.bodyA = bodyA;
    bp.bodyB = bodyB;
    bp.target = stroke;
    bp.fireSpeed = std::clamp(fireSpeed, 0.1f, kMaxSliderVel);
    bp.fireLimit = std::clamp(fireForce, 0.f, kMaxSliderForce);
    bp.retractSpeed = std::clamp(retractSpeed, 0.1f, kMaxSliderVel);
    bp.retractLimit = std::clamp(retractForce, 0.f, kMaxSliderForce);
    bp.holdSecs = std::max(0.f, holdSecs);
    bp.cooldownSecs = std::max(0.f, cooldownSecs);
    bp.drainWindow = 0.25f;  // RA2 BurstPiston (0x448750) active draw timer = 0.25s
    bp.botSlot = botSlot;
    bp.powerRate = std::max(0.f, airRate);
    bp.isInvertedThruster = invertedThruster;
    if (invertedThruster) {
        // Retail RA2 BurstPiston::Fire (0x448750) pushes `shaft` along -prismaticAxis into the 0 stop when hi > lo,
        // transferring a reactionless thrust impulse directly into bodyA without extending the shaft.
        s->SetLimits(0.f, 0.f);
        s->SetMotorState(EMotorState::Off);
        if (bodyA != kInvalidBody) {
            BodyLockRead lock(m->system.GetBodyLockInterface(), BodyID(bodyA));
            if (lock.Succeeded()) {
                const Body& b = lock.GetBody();
                bp.localThrustPoint = Vec3(b.GetInverseCenterOfMassTransform() *
                                           RVec3(thrusterWorldPoint.x, thrusterWorldPoint.y, thrusterWorldPoint.z));
                Vec3 ax = toJ(thrusterWorldAxis);
                if (ax.LengthSq() > 1e-8f) ax = ax.Normalized();
                bp.localThrustDir = b.GetRotation().Conjugated() * (-ax);
            }
        }
    } else {
        s->SetLimits(0.f, stroke);
    }
    m->pistons.push_back(bp);
    return static_cast<PistonId>(m->pistons.size()) - 1;
}

void PhysicsWorld::triggerBurstPiston(PistonId id, bool fire) {
    if (id < 0 || id >= static_cast<int>(m->pistons.size())) return;
    Impl::BurstActuator& bp = m->pistons[id];
    if (!bp.disabled && fire && bp.state == BurstState::Idle && bp.cooldownTimer <= 0.f && m->botCanFireAir(bp.botSlot))
        bp.fireRequested = true;
}

PhysicsWorld::BurstState PhysicsWorld::burstPistonState(PistonId id) const {
    if (id < 0 || id >= static_cast<int>(m->pistons.size()) || m->pistons[id].disabled) return BurstState::Idle;
    return m->pistons[id].state;
}

bool PhysicsWorld::burstPistonReady(PistonId id) const {
    if (id < 0 || id >= static_cast<int>(m->pistons.size())) return false;
    const Impl::BurstActuator& bp = m->pistons[id];
    return !bp.disabled && bp.state == BurstState::Idle && bp.cooldownTimer <= 0.f && m->botCanFireAir(bp.botSlot);
}

namespace {
template <typename DriveFn, typename LockFn>
void stepBurstActuator(BodyInterface& bi, PhysicsWorld::BurstState& state, float& timer, bool& fireRequested,
                       bool& locked, float& cooldownTimer, float cooldownSecs, float& drainTimer, float drainWindow,
                       BodyId bodyA, BodyId bodyB, float target, float cur, float fireSpeed, float fireLimit,
                       float retractSpeed, float retractLimit, float holdSecs, float dt, float fireTol, float retractTol,
                       float latchTol, float minFireTime, float minRetractTime, float fireDenom, float retractDenom,
                       bool totalActiveWindow,
                       DriveFn&& drive, LockFn&& setLocked) {
    if (cooldownTimer > 0.f) cooldownTimer = std::max(0.f, cooldownTimer - dt);
    const bool wasIdle = (state == PhysicsWorld::BurstState::Idle);
    if (!wasIdle && drainTimer > 0.f) drainTimer = std::max(0.f, drainTimer - dt);
    auto driveHold = [&](float goal, float maxSpeed, float maxLim) {
        const float err = goal - cur;
        const float v = std::clamp(err * 30.f, -maxSpeed, maxSpeed);
        drive(v, maxLim);
    };
    auto wakeBoth = [&]() {
        if (bodyA != kInvalidBody) bi.ActivateBody(BodyID(bodyA));
        if (bodyB != kInvalidBody) bi.ActivateBody(BodyID(bodyB));
    };
    if (std::fabs(target) < 1e-3f) {
        if (latchTol > 0.f) {
            if (!locked) setLocked(true);
        } else {
            driveHold(0.f, retractSpeed, retractLimit);
        }
        return;
    }
    const float dir = target >= 0.f ? 1.f : -1.f;
    const float absTarget = std::fabs(target);
    if (state == PhysicsWorld::BurstState::Idle) {
        const float readyTol = (latchTol > 0.f) ? std::max(latchTol * 1.25f, 0.04f) : 0.f;
        const bool nearStart = (latchTol <= 0.f) || locked || (std::fabs(cur) <= readyTol);
        if (fireRequested && cooldownTimer <= 0.f && nearStart) {
            if (locked) setLocked(false);
            state = PhysicsWorld::BurstState::Firing;
            timer = 0.f;
            cooldownTimer = cooldownSecs;
            drainTimer = drainWindow;
            fireRequested = false;
            wakeBoth();
        } else {
            fireRequested = false;
            if (latchTol > 0.f) {
                const float relockTol = std::min(latchTol * 0.5f, 0.02f);
                if (locked) {
                    if (std::fabs(cur) <= latchTol) return;
                    setLocked(false);
                } else if (std::fabs(cur) <= relockTol) {
                    setLocked(true);
                    return;
                }
                wakeBoth();
                driveHold(0.f, retractSpeed, retractLimit);
                return;
            } else {
                driveHold(0.f, retractSpeed, retractLimit);
                return;
            }
        }
    }
    if (locked) setLocked(false);
    if (state == PhysicsWorld::BurstState::Firing) {
        timer += dt;
        fireRequested = false;
        wakeBoth();
        const float rem = (target - cur) * dir;
        drive(dir * fireSpeed, fireLimit);
        if (totalActiveWindow) {
            // Retail BurstMotor (0x00446810 / 0x00446670): 0.60s timer runs from trigger across swing + hold.
            if (timer >= holdSecs) {
                state = PhysicsWorld::BurstState::Retracting;
                timer = 0.f;
            } else if (rem <= fireTol) {
                state = PhysicsWorld::BurstState::Holding;
                // Keep cumulative `timer` so total active extend+hold equals `holdSecs`.
            }
        } else {
            const float maxFireTime = std::max(minFireTime, (absTarget / std::max(fireSpeed, fireDenom)) * 3.0f);
            if (rem <= fireTol || timer >= maxFireTime) {
                state = PhysicsWorld::BurstState::Holding;
                timer = 0.f;
            }
        }
    } else if (state == PhysicsWorld::BurstState::Holding) {
        timer += dt;
        fireRequested = false;
        wakeBoth();
        driveHold(target, retractSpeed, retractLimit);
        if (timer >= holdSecs) {
            state = PhysicsWorld::BurstState::Retracting;
            timer = 0.f;
        }
    } else if (state == PhysicsWorld::BurstState::Retracting) {
        timer += dt;
        fireRequested = false;
        wakeBoth();
        driveHold(0.f, retractSpeed, retractLimit);
        const float doneTol = latchTol > 0.f ? std::min(retractTol, std::min(latchTol * 0.5f, 0.02f)) : retractTol;
        const float maxRetractTime = std::max(minRetractTime, (absTarget / std::max(retractSpeed, retractDenom)) * 3.0f);
        if ((std::fabs(cur) <= doneTol && timer >= 0.05f) || timer >= maxRetractTime) {
            state = PhysicsWorld::BurstState::Idle;
            timer = 0.f;
            if (latchTol > 0.f && std::fabs(cur) <= latchTol) setLocked(true);
        }
    }
}
}  // namespace

void PhysicsWorld::Impl::stepPowerPools() {
    if (botPowers.empty()) return;
    for (BotPowerPool& p : botPowers) {
        p.elecDemand = p.extraElecDemand;
        p.airDemand = p.extraAirDemand;
    }
    auto addElec = [&](int slot, float d) {
        if (slot >= 0 && slot < static_cast<int>(botPowers.size()) && botPowers[slot].configured)
            botPowers[slot].elecDemand += d;
    };
    auto addAir = [&](int slot, float d) {
        if (slot >= 0 && slot < static_cast<int>(botPowers.size()) && botPowers[slot].configured)
            botPowers[slot].airDemand += d;
    };
    auto isBurstDraining = [](const BurstActuator& b) {
        return b.powerRate > 0.f &&
               (b.drainTimer > 0.f || (b.state == BurstState::Idle && b.fireRequested && b.cooldownTimer <= 0.f));
    };
    for (const HovercraftActuator& h : hovercrafts) {
        if (!h.disabled && h.botSlot >= 0 && h.airRate > 0.f && botCanFireAir(h.botSlot)) {
            const float th = 0.25f + 0.75f * std::clamp(std::max(std::fabs(h.fwd), std::fabs(h.turn)), 0.f, 1.f);
            addAir(h.botSlot, h.airRate * th);
        }
    }
    for (const MagnetActuator& mg : magnets) {
        if (!mg.disabled && mg.botSlot >= 0 && mg.elecRate > 0.f && std::fabs(mg.strength) > 0.01f) {
            addElec(mg.botSlot, mg.elecRate * std::clamp(std::fabs(mg.strength), 0.f, 1.f));
        }
    }
    for (const MagicWheel& w : wheels) {
        if (!w.disabled && w.botSlot >= 0 && w.elecRate > 0.f && (std::fabs(w.drive) > 1e-3f || std::fabs(w.spin) > 1e-3f)) {
            const float th = (std::fabs(w.spin) > 1e-3f) ? std::clamp(std::fabs(w.spin), 0.f, 1.f) : 1.f;
            addElec(w.botSlot, w.elecRate * th);
        }
    }
    for (const PoweredJoint& hp : hingePowers) {
        if (!hp.disabled && hp.botSlot >= 0 && hp.rate > 0.f && hp.demandFrac > 0.f) addElec(hp.botSlot, hp.rate * hp.demandFrac);
    }
    for (const BurstActuator& bm : bursts) {
        if (!bm.disabled && bm.botSlot >= 0 && isBurstDraining(bm)) addElec(bm.botSlot, bm.powerRate);
    }
    for (const PoweredJoint& sp : sliderPowers) {
        if (!sp.disabled && sp.botSlot >= 0 && sp.rate > 0.f && sp.demandFrac > 0.f) addAir(sp.botSlot, sp.rate * sp.demandFrac);
    }
    for (const BurstActuator& bp : pistons) {
        if (!bp.disabled && bp.botSlot >= 0 && isBurstDraining(bp)) addAir(bp.botSlot, bp.powerRate);
    }
    auto stepExpPool = [&](bool hasSrc, float& charge, float maxCharge, float maxOut, float supplyHpScale, float demand,
                           float& scale, float minEffFloor) {
        if (!hasSrc || maxCharge <= 0.f || maxOut <= 0.f || charge <= 0.f) {
            if (charge < 0.f) charge = 0.f;
            scale = 0.f;
            return;
        }
        const float frac = std::clamp(charge / maxCharge, 0.f, 1.f);
        const float liveOut = maxOut * frac * supplyHpScale;
        if (demand > 0.f) {
            const float draw = std::min(demand, liveOut);
            charge = std::max(0.f, charge - draw * kStep);
            if (charge <= 1e-9f * maxCharge) charge = 0.f;
            scale = (charge > 0.f && liveOut > 0.f) ? std::clamp(liveOut / demand, minEffFloor, 1.f) : 0.f;
        } else {
            scale = 1.f;
        }
    };
    for (BotPowerPool& p : botPowers) {
        if (!p.configured) continue;
        // RA2 Robot::Update (0x4dc3f0): Battery and AirTank both decay exponentially via charge * (maxOut / maxCharge);
        // electricity efficiency floors at 0.25 while battery charge remains, whereas air efficiency scales down to 0.0.
        stepExpPool(p.hasBattery, p.elecCharge, p.elecMaxCharge, p.elecMaxOut, p.elecSupplyHpScale, p.elecDemand, p.elecScale, 0.25f);
        stepExpPool(p.hasAirTank, p.airCharge, p.airMaxCharge, p.airMaxOut, p.airSupplyHpScale, p.airDemand, p.airScale, 0.f);
    }
    for (size_t c = 0; c < hingePowers.size() && c < constraints.size(); ++c) {
        const PoweredJoint& hp = hingePowers[c];
        if (hp.disabled || hp.managedByBurst || !constraints[c]) continue;
        const bool hasPower = (hp.botSlot >= 0 && hp.rate > 0.f);
        const bool isLimitedMotor = hp.isLimited;
        if (!hasPower && !isLimitedMotor) continue;
        const float elecSc = hasPower ? botElecScale(hp.botSlot) : 1.f;
        const float sc = elecSc * hp.hpScale;
        auto* h = static_cast<HingeConstraint*>(constraints[c].GetPtr());
        if (hp.isServo && hp.holding) {
            MotorSettings& ms = h->GetMotorSettings();
            ms.mMinTorqueLimit = -hp.holdLimit * sc;
            ms.mMaxTorqueLimit = hp.holdLimit * sc;
            h->SetMotorState(EMotorState::Position);
            h->SetTargetAngle(hp.holdTarget);
        } else {
            applyHingeMotorCmd(h, hp, elecSc, hp.hpScale);
        }
    }
    for (size_t c = 0; c < sliderPowers.size() && c < constraints.size(); ++c) {
        const PoweredJoint& sp = sliderPowers[c];
        if (sp.disabled || !constraints[c] || sp.botSlot < 0 || sp.rate <= 0.f) continue;
        const float sc = botAirScale(sp.botSlot) * sp.hpScale;
        auto* s = static_cast<SliderConstraint*>(constraints[c].GetPtr());
        MotorSettings& ms = s->GetMotorSettings();
        if (sp.isServo && sp.holding) {
            ms.mMinForceLimit = -sp.holdLimit * sc;
            ms.mMaxForceLimit = sp.holdLimit * sc;
            s->SetMotorState(EMotorState::Position);
            s->SetTargetPosition(sp.holdTarget);
        } else {
            ms.mMinForceLimit = -sp.cmdLimit * sc;
            ms.mMaxForceLimit = sp.cmdLimit * sc;
            s->SetTargetVelocity(sp.cmdVel * sc);
        }
    }
}

void PhysicsWorld::Impl::stepFlatDrag() {
    motionQualityFlips.clear();
    // Hysteresis thresholds for adaptive LinearCast CCD:
    //   promote at >= 12.0 m/s (5.0 cm per 240 Hz step)
    //   demote  at <   9.0 m/s (3.75 cm per 240 Hz step)
    // Normal driving (< 12 m/s) cannot tunnel thin walls at 240 Hz, while fast launches/impacts
    // still get full LinearCast CCD.
    constexpr float kPromoteCcdSq = 12.0f * 12.0f;
    constexpr float kDemoteCcdSq = 9.0f * 9.0f;
    for (size_t i = 0; i < flatDragBodies.size(); ) {
        const BodyID bid = flatDragBodies[i];
        BodyLockWrite lock(system.GetBodyLockInterface(), bid);
        if (!lock.Succeeded()) {
            flatDragBodies[i] = flatDragBodies.back();
            flatDragBodies.pop_back();
            botMassDirty = true;
            continue;
        }
        Body& b = lock.GetBody();
        if (b.IsActive() && b.IsDynamic()) {
            MotionProperties* mp = b.GetMotionProperties();
            const Vec3 lv = mp->GetLinearVelocity();
            const Vec3 av = mp->GetAngularVelocity();
            const float invM = mp->GetInverseMass();
            if (invM > 0.f) {
                // Stock RA2 DragAction (FUN_004ac2e0 -> FUN_0052d140(0.1f, 0.3f) -> 0x0052D200): F_drag = -0.1 * v.
                const float kLin = std::min(0.1f, 0.5f / std::max(invM * kStep, 1e-6f));
                b.AddForce(-kLin * lv);
            }
            const Vec3 invI = mp->GetInverseInertiaDiagonal();
            const float invImax = std::max({invI.GetX(), invI.GetY(), invI.GetZ()});
            if (invImax > 0.f) {
                // Stock RA2 DragAction angular term: tau_drag = -0.3 * omega (flat torque, independent of inertia).
                const float kAng = std::min(0.3f, 0.5f / std::max(invImax * kStep, 1e-6f));
                b.AddTorque(-kAng * av);
            }
            const float spdSq = lv.LengthSq();
            const EMotionQuality curQ = mp->GetMotionQuality();
            if (curQ == EMotionQuality::Discrete && spdSq >= kPromoteCcdSq) {
                motionQualityFlips.emplace_back(bid, EMotionQuality::LinearCast);
            } else if (curQ == EMotionQuality::LinearCast && spdSq < kDemoteCcdSq) {
                motionQualityFlips.emplace_back(bid, EMotionQuality::Discrete);
            }
        }
        ++i;
    }
    // Apply MotionQuality flips strictly outside every BodyLockWrite to avoid self-deadlock
    // (BodyInterface::SetMotionQuality acquires its own BodyLockWrite).
    if (!motionQualityFlips.empty()) {
        BodyInterface& bi = system.GetBodyInterface();
        for (const auto& flip : motionQualityFlips) {
            bi.SetMotionQuality(flip.first, flip.second);
        }
    }
}

void PhysicsWorld::Impl::stepBurstMotors() {
    BodyInterface& bi = system.GetBodyInterface();
    for (BurstActuator& bm : bursts) {
        if (bm.disabled || bm.constraint < 0 || bm.constraint >= static_cast<int>(constraints.size()) || !constraints[bm.constraint]) continue;
        auto* h = static_cast<HingeConstraint*>(constraints[bm.constraint].GetPtr());
        const float cur = h->GetCurrentAngle();
        auto setMotorLock = [&](bool lock) {
            if (lock) {
                h->SetLimits(0.f, 0.f);
                h->SetMotorState(EMotorState::Off);
            } else {
                h->SetLimits(std::min(0.f, bm.target), std::max(0.f, bm.target));
            }
            h->ResetWarmStart();
            bm.locked = lock;
        };
        if (bm.fireLimit <= 0.f && bm.retractLimit <= 0.f) {
            if (bm.locked && bm.fireRequested && std::fabs(bm.target) >= 1e-3f) {
                setMotorLock(false);
                if (bm.bodyA != kInvalidBody) bi.ActivateBody(BodyID(bm.bodyA));
                if (bm.bodyB != kInvalidBody) bi.ActivateBody(BodyID(bm.bodyB));
            }
            bm.fireRequested = false;
            bm.state = BurstState::Idle;
            h->SetMotorState(EMotorState::Off);
            continue;
        }
        const float latchTol = std::clamp(std::fabs(bm.target) * 0.05f, 0.02f, 0.06f);
        const float fireScale = (bm.botSlot >= 0 && bm.powerRate > 0.f) ? botElecScale(bm.botSlot) : 1.f;
        const float rawBatScale = (bm.botSlot >= 0 && bm.powerRate > 0.f) ? botLiveOutRatio(bm.botSlot, bm.powerRate) : 1.f;
        // Never allow retract torque to spike back to 1.0 when the 0.6s fire drainTimer ends while battery is weak.
        const float retractScale = std::min(fireScale, rawBatScale);
        if (bm.state == BurstState::Idle) {
            if (bm.locked || std::fabs(cur) <= latchTol || rawBatScale >= 0.45f) bm.lifeless = false;
            else if (retractScale <= 0.06f) bm.lifeless = true;
        } else if (bm.state == BurstState::Firing) {
            bm.lifeless = false;
        } else if (bm.state == BurstState::Retracting) {
            if (retractScale <= 0.06f) {
                bm.lifeless = true;
            } else if (rawBatScale < 0.35f && bm.timer >= 0.40f) {
                bm.retractCheckT += kStep;
                if (bm.retractCheckT >= 0.40f) {
                    if (std::fabs(cur) > latchTol && std::fabs(cur) >= bm.retractBestAbs - 0.04f) bm.lifeless = true;
                    bm.retractBestAbs = std::min(bm.retractBestAbs, std::fabs(cur));
                    bm.retractCheckT = 0.f;
                }
            }
        }
        if (bm.state == BurstState::Idle && bm.lifeless) {
            bm.fireRequested = false;
            h->SetMotorState(EMotorState::Off);
            continue;
        }
        if (bm.state == BurstState::Retracting && bm.lifeless) {
            bm.state = BurstState::Idle;
            bm.timer = 0.f;
            if (bm.locked) setMotorLock(false);
            h->SetMotorState(EMotorState::Off);
            continue;
        }
        const BurstState prevState = bm.state;
        const float fSc = fireScale * bm.hpScale;
        const float rSc = retractScale * bm.hpScale;
        stepBurstActuator(
            bi, bm.state, bm.timer, bm.fireRequested, bm.locked, bm.cooldownTimer, bm.cooldownSecs, bm.drainTimer,
            bm.drainWindow, bm.bodyA, bm.bodyB, bm.target, cur, bm.fireSpeed * fSc,
            bm.fireLimit * fSc, bm.retractSpeed * rSc, bm.retractLimit * rSc,
            bm.holdSecs, kStep, 0.05f, 0.06f, latchTol, 0.45f, 3.0f, 1.0f, 0.5f,
            true,
            [&](float w, float maxTorque) {
                if (bm.lifeless || maxTorque <= 0.f) {
                    h->SetMotorState(EMotorState::Off);
                    return;
                }
                MotorSettings& ms = h->GetMotorSettings();
                ms.mMinTorqueLimit = -maxTorque;
                ms.mMaxTorqueLimit = maxTorque;
                h->SetMotorState(EMotorState::Velocity);
                h->SetTargetAngularVelocity(w);
            },
            setMotorLock);
        if (prevState != BurstState::Retracting && bm.state == BurstState::Retracting) {
            bm.retractCheckT = 0.f;
            bm.retractBestAbs = std::fabs(h->GetCurrentAngle());
        } else if (prevState == BurstState::Retracting && bm.state == BurstState::Idle && !bm.locked &&
                   std::fabs(h->GetCurrentAngle()) > latchTol && rawBatScale < 0.40f) {
            bm.lifeless = true;
            h->SetMotorState(EMotorState::Off);
        }
    }
}

void PhysicsWorld::Impl::stepBurstPistons() {
    BodyInterface& bi = system.GetBodyInterface();
    const BodyLockInterface& bli = system.GetBodyLockInterface();
    for (BurstActuator& bp : pistons) {
        if (bp.disabled || bp.constraint < 0 || bp.constraint >= static_cast<int>(constraints.size()) || !constraints[bp.constraint]) continue;
        auto* s = static_cast<SliderConstraint*>(constraints[bp.constraint].GetPtr());
        if (bp.state == BurstState::Idle && bp.fireRequested && !botCanFireAir(bp.botSlot)) bp.fireRequested = false;
        const float aScale = ((bp.botSlot >= 0 && bp.powerRate > 0.f) ? botAirScale(bp.botSlot) : 1.f) * bp.hpScale;
        if (bp.isInvertedThruster) {
            if (bp.cooldownTimer > 0.f) bp.cooldownTimer = std::max(0.f, bp.cooldownTimer - kStep);
            if (bp.state != BurstState::Idle && bp.drainTimer > 0.f) bp.drainTimer = std::max(0.f, bp.drainTimer - kStep);
            if (bp.state == BurstState::Idle) {
                if (bp.fireRequested && bp.cooldownTimer <= 0.f) {
                    bp.state = BurstState::Firing;
                    bp.timer = 0.f;
                    bp.cooldownTimer = bp.cooldownSecs;
                    bp.drainTimer = bp.drainWindow;
                    if (bp.bodyA != kInvalidBody) bi.ActivateBody(BodyID(bp.bodyA));
                    if (bp.bodyB != kInvalidBody) bi.ActivateBody(BodyID(bp.bodyB));
                }
                bp.fireRequested = false;
            } else if (bp.state == BurstState::Firing) {
                bp.timer += kStep;
                bp.fireRequested = false;
                if (bp.bodyA != kInvalidBody && bp.localThrustDir.LengthSq() > 1e-8f) {
                    const BodyID aid(bp.bodyA);
                    RMat44 comTm = RMat44::sIdentity();
                    Quat rot = Quat::sIdentity();
                    bool ok = false;
                    {
                        BodyLockRead lock(bli, aid);
                        if (lock.Succeeded() && lock.GetBody().IsDynamic()) {
                            comTm = lock.GetBody().GetCenterOfMassTransform();
                            rot = lock.GetBody().GetRotation();
                            ok = true;
                        }
                    }
                    if (ok) {
                        const RVec3 worldPt = comTm * bp.localThrustPoint;
                        const Vec3 worldDir = rot * bp.localThrustDir;
                        bi.ActivateBody(aid);
                        bi.AddForce(aid, worldDir * (bp.fireLimit * aScale), worldPt);
                    }
                }
                if (bp.timer >= bp.drainWindow) {
                    bp.state = BurstState::Idle;
                    bp.timer = 0.f;
                }
            } else {
                bp.state = BurstState::Idle;
                bp.timer = 0.f;
                bp.fireRequested = false;
            }
            continue;
        }
        stepBurstActuator(
            bi, bp.state, bp.timer, bp.fireRequested, bp.locked, bp.cooldownTimer, bp.cooldownSecs, bp.drainTimer,
            bp.drainWindow, bp.bodyA, bp.bodyB, bp.target, s->GetCurrentPosition(), bp.fireSpeed * aScale,
            bp.fireLimit * aScale, bp.retractSpeed * bp.hpScale, bp.retractLimit * bp.hpScale, bp.holdSecs, kStep, 0.015f, 0.015f, 0.f, 0.35f,
            2.0f, 0.5f, 0.25f,
            false,
            [&](float v, float maxForce) {
                MotorSettings& ms = s->GetMotorSettings();
                ms.mMinForceLimit = -maxForce;
                ms.mMaxForceLimit = maxForce;
                s->SetMotorState(EMotorState::Velocity);
                s->SetTargetVelocity(v);
            },
            [](bool) {});
    }
}

void PhysicsWorld::Impl::stepAngularDashpots() {
    if (angularDashpots.empty()) return;
    const BodyLockInterface& bli = system.GetBodyLockInterface();
    BodyInterface& bi = system.GetBodyInterface();
    for (const AngularDashpot& dp : angularDashpots) {
        if (dp.body == kInvalidBody) continue;
        const BodyID bid(dp.body);
        Quat q = Quat::sIdentity();
        Vec3 w = Vec3::sZero();
        Mat44 invI = Mat44::sIdentity();
        bool dynamicOk = false;
        {
            BodyLockRead lock(bli, bid);
            if (lock.Succeeded() && lock.GetBody().IsDynamic()) {
                const Body& b = lock.GetBody();
                q = b.GetRotation();
                w = b.GetAngularVelocity();
                invI = b.GetInverseInertia();
                dynamicOk = true;
            }
        }
        if (!dynamicOk) continue;

        Quat qRel = (q * dp.restRot.Conjugated()).Normalized();
        if (qRel.GetW() < 0.f) qRel = -qRel;

        const Vec3 up = qRel.RotateAxisY();
        const Vec3 tiltCross = up.Cross(Vec3::sAxisY());
        const float sinA = std::clamp(tiltCross.Length(), 0.f, 1.f);
        const float cosA = std::clamp(up.GetY(), -1.f, 1.f);
        const float tiltAngle = std::atan2(sinA, cosA);
        const Vec3 tiltRestoreDir = (sinA > 1e-6f) ? (tiltCross / sinA) : Vec3::sZero();

        const Quat qSwing = Quat::sFromTo(Vec3::sAxisY(), up);
        Quat qTwist = (qSwing.Conjugated() * qRel).Normalized();
        if (qTwist.GetW() < 0.f) qTwist = -qTwist;
        const float yawErr = 2.f * std::atan2(qTwist.GetY(), std::max(1e-6f, qTwist.GetW()));

        const float invIx = invI(0, 0), invIy = invI(1, 1), invIz = invI(2, 2);
        const float Ixz = (invIx + invIz > 1e-8f) ? (2.f / (invIx + invIz)) : 10000.f;
        const float Iy = (invIy > 1e-8f) ? (1.f / invIy) : (2.f * Ixz);

        float stiffEff = dp.stiffness;
        if (dp.maxTiltRad < 1.2f) {
            const float softStart = dp.maxTiltRad * 0.60f;
            if (tiltAngle > softStart) {
                const float over = (tiltAngle - softStart) / std::max(0.04f, dp.maxTiltRad - softStart);
                stiffEff *= (1.f + 16.f * over * over);
            }
        }

        const float cTilt = 2.f * dp.dampingRatio * std::sqrt(std::max(1.f, dp.stiffness * Ixz));
        const float kYaw = dp.yawStiffness > 0.f ? dp.yawStiffness : (dp.stiffness * 2.0f);
        const float cYaw = 2.f * dp.dampingRatio * std::sqrt(std::max(1.f, kYaw * Iy));

        const Vec3 wTilt(w.GetX(), 0.f, w.GetZ());
        const Vec3 torqueTilt = tiltRestoreDir * (stiffEff * tiltAngle) - wTilt * cTilt;
        const float torqueYaw = -kYaw * yawErr - cYaw * w.GetY();
        Vec3 totalTorque = torqueTilt + Vec3(0.f, torqueYaw, 0.f);
        const float tMag = totalTorque.Length();
        if (tMag > 6e6f) totalTorque *= (6e6f / tMag);
        bi.AddTorque(bid, totalTorque);
    }
}

void PhysicsWorld::Impl::stepDebrisGrace() {
    if (debrisGrace.empty()) return;
    const BodyLockInterface& bli = system.GetBodyLockInterface();
    BodyInterface& bi = system.GetBodyInterface();
    for (size_t i = 0; i < debrisGrace.size();) {
        debrisGrace[i].timer -= kStep;
        if (debrisGrace[i].timer <= 0.f) {
            const BodyID bid(debrisGrace[i].body);
            bool cleared = false;
            {
                BodyLockWrite lock(bli, bid);
                if (lock.Succeeded()) {
                    lock.GetBody().SetCollisionGroup(CollisionGroup());
                    cleared = true;
                }
            }
            if (cleared) bi.ActivateBody(bid);
            debrisGrace[i] = debrisGrace.back();
            debrisGrace.pop_back();
        } else {
            ++i;
        }
    }
}

void PhysicsWorld::wake(BodyId id) { m->system.GetBodyInterface().ActivateBody(BodyID(id)); }

bool PhysicsWorld::isSleeping(BodyId id) const {
    if (id == kInvalidBody) return true;
    const BodyInterface& bi = m->system.GetBodyInterface();
    return !bi.IsActive(BodyID(id));
}

V3 PhysicsWorld::origin(BodyId id) const {
    return fromJ(Vec3(m->system.GetBodyInterface().GetPosition(BodyID(id))));
}

void PhysicsWorld::massInfo(BodyId id, float& mass, V3& comLocal) const {
    BodyLockRead lock(m->system.GetBodyLockInterface(), BodyID(id));
    mass = 0.f;
    comLocal = {};
    if (!lock.Succeeded()) return;
    const Body& b = lock.GetBody();
    if (!b.IsDynamic()) return;
    mass = 1.f / b.GetMotionProperties()->GetInverseMass();
    comLocal = fromJ(b.GetShape()->GetCenterOfMass());
}

V3 PhysicsWorld::position(BodyId id) const {
    return fromJ(Vec3(m->system.GetBodyInterface().GetCenterOfMassPosition(BodyID(id))));
}

Quat4 PhysicsWorld::orientation(BodyId id) const {
    Quat q = m->system.GetBodyInterface().GetRotation(BodyID(id));
    return Quat4{q.GetX(), q.GetY(), q.GetZ(), q.GetW()};
}

V3 PhysicsWorld::linearVelocity(BodyId id) const {
    return fromJ(m->system.GetBodyInterface().GetLinearVelocity(BodyID(id)));
}

V3 PhysicsWorld::angularVelocity(BodyId id) const {
    return fromJ(m->system.GetBodyInterface().GetAngularVelocity(BodyID(id)));
}

void PhysicsWorld::setLinearVelocity(BodyId id, V3 v) {
    if (id != kInvalidBody) m->system.GetBodyInterface().SetLinearVelocity(BodyID(id), toJ(v));
}

void PhysicsWorld::setAngularVelocity(BodyId id, V3 w) {
    if (id != kInvalidBody) m->system.GetBodyInterface().SetAngularVelocity(BodyID(id), toJ(w));
}

float PhysicsWorld::ra2Mass(BodyId id) const {
    if (id == kInvalidBody) return 0.f;
    const uint32_t idx = BodyID(id).GetIndex();
    return idx < m->bodyMeta.size() ? m->bodyMeta[idx].ra2Mass : 0.f;
}

void PhysicsWorld::Impl::flushStepImpacts() {
    const int nShards = std::min(numImpactShards.load(std::memory_order_acquire), kMaxImpactShards);
    bool anyRaw = !stepRawImpacts.empty();
    for (int s = 0; s < nShards; ++s) {
        if (!impactShards[s].items.empty()) { anyRaw = true; break; }
    }
    if (!anyRaw) return;
    for (int s = 0; s < nShards; ++s) {
        auto& shard = impactShards[s].items;
        if (!shard.empty()) {
            stepRawImpacts.insert(stepRawImpacts.end(), shard.begin(), shard.end());
            shard.clear();
        }
    }

    if (impactCooldownOverrideSteps > 0) {
        pairImpactScratch.clear();
        pairImpactScratch.reserve(stepRawImpacts.size());
        for (const RawImpact& raw : stepRawImpacts) {
            const ImpactEvent& ev = raw.ev;
            const std::uint64_t lo = std::min<std::uint64_t>(ev.bodyA, ev.bodyB);
            const std::uint64_t hi = std::max<std::uint64_t>(ev.bodyA, ev.bodyB);
            pairImpactScratch.emplace_back((lo << 32) | hi, raw);
        }
        stepRawImpacts.clear();
        std::sort(pairImpactScratch.begin(), pairImpactScratch.end(), [](const auto& a, const auto& b) {
            return a.first < b.first;
        });
        size_t outN = 0;
        for (size_t i = 0; i < pairImpactScratch.size(); ++i) {
            if (outN == 0 || pairImpactScratch[i].first != pairImpactScratch[outN - 1].first) {
                if (outN != i) pairImpactScratch[outN] = pairImpactScratch[i];
                ++outN;
            } else {
                RawImpact& best = pairImpactScratch[outN - 1].second;
                const RawImpact& raw = pairImpactScratch[i].second;
                best.freqA = std::max(best.freqA, raw.freqA);
                best.freqB = std::max(best.freqB, raw.freqB);
                bool replace = false;
                if (raw.hasWeapon && !best.hasWeapon) {
                    replace = (raw.ev.closingSpeed >= best.ev.closingSpeed * 0.5f || raw.ev.closingSpeed >= 2.0f);
                } else if (raw.hasWeapon == best.hasWeapon) {
                    replace = (raw.ev.closingSpeed > best.ev.closingSpeed);
                }
                if (replace) {
                    best.ev = raw.ev;
                    best.hasWeapon = raw.hasWeapon;
                }
            }
        }
        pairImpactScratch.resize(outN);
        const std::uint64_t cd = static_cast<std::uint64_t>(impactCooldownOverrideSteps);
        for (const auto& kv : pairImpactScratch) {
            const std::uint64_t pairKey = kv.first;
            auto lit = lastImpactStep.find(pairKey);
            if (lit != lastImpactStep.end() && (steps - lit->second) < cd) continue;
            lastImpactStep[pairKey] = steps;
            ImpactEvent outEv = kv.second.ev;
            outEv.step = steps;
            outEv.unidirectional = false;
            emittedImpacts.push_back(outEv);
            if (prof.enabled) ++prof.cEmitted;
        }
    } else {
        // Retail 0x0052d4f0 / 0x00414d80: per-component asymmetric 1/freq cooldown, no whole-body collapse.
        auto makeSubKey = [](BodyId body, int comp) -> std::uint64_t {
            return (static_cast<std::uint64_t>(body) << 32) |
                   static_cast<std::uint32_t>(comp >= 0 ? comp : 0xFFFFFFFFu);
        };
        compPairScratch.clear();
        compPairScratch.reserve(stepRawImpacts.size());
        for (const RawImpact& raw : stepRawImpacts) {
            const std::uint64_t kA = makeSubKey(raw.ev.bodyA, raw.ev.compA);
            const std::uint64_t kB = makeSubKey(raw.ev.bodyB, raw.ev.compB);
            const CompPairKey pk{std::min(kA, kB), std::max(kA, kB)};
            compPairScratch.push_back({pk, raw});
        }
        stepRawImpacts.clear();

        std::sort(compPairScratch.begin(), compPairScratch.end(), [](const CompPairEntry& a, const CompPairEntry& b) {
            if (!(a.key == b.key)) return a.key < b.key;
            return a.raw.ev.closingSpeed > b.raw.ev.closingSpeed;
        });
        size_t outN = 0;
        for (size_t i = 0; i < compPairScratch.size(); ++i) {
            if (outN == 0 || !(compPairScratch[i].key == compPairScratch[outN - 1].key)) {
                if (outN != i) compPairScratch[outN] = compPairScratch[i];
                ++outN;
            }
        }
        compPairScratch.resize(outN);
        std::sort(compPairScratch.begin(), compPairScratch.end(), [](const CompPairEntry& a, const CompPairEntry& b) {
            if (a.raw.ev.closingSpeed != b.raw.ev.closingSpeed)
                return a.raw.ev.closingSpeed > b.raw.ev.closingSpeed;
            return a.key < b.key;
        });

        // Retail 0x0052d4f0 OR-gate + 0x0045ad10 bidirectional dispatch:
        // If either sub-shape's 1/freq timer is ready, consume ONLY one timer and fire BOTH directions.
        biteCastSeenScratch.clear();
        int biteCastsThisStep = 0;
        constexpr int kMaxBiteCastsPerStep = 8;

        constexpr std::uint64_t kPairDebounceSteps = 4u;  // 16.7 ms (1 retail Havok tick)
        for (const CompPairEntry& entry : compPairScratch) {
            const RawImpact& raw = entry.raw;
            const ImpactEvent& ev = raw.ev;
            const std::uint64_t subA = makeSubKey(ev.bodyA, ev.compA);
            const std::uint64_t subB = makeSubKey(ev.bodyB, ev.compB);
            // Static arena bodies are shared across all bots: mix target key so Bot 0 never locks out Bot 1.
            const std::uint64_t timerKeyA = ev.staticA ? (subA ^ (subB * 0x9e3779b97f4a7c15ULL)) : subA;
            const std::uint64_t timerKeyB = ev.staticB ? (subB ^ (subA * 0x9e3779b97f4a7c15ULL)) : subB;
            const std::uint64_t pairHash = entry.key.lo ^ (entry.key.hi * 0x9e3779b97f4a7c15ULL);

            const std::uint64_t cdA = std::max<std::uint64_t>(4u, static_cast<std::uint64_t>(
                std::lround(static_cast<double>(kStepHz) / static_cast<double>(std::max(0.5f, raw.freqA)))));
            const std::uint64_t cdB = std::max<std::uint64_t>(4u, static_cast<std::uint64_t>(
                std::lround(static_cast<double>(kStepHz) / static_cast<double>(std::max(0.5f, raw.freqB)))));

            const float maxDmgAB = estMaxContactDmg(ev.isCannonBallA, ev.botA, ev.arenaDamageScaleA,
                                                    raw.dmgScaleA, raw.piercingA, raw.concussionA, raw.dmgScaleB,
                                                    ev.closingSpeed, ev.impulseJ);
            const float maxDmgBA = estMaxContactDmg(ev.isCannonBallB, ev.botB, ev.arenaDamageScaleB,
                                                    raw.dmgScaleB, raw.piercingB, raw.concussionB, raw.dmgScaleA,
                                                    ev.closingSpeed, ev.impulseJ);
            const bool damagePossible = (maxDmgAB < 0.f || maxDmgAB >= 10.0f) ||
                                          (maxDmgBA < 0.f || maxDmgBA >= 10.0f);

            if (!damagePossible) {
                const bool wantArenaFxA = (ev.botA < 0 && ev.arenaDamageScaleA >= 0.f &&
                                           (maxDmgAB > 0.5f || (ev.arenaDamageScaleA == 0.f && ev.closingSpeed >= 1.2f)));
                const bool wantArenaFxB = (ev.botB < 0 && ev.arenaDamageScaleB >= 0.f &&
                                           (maxDmgBA > 0.5f || (ev.arenaDamageScaleB == 0.f && ev.closingSpeed >= 1.2f)));
                const bool wantBumpFx = (ev.closingSpeed >= 2.5f) || wantArenaFxA || wantArenaFxB;
                if (!wantBumpFx) continue;
                auto bit = lastBumpStep.find(pairHash);
                if (bit != lastBumpStep.end() && (steps - bit->second) < 24u) continue;
                lastBumpStep[pairHash] = steps;
                ImpactEvent outEv = ev;
                outEv.step = steps;
                outEv.unidirectional = false;
                emittedImpacts.push_back(outEv);
            if (prof.enabled) ++prof.cEmitted;
                continue;
            }

            // Debounce identical component pairs for 1 Havok tick so Jolt's 240 Hz step doesn't fire both A & B 4 ms apart.
            auto pit = lastCompPairStep.find(pairHash);
            if (pit != lastCompPairStep.end() && (steps - pit->second) < kPairDebounceSteps) continue;

            auto litA = lastSubShapeImpactStep.find(timerKeyA);
            auto litB = lastSubShapeImpactStep.find(timerKeyB);
            const bool readyA = (litA == lastSubShapeImpactStep.end()) || (steps - litA->second) >= cdA;
            const bool readyB = (litB == lastSubShapeImpactStep.end()) || (steps - litB->second) >= cdB;
            if (!readyA && !readyB) continue;

            if (readyA && (!readyB || raw.freqA >= raw.freqB)) {
                lastSubShapeImpactStep[timerKeyA] = steps;
            } else {
                lastSubShapeImpactStep[timerKeyB] = steps;
            }
            lastCompPairStep[pairHash] = steps;
            ImpactEvent outEv = ev;
            outEv.step = steps;
            outEv.unidirectional = false;
            emittedImpacts.push_back(outEv);
            if (prof.enabled) ++prof.cEmitted;

            // Virtual 60 Hz Bite (default RA2 parity): cast the colliding weapon sub-shape forward along the
            // contact normal by the extra distance a 60 Hz discrete Havok step would travel (capped at 22 cm),
            // letting fast strikes chew through thin skirts into recessed external parts while keeping
            // 240 Hz LinearCast CCD stability and skipping internal components and the chassis (comp == 0).
            auto emitVirtualBite = [&](BodyId atkBody, int atkSubIdx, int atkBot, int atkComp,
                                       int tgtBot, BodyId primaryTgtBody, int primaryTgtComp,
                                       V3 normalAtkToTgt, float closingSpeed, float impulseJ,
                                       bool isCannonBallAtk, float dmgScaleAtk,
                                       float piercingAtk, float concussionAtk) {
                constexpr float kExtra60HzDt = (1.0f / 60.0f) - kStep;  // 0.0125 s
                constexpr float kMaxBiteDepth = 0.22f;                  // 22 cm cap
                constexpr float kMinBiteSpeed = 3.0f;
                constexpr float kMinBiteDepth = 0.03f;
                constexpr int kMaxBiteHitsPerImpact = 4;
                if (closingSpeed < kMinBiteSpeed) return;
                const float dBite = std::min(closingSpeed * kExtra60HzDt, kMaxBiteDepth);
                if (dBite < kMinBiteDepth) return;
                if (biteCastsThisStep >= kMaxBiteCastsPerStep) return;
                const std::uint64_t castKey =
                    (static_cast<std::uint64_t>(atkBody) << 32) ^
                    (static_cast<std::uint64_t>(static_cast<std::uint32_t>(atkSubIdx + 1)) << 16) ^
                    static_cast<std::uint64_t>(static_cast<std::uint32_t>(tgtBot + 1));
                for (std::uint64_t prevKey : biteCastSeenScratch) {
                    if (prevKey == castKey) return;
                }
                biteCastSeenScratch.push_back(castKey);
                ++biteCastsThisStep;
                if (prof.enabled) ++prof.cBiteCasts;

                RefConst<Shape> castShape;
                RMat44 subComWorldTm = RMat44::sIdentity();
                {
                    BodyLockRead atkLock(system.GetBodyLockInterface(), BodyID(atkBody));
                    if (!atkLock.Succeeded()) return;
                    const Shape* bodyShape = atkLock.GetBody().GetShape();
                    if (!bodyShape) return;
                    subComWorldTm = atkLock.GetBody().GetCenterOfMassTransform();
                    castShape = bodyShape;
                    if (bodyShape->GetType() == EShapeType::Compound) {
                        const auto* cs = static_cast<const CompoundShape*>(bodyShape);
                        if (atkSubIdx >= 0 && static_cast<uint>(atkSubIdx) < cs->GetNumSubShapes()) {
                            const CompoundShape::SubShape& sub = cs->GetSubShape(static_cast<uint>(atkSubIdx));
                            castShape = sub.mShape;
                            subComWorldTm = subComWorldTm * sub.GetLocalTransformNoScale(Vec3::sReplicate(1.f));
                        }
                    }
                }
                if (!castShape || castShape->GetType() != EShapeType::Convex) return;

                struct TargetBotFilter final : public BodyFilter {
                    const std::vector<BodyImpactMeta>* meta = nullptr;
                    int wantBot = -1;
                    bool ShouldCollideLocked(const Body& b) const override {
                        if (!meta) return false;
                        const uint32_t idx = b.GetID().GetIndex();
                        if (idx >= meta->size()) return false;
                        const BodyImpactMeta& bm = (*meta)[idx];
                        if (bm.botSlot != wantBot || bm.isStatic) return false;
                        if (b.GetObjectLayer() != Layers::kMoving) return false;
                        return b.GetCollisionGroup().GetSubGroupID() < 31;
                    }
                };
                TargetBotFilter tgtFilter;
                tgtFilter.meta = &bodyMeta;
                tgtFilter.wantBot = tgtBot;

                const Vec3 dir = toJ(normalAtkToTgt).NormalizedOr(Vec3::sAxisX());
                const RVec3 baseOffset = subComWorldTm.GetTranslation();
                const RShapeCast shapeCast(castShape.GetPtr(), Vec3::sReplicate(1.f), subComWorldTm, dir * dBite);
                ShapeCastSettings scs;
                scs.mBackFaceModeTriangles = EBackFaceMode::IgnoreBackFaces;
                scs.mBackFaceModeConvex = EBackFaceMode::IgnoreBackFaces;
                scs.mReturnDeepestPoint = false;

                AllHitCollisionCollector<CastShapeCollector> col;
                system.GetNarrowPhaseQuery().CastShape(
                    shapeCast, scs, baseOffset, col,
                    SpecifiedBroadPhaseLayerFilter(BroadLayers::kMoving),
                    SpecifiedObjectLayerFilter(Layers::kMoving),
                    tgtFilter);
                if (col.mHits.empty()) return;

                biteScratch.clear();
                for (const ShapeCastResult& hit : col.mHits) {
                    const uint32_t tidx = hit.mBodyID2.GetIndex();
                    if (tidx >= bodyMeta.size()) continue;
                    int hitComp = -1;
                    float hitFreq = 1.f;
                    BodyId hitBody = kInvalidBody;
                    bool skip = false;
                    {
                        BodyLockRead tLock(system.GetBodyLockInterface(), hit.mBodyID2);
                        if (!tLock.Succeeded()) continue;
                        const BodyImpactMeta& tm = bodyMeta[tidx];
                        const int si2 = RA2ContactListener::resolveSubIdx(tLock.GetBody(), tm, hit.mSubShapeID2);
                        hitComp = (si2 >= 0 && static_cast<size_t>(si2) < tm.subShapeComp.size()) ? tm.subShapeComp[si2] : -1;
                        hitFreq = (si2 >= 0 && static_cast<size_t>(si2) < tm.subShapeFreq.size()) ? tm.subShapeFreq[si2] : 1.f;
                        const bool isInt = (si2 >= 0 && static_cast<size_t>(si2) < tm.subShapeIsInternal.size() &&
                                            tm.subShapeIsInternal[si2] != 0);
                        hitBody = hit.mBodyID2.GetIndexAndSequenceNumber();
                        if (isInt || hitComp <= 0 || (hitBody == primaryTgtBody && hitComp == primaryTgtComp)) skip = true;
                    }
                    if (skip || hitBody == kInvalidBody) continue;
                    const float frac = std::clamp(hit.mFraction, 0.f, 1.f);
                    const std::uint64_t key = makeSubKey(hitBody, hitComp);
                    const RVec3 wp = baseOffset + RVec3(hit.mContactPointOn2);
                    const V3 pt{static_cast<float>(wp.GetX()), static_cast<float>(wp.GetY()), static_cast<float>(wp.GetZ())};
                    biteScratch.push_back(BiteCand{key, hitBody, hitComp, frac, hitFreq, pt});
                }
                if (biteScratch.empty()) return;

                std::sort(biteScratch.begin(), biteScratch.end(), [](const BiteCand& a, const BiteCand& b) {
                    if (a.key != b.key) return a.key < b.key;
                    return a.frac < b.frac;
                });
                size_t biteOutN = 0;
                for (size_t i = 0; i < biteScratch.size(); ++i) {
                    if (biteOutN == 0 || biteScratch[i].key != biteScratch[biteOutN - 1].key) {
                        if (biteOutN != i) biteScratch[biteOutN] = biteScratch[i];
                        ++biteOutN;
                    }
                }
                biteScratch.resize(biteOutN);
                std::sort(biteScratch.begin(), biteScratch.end(), [](const BiteCand& a, const BiteCand& b) {
                    if (a.frac != b.frac) return a.frac < b.frac;
                    if (a.body != b.body) return a.body < b.body;
                    return a.comp < b.comp;
                });

                int emitted = 0;
                const std::uint64_t subAtk = makeSubKey(atkBody, atkComp);
                for (const BiteCand& cand : biteScratch) {
                    if (emitted >= kMaxBiteHitsPerImpact) break;
                    const std::uint64_t subTgt = makeSubKey(cand.body, cand.comp);
                    const std::uint64_t lo = std::min(subAtk, subTgt);
                    const std::uint64_t hi = std::max(subAtk, subTgt);
                    const std::uint64_t bpHash = lo ^ (hi * 0x9e3779b97f4a7c15ULL);
                    auto bpit = lastCompPairStep.find(bpHash);
                    if (bpit != lastCompPairStep.end() && (steps - bpit->second) < kPairDebounceSteps) continue;

                    const std::uint64_t cdTgt = std::max<std::uint64_t>(4u, static_cast<std::uint64_t>(
                        std::lround(static_cast<double>(kStepHz) / static_cast<double>(std::max(0.5f, cand.freq)))));
                    auto tit = lastSubShapeImpactStep.find(subTgt);
                    if (tit != lastSubShapeImpactStep.end() && (steps - tit->second) < cdTgt) continue;

                    const float depthAtten = std::clamp(1.0f - 0.55f * cand.frac, 0.45f, 1.0f);
                    const float biteSpeed = closingSpeed * depthAtten;
                    const float biteJ = impulseJ * depthAtten;
                    const float maxBiteDmg = estMaxContactDmg(isCannonBallAtk, atkBot, -1.f,
                                                              dmgScaleAtk, piercingAtk, concussionAtk, -1.f,
                                                              biteSpeed, biteJ);
                    if (maxBiteDmg >= 0.f && maxBiteDmg < 10.0f) continue;

                    lastSubShapeImpactStep[subTgt] = steps;
                    lastCompPairStep[bpHash] = steps;

                    ImpactEvent bev;
                    bev.bodyA = atkBody;
                    bev.bodyB = cand.body;
                    bev.botA = atkBot;
                    bev.compA = atkComp;
                    bev.botB = tgtBot;
                    bev.compB = cand.comp;
                    bev.staticA = false;
                    bev.staticB = false;
                    bev.isCannonBallA = isCannonBallAtk;
                    bev.point = cand.point;
                    bev.normal = normalAtkToTgt;
                    bev.closingSpeed = biteSpeed;
                    bev.impulseJ = biteJ;
                    bev.step = steps;
                    bev.unidirectional = true;
                    emittedImpacts.push_back(bev);
                    ++emitted;
                }
            };

            if (ev.botA >= 0 && ev.botB >= 0 && ev.botA != ev.botB && !ev.staticA && !ev.staticB) {
                if (maxDmgAB < 0.f || maxDmgAB >= 10.0f) {
                    emitVirtualBite(ev.bodyA, raw.subIdxA, ev.botA, ev.compA,
                                    ev.botB, ev.bodyB, ev.compB,
                                    ev.normal, ev.closingSpeed, ev.impulseJ,
                                    ev.isCannonBallA, raw.dmgScaleA, raw.piercingA, raw.concussionA);
                }
                if (maxDmgBA < 0.f || maxDmgBA >= 10.0f) {
                    const V3 nBA{-ev.normal.x, -ev.normal.y, -ev.normal.z};
                    emitVirtualBite(ev.bodyB, raw.subIdxB, ev.botB, ev.compB,
                                    ev.botA, ev.bodyA, ev.compA,
                                    nBA, ev.closingSpeed, ev.impulseJ,
                                    ev.isCannonBallB, raw.dmgScaleB, raw.piercingB, raw.concussionB);
                }
            }
        }
    }

    constexpr size_t kMaxBufferedImpacts = 4096;
    if (emittedImpacts.size() > kMaxBufferedImpacts) {
        const size_t drop = emittedImpacts.size() - 2048;
        emittedImpacts.erase(emittedImpacts.begin(), emittedImpacts.begin() + static_cast<std::ptrdiff_t>(drop));
    }
    if ((steps % 240u) == 0u) {
        for (auto it = lastImpactStep.begin(); it != lastImpactStep.end();) {
            if (steps - it->second > 480u) it = lastImpactStep.erase(it);
            else ++it;
        }
        for (auto it = lastSubShapeImpactStep.begin(); it != lastSubShapeImpactStep.end();) {
            if (steps - it->second > 720u) it = lastSubShapeImpactStep.erase(it);
            else ++it;
        }
        for (auto it = lastCompPairStep.begin(); it != lastCompPairStep.end();) {
            if (steps - it->second > 720u) it = lastCompPairStep.erase(it);
            else ++it;
        }
        for (auto it = lastBumpStep.begin(); it != lastBumpStep.end();) {
            if (steps - it->second > 720u) it = lastBumpStep.erase(it);
            else ++it;
        }
    }
}

std::vector<PhysicsWorld::ImpactEvent> PhysicsWorld::drainImpacts() {
    std::vector<ImpactEvent> out;
    out.swap(m->emittedImpacts);
    return out;
}

void PhysicsWorld::setImpactCooldownSteps(int steps) {
    m->impactCooldownOverrideSteps = steps > 0 ? steps : 0;
}

int PhysicsWorld::bodyCount() const { return m->bodies; }

std::vector<PhysicsWorld::StaticHit> PhysicsWorld::raycastStaticAll(V3 from, V3 to) const {
    std::vector<StaticHit> out;
    const Vec3 p0 = toJ(from);
    const Vec3 delta = toJ(to) - p0;
    if (delta.LengthSq() < 1e-12f) return out;
    struct StaticBPFilter final : public BroadPhaseLayerFilter {
        bool ShouldCollide(BroadPhaseLayer l) const override { return l == BroadLayers::kStatic; }
    } bpFilter;
    struct StaticObjFilter final : public ObjectLayerFilter {
        bool ShouldCollide(ObjectLayer l) const override { return l == Layers::kStatic; }
    } objFilter;
    RayCastSettings settings;
    settings.mBackFaceModeTriangles = EBackFaceMode::CollideWithBackFaces;
    settings.mBackFaceModeConvex = EBackFaceMode::CollideWithBackFaces;
    settings.mTreatConvexAsSolid = false;
    AllHitCollisionCollector<CastRayCollector> col;
    const RRayCast ray(RVec3(p0), delta);
    m->system.GetNarrowPhaseQuery().CastRay(ray, settings, col, bpFilter, objFilter);
    col.Sort();
    out.reserve(col.mHits.size());
    for (const RayCastResult& h : col.mHits) {
        BodyLockRead lock(m->system.GetBodyLockInterface(), h.mBodyID);
        if (!lock.Succeeded()) continue;
        const Body& body = lock.GetBody();
        const RVec3 hp = ray.GetPointOnRay(h.mFraction);
        const Vec3 n = body.GetWorldSpaceSurfaceNormal(h.mSubShapeID2, hp);
        out.push_back({h.mFraction, fromJ(Vec3(hp)), fromJ(n)});
    }
    return out;
}

bool PhysicsWorld::raycastStaticWall(V3 from, V3 to, float maxAbsNy) const {
    for (const StaticHit& h : raycastStaticAll(from, to)) {
        if (std::fabs(h.normal.y) <= maxAbsNy) return true;
    }
    return false;
}

bool PhysicsWorld::hasStaticOverlapCylinder(V3 center, float radius, float halfHeight) const {
    const float r = std::max(0.05f, radius);
    const float hh = std::max(0.05f, halfHeight);
    const float convexR = std::min(0.05f, std::min(r, hh) * 0.5f);
    CylinderShape cyl(hh, r, convexR);
    CollideShapeSettings settings;
    settings.mBackFaceMode = EBackFaceMode::CollideWithBackFaces;
    AnyHitCollisionCollector<CollideShapeCollector> col;
    m->system.GetNarrowPhaseQuery().CollideShape(
        &cyl, Vec3::sReplicate(1.f), RMat44::sTranslation(RVec3(center.x, center.y, center.z)),
        settings, RVec3::sZero(), col,
        SpecifiedBroadPhaseLayerFilter(BroadLayers::kStatic),
        SpecifiedObjectLayerFilter(Layers::kStatic));
    return col.HadHit();
}

PhysicsWorld::Impl::ArenaHinge* PhysicsWorld::Impl::findArenaHinge(ConstraintId c) {
    for (ArenaHinge& h : arenaHinges) {
        if (h.cid == c) return &h;
    }
    return nullptr;
}

PhysicsWorld::Impl::ArenaPrismatic* PhysicsWorld::Impl::findArenaPrismatic(ConstraintId c) {
    for (ArenaPrismatic& p : arenaPrismatics) {
        if (p.cid == c) return &p;
    }
    return nullptr;
}

void PhysicsWorld::Impl::applyArenaHingeMotor(ArenaHinge& ah) {
    if (ah.cid < 0 || ah.cid >= static_cast<int>(constraints.size()) || !constraints[ah.cid]) return;
    auto* h = static_cast<HingeConstraint*>(constraints[ah.cid].GetPtr());
    MotorSettings& ms = h->GetMotorSettings();
    ms.mSpringSettings.mMode = ESpringMode::FrequencyAndDamping;

    if (ah.locked) {
        ms.mSpringSettings.mFrequency = 30.f;
        ms.mSpringSettings.mDamping = 1.0f;
        ms.mMinTorqueLimit = -1e9f;
        ms.mMaxTorqueLimit = 1e9f;
        h->SetMotorState(EMotorState::Position);
        h->SetTargetAngle(ah.lockAngle);
        ah.motorTargetInit = false;
        ah.lastEffSign = 0;
    } else if (ah.dir != 0 && std::fabs(ah.gain) > 1e-6f && std::fabs(ah.maxVel) > 1e-6f) {
        const float effVel = ah.effectiveMotorVel();
        const float maxT = std::fabs(ah.gain) * 40.f; // SetPowerSettings (0x004810e0): gain * 40.0
        if (std::fabs(effVel) <= 1e-6f) {
            ms.mMinTorqueLimit = 0.f;
            ms.mMaxTorqueLimit = 0.f;
            h->SetMotorState(EMotorState::Off);
            ah.motorTargetInit = false;
            ah.lastEffSign = 0;
        } else if (!ah.isLimited) {
            ms.mSpringSettings.mFrequency = 30.f;
            ms.mSpringSettings.mDamping = 1.0f;
            ms.mMinTorqueLimit = -maxT;
            ms.mMaxTorqueLimit = maxT;
            h->SetMotorState(EMotorState::Velocity);
            h->SetTargetAngularVelocity(effVel);
            ah.motorTargetInit = false;
            ah.lastEffSign = effVel > 0.f ? 1 : -1;
        } else if (std::fabs(ah.gain) < 8000.f) {
            // Striking hammers & floor flippers (e.g. Half-Circle Hammer 95/1200, Octagon HellRaiser 80/1500):
            // drive in Velocity mode with stock torque scaling (maxT = |gain| * 40) and capped swing speed.
            const float strikeMaxT = maxT;
            const float targetVel = std::clamp(effVel, -13.f, 13.f);
            ms.mSpringSettings.mFrequency = 30.f;
            ms.mSpringSettings.mDamping = 1.0f;
            ms.mMinTorqueLimit = -strikeMaxT;
            ms.mMaxTorqueLimit = strikeMaxT;
            h->SetMotorState(EMotorState::Velocity);
            h->SetTargetAngularVelocity(targetVel);
            ah.motorTargetInit = false;
            ah.lastEffSign = effVel > 0.f ? 1 : -1;
        } else {
            // High-gain clamps (e.g. Compressor Smasher gain=15000): tracked-angle soft PD hinge motor (FUN_00535a50).
            const int effSign = effVel > 0.f ? 1 : -1;
            if (!ah.motorTargetInit || ah.lastEffSign != effSign) {
                ah.motorTargetAngle = std::clamp(h->GetCurrentAngle(), ah.origMin, ah.origMax);
                ah.motorTargetInit = true;
                ah.lastEffSign = effSign;
            }
            ms.mSpringSettings.mFrequency = 6.0f;
            ms.mSpringSettings.mDamping = 0.85f;
            ms.mMinTorqueLimit = -maxT;
            ms.mMaxTorqueLimit = maxT;
            h->SetMotorState(EMotorState::Position);
            h->SetTargetAngle(ah.motorTargetAngle);
        }
    } else {
        ms.mMinTorqueLimit = 0.f;
        ms.mMaxTorqueLimit = 0.f;
        h->SetMotorState(EMotorState::Off);
        ah.motorTargetInit = false;
        ah.lastEffSign = 0;
    }
}

void PhysicsWorld::Impl::applyArenaPrismaticMotor(ArenaPrismatic& ap) {
    if (ap.cid < 0 || ap.cid >= static_cast<int>(constraints.size()) || !constraints[ap.cid]) return;
    auto* s = static_cast<SliderConstraint*>(constraints[ap.cid].GetPtr());
    MotorSettings& ms = s->GetMotorSettings();
    ms.mSpringSettings.mMode = ESpringMode::FrequencyAndDamping;
    ms.mSpringSettings.mFrequency = 30.f;
    ms.mSpringSettings.mDamping = 1.0f;

    if (ap.locked) {
        ms.mMinForceLimit = -1e9f;
        ms.mMaxForceLimit = 1e9f;
        s->SetMotorState(EMotorState::Position);
        s->SetTargetPosition(ap.lockPos);
    } else if (ap.dir != 0 && std::fabs(ap.gain) > 1e-6f) {
        const float fSigned = -static_cast<float>(ap.dir) * ap.gain;
        const float moveSign = fSigned >= 0.f ? 1.f : -1.f;
        const float maxF = std::fabs(fSigned);
        ms.mMinForceLimit = -maxF;
        ms.mMaxForceLimit = maxF;
        s->SetMotorState(EMotorState::Velocity);
        s->SetTargetVelocity(moveSign * std::fabs(ap.maxVel));
    } else {
        ms.mMinForceLimit = 0.f;
        ms.mMaxForceLimit = 0.f;
        s->SetMotorState(EMotorState::Off);
    }
}

void PhysicsWorld::Impl::stepArenaJoints() {
    for (ArenaHinge& ah : arenaHinges) {
        if (ah.cid < 0 || ah.cid >= static_cast<int>(constraints.size()) || !constraints[ah.cid]) continue;
        if (ah.locked || !ah.isLimited || ah.dir == 0) continue;
        auto* h = static_cast<HingeConstraint*>(constraints[ah.cid].GetPtr());
        const float cur = h->GetCurrentAngle();
        const float effVel = ah.effectiveMotorVel();
        if (std::fabs(ah.gain) >= 8000.f && std::fabs(effVel) > 1e-6f) {
            if (!ah.motorTargetInit) {
                ah.motorTargetAngle = std::clamp(cur, ah.origMin, ah.origMax);
                ah.motorTargetInit = true;
            }
            ah.motorTargetAngle = std::clamp(ah.motorTargetAngle + effVel * kStep, ah.origMin, ah.origMax);
            // Anti-windup matching FUN_00535a50.
            ah.motorTargetAngle = std::clamp(ah.motorTargetAngle, cur - 0.20f, cur + 0.20f);
            ah.motorTargetAngle = std::clamp(ah.motorTargetAngle, ah.origMin, ah.origMax);
            h->SetTargetAngle(ah.motorTargetAngle);
        }
        const int effSign = effVel > 0.f ? 1 : (effVel < 0.f ? -1 : 0);
        if ((effSign < 0 && ah.autoLockMin && cur <= ah.origMin + 0.05f) ||
            (effSign > 0 && ah.autoLockMax && cur >= ah.origMax - 0.05f)) {
            ah.locked = true;
            ah.lockAngle = cur;
            applyArenaHingeMotor(ah);
        }
    }
    for (ArenaPrismatic& ap : arenaPrismatics) {
        if (ap.cid < 0 || ap.cid >= static_cast<int>(constraints.size()) || !constraints[ap.cid]) continue;
        if (ap.locked || !ap.autoLock) continue;
        auto* s = static_cast<const SliderConstraint*>(constraints[ap.cid].GetPtr());
        const float cur = s->GetCurrentPosition();
        if (ap.dir == 0) {
            ap.locked = true;
            ap.lockPos = cur;
            applyArenaPrismaticMotor(ap);
        } else if (ap.hasLimits) {
            const float moveSign = (-static_cast<float>(ap.dir) * ap.gain >= 0.f) ? 1.f : -1.f;
            if ((moveSign > 0.f && std::fabs(cur - ap.origMax) < 0.05f) ||
                (moveSign < 0.f && std::fabs(cur - ap.origMin) < 0.05f)) {
                ap.locked = true;
                ap.lockPos = cur;
                applyArenaPrismaticMotor(ap);
            }
        }
    }
}

PhysicsWorld::ConstraintId PhysicsWorld::addArenaHinge(BodyId a, BodyId b, V3 worldPoint, V3 worldAxis,
                                                       bool isLimited, float minLimitRad, float maxLimitRad,
                                                       float friction, bool negAxisB) {
    if (b == kInvalidBody) return -1;
    const Vec3 axRaw = toJ(worldAxis);
    const float axLen = axRaw.Length();
    if (axLen < 1e-6f) return -1;
    const Vec3 ax = axRaw / axLen;

    HingeConstraintSettings hs;
    hs.mSpace = EConstraintSpace::WorldSpace;
    hs.mPoint1 = hs.mPoint2 = RVec3(worldPoint.x, worldPoint.y, worldPoint.z);
    hs.mHingeAxis1 = hs.mHingeAxis2 = ax;
    hs.mNormalAxis1 = hs.mNormalAxis2 = ax.GetNormalizedPerpendicular();
    hs.mMaxFrictionTorque = std::max(0.f, friction);
    float lo = -JPH_PI;
    float hi = JPH_PI;
    if (isLimited) {
        lo = std::clamp(std::min(minLimitRad, maxLimitRad), -JPH_PI + 0.005f, 0.f);
        hi = std::clamp(std::max(minLimitRad, maxLimitRad), 0.f, JPH_PI - 0.005f);
        hs.mLimitsMin = lo;
        hs.mLimitsMax = hi;
    } else {
        hs.mLimitsMin = -JPH_PI;
        hs.mLimitsMax = JPH_PI;
    }
    hs.mMotorSettings.mMinTorqueLimit = 0.f;
    hs.mMotorSettings.mMaxTorqueLimit = 0.f;

    Constraint* c = nullptr;
    Vec3 localAxis1 = ax;
    if (a == kInvalidBody) {
        BodyLockWrite lock(m->system.GetBodyLockInterface(), BodyID(b));
        if (!lock.Succeeded()) return -1;
        c = hs.Create(Body::sFixedToWorld, lock.GetBody());
    } else {
        const BodyID ids[2] = {BodyID(a), BodyID(b)};
        BodyLockMultiWrite lock(m->system.GetBodyLockInterface(), ids, 2);
        Body* ba = lock.GetBody(0);
        Body* bb = lock.GetBody(1);
        if (!ba || !bb) return -1;
        localAxis1 = ba->GetRotation().Conjugated() * ax;
        c = hs.Create(*ba, *bb);
    }
    if (!c) return -1;
    m->system.AddConstraint(c);
    m->constraints.push_back(Ref<Constraint>(c));
    const ConstraintId cid = static_cast<ConstraintId>(m->constraints.size()) - 1;

    Impl::ArenaHinge ah;
    ah.cid = cid;
    ah.bodyA = a;
    ah.bodyB = b;
    ah.localAxis1 = localAxis1;
    ah.isLimited = isLimited;
    ah.origMin = lo;
    ah.origMax = hi;
    ah.negAxisB = negAxisB;
    ah.reversedLimits = isLimited && (minLimitRad > maxLimitRad);
    m->arenaHinges.push_back(ah);
    if (a != kInvalidBody && b != kInvalidBody) disableBodyPairCollision(a, b);
    return cid;
}

void PhysicsWorld::setArenaHingePower(ConstraintId c, float maxVel, float gain) {
    Impl::ArenaHinge* ah = m->findArenaHinge(c);
    if (!ah) return;
    ah->maxVel = maxVel;
    ah->gain = gain;
    if (!ah->locked) m->applyArenaHingeMotor(*ah);
}

void PhysicsWorld::setArenaHingeDirection(ConstraintId c, int dir) {
    Impl::ArenaHinge* ah = m->findArenaHinge(c);
    if (!ah) return;
    ah->dir = dir;
    if (!ah->locked && dir != 0) {
        BodyInterface& bi = m->system.GetBodyInterface();
        if (ah->bodyA != kInvalidBody && bi.IsAdded(BodyID(ah->bodyA))) bi.ActivateBody(BodyID(ah->bodyA));
        if (ah->bodyB != kInvalidBody && bi.IsAdded(BodyID(ah->bodyB))) bi.ActivateBody(BodyID(ah->bodyB));
    }
    if (!ah->locked) m->applyArenaHingeMotor(*ah);
}

void PhysicsWorld::setArenaHingeLock(ConstraintId c, bool lock) {
    Impl::ArenaHinge* ah = m->findArenaHinge(c);
    if (!ah || ah->cid < 0 || ah->cid >= static_cast<int>(m->constraints.size()) || !m->constraints[ah->cid]) return;
    BodyInterface& bi = m->system.GetBodyInterface();
    if (ah->bodyA != kInvalidBody && bi.IsAdded(BodyID(ah->bodyA))) bi.ActivateBody(BodyID(ah->bodyA));
    if (ah->bodyB != kInvalidBody && bi.IsAdded(BodyID(ah->bodyB))) bi.ActivateBody(BodyID(ah->bodyB));
    if (lock) {
        auto* h = static_cast<const HingeConstraint*>(m->constraints[ah->cid].GetPtr());
        ah->locked = true;
        ah->lockAngle = h->GetCurrentAngle();
        if (ah->bodyA == kInvalidBody && bi.IsAdded(BodyID(ah->bodyB))) {
            bi.SetAngularVelocity(BodyID(ah->bodyB), Vec3::sZero());
        }
    } else {
        ah->locked = false;
    }
    m->applyArenaHingeMotor(*ah);
}

void PhysicsWorld::setArenaHingeAutoLocks(ConstraintId c, bool lockMin, bool lockMax) {
    Impl::ArenaHinge* ah = m->findArenaHinge(c);
    if (!ah) return;
    ah->autoLockMin = lockMin;
    ah->autoLockMax = lockMax;
}

void PhysicsWorld::setArenaHingeLimits(ConstraintId c, float minRad, float maxRad) {
    Impl::ArenaHinge* ah = m->findArenaHinge(c);
    if (!ah || ah->cid < 0 || ah->cid >= static_cast<int>(m->constraints.size()) || !m->constraints[ah->cid]) return;
    const float lo = std::clamp(std::min(minRad, maxRad), -JPH_PI + 0.005f, 0.f);
    const float hi = std::clamp(std::max(minRad, maxRad), 0.f, JPH_PI - 0.005f);
    ah->isLimited = true;
    ah->origMin = lo;
    ah->origMax = hi;
    ah->reversedLimits = (minRad > maxRad);
    static_cast<HingeConstraint*>(m->constraints[ah->cid].GetPtr())->SetLimits(lo, hi);
    if (!ah->locked) m->applyArenaHingeMotor(*ah);
}

void PhysicsWorld::applyArenaHingeTorque(ConstraintId c, float torque) {
    Impl::ArenaHinge* ah = m->findArenaHinge(c);
    if (!ah || ah->bodyB == kInvalidBody) return;
    BodyInterface& bi = m->system.GetBodyInterface();
    if (!bi.IsAdded(BodyID(ah->bodyB))) return;
    if (ah->bodyA != kInvalidBody && bi.IsAdded(BodyID(ah->bodyA))) bi.ActivateBody(BodyID(ah->bodyA));
    bi.ActivateBody(BodyID(ah->bodyB));
    Vec3 worldAxis = ah->localAxis1;
    if (ah->bodyA != kInvalidBody && bi.IsAdded(BodyID(ah->bodyA))) {
        worldAxis = bi.GetRotation(BodyID(ah->bodyA)) * ah->localAxis1;
    }
    bi.AddAngularImpulse(BodyID(ah->bodyB), worldAxis * (torque * (1.f / 60.f)));
}

PhysicsWorld::ConstraintId PhysicsWorld::addArenaPrismatic(BodyId a, BodyId b, V3 worldAxis,
                                                           float minLimit, float maxLimit, float initialOffset) {
    if (b == kInvalidBody) return -1;
    const Vec3 axRaw = toJ(worldAxis);
    const float axLen = axRaw.Length();
    if (axLen < 1e-6f) return -1;
    const Vec3 ax = axRaw / axLen;

    BodyInterface& bi = m->system.GetBodyInterface();
    if (!bi.IsAdded(BodyID(b))) return -1;
    if (std::fabs(initialOffset) > 1e-6f) {
        const RVec3 curPos = bi.GetPosition(BodyID(b));
        const Quat curRot = bi.GetRotation(BodyID(b));
        bi.SetPositionAndRotation(BodyID(b), curPos + RVec3(ax * initialOffset), curRot, EActivation::DontActivate);
    }

    SliderConstraintSettings ss;
    ss.mSpace = EConstraintSpace::WorldSpace;
    ss.mAutoDetectPoint = true;
    ss.mSliderAxis1 = ss.mSliderAxis2 = ax;
    ss.mNormalAxis1 = ss.mNormalAxis2 = ax.GetNormalizedPerpendicular();
    const bool hasLimits = std::fabs(maxLimit - minLimit) > 1e-5f;
    float lo = -FLT_MAX;
    float hi = FLT_MAX;
    if (hasLimits) {
        lo = std::min(0.f, std::min(minLimit, maxLimit));
        hi = std::max(0.f, std::max(minLimit, maxLimit));
        ss.mLimitsMin = lo;
        ss.mLimitsMax = hi;
    } else {
        ss.mLimitsMin = -FLT_MAX;
        ss.mLimitsMax = FLT_MAX;
    }
    ss.mMotorSettings.mMinForceLimit = 0.f;
    ss.mMotorSettings.mMaxForceLimit = 0.f;

    Constraint* c = nullptr;
    if (a == kInvalidBody) {
        BodyLockWrite lock(m->system.GetBodyLockInterface(), BodyID(b));
        if (!lock.Succeeded()) return -1;
        c = ss.Create(Body::sFixedToWorld, lock.GetBody());
    } else {
        const BodyID ids[2] = {BodyID(a), BodyID(b)};
        BodyLockMultiWrite lock(m->system.GetBodyLockInterface(), ids, 2);
        Body* ba = lock.GetBody(0);
        Body* bb = lock.GetBody(1);
        if (!ba || !bb) return -1;
        c = ss.Create(*ba, *bb);
    }
    if (!c) return -1;
    m->system.AddConstraint(c);
    m->constraints.push_back(Ref<Constraint>(c));
    const ConstraintId cid = static_cast<ConstraintId>(m->constraints.size()) - 1;

    Impl::ArenaPrismatic ap;
    ap.cid = cid;
    ap.bodyA = a;
    ap.bodyB = b;
    ap.unitAxis = ax;
    ap.hasLimits = hasLimits;
    ap.origMin = lo;
    ap.origMax = hi;
    m->arenaPrismatics.push_back(ap);
    if (a != kInvalidBody && b != kInvalidBody) disableBodyPairCollision(a, b);
    return cid;
}

void PhysicsWorld::setArenaPrismaticPower(ConstraintId c, float maxVel, float gain) {
    Impl::ArenaPrismatic* ap = m->findArenaPrismatic(c);
    if (!ap) return;
    ap->maxVel = maxVel;
    ap->gain = gain;
    if (!ap->locked) m->applyArenaPrismaticMotor(*ap);
}

void PhysicsWorld::setArenaPrismaticDirection(ConstraintId c, int dir) {
    Impl::ArenaPrismatic* ap = m->findArenaPrismatic(c);
    if (!ap) return;
    ap->dir = dir;
    if (!ap->locked && dir != 0) {
        BodyInterface& bi = m->system.GetBodyInterface();
        if (ap->bodyA != kInvalidBody && bi.IsAdded(BodyID(ap->bodyA))) bi.ActivateBody(BodyID(ap->bodyA));
        if (ap->bodyB != kInvalidBody && bi.IsAdded(BodyID(ap->bodyB))) bi.ActivateBody(BodyID(ap->bodyB));
    }
    if (!ap->locked) m->applyArenaPrismaticMotor(*ap);
}

void PhysicsWorld::setArenaPrismaticLock(ConstraintId c, bool lock) {
    Impl::ArenaPrismatic* ap = m->findArenaPrismatic(c);
    if (!ap || ap->cid < 0 || ap->cid >= static_cast<int>(m->constraints.size()) || !m->constraints[ap->cid]) return;
    BodyInterface& bi = m->system.GetBodyInterface();
    if (ap->bodyA != kInvalidBody && bi.IsAdded(BodyID(ap->bodyA))) bi.ActivateBody(BodyID(ap->bodyA));
    if (ap->bodyB != kInvalidBody && bi.IsAdded(BodyID(ap->bodyB))) bi.ActivateBody(BodyID(ap->bodyB));
    if (lock) {
        auto* s = static_cast<const SliderConstraint*>(m->constraints[ap->cid].GetPtr());
        ap->locked = true;
        ap->lockPos = s->GetCurrentPosition();
        if (ap->bodyA == kInvalidBody && bi.IsAdded(BodyID(ap->bodyB))) {
            bi.SetLinearVelocity(BodyID(ap->bodyB), Vec3::sZero());
        }
    } else {
        ap->locked = false;
    }
    m->applyArenaPrismaticMotor(*ap);
}

void PhysicsWorld::setArenaPrismaticAutoLock(ConstraintId c, bool autoLock) {
    Impl::ArenaPrismatic* ap = m->findArenaPrismatic(c);
    if (!ap) return;
    ap->autoLock = autoLock;
    if (autoLock && !ap->locked && ap->dir == 0 &&
        ap->cid >= 0 && ap->cid < static_cast<int>(m->constraints.size()) && m->constraints[ap->cid]) {
        auto* s = static_cast<const SliderConstraint*>(m->constraints[ap->cid].GetPtr());
        ap->locked = true;
        ap->lockPos = s->GetCurrentPosition();
        m->applyArenaPrismaticMotor(*ap);
    }
}

void PhysicsWorld::applyArenaPrismaticForce(ConstraintId c, float force) {
    Impl::ArenaPrismatic* ap = m->findArenaPrismatic(c);
    if (!ap || ap->bodyB == kInvalidBody) return;
    BodyInterface& bi = m->system.GetBodyInterface();
    if (!bi.IsAdded(BodyID(ap->bodyB))) return;
    if (ap->bodyA != kInvalidBody && bi.IsAdded(BodyID(ap->bodyA))) bi.ActivateBody(BodyID(ap->bodyA));
    bi.ActivateBody(BodyID(ap->bodyB));
    bi.AddImpulse(BodyID(ap->bodyB), ap->unitAxis * (force * (1.f / 60.f)));
}

void PhysicsWorld::applyBodyWorldForce(BodyId id, V3 worldForce) {
    if (id == kInvalidBody) return;
    const BodyID bid(id);
    BodyInterface& bi = m->system.GetBodyInterface();
    if (!bi.IsAdded(bid)) return;
    bi.ActivateBody(bid);
    bi.AddImpulse(bid, toJ(worldForce) * (1.f / 60.f));
}

void PhysicsWorld::applyBodyWorldImpulse(BodyId id, V3 worldImpulse) {
    if (id == kInvalidBody) return;
    const BodyID bid(id);
    BodyInterface& bi = m->system.GetBodyInterface();
    if (!bi.IsAdded(bid)) return;
    bi.ActivateBody(bid);
    bi.AddImpulse(bid, toJ(worldImpulse));
}

void PhysicsWorld::setBotExtraPowerDemand(int botSlot, float elecDemand, float airDemand) {
    if (botSlot < 0) return;
    if (static_cast<size_t>(botSlot) >= m->botPowers.size()) m->botPowers.resize(static_cast<size_t>(botSlot) + 1);
    m->botPowers[botSlot].extraElecDemand = std::max(0.f, elecDemand);
    m->botPowers[botSlot].extraAirDemand = std::max(0.f, airDemand);
}

BodyId PhysicsWorld::addProjectileSphere(float radius, V3 position, float massKg, V3 linearVel,
                                         int ownerBotSlot, int ownerCompIndex, float ignoreOwnerSecs) {
    BodyInterface& bi = m->system.GetBodyInterface();
    RefConst<Shape> shape = new SphereShape(std::max(0.05f, radius));
    BodyCreationSettings s(shape, RVec3(position.x, position.y, position.z), Quat::sIdentity(),
                           EMotionType::Dynamic, Layers::kMoving);
    s.mOverrideMassProperties = EOverrideMassProperties::CalculateInertia;
    s.mMassPropertiesOverride.mMass = std::max(0.5f, massKg);
    s.mFriction = 0.30f;
    s.mRestitution = 0.35f;
    s.mLinearDamping = 0.02f;
    s.mAngularDamping = 0.05f;
    s.mAllowSleeping = true;
    s.mMotionQuality = EMotionQuality::LinearCast;
    if (ownerBotSlot >= 0 && ignoreOwnerSecs > 0.f) {
        constexpr int kMaxSub = 32;
        auto& filter = m->groupFilters[ownerBotSlot];
        if (!filter) {
            filter = new GroupFilterTable(kMaxSub);
            for (int i = 0; i < kMaxSub; ++i)
                for (int j = i + 1; j < kMaxSub; ++j) filter->DisableCollision(i, j);
        }
        s.mCollisionGroup = CollisionGroup(filter, static_cast<CollisionGroup::GroupID>(ownerBotSlot),
                                           static_cast<CollisionGroup::SubGroupID>(kMaxSub - 1));
    }
    Body* b = bi.CreateBody(s);
    if (!b) {
        logBodyAllocFailure("addProjectileSphere", m->bodies);
        return kInvalidBody;
    }
    const BodyId id = b->GetID().GetIndexAndSequenceNumber();
    bi.AddBody(b->GetID(), EActivation::Activate);
    if (b->GetID().GetIndex() < m->prevPoseValid.size()) m->prevPoseValid[b->GetID().GetIndex()] = 0;
    bi.SetLinearVelocity(b->GetID(), toJ(linearVel));
    if (b->GetID().GetIndex() < m->bodyMeta.size()) {
        Impl::BodyImpactMeta meta;
        meta.botSlot = ownerBotSlot;
        meta.isStatic = false;
        meta.ra2Mass = std::max(0.5f, massKg);
        meta.inertiaInvScale = 1.f;
        meta.subShapeComp = {ownerCompIndex};
        meta.isCannonBall = true;
        m->bodyMeta[b->GetID().GetIndex()] = std::move(meta);
    }
    if (ownerBotSlot >= 0 && ignoreOwnerSecs > 0.f) {
        m->debrisGrace.push_back({id, ignoreOwnerSecs});
    }
    ++m->bodies;
    return id;
}

void PhysicsWorld::resetProjectileSphere(BodyId id, V3 position, V3 linearVel,
                                         int ownerBotSlot, float ignoreOwnerSecs) {
    if (id == kInvalidBody) return;
    const BodyID bid(id);
    BodyInterface& bi = m->system.GetBodyInterface();
    if (!bi.IsAdded(bid)) return;
    bi.SetPositionAndRotation(bid, RVec3(position.x, position.y, position.z), Quat::sIdentity(), EActivation::Activate);
    bi.SetLinearAndAngularVelocity(bid, toJ(linearVel), Vec3::sZero());
    if (ownerBotSlot >= 0 && ignoreOwnerSecs > 0.f) {
        constexpr int kMaxSub = 32;
        auto& filter = m->groupFilters[ownerBotSlot];
        if (!filter) {
            filter = new GroupFilterTable(kMaxSub);
            for (int i = 0; i < kMaxSub; ++i)
                for (int j = i + 1; j < kMaxSub; ++j) filter->DisableCollision(i, j);
        }
        {
            BodyLockWrite lock(m->system.GetBodyLockInterface(), bid);
            if (lock.Succeeded()) {
                lock.GetBody().SetCollisionGroup(
                    CollisionGroup(filter, static_cast<CollisionGroup::GroupID>(ownerBotSlot),
                                   static_cast<CollisionGroup::SubGroupID>(kMaxSub - 1)));
            }
        }
        bool updated = false;
        for (auto& g : m->debrisGrace) {
            if (g.body == id) { g.timer = ignoreOwnerSecs; updated = true; break; }
        }
        if (!updated) m->debrisGrace.push_back({id, ignoreOwnerSecs});
    }
}

PhysicsWorld::HovercraftId PhysicsWorld::addHovercraft(BodyId hostBody, V3 localPos, V3 localFwd, V3 localUp,
                                                       float power, int botSlot, float airRate) {
    if (hostBody == kInvalidBody) return -1;
    Impl::HovercraftActuator h;
    h.hostBody = hostBody;
    h.localPos = toJ(localPos);
    h.localFwd = toJ(localFwd).NormalizedOr(Vec3(0.f, 0.f, 1.f));
    h.localUp = toJ(localUp).NormalizedOr(Vec3::sAxisY());
    h.power = power > 0.f ? power : 14.f;
    h.botSlot = botSlot;
    h.airRate = std::max(0.f, airRate);
    m->hovercrafts.push_back(h);
    return static_cast<HovercraftId>(m->hovercrafts.size()) - 1;
}

void PhysicsWorld::setHovercraftInput(HovercraftId id, float fwdBack, float leftRight) {
    if (id < 0 || id >= static_cast<HovercraftId>(m->hovercrafts.size())) return;
    auto& h = m->hovercrafts[id];
    h.fwd = std::clamp(fwdBack, -1.f, 1.f);
    h.turn = std::clamp(leftRight, -1.f, 1.f);
}

void PhysicsWorld::setHovercraftHpScale(HovercraftId id, float hpScale) {
    if (id < 0 || id >= static_cast<HovercraftId>(m->hovercrafts.size())) return;
    m->hovercrafts[id].hpScale = std::clamp(hpScale, 0.f, 1.f);
}

void PhysicsWorld::disableHovercraft(HovercraftId id) {
    if (id < 0 || id >= static_cast<HovercraftId>(m->hovercrafts.size())) return;
    m->hovercrafts[id].disabled = true;
}

PhysicsWorld::MagnetId PhysicsWorld::addMagnet(BodyId hostBody, V3 localPos, V3 localAxis, int botSlot, float elecRate) {
    if (hostBody == kInvalidBody) return -1;
    Impl::MagnetActuator mg;
    mg.hostBody = hostBody;
    mg.localPos = toJ(localPos);
    mg.localAxis = toJ(localAxis).NormalizedOr(Vec3(0.f, 0.f, 1.f));
    mg.botSlot = botSlot;
    mg.elecRate = std::max(0.f, elecRate);
    m->magnets.push_back(mg);
    return static_cast<MagnetId>(m->magnets.size()) - 1;
}

void PhysicsWorld::setMagnetInput(MagnetId id, float strength) {
    if (id < 0 || id >= static_cast<MagnetId>(m->magnets.size())) return;
    m->magnets[id].strength = std::clamp(strength, -1.f, 1.f);
}

void PhysicsWorld::setMagnetHpScale(MagnetId id, float hpScale) {
    if (id < 0 || id >= static_cast<MagnetId>(m->magnets.size())) return;
    m->magnets[id].hpScale = std::clamp(hpScale, 0.f, 1.f);
}

void PhysicsWorld::disableMagnet(MagnetId id) {
    if (id < 0 || id >= static_cast<MagnetId>(m->magnets.size())) return;
    m->magnets[id].disabled = true;
}

void PhysicsWorld::Impl::stepHovercrafts() {
    if (hovercrafts.empty()) return;
    BodyInterface& bi = system.GetBodyInterface();
    const NarrowPhaseQuery& npq = system.GetNarrowPhaseQuery();

    struct SkipOwnBotFilter final : public BodyFilter {
        const std::vector<BodyImpactMeta>* meta = nullptr;
        int skipSlot = -1;
        bool ShouldCollideLocked(const Body& b) const override {
            if (!meta) return true;
            const uint32_t idx = b.GetID().GetIndex();
            if (idx < meta->size() && skipSlot >= 0 && (*meta)[idx].botSlot == skipSlot) return false;
            return b.GetObjectLayer() != Layers::kNoCollide;
        }
    };

    for (const HovercraftActuator& h : hovercrafts) {
        if (h.disabled || h.hostBody == kInvalidBody) continue;
        const float eff = botAirScale(h.botSlot) * h.hpScale;
        if (eff <= 0.01f) continue;
        const BodyID bid(h.hostBody);
        if (!bi.IsAdded(bid)) continue;

        RVec3 orgPos = RVec3::sZero();
        Quat rot = Quat::sIdentity();
        Vec3 comPos = Vec3::sZero();
        Vec3 vCom = Vec3::sZero();
        Vec3 omega = Vec3::sZero();
        float mBody = 60.f;
        {
            BodyLockRead lock(system.GetBodyLockInterface(), bid);
            if (!lock.Succeeded()) continue;
            const Body& b = lock.GetBody();
            if (!b.IsDynamic()) continue;
            orgPos = b.GetPosition();
            rot = b.GetRotation();
            comPos = Vec3(b.GetCenterOfMassPosition());
            vCom = b.GetLinearVelocity();
            omega = b.GetAngularVelocity();
            if (b.GetMotionProperties() && b.GetMotionProperties()->GetInverseMass() > 1e-6f) {
                mBody = 1.f / b.GetMotionProperties()->GetInverseMass();
            }
        }
        const Vec3 worldPos = Vec3(orgPos) + rot * h.localPos;
        const Vec3 worldFwd = (rot * h.localFwd).NormalizedOr(Vec3(0.f, 0.f, 1.f));
        const Vec3 worldUp = (rot * h.localUp).NormalizedOr(Vec3::sAxisY());

        constexpr float kRayPad = 0.15f;
        constexpr float kRayLen = 2.60f;
        const RRayCast ray(RVec3(worldPos.GetX(), worldPos.GetY() + kRayPad, worldPos.GetZ()),
                           Vec3(0.f, -kRayLen, 0.f));
        RayCastResult hit;
        SkipOwnBotFilter bf;
        bf.meta = &bodyMeta;
        bf.skipSlot = h.botSlot;
        const bool grounded = npq.CastRay(ray, hit, SpecifiedBroadPhaseLayerFilter(BroadLayers::kStatic),
                                          ObjectLayerFilter(), bf) ||
                              npq.CastRay(ray, hit, BroadPhaseLayerFilter(), ObjectLayerFilter(), bf);
        if (!grounded) continue;
        const float dist = hit.mFraction * kRayLen - kRayPad;
        if (dist > 2.30f) continue;

        bi.ActivateBody(bid);
        const Vec3 r = worldPos - comPos;
        const float vy = vCom.GetY() + omega.Cross(r).GetY();
        constexpr float kTargetHeight = 1.45f;
        const float lift = std::clamp(
            mBody * (9.81f * (1.0f + 1.8f * (kTargetHeight - dist)) - 3.6f * vy) * eff,
            0.f, mBody * 9.81f * 2.6f);
        const RVec3 applyPt(comPos.GetX() + r.GetX() * 0.30f,
                            comPos.GetY() + r.GetY() * 0.30f,
                            comPos.GetZ() + r.GetZ() * 0.30f);
        bi.AddImpulse(bid, Vec3(0.f, lift * kStep, 0.f), applyPt);

        // RA2::SelfOrientator uprighting torque + pitch/roll damping.
        const Vec3 tiltAxis = worldUp.Cross(Vec3::sAxisY());
        const Vec3 angImp = (tiltAxis * (mBody * 14.0f) - Vec3(omega.GetX(), 0.f, omega.GetZ()) * (mBody * 3.5f)) * (eff * kStep);
        bi.AddAngularImpulse(bid, angImp);

        // Horizontal thrust + yaw steering + smooth hover drag.
        const Vec3 fwdXZ = Vec3(worldFwd.GetX(), 0.f, worldFwd.GetZ()).NormalizedOr(Vec3(0.f, 0.f, 1.f));
        const float vFwd = vCom.Dot(fwdXZ);
        const float spdFade = (h.fwd * vFwd > 0.f) ? std::clamp(1.f - std::fabs(vFwd) / std::max(1.f, maxSpeed), 0.f, 1.f) : 1.f;
        const Vec3 thrustImp = fwdXZ * (h.fwd * h.power * mBody * 0.65f * eff * spdFade * kStep);
        const Vec3 dragImp = -Vec3(vCom.GetX(), 0.f, vCom.GetZ()) * (mBody * 0.9f * kStep);
        bi.AddImpulse(bid, thrustImp + dragImp);

        const float yawImp = (-h.turn * h.power * mBody * 0.48f * eff - omega.GetY() * (mBody * 1.6f)) * kStep;
        bi.AddAngularImpulse(bid, Vec3(0.f, yawImp, 0.f));
    }
}

void PhysicsWorld::Impl::stepMagnets() {
    if (magnets.empty()) return;
    bool anyActive = false;
    for (const MagnetActuator& mg : magnets) {
        if (!mg.disabled && std::fabs(mg.strength) > 0.01f && botElecScale(mg.botSlot) * mg.hpScale > 0.01f) {
            anyActive = true;
            break;
        }
    }
    if (!anyActive) return;

    BodyIDVector allIds;
    system.GetBodies(allIds);
    BodyInterface& bi = system.GetBodyInterface();
    for (const MagnetActuator& mg : magnets) {
        if (mg.disabled || mg.hostBody == kInvalidBody) continue;
        if (std::fabs(mg.strength) <= 0.01f) continue;
        const float eff = botElecScale(mg.botSlot) * mg.hpScale;
        if (eff <= 0.01f) continue;
        const BodyID hbid(mg.hostBody);
        if (!bi.IsAdded(hbid)) continue;

        Vec3 mPos = Vec3::sZero();
        Vec3 mAxis = Vec3(0.f, 0.f, 1.f);
        {
            BodyLockRead lock(system.GetBodyLockInterface(), hbid);
            if (!lock.Succeeded()) continue;
            const Body& hb = lock.GetBody();
            mPos = Vec3(hb.GetPosition()) + hb.GetRotation() * mg.localPos;
            mAxis = (hb.GetRotation() * mg.localAxis).NormalizedOr(Vec3(0.f, 0.f, 1.f));
        }

        for (const BodyID& tid : allIds) {
            if (tid == hbid) continue;
            const uint32_t tidx = tid.GetIndex();
            if (tidx >= bodyMeta.size()) continue;
            const BodyImpactMeta& tm = bodyMeta[tidx];
            if (tm.isStatic || (mg.botSlot >= 0 && tm.botSlot == mg.botSlot)) continue;
            Vec3 tPos = Vec3::sZero();
            bool validDyn = false;
            {
                BodyLockRead lock(system.GetBodyLockInterface(), tid);
                if (lock.Succeeded()) {
                    const Body& tb = lock.GetBody();
                    if (tb.IsDynamic() && tb.GetObjectLayer() != Layers::kNoCollide) {
                        tPos = Vec3(tb.GetCenterOfMassPosition());
                        validDyn = true;
                    }
                }
            }
            if (!validDyn) continue;
            const Vec3 d = tPos - mPos;
            const float r = d.Length();
            if (r <= 0.28f || r >= 8.0f) continue;
            const Vec3 dir = d / r;
            if (dir.Dot(mAxis) <= 0.72f) continue;
            const float forceMag = std::clamp(3800.f / std::max(0.65f, r * r), 0.f, 3200.f) *
                                   std::fabs(mg.strength) * eff;
            const Vec3 tgtImp = dir * ((mg.strength > 0.f ? -forceMag : forceMag) * kStep);
            bi.ActivateBody(tid);
            bi.ActivateBody(hbid);
            bi.AddImpulse(tid, tgtImp);
            bi.AddImpulse(hbid, tgtImp * -0.45f);
        }
    }
}

void PhysicsWorld::setArenaBodySubMaterial(BodyId id, const ArenaSubMaterial& mat) {
    if (id == kInvalidBody) return;
    const uint32_t idx = BodyID(id).GetIndex();
    if (idx < m->bodyMeta.size()) m->bodyMeta[idx].arenaSubMat = mat;
}

PhysicsWorld::ArenaSubMaterial PhysicsWorld::arenaBodySubMaterial(BodyId id) const {
    if (id == kInvalidBody) return {};
    const uint32_t idx = BodyID(id).GetIndex();
    return idx < m->bodyMeta.size() ? m->bodyMeta[idx].arenaSubMat : ArenaSubMaterial{};
}

PhysicsWorld::BotRayHit PhysicsWorld::raycastBots(V3 from, V3 to, bool ignoreStatic) const {
    BotRayHit res;
    const Vec3 p0 = toJ(from);
    const Vec3 delta = toJ(to) - p0;
    if (delta.LengthSq() < 1e-12f) return res;

    struct RayBPFilter final : public BroadPhaseLayerFilter {
        bool ignoreStatic = false;
        explicit RayBPFilter(bool ig) : ignoreStatic(ig) {}
        bool ShouldCollide(BroadPhaseLayer l) const override {
            return l == BroadLayers::kMoving || (!ignoreStatic && l == BroadLayers::kStatic);
        }
    } bpFilter(ignoreStatic);
    struct RayObjFilter final : public ObjectLayerFilter {
        bool ignoreStatic = false;
        explicit RayObjFilter(bool ig) : ignoreStatic(ig) {}
        bool ShouldCollide(ObjectLayer l) const override {
            return l == Layers::kMoving || (!ignoreStatic && l == Layers::kStatic);
        }
    } objFilter(ignoreStatic);

    RayCastSettings settings;
    settings.mBackFaceModeTriangles = EBackFaceMode::CollideWithBackFaces;
    settings.mBackFaceModeConvex = EBackFaceMode::CollideWithBackFaces;
    settings.mTreatConvexAsSolid = true;
    ClosestHitCollisionCollector<CastRayCollector> col;
    const RRayCast ray(RVec3(p0), delta);
    m->system.GetNarrowPhaseQuery().CastRay(ray, settings, col, bpFilter, objFilter);
    if (!col.HadHit()) return res;

    BodyLockRead lock(m->system.GetBodyLockInterface(), col.mHit.mBodyID);
    if (!lock.Succeeded()) return res;
    const Body& body = lock.GetBody();
    const uint32_t idx = col.mHit.mBodyID.GetIndex();
    if (idx >= m->bodyMeta.size()) return res;
    const Impl::BodyImpactMeta& meta = m->bodyMeta[idx];
    if (meta.botSlot < 0) return res;
    const CollisionGroup& cg = body.GetCollisionGroup();
    if (cg.GetSubGroupID() >= 31) return res;

    const RVec3 hp = ray.GetPointOnRay(col.mHit.mFraction);
    const Vec3 n = body.GetWorldSpaceSurfaceNormal(col.mHit.mSubShapeID2, hp);
    res.botSlot = meta.botSlot;
    const int si = Impl::RA2ContactListener::resolveSubIdx(body, meta, col.mHit.mSubShapeID2);
    res.compIndex = (si >= 0) ? meta.subShapeComp[si] : -1;
    res.body = col.mHit.mBodyID.GetIndexAndSequenceNumber();
    res.fraction = col.mHit.mFraction;
    res.point = V3{static_cast<float>(hp.GetX()), static_cast<float>(hp.GetY()), static_cast<float>(hp.GetZ())};
    res.normal = fromJ(n);
    return res;
}

}  // namespace ra2::sim
