// Thin wrapper around Jolt Physics. Jolt types stay out of this header so the viewer/apps don't need Jolt's includes.
// The simulation runs at a fixed rate (kStepHz) regardless of the render frame rate.
#pragma once
#include <cstdint>
#include <functional>
#include <memory>
#include <vector>

namespace ra2::sim {

struct V3 {
    float x = 0, y = 0, z = 0;
};

struct Quat4 {
    float x = 0, y = 0, z = 0, w = 1;
};

using BodyId = std::uint32_t;
constexpr BodyId kInvalidBody = 0xFFFFFFFFu;

class PhysicsWorld {
public:
    static constexpr int kStepHz = 240;
    static constexpr float kStep = 1.0f / kStepHz;

    PhysicsWorld();
    ~PhysicsWorld();
    PhysicsWorld(const PhysicsWorld&) = delete;
    PhysicsWorld& operator=(const PhysicsWorld&) = delete;

    // Feed real elapsed time; runs as many fixed steps as fit (capped to avoid a spiral of death). Returns steps taken.
    int advance(float dt);
    std::uint64_t stepCount() const;

    void setGravity(V3 g);

    BodyId addStaticBox(V3 halfExtents, V3 position);
    // Triangle soup (xyz triples + 3 indices per triangle) as an immovable body. Returns kInvalidBody if Jolt rejects it.
    BodyId addStaticMesh(const std::vector<float>& xyz, const std::vector<std::uint32_t>& indices);
    BodyId addDynamicBox(V3 halfExtents, V3 position, float massKg, float yawRadians = 0.f);

    // One rigid piece of a compound body: points are a convex point cloud in the body's local frame.
    struct HullPart {
        std::vector<float> xyz;  // 3 floats per point
        float mass = 0;          // <= 0: derive from hull volume * defaultDensity
        float friction = 0;      // <= 0: default; a body uses the highest friction among its hulls
        int compIndex = -1;      // bot component index for per-sub-shape contact attribution
    };
    // A dynamic body made of convex hulls. Mass, centre of mass and inertia come from the parts' masses and volumes.
    // `origin` is where the body's local origin sits in the world; position() reports the centre of mass instead.
    // Bodies sharing a `group` (>= 0, one per bot; at most 32 sub-groups) never collide with each other.
    // `ra2MassOverride` preserves the un-inflated RA2 mass (before minChildMass stability scaling) for FUN_0045a5a0 impulse math.
    BodyId addDynamicCompound(const std::vector<HullPart>& parts, V3 origin, float defaultDensity, int group = -1,
                              int subGroup = 0, float ra2MassOverride = 0.f);
    // Rebuilds an existing dynamic compound body's shape & mass properties in place (updating constraints & zones for COM delta).
    bool rebuildDynamicCompound(BodyId id, const std::vector<HullPart>& parts, float defaultDensity,
                                float ra2MassOverride = 0.f);
    // Removes all constraints referencing `id`, disables attached wheels/bursts/pistons/zones, and destroys the Jolt body.
    void removeBody(BodyId id);
    // Spawns a loose dynamic Arenium debris body at `origin` with hulls expressed relative to `origin`.
    // Collisions against `ignoreGroup` (>= 0) are suppressed for `ignoreSecs` (e.g. 0.25s) to prevent separation explosions.
    BodyId addDebrisCompound(const std::vector<HullPart>& parts, V3 origin, float defaultDensity,
                             V3 linearVel, V3 angularVel, int ignoreGroup = -1, float ignoreSecs = 0.25f,
                             float ra2MassOverride = 0.f);
    using ConstraintId = int;
    // Hinge between two bodies; point/axis in world space. Returns -1 on failure.
    ConstraintId addHinge(BodyId a, BodyId b, V3 point, V3 axis, int botSlot = -1, float elecRate = 0.f);
    // Drives the hinge to `angularVelocity` (rad/s) with at most `maxTorque`.
    // `throttleFrac` >= 0 scales power demand in [0,1]; < 0 treats (|w| > 1e-3 && maxTorque > 0) as full demand.
    void setHingeMotor(ConstraintId c, float angularVelocity, float maxTorque, float throttleFrac = -1.f);

    using BurstId = int;
    enum class BurstState : int { Idle = 0, Firing = 1, Holding = 2, Retracting = 3 };
    // Attaches a BurstMotor state machine to an existing hinge and sets its limits to [min(0, sweep), max(0, sweep)].
    // `sweep` is the signed target angle (rad) in Jolt space relative to the spawned rest pose (0).
    BurstId addBurstMotor(ConstraintId hinge, BodyId bodyA, BodyId bodyB, float sweep,
                          float fireSpeed, float fireTorque, float retractSpeed, float retractTorque,
                          float holdSecs = 0.5f, int botSlot = -1, float elecRate = 0.f);
    // Requests a fire; ignored unless the motor is currently in BurstState::Idle.
    void triggerBurstMotor(BurstId id, bool fire);
    BurstState burstMotorState(BurstId id) const;
    float hingeAngle(ConstraintId c) const;

    // Prismatic slider between two bodies; axis in world space (extension direction). Returns -1 on failure.
    ConstraintId addSlider(BodyId a, BodyId b, V3 axis, float lo = 0.f, float hi = 0.f, float maxFrictionForce = 0.f,
                           int botSlot = -1, float airRate = 0.f);
    // Drives the slider to `velocity` (m/s) with at most `maxForce` (N).
    void setSliderMotor(ConstraintId c, float velocity, float maxForce, float throttleFrac = -1.f);
    float sliderPosition(ConstraintId c) const;

    using PistonId = int;
    // Attaches a BurstPiston state machine to an existing slider with limits [0, stroke] along the slider axis.
    PistonId addBurstPiston(ConstraintId slider, BodyId bodyA, BodyId bodyB, float stroke,
                            float fireSpeed, float fireForce, float retractSpeed, float retractForce,
                            float holdSecs = 0.2f, float cooldownSecs = 1.0f, int botSlot = -1, float airRate = 0.f);
    void triggerBurstPiston(PistonId id, bool fire);
    BurstState burstPistonState(PistonId id) const;
    bool burstPistonReady(PistonId id) const;
    // Steered kingpin hinge between two bodies; point/steerAxis in world space, clamped to [-maxSteerRad, +maxSteerRad].
    ConstraintId addSteerHinge(BodyId a, BodyId b, V3 point, V3 steerAxis, float maxSteerRad = 0.61f);
    // "Magic Mobility": RA2 drives bots by pushing the chassis whenever a powered wheel touches the ground, not by wheel torque.
    // The wheel body spins freely on its hinge; each step, if a ground ray from the hinge point hits, a force of
    // `drive` (signed, along axis x ground normal) is applied to `chassis` at the wheel's position and the chassis COM height
    // (so it adds no pitch). The push fades out as the chassis speed along the push direction nears `maxSpeed`.
    using WheelId = int;
    WheelId addMagicWheel(BodyId chassis, BodyId wheel, V3 point, V3 axis, ConstraintId hinge = -1, float grip = 1.f,
                          bool driven = true, float shaftSpeed = 36.f, ConstraintId steerHinge = -1,
                          float maxSteerRad = 0.61f, float resistance = 0.2f, int botSlot = -1, float elecRate = 0.f);
    // `spin` in [-1,1] is the signed throttle; it only turns the wheel visually/inertially (weak hinge motor at maxSpeed/radius).
    void setWheelDrive(WheelId w, float drive, float spin = 0.f);
    void setWheelSteer(WheelId w, float angleRad);
    float wheelRollAngle(WheelId w) const;
    void setMagicMaxSpeed(float v);

    struct BotPowerStatus {
        float elecCharge = 0.f, elecMaxCharge = 0.f, elecMaxOut = 0.f, elecDemand = 0.f, elecScale = 1.f;
        float airCharge = 0.f, airMaxCharge = 0.f, airMaxOut = 0.f, airDemand = 0.f, airScale = 1.f;
        bool hasBattery = false, hasAirTank = false;
    };
    void setBotPowerSources(int botSlot, float elecMaxCharge, float elecMaxOut,
                            float airMaxCharge, float airMaxOut, bool hasBattery, bool hasAirTank);
    void updateBotPowerCapacity(int botSlot, float elecMaxCharge, float elecMaxOut,
                                float airMaxCharge, float airMaxOut, bool hasBattery, bool hasAirTank);
    void setBotPowerHpScale(int botSlot, float elecHpScale, float airHpScale);
    void setHingeHpScale(ConstraintId c, float hpScale);
    void setSliderHpScale(ConstraintId c, float hpScale);
    void setWheelHpScale(WheelId w, float hpScale);
    void setBurstMotorHpScale(BurstId id, float hpScale);
    void setBurstPistonHpScale(PistonId id, float hpScale);
    using ZoneId = int;
    void disableConstraint(ConstraintId c);
    void disableWheel(WheelId w);
    void disableBurstMotor(BurstId id);
    void disableBurstPiston(PistonId id);
    void disableZone(ZoneId zone);
    BotPowerStatus botPowerStatus(int botSlot) const;

    struct ZoneEvent {
        ZoneId zone = -1;
        int direction = 0;       // +1 = enter, -1 = exit
        int robotGroup = -1;     // bot slot (CollisionGroup::GetGroupID())
        bool hitChassis = false; // true if subGroup == 0 (chassis body)
    };
    // Adds an intangible convex trigger zone. Points are in physics-world space if hostBody == kInvalidBody,
    // or in hostBody's local origin space if hostBody != kInvalidBody. ignoreGroup >= 0 ignores that bot's own group.
    ZoneId addZone(const std::vector<float>& xyz, BodyId hostBody = kInvalidBody, int ignoreGroup = -1);
    std::vector<ZoneEvent> updateZones();
    bool isZoneOccupied(ZoneId zone) const;
    std::vector<int> zoneOccupants(ZoneId zone) const;

    void wake(BodyId id);
    V3 origin(BodyId id) const;
    // Total mass and centre of mass (body-local) of a dynamic body.
    void massInfo(BodyId id, float& mass, V3& comLocal) const;

    V3 position(BodyId id) const;
    Quat4 orientation(BodyId id) const;
    V3 linearVelocity(BodyId id) const;
    V3 angularVelocity(BodyId id) const;
    void setLinearVelocity(BodyId id, V3 v);
    float ra2Mass(BodyId id) const;
    int bodyCount() const;

    struct ImpactEvent {
        BodyId bodyA = kInvalidBody, bodyB = kInvalidBody;
        int botA = -1, compA = -1;
        int botB = -1, compB = -1;
        bool staticA = false, staticB = false;
        V3 point{}, normal{};      // world contact point; normal points from A to B
        float closingSpeed = 0.f;  // m/s at contact point (RA2 FUN_0045a510)
        float impulseJ = 0.f;      // calibrated RA2 impulse (FUN_0045a5a0)
        std::uint64_t step = 0;
    };
    std::vector<ImpactEvent> drainImpacts();
    void setImpactCooldownSteps(int steps);  // default 4 substeps (= 60 Hz at 240 Hz physics)

    struct StaticHit {
        float fraction = 1.f;
        V3 point{};
        V3 normal{};
    };
    // Casts a segment against static geometry (hitting both front and back faces), sorted near-to-far.
    std::vector<StaticHit> raycastStaticAll(V3 from, V3 to) const;
    // Returns true if a segment hits any static surface steeper than `maxAbsNy` (wall / barrier).
    bool raycastStaticWall(V3 from, V3 to, float maxAbsNy = 0.55f) const;
    // Returns true if a vertical cylinder centered at `center` overlaps any static arena geometry (front or back faces).
    bool hasStaticOverlapCylinder(V3 center, float radius, float halfHeight) const;

    int workerCount() const;
    void parallelFor(int count, int minChunk, const std::function<void(int, int)>& fn) const;

private:
    struct Impl;
    std::unique_ptr<Impl> m;
};

}  // namespace ra2::sim
