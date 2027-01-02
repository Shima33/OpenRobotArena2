#pragma once

#include <cstdint>
#include <map>
#include <string>
#include <vector>

#include "core/math.hpp"
#include "formats/bot.hpp"
#include "scene/bot_assembly.hpp"

namespace ra2::wiring {

inline constexpr int kCtrlAnalog = 1;
inline constexpr int kCtrlSwitch = 2;
inline constexpr int kCtrlButton = 4;
inline constexpr int kGridCols = 3;
inline constexpr int kGridRows = 3;
inline constexpr int kMaxCtrlNameLen = 24;

// Match live simulation physics tuning constants (simtest/main.cpp & simtest/scene_types.hpp).
inline constexpr float kTorqueScale = 70.f;
inline constexpr float kMotorPowerFrac = 40.f / 70.f;
inline constexpr float kWheelDriveScale = 2.f;
inline constexpr float kPistonForceScale = 50.f;

enum class PreviewBurstState : std::uint8_t {
    Idle = 0,
    Firing,
    Holding,
    Retracting,
};

bool botHasControlBoard(const Bot& bot);
bool isWireableComponentType(const std::string& compType);
std::string defaultControlName(int ctrlType);
std::vector<std::string> validActionsFor(const std::string& compType, int ctrlType);

int findControlAtCell(const Bot& bot, int col, int row);
int addControl(Bot& bot, int col, int row, int ctrlType, const std::string& name,
               const std::vector<int>& keys);
bool updateControl(Bot& bot, int ctrlIdx, const std::string& name,
                   const std::vector<int>& keys);
bool moveControlToCell(Bot& bot, int ctrlIdx, int newCol, int newRow);
int removeControl(Bot& bot, int ctrlIdx);

std::string getLinkAction(const Bot& bot, int compIdx, int col, int row, int subChannel);
void setComponentControlLinks(Bot& bot, int compIdx, int col, int row,
                              const std::string& posAction,
                              const std::string& negAction = "");
std::vector<int> wiredComponentsForControl(const Bot& bot, int col, int row);

struct AutoWireResult {
    int controlsCreated = 0;
    int linksCreated = 0;
    int driveComponents = 0;
    int weaponComponents = 0;
};

AutoWireResult autoWireBot(Bot& bot,
                           const AssembledBot& assembled,
                           const ComponentCatalog& catalog);

int controlSignalKey(int col, int row);
float evaluateAxisDrive(const Bot& bot, int compIdx, const std::map<int, float>& signals,
                        const std::string& posToken, const std::string& negToken);
bool evaluateFireSignal(const Bot& bot, int compIdx, const std::map<int, float>& signals);

struct WiringPreviewPose {
    std::vector<float> angle;               // SpinMotor / ServoMotor accumulated rad; BurstMotor swing offset rad
    std::vector<float> angVel;              // SpinMotor / ServoMotor / BurstMotor angular velocity rad/s
    std::vector<float> slidePos;            // BurstPiston / ServoPiston linear extension m
    std::vector<float> slideVel;            // BurstPiston / ServoPiston linear velocity m/s
    std::vector<float> steerAngle;          // Steering kingpin angle rad
    std::vector<float> rollAngle;           // Steering wheel roll angle rad
    std::vector<float> rollVel;             // Steering wheel angular velocity rad/s
    std::vector<PreviewBurstState> burstState;
    std::vector<float> burstTimer;
    std::vector<float> burstCooldown;
    std::vector<bool> justFired;
    std::vector<float> commandedThrottle;
    std::vector<float> inertia;             // kg*m^2 about each actuator hinge axis
    std::vector<float> movingMass;          // kg of moving subtree for prismatic pistons
    std::vector<bool> isWheelDrive;
    std::vector<bool> hingeLimited;
    std::vector<bool> hingeLocked;
    std::vector<float> hingeMinLimit;
    std::vector<float> hingeMaxLimit;
    bool prepared = false;

    void reset(size_t numComps = 0);
    void prepare(const Bot& bot, const AssembledBot& assembled, const ComponentCatalog& catalog);
    void repreparePreservingPose(const Bot& bot, const AssembledBot& assembled, const ComponentCatalog& catalog);
    void step(const Bot& bot, const AssembledBot& assembled, const ComponentCatalog& catalog,
              const std::map<int, float>& signals, float dt);
    void computePartDeltas(const Bot& bot, const AssembledBot& assembled,
                           const ComponentCatalog& catalog,
                           std::vector<Mat4>& outBodyDelta,
                           std::vector<Mat4>& outMovingDelta,
                           std::vector<std::vector<Mat4>>& outSteerHubDelta) const;
};

AssembledBot buildLivePreviewAssembled(const Bot& bot,
                                       const AssembledBot& assembled,
                                       const ComponentCatalog& catalog,
                                       const std::vector<Mat4>& bodyDelta,
                                       const std::vector<Mat4>& movingDelta,
                                       const std::vector<std::vector<Mat4>>& steerHubDelta);

}  // namespace ra2::wiring
