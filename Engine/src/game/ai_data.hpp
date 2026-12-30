#pragma once
// AI team roster, per-robot AI bindings (AI/Bindings.py / teams.tsv / bot_bindings.tsv),
// and declarative AI/<ClassName>.py class profiles.
#include <cstddef>
#include <map>
#include <optional>
#include <set>
#include <string>
#include <utility>
#include <vector>

namespace ra2 {

struct TeamInfo {
    int index = 0;
    std::string name, catchphrase, logo;  // logo is a path relative to the game folder
};

struct AiZoneRule {
    std::string zone;                  // lowercase SmartZone name (e.g. "weapon", "axef", "fire2")
    std::vector<std::string> triggers; // lowercase control channel names (e.g. "fire", "firef")
    int reloadTicks = 0;               // 8 Hz ticks between shots (e.g. Omni=3, Poker=4, Chopper=0)
};

struct AiClassProfile {
    std::string name;
    std::string baseClass;
    bool isNoBrain = false;
    bool useEngage = false;
    bool useCharge = false;
    bool useReorient = false;
    bool isSpinner = false;
    bool isDirectionalSpinner = false;
    bool isWhipper = false;
    bool isGrabber = false;
    std::string grabZone = "squeeze";
    std::vector<std::string> grabChannels;  // lowercase analog grabber channels, e.g. {"lefthook", "righthook"}
    float grabOpenVal = 1.0f;               // +1.0 for RW2004/RWRA2/DSL Other.py (+100), 0.0 for Stock Other.py
    float grabCloseVal = -1.0f;             // -1.0 for Other.py (-100)
    bool isFlipper = false;
    bool isPoker = false;
    bool isFbs = false;
    bool isJudge = false;
    bool isTurret = false;
    bool turretRequiresZone = false;
    std::string turretServoChannel = "servo";
    std::string turretFireChannel = "servofire";
    float defaultServoRange = 3.5f;
    float defaultTurretDelta = 0.2f;
    float defaultServoNose = 1.0f;
    float defaultFbsRange = 3.0f;
    bool invertReverseSpin = false;
    std::string spinTrigger = "spin";
    float defaultSpinRange = 3.0f;
    std::string whipZone = "whipzone";
    std::string whipChannel;           // e.g. "hammer" for Frenzy-style analog weapon whip
    std::string hammerChannel;         // e.g. "hammer" for Judge-style servo/hammer AI
    int defaultMotorId = 8;
    float defaultStartAngle = 3.1415927f;
    float defaultTolerance = 3.1415927f / 8.f;
    int defaultReloadTicks = 0;
    std::vector<AiZoneRule> zoneRules;
    std::vector<std::string> srimechTriggers;  // lowercase self-righting channels from InvertHandler / Tick
    std::vector<std::string> alwaysOnChannels; // lowercase continuous channels activated in Activate()
};

struct BotBinding {
    int team = 0, bot = 0;
    std::string name, ai;
    float nose = 0.f;  // radians: which way the robot's front faces in its own model space
    bool invertible = false;
    bool car = false;
    std::optional<float> radius, topSpeed, throttle, turn, turnSpeed, range;
    std::optional<float> fbsRange, chaseTime, servoRange, turretDelta, servoNose;
    std::optional<bool> clockwise, mayFire;
    std::optional<int> reload;
    std::optional<int> motorId;
    std::optional<float> startAngle, tolerance, betaForce;
    std::string tactic;
    std::string trigger, zone, whip;
    std::vector<std::string> triggers;
    std::vector<int> weapons;  // component indices (informational only: RA2 never disables attacks on weapon loss)
    std::map<std::string, std::string> extra;
};

class AiData {
public:
    void loadTeams(const std::string& tsvPath);
    // Live parser for <assets>/AI/Teams.txt (returns true if >= 1 team was loaded).
    bool loadTeamsTxt(const std::string& txtPath);
    void loadBindings(const std::string& tsvPath);
    // Full live parser for <assets>/AI/Bindings.py (returns true if >= 1 entry was loaded).
    bool loadBindingsPy(const std::string& pyPath);
    // Scans <assets>/AI/*.py declaratively to extract custom AI class profiles + inheritance.
    size_t loadAiScripts(const std::string& aiDir);

    // True if `'invertible': True` is set for this bot in Bindings.py (by bot name) or bot_bindings.tsv (by TeamX/BotY path).
    bool isInvertible(const std::string& botPath, const std::string& botName) const;
    // True if `'car': True` is set for this bot in Bindings.py (by bot name) or bot_bindings.tsv (by TeamX/BotY path).
    bool isCarSteering(const std::string& botPath, const std::string& botName) const;

    const std::vector<TeamInfo>& teams() const { return teams_; }
    const TeamInfo* team(int index) const;
    const BotBinding* binding(int team, int bot) const;
    // Parses ".../TeamN/BotM.bot"; returns null for bots outside the stock TSV layout.
    const BotBinding* bindingForPath(const std::string& botPath) const;
    const BotBinding* bindingForName(const std::string& botName) const;
    // Uses live Bindings.py lookup by botName when Bindings.py loaded; falls back to Stock TSV path lookup otherwise.
    const BotBinding* bindingFor(const std::string& botPath, const std::string& botName) const;

    const AiClassProfile* profileFor(const std::string& aiClassName) const;
    size_t liveBindingCount() const { return bindingsByName_.size(); }
    size_t aiProfileCount() const;

    static bool parseBotPath(const std::string& botPath, int& team, int& bot);

private:
    void seedBuiltinProfiles();

    std::vector<TeamInfo> teams_;
    std::map<std::pair<int, int>, BotBinding> bindings_;
    std::map<std::string, BotBinding> bindingsByName_;
    std::map<std::string, AiClassProfile> profiles_;
    std::set<std::string> builtinProfileNames_;
    bool builtinProfilesSeeded_ = false;
    std::map<std::string, bool> invertibleByName_;
    std::map<std::string, bool> carByName_;
};

}  // namespace ra2
