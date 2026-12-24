#pragma once
#include <array>
#include <cstdint>
#include <string>
#include <vector>

#include "core/math.hpp"

namespace ra2 {

// Longest bot name across Stock (26), Starcore (28), and DSL (29) rounded up to nearest 10.
inline constexpr int kMaxBotNameLen = 30;

struct BotPoint2 {
    float x = 0.f, y = 0.f;
};

struct BotMesh {
    std::vector<Vec3> points, normals;
    std::vector<float> uvs;  // 2 per vertex
    std::vector<int> indices;
};

struct BotComponent {
    int parent = -1, parentMount = 0, mount = 0;
    Vec3 pos;
    float quat[4] = {0, 0, 0, 1};  // x y z w
    float angle = 0, height = 0;
    int armorId = 1;            // chassis only: armor type index (0=Plastic, 1=Aluminum, 2=Steel, 3=Titanium)
    float armorWeight = 0;      // chassis only: weight of the chosen armor type (Armor_Definitions number 2)
    float armorStrength = 200.f; // chassis only: strength of the chosen armor (.bot tuple[3]; default 200 per FUN_004227d0)
    float surfaceArea = 0.f;    // chassis only: total 3D mesh triangle surface area in m^2 (FUN_0044d710)
    float footprint = 0;        // chassis only: bottom plate polygon area in world units squared
    float chassisHeight = 0.f;  // chassis only: extruded height in meters from .bot header
    std::vector<BotPoint2> bottomPlate, topPlate;  // chassis only: raw blueprint (0..1000) coordinates
    std::vector<std::vector<BotPoint2>> uvPolys;   // chassis only: UV panel polygons in 256x256 pixel space
    std::vector<std::array<int, 5>> uvRects;       // chassis only: [groupId, x0, y0, x1, y1]
    std::vector<std::array<int, 4>> faceGroups;    // chassis only: [groupId, v0, v1, v2]
    std::string type, file;
    bool hasBurstLimits = false;
    float burstStart = 0, burstEnd = 0;
    std::string smartZoneName;
    bool hasMesh = false;       // chassis mesh, or custom mesh on a component
    BotMesh mesh;
    std::vector<uint8_t> chassisTga;  // embedded skin texture (TGA file bytes)
};

struct BotControl {
    std::string name;
    int kind[3] = {0, 0, 0};
    std::vector<int> keys;  // DirectInput scancodes; for an analog control the first is positive, the second negative
};

struct BotLink {
    int component = 0;
    std::string function;  // "Spin Clockwise", "Fire", ...
    int control = 0, axis = 0, invert = 0;
};

struct Bot {
    std::string version, name;
    int weightClass = 0;
    int isStandardBot = 1;
    float orientation = 0;
    std::vector<uint8_t> thumbTga;  // embedded 128x128 32bpp TGA bytes (if present)
    std::vector<BotComponent> components;
    std::vector<BotControl> controls;
    std::vector<BotLink> links;
};

// Parses everything up to and including the component list (controls/links are best-effort).
Bot loadBot(const std::vector<uint8_t>& data);
Bot loadBotFile(const std::string& path);
bool loadBotHeaderAndThumb(const std::string& path, std::string& outName, int& outWeightClass,
                           std::vector<uint8_t>& outThumbTga);

struct BotArmorSpec {
    int id = 1;
    float weight = 12.f;
    float strength = 200.f;
};

bool botHasChassisMesh(const Bot& bot);
std::vector<uint8_t> encodeTga32TopDown(int width, int height, const uint8_t* rgbaTopDown);
std::vector<uint8_t> makeBlankBotBytes(const std::string& name = "");
bool writeBlankBotFile(const std::string& path, const std::string& name = "");
bool updateBotOverviewFile(const std::string& path, const std::string& newName, int newWeightClass,
                           float newOrientation, const std::vector<uint8_t>* newThumbTga = nullptr,
                           const BotArmorSpec* newArmor = nullptr,
                           const std::vector<uint8_t>* newChassisTga = nullptr);
bool saveBotChassisStructureFile(const std::string& path,
                                 const std::vector<BotPoint2>& bottomBp,
                                 const std::vector<BotPoint2>& topBp,
                                 float heightM,
                                 const BotArmorSpec& armor,
                                 int newWeightClass);
bool saveBotComponentsFile(const std::string& path, const Bot& bot, int newWeightClass);
bool saveBotWiringFile(const std::string& path, const Bot& bot);

}  // namespace ra2
