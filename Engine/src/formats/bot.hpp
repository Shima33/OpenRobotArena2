#pragma once
#include <cstdint>
#include <string>
#include <vector>

#include "core/math.hpp"

namespace ra2 {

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
    float orientation = 0;
    std::vector<BotComponent> components;
    std::vector<BotControl> controls;
    std::vector<BotLink> links;
};

// Parses everything up to and including the component list (controls/links are not needed for display).
Bot loadBot(const std::vector<uint8_t>& data);
Bot loadBotFile(const std::string& path);

}  // namespace ra2
