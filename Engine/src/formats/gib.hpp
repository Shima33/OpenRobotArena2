#pragma once

#include <string>
#include <vector>

namespace ra2::gib {

struct GibDim {
    float x = 0.f;
    int xRel = 0;
    float y = 0.f;
    int yRel = 0;
};

struct GibColor {
    float r = 1.f;
    float g = 1.f;
    float b = 1.f;
    float a = 1.f;
};

struct GibWidget {
    std::string type;
    std::string name;
    std::string filename;
    GibDim pos;
    GibDim size;
    int alignment = 0;
    GibColor foreColor;
    bool visible = true;
};

struct GibDocument {
    std::vector<GibWidget> widgets;
    const GibWidget* findByName(const std::string& name) const;
};

GibDocument parseGibText(const std::string& text);
GibDocument loadGibFile(const std::string& path);

struct StatusMeterRect {
    float x = 0.f;
    float y = 0.f;
    float w = 0.f;
    float h = 0.f;
    int alignment = 0;
    float alpha = 1.f;
    std::string filename;
};

struct StatusMeterLayout {
    float width = 84.f;
    float height = 64.f;
    std::string bgFilename = "common/status_meters.tga";
    StatusMeterRect name{0.f, 0.f, 84.f, 12.f, 18, 1.f, ""};
    StatusMeterRect points{46.f, 51.f, 36.f, 12.f, 17, 1.f, ""};
    StatusMeterRect batteryBar{23.f, 19.f, 52.f, 4.f, 0, 1.f, "common/greenbar.bmp"};
    StatusMeterRect airBar{23.f, 29.f, 52.f, 4.f, 0, 1.f, "common/bluebar.bmp"};
    StatusMeterRect armorBar{49.f, 39.f, 26.f, 4.f, 0, 1.f, "common/redbar.bmp"};
    StatusMeterRect greenDot{29.f, 39.f, 4.f, 4.f, 0, 1.f, "common/greendot.bmp"};
    StatusMeterRect yellowDot{24.f, 39.f, 4.f, 4.f, 0, 1.f, "common/yellowdot.bmp"};
    StatusMeterRect redDot{19.f, 39.f, 4.f, 4.f, 0, 1.f, "common/reddot.bmp"};
};

StatusMeterLayout parseStatusMeterLayout(const GibDocument& doc);
StatusMeterLayout loadStatusMeterLayout(const std::string& path);

struct ImmobilityCountdownLayout {
    float width = 80.f;
    float height = 32.f;
    std::string bgFilename = "common/immobility_warning.tga";
    float textX = 54.f;
    float textY = 15.f;
    float textW = 18.f;
    float textH = 12.f;
    int textAlign = 18;
};

ImmobilityCountdownLayout parseImmobilityCountdownLayout(const GibDocument& doc);
ImmobilityCountdownLayout loadImmobilityCountdownLayout(const std::string& path);

}  // namespace ra2::gib
