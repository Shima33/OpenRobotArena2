#pragma once

#include <array>
#include <cstdint>
#include <filesystem>
#include <string>
#include <vector>

#include "formats/bot.hpp"

namespace ra2::paint {

inline constexpr int kChassisTexSize = 256;

struct Rgb8 {
    uint8_t r = 255;
    uint8_t g = 255;
    uint8_t b = 255;
};

struct RgbaImage {
    int w = 0;
    int h = 0;
    std::vector<uint8_t> px;  // top-down RGBA8888
    bool empty() const { return w <= 0 || h <= 0 || px.size() < static_cast<size_t>(w) * static_cast<size_t>(h) * 4u; }
};

enum class PaintEffect : int {
    ColorFill = 0,
    TextureFill = 1,
    SurfaceLayers = 2,
    EdgeLines = 3,
    Decals = 4
};

struct LibraryItem {
    std::string name;
    std::string fullPath;
};

struct EdgeStyle {
    std::string name;
    std::string tgaPath;
    std::string previewPath;
    float lengthRatio = 0.1f;
    float widthPx = 5.f;
};

struct PaintLibrary {
    std::vector<LibraryItem> textureFills;
    std::vector<LibraryItem> surfaceLayers;
    std::vector<EdgeStyle> edgeStyles;
    std::vector<LibraryItem> decals;
};

struct ChassisPanelInfo {
    std::vector<std::vector<BotPoint2>> uvPolys;
    std::vector<std::array<int, 4>> uvRects;  // [x0, y0, x1, y1] indexed by panel 0..N-1
    std::vector<int> triPanel;                // panel index per mesh triangle
};

struct ChassisRayHit {
    bool hit = false;
    float t = 1e9f;
    int panelIdx = -1;
    int triIdx = -1;
    float u = 0.f;
    float v = 0.f;
    Vec3 posRa2{};
    Vec3 normalRa2{};
};

// Image decoding / encoding / resizing
bool decodeTgaToRgba(const std::vector<uint8_t>& bytes, RgbaImage& out);
bool decodeBmpToRgba(const std::vector<uint8_t>& bytes, RgbaImage& out);
bool loadImageFile(const std::string& path, RgbaImage& out);
bool writeBmp24File(const std::string& path, const RgbaImage& img);
RgbaImage resizeImageBilinear(const RgbaImage& src, int dstW, int dstH);
RgbaImage loadChassisCanvas(const std::vector<uint8_t>& chassisTga);
std::vector<uint8_t> encodeChassisTga(const RgbaImage& canvas);

// Asset scanning
PaintLibrary scanPaintLibrary(const std::filesystem::path& assetsRoot);
std::vector<LibraryItem> scanCustomTextures(const std::filesystem::path& customDir,
                                            const std::filesystem::path& assetsRoot);

// Color picker sampling
Rgb8 sampleColorPicker(const RgbaImage* pickerImg, float u, float v, float lum01);

// Panel topology & 3D mesh picking
ChassisPanelInfo buildChassisPanels(const BotComponent& chassis);
ChassisRayHit raycastChassisMesh(const BotComponent& chassis,
                                 const ChassisPanelInfo& panels,
                                 const Vec3& rayOrigRa2,
                                 const Vec3& rayDirRa2);

// Paint effects (verified against stock TextureA/B/C UV templates)
void applyColorFillPanel(RgbaImage& canvas, const ChassisPanelInfo& panels, int panelIdx, Rgb8 col);
void applyColorFillAll(RgbaImage& canvas, const ChassisPanelInfo& panels, Rgb8 col);

void applyTextureFillPanel(RgbaImage& canvas, const ChassisPanelInfo& panels, int panelIdx, const RgbaImage& tex);
void applyTextureFillAll(RgbaImage& canvas, const ChassisPanelInfo& panels, const RgbaImage& tex);

void applySurfaceLayerPanel(RgbaImage& canvas, const ChassisPanelInfo& panels, int panelIdx, const RgbaImage& layer);
void applySurfaceLayerAll(RgbaImage& canvas, const ChassisPanelInfo& panels, const RgbaImage& layer);

void applyEdgeLinePanel(RgbaImage& canvas, const ChassisPanelInfo& panels, int panelIdx,
                        const EdgeStyle& style, const RgbaImage& edgeTex);
void applyEdgeLineAll(RgbaImage& canvas, const ChassisPanelInfo& panels,
                      const EdgeStyle& style, const RgbaImage& edgeTex);

void applyDecal(RgbaImage& canvas, const ChassisPanelInfo& panels, int panelIdx,
                float centerUpx, float centerVpx, float size01,
                const RgbaImage& decalTex, float angleRad = 0.f);

// Template export & custom paint import
RgbaImage generatePaintTemplate(const ChassisPanelInfo& panels);
bool exportPaintTemplate(const std::string& outBmpPath,
                         const ChassisPanelInfo& panels,
                         const RgbaImage* currentCanvas = nullptr);
bool importCustomPaint(const std::string& imgPath, RgbaImage& outCanvas);

}  // namespace ra2::paint
