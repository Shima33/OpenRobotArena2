#include "game/paint_shop.hpp"

#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <map>
#include <set>
#include <sstream>
#include <tuple>

namespace ra2::paint {
namespace {

namespace fs = std::filesystem;

std::string toLowerStr(std::string s) {
    for (char& c : s) c = static_cast<char>(std::tolower(static_cast<unsigned char>(c)));
    return s;
}

std::string trimStr(const std::string& s) {
    size_t a = 0;
    while (a < s.size() && (s[a] == ' ' || s[a] == '\t' || s[a] == '\r' || s[a] == '\n')) ++a;
    size_t b = s.size();
    while (b > a && (s[b - 1] == ' ' || s[b - 1] == '\t' || s[b - 1] == '\r' || s[b - 1] == '\n')) --b;
    return s.substr(a, b - a);
}

bool readFileBytes(const std::string& path, std::vector<uint8_t>& out) {
    std::ifstream f(path, std::ios::binary | std::ios::ate);
    if (!f) return false;
    const std::streamsize sz = f.tellg();
    if (sz <= 0) return false;
    out.resize(static_cast<size_t>(sz));
    f.seekg(0, std::ios::beg);
    return static_cast<bool>(f.read(reinterpret_cast<char*>(out.data()), sz));
}

bool atomicWriteBytes(const std::string& path, const std::vector<uint8_t>& bytes) {
    std::error_code mkEc;
    const fs::path p(path);
    if (p.has_parent_path()) fs::create_directories(p.parent_path(), mkEc);
    const std::string tmpPath = path + ".tmp";
    {
        std::ofstream wf(tmpPath, std::ios::binary | std::ios::trunc);
        if (!wf) return false;
        wf.write(reinterpret_cast<const char*>(bytes.data()), static_cast<std::streamsize>(bytes.size()));
        if (!wf.good()) {
            wf.close();
            std::error_code rmEc;
            fs::remove(tmpPath, rmEc);
            return false;
        }
    }
    std::error_code ec;
    fs::rename(tmpPath, path, ec);
    if (ec) {
        ec.clear();
        fs::remove(path, ec);
        ec.clear();
        fs::rename(tmpPath, path, ec);
        if (ec) {
            fs::remove(tmpPath, ec);
            return false;
        }
    }
    return true;
}

uint16_t readU16(const std::vector<uint8_t>& b, size_t off) {
    return static_cast<uint16_t>(b[off]) | (static_cast<uint16_t>(b[off + 1]) << 8);
}

uint32_t readU32(const std::vector<uint8_t>& b, size_t off) {
    return static_cast<uint32_t>(b[off]) |
           (static_cast<uint32_t>(b[off + 1]) << 8) |
           (static_cast<uint32_t>(b[off + 2]) << 16) |
           (static_cast<uint32_t>(b[off + 3]) << 24);
}

int32_t readI32(const std::vector<uint8_t>& b, size_t off) {
    return static_cast<int32_t>(readU32(b, off));
}

void writeU16(std::vector<uint8_t>& b, uint16_t v) {
    b.push_back(static_cast<uint8_t>(v & 0xFF));
    b.push_back(static_cast<uint8_t>((v >> 8) & 0xFF));
}

void writeU32(std::vector<uint8_t>& b, uint32_t v) {
    b.push_back(static_cast<uint8_t>(v & 0xFF));
    b.push_back(static_cast<uint8_t>((v >> 8) & 0xFF));
    b.push_back(static_cast<uint8_t>((v >> 16) & 0xFF));
    b.push_back(static_cast<uint8_t>((v >> 24) & 0xFF));
}

inline void blendSrcOver(uint8_t* dst, float sr, float sg, float sb, float sa) {
    if (sa <= 0.001f) return;
    const float a = std::clamp(sa, 0.f, 1.f);
    const float inv = 1.f - a;
    dst[0] = static_cast<uint8_t>(std::clamp(sr * a + static_cast<float>(dst[0]) * inv + 0.5f, 0.f, 255.f));
    dst[1] = static_cast<uint8_t>(std::clamp(sg * a + static_cast<float>(dst[1]) * inv + 0.5f, 0.f, 255.f));
    dst[2] = static_cast<uint8_t>(std::clamp(sb * a + static_cast<float>(dst[2]) * inv + 0.5f, 0.f, 255.f));
    dst[3] = 255;
}

inline void sampleBilinear(const RgbaImage& img, float fx, float fy, float& r, float& g, float& b, float& a,
                           bool wrapX, bool wrapY) {
    if (img.empty()) { r = g = b = 0.f; a = 0.f; return; }
    auto coord = [](float v, int sz, bool wrap) -> float {
        if (wrap) {
            float m = std::fmod(v, static_cast<float>(sz));
            if (m < 0.f) m += static_cast<float>(sz);
            return m;
        }
        return std::clamp(v, 0.f, static_cast<float>(sz - 1));
    };
    const float sx = coord(fx, img.w, wrapX);
    const float sy = coord(fy, img.h, wrapY);
    int x0 = static_cast<int>(std::floor(sx));
    int y0 = static_cast<int>(std::floor(sy));
    const float tx = sx - static_cast<float>(x0);
    const float ty = sy - static_cast<float>(y0);
    int x1 = x0 + 1;
    int y1 = y0 + 1;
    if (wrapX) { x0 %= img.w; if (x0 < 0) x0 += img.w; x1 %= img.w; if (x1 < 0) x1 += img.w; }
    else { x0 = std::clamp(x0, 0, img.w - 1); x1 = std::clamp(x1, 0, img.w - 1); }
    if (wrapY) { y0 %= img.h; if (y0 < 0) y0 += img.h; y1 %= img.h; if (y1 < 0) y1 += img.h; }
    else { y0 = std::clamp(y0, 0, img.h - 1); y1 = std::clamp(y1, 0, img.h - 1); }

    const uint8_t* p00 = img.px.data() + (static_cast<size_t>(y0) * img.w + x0) * 4u;
    const uint8_t* p10 = img.px.data() + (static_cast<size_t>(y0) * img.w + x1) * 4u;
    const uint8_t* p01 = img.px.data() + (static_cast<size_t>(y1) * img.w + x0) * 4u;
    const uint8_t* p11 = img.px.data() + (static_cast<size_t>(y1) * img.w + x1) * 4u;
    const float w00 = (1.f - tx) * (1.f - ty);
    const float w10 = tx * (1.f - ty);
    const float w01 = (1.f - tx) * ty;
    const float w11 = tx * ty;
    r = p00[0] * w00 + p10[0] * w10 + p01[0] * w01 + p11[0] * w11;
    g = p00[1] * w00 + p10[1] * w10 + p01[1] * w01 + p11[1] * w11;
    b = p00[2] * w00 + p10[2] * w10 + p01[2] * w01 + p11[2] * w11;
    a = p00[3] * w00 + p10[3] * w10 + p01[3] * w01 + p11[3] * w11;
}

inline void sampleNormalized(const RgbaImage& img, float u, float v, bool wrapU, bool wrapV,
                             float& r, float& g, float& b, float& a) {
    if (img.empty()) { r = g = b = a = 0.f; return; }
    const float fx = wrapU ? (u * img.w - 0.5f) : (std::clamp(u, 0.f, 1.f) * std::max(0, img.w - 1));
    const float fy = wrapV ? (v * img.h - 0.5f) : (std::clamp(v, 0.f, 1.f) * std::max(0, img.h - 1));
    sampleBilinear(img, fx, fy, r, g, b, a, wrapU, wrapV);
}

std::array<int, 4> clampRect(int x0, int y0, int x1, int y1, int w, int h) {
    x0 = std::clamp(x0, 0, w - 1);
    y0 = std::clamp(y0, 0, h - 1);
    x1 = std::clamp(x1, 0, w - 1);
    y1 = std::clamp(y1, 0, h - 1);
    if (x0 > x1) std::swap(x0, x1);
    if (y0 > y1) std::swap(y0, y1);
    return {x0, y0, x1, y1};
}

std::array<int, 4> rectFromPoly(const std::vector<BotPoint2>& poly, int w, int h) {
    if (poly.empty()) return {0, 0, 0, 0};
    float x0 = 1e9f, y0 = 1e9f, x1 = -1e9f, y1 = -1e9f;
    for (const auto& p : poly) {
        x0 = std::min(x0, p.x); x1 = std::max(x1, p.x);
        y0 = std::min(y0, p.y); y1 = std::max(y1, p.y);
    }
    return clampRect(static_cast<int>(std::floor(x0)) - 2,
                     static_cast<int>(std::floor(y0)) - 2,
                     static_cast<int>(std::ceil(x1)) + 2,
                     static_cast<int>(std::ceil(y1)) + 2, w, h);
}

std::vector<BotPoint2> convexHull2D(std::vector<BotPoint2> pts) {
    if (pts.size() <= 3) return pts;
    std::sort(pts.begin(), pts.end(), [](const BotPoint2& a, const BotPoint2& b) {
        return (a.x < b.x) || (a.x == b.x && a.y < b.y);
    });
    auto cross = [](const BotPoint2& o, const BotPoint2& a, const BotPoint2& b) {
        return (a.x - o.x) * (b.y - o.y) - (a.y - o.y) * (b.x - o.x);
    };
    std::vector<BotPoint2> h;
    h.reserve(pts.size() * 2);
    for (const auto& p : pts) {
        while (h.size() >= 2 && cross(h[h.size() - 2], h.back(), p) <= 1e-4f) h.pop_back();
        h.push_back(p);
    }
    const size_t lowerSz = h.size() + 1;
    for (size_t i = pts.size(); i-- > 0;) {
        const auto& p = pts[i];
        while (h.size() >= lowerSz && cross(h[h.size() - 2], h.back(), p) <= 1e-4f) h.pop_back();
        h.push_back(p);
    }
    if (!h.empty()) h.pop_back();
    return h;
}

Vec3 cross3(const Vec3& a, const Vec3& b) {
    return {a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x};
}

float dot3(const Vec3& a, const Vec3& b) {
    return a.x * b.x + a.y * b.y + a.z * b.z;
}

Vec3 sub3(const Vec3& a, const Vec3& b) {
    return {a.x - b.x, a.y - b.y, a.z - b.z};
}

Vec3 norm3(const Vec3& v) {
    const float l = std::sqrt(dot3(v, v));
    return l > 1e-6f ? Vec3{v.x / l, v.y / l, v.z / l} : Vec3{0.f, 1.f, 0.f};
}

void drawThickLineGreen(RgbaImage& img, const BotPoint2& a, const BotPoint2& b) {
    const float dx = b.x - a.x;
    const float dy = b.y - a.y;
    const int steps = std::max(1, static_cast<int>(std::ceil(std::hypot(dx, dy) * 2.f)));
    for (int s = 0; s <= steps; ++s) {
        const float t = static_cast<float>(s) / static_cast<float>(steps);
        const int cx = static_cast<int>(std::lround(a.x + dx * t));
        const int cy = static_cast<int>(std::lround(a.y + dy * t));
        for (int oy = -1; oy <= 1; ++oy) {
            const int py = cy + oy;
            if (py < 0 || py >= img.h) continue;
            for (int ox = -1; ox <= 1; ++ox) {
                const int px = cx + ox;
                if (px < 0 || px >= img.w) continue;
                uint8_t* d = img.px.data() + (static_cast<size_t>(py) * img.w + px) * 4u;
                d[0] = 0; d[1] = 255; d[2] = 0; d[3] = 255;
            }
        }
    }
}

std::tuple<int, int, int> sortedTri(int a, int b, int c) {
    if (a > b) std::swap(a, b);
    if (b > c) std::swap(b, c);
    if (a > b) std::swap(a, b);
    return {a, b, c};
}

void hslToRgb(float hDeg, float s, float l, uint8_t& r, uint8_t& g, uint8_t& b) {
    float h = std::fmod(hDeg, 360.f);
    if (h < 0.f) h += 360.f;
    s = std::clamp(s, 0.f, 1.f);
    l = std::clamp(l, 0.f, 1.f);
    const float c = (1.f - std::fabs(2.f * l - 1.f)) * s;
    const float x = c * (1.f - std::fabs(std::fmod(h / 60.f, 2.f) - 1.f));
    const float m = l - c * 0.5f;
    float rf = 0.f, gf = 0.f, bf = 0.f;
    if (h < 60.f) { rf = c; gf = x; }
    else if (h < 120.f) { rf = x; gf = c; }
    else if (h < 180.f) { gf = c; bf = x; }
    else if (h < 240.f) { gf = x; bf = c; }
    else if (h < 300.f) { rf = x; bf = c; }
    else { rf = c; bf = x; }
    r = static_cast<uint8_t>(std::clamp((rf + m) * 255.f + 0.5f, 0.f, 255.f));
    g = static_cast<uint8_t>(std::clamp((gf + m) * 255.f + 0.5f, 0.f, 255.f));
    b = static_cast<uint8_t>(std::clamp((bf + m) * 255.f + 0.5f, 0.f, 255.f));
}

}  // namespace

bool decodeTgaToRgba(const std::vector<uint8_t>& bytes, RgbaImage& out) {
    out = {};
    if (bytes.size() < 18) return false;
    const uint8_t idLen = bytes[0];
    const uint8_t imgType = bytes[2];
    if (imgType != 2 && imgType != 10) return false;
    const int w = static_cast<int>(bytes[12]) | (static_cast<int>(bytes[13]) << 8);
    const int h = static_cast<int>(bytes[14]) | (static_cast<int>(bytes[15]) << 8);
    const int bpp = bytes[16];
    const uint8_t desc = bytes[17];
    if (w <= 0 || h <= 0 || w > 4096 || h > 4096 || (bpp != 24 && bpp != 32)) return false;
    const size_t bytesPerPx = static_cast<size_t>(bpp / 8);
    const size_t dataOff = 18u + idLen;
    if (dataOff >= bytes.size()) return false;
    const bool topDown = (desc & 0x20) != 0;
    const size_t totalPx = static_cast<size_t>(w) * static_cast<size_t>(h);

    out.w = w;
    out.h = h;
    out.px.assign(totalPx * 4u, 255);

    auto writePx = [&](size_t idx, const uint8_t* s) {
        const int y = static_cast<int>(idx / static_cast<size_t>(w));
        const int x = static_cast<int>(idx % static_cast<size_t>(w));
        const int dy = topDown ? y : (h - 1 - y);
        uint8_t* d = out.px.data() + (static_cast<size_t>(dy) * w + x) * 4u;
        d[0] = s[2];
        d[1] = s[1];
        d[2] = s[0];
        d[3] = (bytesPerPx == 4) ? s[3] : 255;
    };

    if (imgType == 2) {
        if (dataOff + totalPx * bytesPerPx > bytes.size()) { out = {}; return false; }
        const uint8_t* src = bytes.data() + dataOff;
        for (size_t i = 0; i < totalPx; ++i) writePx(i, src + i * bytesPerPx);
        return true;
    }

    // RLE true-color (type 10).
    size_t pos = dataOff;
    size_t dstIdx = 0;
    while (dstIdx < totalPx) {
        if (pos >= bytes.size()) { out = {}; return false; }
        const uint8_t hdr = bytes[pos++];
        const size_t count = static_cast<size_t>(hdr & 0x7F) + 1u;
        if (hdr & 0x80) {
            if (pos + bytesPerPx > bytes.size()) { out = {}; return false; }
            const uint8_t* s = bytes.data() + pos;
            pos += bytesPerPx;
            for (size_t k = 0; k < count && dstIdx < totalPx; ++k, ++dstIdx) writePx(dstIdx, s);
        } else {
            if (pos + count * bytesPerPx > bytes.size()) { out = {}; return false; }
            for (size_t k = 0; k < count && dstIdx < totalPx; ++k, ++dstIdx) {
                writePx(dstIdx, bytes.data() + pos);
                pos += bytesPerPx;
            }
        }
    }
    return true;
}

bool decodeBmpToRgba(const std::vector<uint8_t>& bytes, RgbaImage& out) {
    out = {};
    if (bytes.size() < 54 || bytes[0] != 'B' || bytes[1] != 'M') return false;
    const uint32_t pxOff = readU32(bytes, 10);
    const uint32_t dibSize = readU32(bytes, 14);
    if (dibSize < 40 || pxOff >= bytes.size()) return false;
    const int32_t w = readI32(bytes, 18);
    const int32_t hRaw = readI32(bytes, 22);
    const uint16_t planes = readU16(bytes, 26);
    const uint16_t bpp = readU16(bytes, 28);
    const uint32_t compression = readU32(bytes, 30);
    const uint32_t clrUsed = (dibSize >= 40) ? readU32(bytes, 46) : 0;
    if (w <= 0 || hRaw == 0 || w > 4096 || std::abs(hRaw) > 4096 || planes != 1 || compression != 0) return false;
    if (bpp != 8 && bpp != 24 && bpp != 32) return false;

    const bool topDown = (hRaw < 0);
    const int32_t h = topDown ? -hRaw : hRaw;
    const size_t rowStride = ((static_cast<size_t>(w) * bpp + 31u) / 32u) * 4u;
    if (static_cast<size_t>(pxOff) + rowStride * static_cast<size_t>(h) > bytes.size()) return false;

    const uint8_t* palette = nullptr;
    size_t paletteCount = 0;
    if (bpp == 8) {
        const size_t palOff = 14u + dibSize;
        paletteCount = (clrUsed > 0) ? clrUsed : 256u;
        if (palOff + paletteCount * 4u > bytes.size()) return false;
        palette = bytes.data() + palOff;
    }

    out.w = w;
    out.h = h;
    out.px.assign(static_cast<size_t>(w) * static_cast<size_t>(h) * 4u, 255);
    for (int y = 0; y < h; ++y) {
        const int fileRow = topDown ? y : (h - 1 - y);
        const uint8_t* srcRow = bytes.data() + pxOff + static_cast<size_t>(fileRow) * rowStride;
        uint8_t* dstRow = out.px.data() + static_cast<size_t>(y) * w * 4u;
        for (int x = 0; x < w; ++x) {
            uint8_t* d = dstRow + static_cast<size_t>(x) * 4u;
            if (bpp == 8) {
                const uint8_t idx = srcRow[x];
                if (idx < paletteCount) {
                    const uint8_t* pe = palette + static_cast<size_t>(idx) * 4u;
                    d[0] = pe[2]; d[1] = pe[1]; d[2] = pe[0]; d[3] = 255;
                } else {
                    d[0] = d[1] = d[2] = 0; d[3] = 255;
                }
            } else if (bpp == 24) {
                const uint8_t* s = srcRow + static_cast<size_t>(x) * 3u;
                d[0] = s[2]; d[1] = s[1]; d[2] = s[0]; d[3] = 255;
            } else {
                const uint8_t* s = srcRow + static_cast<size_t>(x) * 4u;
                d[0] = s[2]; d[1] = s[1]; d[2] = s[0]; d[3] = s[3];
            }
        }
    }
    return true;
}

bool loadImageFile(const std::string& path, RgbaImage& out) {
    out = {};
    std::vector<uint8_t> bytes;
    if (!readFileBytes(path, bytes)) return false;
    const std::string ext = toLowerStr(fs::path(path).extension().string());
    if (ext == ".tga") return decodeTgaToRgba(bytes, out);
    if (ext == ".bmp") return decodeBmpToRgba(bytes, out);
    if (bytes.size() >= 2 && bytes[0] == 'B' && bytes[1] == 'M') return decodeBmpToRgba(bytes, out);
    return decodeTgaToRgba(bytes, out);
}

bool writeBmp24File(const std::string& path, const RgbaImage& img) {
    if (img.empty()) return false;
    const uint32_t rowStride = ((static_cast<uint32_t>(img.w) * 3u + 3u) / 4u) * 4u;
    const uint32_t imgBytes = rowStride * static_cast<uint32_t>(img.h);
    const uint32_t fileBytes = 54u + imgBytes;

    std::vector<uint8_t> out;
    out.reserve(fileBytes);
    out.push_back('B');
    out.push_back('M');
    writeU32(out, fileBytes);
    writeU16(out, 0);
    writeU16(out, 0);
    writeU32(out, 54u);
    writeU32(out, 40u);
    writeU32(out, static_cast<uint32_t>(img.w));
    writeU32(out, static_cast<uint32_t>(img.h));
    writeU16(out, 1);
    writeU16(out, 24);
    writeU32(out, 0);
    writeU32(out, imgBytes);
    writeU32(out, 2835);
    writeU32(out, 2835);
    writeU32(out, 0);
    writeU32(out, 0);

    const size_t padBytes = static_cast<size_t>(rowStride) - static_cast<size_t>(img.w) * 3u;
    for (int y = img.h - 1; y >= 0; --y) {
        const uint8_t* srcRow = img.px.data() + static_cast<size_t>(y) * img.w * 4u;
        for (int x = 0; x < img.w; ++x) {
            const uint8_t* s = srcRow + static_cast<size_t>(x) * 4u;
            out.push_back(s[2]);  // B
            out.push_back(s[1]);  // G
            out.push_back(s[0]);  // R
        }
        for (size_t p = 0; p < padBytes; ++p) out.push_back(0);
    }
    return atomicWriteBytes(path, out);
}

RgbaImage resizeImageBilinear(const RgbaImage& src, int dstW, int dstH) {
    RgbaImage out;
    if (src.empty() || dstW <= 0 || dstH <= 0) return out;
    if (src.w == dstW && src.h == dstH) return src;
    out.w = dstW;
    out.h = dstH;
    out.px.resize(static_cast<size_t>(dstW) * static_cast<size_t>(dstH) * 4u);
    for (int y = 0; y < dstH; ++y) {
        const float v = (dstH > 1) ? static_cast<float>(y) / static_cast<float>(dstH - 1) : 0.f;
        for (int x = 0; x < dstW; ++x) {
            const float u = (dstW > 1) ? static_cast<float>(x) / static_cast<float>(dstW - 1) : 0.f;
            float r = 0.f, g = 0.f, b = 0.f, a = 255.f;
            sampleNormalized(src, u, v, false, false, r, g, b, a);
            uint8_t* d = out.px.data() + (static_cast<size_t>(y) * dstW + x) * 4u;
            d[0] = static_cast<uint8_t>(std::clamp(r + 0.5f, 0.f, 255.f));
            d[1] = static_cast<uint8_t>(std::clamp(g + 0.5f, 0.f, 255.f));
            d[2] = static_cast<uint8_t>(std::clamp(b + 0.5f, 0.f, 255.f));
            d[3] = static_cast<uint8_t>(std::clamp(a + 0.5f, 0.f, 255.f));
        }
    }
    return out;
}

RgbaImage loadChassisCanvas(const std::vector<uint8_t>& chassisTga) {
    RgbaImage img;
    if (!chassisTga.empty() && decodeTgaToRgba(chassisTga, img) && !img.empty()) {
        if (img.w != kChassisTexSize || img.h != kChassisTexSize) {
            img = resizeImageBilinear(img, kChassisTexSize, kChassisTexSize);
        }
    } else {
        img.w = kChassisTexSize;
        img.h = kChassisTexSize;
        img.px.assign(static_cast<size_t>(kChassisTexSize) * kChassisTexSize * 4u, 255);
    }
    // Retail unpainted skins store A=0; force opaque alpha so src-over blending behaves predictably.
    for (size_t i = 3; i < img.px.size(); i += 4) img.px[i] = 255;
    return img;
}

std::vector<uint8_t> encodeChassisTga(const RgbaImage& canvas) {
    RgbaImage tmp = (canvas.w == kChassisTexSize && canvas.h == kChassisTexSize && !canvas.empty())
        ? canvas
        : (canvas.empty() ? loadChassisCanvas({}) : resizeImageBilinear(canvas, kChassisTexSize, kChassisTexSize));
    for (size_t i = 3; i < tmp.px.size(); i += 4) tmp.px[i] = 255;
    return ra2::encodeTga32TopDown(tmp.w, tmp.h, tmp.px.data());
}

PaintLibrary scanPaintLibrary(const fs::path& assetsRoot) {
    PaintLibrary lib;
    if (assetsRoot.empty()) return lib;
    const fs::path libDir = assetsRoot / "Texture Library";
    std::error_code ec;
    auto sortItems = [](std::vector<LibraryItem>& v) {
        std::sort(v.begin(), v.end(), [](const LibraryItem& a, const LibraryItem& b) {
            return toLowerStr(a.name) < toLowerStr(b.name);
        });
    };

    if (fs::is_directory(libDir, ec)) {
        for (const auto& entry : fs::directory_iterator(libDir, ec)) {
            if (!entry.is_regular_file(ec)) continue;
            const std::string ext = toLowerStr(entry.path().extension().string());
            const std::string fname = entry.path().filename().string();
            if (ext == ".bmp") lib.textureFills.push_back({fname, entry.path().string()});
            else if (ext == ".tga") lib.surfaceLayers.push_back({fname, entry.path().string()});
        }
    }
    sortItems(lib.textureFills);
    sortItems(lib.surfaceLayers);

    const fs::path edgesDir = libDir / "edges";
    ec.clear();
    if (fs::is_directory(edgesDir, ec)) {
        for (const auto& entry : fs::directory_iterator(edgesDir, ec)) {
            if (!entry.is_regular_file(ec)) continue;
            if (toLowerStr(entry.path().extension().string()) != ".txt") continue;
            std::ifstream f(entry.path());
            if (!f) continue;
            EdgeStyle es;
            std::string tgaFile, prevFile;
            std::string line;
            while (std::getline(f, line)) {
                const size_t colon = line.find(':');
                if (colon == std::string::npos) continue;
                const std::string key = toLowerStr(trimStr(line.substr(0, colon)));
                const std::string val = trimStr(line.substr(colon + 1));
                if (key == "filename") tgaFile = val;
                else if (key == "preview") prevFile = val;
                else if (key.find("length ratio") != std::string::npos) {
                    es.lengthRatio = std::max(0.001f, static_cast<float>(std::atof(val.c_str())));
                } else if (key.find("width") != std::string::npos) {
                    es.widthPx = std::clamp(static_cast<float>(std::atof(val.c_str())), 1.f, 64.f);
                }
            }
            if (tgaFile.empty()) continue;
            const fs::path tgaPath = edgesDir / tgaFile;
            if (!fs::exists(tgaPath, ec)) continue;
            es.name = tgaFile;
            es.tgaPath = tgaPath.string();
            if (!prevFile.empty()) {
                const fs::path prevPath = edgesDir / prevFile;
                if (fs::exists(prevPath, ec)) es.previewPath = prevPath.string();
            }
            lib.edgeStyles.push_back(std::move(es));
        }
        std::sort(lib.edgeStyles.begin(), lib.edgeStyles.end(), [](const EdgeStyle& a, const EdgeStyle& b) {
            return toLowerStr(a.name) < toLowerStr(b.name);
        });
    }

    const fs::path decalsDir = libDir / "decals";
    ec.clear();
    if (fs::is_directory(decalsDir, ec)) {
        for (const auto& entry : fs::directory_iterator(decalsDir, ec)) {
            if (!entry.is_regular_file(ec)) continue;
            const std::string ext = toLowerStr(entry.path().extension().string());
            if (ext == ".tga" || ext == ".bmp") {
                lib.decals.push_back({entry.path().filename().string(), entry.path().string()});
            }
        }
    }
    sortItems(lib.decals);
    return lib;
}

std::vector<LibraryItem> scanCustomTextures(const fs::path& customDir, const fs::path& assetsRoot) {
    std::vector<LibraryItem> out;
    std::set<std::string> seen;
    auto scanDir = [&](const fs::path& dir) {
        if (dir.empty()) return;
        std::error_code ec;
        if (!fs::is_directory(dir, ec)) return;
        for (const auto& entry : fs::directory_iterator(dir, ec)) {
            if (!entry.is_regular_file(ec)) continue;
            const std::string ext = toLowerStr(entry.path().extension().string());
            if (ext != ".bmp" && ext != ".tga") continue;
            const std::string fname = entry.path().filename().string();
            const std::string key = toLowerStr(fname);
            if (seen.insert(key).second) {
                out.push_back({fname, entry.path().string()});
            }
        }
    };
    scanDir(customDir);
    if (!assetsRoot.empty()) scanDir(assetsRoot / "Custom Textures");
    std::sort(out.begin(), out.end(), [](const LibraryItem& a, const LibraryItem& b) {
        return toLowerStr(a.name) < toLowerStr(b.name);
    });
    return out;
}

Rgb8 sampleColorPicker(const RgbaImage* pickerImg, float u, float v, float lum01) {
    const float cu = std::clamp(u, 0.f, 1.f);
    const float cv = std::clamp(v, 0.f, 1.f);
    float rf = 255.f, gf = 255.f, bf = 255.f;
    if (pickerImg && !pickerImg->empty()) {
        float af = 255.f;
        sampleNormalized(*pickerImg, cu, cv, false, false, rf, gf, bf, af);
    } else {
        uint8_t r8 = 255, g8 = 255, b8 = 255;
        hslToRgb(cu * 360.f, 1.f - cv, 0.5f, r8, g8, b8);
        rf = r8; gf = g8; bf = b8;
    }
    const float lum = std::clamp(lum01, 0.f, 1.f);
    if (lum <= 0.5f) {
        const float k = lum * 2.f;
        rf *= k; gf *= k; bf *= k;
    } else {
        const float k = (lum - 0.5f) * 2.f;
        rf = rf + (255.f - rf) * k;
        gf = gf + (255.f - gf) * k;
        bf = bf + (255.f - bf) * k;
    }
    return {
        static_cast<uint8_t>(std::clamp(rf + 0.5f, 0.f, 255.f)),
        static_cast<uint8_t>(std::clamp(gf + 0.5f, 0.f, 255.f)),
        static_cast<uint8_t>(std::clamp(bf + 0.5f, 0.f, 255.f))
    };
}

ChassisPanelInfo buildChassisPanels(const BotComponent& chassis) {
    ChassisPanelInfo info;
    const size_t triCount = chassis.mesh.indices.size() / 3u;
    info.triPanel.assign(triCount, -1);

    if (!chassis.uvPolys.empty()) {
        info.uvPolys = chassis.uvPolys;
        const size_t nPanels = info.uvPolys.size();
        info.uvRects.resize(nPanels);
        std::vector<bool> hasRect(nPanels, false);
        for (const auto& rc : chassis.uvRects) {
            const int g = rc[0];
            if (g >= 0 && static_cast<size_t>(g) < nPanels) {
                info.uvRects[static_cast<size_t>(g)] = clampRect(rc[1], rc[2], rc[3], rc[4], kChassisTexSize, kChassisTexSize);
                hasRect[static_cast<size_t>(g)] = true;
            }
        }
        for (size_t g = 0; g < nPanels; ++g) {
            if (!hasRect[g]) {
                info.uvRects[g] = rectFromPoly(info.uvPolys[g], kChassisTexSize, kChassisTexSize);
            }
        }

        // Map triangles to groupId via unordered vertex triplet matching.
        std::map<std::tuple<int, int, int>, int> fgMap;
        for (const auto& fg : chassis.faceGroups) {
            if (fg[0] >= 0 && static_cast<size_t>(fg[0]) < nPanels) {
                fgMap[sortedTri(fg[1], fg[2], fg[3])] = fg[0];
            }
        }
        for (size_t ti = 0; ti < triCount; ++ti) {
            const int i0 = chassis.mesh.indices[ti * 3u];
            const int i1 = chassis.mesh.indices[ti * 3u + 1u];
            const int i2 = chassis.mesh.indices[ti * 3u + 2u];
            auto it = fgMap.find(sortedTri(i0, i1, i2));
            if (it != fgMap.end()) {
                info.triPanel[ti] = it->second;
            } else if (ti < chassis.faceGroups.size() && chassis.faceGroups[ti][0] >= 0 &&
                       static_cast<size_t>(chassis.faceGroups[ti][0]) < nPanels) {
                info.triPanel[ti] = chassis.faceGroups[ti][0];
            }
        }
        return info;
    }

    // Fallback: group triangles by quantized face normal.
    if (triCount == 0 || chassis.mesh.uvs.size() < chassis.mesh.points.size() * 2u) return info;
    std::map<std::tuple<int, int, int>, int> normGroup;
    std::vector<std::vector<BotPoint2>> groupPts;
    for (size_t ti = 0; ti < triCount; ++ti) {
        const int i0 = chassis.mesh.indices[ti * 3u];
        const int i1 = chassis.mesh.indices[ti * 3u + 1u];
        const int i2 = chassis.mesh.indices[ti * 3u + 2u];
        if (i0 < 0 || i1 < 0 || i2 < 0 ||
            static_cast<size_t>(i0) >= chassis.mesh.points.size() ||
            static_cast<size_t>(i1) >= chassis.mesh.points.size() ||
            static_cast<size_t>(i2) >= chassis.mesh.points.size()) continue;
        const Vec3 n = norm3(cross3(sub3(chassis.mesh.points[i1], chassis.mesh.points[i0]),
                                    sub3(chassis.mesh.points[i2], chassis.mesh.points[i0])));
        const auto key = std::make_tuple(
            static_cast<int>(std::lround(n.x * 10.f)),
            static_cast<int>(std::lround(n.y * 10.f)),
            static_cast<int>(std::lround(n.z * 10.f)));
        int gid = 0;
        auto it = normGroup.find(key);
        if (it == normGroup.end()) {
            gid = static_cast<int>(groupPts.size());
            normGroup[key] = gid;
            groupPts.emplace_back();
        } else {
            gid = it->second;
        }
        info.triPanel[ti] = gid;
        for (int vi : {i0, i1, i2}) {
            const float u = chassis.mesh.uvs[static_cast<size_t>(vi) * 2u] * kChassisTexSize;
            const float v = chassis.mesh.uvs[static_cast<size_t>(vi) * 2u + 1u] * kChassisTexSize;
            groupPts[static_cast<size_t>(gid)].push_back({u, v});
        }
    }
    info.uvPolys.reserve(groupPts.size());
    info.uvRects.reserve(groupPts.size());
    for (auto& pts : groupPts) {
        auto hull = convexHull2D(std::move(pts));
        info.uvRects.push_back(rectFromPoly(hull, kChassisTexSize, kChassisTexSize));
        info.uvPolys.push_back(std::move(hull));
    }
    return info;
}

ChassisRayHit raycastChassisMesh(const BotComponent& chassis,
                                 const ChassisPanelInfo& panels,
                                 const Vec3& rayOrigRa2,
                                 const Vec3& rayDirRa2) {
    ChassisRayHit bestFront, bestAny;
    const auto& pts = chassis.mesh.points;
    const auto& nrms = chassis.mesh.normals;
    const auto& uvs = chassis.mesh.uvs;
    const auto& idx = chassis.mesh.indices;
    const size_t triCount = idx.size() / 3u;
    if (triCount == 0 || pts.empty()) return bestFront;

    const float dirLen = std::sqrt(dot3(rayDirRa2, rayDirRa2));
    if (dirLen < 1e-6f) return bestFront;
    const Vec3 dir{rayDirRa2.x / dirLen, rayDirRa2.y / dirLen, rayDirRa2.z / dirLen};

    for (size_t ti = 0; ti < triCount; ++ti) {
        const int i0 = idx[ti * 3u];
        const int i1 = idx[ti * 3u + 1u];
        const int i2 = idx[ti * 3u + 2u];
        if (i0 < 0 || i1 < 0 || i2 < 0 ||
            static_cast<size_t>(i0) >= pts.size() ||
            static_cast<size_t>(i1) >= pts.size() ||
            static_cast<size_t>(i2) >= pts.size()) continue;

        const Vec3& v0 = pts[i0];
        const Vec3& v1 = pts[i1];
        const Vec3& v2 = pts[i2];
        const Vec3 e1 = sub3(v1, v0);
        const Vec3 e2 = sub3(v2, v0);
        const Vec3 h = cross3(dir, e2);
        const float a = dot3(e1, h);
        if (std::fabs(a) < 1e-6f) continue;
        const float f = 1.f / a;
        const Vec3 s = sub3(rayOrigRa2, v0);
        const float bu = f * dot3(s, h);
        if (bu < -1e-4f || bu > 1.0001f) continue;
        const Vec3 q = cross3(s, e1);
        const float bv = f * dot3(dir, q);
        if (bv < -1e-4f || bu + bv > 1.0001f) continue;
        const float t = f * dot3(e2, q);
        if (t <= 1e-4f) continue;

        const float bw = 1.f - bu - bv;
        Vec3 navg{0.f, 1.f, 0.f};
        if (static_cast<size_t>(i0) < nrms.size() && static_cast<size_t>(i1) < nrms.size() &&
            static_cast<size_t>(i2) < nrms.size()) {
            navg = norm3({nrms[i0].x + nrms[i1].x + nrms[i2].x,
                          nrms[i0].y + nrms[i1].y + nrms[i2].y,
                          nrms[i0].z + nrms[i1].z + nrms[i2].z});
        } else {
            navg = norm3(cross3(e1, e2));
        }

        float hu = 0.f, hv = 0.f;
        if (uvs.size() >= pts.size() * 2u) {
            hu = bw * uvs[i0 * 2u] + bu * uvs[i1 * 2u] + bv * uvs[i2 * 2u];
            hv = bw * uvs[i0 * 2u + 1u] + bu * uvs[i1 * 2u + 1u] + bv * uvs[i2 * 2u + 1u];
        }

        const int pIdx = (ti < panels.triPanel.size()) ? panels.triPanel[ti] : -1;
        ChassisRayHit cand;
        cand.hit = true;
        cand.t = t;
        cand.panelIdx = pIdx;
        cand.triIdx = static_cast<int>(ti);
        cand.u = hu;
        cand.v = hv;
        cand.posRa2 = {rayOrigRa2.x + dir.x * t, rayOrigRa2.y + dir.y * t, rayOrigRa2.z + dir.z * t};
        cand.normalRa2 = navg;

        if (dot3(navg, dir) < 0.05f && t < bestFront.t) bestFront = cand;
        if (t < bestAny.t) bestAny = cand;
    }
    return bestFront.hit ? bestFront : bestAny;
}

void applyColorFillPanel(RgbaImage& canvas, const ChassisPanelInfo& panels, int panelIdx, Rgb8 col) {
    if (canvas.empty() || panelIdx < 0 || static_cast<size_t>(panelIdx) >= panels.uvRects.size()) return;
    const auto rc = clampRect(panels.uvRects[panelIdx][0], panels.uvRects[panelIdx][1],
                              panels.uvRects[panelIdx][2], panels.uvRects[panelIdx][3],
                              canvas.w, canvas.h);
    for (int y = rc[1]; y <= rc[3]; ++y) {
        uint8_t* row = canvas.px.data() + static_cast<size_t>(y) * canvas.w * 4u;
        for (int x = rc[0]; x <= rc[2]; ++x) {
            uint8_t* d = row + static_cast<size_t>(x) * 4u;
            d[0] = col.r; d[1] = col.g; d[2] = col.b; d[3] = 255;
        }
    }
}

void applyColorFillAll(RgbaImage& canvas, const ChassisPanelInfo& /*panels*/, Rgb8 col) {
    if (canvas.empty()) return;
    const size_t nPx = static_cast<size_t>(canvas.w) * static_cast<size_t>(canvas.h);
    for (size_t i = 0; i < nPx; ++i) {
        uint8_t* d = canvas.px.data() + i * 4u;
        d[0] = col.r; d[1] = col.g; d[2] = col.b; d[3] = 255;
    }
}

void applyTextureFillPanel(RgbaImage& canvas, const ChassisPanelInfo& panels, int panelIdx, const RgbaImage& tex) {
    if (canvas.empty() || tex.empty() || panelIdx < 0 || static_cast<size_t>(panelIdx) >= panels.uvRects.size()) return;
    const auto rc = clampRect(panels.uvRects[panelIdx][0], panels.uvRects[panelIdx][1],
                              panels.uvRects[panelIdx][2], panels.uvRects[panelIdx][3],
                              canvas.w, canvas.h);
    const float spanX = static_cast<float>(std::max(1, rc[2] - rc[0]));
    const float spanY = static_cast<float>(std::max(1, rc[3] - rc[1]));
    for (int y = rc[1]; y <= rc[3]; ++y) {
        const float v = static_cast<float>(y - rc[1]) / spanY;
        uint8_t* dRow = canvas.px.data() + static_cast<size_t>(y) * canvas.w * 4u;
        for (int x = rc[0]; x <= rc[2]; ++x) {
            const float u = static_cast<float>(x - rc[0]) / spanX;
            float sr = 0.f, sg = 0.f, sb = 0.f, sa = 255.f;
            sampleNormalized(tex, u, v, false, false, sr, sg, sb, sa);
            uint8_t* d = dRow + static_cast<size_t>(x) * 4u;
            d[0] = static_cast<uint8_t>(std::clamp(sr + 0.5f, 0.f, 255.f));
            d[1] = static_cast<uint8_t>(std::clamp(sg + 0.5f, 0.f, 255.f));
            d[2] = static_cast<uint8_t>(std::clamp(sb + 0.5f, 0.f, 255.f));
            d[3] = 255;
        }
    }
}

void applyTextureFillAll(RgbaImage& canvas, const ChassisPanelInfo& /*panels*/, const RgbaImage& tex) {
    if (canvas.empty() || tex.empty()) return;
    const float spanX = static_cast<float>(std::max(1, canvas.w - 1));
    const float spanY = static_cast<float>(std::max(1, canvas.h - 1));
    for (int y = 0; y < canvas.h; ++y) {
        const float v = static_cast<float>(y) / spanY;
        uint8_t* dRow = canvas.px.data() + static_cast<size_t>(y) * canvas.w * 4u;
        for (int x = 0; x < canvas.w; ++x) {
            const float u = static_cast<float>(x) / spanX;
            float sr = 0.f, sg = 0.f, sb = 0.f, sa = 255.f;
            sampleNormalized(tex, u, v, false, false, sr, sg, sb, sa);
            uint8_t* d = dRow + static_cast<size_t>(x) * 4u;
            d[0] = static_cast<uint8_t>(std::clamp(sr + 0.5f, 0.f, 255.f));
            d[1] = static_cast<uint8_t>(std::clamp(sg + 0.5f, 0.f, 255.f));
            d[2] = static_cast<uint8_t>(std::clamp(sb + 0.5f, 0.f, 255.f));
            d[3] = 255;
        }
    }
}

void applySurfaceLayerPanel(RgbaImage& canvas, const ChassisPanelInfo& panels, int panelIdx, const RgbaImage& layer) {
    if (canvas.empty() || layer.empty() || panelIdx < 0 || static_cast<size_t>(panelIdx) >= panels.uvRects.size()) return;
    const auto rc = clampRect(panels.uvRects[panelIdx][0], panels.uvRects[panelIdx][1],
                              panels.uvRects[panelIdx][2], panels.uvRects[panelIdx][3],
                              canvas.w, canvas.h);
    const float spanX = static_cast<float>(std::max(1, rc[2] - rc[0]));
    const float spanY = static_cast<float>(std::max(1, rc[3] - rc[1]));
    for (int y = rc[1]; y <= rc[3]; ++y) {
        const float v = static_cast<float>(y - rc[1]) / spanY;
        uint8_t* dRow = canvas.px.data() + static_cast<size_t>(y) * canvas.w * 4u;
        for (int x = rc[0]; x <= rc[2]; ++x) {
            const float u = static_cast<float>(x - rc[0]) / spanX;
            float sr = 0.f, sg = 0.f, sb = 0.f, sa = 0.f;
            sampleNormalized(layer, u, v, false, false, sr, sg, sb, sa);
            blendSrcOver(dRow + static_cast<size_t>(x) * 4u, sr, sg, sb, sa / 255.f);
        }
    }
}

void applySurfaceLayerAll(RgbaImage& canvas, const ChassisPanelInfo& /*panels*/, const RgbaImage& layer) {
    if (canvas.empty() || layer.empty()) return;
    const float spanX = static_cast<float>(std::max(1, canvas.w - 1));
    const float spanY = static_cast<float>(std::max(1, canvas.h - 1));
    for (int y = 0; y < canvas.h; ++y) {
        const float v = static_cast<float>(y) / spanY;
        uint8_t* dRow = canvas.px.data() + static_cast<size_t>(y) * canvas.w * 4u;
        for (int x = 0; x < canvas.w; ++x) {
            const float u = static_cast<float>(x) / spanX;
            float sr = 0.f, sg = 0.f, sb = 0.f, sa = 0.f;
            sampleNormalized(layer, u, v, false, false, sr, sg, sb, sa);
            blendSrcOver(dRow + static_cast<size_t>(x) * 4u, sr, sg, sb, sa / 255.f);
        }
    }
}

void applyEdgeLinePanel(RgbaImage& canvas, const ChassisPanelInfo& panels, int panelIdx,
                        const EdgeStyle& style, const RgbaImage& edgeTex) {
    if (canvas.empty() || edgeTex.empty() || panelIdx < 0 ||
        static_cast<size_t>(panelIdx) >= panels.uvPolys.size()) return;
    const auto& poly = panels.uvPolys[panelIdx];
    const size_t n = poly.size();
    if (n < 2) return;

    double area2 = 0.0;
    for (size_t i = 0; i < n; ++i) {
        const BotPoint2& p = poly[i];
        const BotPoint2& q = poly[(i + 1) % n];
        area2 += static_cast<double>(p.x) * q.y - static_cast<double>(q.x) * p.y;
    }
    const float sign = (area2 >= 0.0) ? 1.f : -1.f;
    const float hw = std::clamp(style.widthPx, 1.f, 64.f);
    const float lenRatio = std::max(0.001f, style.lengthRatio);

    for (size_t i = 0; i < n; ++i) {
        const BotPoint2& A = poly[i];
        const BotPoint2& B = poly[(i + 1) % n];
        const float ex = B.x - A.x;
        const float ey = B.y - A.y;
        const float len = std::hypot(ex, ey);
        if (len < 0.5f) continue;

        const float tx = ex / len;
        const float ty = ey / len;
        // Inward normal in top-down pixel space (x right, y down).
        const float nx = -ty * sign;
        const float ny = tx * sign;

        const float c0x = A.x - nx * hw, c0y = A.y - ny * hw;
        const float c1x = A.x + nx * hw, c1y = A.y + ny * hw;
        const float c2x = B.x - nx * hw, c2y = B.y - ny * hw;
        const float c3x = B.x + nx * hw, c3y = B.y + ny * hw;
        const int x0 = std::clamp(static_cast<int>(std::floor(std::min({c0x, c1x, c2x, c3x}))), 0, canvas.w - 1);
        const int y0 = std::clamp(static_cast<int>(std::floor(std::min({c0y, c1y, c2y, c3y}))), 0, canvas.h - 1);
        const int x1 = std::clamp(static_cast<int>(std::ceil(std::max({c0x, c1x, c2x, c3x}))), 0, canvas.w - 1);
        const int y1 = std::clamp(static_cast<int>(std::ceil(std::max({c0y, c1y, c2y, c3y}))), 0, canvas.h - 1);

        for (int py = y0; py <= y1; ++py) {
            const float ry = static_cast<float>(py) + 0.5f - A.y;
            uint8_t* row = canvas.px.data() + static_cast<size_t>(py) * canvas.w * 4u;
            for (int px = x0; px <= x1; ++px) {
                const float rx = static_cast<float>(px) + 0.5f - A.x;
                const float s = rx * tx + ry * ty;
                if (s < 0.f || s > len) continue;
                const float d = rx * nx + ry * ny;
                if (d < -hw || d > hw) continue;
                const float uRaw = s * lenRatio;
                const float u = uRaw - std::floor(uRaw);
                const float v = std::clamp((d + hw) / (2.f * hw), 0.f, 1.f);
                float sr = 0.f, sg = 0.f, sb = 0.f, sa = 0.f;
                sampleNormalized(edgeTex, u, v, true, false, sr, sg, sb, sa);
                blendSrcOver(row + static_cast<size_t>(px) * 4u, sr, sg, sb, sa / 255.f);
            }
        }
    }
}

void applyEdgeLineAll(RgbaImage& canvas, const ChassisPanelInfo& panels,
                      const EdgeStyle& style, const RgbaImage& edgeTex) {
    for (size_t i = 0; i < panels.uvPolys.size(); ++i) {
        applyEdgeLinePanel(canvas, panels, static_cast<int>(i), style, edgeTex);
    }
}

void applyDecal(RgbaImage& canvas, const ChassisPanelInfo& panels, int panelIdx,
                float centerUpx, float centerVpx, float size01,
                const RgbaImage& decalTex, float angleRad) {
    if (canvas.empty() || decalTex.empty() || panelIdx < 0 ||
        static_cast<size_t>(panelIdx) >= panels.uvRects.size()) return;
    const auto clip = clampRect(panels.uvRects[panelIdx][0], panels.uvRects[panelIdx][1],
                                panels.uvRects[panelIdx][2], panels.uvRects[panelIdx][3],
                                canvas.w, canvas.h);
    const float sc = 0.25f + std::clamp(size01, 0.f, 1.f) * 1.25f;
    const float hx = 0.5f * static_cast<float>(decalTex.w) * sc;
    const float hy = 0.5f * static_cast<float>(decalTex.h) * sc;
    if (hx < 0.5f || hy < 0.5f) return;

    const float ca = std::cos(angleRad);
    const float sa = std::sin(angleRad);
    const float boundR = std::hypot(hx, hy) + 1.f;
    const int x0 = std::max(clip[0], static_cast<int>(std::floor(centerUpx - boundR)));
    const int y0 = std::max(clip[1], static_cast<int>(std::floor(centerVpx - boundR)));
    const int x1 = std::min(clip[2], static_cast<int>(std::ceil(centerUpx + boundR)));
    const int y1 = std::min(clip[3], static_cast<int>(std::ceil(centerVpx + boundR)));

    for (int py = y0; py <= y1; ++py) {
        const float dy = static_cast<float>(py) + 0.5f - centerVpx;
        uint8_t* row = canvas.px.data() + static_cast<size_t>(py) * canvas.w * 4u;
        for (int px = x0; px <= x1; ++px) {
            const float dx = static_cast<float>(px) + 0.5f - centerUpx;
            // Inverse rotate into decal-local coordinates.
            const float lx = dx * ca + dy * sa;
            const float ly = -dx * sa + dy * ca;
            if (lx < -hx || lx > hx || ly < -hy || ly > hy) continue;
            const float u = (lx + hx) / (2.f * hx);
            const float v = (ly + hy) / (2.f * hy);
            float sr = 0.f, sg = 0.f, sb = 0.f, alpha = 0.f;
            sampleNormalized(decalTex, u, v, false, false, sr, sg, sb, alpha);
            blendSrcOver(row + static_cast<size_t>(px) * 4u, sr, sg, sb, alpha / 255.f);
        }
    }
}

RgbaImage generatePaintTemplate(const ChassisPanelInfo& panels) {
    RgbaImage img;
    img.w = kChassisTexSize;
    img.h = kChassisTexSize;
    const size_t nPx = static_cast<size_t>(kChassisTexSize) * kChassisTexSize;
    img.px.resize(nPx * 4u);
    for (size_t i = 0; i < nPx; ++i) {
        img.px[i * 4u + 0] = 255;
        img.px[i * 4u + 1] = 0;
        img.px[i * 4u + 2] = 0;
        img.px[i * 4u + 3] = 255;
    }
    for (const auto& poly : panels.uvPolys) {
        const size_t n = poly.size();
        if (n < 2) continue;
        for (size_t i = 0; i < n; ++i) {
            drawThickLineGreen(img, poly[i], poly[(i + 1) % n]);
        }
    }
    return img;
}

bool exportPaintTemplate(const std::string& outBmpPath,
                         const ChassisPanelInfo& panels,
                         const RgbaImage* currentCanvas) {
    if (currentCanvas && !currentCanvas->empty()) {
        return writeBmp24File(outBmpPath, *currentCanvas);
    }
    const RgbaImage tmpl = generatePaintTemplate(panels);
    return writeBmp24File(outBmpPath, tmpl);
}

bool importCustomPaint(const std::string& imgPath, RgbaImage& outCanvas) {
    RgbaImage loaded;
    if (!loadImageFile(imgPath, loaded) || loaded.empty()) return false;
    if (loaded.w != kChassisTexSize || loaded.h != kChassisTexSize) {
        loaded = resizeImageBilinear(loaded, kChassisTexSize, kChassisTexSize);
    }
    for (size_t i = 3; i < loaded.px.size(); i += 4) loaded.px[i] = 255;
    outCanvas = std::move(loaded);
    return true;
}

}  // namespace ra2::paint
