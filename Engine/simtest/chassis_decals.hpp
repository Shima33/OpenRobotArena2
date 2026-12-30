#pragma once
// Texture-space combat decal stamping directly onto a robot's existing 256x256 chassis TGA atlas.
// Pure C++ (no raylib dependency): zero extra draw calls/vertices, automatic dent alignment, lazy CPU buffers.

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <unordered_map>
#include <vector>

#include "core/math.hpp"

namespace ra2fx {

struct DecalBitmap {
    int w = 0, h = 0;
    std::vector<std::uint8_t> rgba;

    static bool decodeTga(const std::vector<std::uint8_t>& d, bool forceOpaque, DecalBitmap& out) {
        out = {};
        if (d.size() < 18) return false;
        const int imgType = d[2];
        const int w = d[12] | (d[13] << 8);
        const int h = d[14] | (d[15] << 8);
        const int bpp = d[16];
        const int bytes = bpp / 8;
        if (imgType != 2 || (bpp != 24 && bpp != 32) || w <= 0 || h <= 0 || w > 4096 || h > 4096) return false;
        const size_t dataOff = 18u + static_cast<size_t>(d[0]);
        const size_t pixelBytes = static_cast<size_t>(w) * static_cast<size_t>(h) * static_cast<size_t>(bytes);
        if (d.size() < dataOff + pixelBytes) return false;

        out.w = w;
        out.h = h;
        out.rgba.resize(static_cast<size_t>(w) * static_cast<size_t>(h) * 4u);
        const bool topDown = (d[17] & 0x20) != 0;
        const std::uint8_t* src = d.data() + dataOff;
        for (int y = 0; y < h; ++y) {
            const int dy = topDown ? y : (h - 1 - y);
            for (int x = 0; x < w; ++x) {
                const std::uint8_t* s = src + (static_cast<size_t>(y) * w + x) * bytes;
                std::uint8_t* o = out.rgba.data() + (static_cast<size_t>(dy) * w + x) * 4u;
                o[0] = s[2];
                o[1] = s[1];
                o[2] = s[0];
                o[3] = (!forceOpaque && bytes == 4) ? s[3] : 255;
            }
        }
        return true;
    }
};

struct ChassisDecalTri {
    ra2::Vec3 p0{}, p1{}, p2{}, n{};
    float u0 = 0.f, v0 = 0.f, u1 = 0.f, v1 = 0.f, u2 = 0.f, v2 = 0.f;
    int island = 0;
};

struct ChassisDecals {
    static constexpr int kMaxStampsPerBot = 64;
    static constexpr float kMinStampCooldown = 0.08f;
    static constexpr int kMaxIslandMaskDim = 256;

    std::vector<ChassisDecalTri> tris;
    int texW = 0, texH = 0;
    int islandW = 0, islandH = 0;
    std::vector<std::uint8_t> curPixels;
    std::vector<std::int16_t> pixelIsland;
    int dirtyX0 = 0, dirtyY0 = 0, dirtyX1 = -1, dirtyY1 = -1;
    int stampCount = 0;
    float lastStampTime = -1.f;
    bool dirty = false;
    bool hasStamps = false;
    std::uint32_t rng = 0x42c91a7fu;

    void clear() {
        tris.clear();
        texW = 0;
        texH = 0;
        islandW = 0;
        islandH = 0;
        curPixels.clear();
        pixelIsland.clear();
        dirtyX0 = dirtyY0 = 0;
        dirtyX1 = dirtyY1 = -1;
        stampCount = 0;
        lastStampTime = -1.f;
        dirty = false;
        hasStamps = false;
    }

    void clearDirtyRect() {
        dirtyX0 = dirtyY0 = 0;
        dirtyX1 = dirtyY1 = -1;
        dirty = false;
    }

    bool extractDirtyRect(int& outX, int& outY, int& outW, int& outH, std::vector<std::uint8_t>& outPixels) const {
        if (texW <= 0 || texH <= 0 || curPixels.size() != static_cast<size_t>(texW) * texH * 4u) return false;
        if (dirtyX1 < dirtyX0 || dirtyY1 < dirtyY0) {
            outX = 0; outY = 0; outW = texW; outH = texH;
            return false;  // caller should upload full curPixels
        }
        const int x0 = std::clamp(dirtyX0, 0, texW - 1);
        const int y0 = std::clamp(dirtyY0, 0, texH - 1);
        const int x1 = std::clamp(dirtyX1, x0, texW - 1);
        const int y1 = std::clamp(dirtyY1, y0, texH - 1);
        const int rw = x1 - x0 + 1;
        const int rh = y1 - y0 + 1;
        if (rw >= texW && rh >= texH) {
            outX = 0; outY = 0; outW = texW; outH = texH;
            return false;  // full-texture upload is direct
        }
        outX = x0; outY = y0; outW = rw; outH = rh;
        outPixels.resize(static_cast<size_t>(rw) * rh * 4u);
        const size_t rowBytes = static_cast<size_t>(rw) * 4u;
        const size_t fullStride = static_cast<size_t>(texW) * 4u;
        for (int r = 0; r < rh; ++r) {
            const std::uint8_t* src = curPixels.data() + static_cast<size_t>(y0 + r) * fullStride + static_cast<size_t>(x0) * 4u;
            std::copy_n(src, rowBytes, outPixels.data() + static_cast<size_t>(r) * rowBytes);
        }
        return true;
    }

    bool valid() const { return !tris.empty() && texW > 0 && texH > 0; }

    void releaseCpuCache() {
        if (!hasStamps && !dirty) {
            std::vector<std::uint8_t>().swap(curPixels);
            std::vector<std::int16_t>().swap(pixelIsland);
        }
    }

    void initFromMesh(const float* vertices, const float* texcoords, int vertexCount, int width, int height) {
        clear();
        if (!vertices || !texcoords || vertexCount < 3 || width <= 0 || height <= 0) return;
        texW = width;
        texH = height;

        for (int tri = 0; tri + 2 < vertexCount; tri += 3) {
            ChassisDecalTri t;
            t.p0 = {vertices[(tri + 0) * 3], vertices[(tri + 0) * 3 + 1], vertices[(tri + 0) * 3 + 2]};
            t.p1 = {vertices[(tri + 1) * 3], vertices[(tri + 1) * 3 + 1], vertices[(tri + 1) * 3 + 2]};
            t.p2 = {vertices[(tri + 2) * 3], vertices[(tri + 2) * 3 + 1], vertices[(tri + 2) * 3 + 2]};
            t.u0 = texcoords[(tri + 0) * 2]; t.v0 = texcoords[(tri + 0) * 2 + 1];
            t.u1 = texcoords[(tri + 1) * 2]; t.v1 = texcoords[(tri + 1) * 2 + 1];
            t.u2 = texcoords[(tri + 2) * 2]; t.v2 = texcoords[(tri + 2) * 2 + 1];

            const ra2::Vec3 e1{t.p1.x - t.p0.x, t.p1.y - t.p0.y, t.p1.z - t.p0.z};
            const ra2::Vec3 e2{t.p2.x - t.p0.x, t.p2.y - t.p0.y, t.p2.z - t.p0.z};
            // Outward normal for {1, 1, -1}-wound chassis triangles is e2 x e1.
            const ra2::Vec3 cr{e2.y * e1.z - e2.z * e1.y, e2.z * e1.x - e2.x * e1.z, e2.x * e1.y - e2.y * e1.x};
            const float nLen = std::sqrt(cr.x * cr.x + cr.y * cr.y + cr.z * cr.z);
            const float uvArea = std::fabs((t.u1 - t.u0) * (t.v2 - t.v0) - (t.u2 - t.u0) * (t.v1 - t.v0));
            if (nLen <= 1e-6f || uvArea <= 1e-7f) continue;
            t.n = {cr.x / nLen, cr.y / nLen, cr.z / nLen};
            tris.push_back(t);
        }
        if (tris.empty()) {
            texW = texH = 0;
            return;
        }

        // Group connected triangles that share any UV vertex into islands so stamps do not bleed across panels.
        const int nTris = static_cast<int>(tris.size());
        std::vector<int> parent(nTris);
        for (int i = 0; i < nTris; ++i) parent[i] = i;
        auto findRoot = [&](int x) {
            while (parent[x] != x) {
                parent[x] = parent[parent[x]];
                x = parent[x];
            }
            return x;
        };
        auto unite = [&](int a, int b) {
            a = findRoot(a);
            b = findRoot(b);
            if (a != b) parent[b] = a;
        };
        // O(nTris) quantized-UV spatial hash to group connected triangles sharing any UV vertex into islands.
        auto uvKey = [](float u, float v) -> std::uint64_t {
            const std::int64_t qu = static_cast<std::int64_t>(std::llround(u * 1000.0f));
            const std::int64_t qv = static_cast<std::int64_t>(std::llround(v * 1000.0f));
            return (static_cast<std::uint64_t>(qu) << 32) ^ (static_cast<std::uint64_t>(qv) & 0xFFFFFFFFULL);
        };
        std::unordered_map<std::uint64_t, int> uvOwner;
        uvOwner.reserve(static_cast<size_t>(nTris) * 3u);
        for (int i = 0; i < nTris; ++i) {
            const float au[3] = {tris[i].u0, tris[i].u1, tris[i].u2};
            const float av[3] = {tris[i].v0, tris[i].v1, tris[i].v2};
            for (int ka = 0; ka < 3; ++ka) {
                const std::uint64_t k = uvKey(au[ka], av[ka]);
                auto [it, inserted] = uvOwner.emplace(k, i);
                if (!inserted) unite(i, it->second);
            }
        }
        std::vector<int> rootToIsland(nTris, -1);
        int nextIsland = 0;
        for (int i = 0; i < nTris; ++i) {
            const int r = findRoot(i);
            if (rootToIsland[r] < 0) rootToIsland[r] = nextIsland++;
            tris[i].island = rootToIsland[r];
        }
    }

    bool reset(const std::vector<std::uint8_t>& srcChassisTga) {
        stampCount = 0;
        lastStampTime = -1.f;
        if (!hasStamps) {
            dirty = false;
            releaseCpuCache();
            return false;
        }
        hasStamps = false;
        DecalBitmap fresh;
        if (DecalBitmap::decodeTga(srcChassisTga, true, fresh) && fresh.w == texW && fresh.h == texH) {
            curPixels = std::move(fresh.rgba);
            dirtyX0 = 0; dirtyY0 = 0;
            dirtyX1 = texW - 1; dirtyY1 = texH - 1;
            dirty = true;
            return true;
        }
        dirty = false;
        releaseCpuCache();
        return false;
    }

    bool applyStamp(const std::vector<std::uint8_t>& srcChassisTga, const DecalBitmap& decal,
                    ra2::Vec3 rawHitPt, ra2::Vec3 rawInwardDir, float sx, float sy, float matchTime) {
        if (!valid() || decal.w <= 0 || decal.h <= 0 || decal.rgba.size() < static_cast<size_t>(decal.w) * decal.h * 4u)
            return false;
        if (stampCount >= kMaxStampsPerBot) return false;
        if (matchTime >= 0.f && lastStampTime >= 0.f && (matchTime - lastStampTime) < kMinStampCooldown) return false;

        const float dirLen = std::sqrt(rawInwardDir.x * rawInwardDir.x +
                                       rawInwardDir.y * rawInwardDir.y +
                                       rawInwardDir.z * rawInwardDir.z);
        const ra2::Vec3 outDir = dirLen > 1e-5f
                                     ? ra2::Vec3{-rawInwardDir.x / dirLen, -rawInwardDir.y / dirLen, -rawInwardDir.z / dirLen}
                                     : ra2::Vec3{0.f, 1.f, 0.f};

        int bestTri = -1;
        float bestScore = 1e9f;
        float bestDistSq = 1e9f;
        float bestB0 = 0.f, bestB1 = 0.f, bestB2 = 0.f;
        for (int ti = 0; ti < static_cast<int>(tris.size()); ++ti) {
            const ChassisDecalTri& t = tris[ti];
            float b0, b1, b2;
            const float d2 = pointTriDistSq(rawHitPt, t.p0, t.p1, t.p2, b0, b1, b2);
            const float faceDot = t.n.x * outDir.x + t.n.y * outDir.y + t.n.z * outDir.z;
            const float penalty = (faceDot < -0.25f) ? (0.15f * 0.15f) : 0.f;
            const float score = d2 + penalty;
            if (score < bestScore) {
                bestScore = score;
                bestDistSq = d2;
                bestTri = ti;
                bestB0 = b0;
                bestB1 = b1;
                bestB2 = b2;
            }
        }
        if (bestTri < 0 || bestDistSq > 0.75f * 0.75f) return false;

        const ChassisDecalTri& ht = tris[bestTri];
        const float hu = bestB0 * ht.u0 + bestB1 * ht.u1 + bestB2 * ht.u2;
        const float hv = bestB0 * ht.v0 + bestB1 * ht.v1 + bestB2 * ht.v2;

        // Orthonormal tangent basis (T, B) on the struck triangle plane with slight random spin.
        const ra2::Vec3 ref = (std::fabs(ht.n.y) > 0.9f) ? ra2::Vec3{1.f, 0.f, 0.f} : ra2::Vec3{0.f, 1.f, 0.f};
        ra2::Vec3 t0{ht.n.y * ref.z - ht.n.z * ref.y, ht.n.z * ref.x - ht.n.x * ref.z, ht.n.x * ref.y - ht.n.y * ref.x};
        const float t0l = std::max(1e-5f, std::sqrt(t0.x * t0.x + t0.y * t0.y + t0.z * t0.z));
        t0 = {t0.x / t0l, t0.y / t0l, t0.z / t0l};
        const ra2::Vec3 b0v{ht.n.y * t0.z - ht.n.z * t0.y, ht.n.z * t0.x - ht.n.x * t0.z, ht.n.x * t0.y - ht.n.y * t0.x};

        const float ang = nextRand01() * 6.2831853f;
        const float ca = std::cos(ang), sa = std::sin(ang);
        const ra2::Vec3 T{t0.x * ca + b0v.x * sa, t0.y * ca + b0v.y * sa, t0.z * ca + b0v.z * sa};
        const ra2::Vec3 B{-t0.x * sa + b0v.x * ca, -t0.y * sa + b0v.y * ca, -t0.z * sa + b0v.z * ca};

        const ra2::Vec3 dp1{ht.p1.x - ht.p0.x, ht.p1.y - ht.p0.y, ht.p1.z - ht.p0.z};
        const ra2::Vec3 dp2{ht.p2.x - ht.p0.x, ht.p2.y - ht.p0.y, ht.p2.z - ht.p0.z};
        const float x1 = dp1.x * T.x + dp1.y * T.y + dp1.z * T.z;
        const float y1 = dp1.x * B.x + dp1.y * B.y + dp1.z * B.z;
        const float x2 = dp2.x * T.x + dp2.y * T.y + dp2.z * T.z;
        const float y2 = dp2.x * B.x + dp2.y * B.y + dp2.z * B.z;
        const float detP = x1 * y2 - x2 * y1;
        if (std::fabs(detP) <= 1e-8f) return false;

        const float du1 = ht.u1 - ht.u0, dv1 = ht.v1 - ht.v0;
        const float du2 = ht.u2 - ht.u0, dv2 = ht.v2 - ht.v0;
        const float dudx = ( du1 * y2 - du2 * y1) / detP;
        const float dudy = (-du1 * x2 + du2 * x1) / detP;
        const float dvdx = ( dv1 * y2 - dv2 * y1) / detP;
        const float dvdy = (-dv1 * x2 + dv2 * x1) / detP;
        const float detJ = dudx * dvdy - dudy * dvdx;
        if (std::fabs(detJ) <= 1e-7f) return false;

        ensureBuffers(srcChassisTga);
        if (curPixels.size() != static_cast<size_t>(texW) * texH * 4u) return false;

        sx = std::clamp(sx, 0.12f, 1.2f);
        sy = std::clamp(sy, 0.12f, 1.2f);
        const float hx = 0.5f * sx, hy = 0.5f * sy;
        float minU = 1e9f, maxU = -1e9f, minV = 1e9f, maxV = -1e9f;
        for (int cx = -1; cx <= 1; cx += 2) {
            for (int cy = -1; cy <= 1; cy += 2) {
                const float lx = cx * hx, ly = cy * hy;
                const float cu = hu + dudx * lx + dudy * ly;
                const float cv = hv + dvdx * lx + dvdy * ly;
                minU = std::min(minU, cu); maxU = std::max(maxU, cu);
                minV = std::min(minV, cv); maxV = std::max(maxV, cv);
            }
        }
        const int px0 = std::clamp(static_cast<int>(std::floor(minU * texW)) - 1, 0, texW - 1);
        const int px1 = std::clamp(static_cast<int>(std::ceil(maxU * texW)) + 1, 0, texW - 1);
        const int py0 = std::clamp(static_cast<int>(std::floor(minV * texH)) - 1, 0, texH - 1);
        const int py1 = std::clamp(static_cast<int>(std::ceil(maxV * texH)) + 1, 0, texH - 1);

        bool anyBlended = false;
        const float invDetJ = 1.f / detJ;
        for (int py = py0; py <= py1; ++py) {
            const float v = (static_cast<float>(py) + 0.5f) / static_cast<float>(texH);
            const float dv = v - hv;
            for (int px = px0; px <= px1; ++px) {
                const int ix = (px * islandW) / texW;
                const int iy = (py * islandH) / texH;
                if (pixelIsland[static_cast<size_t>(iy) * islandW + ix] != ht.island) continue;
                const float u = (static_cast<float>(px) + 0.5f) / static_cast<float>(texW);
                const float du = u - hu;
                const float lx = ( dvdy * du - dudy * dv) * invDetJ;
                const float ly = (-dvdx * du + dudx * dv) * invDetJ;
                const float su = lx / sx + 0.5f;
                const float sv = ly / sy + 0.5f;
                if (su < 0.f || su >= 1.f || sv < 0.f || sv >= 1.f) continue;

                const float fx = std::clamp(su * static_cast<float>(decal.w) - 0.5f, 0.f, static_cast<float>(decal.w - 1));
                const float fy = std::clamp(sv * static_cast<float>(decal.h) - 0.5f, 0.f, static_cast<float>(decal.h - 1));
                const int ix0 = static_cast<int>(fx), iy0 = static_cast<int>(fy);
                const int ix1 = std::min(ix0 + 1, decal.w - 1), iy1 = std::min(iy0 + 1, decal.h - 1);
                const float tx = fx - ix0, ty = fy - iy0;
                const std::uint8_t* p00 = decal.rgba.data() + (static_cast<size_t>(iy0) * decal.w + ix0) * 4u;
                const std::uint8_t* p10 = decal.rgba.data() + (static_cast<size_t>(iy0) * decal.w + ix1) * 4u;
                const std::uint8_t* p01 = decal.rgba.data() + (static_cast<size_t>(iy1) * decal.w + ix0) * 4u;
                const std::uint8_t* p11 = decal.rgba.data() + (static_cast<size_t>(iy1) * decal.w + ix1) * 4u;

                auto bilerp = [&](int ch) -> int {
                    const float top = p00[ch] * (1.f - tx) + p10[ch] * tx;
                    const float bot = p01[ch] * (1.f - tx) + p11[ch] * tx;
                    return static_cast<int>(std::clamp(top * (1.f - ty) + bot * ty + 0.5f, 0.f, 255.f));
                };
                const int sa = bilerp(3);
                if (sa < 2) continue;
                const int sr = bilerp(0), sg = bilerp(1), sb = bilerp(2);
                std::uint8_t* dst = curPixels.data() + (static_cast<size_t>(py) * texW + px) * 4u;
                const int invA = 255 - sa;
                dst[0] = static_cast<std::uint8_t>((sr * sa + dst[0] * invA) / 255);
                dst[1] = static_cast<std::uint8_t>((sg * sa + dst[1] * invA) / 255);
                dst[2] = static_cast<std::uint8_t>((sb * sa + dst[2] * invA) / 255);
                dst[3] = 255;
                anyBlended = true;
            }
        }
        if (anyBlended) {
            ++stampCount;
            lastStampTime = matchTime;
            hasStamps = true;
            if (dirtyX1 < dirtyX0 || dirtyY1 < dirtyY0) {
                dirtyX0 = px0; dirtyY0 = py0;
                dirtyX1 = px1; dirtyY1 = py1;
            } else {
                dirtyX0 = std::min(dirtyX0, px0);
                dirtyY0 = std::min(dirtyY0, py0);
                dirtyX1 = std::max(dirtyX1, px1);
                dirtyY1 = std::max(dirtyY1, py1);
            }
            dirty = true;
        }
        return anyBlended;
    }

private:
    float nextRand01() {
        std::uint32_t x = rng;
        x ^= x << 13;
        x ^= x >> 17;
        x ^= x << 5;
        rng = x ? x : 0x42c91a7fu;
        return static_cast<float>(rng & 0xFFFFFFu) / static_cast<float>(0x1000000u);
    }

    void ensureBuffers(const std::vector<std::uint8_t>& srcChassisTga) {
        if (curPixels.empty()) {
            DecalBitmap base;
            if (DecalBitmap::decodeTga(srcChassisTga, true, base) && base.w == texW && base.h == texH) {
                curPixels = std::move(base.rgba);
            }
        }
        if (pixelIsland.empty() && texW > 0 && texH > 0) {
            islandW = std::min(texW, kMaxIslandMaskDim);
            islandH = std::min(texH, kMaxIslandMaskDim);
            pixelIsland.assign(static_cast<size_t>(islandW) * islandH, -1);
            for (const ChassisDecalTri& t : tris) {
                const float minU = std::clamp(std::min({t.u0, t.u1, t.u2}), 0.f, 1.f);
                const float maxU = std::clamp(std::max({t.u0, t.u1, t.u2}), 0.f, 1.f);
                const float minV = std::clamp(std::min({t.v0, t.v1, t.v2}), 0.f, 1.f);
                const float maxV = std::clamp(std::max({t.v0, t.v1, t.v2}), 0.f, 1.f);
                const int x0 = std::clamp(static_cast<int>(std::floor(minU * islandW)) - 1, 0, islandW - 1);
                const int x1 = std::clamp(static_cast<int>(std::ceil(maxU * islandW)) + 1, 0, islandW - 1);
                const int y0 = std::clamp(static_cast<int>(std::floor(minV * islandH)) - 1, 0, islandH - 1);
                const int y1 = std::clamp(static_cast<int>(std::ceil(maxV * islandH)) + 1, 0, islandH - 1);

                const float dv0 = t.v1 - t.v0, du0 = t.u1 - t.u0;
                const float dv1 = t.v2 - t.v0, du1 = t.u2 - t.u0;
                const float denom = du0 * dv1 - du1 * dv0;
                if (std::fabs(denom) <= 1e-8f) continue;
                const float invD = 1.f / denom;
                for (int py = y0; py <= y1; ++py) {
                    const float pv = (static_cast<float>(py) + 0.5f) / static_cast<float>(islandH);
                    for (int px = x0; px <= x1; ++px) {
                        const float pu = (static_cast<float>(px) + 0.5f) / static_cast<float>(islandW);
                        const float q0 = pu - t.u0, q1 = pv - t.v0;
                        const float b1 = (q0 * dv1 - du1 * q1) * invD;
                        const float b2 = (du0 * q1 - q0 * dv0) * invD;
                        const float b0 = 1.f - b1 - b2;
                        if (b0 >= -0.02f && b1 >= -0.02f && b2 >= -0.02f) {
                            pixelIsland[static_cast<size_t>(py) * islandW + px] = static_cast<std::int16_t>(t.island);
                        }
                    }
                }
            }
            // One-pixel 4-neighbor seam margin dilation without overwriting already-assigned islands.
            std::vector<std::int16_t> dilated = pixelIsland;
            for (int py = 0; py < islandH; ++py) {
                for (int px = 0; px < islandW; ++px) {
                    if (pixelIsland[static_cast<size_t>(py) * islandW + px] >= 0) continue;
                    const int dx[4] = {-1, 1, 0, 0}, dy[4] = {0, 0, -1, 1};
                    for (int k = 0; k < 4; ++k) {
                        const int nx = px + dx[k], ny = py + dy[k];
                        if (nx >= 0 && nx < islandW && ny >= 0 && ny < islandH) {
                            const std::int16_t isl = pixelIsland[static_cast<size_t>(ny) * islandW + nx];
                            if (isl >= 0) {
                                dilated[static_cast<size_t>(py) * islandW + px] = isl;
                                break;
                            }
                        }
                    }
                }
            }
            pixelIsland.swap(dilated);
        }
    }

    static float pointTriDistSq(const ra2::Vec3& p, const ra2::Vec3& a, const ra2::Vec3& b, const ra2::Vec3& c,
                                float& outB0, float& outB1, float& outB2) {
        auto dot3 = [](const ra2::Vec3& u, const ra2::Vec3& v) { return u.x * v.x + u.y * v.y + u.z * v.z; };
        const ra2::Vec3 ab{b.x - a.x, b.y - a.y, b.z - a.z};
        const ra2::Vec3 ac{c.x - a.x, c.y - a.y, c.z - a.z};
        const ra2::Vec3 ap{p.x - a.x, p.y - a.y, p.z - a.z};
        const float d1 = dot3(ab, ap), d2 = dot3(ac, ap);
        if (d1 <= 0.f && d2 <= 0.f) { outB0 = 1.f; outB1 = 0.f; outB2 = 0.f; return dot3(ap, ap); }

        const ra2::Vec3 bp{p.x - b.x, p.y - b.y, p.z - b.z};
        const float d3 = dot3(ab, bp), d4 = dot3(ac, bp);
        if (d3 >= 0.f && d4 <= d3) { outB0 = 0.f; outB1 = 1.f; outB2 = 0.f; return dot3(bp, bp); }

        const float vc = d1 * d4 - d3 * d2;
        if (vc <= 0.f && d1 >= 0.f && d3 <= 0.f) {
            const float v = d1 / (d1 - d3);
            outB0 = 1.f - v; outB1 = v; outB2 = 0.f;
            const ra2::Vec3 q{a.x + ab.x * v - p.x, a.y + ab.y * v - p.y, a.z + ab.z * v - p.z};
            return dot3(q, q);
        }

        const ra2::Vec3 cp{p.x - c.x, p.y - c.y, p.z - c.z};
        const float d5 = dot3(ab, cp), d6 = dot3(ac, cp);
        if (d6 >= 0.f && d5 <= d6) { outB0 = 0.f; outB1 = 0.f; outB2 = 1.f; return dot3(cp, cp); }

        const float vb = d5 * d2 - d1 * d6;
        if (vb <= 0.f && d2 >= 0.f && d6 <= 0.f) {
            const float w = d2 / (d2 - d6);
            outB0 = 1.f - w; outB1 = 0.f; outB2 = w;
            const ra2::Vec3 q{a.x + ac.x * w - p.x, a.y + ac.y * w - p.y, a.z + ac.z * w - p.z};
            return dot3(q, q);
        }

        const float va = d3 * d6 - d5 * d4;
        if (va <= 0.f && (d4 - d3) >= 0.f && (d5 - d6) >= 0.f) {
            const float w = (d4 - d3) / ((d4 - d3) + (d5 - d6));
            outB0 = 0.f; outB1 = 1.f - w; outB2 = w;
            const ra2::Vec3 bc{c.x - b.x, c.y - b.y, c.z - b.z};
            const ra2::Vec3 q{b.x + bc.x * w - p.x, b.y + bc.y * w - p.y, b.z + bc.z * w - p.z};
            return dot3(q, q);
        }

        const float denom = 1.f / (va + vb + vc);
        const float v = vb * denom;
        const float w = vc * denom;
        outB0 = 1.f - v - w; outB1 = v; outB2 = w;
        const ra2::Vec3 q{a.x + ab.x * v + ac.x * w - p.x,
                          a.y + ab.y * v + ac.y * w - p.y,
                          a.z + ab.z * v + ac.z * w - p.z};
        return dot3(q, q);
    }
};

}  // namespace ra2fx
