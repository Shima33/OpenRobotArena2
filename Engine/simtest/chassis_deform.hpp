#pragma once
// Visual-only welded chassis mesh denting (Ghidra-verified FUN_004503e0).
// Pure C++ (no raylib dependency) so Jolt collision hulls remain untouched and jolt_smoke can test it directly.

#include <algorithm>
#include <cmath>
#include <vector>

#include "core/math.hpp"

namespace ra2fx {

struct ChassisDeform {
    // Ghidra-verified FUN_004503e0 constants:
    //   _DAT_006f20cc = 1.0f (vertex radius)
    //   _DAT_006f20d0 = 100.0f (damage normalization)
    //   _DAT_006f20d4 = 0.4f (base dent depth)
    //   _DAT_006a6a00 = 80.0f (reference Plastic armor strength)
    static constexpr float kDentRadius = 1.0f;
    static constexpr float kDmgNorm = 100.0f;
    static constexpr float kBaseMaxDent = 0.4f;
    static constexpr float kRefArmorStrength = 80.0f;
    static constexpr float kStepScale = 0.95f;
    static constexpr float kCumulativeMult = 3.0f;
    static constexpr float kBaseplateEps = 0.015f;

    std::vector<ra2::Vec3> restVerts;
    std::vector<ra2::Vec3> curVerts;
    std::vector<int> cornerToWeld;
    std::vector<ra2::Vec3> restNormals;
    std::vector<bool> vertMoved;
    float armorStrength = 200.f;
    float minRestY = 0.f;
    bool dirty = false;
    bool hasDents = false;

    void clear() {
        restVerts.clear();
        curVerts.clear();
        cornerToWeld.clear();
        restNormals.clear();
        vertMoved.clear();
        armorStrength = 200.f;
        minRestY = 0.f;
        dirty = false;
        hasDents = false;
    }

    bool valid() const { return !restVerts.empty() && !cornerToWeld.empty(); }

    static float maxDentForArmor(float strength) {
        return kBaseMaxDent * (kRefArmorStrength / std::max(40.f, strength));
    }

    void initFromTriangles(const float* vertices, const float* normals, int vertexCount, float armorStr) {
        clear();
        armorStrength = armorStr > 0.f ? armorStr : 200.f;
        if (!vertices || !normals || vertexCount < 3) return;

        cornerToWeld.reserve(static_cast<size_t>(vertexCount));
        restNormals.reserve(static_cast<size_t>(vertexCount));
        minRestY = 1e9f;

        for (int k = 0; k < vertexCount; ++k) {
            const ra2::Vec3 p{vertices[k * 3], vertices[k * 3 + 1], vertices[k * 3 + 2]};
            const ra2::Vec3 n{normals[k * 3], normals[k * 3 + 1], normals[k * 3 + 2]};
            int weldIdx = -1;
            for (int u = 0; u < static_cast<int>(restVerts.size()); ++u) {
                const float dx = restVerts[u].x - p.x;
                const float dy = restVerts[u].y - p.y;
                const float dz = restVerts[u].z - p.z;
                if (dx * dx + dy * dy + dz * dz < 1e-8f) {
                    weldIdx = u;
                    break;
                }
            }
            if (weldIdx < 0) {
                weldIdx = static_cast<int>(restVerts.size());
                restVerts.push_back(p);
                minRestY = std::min(minRestY, p.y);
            }
            cornerToWeld.push_back(weldIdx);
            restNormals.push_back(n);
        }
        curVerts = restVerts;
        vertMoved.assign(restVerts.size(), false);
    }

    bool reset() {
        if (!valid()) return false;
        curVerts = restVerts;
        std::fill(vertMoved.begin(), vertMoved.end(), false);
        const bool changed = hasDents;
        hasDents = false;
        dirty = changed;
        return changed;
    }

    bool applyHit(ra2::Vec3 rawHitPt, ra2::Vec3 rawPushDir, float dmg) {
        if (!valid() || dmg <= 0.f) return false;
        const float dirLen = std::sqrt(rawPushDir.x * rawPushDir.x +
                                       rawPushDir.y * rawPushDir.y +
                                       rawPushDir.z * rawPushDir.z);
        if (dirLen <= 1e-5f) return false;
        const ra2::Vec3 dir{rawPushDir.x / dirLen, rawPushDir.y / dirLen, rawPushDir.z / dirLen};

        const float maxDent = maxDentForArmor(armorStrength);
        const float maxTotal = std::max(maxDent * kCumulativeMult, 0.45f);
        const float stepBase = kStepScale * maxDent * (std::min(dmg, kDmgNorm) / kDmgNorm);

        bool anyMoved = false;
        for (size_t u = 0; u < curVerts.size(); ++u) {
            if (restVerts[u].y <= minRestY + kBaseplateEps) continue;
            const float rx = curVerts[u].x - rawHitPt.x;
            const float ry = curVerts[u].y - rawHitPt.y;
            const float rz = curVerts[u].z - rawHitPt.z;
            const float dist = std::sqrt(rx * rx + ry * ry + rz * rz);
            if (dist >= kDentRadius) continue;

            const float falloff = 1.0f - (dist / kDentRadius);
            const float push = stepBase * falloff;
            ra2::Vec3 nv{curVerts[u].x + dir.x * push,
                         curVerts[u].y + dir.y * push,
                         curVerts[u].z + dir.z * push};
            nv.y = std::max(nv.y, minRestY + 0.01f);

            float dx = nv.x - restVerts[u].x;
            float dy = nv.y - restVerts[u].y;
            float dz = nv.z - restVerts[u].z;
            const float disp = std::sqrt(dx * dx + dy * dy + dz * dz);
            if (disp > maxTotal) {
                const float sc = maxTotal / disp;
                nv = {restVerts[u].x + dx * sc, restVerts[u].y + dy * sc, restVerts[u].z + dz * sc};
            }

            const float mx = nv.x - curVerts[u].x;
            const float my = nv.y - curVerts[u].y;
            const float mz = nv.z - curVerts[u].z;
            if (mx * mx + my * my + mz * mz > 1e-12f) {
                curVerts[u] = nv;
                vertMoved[u] = true;
                anyMoved = true;
            }
        }
        if (anyMoved) {
            dirty = true;
            hasDents = true;
        }
        return anyMoved;
    }

    void writeToMesh(float* vertices, float* normals, int vertexCount) const {
        if (!valid() || !vertices || !normals || vertexCount != static_cast<int>(cornerToWeld.size())) return;

        for (int k = 0; k < vertexCount; ++k) {
            const ra2::Vec3& v = curVerts[cornerToWeld[k]];
            vertices[k * 3] = v.x;
            vertices[k * 3 + 1] = v.y;
            vertices[k * 3 + 2] = v.z;
        }

        for (int tri = 0; tri + 2 < vertexCount; tri += 3) {
            const int u0 = cornerToWeld[tri];
            const int u1 = cornerToWeld[tri + 1];
            const int u2 = cornerToWeld[tri + 2];
            if (!vertMoved[u0] && !vertMoved[u1] && !vertMoved[u2]) {
                for (int c = 0; c < 3; ++c) {
                    const ra2::Vec3& rn = restNormals[tri + c];
                    normals[(tri + c) * 3] = rn.x;
                    normals[(tri + c) * 3 + 1] = rn.y;
                    normals[(tri + c) * 3 + 2] = rn.z;
                }
                continue;
            }
            const ra2::Vec3& p0 = curVerts[u0];
            const ra2::Vec3& p1 = curVerts[u1];
            const ra2::Vec3& p2 = curVerts[u2];
            const ra2::Vec3 e1{p1.x - p0.x, p1.y - p0.y, p1.z - p0.z};
            const ra2::Vec3 e2{p2.x - p0.x, p2.y - p0.y, p2.z - p0.z};
            // Chassis triangles in main.cpp are wound for {1, 1, -1} Z-reflection, so e2 x e1 points outward.
            ra2::Vec3 cr{e2.y * e1.z - e2.z * e1.y, e2.z * e1.x - e2.x * e1.z, e2.x * e1.y - e2.y * e1.x};
            const float len = std::sqrt(cr.x * cr.x + cr.y * cr.y + cr.z * cr.z);
            if (len > 1e-7f) {
                ra2::Vec3 n{cr.x / len, cr.y / len, cr.z / len};
                const ra2::Vec3 navg{
                    restNormals[tri].x + restNormals[tri + 1].x + restNormals[tri + 2].x,
                    restNormals[tri].y + restNormals[tri + 1].y + restNormals[tri + 2].y,
                    restNormals[tri].z + restNormals[tri + 1].z + restNormals[tri + 2].z
                };
                if (n.x * navg.x + n.y * navg.y + n.z * navg.z < 0.f) {
                    n = {-n.x, -n.y, -n.z};
                }
                for (int c = 0; c < 3; ++c) {
                    normals[(tri + c) * 3] = n.x;
                    normals[(tri + c) * 3 + 1] = n.y;
                    normals[(tri + c) * 3 + 2] = n.z;
                }
            } else {
                for (int c = 0; c < 3; ++c) {
                    const ra2::Vec3& rn = restNormals[tri + c];
                    normals[(tri + c) * 3] = rn.x;
                    normals[(tri + c) * 3 + 1] = rn.y;
                    normals[(tri + c) * 3 + 2] = rn.z;
                }
            }
        }
    }
};

}  // namespace ra2fx
