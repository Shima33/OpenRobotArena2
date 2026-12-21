#pragma once
// Visual-only welded chassis mesh denting (Ghidra-verified FUN_004503e0).
// Pure C++ (no raylib dependency) so Jolt collision hulls remain untouched and jolt_smoke can test it directly.

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <unordered_set>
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
    float maxRestY = 0.f;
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
        maxRestY = 0.f;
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
        maxRestY = -1e9f;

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
                maxRestY = std::max(maxRestY, p.y);
            }
            cornerToWeld.push_back(weldIdx);
            restNormals.push_back(n);
        }
        if (restVerts.empty()) {
            minRestY = 0.f;
            maxRestY = 0.f;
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

        // Underside upward popup hits extend reach slightly above chassis height so tall chassis still balloon the top panel.
        float effectiveRadius = kDentRadius;
        if (rawHitPt.y <= minRestY + 0.15f && dir.y > 0.35f) {
            effectiveRadius = std::max(kDentRadius, (maxRestY - minRestY) + 0.35f);
        }

        bool anyMoved = false;
        for (size_t u = 0; u < curVerts.size(); ++u) {
            if (restVerts[u].y <= minRestY + kBaseplateEps) continue;
            // Measure distance from rest position (matching stock FUN_004503e0 @ 0x00450567) so repeated upward hits do not stall.
            const float rx = restVerts[u].x - rawHitPt.x;
            const float ry = restVerts[u].y - rawHitPt.y;
            const float rz = restVerts[u].z - rawHitPt.z;
            const float dist = std::sqrt(rx * rx + ry * ry + rz * rz);
            if (dist >= effectiveRadius) continue;

            const float falloff = 1.0f - (dist / effectiveRadius);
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

// Match-time conformal chassis subdivision mirroring stock FUN_0044b820 -> FUN_0044b970.
// Adds mid-height wall rings and interior top-panel vertices so downward axe dents and upward popup ballooning deform cleanly.
// Preserves input triangle winding and keeps bottom perimeter edges watertight (no T-junctions).
inline void subdivideChassisForDeform(
    const std::vector<float>& inVerts, const std::vector<float>& inNorms, const std::vector<float>& inUvs,
    std::vector<float>& outVerts, std::vector<float>& outNorms, std::vector<float>& outUvs,
    float maxEdgeLen = 0.42f, int maxPasses = 3, int maxTris = 384) {
    const size_t nVertsIn = inVerts.size() / 3;
    if (inVerts.size() < 9 || (inVerts.size() % 9) != 0 ||
        inNorms.size() != inVerts.size() || inUvs.size() != nVertsIn * 2) {
        outVerts = inVerts;
        outNorms = inNorms;
        outUvs = inUvs;
        return;
    }

    struct Vtx {
        float px, py, pz;
        float nx, ny, nz;
        float u, v;
    };
    auto loadVtx = [](const std::vector<float>& vs, const std::vector<float>& ns,
                      const std::vector<float>& uvs, size_t idx) -> Vtx {
        return {vs[idx * 3], vs[idx * 3 + 1], vs[idx * 3 + 2],
                ns[idx * 3], ns[idx * 3 + 1], ns[idx * 3 + 2],
                uvs[idx * 2], uvs[idx * 2 + 1]};
    };
    auto midVtx = [](const Vtx& a, const Vtx& b) -> Vtx {
        float nx = 0.5f * (a.nx + b.nx);
        float ny = 0.5f * (a.ny + b.ny);
        float nz = 0.5f * (a.nz + b.nz);
        const float nLen = std::sqrt(nx * nx + ny * ny + nz * nz);
        if (nLen > 1e-6f) {
            nx /= nLen; ny /= nLen; nz /= nLen;
        } else {
            nx = a.nx; ny = a.ny; nz = a.nz;
        }
        return {0.5f * (a.px + b.px), 0.5f * (a.py + b.py), 0.5f * (a.pz + b.pz),
                nx, ny, nz,
                0.5f * (a.u + b.u), 0.5f * (a.v + b.v)};
    };
    auto distSq = [](const Vtx& a, const Vtx& b) -> float {
        const float dx = a.px - b.px, dy = a.py - b.py, dz = a.pz - b.pz;
        return dx * dx + dy * dy + dz * dz;
    };
    auto edgeKey = [](std::uint32_t a, std::uint32_t b) -> std::uint64_t {
        if (a > b) std::swap(a, b);
        return (static_cast<std::uint64_t>(a) << 32) | static_cast<std::uint64_t>(b);
    };

    std::vector<float> curVerts = inVerts;
    std::vector<float> curNorms = inNorms;
    std::vector<float> curUvs = inUvs;
    const float maxEdgeSq = maxEdgeLen * maxEdgeLen;

    for (int pass = 0; pass < maxPasses; ++pass) {
        const size_t nTris = curVerts.size() / 9;
        if (static_cast<int>(nTris) >= maxTris) break;
        const size_t nCorners = nTris * 3;

        std::vector<ra2::Vec3> uniq;
        std::vector<std::uint32_t> cornerId(nCorners, 0);
        float minY = 1e9f;
        for (size_t k = 0; k < nCorners; ++k) {
            const ra2::Vec3 p{curVerts[k * 3], curVerts[k * 3 + 1], curVerts[k * 3 + 2]};
            int found = -1;
            for (int u = 0; u < static_cast<int>(uniq.size()); ++u) {
                const float dx = uniq[u].x - p.x;
                const float dy = uniq[u].y - p.y;
                const float dz = uniq[u].z - p.z;
                if (dx * dx + dy * dy + dz * dz < 1e-8f) {
                    found = u;
                    break;
                }
            }
            if (found < 0) {
                found = static_cast<int>(uniq.size());
                uniq.push_back(p);
                minY = std::min(minY, p.y);
            }
            cornerId[k] = static_cast<std::uint32_t>(found);
        }

        const float baseY = minY + ChassisDeform::kBaseplateEps;
        std::unordered_set<std::uint64_t> splitEdges;
        for (size_t t = 0; t < nTris; ++t) {
            const std::uint32_t ids[3] = {cornerId[t * 3], cornerId[t * 3 + 1], cornerId[t * 3 + 2]};
            const ra2::Vec3& p0 = uniq[ids[0]];
            const ra2::Vec3& p1 = uniq[ids[1]];
            const ra2::Vec3& p2 = uniq[ids[2]];
            // Do not trigger splits from pure baseplate triangles; they still split if an adjacent wall splits a perimeter edge.
            if (p0.y <= baseY && p1.y <= baseY && p2.y <= baseY) continue;
            const ra2::Vec3* pts[3] = {&p0, &p1, &p2};
            for (int e = 0; e < 3; ++e) {
                const int e2 = (e + 1) % 3;
                const ra2::Vec3& pa = *pts[e];
                const ra2::Vec3& pb = *pts[e2];
                const float dx = pa.x - pb.x, dy = pa.y - pb.y, dz = pa.z - pb.z;
                const float lenSq = dx * dx + dy * dy + dz * dz;
                const bool isSideVertical = (pass == 0) && ((pa.y <= baseY) != (pb.y <= baseY));
                if (lenSq > maxEdgeSq || isSideVertical) {
                    splitEdges.insert(edgeKey(ids[e], ids[e2]));
                }
            }
        }
        if (splitEdges.empty()) break;

        std::vector<float> nextVerts, nextNorms, nextUvs;
        nextVerts.reserve(curVerts.size() * 2);
        nextNorms.reserve(curNorms.size() * 2);
        nextUvs.reserve(curUvs.size() * 2);
        auto emitTri = [&](const Vtx& a, const Vtx& b, const Vtx& c) {
            const Vtx* tri[3] = {&a, &b, &c};
            for (const Vtx* v : tri) {
                nextVerts.push_back(v->px);
                nextVerts.push_back(v->py);
                nextVerts.push_back(v->pz);
                nextNorms.push_back(v->nx);
                nextNorms.push_back(v->ny);
                nextNorms.push_back(v->nz);
                nextUvs.push_back(v->u);
                nextUvs.push_back(v->v);
            }
        };

        for (size_t t = 0; t < nTris; ++t) {
            const std::uint32_t id0 = cornerId[t * 3];
            const std::uint32_t id1 = cornerId[t * 3 + 1];
            const std::uint32_t id2 = cornerId[t * 3 + 2];
            const Vtx v0 = loadVtx(curVerts, curNorms, curUvs, t * 3);
            const Vtx v1 = loadVtx(curVerts, curNorms, curUvs, t * 3 + 1);
            const Vtx v2 = loadVtx(curVerts, curNorms, curUvs, t * 3 + 2);
            const bool s01 = splitEdges.count(edgeKey(id0, id1)) != 0;
            const bool s12 = splitEdges.count(edgeKey(id1, id2)) != 0;
            const bool s20 = splitEdges.count(edgeKey(id2, id0)) != 0;
            const int nSplit = (s01 ? 1 : 0) + (s12 ? 1 : 0) + (s20 ? 1 : 0);

            if (nSplit == 0) {
                emitTri(v0, v1, v2);
            } else if (nSplit == 3) {
                const Vtx m01 = midVtx(v0, v1);
                const Vtx m12 = midVtx(v1, v2);
                const Vtx m20 = midVtx(v2, v0);
                emitTri(v0, m01, m20);
                emitTri(m01, v1, m12);
                emitTri(m20, m12, v2);
                emitTri(m01, m12, m20);
            } else if (nSplit == 1) {
                Vtx a = v0, b = v1, c = v2;
                if (s12) { a = v1; b = v2; c = v0; }
                else if (s20) { a = v2; b = v0; c = v1; }
                const Vtx m = midVtx(a, b);
                emitTri(a, m, c);
                emitTri(m, b, c);
            } else {
                // 2 edges split: rotate so (a, b) and (b, c) are split and (c, a) is unsplit.
                Vtx a = v0, b = v1, c = v2;
                if (!s01) { a = v1; b = v2; c = v0; }
                else if (!s12) { a = v2; b = v0; c = v1; }
                const Vtx mAB = midVtx(a, b);
                const Vtx mBC = midVtx(b, c);
                emitTri(mAB, b, mBC);
                if (distSq(mAB, c) <= distSq(a, mBC)) {
                    emitTri(a, mAB, c);
                    emitTri(mAB, mBC, c);
                } else {
                    emitTri(a, mAB, mBC);
                    emitTri(a, mBC, c);
                }
            }
        }

        if (static_cast<int>(nextVerts.size() / 9) > maxTris) break;
        curVerts.swap(nextVerts);
        curNorms.swap(nextNorms);
        curUvs.swap(nextUvs);
    }

    outVerts = std::move(curVerts);
    outNorms = std::move(curNorms);
    outUvs = std::move(curUvs);
}

}  // namespace ra2fx
